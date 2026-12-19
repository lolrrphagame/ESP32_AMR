"""Regression coverage for MotorDrive / MotorFeedback (amr_motor_uart.py).

These are the actual classes amr_wheel_drive.WheelDrive inherits from and runs on
the robot today: the verified-STOP/settle sequence, UART exchange and timeout
handling, wheel/body speed limiting with slew-rate ramping, the deadman freshness
check, and shutdown confirmation. Before this file existed, no test in this
repository imported amr_motor_uart.py directly -- the only exercise of this code
came from test_amr_ros2_bridge_v3.py and test_amr_ros2_bridge_v3_1.py, which built
it through GuardedBridge / BridgeV31, the retired single-node "continuous bench"
and "low-speed bench" commissioning scripts.

Those two files (and the rest of the amr_ros2_bridge_v3* / amr_nav2_peer /
amr_navigation_task / amr_navigation_velocity / amr_odom_from_joints /
amr_joint_telemetry / amr_link_metrics family, plus their dedicated tests and
tools/) were removed as part of a legacy cleanup, because:
  - GuardedBridge/BridgeV31's own job -- deciding when to admit a new velocity
    command (freshness, ownership, session limits, direction-reversal handling)
    -- is done today by NavigationBridge and ManualBridge in
    amr_navigation_bridge.py, which already has its own direct test coverage in
    test_amr_navigation.py and test_amr_manual_safety.py.
  - Their low-speed "ARM_LOW" bench-characterization mode, CAPS capability
    negotiation, and the Nav2Monitor dry-run calculator are commissioning-only
    tools with no equivalent in the active path.

What was NOT safe to drop by simply deleting those files is the regression
coverage of MotorDrive/MotorFeedback's own methods, which both the retired
commissioning bridges AND the active WheelDrive inherit unchanged. This file
preserves that coverage by exercising MotorFeedback directly instead.
"""
import unittest

from amr_motor_uart import (
    DEADMAN_S, MAX_ANGULAR_RPS, MAX_LINEAR_MPS, MAX_WHEEL_RPM, RAMP_RPM_PER_S,
    LOOP_PERIOD_S, SETTLE_S, SETTLE_TIMEOUT_S, STATIONARY_RPM, WHEEL_RADIUS_M,
    WHEEL_SEPARATION_M, ZERO, Mode, MotorFeedback, ProtocolError, Uart,
    wheel_targets,
)

FORWARD = (0.05, 0, 0, 0, 0, 0)
STOPPED = (0, 0, 0, 0, 0, 0)


class Clock:
    """A fake monotonic + wall clock, advanced explicitly by each test."""

    def __init__(self):
        self.seconds = 1.0

    def now(self):
        return self.seconds

    def wall(self):
        return 1_700_000_000_000_000_000 + round(self.seconds * 1e9)


class FakeSerial:
    """A minimal fake firmware UART answering Q/STOP/T/V like the real protocol.

    This models only what MotorDrive/MotorFeedback themselves exchange over the
    wire. It does not model the ARM_CONT/ARM_LOW handshake, because arming is an
    admission-layer concern (amr_navigation_bridge.py), not something MotorDrive
    itself sends -- MotorDrive.send_velocity issues 'V ...' directly.
    """

    def __init__(self, clock, extended=True):
        self.clock = clock
        self.extended = extended
        self.rx = bytearray()
        self.log = []
        self.override = {}
        self.armed = self.running = False
        self.still = True
        self.fault = None
        self.boot = 'aaccee01'
        self.ue = self.cf = 0
        self.speed = ZERO
        self.duty = (0.0, 0.0)
        self.ticks = (0, 0)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        if not self.rx:
            self.clock.seconds += 0.004
        result = bytes(self.rx[:size])
        del self.rx[:size]
        return result

    def reply(self, line):
        if line == 'Q':
            status = (f'STATUS A={int(self.armed)} RUN={int(self.running)} '
                      f'L=+0.0/{self.speed[0]} R=+0.0/{self.speed[1]} '
                      f'TL={self.ticks[0]} TR={self.ticks[1]} UE={self.ue} CF={self.cf} '
                      f'DL={self.duty[0]} DR={self.duty[1]} '
                      f'MODE={"CONT" if self.armed else "IDLE"} FL={int(bool(self.fault))} '
                      f'FR={self.fault or "NONE"} ST={int(self.still and not self.running)} '
                      f'BOOT={self.boot}')
            return f'{status} PV=3.1 SC=+0.00' if self.extended else status
        if line == 'STOP':
            self.armed = self.running = False
            self.speed = ZERO
            self.duty = (0.0, 0.0)
            return 'OK STOP'
        if line.startswith('T '):
            return 'ACK ' + line[2:]
        if line.startswith('V '):
            self.armed = self.running = True
            self.duty = (15.2, 14.0)
            return 'OK V'
        return 'ERR COMMAND'

    def write(self, frame):
        line = frame.decode('ascii').removesuffix('\r')
        self.log.append(line)
        response = self.override[line] if line in self.override else self.reply(line)
        if response is not None:
            self.rx.extend((response + '\r\n').encode('ascii'))
        return len(frame)


class MotorFeedbackTest(unittest.TestCase):
    """Builds a real MotorFeedback (the class WheelDrive subclasses) against a
    fake firmware UART, and exercises its inherited MotorDrive behavior."""

    def make_bridge(self, extended=True):
        self.clock = Clock()
        self.serial = FakeSerial(self.clock, extended=extended)
        self.messages = []
        self.bridge = MotorFeedback(Uart(self.serial, self.clock.now), Mode.CONTINUOUS,
                                    monotonic=self.clock.now, wall_ns=self.clock.wall,
                                    report=self.messages.append)
        # extended_status is set by the real bringup (amr_navigation_bridge.py)
        # once a VER exchange confirms the firmware reports protocol 3.1; it is
        # not negotiated by MotorFeedback itself, so the test harness sets it
        # directly to mirror that already-completed bringup step.
        self.bridge.extended_status = extended
        feedback = self.bridge.query()
        self.bridge.baseline = feedback.boot, feedback.counters
        self.bridge.check_feedback(armed=False, running=False)

    def arm_and_start(self, components=FORWARD):
        self.bridge.requested, self.bridge.limited = wheel_targets(components)
        self.bridge.command_at = self.clock.now()
        self.bridge.send_velocity(starting=True)

    # -- wheel_targets(): pure function, shared by MotorDrive.send_velocity and
    #    by amr_wheel_drive.Limits.targets --

    def test_wheel_targets_rejects_non_finite_or_lateral_twist(self):
        import math
        for components in ((0, 0, 0, 0, 0, math.inf), (0, 0, math.nan, 0, 0, 0),
                           (.05, 0.01, 0, 0, 0, 0)):
            with self.subTest(components=components):
                with self.assertRaises(ValueError):
                    wheel_targets(components)

    def test_wheel_targets_proportional_saturation(self):
        import math
        saturated = (0.09, 0, 0, 0, 0, 0.24)
        requested, limited = wheel_targets(saturated)
        self.assertAlmostEqual(max(map(abs, limited)), MAX_WHEEL_RPM)
        self.assertAlmostEqual(limited[0] / limited[1], requested[0] / requested[1])
        speed_scale = 2 * math.pi * WHEEL_RADIUS_M / 60
        self.assertLessEqual(abs(limited[0] + limited[1]) * speed_scale / 2, MAX_LINEAR_MPS)
        self.assertLessEqual(abs(limited[1] - limited[0]) * speed_scale / WHEEL_SEPARATION_M,
                             MAX_ANGULAR_RPS)

    # -- send_velocity(): slew-rate ramping toward the limited target --

    def test_send_velocity_ramps_toward_limited_target_and_caps_slew_rate(self):
        self.make_bridge()
        self.arm_and_start()
        sent_history = [self.bridge.sent]
        for _ in range(20):
            self.clock.seconds += LOOP_PERIOD_S
            self.bridge.command_at = self.clock.now()  # the admission layer re-admits each tick
            self.bridge.send_velocity(starting=False)
            sent_history.append(self.bridge.sent)
        for before, after in zip(sent_history, sent_history[1:]):
            self.assertLessEqual(max(abs(a - b) for a, b in zip(before, after)),
                                 RAMP_RPM_PER_S * LOOP_PERIOD_S + 1e-9)
        for sent, limited in zip(self.bridge.sent, self.bridge.limited):
            self.assertAlmostEqual(sent, limited, places=8)

    # -- require_fresh(): the deadman timer gating send_velocity --

    def test_require_fresh_raises_after_deadman_expires(self):
        self.make_bridge()
        self.arm_and_start()
        self.clock.seconds += DEADMAN_S + .001
        with self.assertRaises(ProtocolError):
            self.bridge.send_velocity(starting=False)

    # -- the underlying Uart.exchange() timeout --

    def test_uart_exchange_times_out_without_reply(self):
        self.make_bridge()
        self.serial.override['Q'] = None
        with self.assertRaises(ProtocolError):
            self.bridge.query()

    # -- verify_stop(): tolerates one dropped STOP ack, fails on a second --

    def test_verify_stop_retries_once_then_fails_on_persistent_bad_ack(self):
        self.make_bridge()
        self.arm_and_start()
        self.serial.override['STOP'] = 'ERR GARBLED'
        with self.assertRaises(ProtocolError):
            self.bridge.verify_stop()

    def test_verify_stop_succeeds_after_a_single_dropped_ack(self):
        self.make_bridge()
        self.arm_and_start()
        calls = {'n': 0}
        original_reply = self.serial.reply

        def flaky(line):
            if line == 'STOP':
                calls['n'] += 1
                if calls['n'] == 1:
                    return None
            return original_reply(line)

        self.serial.reply = flaky
        self.bridge.verify_stop()
        self.assertFalse(self.serial.armed)
        self.assertFalse(self.serial.running)

    # -- latch(): STOP-then-report on a detected fault --

    def test_latch_confirms_stop_and_reports_fault(self):
        self.make_bridge()
        self.arm_and_start()
        self.bridge.latch('synthetic test fault')
        self.assertEqual(self.bridge.fault_reason, 'synthetic test fault')
        self.assertIn('FAULT_LATCHED: synthetic test fault', self.messages)
        self.assertFalse(any('CUT MOTOR POWER' in message for message in self.messages))

    def test_latch_reports_cut_motor_power_when_stop_also_fails(self):
        self.make_bridge()
        self.arm_and_start()
        self.serial.override['STOP'] = 'ERR GARBLED'
        self.bridge.latch('synthetic test fault')
        self.assertTrue(any('CUT MOTOR POWER' in message for message in self.messages))

    # -- begin_stop()/settle(): wheels must report stationary before READY --

    def test_begin_stop_then_settle_succeeds_once_wheels_report_stationary(self):
        self.make_bridge()
        self.arm_and_start()
        self.serial.still = False
        self.bridge.begin_stop()
        for _ in range(10):
            self.clock.seconds += LOOP_PERIOD_S
            self.bridge.settle()
        self.serial.still = True
        for _ in range(8):
            self.clock.seconds += LOOP_PERIOD_S
            self.bridge.query()
            self.bridge.settle()
        self.assertEqual(self.bridge.state.value, 'READY')

    def test_settle_times_out_if_wheels_never_report_stationary(self):
        self.make_bridge()
        self.arm_and_start()
        self.serial.still = False
        self.bridge.begin_stop()
        self.clock.seconds += SETTLE_TIMEOUT_S + .01
        with self.assertRaises(ProtocolError):
            self.bridge.settle()

    # -- shutdown(): the final confirmed-STOP report used on process exit --

    def test_shutdown_confirms_final_stop(self):
        self.make_bridge()
        self.arm_and_start()
        self.assertTrue(self.bridge.shutdown())
        self.assertIn('Final STOP confirmed by Q: A=0 RUN=0', self.messages)

    def test_shutdown_reports_failure_when_stop_not_confirmed(self):
        self.make_bridge()
        self.arm_and_start()
        self.serial.override['STOP'] = 'ERR GARBLED'
        self.assertFalse(self.bridge.shutdown())
        self.assertTrue(any('FINAL STOP UNVERIFIED' in message for message in self.messages))

    # -- MotorFeedback's own extended (protocol 3.1) parsing --

    def test_extended_feedback_rejects_sync_correction_outside_advertised_bound(self):
        self.make_bridge(extended=True)
        original_reply = self.serial.reply
        self.serial.reply = lambda line: (
            original_reply(line).replace('SC=+0.00', 'SC=+9.00') if line == 'Q' else original_reply(line))
        with self.assertRaises(ProtocolError):
            self.bridge.query()

    def test_verify_stop_detects_nonzero_pwm_reported_after_stop(self):
        self.make_bridge(extended=True)
        self.arm_and_start()
        original_reply = self.serial.reply

        def stuck_duty(line):
            reply = original_reply(line)
            return reply.replace('DL=0.0 DR=0.0', 'DL=4.0 DR=4.0') if line == 'Q' else reply

        self.serial.reply = stuck_duty
        with self.assertRaises(ProtocolError):
            self.bridge.verify_stop()


if __name__ == '__main__':
    unittest.main()
