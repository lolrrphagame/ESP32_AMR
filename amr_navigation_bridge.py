#!/usr/bin/env python3
"""Pi motor bridge with separate Manual and Nav2 command admission."""
import argparse
import json
import math
import secrets
import signal
import time

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, joint_state_qos, status_qos)
from amr_manual_safety import SCAN_MAX_AGE_NS, safe_directions, scan_stamp
from amr_manual_velocity import MANUAL_NODE, MANUAL_TOPIC, manual_press
from amr_navigation_link import (ANGULAR_SPEEDS, BRIDGE_NODE, COMMAND_FRAME, LINEAR_SPEEDS, MOTOR_TOPIC, SOURCE_NODE,
                                 EstopContact, VelocityReader, endpoint)
from amr_ros2_bridge_v3 import CPR, DEADMAN_S, LOOP_PERIOD_S, MIN_ACTIVE_RPM, ProtocolError, State, directions
from amr_ros2_bridge_v3_1 import exclusive_uart
from amr_ros2_bridge_v3_2 import ACTIVE
from amr_ros2_bridge_v3_3 import BridgeV33


class ContinuousBridge(BridgeV33):
    """Share UART exchange, encoder checks, measured STOP and the RPM ramp."""

    def __init__(self, uart, *, source, stationary_only=False, estop=None, **kwargs):
        super().__init__(uart, commissioning=None if stationary_only else 'ground',
                         source=None if stationary_only else source, **kwargs)
        self.stationary_only = stationary_only
        self.estop = estop
        self.uart_query_ms = self.joint_gap_ms = None
        self.loop_interval_ms = self.loop_duration_ms = None
        self.last_loop_started = None
        self.last_joint_ns = 0

    def check_session(self):
        # Motion here is governed by the per-command watchdog.
        pass

    def query(self):
        start = self.now()
        try:
            return super().query()
        finally:
            self.uart_query_ms = (self.now() - start) * 1000

    def latch(self, reason):
        super().latch(reason)
        self.command_at = None

    def check_estop(self):
        if self.estop is not None and not self.estop.healthy():
            self.latch('E-stop contact opened or changed state')
        return self.state != State.FAULT_LATCHED

    def send_velocity(self, starting):
        # ARM_CONT and Q consume part of the command deadline.
        self.expire()
        if self.command_at is not None and self.check_estop():
            super().send_velocity(starting)

    def tick(self):
        try:
            self.check_estop()
            self.expire()
            if self.stationary_only or self.state == State.FAULT_LATCHED:
                super().tick()
                return
            active = self.state in ACTIVE
            self.query()
            self.check_feedback(armed=active, running=active)
            if self.state == State.STOPPING:
                self.settle()
            elif active:
                self.send_velocity(starting=False)
            elif self.state == State.READY and self.command_at is not None:
                self.expire()
                if self.command_at is None or not self.check_estop():
                    return
                if not self.feedback.stationary:
                    raise ProtocolError('wheels moved before arming')
                self.stop_verified = False
                self.uart.exchange('ARM_CONT', 'OK ARMED CONT')
                self.query()
                self.check_feedback(armed=True, running=False)
                self.send_velocity(starting=True)
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))

    def status(self):
        status = super().status()
        for key in ('session_id', 'session_state', 'session_time_remaining_s', 'adapter_activation',
                    'adapter_receipt_age_s', 'pi_nav2', 'clock_status', 'clock_proof_age_s',
                    'source_age_s', 'stationary_source_cutoff_ns'):
            status.pop(key, None)
        status['speed_choices'] = dict(linear=LINEAR_SPEEDS, angular=ANGULAR_SPEEDS,
                                       manual_default=(LINEAR_SPEEDS[0], ANGULAR_SPEEDS[-1]),
                                       navigation_default=(LINEAR_SPEEDS[-1], ANGULAR_SPEEDS[-1]))
        return status


class NavigationBridge(ContinuousBridge):
    """Consume one authorized TwistStamped stream with a local command watchdog."""

    def __init__(self, uart, *, stationary_only=False, estop=None, auto_resume=False,
                 refresh_command=None, **kwargs):
        super().__init__(uart, source='nav2', stationary_only=stationary_only, estop=estop, **kwargs)
        self.auto_resume = estop is None or auto_resume
        # Scope nonzero commands to this UART bridge instance, including
        # during startup before the Laptop has discovered the new writer.
        self.command_frame = f'{COMMAND_FRAME}/{secrets.token_hex(16)}'
        self.refresh_command = refresh_command
        self.writer = None
        self.command_stamp_ns = 0
        self.link_until = 0.
        self.last_revoke_reason = None
        self.last_revoke_ns = 0
        self.command_dds_ms = self.command_to_uart_ms = self.uart_velocity_ms = None

    def interrupt(self, reason):
        self.link_until = 0.
        self.low_inhibited = False
        moving = self.command_at is not None or self.state in ACTIVE
        if moving or reason != 'NAVIGATION_COMMAND_EXPIRED':
            self.last_revoke_reason, self.last_revoke_ns = reason, self.wall_ns()
        if moving:
            self.report(reason)
            self.begin_stop(reason)

    def expire(self):
        if self.link_until and self.now() >= self.link_until:
            self.interrupt('NAVIGATION_COMMAND_EXPIRED')

    def update_writer(self, writer):
        if writer != self.writer:
            if self.writer is not None:
                self.interrupt('NAVIGATION_WRITER_CHANGED')
            self.source_cutoff = self.wall_ns()
            self.writer = writer

    def receive(self, sample):
        self.expire()
        if self.writer is None or sample.gid != self.writer:
            return
        wall = self.wall_ns()
        try:
            dds = DDSStamp.read(sample.info, wall, remote=True)
        except AuthorityError:
            return
        age = wall - sample.stamp + CLOCK_OFFSET_NS
        expected_frame = self.command_frame if any(sample.components) else COMMAND_FRAME
        if (sample.frame != expected_frame or not self.command_stamp_ns < sample.stamp <= dds.source
                or not 0 <= age < DEADMAN_NS):
            return
        try:
            requested, limited, body = self.limits.targets(sample.components)
        except ValueError:
            self.interrupt('INVALID_NAVIGATION_COMMAND')
            return
        now = self.now()
        self.command_stamp_ns = sample.stamp
        self.command_dds_ms = (dds.received - dds.source) / 1e6
        self.link_until = now + (DEADMAN_NS - age) / NS
        if not any(sample.components):
            self.zero_after_inhibit = True
            self.reentry = None
            self.requested, self.limited, self.limited_body = requested, limited, body
            self.requested_body = (0., 0.)
            if self.command_at is not None or self.state in ACTIVE:
                self.begin_stop('NORMAL_ZERO')
            return
        if (self.stationary_only or self.state not in (*ACTIVE, State.READY)
                or sample.stamp <= self.source_cutoff + CLOCK_OFFSET_NS
                or self.state == State.READY and self.command_at is None and not self.stop_verified):
            return
        self.requested, self.limited, self.limited_body = requested, limited, body
        self.requested_body = (sample.components[0], sample.components[5])
        if any(raw and abs(rpm) < MIN_ACTIVE_RPM for raw, rpm in zip(requested, limited)):
            if not self.low_inhibited:
                self.report(f'LOW_SPEED_INHIBITED body={body} limited_rpm={limited}')
            self.low_inhibited = True
            self.zero_after_inhibit = False
            self.reentry = None
            if self.command_at is not None or self.state in ACTIVE:
                self.begin_stop('LOW_SPEED_INHIBITED')
            return
        if self.low_inhibited and not self.readmit(sample.stamp):
            return
        if self.state in ACTIVE and directions(self.sent) != directions(limited):
            self.begin_stop('DIRECTION_OR_DRIVEN_WHEEL_CHANGE')
            return
        self.command_at = now - age / NS

    def send_velocity(self, starting):
        # Q and ARM_CONT are serial transactions. Take the depth-one sample again
        # before V, including a zero or a direction change received during Q.
        if self.refresh_command is not None:
            self.refresh_command()
        start = self.now()
        previous_send = self.last_send
        command_age = (self.wall_ns() - self.command_stamp_ns) / 1e6
        self.command_to_uart_ms = self.uart_velocity_ms = None
        super().send_velocity(starting)
        if self.last_send != previous_send:
            self.command_to_uart_ms = command_age
            self.uart_velocity_ms = (self.now() - start) * 1000

    def status(self):
        status = super().status()
        linked = self.writer is not None and self.now() < self.link_until
        authorized = (self.writer is not None and not self.stationary_only
                      and self.state in (*ACTIVE, State.READY, State.STOPPING)
                      and self.uart_startup_state == 'LINK_READY' and self.encoder_valid)
        status.update(
            navigation_input='twist_stamped',
            command_frame=self.command_frame,
            status_stamp_ns=self.wall_ns(),
            bridge_mode='stationary' if self.stationary_only else 'navigation',
            command_link_live=linked, last_command_ns=self.command_stamp_ns,
            last_revoke_reason=self.last_revoke_reason, last_revoke_ns=self.last_revoke_ns,
            uart_query_ms=self.uart_query_ms, joint_gap_ms=self.joint_gap_ms,
            loop_interval_ms=self.loop_interval_ms, loop_duration_ms=self.loop_duration_ms,
            uart_velocity_ms=self.uart_velocity_ms, command_dds_ms=self.command_dds_ms,
            command_to_uart_ms=self.command_to_uart_ms,
            automatic_recovery=self.auto_resume,
            estop_monitored=self.estop is not None,
            authority_state=('INHIBITED' if self.state == State.FAULT_LATCHED else
                             'OWNED' if authorized else 'DISABLED'),
            navigation_authorized=authorized, stationary_only=self.stationary_only,
        )
        return status


class ManualBridge(ContinuousBridge):
    """Accept one held direction while its velocity and the Pi laser are live."""

    def __init__(self, uart, *, refresh_command=None, **kwargs):
        super().__init__(uart, source='teleop', **kwargs)
        self.refresh_command = refresh_command
        self.writer = None
        self.press = self.last_press = self.last_sample = 0
        self.last_motion_sample = 0
        self.scan_at = 0
        self.clear = set()
        self.manual_reason = 'Waiting for fresh LiDAR and verified STOP'

    def update_scan(self, stamp, clear):
        self.scan_at, self.clear = stamp, clear

    def scan_fresh(self):
        return 0 <= self.wall_ns() - self.scan_at < SCAN_MAX_AGE_NS

    def update_writer(self, writer):
        if writer != self.writer:
            self.writer = writer
            self.last_press = max(self.last_press, self.wall_ns() + CLOCK_OFFSET_NS)
            if self.command_at is not None:
                self.stop_manual('MANUAL_SOURCE_CHANGED')

    def direction_clear(self, linear):
        direction = int(math.copysign(1, linear)) if linear else 0
        return self.scan_fresh() and direction in self.clear

    def stop_manual(self, reason):
        self.manual_reason = reason
        self.press = 0
        self.requested = self.limited = self.requested_body = self.limited_body = (0., 0.)
        if self.command_at is not None or self.state in ACTIVE:
            self.report(reason)
            self.begin_stop(reason)

    def expire(self):
        if self.command_at is None or self.state == State.FAULT_LATCHED:
            return
        if self.now() - self.command_at >= DEADMAN_S:
            self.stop_manual('MANUAL_COMMAND_EXPIRED')
        elif not self.scan_fresh():
            self.stop_manual('MANUAL_SCAN_EXPIRED')
        elif not self.direction_clear(self.requested_body[0]):
            self.stop_manual('MANUAL_PATH_BLOCKED')

    def ready(self):
        # A Laptop up to one skew bound behind the Pi must be able to press
        # as soon as READY is published and still clear the STOP timestamp.
        return (self.writer is not None and not self.stationary_only and self.state == State.READY
                and self.stop_verified and self.encoder_valid and self.uart_startup_state == 'LINK_READY'
                and self.wall_ns() > self.source_cutoff + 2 * CLOCK_OFFSET_NS)

    def receive(self, sample):
        if self.stationary_only or self.writer is None or sample.gid != self.writer:
            return
        age = self.wall_ns() - sample.stamp + CLOCK_OFFSET_NS
        if not 0 <= age < DEADMAN_NS or sample.stamp <= self.last_sample:
            return
        self.last_sample = sample.stamp
        press = manual_press(sample)
        if press is None:
            self.stop_manual('INVALID_MANUAL_COMMAND')
            return
        if not any(sample.components):
            self.last_press = max(self.last_press, press)
            self.stop_manual('MANUAL_RELEASED')
            return

        body = (sample.components[0], sample.components[5])
        if press != self.press:
            if press <= self.last_press:
                return
            self.last_press = press
            if self.press or not self.ready() or press <= self.source_cutoff + CLOCK_OFFSET_NS:
                self.stop_manual('MANUAL_WAIT_FOR_STOP')
                return
        else:
            if (sample.stamp - self.last_motion_sample >= DEADMAN_NS
                    or self.state in ACTIVE and self.now() - self.last_send >= DEADMAN_S):
                self.stop_manual('MANUAL_COMMAND_EXPIRED')
                return
            if body != self.requested_body:
                self.stop_manual('MANUAL_DIRECTION_CHANGED')
                return
        if not self.direction_clear(body[0]):
            self.stop_manual('MANUAL_SCAN_EXPIRED' if not self.scan_fresh() else 'MANUAL_PATH_BLOCKED')
            return

        requested, limited, limited_body = self.limits.targets(sample.components)
        if any(raw and abs(rpm) < MIN_ACTIVE_RPM for raw, rpm in zip(requested, limited)):
            self.stop_manual('LOW_SPEED_INHIBITED')
            return
        self.requested, self.limited, self.limited_body = requested, limited, limited_body
        self.requested_body = body
        self.press = press
        self.last_motion_sample = sample.stamp
        self.command_at = self.now() - age / NS
        self.manual_reason = 'Manual hold active'

    def send_velocity(self, starting):
        # A newer ROS command can arrive during synchronous UART ARM_CONT or Q.
        if self.refresh_command is not None:
            self.refresh_command()
        super().send_velocity(starting)

    def status(self):
        status = super().status()
        ready = self.ready() and self.command_at is None and self.scan_fresh() and bool(self.clear)
        active = self.command_at is not None and self.state not in (State.STOPPING, State.FAULT_LATCHED)
        status.update(
            status_stamp_ns=self.wall_ns(),
            bridge_mode='stationary' if self.stationary_only else 'manual',
            manual_ready=ready, manual_active=active,
            manual_reason=('Manual control ready' if ready and self.manual_reason != 'MANUAL_PATH_BLOCKED'
                           else self.manual_reason),
            authority_state=('INHIBITED' if self.state == State.FAULT_LATCHED else
                             'OWNED' if ready or active else 'DISABLED'),
            uart_query_ms=self.uart_query_ms, joint_gap_ms=self.joint_gap_ms,
            stationary_only=self.stationary_only,
        )
        return status


def run(port, library, stationary_only, estop_gpio, manual=False, auto_resume=False):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import get_rmw_implementation_identifier
    from sensor_msgs.msg import JointState, LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    if get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp':
        raise RuntimeError('Motor command metadata requires rmw_fastrtps_cpp')
    stopping = False

    def stop_requested(_signal, _frame):
        nonlocal stopping
        stopping = True

    # A launch supervisor can send a second signal during UART STOP verification.
    # Keep the handler installed through serial cleanup and finish the bounded STOP.
    signal.signal(signal.SIGINT, stop_requested)
    signal.signal(signal.SIGTERM, stop_requested)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    node = rclpy.create_node(BRIDGE_NODE)
    executor.add_node(node)
    reader_node = rclpy.create_node('amr_motor_velocity_reader')
    try:
        estop = EstopContact(estop_gpio) if estop_gpio else None
        topic, source = (MANUAL_TOPIC, MANUAL_NODE) if manual else (MOTOR_TOPIC, SOURCE_NODE)
        reader = VelocityReader(reader_node, TwistStamped, topic, library, stamped=True)
        joint_pub = node.create_publisher(JointState, '/joint_states', joint_state_qos())
        status_pub = node.create_publisher(String, STATUS_TOPIC, status_qos(publisher=True))
        with exclusive_uart(port) as uart:
            def read_command(*, check_writer=True):
                try:
                    if check_writer:
                        previous = None if manual else bridge.writer
                        bridge.update_writer(endpoint(reader_node, topic, source, previous=previous))
                    sample = reader.read()
                    if sample:
                        bridge.receive(sample)
                except (RuntimeError, OSError) as exc:
                    bridge.latch(str(exc))
            if manual:
                bridge = ManualBridge(uart, stationary_only=stationary_only, estop=estop,
                                      refresh_command=read_command)
                buffer = Buffer()
                listener = TransformListener(buffer, node, spin_thread=False)

                def read_scan(message):
                    stamp = scan_stamp(message)
                    clear = set()
                    if 0 < stamp <= bridge.wall_ns():
                        try:
                            transform = buffer.lookup_transform('base_link', 'laser_frame',
                                                                rclpy.time.Time()).transform
                            clear = safe_directions(message, transform)
                        except TransformException:
                            pass
                    bridge.update_scan(stamp, clear)

                node.create_subscription(LaserScan, '/scan', read_scan, qos_profile_sensor_data)
            else:
                bridge = NavigationBridge(uart, stationary_only=stationary_only, estop=estop,
                                          auto_resume=auto_resume,
                                          refresh_command=lambda: read_command(check_writer=False))

            def tick():
                tick_started = time.monotonic()
                if bridge.last_loop_started is not None:
                    bridge.loop_interval_ms = (tick_started - bridge.last_loop_started) * 1000
                bridge.last_loop_started = tick_started
                read_command()
                previous = bridge.feedback
                bridge.tick()
                feedback = bridge.feedback
                if feedback is not previous and bridge.encoder_valid:
                    stamp = bridge.feedback_stamp_ns
                    if bridge.last_joint_ns and stamp > bridge.last_joint_ns:
                        bridge.joint_gap_ms = (stamp - bridge.last_joint_ns) / 1e6
                    bridge.last_joint_ns = stamp
                    msg = JointState()
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, NS)
                    msg.name = ['left_wheel_joint', 'right_wheel_joint']
                    msg.position = [ticks * 2 * math.pi / CPR for ticks in feedback.ticks]
                    msg.velocity = [rpm * 2 * math.pi / 60 for rpm in feedback.measured]
                    joint_pub.publish(msg)
                status_pub.publish(String(data=json.dumps(bridge.status(), allow_nan=False)))
                bridge.loop_duration_ms = (time.monotonic() - tick_started) * 1000

            try:
                bridge.start()
                print(f'UART startup complete. Stationary-only={stationary_only}', flush=True)
                node.create_timer(LOOP_PERIOD_S, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
                while rclpy.ok() and not stopping:
                    executor.spin_once(timeout_sec=.10)
            finally:
                stopped = bridge.shutdown(stationary=True)
            return int(not stopped)
    finally:
        executor.shutdown()
        reader_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--library', required=True)
    parser.add_argument('--stationary-only', action='store_true')
    parser.add_argument('--estop-gpio', help='Monitored active-high E-stop safety contact, /dev/gpiochipN:offset')
    parser.add_argument('--manual', action='store_true')
    parser.add_argument('--auto-resume', action='store_true')
    args = parser.parse_args()
    if args.auto_resume and args.manual:
        parser.error('--auto-resume requires Navigation')
    raise SystemExit(run(args.port, args.library, args.stationary_only, args.estop_gpio,
                         args.manual, args.auto_resume))
