#!/usr/bin/env python3
"""Pi Nav2 motor bridge using one ROS domain and the V3.3 UART protections."""
import argparse
import json
import math
import secrets
import signal
from types import SimpleNamespace

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, CommandStamp, DDSAgeError, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, telemetry_qos)
from amr_navigation_link import BRIDGE_NODE, MOTOR_TOPIC, SOURCE_NODE, EstopContact, VelocityReader, endpoint
from amr_ros2_bridge_v3 import CPR, DEADMAN_S, LOOP_PERIOD_S, MIN_ACTIVE_RPM, ProtocolError, State, directions
from amr_ros2_bridge_v3_1 import exclusive_uart
from amr_ros2_bridge_v3_2 import ACTIVE
from amr_ros2_bridge_v3_3 import BridgeV33


class NavigationBridge(BridgeV33):
    def __init__(self, uart, *, stationary_only=False, estop=None, manual=False, auto_resume=False, **kwargs):
        # Reuse the continuous UART path, startup proof and RPM limiting.
        self.expected_source = 'teleop' if manual else 'nav2'
        super().__init__(uart, commissioning=None if stationary_only else 'ground',
                         source=None if stationary_only else self.expected_source, **kwargs)
        self.stationary_only = stationary_only
        if auto_resume and estop is None:
            raise ValueError('Automatic recovery requires a verified E-stop input')
        self.estop = estop
        self.auto_resume = auto_resume
        self.feedback_stop_ns = 0
        self.last_revoke_reason = None
        self.uart_query_ms = None
        self.joint_gap_ms = None
        self.last_joint_ns = 0
        self.feedback_neutral_required = False
        self.epoch = secrets.token_hex(16)
        self.writer = None
        self.link_until = None
        self.motion_until = None
        self.last_publication = 0

    def check_session(self):
        # Continuous navigation uses the per-command deadman and feedback deadline.
        pass

    def query(self):
        start = self.now()
        try:
            return super().query()
        finally:
            self.uart_query_ms = (self.now() - start) * 1000

    def revoke(self, reason):
        self.last_revoke_reason = reason
        self.report(reason)
        self.epoch = secrets.token_hex(16)
        self.link_until = self.motion_until = None
        self.last_source = self.last_publication = 0
        self.low_inhibited = False
        if self.command_at is not None or self.state in ACTIVE:
            self.begin_stop(reason)

    def latch(self, reason):
        super().latch(reason)
        self.command_at = self.motion_until = None

    def expire(self):
        if self.state == State.FAULT_LATCHED:
            return
        now = self.now()
        if ((self.link_until is not None and now >= self.link_until)
                or (self.command_at is not None and now - self.command_at >= DEADMAN_S)):
            self.revoke('NAVIGATION_COMMAND_EXPIRED')
        elif self.motion_until is not None and now >= self.motion_until:
            self.feedback_stop_ns = self.wall_ns()
            self.feedback_neutral_required = True
            self.report(f'NAVIGATION_FEEDBACK_EXPIRED uart_query_ms={self.uart_query_ms} '
                        f'joint_gap_ms={self.joint_gap_ms}')
            self.begin_stop('NAVIGATION_FEEDBACK_EXPIRED')

    def check_estop(self):
        if self.estop is not None and not self.estop.healthy():
            self.latch('E-stop contact opened or changed state')
        return self.state != State.FAULT_LATCHED

    def update_writer(self, writer):
        if writer != self.writer:
            if self.writer is not None:
                self.revoke('NAVIGATION_WRITER_CHANGED')
            self.writer = writer

    def receive(self, sample):
        self.expire()
        if self.writer is None or sample.gid != self.writer:
            return
        wall = self.wall_ns()
        try:
            dds = DDSStamp.read(sample.info, wall, remote=True)
            header = SimpleNamespace(frame_id=sample.frame, stamp=SimpleNamespace(
                sec=sample.stamp // NS, nanosec=sample.stamp % NS))
            stamp = CommandStamp.from_header(header)
            age = wall - stamp.source_ns + CLOCK_OFFSET_NS
            if (stamp.session != self.epoch or stamp.activation != self.epoch
                    or stamp.source != self.expected_source or stamp.health_until_ns is None
                    or dds.source <= self.last_publication
                    or not stamp.source_ns <= stamp.receipt_ns <= dds.source
                    or not 0 <= age < DEADMAN_NS):
                return
            requested, limited, body = self.limits.targets(sample.components)
        except DDSAgeError:
            return
        except (AuthorityError, ValueError):
            self.revoke('INVALID_NAVIGATION_COMMAND')
            return
        now = self.now()
        self.last_publication = dds.source
        connected = self.link_until is not None
        moving = any(sample.components)
        if moving and stamp.source_ns <= self.last_source:
            return
        if moving:
            self.last_source = stamp.source_ns
        # An epoch must first receive a fresh neutral sample before it can move.
        if moving and (not connected or self.feedback_neutral_required):
            return
        self.link_until = now + (DEADMAN_NS - age) / NS
        if self.stationary_only or self.state not in (*ACTIVE, State.READY):
            return
        self.requested, self.limited, self.limited_body = requested, limited, body
        self.requested_body = (sample.components[0], sample.components[5])
        if not moving:
            if stamp.source_ns > self.feedback_stop_ns + CLOCK_OFFSET_NS:
                self.feedback_neutral_required = False
            self.motion_until = None
            self.zero_after_inhibit = True
            self.reentry = None
            if self.command_at is not None or self.state in ACTIVE:
                self.begin_stop('NORMAL_ZERO')
            return
        remaining = stamp.health_until_ns - wall - CLOCK_OFFSET_NS
        if remaining <= 0 or stamp.source_ns <= self.source_cutoff + CLOCK_OFFSET_NS:
            return
        if any(raw and abs(rpm) < MIN_ACTIVE_RPM for raw, rpm in zip(requested, limited)):
            if not self.low_inhibited:
                self.report(f'LOW_SPEED_INHIBITED body={body} limited_rpm={limited}')
            self.low_inhibited = True
            self.zero_after_inhibit = False
            self.reentry = None
            if self.state in ACTIVE or self.command_at is not None:
                self.begin_stop('LOW_SPEED_INHIBITED')
            return
        if self.low_inhibited and not self.readmit(stamp.source_ns):
            return
        if self.state in ACTIVE and directions(self.sent) != directions(limited):
            self.begin_stop('DIRECTION_OR_DRIVEN_WHEEL_CHANGE')
            return
        self.command_at = now - age / NS
        self.motion_until = now + remaining / NS

    def begin_stop(self, reason='PREFLIGHT'):
        self.motion_until = None
        super().begin_stop(reason)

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
        linked = self.link_until is not None and self.now() < self.link_until
        status.update(
            command_epoch=self.epoch,
            status_stamp_ns=self.wall_ns(),
            bridge_mode=('stationary' if self.stationary_only else
                         'manual' if self.expected_source == 'teleop' else 'navigation'),
            command_link_live=linked,
            feedback_stop_ns=self.feedback_stop_ns,
            last_revoke_reason=self.last_revoke_reason,
            uart_query_ms=self.uart_query_ms, joint_gap_ms=self.joint_gap_ms,
            scan_resume_allowed=self.auto_resume and self.estop is not None and self.state != State.FAULT_LATCHED,
            authority_state=('INHIBITED' if self.state == State.FAULT_LATCHED else
                             'OWNED' if linked and not self.stationary_only else 'DISABLED'),
            navigation_authorized=(linked
                                   and self.state in (*ACTIVE, State.READY, State.STOPPING)
                                   and self.uart_startup_state == 'LINK_READY'
                                   and self.encoder_valid
                                   and (self.state in (*ACTIVE, State.STOPPING) or status['stationary_ready'])
                                   and not self.stationary_only),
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
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    if get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp':
        raise RuntimeError('Navigation command metadata requires rmw_fastrtps_cpp')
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
        reader = VelocityReader(reader_node, TwistStamped, MOTOR_TOPIC, library, stamped=True)
        joint_pub = node.create_publisher(JointState, '/joint_states', telemetry_qos())
        status_pub = node.create_publisher(String, STATUS_TOPIC, telemetry_qos())
        with exclusive_uart(port) as uart:
            bridge = NavigationBridge(uart, stationary_only=stationary_only, estop=estop, manual=manual,
                                      auto_resume=auto_resume)

            def tick():
                try:
                    bridge.update_writer(endpoint(reader_node, MOTOR_TOPIC, SOURCE_NODE))
                    sample = reader.read()
                    if sample:
                        bridge.receive(sample)
                except (RuntimeError, OSError) as exc:
                    bridge.latch(str(exc))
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
    if args.auto_resume and (not args.estop_gpio or args.manual):
        parser.error('Automatic recovery requires Navigation and --estop-gpio')
    raise SystemExit(run(args.port, args.library, args.stationary_only, args.estop_gpio,
                         args.manual, args.auto_resume))
