#!/usr/bin/env python3
"""Pi motor bridge with separate Manual and Nav2 command admission."""
import argparse
import json
import math
import secrets
import signal
from types import SimpleNamespace

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, CommandStamp, DDSAgeError, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, telemetry_qos)
from amr_manual_safety import SCAN_MAX_AGE_NS, safe_directions, scan_stamp
from amr_manual_velocity import MANUAL_NODE, MANUAL_TOPIC, manual_press
from amr_navigation_link import BRIDGE_NODE, MOTOR_TOPIC, SOURCE_NODE, EstopContact, VelocityReader, endpoint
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
        return status


class NavigationBridge(ContinuousBridge):
    def __init__(self, uart, *, stationary_only=False, estop=None, auto_resume=False, **kwargs):
        super().__init__(uart, source='nav2', stationary_only=stationary_only, estop=estop, **kwargs)
        if auto_resume and estop is None:
            raise ValueError('Automatic recovery requires a verified E-stop input')
        self.auto_resume = auto_resume
        self.feedback_stop_ns = 0
        self.last_revoke_reason = None
        self.last_revoke_ns = 0
        self.feedback_neutral_required = False
        self.epoch = secrets.token_hex(16)
        self.writer = None
        self.link_until = None
        self.motion_until = None
        self.last_publication = 0

    def latch(self, reason):
        super().latch(reason)
        self.motion_until = None

    def revoke(self, reason):
        self.last_revoke_reason = reason
        self.last_revoke_ns = self.wall_ns()
        self.report(reason)
        self.epoch = secrets.token_hex(16)
        self.link_until = self.motion_until = None
        self.last_source = self.last_publication = 0
        self.low_inhibited = False
        if self.command_at is not None or self.state in ACTIVE:
            self.begin_stop(reason)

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
                    or stamp.source != 'nav2' or stamp.health_until_ns is None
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

    def status(self):
        status = super().status()
        linked = self.link_until is not None and self.now() < self.link_until
        status.update(
            command_epoch=self.epoch,
            status_stamp_ns=self.wall_ns(),
            bridge_mode='stationary' if self.stationary_only else 'navigation',
            command_link_live=linked,
            feedback_stop_ns=self.feedback_stop_ns,
            last_revoke_reason=self.last_revoke_reason, last_revoke_ns=self.last_revoke_ns,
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
        joint_pub = node.create_publisher(JointState, '/joint_states', telemetry_qos())
        status_pub = node.create_publisher(String, STATUS_TOPIC, telemetry_qos())
        with exclusive_uart(port) as uart:
            def read_command():
                try:
                    bridge.update_writer(endpoint(reader_node, topic, source))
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
                                          auto_resume=auto_resume)

            def tick():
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
