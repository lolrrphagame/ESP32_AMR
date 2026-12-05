#!/usr/bin/env python3
"""ROS 2 Humble bench bridge and offline Nav2 Twist monitor for Phase 4L.6A."""
import argparse
from contextlib import contextmanager
from dataclasses import asdict, dataclass, replace
from enum import Enum
import json
import math
import sys
import time

from amr_ros2_bridge_v3 import (
    BENCH_TOPIC, CPR, DEADMAN_S, LOOP_PERIOD_S, MAX_WHEEL_RPM, MIN_ACTIVE_RPM,
    SESSION_MAX_S, SETTLE_S, SETTLE_TIMEOUT_S, STATIONARY_RPM, UART_BAUD,
    VERSION_REPLY, WHEEL_RADIUS_M, ZERO, Feedback, GuardedBridge, ProtocolError,
    State, Uart, directions, wheel_targets,
)

from amr_motor_uart import (LOW_CANDIDATES, MPS_PER_RPM, SYNC_MARGIN_RPM, Mode, MotorFeedback,
                            Transition, exclusive_uart)

LOW_TOPIC = '/amr_bridge/low_speed_cmd_vel'
LOW_CAPABILITIES = 'CAPS PV=3.1 CAP=ARM_LOW,LOW_FIXED_PAIR,LOW_SESSION_15S'
CAPABILITIES_DISABLED = 'CAPS PV=3.1 CAP=NONE'
def twist_components(twist):
    return (twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)


@dataclass(frozen=True)
class Preview:
    disposition: str
    requested_rpm: tuple | None = None
    limited_rpm: tuple | None = None
    effective_abs_rpm_upper_bound: tuple | None = None
    reason: str | None = None


class Nav2Monitor:
    """Pure evaluation of an unstamped Twist with no hardware or ROS subscription."""

    @staticmethod
    def evaluate(twist, previous_rpm=ZERO):
        return Nav2Monitor.evaluate_components(twist_components(twist), previous_rpm)

    @staticmethod
    def evaluate_components(components, previous_rpm=ZERO):
        try:
            requested, limited = wheel_targets(components)
        except ValueError as exc:
            return Preview('INHIBITED', reason=str(exc))
        if not any(components):
            return Preview('STOP', ZERO, ZERO, ZERO)
        if not any(limited):
            return Preview('INHIBITED', requested, limited, reason='nonzero command underflowed')
        # Preserve curvature while reserving firmware trim if the final pair
        # could satisfy the forward sync condition after rounding.
        sync_possible = (min(limited) > 0 and max(limited) >= 6.99999
                         and abs(limited[0] - limited[1]) < 0.05001)
        margin = SYNC_MARGIN_RPM if sync_possible else 0.0
        peak = max(map(abs, limited))
        reserve_scale = min(1.0, (MAX_WHEEL_RPM - margin) / peak)
        limited = tuple(rpm * reserve_scale for rpm in limited)
        upper_bound = tuple(abs(rpm) + margin for rpm in limited)
        if any(0 < abs(rpm) < MIN_ACTIVE_RPM for rpm in limited):
            return Preview('INHIBITED', requested, limited, upper_bound,
                           'wheel target below the normal 5 RPM minimum')
        if previous_rpm != ZERO and directions(previous_rpm) != directions(limited):
            return Preview('STOP_BEFORE_CHANGE', requested, limited, upper_bound,
                           'requires stationary feedback and a new command')
        return Preview('ELIGIBLE_FOR_REVIEW', requested, limited, upper_bound)


class BridgeV31(MotorFeedback, GuardedBridge):
    def start(self):
        try:
            feedback = self.query()
            if feedback.boot is not None:
                self.uart.exchange('VER', VERSION_REPLY)
                self.protocol = 3
                if self.feedback_version == '3.1':
                    capabilities = self.uart.exchange('CAPS', 'CAPS ', prefix=True)
                    if capabilities not in (LOW_CAPABILITIES, CAPABILITIES_DISABLED):
                        raise ProtocolError('unrecognized firmware capability reply')
                    self.protocol = '3.1'
                    self.extended_status = True
                    self.low_capable = capabilities == LOW_CAPABILITIES
            if self.mode == Mode.LOW and not self.low_capable:
                raise ProtocolError('experimental low-speed firmware capability missing')
            if self.bench and self.protocol is None:
                raise ProtocolError('continuous-mode firmware capability missing')
            self.baseline = feedback.boot, feedback.counters
            self.check_feedback(armed=False, running=False)
            if self.bench:
                self.begin_stop()
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))

    def command(self, components, source_ns):
        active = self.state in (Transition.STARTING, State.RUNNING)
        if self.state != State.READY and not active:
            return
        try:
            self.check_session()
            if active:
                self.require_fresh()
            age = (self.wall_ns() - source_ns) / 1e9
            if source_ns <= max(self.source_cutoff, self.last_source) or not 0 <= age < DEADMAN_S:
                return
            self.last_source = source_ns
            self.requested = self.limited = ZERO
            self.requested, self.limited = wheel_targets(components)
            is_stop = not any(components)
            if not is_stop:
                if self.mode == Mode.LOW:
                    # Tolerance covers only the conversion from m/s to RPM.
                    if components[-1] != 0 or not all(
                            math.isclose(rpm, self.low_rpm, abs_tol=1e-9, rel_tol=0)
                            for rpm in self.limited):
                        raise ValueError('unsupported low-speed request for selected RPM and direction')
                    self.limited = (self.low_rpm, self.low_rpm)
                    if self.low_run_consumed and not active:
                        return
                elif self.limited == ZERO or any(0 < abs(rpm) < MIN_ACTIVE_RPM for rpm in self.limited):
                    raise ValueError('unsupported wheel RPM below 5 RPM after limiting')
            if is_stop and not active and self.command_at is None:
                return
            if is_stop or (active and directions(self.sent) != directions(self.limited)):
                self.begin_stop()
                return
            self.command_at = self.now() - age
        except (ValueError, RuntimeError, OSError) as exc:
            self.latch(str(exc))

    def tick(self):
        try:
            if self.state != State.FAULT_LATCHED:
                self.check_session()
            active = self.state in (Transition.STARTING, State.RUNNING)
            if active:
                self.require_fresh()
            self.query()
            if self.state == State.FAULT_LATCHED:
                return
            self.check_feedback(armed=active, running=active)
            if self.state == State.STOPPING:
                self.settle()
            elif active:
                self.send_velocity(starting=False)
            elif self.state == State.READY and self.command_at is not None:
                self.require_fresh()
                if not self.feedback.stationary:
                    raise ProtocolError('wheels moved before arming')
                self.check_session()
                if self.session_deadline is None:
                    self.session_deadline = self.now() + SESSION_MAX_S
                self.stop_verified = False
                if self.mode == Mode.LOW:
                    self.uart.exchange(f'ARM_LOW {self.low_rpm} WHEELS_UP', 'OK ARMED LOW')
                else:
                    self.uart.exchange('ARM_CONT', 'OK ARMED CONT')
                self.query()
                self.check_feedback(armed=True, running=False)
                self.send_velocity(starting=True)
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))


def confirm_bench(mode, signed_rpm=None):
    if not sys.stdin.isatty():
        print('Bench mode requires an interactive operator confirmation.', file=sys.stderr)
        return False
    token = 'WHEELS_UP_LOW_SPEED' if mode == Mode.LOW else 'WHEELS_UP'
    test = f' ({signed_rpm:+d} RPM per wheel)' if mode == Mode.LOW else ''
    try:
        answer = input(f'Secure both raised wheels and verify the physical motor cutoff{test}. '
                       f'Type {token} to proceed: ')
    except (EOFError, KeyboardInterrupt):
        return False
    return answer.strip() == token


def run_ros(port_name, mode, low_rpm=None):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.clock import Clock, ClockType
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    result = 0
    node = None
    rclpy.init()
    try:
        node = rclpy.create_node('amr_serial_bridge')
        joint_pub = node.create_publisher(JointState, '/joint_states', 10)
        status_pub = node.create_publisher(String, '/amr_bridge/status', 10)
        with exclusive_uart(port_name) as uart:
            bridge = BridgeV31(uart, mode, low_rpm)
            try:
                bridge.start()

                def loop():
                    previous = bridge.feedback
                    bridge.tick()
                    feedback = bridge.feedback
                    if feedback is not None and feedback is not previous:
                        msg = JointState()
                        msg.header.stamp = node.get_clock().now().to_msg()
                        msg.name = ['left_wheel_joint', 'right_wheel_joint']
                        msg.position = [ticks * 2 * math.pi / CPR for ticks in feedback.ticks]
                        msg.velocity = [rpm * 2 * math.pi / 60 for rpm in feedback.measured]
                        joint_pub.publish(msg)
                    status_pub.publish(String(data=json.dumps(bridge.status(), allow_nan=False)))

                def on_command(msg):
                    stamp = msg.header.stamp
                    if stamp.nanosec < 10**9:
                        bridge.command(twist_components(msg.twist),
                                       stamp.sec * 10**9 + stamp.nanosec)

                if mode != Mode.READ_ONLY:
                    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.VOLATILE,
                                     lifespan=Duration(seconds=DEADMAN_S))
                    topic = LOW_TOPIC if mode == Mode.LOW else BENCH_TOPIC
                    node.create_subscription(TwistStamped, topic, on_command, qos)
                node.create_timer(LOOP_PERIOD_S, loop, clock=Clock(clock_type=ClockType.STEADY_TIME))
                rclpy.spin(node)
            finally:
                if not bridge.shutdown():
                    result = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, OSError, ImportError) as exc:
        print(f'Bridge stopped: {exc}', file=sys.stderr)
        result = 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial0')
    actions = parser.add_mutually_exclusive_group()
    actions.add_argument('--continuous-bench', action='store_true')
    actions.add_argument('--low-speed-bench', action='store_true')
    actions.add_argument('--monitor-twist', nargs=2, type=float, metavar=('VX', 'WZ'),
                         help='evaluate one candidate Twist offline and exit')
    parser.add_argument('--rpm', type=int, choices=LOW_CANDIDATES)
    parser.add_argument('--direction', choices=('forward', 'reverse'))
    args = parser.parse_args()
    if args.low_speed_bench and (args.rpm is None or args.direction is None):
        parser.error('--low-speed-bench requires --rpm and --direction')
    if not args.low_speed_bench and (args.rpm is not None or args.direction is not None):
        parser.error('--rpm and --direction require --low-speed-bench')
    if args.monitor_twist is not None:
        vx, wz = args.monitor_twist
        preview = Nav2Monitor.evaluate_components((vx, 0., 0., 0., 0., wz))
        print(json.dumps(asdict(preview), allow_nan=False))
        return int(preview.disposition == 'INHIBITED')
    mode = (Mode.LOW if args.low_speed_bench else
            Mode.CONTINUOUS if args.continuous_bench else Mode.READ_ONLY)
    rpm = args.rpm * (-1 if args.direction == 'reverse' else 1) if mode == Mode.LOW else None
    if mode != Mode.READ_ONLY and not confirm_bench(mode, rpm):
        return 1
    try:
        return run_ros(args.port, mode, rpm)
    except ImportError as exc:
        print(f'Bridge dependency unavailable: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
