#!/usr/bin/env python3
"""Phase 4L.1 UART bridge for ROS 2 Humble and supervised raised-wheel testing."""
import argparse
import json
import math
import sys
import time

from amr_motor_uart import (
    CPR, WHEEL_RADIUS_M, WHEEL_SEPARATION_M, UART_BAUD, UART_TIMEOUT_S,
    LOOP_PERIOD_S, DEADMAN_S, SESSION_MAX_S, SESSION_STOP_MARGIN_S, MAX_LINEAR_MPS,
    MAX_ANGULAR_RPS, MAX_WHEEL_RPM, MIN_ACTIVE_RPM, RAMP_RPM_PER_S, SETTLE_S,
    SETTLE_TIMEOUT_S, STATIONARY_RPM, BENCH_TOPIC, VERSION_REPLY, ZERO,
    State, ProtocolError, Uart, Feedback, wheel_targets,
    directions, MotorDrive,
)


class GuardedBridge(MotorDrive):
    def query(self):
        self.feedback = Feedback.parse(self.uart.exchange('Q', 'STATUS ', prefix=True))
        self.feedback_at = self.now()
        return self.feedback

    def check_feedback(self, *, armed=None, running=None):
        feedback = self.feedback
        if feedback.fault:
            raise ProtocolError(f'firmware fault {feedback.reason}')
        identity = feedback.boot, feedback.counters
        if identity != self.baseline:
            raise ProtocolError('firmware reset or fault counters changed')
        if armed is not None and feedback.armed != armed:
            raise ProtocolError('unexpected firmware arm state')
        if running is not None and feedback.running != running:
            raise ProtocolError('unexpected firmware run state')
        if self.bench and feedback.armed and feedback.mode != 'CONT':
            raise ProtocolError('firmware armed in unexpected mode')

    def start(self):
        try:
            feedback = self.query()
            if feedback.boot is not None:
                self.uart.exchange('VER', VERSION_REPLY)
                self.protocol = 3
            if self.bench and self.protocol != 3:
                raise ProtocolError('continuous-mode firmware capability missing')
            self.baseline = feedback.boot, feedback.counters
            self.check_feedback(armed=False, running=False)
            if self.bench:
                self.begin_stop()
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))

    def command(self, components, source_ns):
        if self.state not in (State.READY, State.RUNNING):
            return
        try:
            self.check_session()
            if self.state == State.RUNNING:
                self.require_fresh()
            # The publisher's stamp cuts off messages sent before READY, even if the
            # executor takes them after the blocking STOP/settle transition.
            received_wall = self.wall_ns()
            age = (received_wall - source_ns) / 1e9
            if source_ns <= max(self.source_cutoff, self.last_source) or not 0 <= age < DEADMAN_S:
                return
            self.last_source = source_ns
            self.requested = self.limited = ZERO
            self.requested, self.limited = wheel_targets(components)
            if any(0 < abs(rpm) < MIN_ACTIVE_RPM for rpm in self.limited):
                raise ValueError('unsupported wheel RPM below 5 RPM after limiting')
            if self.limited == ZERO and self.state == State.READY and self.command_at is None:
                return
            if (self.limited == ZERO or
                    (self.state == State.RUNNING and directions(self.sent) != directions(self.limited))):
                self.begin_stop()
                return
            self.command_at = self.now() - age
        except (ValueError, RuntimeError, OSError) as exc:
            self.latch(str(exc))

    def send_velocity(self, starting):
        self.check_session()
        super().send_velocity(starting)

    def check_session(self):
        if (self.session_deadline is not None and
                self.now() + SESSION_STOP_MARGIN_S >= self.session_deadline):
            raise ProtocolError('15-second bench session limit reached')

    def tick(self):
        try:
            if self.state != State.FAULT_LATCHED:
                self.check_session()
            if self.state == State.RUNNING:
                self.require_fresh()
            self.query()
            if self.state == State.FAULT_LATCHED:
                return
            running = self.state == State.RUNNING
            self.check_feedback(armed=running, running=running)
            if self.state == State.STOPPING:
                self.settle()
            elif running:
                self.send_velocity(starting=False)
            elif self.state == State.READY and self.command_at is not None:
                self.require_fresh()
                if not self.feedback.stationary:
                    raise ProtocolError('wheels moved before arming')
                self.check_session()
                if self.session_deadline is None:
                    self.session_deadline = self.now() + SESSION_MAX_S
                self.uart.exchange('ARM_CONT', 'OK ARMED CONT')
                self.query()
                self.check_feedback(armed=True, running=False)
                self.send_velocity(starting=True)
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))


def run_ros(port_name, bench):
    import fcntl
    import termios

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.clock import Clock, ClockType
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    import serial
    from std_msgs.msg import String

    port = node = bridge = None
    result = 0
    rclpy.init()
    try:
        node = rclpy.create_node('amr_serial_bridge')
        joint_pub = node.create_publisher(JointState, '/joint_states', 10)
        status_pub = node.create_publisher(String, '/amr_bridge/status', 10)
        port = serial.Serial(port_name, UART_BAUD, timeout=0.004, write_timeout=0.025,
                             exclusive=True)
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        bridge = GuardedBridge(Uart(port), bench=bench)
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
                msg.velocity = [rpm * 2 * math.pi / 60.0 for rpm in feedback.measured]
                joint_pub.publish(msg)
            status_pub.publish(String(data=json.dumps(bridge.status(), allow_nan=False)))

        def on_command(msg):
            twist = msg.twist
            components = (twist.linear.x, twist.linear.y, twist.linear.z,
                          twist.angular.x, twist.angular.y, twist.angular.z)
            stamp = msg.header.stamp
            if stamp.nanosec < 10**9:
                bridge.command(components, stamp.sec * 10**9 + stamp.nanosec)

        if bench:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE,
                             lifespan=Duration(seconds=DEADMAN_S))
            node.create_subscription(TwistStamped, BENCH_TOPIC, on_command, qos)
        node.create_timer(LOOP_PERIOD_S, loop, clock=Clock(clock_type=ClockType.STEADY_TIME))
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, OSError) as exc:
        print(f'Bridge stopped: {exc}', file=sys.stderr, flush=True)
        result = 1
    finally:
        try:
            if bridge is not None and not bridge.shutdown():
                result = 1
        finally:
            if port is not None:
                port.close()
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/serial0')
    parser.add_argument('--continuous-bench', action='store_true',
                        help='enable supervised motion with both wheels securely raised')
    args = parser.parse_args()
    if args.continuous_bench:
        if not sys.stdin.isatty():
            print('Bench mode requires an interactive operator confirmation.', file=sys.stderr)
            return 1
        try:
            answer = input('Securely raise both wheels and verify the physical motor cutoff. '
                           'Type WHEELS_UP to enable this bench session: ')
        except (EOFError, KeyboardInterrupt):
            return 1
        if answer.strip() != 'WHEELS_UP':
            return 1
    try:
        return run_ros(args.port, args.continuous_bench)
    except ImportError as exc:
        print(f'Bridge dependency unavailable: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
