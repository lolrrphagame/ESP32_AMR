#!/usr/bin/env python3
"""Exclusive local hold-to-drive gate using the existing Pi UART command boundary."""
import argparse
import json
import math
import time

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, CommandStamp, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, command_qos, token_valid)
from amr_navigation_link import (BRIDGE_NODE, MOTOR_TOPIC, SOURCE_NODE, NAVIGATION_STATE,
                                 FeedbackWindow, VelocityReader, ZERO_TWIST, endpoint, valid_pose)

INTENT_TOPIC = '/amr/manual_intent'
HOLD_NS = 150_000_000
FOOTPRINT_RADIUS = .28
STOP_DISTANCE = .10


def collision_free(scan, transform, linear):
    """Check the swept circle for a straight move or the rotation envelope."""
    p, q = transform.translation, transform.rotation
    if not valid_pose(p, q) or abs(q.x) > .01 or abs(q.y) > .01:
        return False
    if math.hypot(p.x, p.y) > .10:
        return False
    sweep = math.copysign(STOP_DISTANCE, linear) if linear else 0.
    horizon = FOOTPRINT_RADIUS + abs(sweep) + math.hypot(p.x, p.y)
    if (scan.range_min >= FOOTPRINT_RADIUS - math.hypot(p.x, p.y)
            or scan.range_max <= horizon or scan.angle_increment > math.radians(5)
            or scan.angle_increment * len(scan.ranges) < math.radians(355)):
        return False
    yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    # Require full angular coverage, including the scan seam and the rear.
    previous = first = None
    for i, value in enumerate(scan.ranges):
        valid = value == math.inf or math.isfinite(value) and scan.range_min <= value <= scan.range_max
        if not valid or value <= 0:
            continue
        angle = scan.angle_min + i * scan.angle_increment + yaw
        if previous is not None and angle - previous > math.radians(5):
            return False
        if first is None:
            first = angle
        previous = angle
        if value <= horizon:
            x = p.x + value * math.cos(angle)
            y = p.y + value * math.sin(angle)
            nearest = max(min(0., sweep), min(max(0., sweep), x))
            if math.hypot(x - nearest, y) <= FOOTPRINT_RADIUS:
                return False
    return first is not None and first + 2 * math.pi - previous <= math.radians(5)


class ManualVelocity:
    def __init__(self, node, reader, library, *, mode, web, enabled):
        from geometry_msgs.msg import TwistStamped
        from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener

        self.node, self.mode, self.web, self.enabled = node, mode, web, enabled
        self.writer_name = 'pbl4_web_monitor' if web else 'amr_manual_keyboard'
        self.reader = VelocityReader(reader, TwistStamped, INTENT_TOPIC, library, stamped=True)
        self.command = node.create_publisher(TwistStamped, MOTOR_TOPIC, command_qos())
        self.report = node.create_publisher(String, NAVIGATION_STATE, qos_profile_action_status_default)
        self.twist, self.string, self.time = TwistStamped, String, Time
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.window = FeedbackWindow(0.)
        self.scan = None
        self.drive = {}
        self.writer = self.epoch = self.bridge_writer = None
        self.samples = None
        self.last_token = None
        self.last_intent = 0
        self.last_report = 0.
        node.create_subscription(LaserScan, '/scan', self.scan_received, qos_profile_sensor_data)
        node.create_subscription(String, STATUS_TOPIC, self.bridge_status, command_qos())
        node.create_timer(.04, self.tick)

    def scan_received(self, msg):
        self.window.scan(msg)
        self.scan = msg if self.window.stamps['scan'] else None

    def bridge_status(self, msg):
        try:
            value = json.loads(msg.data)
        except ValueError:
            return
        if (isinstance(value, dict) and token_valid(value.get('command_epoch'))
                and type(value.get('status_stamp_ns')) is int):
            self.drive = value

    def invalidate(self):
        if self.samples:
            self.samples = None

    def tick(self):
        wall = time.time_ns()
        drive = self.drive
        bridge = endpoint(self.node, STATUS_TOPIC, BRIDGE_NODE)
        writer = self.reader.local_writer(self.writer_name)
        epoch = drive.get('command_epoch')
        live = (bridge is not None
                and -CLOCK_OFFSET_NS <= wall - drive.get('status_stamp_ns', 0) < DEADMAN_NS)
        if (writer, bridge, epoch) != (self.writer, self.bridge_writer, self.epoch):
            self.invalidate()
        self.writer, self.bridge_writer, self.epoch = writer, bridge, epoch
        link_ok = (live and drive.get('navigation_authorized') is True
                   and drive.get('bridge_mode') == 'manual')
        stopped = drive.get('stationary_ready') is True and drive.get('stop_verified') is True
        scan_live = self.scan is not None and wall < self.window.deadline('scan')
        transform = None
        if scan_live:
            from tf2_ros import TransformException
            try:
                transform = self.buffer.lookup_transform(
                    'base_link', 'laser_frame', self.time.from_msg(self.scan.header.stamp)).transform
            except TransformException:
                pass
        ready = self.enabled and link_ok and transform is not None and writer is not None
        if not ready or self.samples and wall - self.samples[2] >= HOLD_NS:
            self.invalidate()
        sample = self.reader.read()
        if sample and sample.gid == writer:
            try:
                dds = DDSStamp.read(sample.info, wall)
            except AuthorityError:
                dds = None
            if dds and dds.source > self.last_intent and 0 <= wall - sample.stamp < HOLD_NS:
                self.last_intent = dds.source
                phase, _, token = sample.frame.partition('/')
                v, _, _, _, _, w = sample.components
                valid = (token_valid(token) and sample.components == (v, 0., 0., 0., 0., w)
                         and ((abs(v) in (.045, .05) and w == 0.) or (v == 0. and abs(w) == .25)))
                if not valid or not ready:
                    self.invalidate()
                elif phase == 'hold' and self.samples and self.samples[:2] == (token, sample.components):
                    self.samples = (token, sample.components, sample.stamp)
                elif phase == 'start' and token != self.last_token:
                    self.last_token = token
                    if self.samples is None and stopped:
                        self.samples = (token, sample.components, sample.stamp)
                    else:
                        self.invalidate()
                else:
                    self.invalidate()
        obstacle = False
        if self.samples and not collision_free(self.scan, transform, self.samples[1][0]):
            obstacle = True
            self.invalidate()
        if live and drive.get('bridge_mode') == 'manual':
            values = self.samples[1] if self.samples else ZERO_TWIST
            stamp = self.samples[2] if self.samples else wall
            health = min(self.window.deadline('scan'), stamp + HOLD_NS) if self.samples else wall
            receipt = time.time_ns()
            msg = self.twist()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(receipt, NS)
            msg.header.frame_id = CommandStamp(epoch, epoch, 'teleop', stamp, receipt, health).frame
            (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z,
             msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z) = values
            self.command.publish(msg)
        now = time.monotonic()
        if now - self.last_report >= .10:
            self.last_report = now
            reason = ('Manual motion inhibited' if not self.enabled else
                      'Obstacle or incomplete LiDAR coverage' if obstacle else
                      'Manual control ready' if ready else 'Waiting for Manual bridge, operator and fresh LiDAR')
            self.report.publish(self.string(data=json.dumps(dict(
                ready=False, web_control=False, manual_ready=ready and stopped,
                manual_active=self.samples is not None, manual_web=self.web and self.enabled,
                mode=self.mode, reason=reason, drive=drive if live else {},
                fault=bool(live and drive.get('fault_latched')),
                sent_monotonic_ns=time.monotonic_ns()))))


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True)
    parser.add_argument('--mode', choices=('teleop', 'mapping'), required=True)
    parser.add_argument('--web-control', action='store_true')
    parser.add_argument('--enable-motion', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node(SOURCE_NODE)
    reader = rclpy.create_node('amr_manual_intent_reader')
    try:
        ManualVelocity(node, reader, args.library, mode=args.mode, web=args.web_control,
                       enabled=args.enable_motion)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        reader.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
