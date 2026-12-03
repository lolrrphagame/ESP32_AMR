#!/usr/bin/env python3
"""Select the local Manual source and forward its original stamped velocities."""
import argparse
import json
import time

from amr_ground_protocol import CLOCK_OFFSET_NS, DEADMAN_NS, NS, STATUS_TOPIC, command_qos
from amr_navigation_link import (ANGULAR_SPEEDS, BRIDGE_NODE, LINEAR_SPEEDS, NAVIGATION_STATE,
                                 VelocityReader, ZERO_TWIST, endpoint)

INTENT_TOPIC = '/amr/manual_intent'
WEB_INTENT_TOPIC = '/amr/manual_web_intent'
MANUAL_TOPIC = '/amr/manual_cmd_vel'
MANUAL_NODE = 'amr_manual_velocity'
HOLD_NS = 150_000_000


def manual_press(sample):
    """One press ID distinguishes a new human input from the previous hold."""
    prefix, _, value = sample.frame.partition('/')
    if prefix != 'manual' or not value.isascii() or not value.isdecimal() or len(value) > 19:
        return None
    press = int(value)
    if not 0 < press <= sample.stamp:
        return None
    v, _, _, _, _, w = sample.components
    allowed = ((abs(v) in LINEAR_SPEEDS and w == 0.) or (v == 0. and abs(w) in (0., *ANGULAR_SPEEDS)))
    return press if allowed and sample.components == (v, 0., 0., 0., 0., w) else None


class ManualVelocity:
    def __init__(self, node, reader, library, *, mode, web, enabled):
        from geometry_msgs.msg import TwistStamped
        from rclpy.qos import qos_profile_action_status_default
        from std_msgs.msg import String

        self.node, self.mode, self.web, self.enabled = node, mode, web, enabled
        self.writer_name = 'pbl4_web_monitor' if web else 'amr_manual_keyboard'
        intent = WEB_INTENT_TOPIC if web else INTENT_TOPIC
        self.reader = VelocityReader(reader, TwistStamped, intent, library, stamped=True)
        self.command = node.create_publisher(TwistStamped, MANUAL_TOPIC, command_qos())
        self.report = node.create_publisher(String, NAVIGATION_STATE, qos_profile_action_status_default)
        self.twist, self.string = TwistStamped, String
        self.drive = {}
        self.writer = self.bridge_writer = None
        self.press = None
        self.last_press = self.last_intent = 0
        self.last_report = 0.
        node.create_subscription(String, STATUS_TOPIC, self.bridge_status, command_qos())
        node.create_timer(.04, self.tick)

    def bridge_status(self, msg):
        try:
            value = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(value, dict) and type(value.get('status_stamp_ns')) is int:
            self.drive = value

    def publish(self, press, stamp, components):
        msg = self.twist()
        msg.header.frame_id = f'manual/{press}'
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, NS)
        msg.twist.linear.x, msg.twist.angular.z = components[0], components[5]
        self.command.publish(msg)

    def stop(self, wall):
        if self.press is not None:
            self.publish(self.press, wall, ZERO_TWIST)
            self.press = None

    def tick(self):
        wall = time.time_ns()
        bridge = endpoint(self.node, STATUS_TOPIC, BRIDGE_NODE)
        writer = self.reader.local_writer(self.writer_name)
        if (writer, bridge) != (self.writer, self.bridge_writer):
            self.stop(wall)
            self.last_press = wall
            if bridge != self.bridge_writer:
                self.drive = {}
            self.writer, self.bridge_writer = writer, bridge
        drive = self.drive
        live = (bridge is not None
                and -CLOCK_OFFSET_NS <= wall - drive.get('status_stamp_ns', 0) < DEADMAN_NS)
        available = self.enabled and live and writer is not None and drive.get('bridge_mode') == 'manual'
        ready = available and drive.get('manual_ready') is True
        if not available:
            self.stop(wall)

        sample = self.reader.read()
        if (sample is not None and sample.gid == writer and self.last_intent < sample.stamp
                and 0 <= wall - sample.stamp < HOLD_NS):
            press = manual_press(sample)
            if sample.stamp - self.last_intent >= HOLD_NS:
                self.stop(wall)
            self.last_intent = sample.stamp
            if press is None or not any(sample.components) or not available:
                self.stop(wall)
            elif press == self.press:
                self.publish(press, sample.stamp, sample.components)
            elif press > self.last_press:
                self.last_press = press
                if self.press is None and ready:
                    self.press = press
                    self.publish(press, sample.stamp, sample.components)
                else:
                    self.stop(wall)
        elif wall - self.last_intent >= HOLD_NS:
            self.stop(wall)

        now = time.monotonic()
        if now - self.last_report >= .10:
            self.last_report = now
            reason = ('Manual motion inhibited' if not self.enabled else
                      drive.get('manual_reason', 'Waiting for Manual bridge') if writer else
                      f'Waiting for {self.writer_name}')
            self.report.publish(self.string(data=json.dumps(dict(
                ready=False, web_control=False, manual_ready=ready,
                manual_active=available and drive.get('manual_active') is True,
                manual_web=self.web and self.enabled, mode=self.mode, reason=reason,
                drive=drive if live else {}, fault=bool(live and drive.get('fault_latched')),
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
    node = rclpy.create_node(MANUAL_NODE)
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
