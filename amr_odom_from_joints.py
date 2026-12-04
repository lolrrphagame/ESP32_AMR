
#!/usr/bin/env python3
"""Phase 4K: odometry from ROS 2 /joint_states.
READ-ONLY. Does not open UART or control motors.
"""

import math
import time

import rclpy

from amr_ground_protocol import NS, joint_state_qos, metadata_executor

from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

RADIUS = 0.0435
SEPARATION = 0.300


class WheelOdom(Node):
    def __init__(self, executor):
        super().__init__('amr_phase4k_wheel_odom')

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.prev = None
        self.previous_sample_ns = 0
        self.last_report = 0.

        self.pub = self.create_publisher(
            Odometry, '/odom', 10
        )

        self.tf_pub = TransformBroadcaster(self)

        self.sub = executor.subscribe(
            self, JointState,
            '/joint_states',
            self.callback,
            joint_state_qos()
        )

        self.get_logger().info(
            'Phase 4K ready: /joint_states -> /odom + TF'
        )

    def callback(self, msg, metadata):
        try:
            li = msg.name.index('left_wheel_joint')
            ri = msg.name.index('right_wheel_joint')
            left = float(msg.position[li])
            right = float(msg.position[ri])
        except (ValueError, IndexError, TypeError):
            self.get_logger().warning(
                'Invalid wheel joint data'
            )
            return

        if not (math.isfinite(left) and math.isfinite(right)):
            return

        # Carry the encoder measurement time through odom and TF, including
        # when DDS delivers an in-flight joint sample late.
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * NS + stamp.nanosec
        t = stamp.sec + stamp.nanosec * 1e-9
        gap = (stamp_ns - self.previous_sample_ns) / 1e6 if self.previous_sample_ns else 0.
        if stamp_ns > self.previous_sample_ns:
            self.previous_sample_ns = stamp_ns
        if metadata:
            source = metadata.get('source_timestamp', 0)
            receipt = metadata.get('received_timestamp', 0)
            wall = time.time_ns()
            now = time.monotonic()
            if (source > 0 and receipt > 0 and now - self.last_report > .5
                    and (gap > 120. or wall - stamp_ns > 120_000_000)):
                self.last_report = now
                self.get_logger().warning(
                    f'Joint timing: sample_gap_ms={gap:.1f}, '
                    f'Pi_publish_ms={(source - stamp_ns) / 1e6:.1f}, '
                    f'DDS_ms={(receipt - source) / 1e6:.1f}, '
                    f'odom_executor_ms={(wall - receipt) / 1e6:.1f}')

        if self.prev is None:
            self.prev = (left, right, t)
            self.publish(stamp, 0.0, 0.0)
            return

        pl, pr, pt = self.prev
        dt = t - pt

        dl_rad = left - pl
        dr_rad = right - pr

        if dt <= 0.0:
            return
        self.prev = (left, right, t)

        # Reject stale samples or unexpected encoder jumps.
        if (dt > 1.0
                or abs(dl_rad) > 2.0
                or abs(dr_rad) > 2.0):
            self.get_logger().warning(
                'Sample gap/reset: re-baselining encoders'
            )
            self.publish(stamp, 0.0, 0.0)
            return

        dl = dl_rad * RADIUS
        dr = dr_rad * RADIUS

        ds = (dl + dr) / 2.0
        dtheta = (dr - dl) / SEPARATION

        mid_heading = self.yaw + dtheta / 2.0

        self.x += ds * math.cos(mid_heading)
        self.y += ds * math.sin(mid_heading)

        self.yaw += dtheta
        self.yaw = math.atan2(
            math.sin(self.yaw),
            math.cos(self.yaw)
        )

        self.publish(stamp, ds / dt, dtheta / dt)

    def publish(self, stamp, linear, angular):
        z = math.sin(self.yaw / 2.0)
        w = math.cos(self.yaw / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = z
        odom.pose.pose.orientation.w = w

        odom.twist.twist.linear.x = linear
        odom.twist.twist.angular.z = angular

        # Provisional covariance, not calibrated.
        for i, v in enumerate(
            [0.05, 0.05, 1e6, 1e6, 1e6, 0.2]
        ):
            odom.pose.covariance[i * 6 + i] = v

        for i, v in enumerate(
            [0.1, 0.1, 1e6, 1e6, 1e6, 0.4]
        ):
            odom.twist.covariance[i * 6 + i] = v

        self.pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'

        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = z
        tf.transform.rotation.w = w

        self.tf_pub.sendTransform(tf)


def main():
    rclpy.init()
    executor = metadata_executor()
    node = WheelOdom(executor)
    executor.add_node(node)

    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
