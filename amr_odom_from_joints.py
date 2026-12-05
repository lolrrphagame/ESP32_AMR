
#!/usr/bin/env python3
"""Phase 4K: odometry from ROS 2 /joint_states.
READ-ONLY. Does not open UART or control motors.
"""

import math
import time

import rclpy

from amr_ground_protocol import NS, joint_state_qos, metadata_executor
from amr_diagnostics import dds_timing, emit_best_effort, optional_log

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
        self.diag = optional_log(self.get_name())
        self.last_callback_monotonic_ns = 0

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
        common = {}
        if self.diag:
            callback_start_mono, callback_start_wall = time.monotonic_ns(), time.time_ns()
            timing = dds_timing(metadata, callback_start_wall)
            header_stamp_ns = msg.header.stamp.sec * NS + msg.header.stamp.nanosec
            callback_interval_ms = ((callback_start_mono - self.last_callback_monotonic_ns) / 1e6
                                    if self.last_callback_monotonic_ns else None)
            self.last_callback_monotonic_ns = callback_start_mono
            common = dict(**timing, encoder_measurement_timestamp_ns=None,
                          joint_state_header_timestamp_ns=header_stamp_ns,
                          encoder_measurement_timestamp_available=False,
                          encoder_timestamp_semantics=(
                              'Pi Q-response parse time copied into JointState header; firmware has no sample timestamp'),
                          joint_callback_start_wall_ns=callback_start_wall,
                          joint_callback_start_monotonic_ns=callback_start_mono,
                          joint_callback_interval_ms=callback_interval_ms,
                          joint_names=list(msg.name), process_instance=self.diag.instance)
        try:
            li = msg.name.index('left_wheel_joint')
            ri = msg.name.index('right_wheel_joint')
            left = float(msg.position[li])
            right = float(msg.position[ri])
        except (ValueError, IndexError, TypeError):
            self.get_logger().warning(
                'Invalid wheel joint data'
            )
            self.log_sample('odometry_sample', **common, outcome='dropped',
                            cause_code='INVALID_ENCODER_FEEDBACK',
                            rejection_reason='missing or malformed wheel joint positions')
            return

        if not (math.isfinite(left) and math.isfinite(right)):
            self.log_sample('odometry_sample', **common, outcome='dropped',
                            cause_code='INVALID_ENCODER_FEEDBACK',
                            left_position_rad=left, right_position_rad=right,
                            rejection_reason='non-finite encoder position')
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
            if self.diag:
                self.log_sample('odometry_sample', **common, outcome='baseline',
                                cause_code='INITIAL_ENCODER_BASELINE', left_position_rad=left,
                                right_position_rad=right, encoder_rebaseline=True,
                                zero_velocity_reason='initial baseline; no interval to integrate',
                                odometry_integration_dt_s=None,
                                odometry_publish_timestamp_ns=self.last_publish_metrics['odom_wall_ns'],
                                tf_publish_timestamp_ns=self.last_publish_metrics['tf_wall_ns'])
            return

        pl, pr, pt = self.prev
        dt = t - pt

        dl_rad = left - pl
        dr_rad = right - pr

        if dt <= 0.0:
            cause = 'DUPLICATE_JOINT_SAMPLE' if dt == 0.0 else 'OUT_OF_ORDER_JOINT_SAMPLE'
            if self.diag:
                self.log_sample('odometry_sample', **common, outcome='dropped', cause_code=cause,
                                left_position_rad=left, right_position_rad=right,
                                encoder_position_delta_rad=[dl_rad, dr_rad],
                                odometry_integration_dt_s=dt,
                                rejection_reason='sample timestamp did not advance from integration baseline')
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
            cause = 'ENCODER_GAP' if dt > 1.0 else 'ENCODER_REBASELINE_LARGE_DELTA'
            if self.diag:
                self.log_sample('odometry_sample', **common, outcome='rebaselined', cause_code=cause,
                                left_position_rad=left, right_position_rad=right,
                                encoder_position_delta_rad=[dl_rad, dr_rad],
                                odometry_integration_dt_s=dt, encoder_rebaseline=True,
                                zero_velocity_reason='sample gap or encoder delta rejected',
                                odometry_publish_timestamp_ns=self.last_publish_metrics['odom_wall_ns'],
                                tf_publish_timestamp_ns=self.last_publish_metrics['tf_wall_ns'])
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

        linear, angular = ds / dt, dtheta / dt
        self.publish(stamp, linear, angular)
        if self.diag:
            self.log_sample('odometry_sample', **common, outcome='integrated', cause_code='ODOMETRY_INTEGRATED',
                            left_position_rad=left, right_position_rad=right,
                            encoder_position_delta_rad=[dl_rad, dr_rad],
                            odometry_integration_dt_s=dt, delta_distance_m=ds,
                            delta_heading_rad=dtheta, linear_velocity_mps=linear,
                            angular_velocity_rps=angular, encoder_rebaseline=False,
                            odometry_publish_timestamp_ns=self.last_publish_metrics['odom_wall_ns'],
                            tf_publish_timestamp_ns=self.last_publish_metrics['tf_wall_ns'])

    def log_sample(self, event, **fields):
        if self.diag is None:
            return
        fields.setdefault('joint_callback_end_wall_ns', time.time_ns())
        fields.setdefault('joint_callback_end_monotonic_ns', time.monotonic_ns())
        start = fields.get('joint_callback_start_monotonic_ns')
        end = fields['joint_callback_end_monotonic_ns']
        if start is not None:
            fields['odometry_callback_duration_ms'] = (end - start) / 1e6
        emit_best_effort(self.diag, event, **fields)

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

        odom_start = time.monotonic_ns() if self.diag else None
        self.pub.publish(odom)
        if self.diag:
            odom_end = time.monotonic_ns()
            odom_wall = time.time_ns()

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'

        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = z
        tf.transform.rotation.w = w

        tf_start = time.monotonic_ns() if self.diag else None
        self.tf_pub.sendTransform(tf)
        if self.diag:
            tf_end = time.monotonic_ns()
            tf_wall = time.time_ns()
            self.last_publish_metrics = dict(odom_wall_ns=odom_wall, tf_wall_ns=tf_wall,
                                             odometry_publish_duration_ms=(odom_end - odom_start) / 1e6,
                                             tf_publish_duration_ms=(tf_end - tf_start) / 1e6)
            emit_best_effort(
                self.diag, 'odometry_published', encoder_measurement_timestamp_ns=None,
                joint_state_header_timestamp_ns=stamp.sec * NS + stamp.nanosec,
                encoder_measurement_timestamp_available=False,
                encoder_timestamp_semantics=(
                    'Pi Q-response parse time copied into JointState header; firmware has no sample timestamp'),
                odometry_publish_timestamp_ns=odom_wall,
                tf_publish_timestamp_ns=tf_wall,
                odometry_publish_duration_ms=self.last_publish_metrics['odometry_publish_duration_ms'],
                tf_publish_duration_ms=self.last_publish_metrics['tf_publish_duration_ms'],
                linear_velocity_mps=linear, angular_velocity_rps=angular,
                process_instance=self.diag.instance)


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
        if node.diag:
            node.diag.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
