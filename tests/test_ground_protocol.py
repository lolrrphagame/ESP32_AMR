"""Direct regression coverage for amr_ground_protocol.py's standalone clock-proof
and command-stamp logic.

Extracted from test_amr_ground_control.py and test_amr_link_diagnostics.py, both
removed as part of the legacy cleanup: the rest of those files tested BridgeV32
(amr_ros2_bridge_v3_2.py), CommandAdapter/DiagnosticBridge
(tools/amr_cmd_vel_adapter.py, tools/amr_link_diagnostics.py), LinkMetrics
(amr_link_metrics.py) and CommissioningRun (tools/amr_ground_commissioning.py) --
the retired ground-control/commissioning bridge family and its bench tooling,
none of which amr_navigation_bridge.py or amr_wheel_drive.py use. The classes
below were the only parts of those two files exercising amr_ground_protocol.py
directly, with no legacy class involved.
"""
import os
import time
import types
import unittest
from unittest.mock import patch

from amr_ground_protocol import (
    DEADMAN_NS, NS, AuthorityError, CommandStamp, DDSStamp, clock_proven, command_qos,
    joint_state_qos, metadata_executor, status_qos,
)

ACTIVATION = '1' * 32


def dds(source, received=None, gid=None):
    data = {'source_timestamp': source, 'received_timestamp': source if received is None else received}
    if gid is not None:
        data['publisher_gid'] = gid
    return data


class ClockProofAndStampTest(unittest.TestCase):
    def setUp(self):
        self.session = 'a' * 32

    def test_four_timestamp_clock_bound(self):
        n = NS * 2
        self.assertTrue(clock_proven(n, n + 3, n + 4, n + 5))
        self.assertFalse(clock_proven(n, n + 25_000_000, n + 25_000_001, n + 5_000_000))
        self.assertFalse(clock_proven(n, n + 3, n + 1, n + 5))
        with self.assertRaises(AuthorityError):
            DDSStamp.read(dds(n + 20_000_001, n), n, remote=True)

    def test_header_round_trip(self):
        sample = CommandStamp(self.session, ACTIVATION, 'teleop', NS + 1, NS + 2)
        header = types.SimpleNamespace(frame_id=sample.frame,
                                       stamp=types.SimpleNamespace(sec=1, nanosec=2))
        self.assertEqual(CommandStamp.from_header(header), sample)


class HumbleMetadataTest(unittest.TestCase):
    def test_real_humble_dds_metadata_on_isolated_non_motion_topic(self):
        try:
            import rclpy
            from std_msgs.msg import String
        except ImportError as exc:
            self.skipTest(str(exc))
        with patch.dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='177'):
            rclpy.init(args=[])
            node = rclpy.create_node('amr_offline_metadata_regression')
            executor = metadata_executor()
            values = []
            topic = '/amr_offline_metadata_regression'
            executor.subscribe(node, String, topic, lambda msg, info: values.append((msg.data, info)),
                               command_qos())
            publisher = node.create_publisher(String, topic, command_qos())
            executor.add_node(node)
            try:
                for _ in range(100):
                    publisher.publish(String(data='isolated DDS metadata'))
                    executor.spin_once(timeout_sec=.01)
                    if values:
                        break
                self.assertTrue(values)
                self.assertEqual(values[0][0], 'isolated DDS metadata')
                self.assertGreater(DDSStamp.read(values[0][1], time.time_ns()).source, 0)
            finally:
                executor.shutdown()
                node.destroy_node()
                rclpy.try_shutdown()


class HumbleSchedulingTest(unittest.TestCase):
    def test_motion_status_and_encoder_qos_are_independent(self):
        try:
            from rclpy.qos import ReliabilityPolicy
        except ImportError as exc:
            self.skipTest(str(exc))
        command = command_qos()
        status_reader, status_writer = status_qos(), status_qos(publisher=True)
        joints = joint_state_qos()
        self.assertEqual(command.reliability, ReliabilityPolicy.BEST_EFFORT)
        self.assertEqual(command.depth, 1)
        self.assertEqual(command.lifespan.nanoseconds, DEADMAN_NS)
        for status in (status_reader, status_writer):
            self.assertEqual(status.reliability, ReliabilityPolicy.RELIABLE)
            self.assertEqual(status.depth, 1)
            self.assertEqual(status.lifespan.nanoseconds, 0)
        self.assertEqual(joints.reliability, ReliabilityPolicy.BEST_EFFORT)
        self.assertEqual(joints.depth, 1)
        self.assertEqual(joints.lifespan.nanoseconds, 0)


if __name__ == '__main__':
    unittest.main()
