"""Regressions for the DDS boundary in front of the continuous UART bridge."""
import unittest

from amr_ground_protocol import CommandStamp, DEADMAN_NS, NS
from amr_navigation_bridge import NavigationBridge
from amr_navigation_link import FeedbackWindow, VelocitySample, ZERO_TWIST
from types import SimpleNamespace
from unittest.mock import patch
from amr_ros2_bridge_v3 import State, Uart
from test_amr_ros2_bridge_v3 import Clock
from test_amr_uart_startup import Firmware33


class NavigationTest(unittest.TestCase):
    drive = (.05, 0., 0., 0., 0., 0.)

    def setUp(self):
        self.clock = Clock()
        self.uart = Firmware33(self.clock)
        self.bridge = NavigationBridge(Uart(self.uart, self.clock.now), monotonic=self.clock.now,
                                       wall_ns=self.clock.wall, sleep=self.advance,
                                       report=lambda _: None)
        self.bridge.start()
        for _ in range(12):
            self.advance(.06)
            self.bridge.tick()
        self.assertTrue(self.bridge.status()['stationary_ready'])
        self.bridge.update_writer(b'owner')

    def advance(self, seconds):
        self.clock.seconds += seconds

    def send(self, components, *, epoch=None, gid=b'owner', age=0, remaining=.45):
        self.advance(.025)
        now = self.clock.wall()
        epoch = self.bridge.epoch if epoch is None else epoch
        header = CommandStamp(epoch, epoch, 'nav2', now - age, now, now + round(remaining * NS))
        self.bridge.receive(VelocitySample(components,
                                           dict(source_timestamp=now, received_timestamp=now),
                                           gid, now, header.frame))
        self.bridge.tick()

    def test_writer_and_command_age_before_motion(self):
        self.send(self.drive)
        self.send(ZERO_TWIST)
        self.send(self.drive, gid=b'foreign')
        self.send(self.drive, age=DEADMAN_NS)
        self.assertFalse(self.uart.running)
        self.send(self.drive)
        self.assertTrue(self.uart.running)
        self.bridge.update_writer(None)
        self.assertFalse(self.uart.running)
        self.assertNotEqual(self.bridge.state, State.FAULT_LATCHED)

    def test_feedback_timeout_requires_neutral_and_link_timeout_rekeys(self):
        self.send(ZERO_TWIST)
        self.send(self.drive, remaining=.09)
        self.assertTrue(self.uart.running)
        old = self.bridge.epoch
        self.advance(.12)
        self.bridge.tick()
        self.assertFalse(self.uart.running)
        self.assertEqual(old, self.bridge.epoch)
        self.assertTrue(self.bridge.status()['feedback_stop_ns'])
        self.assertTrue(self.bridge.status()['command_link_live'])
        self.send(self.drive)
        self.assertFalse(self.uart.running)
        for _ in range(70):
            self.advance(.06)
            self.bridge.tick()
        for _ in range(10):
            self.send(ZERO_TWIST)
        self.assertTrue(self.bridge.status()['stationary_ready'])
        self.send(self.drive, epoch=old)
        self.assertFalse(self.uart.running)
        self.send(self.drive)
        self.assertTrue(self.uart.running)

    def test_estop_fault_latches_during_feedback_pause(self):
        class Contact:
            good = True

            def healthy(self):
                return self.good

        self.bridge.estop = Contact()
        self.send(ZERO_TWIST)
        self.send(self.drive, remaining=.09)
        epoch = self.bridge.epoch
        self.advance(.10)
        self.bridge.tick()
        self.assertFalse(self.uart.running)
        self.assertEqual(self.bridge.epoch, epoch)
        self.assertTrue(self.bridge.status()['feedback_stop_ns'])
        self.assertTrue(self.bridge.status()['command_link_live'])

        self.bridge.estop.good = False
        self.bridge.tick()
        self.bridge.estop.good = True
        self.advance(.25)
        self.send(ZERO_TWIST)
        self.send(self.drive)
        self.assertEqual(self.bridge.state, State.FAULT_LATCHED)
        self.assertFalse(self.bridge.status()['scan_resume_allowed'])
        self.assertFalse(self.uart.running)

    def test_hardware_fault_requires_repair(self):
        self.send(ZERO_TWIST)
        self.send(self.drive)
        self.uart.trip('STALL')
        self.advance(.06)
        self.bridge.tick()
        self.assertFalse(self.uart.running)
        self.assertEqual(self.bridge.state, State.FAULT_LATCHED)
        self.send(ZERO_TWIST)
        self.send(self.drive)
        self.assertFalse(self.uart.running)


class ScanValidationTest(unittest.TestCase):
    def test_fresh_headers_do_not_make_invalid_lidar_samples_usable(self):
        stamp = SimpleNamespace(sec=100, nanosec=0)
        scan = SimpleNamespace(header=SimpleNamespace(frame_id='laser_frame', stamp=stamp),
                               angle_min=-1., angle_max=1., angle_increment=1.,
                               range_min=.15, range_max=12., ranges=[1., float('inf'), 2.])
        window = FeedbackWindow(.5)
        with patch('time.time_ns', return_value=100 * NS):
            window.scan(scan)
            self.assertNotIn('scan', window.failures(100 * NS))
            scan.range_min, scan.range_max = 0., 5.40200557997217e-42
            scan.ranges = [0., 1.e-42, 2.e-42]
            window.scan(scan)
            self.assertIn('scan', window.failures(100 * NS))
            scan.range_max, scan.ranges = 12., [float('inf'), float('nan'), 0.]
            window.scan(scan)
            self.assertIn('scan', window.failures(100 * NS))


if __name__ == '__main__':
    unittest.main()
