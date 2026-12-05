"""Regressions for the DDS boundary in front of the continuous UART bridge."""
import unittest

from amr_ground_protocol import DEADMAN_NS, NS
from amr_navigation_bridge import NavigationBridge
from amr_navigation_link import COMMAND_FRAME, FeedbackWindow, VelocityReader, VelocitySample, ZERO_TWIST
from amr_navigation_task import ABORTED, ROUTE, NavigationTasks, Task
from amr_navigation_velocity import running_session_continuity
from types import SimpleNamespace
from unittest.mock import Mock, patch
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

    def send(self, components, *, gid=b'owner', age=0, frame=None, source=None):
        self.advance(.025)
        now = self.clock.wall()
        self.bridge.receive(VelocitySample(components,
                                           dict(source_timestamp=now, received_timestamp=now),
                                           gid, now - age if source is None else source,
                                           frame or (self.bridge.command_frame if any(components) else COMMAND_FRAME)))
        self.bridge.tick()

    def test_writer_and_command_age_before_motion(self):
        self.send(self.drive, source=self.clock.wall())
        self.send(self.drive, gid=b'foreign')
        self.send(self.drive, age=DEADMAN_NS)
        self.assertFalse(self.uart.running)
        self.send(self.drive)
        self.assertTrue(self.uart.running)
        self.assertIsNotNone(self.bridge.status()['command_to_uart_ms'])
        self.bridge.update_writer(None)
        self.assertFalse(self.uart.running)
        self.assertNotEqual(self.bridge.state, State.FAULT_LATCHED)

    def test_watchdog_requires_verified_stop_and_drops_old_and_mixed_version_commands(self):
        self.send(self.drive)
        self.assertTrue(self.uart.running)
        old = self.bridge.command_stamp_ns
        self.advance(.24)
        self.bridge.tick()
        self.assertFalse(self.uart.running)
        self.assertEqual('NAVIGATION_COMMAND_EXPIRED', self.bridge.status()['last_revoke_reason'])
        self.assertFalse(self.bridge.status()['command_link_live'])
        self.send(self.drive)
        self.assertFalse(self.uart.running)
        for _ in range(12):
            self.advance(.06)
            self.bridge.tick()
        self.assertTrue(self.bridge.status()['stationary_ready'])
        self.send(self.drive, source=old)
        self.send(self.drive, frame='legacy-deadline-frame')
        self.assertFalse(self.uart.running)
        self.send(self.drive)
        self.assertTrue(self.uart.running)

    def test_estop_fault_latches_while_held_with_a_live_link(self):
        class Contact:
            good = True

            def healthy(self):
                return self.good

        self.bridge.estop = Contact()
        self.bridge.auto_resume = True
        self.send(ZERO_TWIST)
        self.send(self.drive)
        self.send(ZERO_TWIST)
        self.assertFalse(self.uart.running)
        self.assertTrue(self.bridge.status()['command_link_live'])

        self.bridge.estop.good = False
        self.bridge.tick()
        self.bridge.estop.good = True
        self.send(ZERO_TWIST)
        self.send(self.drive)
        self.assertEqual(self.bridge.state, State.FAULT_LATCHED)
        self.assertTrue(self.bridge.status()['estop_monitored'])
        self.assertFalse(self.bridge.status()['navigation_authorized'])
        self.assertFalse(self.uart.running)

    def test_zero_received_during_uart_read_wins_before_next_velocity_write(self):
        self.send(ZERO_TWIST)
        self.send(self.drive)
        before = sum(line.startswith('V ') for line in self.uart.log)
        def release():
            self.bridge.refresh_command = None
            now = self.clock.wall()
            self.bridge.receive(VelocitySample(ZERO_TWIST,
                                               dict(source_timestamp=now, received_timestamp=now),
                                               b'owner', now, COMMAND_FRAME))
        self.bridge.refresh_command = release
        self.advance(.06)
        self.bridge.tick()
        self.assertFalse(self.uart.running)
        self.assertEqual(before, sum(line.startswith('V ') for line in self.uart.log))
        self.assertIsNone(self.bridge.status()['command_to_uart_ms'])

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

    def test_new_bridge_rejects_fresh_motion_addressed_to_old_bridge(self):
        self.assertFalse(self.bridge.status()['estop_monitored'])
        self.assertTrue(self.bridge.status()['automatic_recovery'])
        # The DDS writer and source timestamp are both valid after startup.
        self.send(self.drive, frame=COMMAND_FRAME + '/' + 'a' * 32)
        self.send(self.drive, frame=COMMAND_FRAME)
        self.assertFalse(self.uart.armed)
        self.assertFalse(self.uart.running)
        self.send(self.drive)
        self.assertTrue(self.uart.running)

    def test_firmware_reboot_latches_even_with_the_same_bridge_and_writer(self):
        self.send(self.drive)
        self.assertTrue(self.uart.running)
        self.uart.boot = '112233ff'
        self.advance(.06)
        self.bridge.tick()
        self.assertFalse(self.bridge.status()['encoder_continuity_valid'])
        self.assertEqual(State.FAULT_LATCHED, self.bridge.state)
        self.send(self.drive)
        self.assertFalse(self.uart.running)


class ControllerOwnerTest(unittest.TestCase):
    def test_cached_local_identity_still_requires_exclusive_writer(self):
        reader = VelocityReader.__new__(VelocityReader)
        reader.node = Mock()
        reader.topic = '/amr/nav2_cmd_vel'
        reader.node.get_name.return_value = 'reader'
        writer = SimpleNamespace(node_name='controller_server', node_namespace='/', endpoint_gid=b'host1')
        sub = SimpleNamespace(node_name='reader', node_namespace='/', endpoint_gid=b'host2')
        publishers = reader.node.get_publishers_info_by_topic
        subscriptions = reader.node.get_subscriptions_info_by_topic
        publishers.return_value = [writer]
        subscriptions.return_value = [sub]
        previous = reader.local_writer('controller_server')
        self.assertEqual(previous, b'host1')
        self.assertEqual(reader.local_writer('controller_server', previous), previous)
        publishers.return_value = [writer, writer]
        self.assertIsNone(reader.local_writer('controller_server', previous))
        subscriptions.assert_called_once()
        publishers.return_value = [SimpleNamespace(**{**vars(writer), 'endpoint_gid': b'else1'})]
        self.assertIsNone(reader.local_writer('controller_server', previous))


class SessionContinuityTest(unittest.TestCase):
    def setUp(self):
        self.task = SimpleNamespace(phase='running', handle=object(), native_status='executing')
        self.session = ('base_link/' + 'a' * 32, '0123abcd')
        self.drive = dict(command_frame=self.session[0], boot_id=self.session[1],
                          navigation_authorized=True)

    def test_running_native_goal_keeps_pinned_session_during_status_gap(self):
        self.assertTrue(running_session_continuity(self.task, self.session, self.drive,
                                                   b'bridge', b'bridge'))

    def test_status_gap_never_bypasses_session_or_task_safety_boundaries(self):
        self.assertFalse(running_session_continuity(self.task, self.session, self.drive,
                                                    b'old', b'new'))
        self.assertFalse(running_session_continuity(self.task, ('other', '0123abcd'), self.drive,
                                                    b'bridge', b'bridge'))
        self.drive['navigation_authorized'] = False
        self.assertFalse(running_session_continuity(self.task, self.session, self.drive,
                                                    b'bridge', b'bridge'))
        self.drive['navigation_authorized'] = True
        self.task.phase = 'paused'
        self.assertFalse(running_session_continuity(self.task, self.session, self.drive,
                                                    b'bridge', b'bridge'))
        self.task.phase = 'running'
        self.task.native_status = 'aborted'
        self.assertFalse(running_session_continuity(self.task, self.session, self.drive,
                                                    b'bridge', b'bridge'))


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


class ResumeTest(unittest.TestCase):
    def test_resume_survives_lost_feedback_and_new_stop_revokes_it(self):
        operator = SimpleNamespace(is_cancel_requested=False)
        tasks = NavigationTasks.__new__(NavigationTasks)
        task = tasks.task = Task('pose', operator, handle=object(), phase='paused',
                                 confirmation_required=True, resume_requested=True)
        tasks.web_only = False
        tasks.owner_live = lambda _: True
        tasks.resume_ready = True
        tasks.cancel_native = lambda _: None

        tasks.update(1., NS, safe=False, automatic=False, settled=True, local_costmap=0, active={},
                     recovery_reason='Waiting for Motor Bridge status')
        self.assertTrue(task.resume_requested)
        self.assertEqual('Waiting for Motor Bridge status', task.resume_waiting)
        tasks.hold('Operator requested STOP', confirmation=True, retire=True)
        tasks.update(2., 2 * NS, safe=True, automatic=True, settled=True, local_costmap=0, active={})
        self.assertFalse(task.resume_requested)
        self.assertEqual('paused', task.phase)
        self.assertEqual('Resume cleared · Operator requested STOP', task.resume_notice)

    def test_confirmed_resume_does_not_wait_for_a_costmap_publication_after_a_link_gap(self):
        operator = SimpleNamespace(is_cancel_requested=False)
        tasks = NavigationTasks.__new__(NavigationTasks)
        task = tasks.task = Task('pose', operator, handle=object(), phase='paused',
                                 confirmation_required=True, resume_requested=True)
        tasks.web_only = False
        tasks.owner_live = lambda _: True
        tasks.resume_ready = True
        tasks.update(1., NS, safe=True, automatic=False, settled=True, local_costmap=0, active={})
        self.assertEqual('running', task.phase)
        self.assertEqual(NS, task.command_after_ns)
        self.assertEqual('Resume applied', task.resume_notice)


class AutomaticRetryTest(unittest.TestCase):
    def setUp(self):
        self.operator = SimpleNamespace(is_cancel_requested=False)
        self.tasks = NavigationTasks.__new__(NavigationTasks)
        self.tasks.task = Task(ROUTE, self.operator, native_id=b'first', handle=object())
        self.tasks.automatic_enabled = True
        self.tasks.resume_ready = False
        self.tasks.diag = None
        self.tasks.owner_live = lambda _: True

    def abort(self, native_id, phase='running'):
        task = self.tasks.task
        task.native_id, task.handle, task.phase = native_id, object(), phase
        task.confirmation_required = False
        response = SimpleNamespace(status=ABORTED, result=SimpleNamespace())
        future = SimpleNamespace(exception=lambda: None, result=lambda: response)
        self.tasks.result(task, native_id, future)

    def test_repeated_aborts_during_recoverable_holds_preserve_retry(self):
        for goal in (b'first', b'second', b'third'):
            self.abort(goal, phase='paused')
            self.assertFalse(self.tasks.task.confirmation_required)
            self.assertEqual(self.tasks.task.automatic_retries, 0)
        self.abort(b'failed')
        self.assertEqual(self.tasks.task.automatic_retries, 1)

    def test_only_one_automatic_restart_then_operator_confirmation(self):
        with patch('time.monotonic', return_value=10.):
            self.abort(b'first')
        self.assertEqual(1, self.tasks.task.automatic_retries)
        self.assertFalse(self.tasks.task.confirmation_required)
        self.assertEqual(12., self.tasks.task.retry_at)

        self.abort(b'second')
        self.assertEqual(1, self.tasks.task.automatic_retries)
        self.assertTrue(self.tasks.task.confirmation_required)
        self.assertEqual(0., self.tasks.task.retry_at)


if __name__ == '__main__':
    unittest.main()
