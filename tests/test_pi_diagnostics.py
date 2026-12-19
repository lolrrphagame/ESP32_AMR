"""Executed mock-UART checks for Pi bridge diagnostics."""
from contextlib import contextmanager
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import patch

from amr_diagnostics import JsonlDiagnostics
from amr_ground_protocol import DEADMAN_NS, NS
from amr_navigation_bridge import (NavigationBridge, PiScanObserver,
                                   bridge_tick_fields, optional_scan_observer)
from amr_motor_uart import MotorFeedback
from amr_navigation_link import COMMAND_FRAME, VelocitySample, ZERO_TWIST
from amr_motor_uart import Uart
from _fakes import Clock, Firmware


class DelayedFirmware(Firmware):
    """Model a slow existing Q transaction without adding any UART traffic."""
    def write(self, frame):
        if frame.startswith(b'Q\r'):
            import time
            time.sleep(.025)
        return super().write(frame)


def run_scenario(directory=None):
    clock = Clock()
    serial = DelayedFirmware(clock)
    log = JsonlDiagnostics('amr_navigation_bridge', directory=directory) if directory else None
    bridge = NavigationBridge(Uart(serial, clock.now), monotonic=clock.now, wall_ns=clock.wall,
                              sleep=lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),
                              report=lambda _: None, diagnostics=log)
    bridge.start()
    bridge.update_writer(b'owner')
    for _ in range(12):
        clock.seconds += .06
        bridge.tick()

    def receive(components, frame=None, age=0, info=None, gid=b'owner'):
        clock.seconds += .025
        wall = clock.wall()
        bridge.receive(VelocitySample(
            components,
            info if info is not None else dict(source_timestamp=wall, received_timestamp=wall),
            gid, wall - age,
            frame or (bridge.command_frame if any(components) else COMMAND_FRAME)))

    receive(ZERO_TWIST)
    receive((.05, 0., 0., 0., 0., 0.))
    bridge.tick()
    clock.seconds += .24
    bridge.tick()
    for _ in range(12):
        clock.seconds += .06
        bridge.tick()
    status = bridge.status()
    # WheelDrive.shutdown(stationary=True) calls MotorFeedback.verify_stationary_stop(),
    # whose settle-and-confirm loop defaults to the real time.sleep (its default
    # argument is bound once, at import time, so patching the time module's sleep
    # attribute afterwards has no effect on it). Swap that bound default for one
    # that advances this test's fake clock, so the loop's deadline is reached
    # through simulated time instead of a real multi-second wait.
    with patch.object(MotorFeedback.verify_stationary_stop, '__defaults__',
                      (lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),)):
        result = bridge.shutdown(stationary=True)
    if log:
        log.close()
        records = [json.loads(line) for line in log.path.read_text().splitlines()]
    else:
        records = []
    return serial.log, status, records, result


class PiDiagnosticsTest(unittest.TestCase):
    def test_runtime_timer_supports_both_bridge_modes_with_diagnostics_toggle(self):
        try:
            import rclpy  # noqa: F401
        except ImportError as exc:
            self.skipTest(f'ROS 2 Humble environment unavailable: {exc}')
        from amr_navigation_bridge import ManualBridge, NavigationBridge, run

        class RuntimeClock:
            def __init__(self):
                self.seconds = 1.0
                self.started = time.monotonic()

            def now(self):
                return self.seconds + time.monotonic() - self.started

            def wall(self):
                return 1_700_000_000_000_000_000 + round(self.now() * 1e9)

        class EmptyReader:
            def __init__(self, *_args, **_kwargs):
                pass

            def read(self):
                return None

        for manual in (False, True):
            for enabled in (False, True):
                with self.subTest(manual=manual, diagnostics=enabled), \
                        tempfile.TemporaryDirectory() as directory:
                    clock = RuntimeClock()
                    serial = Firmware(clock)
                    bridge_class = ManualBridge if manual else NavigationBridge

                    @contextmanager
                    def mock_uart(_port):
                        yield Uart(serial, clock.now)

                    def make_bridge(*args, **kwargs):
                        kwargs.update(
                            monotonic=clock.now, wall_ns=clock.wall,
                            sleep=lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),
                            report=lambda _message: None)
                        return bridge_class(*args, **kwargs)

                    def endpoint(*_args, **_kwargs):
                        if enabled:
                            time.sleep(.075)  # Force the runtime loop-overrun diagnostic branch.
                        return b'owner'

                    env = {'AMR_DIAGNOSTICS': '1' if enabled else '0',
                           'AMR_DIAGNOSTICS_DIR': directory,
                           'ROS_DOMAIN_ID': '225', 'ROS_LOCALHOST_ONLY': '1'}
                    with (patch.dict('os.environ', env),
                          patch('rclpy.ok', side_effect=[True, False]),
                          patch('amr_navigation_bridge.exclusive_uart', mock_uart),
                          patch('amr_navigation_bridge.VelocityReader', new=EmptyReader),
                          patch('amr_navigation_bridge.endpoint', side_effect=endpoint),
                          patch('amr_navigation_bridge.ManualBridge', side_effect=make_bridge),
                          patch('amr_navigation_bridge.NavigationBridge', side_effect=make_bridge)):
                        self.assertEqual(0, run('/dev/mock', '/lib/mock.so', False, None, manual))

                    self.assertFalse(serial.armed or serial.running)
                    if enabled:
                        rows = [json.loads(line)
                                for path in Path(directory).glob('*.jsonl')
                                for line in path.read_text().splitlines()]
                        ticks = [row for row in rows if row['event'] == 'bridge_tick']
                        overruns = [row for row in rows if row['event'] == 'control_loop_overrun']
                        self.assertTrue(ticks)
                        self.assertTrue(overruns)
                        if manual:
                            self.assertTrue(all(row['uart_velocity_ms'] is None for row in ticks))
                            self.assertTrue(all(row['command_dds_timestamp_delta_ms'] is None
                                                for row in ticks))

    def test_periodic_bridge_event_merges_duplicate_command_context_once(self):
        bridge = types.SimpleNamespace(
            diag_context=lambda: {'cross_host_one_way_latency_ms': None,
                                  'clock_verification': 'unverified_for_one_way_latency',
                                  'process_instance': 'mock-process'},
            loop_interval_ms=60., loop_duration_ms=3., uart_query_ms=1.2,
            uart_velocity_ms=.4, command_dds_ms=2., command_to_uart_ms=3.,
            joint_gap_ms=61., joint_publish_ms=.1, status_publish_ms=.2)
        metrics = {'command_read_ms': .1, 'graph_inspection_ms': .3}
        fields = bridge_tick_fields(bridge, metrics, 4)
        self.assertEqual(fields['cross_host_one_way_latency_ms'], None)
        self.assertEqual(fields['clock_verification'], 'unverified_for_one_way_latency')
        self.assertEqual(fields['command_read_ms'], .1)
        self.assertEqual(fields['graph_inspection_ms'], .3)
        self.assertEqual(fields['overrun_count'], 4)

    def test_pi_scan_observer_is_not_created_when_diagnostics_are_off(self):
        with patch('amr_navigation_bridge.PiScanObserver') as observer:
            self.assertIsNone(optional_scan_observer(None))
            observer.assert_not_called()
            self.assertIs(observer.return_value, optional_scan_observer(object()))
            observer.assert_called_once()

    def test_timeout_uart_latency_normal_zero_and_measured_stop_jsonl(self):
        with tempfile.TemporaryDirectory() as directory:
            commands, status, rows, result = run_scenario(directory)
        self.assertTrue(result)
        events = [row['event'] for row in rows]
        self.assertIn('navigation_command_received', events)
        normal_zero = [row for row in rows if row.get('cause_code') == 'NORMAL_ZERO']
        self.assertEqual(1, len(normal_zero))
        self.assertTrue(any(row['event'] == 'stop_begin'
                            and row.get('cause_code') == 'NAVIGATION_COMMAND_EXPIRED' for row in rows))
        self.assertTrue(any(row['event'] == 'measured_stop_verified' for row in rows))
        q = [row for row in rows if row['event'] == 'uart_transaction'
             and row.get('command_type') == 'Q']
        self.assertTrue(q)
        self.assertGreater(max(row['uart_round_trip_ms'] for row in q), 20)
        stop = next(i for i, row in enumerate(rows) if row['event'] == 'stop_begin'
                    and row.get('cause_code') == 'NAVIGATION_COMMAND_EXPIRED')
        verified = next(i for i, row in enumerate(rows) if i > stop
                        and row['event'] == 'measured_stop_verified')
        self.assertLess(stop, verified)
        self.assertIn('V ', '\n'.join(commands))
        self.assertEqual('READY', status['state'])

    def test_diagnostics_do_not_change_uart_or_bridge_outcome(self):
        ordinary_commands, ordinary_status, _, ordinary_result = run_scenario()
        with tempfile.TemporaryDirectory() as directory:
            logged_commands, logged_status, _, logged_result = run_scenario(directory)
        def categories(commands):
            return [line.split()[0] if line.startswith(('V ', 'T ', 'LINK_')) else line
                    for line in commands]
        self.assertEqual(categories(ordinary_commands), categories(logged_commands))
        self.assertEqual(ordinary_result, logged_result)
        for key in ('state', 'sent_rpm', 'measured_rpm', 'stationary_ready', 'fault_latched'):
            self.assertEqual(ordinary_status.get(key), logged_status.get(key), key)

    def test_rejection_causes_are_recorded_without_extra_uart_reads(self):
        clock = Clock()
        serial = Firmware(clock)
        with tempfile.TemporaryDirectory() as directory:
            log = JsonlDiagnostics('amr_navigation_bridge', directory=directory)
            bridge = NavigationBridge(Uart(serial, clock.now), monotonic=clock.now, wall_ns=clock.wall,
                                      sleep=lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),
                                      report=lambda _: None, diagnostics=log)
            bridge.start()
            bridge.update_writer(b'owner')
            before = len(serial.log)
            wall = clock.wall()
            bad = VelocitySample((.05, 0., 0., 0., 0., 0.), {}, b'owner', wall,
                                 bridge.command_frame)
            bridge.receive(bad)
            stale = VelocitySample((.05, 0., 0., 0., 0., 0.),
                                   dict(source_timestamp=wall, received_timestamp=wall),
                                   b'owner', wall - DEADMAN_NS, bridge.command_frame)
            bridge.receive(stale)
            wrong_publisher = VelocitySample((.05, 0., 0., 0., 0., 0.),
                                             dict(source_timestamp=wall, received_timestamp=wall),
                                             b'foreign', wall, bridge.command_frame)
            bridge.receive(wrong_publisher)
            wrong_session = VelocitySample((.05, 0., 0., 0., 0., 0.),
                                           dict(source_timestamp=wall, received_timestamp=wall),
                                           b'owner', wall, 'old-session')
            bridge.receive(wrong_session)
            self.assertEqual(before, len(serial.log))
            log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
            causes = {row.get('cause_code') for row in rows if row['event'] == 'navigation_command_rejected'}
            self.assertTrue({'INVALID_DDS_TIMESTAMP', 'STALE_COMMAND', 'INVALID_SESSION',
                             'WRONG_PUBLISHER'} <= causes)
            # Each rejected callback observes the one sample already taken by the caller;
            # rejection adds no UART transaction of its own.
            command_count = sum(line.startswith(('Q', 'V ', 'STOP')) for line in serial.log)
            self.assertGreater(command_count, 0)

    def test_direction_and_low_speed_inhibitions_have_distinct_causes(self):
        clock = Clock()
        serial = Firmware(clock)
        with tempfile.TemporaryDirectory() as directory:
            log = JsonlDiagnostics('amr_navigation_bridge', directory=directory)
            bridge = NavigationBridge(Uart(serial, clock.now), monotonic=clock.now, wall_ns=clock.wall,
                                      sleep=lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),
                                      report=lambda _: None, diagnostics=log)
            bridge.start()
            bridge.update_writer(b'owner')
            for _ in range(12):
                clock.seconds += .06
                bridge.tick()

            def receive(components):
                clock.seconds += .025
                wall = clock.wall()
                bridge.receive(VelocitySample(components,
                                              dict(source_timestamp=wall, received_timestamp=wall),
                                              b'owner', wall,
                                              bridge.command_frame if any(components) else COMMAND_FRAME))

            receive((.001, 0., 0., 0., 0., 0.))
            # Isolate the subsequent direction-change case from the preceding
            # low-speed inhibition dwell.
            bridge.low_inhibited = bridge.zero_after_inhibit = False
            bridge.reentry = None
            receive(ZERO_TWIST)
            receive((.05, 0., 0., 0., 0., 0.))
            bridge.tick()
            receive((-.05, 0., 0., 0., 0., 0.))
            log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
        causes = {row.get('cause_code') for row in rows}
        self.assertIn('LOW_SPEED_INHIBITED', causes)
        self.assertIn('DIRECTION_OR_DRIVEN_WHEEL_CHANGE', causes)

    def test_uart_timeout_is_logged_with_only_existing_stop_verification_queries(self):
        clock = Clock()
        serial = Firmware(clock)
        with tempfile.TemporaryDirectory() as directory:
            log = JsonlDiagnostics('amr_navigation_bridge', directory=directory)
            bridge = NavigationBridge(Uart(serial, clock.now), monotonic=clock.now, wall_ns=clock.wall,
                                      sleep=lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),
                                      report=lambda _: None, diagnostics=log)
            bridge.start()
            bridge.update_writer(b'owner')
            for _ in range(12):
                clock.seconds += .06
                bridge.tick()
            serial.override['Q'] = None
            query_count = sum(line == 'Q' for line in serial.log)
            bridge.tick()
            log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
        timeout = [row for row in rows if row['event'] == 'uart_transaction'
                   and row.get('command_type') == 'Q' and not row.get('response_valid')]
        self.assertTrue(timeout)
        self.assertTrue(all(row.get('timeout') for row in timeout))
        self.assertEqual(query_count + 2, sum(line == 'Q' for line in serial.log))

    def test_recovered_uart_transport_does_not_clear_a_latched_timeout(self):
        clock = Clock()
        serial = Firmware(clock)
        with tempfile.TemporaryDirectory() as directory:
            log = JsonlDiagnostics('amr_navigation_bridge', directory=directory)
            bridge = NavigationBridge(Uart(serial, clock.now), monotonic=clock.now, wall_ns=clock.wall,
                                      sleep=lambda seconds: setattr(clock, 'seconds', clock.seconds + seconds),
                                      report=lambda _: None, diagnostics=log)
            bridge.start()
            bridge.update_writer(b'owner')
            for _ in range(12):
                clock.seconds += .06
                bridge.tick()
            serial.override['Q'] = None
            bridge.tick()
            self.assertEqual('FAULT_LATCHED', bridge.state.value)
            serial.override.pop('Q')
            for _ in range(3):
                clock.seconds += .06
                bridge.tick()
            self.assertEqual('FAULT_LATCHED', bridge.state.value)
            self.assertFalse(bridge.status()['navigation_authorized'])
            log.close()

    def test_control_loop_overrun_records_same_loop_components(self):
        from amr_navigation_bridge import log_loop_overrun
        with tempfile.TemporaryDirectory() as directory:
            log = JsonlDiagnostics('amr_navigation_bridge', directory=directory)
            self.assertFalse(log_loop_overrun(log, duration_ms=59., period_ms=60., overrun_count=0,
                                              uart_query_ms=8.))
            self.assertTrue(log_loop_overrun(log, duration_ms=75., period_ms=60., overrun_count=1,
                                             uart_query_ms=28., command_read_ms=3.,
                                             joint_publish_ms=.4))
            log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
        self.assertEqual(1, len(rows))
        self.assertEqual(75., rows[0]['loop_duration_ms'])
        self.assertEqual(28., rows[0]['uart_query_ms'])
        self.assertEqual(3., rows[0]['command_read_ms'])

    def test_pi_scan_observer_records_local_metadata_without_ranges(self):
        now = time.time_ns()
        scan = types.SimpleNamespace(
            header=types.SimpleNamespace(
                frame_id='laser_frame',
                stamp=types.SimpleNamespace(sec=(now - 5_000_000) // NS,
                                            nanosec=(now - 5_000_000) % NS)),
            range_min=.1, range_max=12., angle_min=-1., angle_max=1.,
            angle_increment=1., scan_time=.1, ranges=[1., float('inf'), 2.])
        with tempfile.TemporaryDirectory() as directory:
            log = JsonlDiagnostics('amr_navigation_bridge', directory=directory)
            observer = PiScanObserver(log)
            for offset in (0, 10_000_000):
                source, receipt = now + offset, now + offset + 1_000_000
                observer.observe(scan, dict(source_timestamp=source, received_timestamp=receipt))
            invalid = types.SimpleNamespace(**vars(scan))
            invalid.ranges = [float('inf'), float('nan')]
            observer.observe(invalid, {})
            log.close()
            rows = [json.loads(line) for line in log.path.read_text().splitlines()]
        self.assertTrue(rows[0]['valid'])
        self.assertEqual([1., 1.], rows[0]['dds_delivery_bounds_ms'])
        self.assertTrue(rows[0]['scan_header_age_ms'] > 0)
        self.assertTrue(rows[1]['scan_interval_ms'] > 0)
        self.assertFalse(rows[2]['valid'])
        self.assertIsNone(rows[2]['dds_delivery_bounds_ms'])
        self.assertNotIn('ranges', rows[0])

    def test_odometry_baseline_duplicate_gap_and_integration_events(self):
        class Node:
            def __init__(self, *_args, **_kwargs): pass

        class PoseMessage:
            def __init__(self):
                self.header = types.SimpleNamespace(stamp=None, frame_id='')
                self.child_frame_id = ''
                self.pose = types.SimpleNamespace(
                    pose=types.SimpleNamespace(position=types.SimpleNamespace(x=0., y=0., z=0.),
                                               orientation=types.SimpleNamespace(x=0., y=0., z=0., w=1.)),
                    covariance=[0.] * 36)
                self.twist = types.SimpleNamespace(
                    twist=types.SimpleNamespace(linear=types.SimpleNamespace(x=0., y=0., z=0.),
                                                angular=types.SimpleNamespace(x=0., y=0., z=0.)),
                    covariance=[0.] * 36)

        class Transform:
            def __init__(self):
                self.header = types.SimpleNamespace(stamp=None, frame_id='')
                self.child_frame_id = ''
                self.transform = types.SimpleNamespace(
                    translation=types.SimpleNamespace(x=0., y=0., z=0.),
                    rotation=types.SimpleNamespace(x=0., y=0., z=0., w=1.))

        def module(name, **attrs):
            value = types.ModuleType(name)
            for key, item in attrs.items():
                setattr(value, key, item)
            return value

        ros_stub_modules = {
            'rclpy': module('rclpy'), 'rclpy.node': module('rclpy.node', Node=Node),
            'rclpy.executors': module('rclpy.executors', ExternalShutdownException=RuntimeError),
            'sensor_msgs': module('sensor_msgs'), 'sensor_msgs.msg': module('sensor_msgs.msg', JointState=object),
            'nav_msgs': module('nav_msgs'), 'nav_msgs.msg': module('nav_msgs.msg', Odometry=PoseMessage),
            'geometry_msgs': module('geometry_msgs'),
            'geometry_msgs.msg': module('geometry_msgs.msg', TransformStamped=Transform),
            'tf2_ros': module('tf2_ros', TransformBroadcaster=object),
        }
        with patch.dict(sys.modules, ros_stub_modules):
            spec = importlib.util.spec_from_file_location(
                'phase7a3_odom_under_test', Path(__file__).parents[1] / 'amr_odom_from_joints.py')
            odom_module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(odom_module)

        class Publisher:
            def __init__(self): self.messages = []
            def publish(self, message): self.messages.append(message)

        class TfPublisher:
            def __init__(self): self.messages = []
            def sendTransform(self, message): self.messages.append(message)

        class Diag:
            instance = 'fixture'
            def __init__(self): self.events = []
            def emit(self, event, **fields): self.events.append(dict(event=event, **fields)); return True

        odom = odom_module.WheelOdom.__new__(odom_module.WheelOdom)
        odom.x = odom.y = odom.yaw = 0.
        odom.prev = None
        odom.previous_sample_ns = 0
        odom.last_report = 0.
        odom.diag = Diag()
        odom.last_callback_monotonic_ns = 0
        odom.pub, odom.tf_pub = Publisher(), TfPublisher()
        odom.get_logger = lambda: types.SimpleNamespace(warning=lambda _message: None)

        def joint(sec, nsec, left, right):
            stamp = types.SimpleNamespace(sec=sec, nanosec=nsec)
            return types.SimpleNamespace(
                header=types.SimpleNamespace(stamp=stamp),
                name=['left_wheel_joint', 'right_wheel_joint'], position=[left, right])

        metadata = dict(source_timestamp=time.time_ns() - 2_000_000,
                        received_timestamp=time.time_ns() - 1_000_000)
        odom.callback(joint(10, 0, 0., 0.), metadata)
        odom.callback(joint(10, 100_000_000, .1, .1), metadata)
        odom.callback(joint(10, 100_000_000, .1, .1), metadata)
        odom.callback(joint(12, 0, .2, .2), metadata)
        events = [item['event'] for item in odom.diag.events]
        causes = [item.get('cause_code') for item in odom.diag.events]
        self.assertIn('INITIAL_ENCODER_BASELINE', causes)
        self.assertIn('ODOMETRY_INTEGRATED', causes)
        self.assertIn('DUPLICATE_JOINT_SAMPLE', causes)
        self.assertIn('ENCODER_GAP', causes)
        integrated = next(item for item in odom.diag.events
                          if item.get('cause_code') == 'ODOMETRY_INTEGRATED')
        self.assertAlmostEqual(.1, integrated['odometry_integration_dt_s'])
        self.assertAlmostEqual(.00435, integrated['delta_distance_m'])
        self.assertEqual(3, len(odom.pub.messages))
        self.assertEqual(3, len(odom.tf_pub.messages))


if __name__ == '__main__':
    unittest.main()
