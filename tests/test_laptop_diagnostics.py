"""Timestamp and control equivalence checks for Laptop diagnostics."""
import json
import errno
import os
from contextlib import redirect_stderr
from io import StringIO
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Obj
from unittest import TestCase
from unittest.mock import Mock, patch

from amr_diagnostics import GateTrace, JsonlDiagnostics, dds_timing, optional_log
from amr_ground_protocol import NS
from amr_navigation_link import VelocitySample, ZERO_TWIST
from amr_navigation_task import BACKUP, EXECUTING, FOLLOW_PATH, NAVIGATE, NavigationTasks, Task
from amr_navigation_velocity import NavigationVelocity, backup_writers


class LaptopDiagnosticsTest(TestCase):
    def test_optional_logger_off_zero_on_and_visible_init_failure(self):
        with TemporaryDirectory() as directory:
            for value in (None, '0'):
                env = {'AMR_DIAGNOSTICS_DIR': directory}
                if value is not None:
                    env['AMR_DIAGNOSTICS'] = value
                with patch.dict(os.environ, env, clear=True):
                    self.assertIsNone(optional_log('test'))
            with patch.dict(os.environ, AMR_DIAGNOSTICS='1', AMR_DIAGNOSTICS_DIR=directory):
                logger = optional_log('enabled')
                self.assertIsInstance(logger, JsonlDiagnostics)
                logger.emit('startup')
                logger.close()
                self.assertTrue(logger.path.exists())
            error = StringIO()
            with patch.dict(os.environ, AMR_DIAGNOSTICS='1'), \
                    patch('amr_diagnostics.JsonlDiagnostics', side_effect=OSError('test init failure')), \
                    redirect_stderr(error):
                self.assertIsNone(optional_log('broken'))
            self.assertIn('AMR diagnostics unavailable', error.getvalue())

    def test_unavailable_output_directory_is_reported_without_control_failure(self):
        with TemporaryDirectory() as directory:
            blocker = os.path.join(directory, 'not-a-directory')
            with open(blocker, 'w', encoding='utf-8') as stream:
                stream.write('file')
            error = StringIO()
            with patch.dict(os.environ, AMR_DIAGNOSTICS='1',
                            AMR_DIAGNOSTICS_DIR=os.path.join(blocker, 'diagnostics')), \
                    redirect_stderr(error):
                self.assertIsNone(optional_log('test'))
            self.assertIn('AMR diagnostics unavailable', error.getvalue())

    def test_timing(self):
        info = dict(source_timestamp=NS, received_timestamp=NS + 60_000_000)
        timing = dds_timing(info, NS + 72_000_000, offset_bounds_ns=(-1_000_000, 2_000_000))
        self.assertEqual([59, 62], timing['dds_delivery_bounds_ms'])
        self.assertEqual(12, timing['callback_delay_ms'])
        self.assertIsNone(dds_timing(info, 2 * NS)['dds_delivery_bounds_ms'])
        self.assertFalse(dds_timing({}, NS)['dds_metadata_available'])
        self.assertIsNone(dds_timing({}, NS)['callback_delay_ms'])
        reversed_times = dict(source_timestamp=2 * NS, received_timestamp=NS)
        bad_clock = dds_timing(reversed_times, 3 * NS, offset_bounds_ns=(0, 0))
        self.assertEqual('timestamp_inconsistent_with_bounds', bad_clock['clock_verification'])
        self.assertIsNone(bad_clock['dds_delivery_bounds_ms'])

    def test_scan_records_callback_wall_and_monotonic_bounds(self):
        log = Mock(dropped=0)
        trace = GateTrace(log)
        message = Obj(header=Obj(frame_id='laser', stamp=Obj(sec=0, nanosec=95)),
                      scan_time=.1, time_increment=.01, ranges=[1.])
        trace.scan(message, dict(source_timestamp=100, received_timestamp=110),
                   95, True, 120, 130, 150, 160)
        fields = log.emit.call_args.kwargs
        self.assertEqual((120, 160), (fields['callback_start_wall_ns'], fields['callback_end_wall_ns']))
        self.assertEqual((130, 150), (fields['callback_start_monotonic_ns'],
                                     fields['callback_end_monotonic_ns']))
        self.assertEqual(10 / 1e6, fields['callback_delay_ms'])
        self.assertIsNone(fields['dds_delivery_bounds_ms'])

    def test_logger_failure_and_queue_overflow(self):
        with TemporaryDirectory() as directory:
            with patch.dict('os.environ', AMR_DIAGNOSTICS='1', AMR_DIAGNOSTICS_DIR=directory):
                with patch('amr_diagnostics.threading.Thread.start', side_effect=RuntimeError):
                    self.assertIsNone(optional_log('test'))
            with patch.object(JsonlDiagnostics, '_writer'):
                logger = JsonlDiagnostics('test', directory=directory, capacity=1)
                self.assertTrue(logger.emit('first'))
                self.assertFalse(logger.emit('second'))
                self.assertEqual(1, logger.dropped)
                logger.close()
            logger = JsonlDiagnostics('test', directory=directory)
            logger.emit('written')
            logger.close()
            self.assertEqual('written', json.loads(logger.path.read_text())['event'])

    def test_logger_bad_event_disk_error_rotation_and_pending_flush(self):
        with TemporaryDirectory() as directory:
            logger = JsonlDiagnostics('failure', directory=directory, capacity=32)
            logger.emit('malformed', value=float('nan'))
            logger.events.join()
            self.assertEqual(1, logger.dropped)
            with patch.object(type(logger.path), 'open', side_effect=OSError(errno.ENOSPC, 'simulated disk full')):
                logger.emit('disk_full')
                logger.events.join()
            self.assertEqual(2, logger.dropped)
            logger.emit('after_error', value='ok')
            logger.close()
            rows = [json.loads(line) for line in logger.path.read_text().splitlines()]
            self.assertEqual(['after_error'], [row['event'] for row in rows])
            self.assertEqual(2, rows[0]['dropped_events'])

        with TemporaryDirectory() as directory:
            logger = JsonlDiagnostics('rotation', directory=directory, max_bytes=160,
                                      backups=2, capacity=256)
            for i in range(100):
                logger.emit('record', index=i, payload='x' * 80)
            logger.close()
            paths = [logger.path, logger.path.with_suffix(logger.path.suffix + '.1'),
                     logger.path.with_suffix(logger.path.suffix + '.2')]
            self.assertTrue(paths[0].exists())
            self.assertTrue(paths[1].exists())
            records = []
            for path in paths:
                if path.exists(): records.extend(json.loads(line) for line in path.read_text().splitlines())
            self.assertGreater(len(records), 0)
            self.assertLessEqual(len(records), 100)

    def gate(self, diagnostics, scan_age_ms, *, valid=True, bridge=True, failed_log=False, command_age_ms=2,
             velocity=.05, backup=None, backup_gid=b'behavior', turn=0.,
             replanned=False):
        wall = 10 * NS
        stamp = Obj(sec=9, nanosec=0)
        task = Task(NAVIGATE, Obj(goal_id=Obj(uuid=bytes(16))), handle=object())
        drive = dict(status_stamp_ns=wall, command_frame='base_link/' + 'a' * 32,
                     boot_id='boot', encoder_continuity_valid=True, uart_link_ready=True,
                     navigation_authorized=True, automatic_recovery=True,
                     stationary_ready=True, stop_verified=True)
        gate = NavigationVelocity.__new__(NavigationVelocity)
        gate.diag = Mock(dropped=0) if diagnostics else None
        if failed_log:
            gate.diag.emit.side_effect = OSError("test log failure")
        gate.trace = GateTrace(gate.diag) if diagnostics else None
        gate.tasks = Obj(task=task, update=Mock(), hold=Mock(), resume_ready=False, automatic_enabled=False,
                         report=lambda: None,
                         last_result=None)
        running = [Obj(goal_info=Obj(stamp=stamp), status=EXECUTING)]
        if replanned:
            running.append(Obj(goal_info=Obj(stamp=Obj(sec=9, nanosec=500)), status=EXECUTING))
        gate.status = {FOLLOW_PATH: running if backup is None else [],
                       BACKUP: [] if backup is None else running}
        msg = Obj(header=Obj(stamp=Obj(sec=0, nanosec=0), frame_id='laser_frame'),
                  ranges=[1., 1.], range_min=.1, range_max=10., angle_min=-1., angle_max=1.,
                  angle_increment=1., scan_time=.1, time_increment=.05)
        if scan_age_ms is not None:
            seconds, nanos = divmod(wall - scan_age_ms * 1_000_000, NS)
            msg.header.stamp = Obj(sec=seconds, nanosec=nanos)
            if not valid:
                msg.ranges = []
            with patch('amr_navigation_velocity.time.time_ns', return_value=wall):
                gate.scan(msg)
        else:
            gate.scan_stamp, gate.scan_usable = 0, False
        sample = VelocitySample((velocity, 0., 0., 0., 0., 0.),
                                dict(source_timestamp=wall - command_age_ms * 1_000_000,
                                     received_timestamp=wall - 1_000_000),
                                b'controller', 0, '')
        gate.reader = Obj(local_writer=lambda *_: b'controller', read=Mock(return_value=sample))
        reverse = None if backup is None else VelocitySample(
            (backup, 0., 0., 0., 0., turn), sample.info, backup_gid, 0, '')
        gate.backup_reader = Obj(node=None, read=Mock(return_value=reverse))
        gate.drive = drive if bridge else {}
        gate.node = Obj(get_publishers_info_by_topic=lambda _: [])
        gate.bridge_writer = gate.drive_writer = b'bridge'
        gate.controller = b'controller'
        gate.bridge_session = None
        gate.lifecycle_ready = lambda _: True
        gate.active_state, gate.lifecycle, gate.lifecycle_clients = 3, {}, {}
        gate.startup_error = ''
        gate.stationary_only = gate.web_only = gate.legacy_home_map = False
        gate.map_name = gate.map_id = gate.last_reason = gate.last_readiness = None
        gate.last_controller_stamp = gate.last_publish = gate.last_status_publish = 0
        gate.last_bridge_event = gate.local_costmap_stamp = 0
        gate.last_tick = 1.
        gate.last_motion = sample.info['source_timestamp']
        gate.send = Mock()
        gate.clear_finished_paths = Mock()
        gate.readiness = Obj(publish=Mock())
        gate.string_message = lambda **values: values
        with patch('amr_navigation_velocity.time.time_ns', return_value=wall), \
                patch('amr_navigation_velocity.time.monotonic', return_value=1.), \
                patch('amr_navigation_velocity.sole_writer', return_value=b'bridge'), \
                patch('amr_navigation_velocity.backup_writers', return_value={b'behavior'}), \
                patch('amr_navigation_velocity.native_goal', return_value=(Obj(stamp=stamp), False)):
            gate.tick()
        self.assertEqual(1, gate.reader.read.call_count)
        return gate

    def test_backup_moves_only_straight_back_from_the_behavior_server(self):
        gate = self.gate(False, 100, backup=-.045)
        self.assertEqual((-.045, 0., 0., 0., 0., 0.), gate.send.call_args.args[0])
        for unsafe in (dict(backup=.045), dict(backup=-.2), dict(backup=-.045, turn=.1),
                       dict(backup=-.045, backup_gid=b'intruder')):
            with self.subTest(**unsafe):
                calls = self.gate(False, 100, **unsafe).send.call_args_list
                self.assertFalse(any(any(call.args[0]) for call in calls))
        stale = self.gate(False, 700, backup=-.045)
        self.assertEqual(ZERO_TWIST, stale.send.call_args.args[0])

    def test_replanned_path_does_not_interrupt_motion(self):
        # Both the preempted and the new FollowPath goal report EXECUTING briefly.
        gate = self.gate(False, 100, replanned=True)
        self.assertEqual((.05, 0., 0., 0., 0., 0.), gate.send.call_args.args[0])

    def test_backup_writers_allow_several_plugins_of_one_local_server(self):
        def endpoint(name, gid):
            return Obj(node_name=name, node_namespace='/', endpoint_gid=gid)
        writers = [endpoint('behavior_server', b'host' + bytes([i])) for i in range(5)]
        node = Obj(get_name=lambda: 'reader', get_publishers_info_by_topic=lambda _: writers,
                   get_subscriptions_info_by_topic=lambda _: [endpoint('reader', b'host-r')])
        self.assertEqual(5, len(backup_writers(node, '/topic')))
        writers.append(endpoint('other', b'host9'))
        self.assertEqual(set(), backup_writers(node, '/topic'))
        writers[:] = [endpoint('behavior_server', b'else1')]
        self.assertEqual(set(), backup_writers(node, '/topic'))

    def test_fresh_stale_missing_and_invalid_scans(self):
        for age, valid, expected in ((100, True, 'fresh'), (700, True, 'stale_scan_header'),
                                     (None, True, 'missing_scan'), (100, False, 'invalid_scan')):
            with self.subTest(expected=expected):
                enabled, disabled = self.gate(True, age, valid=valid), self.gate(False, age, valid=valid)
                self.assertEqual(disabled.send.call_args, enabled.send.call_args)
                self.assertEqual(disabled.tasks.hold.call_args, enabled.tasks.hold.call_args)
                snap = enabled.tick_snapshot[0]
                self.assertEqual(expected, snap['scan_state'])
                self.assertEqual(expected == 'fresh', snap['allowed'])
                if expected != 'fresh':
                    self.assertEqual('valid_nonzero_blocked', snap['command_state'])
                    self.assertEqual(ZERO_TWIST, enabled.send.call_args.args[0])

    def test_multiple_failures_and_pre_event_snapshot(self):
        gate = self.gate(True, 700, bridge=False)
        snapshot, command = gate.tick_snapshot
        self.assertIn('stale_scan_header', snapshot['causes'])
        self.assertIn('bridge_status_stale', snapshot['causes'])
        self.assertTrue(command['accepted'])
        self.assertEqual(1., command['callback_delay_ms'])
        self.assertEqual([1., 1.], command['dds_delivery_bounds_ms'])
        gate.trace.tick(dict(snapshot, allowed=True, holding=False, causes=[]), command, 1)
        gate.trace.tick(snapshot, command, 2)
        transitions = [call.kwargs for call in gate.diag.emit.call_args_list if call.args == ('gate_state',)]
        self.assertEqual(3, len(transitions))
        self.assertTrue(transitions[-1]['pre_event_history'][-1]['allowed'])

    def test_logging_failure_does_not_change_output(self):
        failed = self.gate(True, 700, failed_log=True)
        disabled = self.gate(False, 700)
        self.assertGreater(failed.diag.dropped, 0)
        self.assertEqual(disabled.send.call_args, failed.send.call_args)
        self.assertEqual(disabled.tasks.hold.call_args, failed.tasks.hold.call_args)

    def test_controller_rejections_keep_the_original_control_result(self):
        for kwargs, error in ((dict(command_age_ms=250), 'DDSAgeError'),
                              (dict(velocity=float('nan')), 'ValueError')):
            with self.subTest(error=error):
                enabled = self.gate(True, 100, **kwargs)
                disabled = self.gate(False, 100, **kwargs)
                self.assertEqual(enabled.send.call_args, disabled.send.call_args)
                self.assertEqual('rejected_sample', enabled.tick_snapshot[0]['command_state'])
                self.assertIn(error, enabled.tick_snapshot[1]['rejection_reason'])
                self.assertFalse(enabled.tick_snapshot[1]['accepted'])

    def test_automatic_and_operator_recovery(self):
        for manual in (False, True):
            tasks = NavigationTasks.__new__(NavigationTasks)
            tasks.diag = Mock(dropped=0)
            tasks.hold_started_ns = tasks.stage_started_ns = tasks.recovery_stage = None
            tasks.web_only = False
            tasks.owner_live = lambda _: True
            operator = Obj(goal_id=Obj(uuid=bytes(16)), is_cancel_requested=False)
            tasks.task = Task(NAVIGATE, operator, handle=object())
            tasks.cancel_native = Mock()
            if manual:
                self.assertTrue(tasks.stop(None, Obj()).success)
                tasks.task.handle = None
                tasks.task.accepted = True
                tasks.dispatch = Mock()
            else:
                tasks.hold('LiDAR unavailable')
            tasks.hold('LiDAR unavailable', confirmation=manual)
            tasks.update(1., NS, safe=True, automatic=not manual, settled=False,
                         local_costmap=0, active={})
            tasks.update(2., NS, safe=True, automatic=not manual, settled=True,
                         local_costmap=0, active={})
            if manual:
                self.assertTrue(tasks.resume(None, Obj()).success)
                tasks.update(3., NS, safe=True, automatic=False, settled=True, local_costmap=0, active={})
            self.assertEqual('running', tasks.task.phase)
            events = [call.args[0] for call in tasks.diag.emit.call_args_list]
            self.assertEqual(1, events.count('HOLD_ENTER'))
            self.assertIn('WAITING_FOR_MEASURED_STOP', events)
            self.assertIn('HOLD_EXIT', events)
            self.assertEqual(manual, 'OPERATOR_PAUSE' in events)
            self.assertEqual(manual, 'OPERATOR_RESUME' in events)
            self.assertEqual(not manual, 'AUTO_RECOVERY' in events)
