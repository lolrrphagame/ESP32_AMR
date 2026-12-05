#!/usr/bin/env python3
"""Pi motor bridge with separate Manual and Nav2 command admission."""
import argparse
import json
import math
import secrets
import signal
import time

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, joint_state_qos,
                                 status_qos)
from amr_diagnostics import dds_timing, emit_best_effort, optional_log
from amr_manual_safety import SCAN_MAX_AGE_NS, safe_directions, scan_stamp
from amr_manual_velocity import MANUAL_NODE, MANUAL_TOPIC, manual_press
from amr_navigation_link import (ANGULAR_SPEEDS, BRIDGE_NODE, COMMAND_FRAME, LINEAR_SPEEDS, MOTOR_TOPIC, SOURCE_NODE,
                                 EstopContact, VelocityReader, endpoint, usable_scan)
from amr_motor_uart import CPR, DEADMAN_S, LOOP_PERIOD_S, MIN_ACTIVE_RPM, ProtocolError, State, directions
from amr_motor_uart import exclusive_uart
from amr_wheel_drive import ACTIVE, Mode, WheelDrive
from amr_firmware_link import FirmwareLink


class DiagnosticUart:
    """Observe the transactions the bridge already issues; never add UART I/O."""

    def __init__(self, uart, bridge):
        self._uart, self._bridge = uart, bridge

    def __getattr__(self, name):
        return getattr(self._uart, name)

    def exchange(self, command, expected, **kwargs):
        start_mono, start_wall = time.monotonic_ns(), time.time_ns()
        try:
            reply = self._uart.exchange(command, expected, **kwargs)
        except Exception as exc:
            end_mono, end_wall = time.monotonic_ns(), time.time_ns()
            self._bridge.uart_event(
                'uart_transaction', command_type=command.split(' ', 1)[0],
                transaction_started_wall_ns=start_wall, transaction_ended_wall_ns=end_wall,
                transaction_started_monotonic_ns=start_mono,
                transaction_ended_monotonic_ns=end_mono,
                uart_round_trip_ms=(end_mono - start_mono) / 1e6,
                response_valid=False, timeout='timeout' in str(exc).lower(),
                error_type=type(exc).__name__, error=str(exc)[:240])
            raise
        end_mono, end_wall = time.monotonic_ns(), time.time_ns()
        wire = command.split()
        sent_rpm = None
        if wire and wire[0] == 'V' and len(wire) == 3:
            try:
                sent_rpm = [float(wire[1]), float(wire[2])]
            except ValueError:
                pass
        self._bridge.uart_event(
            'uart_transaction', command_type=wire[0] if wire else 'unknown',
            transaction_started_wall_ns=start_wall, transaction_ended_wall_ns=end_wall,
            transaction_started_monotonic_ns=start_mono,
            transaction_ended_monotonic_ns=end_mono,
            uart_round_trip_ms=(end_mono - start_mono) / 1e6,
            response_valid=True, timeout=False, sent_wheel_rpm=sent_rpm)
        return reply


def log_loop_overrun(diagnostics, *, duration_ms, period_ms, overrun_count, **metrics):
    """Record an overrun with the component measurements from that same loop."""
    if duration_ms <= period_ms:
        return False
    emit_best_effort(diagnostics, 'control_loop_overrun', severity='WARNING',
                     loop_duration_ms=duration_ms, expected_period_ms=period_ms,
                     overrun_count=overrun_count, **metrics)
    return True


def bridge_tick_fields(bridge, loop_metrics, overrun_count):
    """Combine periodic loop metrics with the latest command context safely."""
    fields = dict(bridge.diag_context())
    fields.update(
        loop_interval_ms=bridge.loop_interval_ms,
        loop_duration_ms=bridge.loop_duration_ms,
        command_read_ms=loop_metrics['command_read_ms'],
        graph_inspection_ms=loop_metrics['graph_inspection_ms'],
        uart_query_ms=bridge.uart_query_ms,
        uart_velocity_ms=bridge.uart_velocity_ms,
        command_dds_timestamp_delta_ms=bridge.command_dds_ms,
        command_to_uart_source_age_unverified_ms=bridge.command_to_uart_ms,
        joint_gap_ms=bridge.joint_gap_ms,
        joint_publish_ms=getattr(bridge, 'joint_publish_ms', None),
        status_publish_ms=bridge.status_publish_ms,
        overrun_count=overrun_count,
    )
    return fields


class PiScanObserver:
    """Passive Pi-local scan timing; it never republishes or feeds a decision."""

    def __init__(self, diagnostics):
        self.diag = diagnostics
        self.last_scan_ns = 0

    def observe(self, message, metadata=None):
        if self.diag is None:
            return
        started_mono, started_wall = time.monotonic_ns(), time.time_ns()
        header = message.header.stamp.sec * NS + message.header.stamp.nanosec
        valid = usable_scan(message)
        ended_mono, ended_wall = time.monotonic_ns(), time.time_ns()
        timing = dds_timing(metadata, started_wall, offset_bounds_ns=(0, 0))
        emit_best_effort(
            self.diag, 'pi_scan_sample', **timing, header_stamp_ns=header,
            scan_header_age_ms=(started_wall - header) / 1e6 if header else None,
            publisher_minus_header_ms=(timing['source_timestamp_ns'] - header) / 1e6
            if timing['source_timestamp_ns'] and header else None,
            callback_start_wall_ns=started_wall, callback_end_wall_ns=ended_wall,
            callback_start_monotonic_ns=started_mono,
            callback_end_monotonic_ns=ended_mono,
            callback_duration_ms=(ended_mono - started_mono) / 1e6,
            scan_interval_ms=((started_mono - self.last_scan_ns) / 1e6
                              if self.last_scan_ns else None),
            scan_time=message.scan_time, frame_id=message.header.frame_id,
            range_count=len(message.ranges), valid=valid, missing_samples=None)
        self.last_scan_ns = started_mono


def optional_scan_observer(diagnostics):
    """Do not construct the passive observer unless tracing is enabled."""
    return PiScanObserver(diagnostics) if diagnostics is not None else None


class ContinuousBridge(FirmwareLink, WheelDrive):
    """Share UART exchange, encoder checks, measured STOP and the RPM ramp."""

    def __init__(self, uart, *, source, stationary_only=False, estop=None, diagnostics=None, **kwargs):
        self.diag = diagnostics
        self.diag_node = 'amr_navigation_bridge'
        self.stop_started_ns = None
        traced_uart = DiagnosticUart(uart, self) if diagnostics else uart
        super().__init__(traced_uart, Mode.READ_ONLY if stationary_only else Mode.CONTINUOUS, **kwargs)
        self.source = None if stationary_only else source
        self.stationary_only = stationary_only
        self.estop = estop
        self.uart_query_ms = self.joint_gap_ms = None
        # Shared timer diagnostics read these fields in both modes. Manual
        # does not collect these command timings, so keep them explicitly None.
        self.command_dds_ms = self.command_to_uart_ms = self.uart_velocity_ms = None
        self.loop_interval_ms = self.loop_duration_ms = None
        self.last_loop_started = None
        self.last_joint_ns = 0

    def diag_context(self):
        feedback = getattr(self, 'feedback', None)
        result = dict(process_instance=getattr(self.diag, 'instance', None),
                      bridge_session=getattr(self, 'command_frame', None),
                      firmware_boot_id=getattr(feedback, 'boot', None),
                      bridge_state=getattr(getattr(self, 'state', None), 'value', None),
                      low_speed_inhibited=getattr(self, 'low_inhibited', None),
                      requested_wheel_rpm=getattr(self, 'requested', None),
                      limited_wheel_rpm=getattr(self, 'limited', None),
                      sent_wheel_rpm=getattr(self, 'sent', None),
                      measured_wheel_rpm=getattr(feedback, 'measured', None))
        result.update(getattr(self, 'last_command_details', {}))
        return result

    def diag_event(self, event, *, severity='INFO', **fields):
        if self.diag is None:
            return False
        context = self.diag_context()
        context.update(fields)
        emit_best_effort(self.diag, event, severity=severity, **context)

    def uart_event(self, event, *, severity='INFO', **fields):
        self.diag_event(event, severity=severity, cause_code=self.stop_reason, **fields)

    def query(self):
        start = self.now()
        started_ns = time.monotonic_ns() if self.diag else 0
        try:
            try:
                feedback = super().query()
            except Exception as exc:
                if self.diag:
                    self.diag_event('uart_response_invalid', severity='ERROR', command_type='Q',
                                    response_valid=False, protocol_error=True,
                                    error_type=type(exc).__name__, error=str(exc)[:240])
                raise
            if self.diag:
                self.feedback_received_wall_ns = time.time_ns()
                self.feedback_received_monotonic_ns = time.monotonic_ns()
                self.uart_event('encoder_feedback', encoder_measurement_timestamp_ns=None,
                                pi_encoder_query_response_timestamp_ns=self.feedback_stamp_ns,
                                encoder_measurement_timestamp_available=False,
                                encoder_timestamp_semantics='Pi receive/parse time of Q response; firmware has no timestamp',
                                encoder_feedback_received_wall_ns=self.feedback_received_wall_ns,
                                encoder_feedback_received_monotonic_ns=self.feedback_received_monotonic_ns,
                                measured_wheel_rpm=feedback.measured, encoder_ticks=feedback.ticks,
                                encoder_valid=self.encoder_valid, encoder_fault=self.encoder_invalid_reason,
                                firmware_fault=feedback.fault, firmware_fault_reason=feedback.reason)
            return feedback
        finally:
            self.uart_query_ms = (self.now() - start) * 1000
            if self.diag:
                self.uart_query_duration_ns = time.monotonic_ns() - started_ns

    def read_uart_diag(self):
        try:
            return super().read_uart_diag()
        except Exception as exc:
            if self.diag:
                self.diag_event('uart_response_invalid', severity='ERROR', command_type='UART_DIAG',
                                response_valid=False, protocol_error=True,
                                error_type=type(exc).__name__, error=str(exc)[:240])
            raise

    def verify_stop(self):
        if not self.diag:
            return super().verify_stop()
        started = time.monotonic_ns()
        cause = getattr(self, 'fault_reason', None) or self.stop_reason
        try:
            result = super().verify_stop()
        except Exception as exc:
            self.diag_event('uart_stop_verification', severity='ERROR', cause_code=cause,
                            stop_acknowledged=False, response_valid=False,
                            error_type=type(exc).__name__, error=str(exc)[:240],
                            uart_stop_sequence_duration_ms=(time.monotonic_ns() - started) / 1e6)
            raise
        feedback = getattr(self, 'feedback', None)
        self.diag_event('uart_stop_verification', cause_code=cause,
                        stop_acknowledged=True, response_valid=True,
                        firmware_stationary=(feedback.stationary if feedback else None),
                        firmware_armed=(feedback.armed if feedback else None),
                        firmware_running=(feedback.running if feedback else None),
                        measured_wheel_rpm=(feedback.measured if feedback else None),
                        uart_stop_sequence_duration_ms=(time.monotonic_ns() - started) / 1e6)
        return result

    def latch(self, reason):
        previous = getattr(getattr(self, 'state', None), 'value', None)
        if previous != State.FAULT_LATCHED.value and self.diag:
            started_ns = time.monotonic_ns()
            self.diag_event('bridge_fault_latched', severity='ERROR',
                            cause_code=self.cause_code(reason), reason=reason,
                            state_before=previous, state_after=State.FAULT_LATCHED.value)
            super().latch(reason)
            feedback = getattr(self, 'feedback', None)
            self.diag_event('fault_stop_attempt', severity='WARNING',
                            cause_code=self.cause_code(reason),
                            last_feedback_stationary=(feedback.stationary if feedback else None),
                            fault_stop_sequence_duration_ms=(time.monotonic_ns() - started_ns) / 1e6)
        else:
            super().latch(reason)
        self.command_at = None

    @staticmethod
    def cause_code(reason):
        value = str(reason).lower()
        if 'encoder' in value or 'counter' in value or 'continuity' in value:
            return 'ENCODER_CONTINUITY_FAULT'
        if 'uart' in value or 'serial' in value or 'timeout' in value or 'protocol' in value:
            return 'UART_FAULT'
        if 'firmware' in value or 'fault' in value:
            return 'FIRMWARE_FAULT'
        return 'BRIDGE_FAULT'

    def begin_stop(self, reason='PREFLIGHT'):
        previous = getattr(getattr(self, 'state', None), 'value', None) if self.diag else None
        starting = self.diag and previous != State.STOPPING.value
        if starting:
            now = time.monotonic_ns()
            self.stop_started_ns = now
            self.diag_event('stop_begin', severity='WARNING', cause_code=reason,
                            state_before=previous, state_after=State.STOPPING.value,
                            command_age_ms=((self.now() - self.command_at) * 1000
                                            if self.command_at is not None else None),
                            requested_body=getattr(self, 'requested_body', None),
                            measured_wheel_rpm=(self.feedback.measured if self.feedback else None),
                            command_source_timestamp_ns=getattr(self, 'command_stamp_ns', None))
        super().begin_stop(reason)

    def settle(self):
        previous = getattr(getattr(self, 'state', None), 'value', None) if self.diag else None
        super().settle()
        current = getattr(getattr(self, 'state', None), 'value', None) if self.diag else None
        if self.diag and previous == State.STOPPING.value and current == State.READY.value:
            started = self.stop_started_ns
            self.diag_event('measured_stop_verified', cause_code=self.stop_reason,
                            state_before=previous, state_after=current,
                            stop_verification_duration_ms=((time.monotonic_ns() - started) / 1e6
                                                           if started is not None else None),
                            measured_wheel_rpm=(self.feedback.measured if self.feedback else None),
                            encoder_ticks=(self.feedback.ticks if self.feedback else None))
            self.stop_started_ns = None

    def shutdown(self, *, stationary=False):
        previous = getattr(getattr(self, 'state', None), 'value', None) if self.diag else None
        if self.diag:
            self.diag_event('bridge_shutdown_begin', severity='WARNING', cause_code='SHUTDOWN',
                            state_before=previous)
            started = time.monotonic_ns()
        result = super().shutdown(stationary=stationary)
        if self.diag:
            self.diag_event('bridge_shutdown_complete', severity='INFO' if result else 'ERROR',
                            cause_code='SHUTDOWN', stop_verified=bool(result),
                            duration_ms=(time.monotonic_ns() - started) / 1e6,
                            state_after=getattr(getattr(self, 'state', None), 'value', None))
        return result

    def check_estop(self):
        if self.estop is not None and not self.estop.healthy():
            self.latch('E-stop contact opened or changed state')
        return self.state != State.FAULT_LATCHED

    def send_velocity(self, starting):
        # ARM_CONT and Q consume part of the command deadline.
        self.expire()
        if self.command_at is not None and self.check_estop():
            super().send_velocity(starting)

    def tick(self):
        try:
            self.check_estop()
            self.expire()
            active = self.state in ACTIVE
            self.query()
            if self.state == State.FAULT_LATCHED:
                return
            self.check_feedback(armed=active, running=active)
            if self.state == State.STOPPING:
                self.settle()
            elif active:
                self.send_velocity(starting=False)
            elif not self.stationary_only and self.state == State.READY and self.command_at is not None:
                self.expire()
                if self.command_at is None or not self.check_estop():
                    return
                if not self.feedback.stationary:
                    raise ProtocolError('wheels moved before arming')
                self.stop_verified = False
                self.uart.exchange('ARM_CONT', 'OK ARMED CONT')
                self.query()
                self.check_feedback(armed=True, running=False)
                self.send_velocity(starting=True)
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))
        finally:
            self.poll_fault_diagnostics()

    def status(self):
        status = super().status()
        status.update(command_source=self.source, requested_body=self.requested_body,
                      limited_body=self.limited_body, stop_reason=self.stop_reason,
                      low_speed_inhibited=self.low_inhibited, encoder_continuity_valid=self.encoder_valid,
                      encoder_discontinuity_reason=self.encoder_invalid_reason)
        status['speed_choices'] = dict(linear=LINEAR_SPEEDS, angular=ANGULAR_SPEEDS,
                                       manual_default=(LINEAR_SPEEDS[0], ANGULAR_SPEEDS[-1]),
                                       navigation_default=(LINEAR_SPEEDS[-1], ANGULAR_SPEEDS[-1]))
        return status


class NavigationBridge(ContinuousBridge):
    """Consume one authorized TwistStamped stream with a local command watchdog."""

    def __init__(self, uart, *, stationary_only=False, estop=None, auto_resume=False,
                 refresh_command=None, **kwargs):
        super().__init__(uart, source='nav2', stationary_only=stationary_only, estop=estop, **kwargs)
        self.auto_resume = estop is None or auto_resume
        # Scope nonzero commands to this UART bridge instance, including
        # during startup before the Laptop has discovered the new writer.
        self.command_frame = f'{COMMAND_FRAME}/{secrets.token_hex(16)}'
        self.refresh_command = refresh_command
        self.writer = None
        self.command_stamp_ns = 0
        self.link_until = 0.
        self.last_revoke_reason = None
        self.last_revoke_ns = 0
        self.last_command_details = {}
        self.previous_command_stamp_ns = 0

    def interrupt(self, reason):
        self.link_until = 0.
        self.low_inhibited = False
        moving = self.command_at is not None or self.state in ACTIVE
        if self.diag:
            self.diag_event('command_link_interrupted', severity='WARNING', cause_code=reason,
                            moving=moving, state_before=self.state.value,
                            command_age_ms=(self.now() - self.command_at) * 1000
                            if self.command_at is not None else None)
        if moving or reason != 'NAVIGATION_COMMAND_EXPIRED':
            self.last_revoke_reason, self.last_revoke_ns = reason, self.wall_ns()
        if moving:
            self.report(reason)
            self.begin_stop(reason)

    def expire(self):
        if self.link_until and self.now() >= self.link_until:
            self.interrupt('NAVIGATION_COMMAND_EXPIRED')

    def update_writer(self, writer):
        if writer != self.writer:
            previous = self.writer.hex() if self.diag and self.writer else None
            if self.writer is not None:
                self.interrupt('NAVIGATION_WRITER_CHANGED')
            self.source_cutoff = self.wall_ns()
            self.writer = writer
            if self.diag:
                self.diag_event('navigation_writer_changed', severity='WARNING',
                                cause_code='NAVIGATION_WRITER_CHANGED' if previous else 'WRITER_DISCOVERED',
                                previous_publisher_gid=previous,
                                publisher_gid=writer.hex() if writer else None,
                                source_cutoff_timestamp_ns=self.source_cutoff)

    def reject(self, sample, cause, reason, *, dds=None, processing_wall_ns=None,
               error_type=None, **details):
        if self.diag is None:
            return
        self.diag_event('navigation_command_rejected', severity='WARNING', cause_code=cause,
                        command_accepted=False, rejection_reason=reason,
                        publisher_gid=sample.gid.hex(),
                        command_source_timestamp_ns=sample.stamp,
                        dds_source_timestamp_ns=(dds.source if dds else None),
                        dds_received_timestamp_ns=(dds.received if dds else None),
                        pi_command_processing_timestamp_ns=processing_wall_ns,
                        command_age_ms=((processing_wall_ns - sample.stamp) / 1e6
                                        if processing_wall_ns else None),
                        error_type=error_type, **details)

    def receive(self, sample):
        self.expire()
        if self.writer is None or sample.gid != self.writer:
            self.reject(sample, 'WRONG_PUBLISHER', 'publisher GID not selected by bridge',
                        selected_publisher_gid=self.writer.hex() if self.writer else None)
            return
        wall = self.wall_ns()
        try:
            dds = DDSStamp.read(sample.info, wall, remote=True)
        except AuthorityError as exc:
            self.reject(sample, 'INVALID_DDS_TIMESTAMP', str(exc), processing_wall_ns=wall,
                        error_type=type(exc).__name__,
                        dds_metadata_available=isinstance(sample.info, dict))
            return
        age = wall - sample.stamp + CLOCK_OFFSET_NS
        expected_frame = self.command_frame if any(sample.components) else COMMAND_FRAME
        if sample.frame != expected_frame:
            self.reject(sample, 'INVALID_SESSION', 'command frame/session mismatch', dds=dds,
                        processing_wall_ns=wall, expected_frame=expected_frame,
                        received_frame=sample.frame)
            return
        if sample.stamp <= self.command_stamp_ns:
            self.reject(sample, 'DUPLICATE_OR_OUT_OF_ORDER', 'command source timestamp did not advance',
                        dds=dds, processing_wall_ns=wall,
                        previous_command_source_timestamp_ns=self.command_stamp_ns)
            return
        if sample.stamp > dds.source:
            self.reject(sample, 'INVALID_DDS_TIMESTAMP', 'command source is newer than DDS source',
                        dds=dds, processing_wall_ns=wall)
            return
        if not 0 <= age < DEADMAN_NS:
            self.reject(sample, 'STALE_COMMAND', 'original command timestamp outside freshness window',
                        dds=dds, processing_wall_ns=wall,
                        configured_deadman_ms=DEADMAN_NS / 1e6)
            return
        try:
            requested, limited, body = self.limits.targets(sample.components)
        except ValueError as exc:
            self.reject(sample, 'INVALID_NAVIGATION_COMMAND', str(exc), dds=dds,
                        processing_wall_ns=wall, error_type=type(exc).__name__)
            self.interrupt('INVALID_NAVIGATION_COMMAND')
            return
        now = self.now()
        processing_mono_ns = time.monotonic_ns() if self.diag else None
        self.command_stamp_ns = sample.stamp
        self.command_dds_ms = (dds.received - dds.source) / 1e6
        self.link_until = now + (DEADMAN_NS - age) / NS
        if self.diag:
            self.last_command_details = dict(
                command_source_timestamp_ns=sample.stamp, dds_source_timestamp_ns=dds.source,
                dds_received_timestamp_ns=dds.received,
                pi_command_processing_timestamp_ns=wall,
                pi_command_processing_monotonic_ns=processing_mono_ns,
                command_age_ms=age / 1e6,
                dds_timestamp_delta_unverified_ms=self.command_dds_ms,
                publisher_gid=sample.gid.hex(), command_session=sample.frame,
                requested_linear_mps=sample.components[0], requested_angular_rps=sample.components[5],
                requested_wheel_rpm=requested, limited_wheel_rpm=limited,
                command_accepted=True, rejection_reason=None,
                cross_host_one_way_latency_ms=None,
                clock_verification='unverified_for_one_way_latency')
        if not any(sample.components):
            self.zero_after_inhibit = True
            self.reentry = None
            self.requested, self.limited, self.limited_body = requested, limited, body
            self.requested_body = (0., 0.)
            if self.diag:
                self.diag_event('navigation_command_received', cause_code='NORMAL_ZERO',
                                command_type='zero', command_interval_ms=(
                                    (sample.stamp - self.previous_command_stamp_ns) / 1e6
                                    if self.previous_command_stamp_ns else None))
                self.previous_command_stamp_ns = sample.stamp
            if self.command_at is not None or self.state in ACTIVE:
                self.begin_stop('NORMAL_ZERO')
            return
        if (self.stationary_only or self.state not in (*ACTIVE, State.READY)
                or sample.stamp <= self.source_cutoff + CLOCK_OFFSET_NS
                or self.state == State.READY and self.command_at is None and not self.stop_verified):
            self.reject(sample, 'BRIDGE_NOT_READY', 'bridge does not currently admit nonzero command',
                        dds=dds, processing_wall_ns=wall, bridge_state=self.state.value,
                        stationary_only=self.stationary_only,
                        stop_verified=self.stop_verified,
                        source_cutoff_timestamp_ns=self.source_cutoff)
            return
        self.requested, self.limited, self.limited_body = requested, limited, body
        self.requested_body = (sample.components[0], sample.components[5])
        if any(raw and abs(rpm) < MIN_ACTIVE_RPM for raw, rpm in zip(requested, limited)):
            if not self.low_inhibited:
                self.report(f'LOW_SPEED_INHIBITED body={body} limited_rpm={limited}')
                if self.diag:
                    self.diag_event('navigation_command_inhibited', severity='WARNING',
                                    cause_code='LOW_SPEED_INHIBITED', command_type='nonzero',
                                    command_accepted=False, rejection_reason='minimum active RPM not met',
                                    requested_body=body, requested_wheel_rpm=requested,
                                    limited_wheel_rpm=limited)
            self.low_inhibited = True
            self.zero_after_inhibit = False
            self.reentry = None
            if self.command_at is not None or self.state in ACTIVE:
                self.begin_stop('LOW_SPEED_INHIBITED')
            return
        if self.low_inhibited and not self.readmit(sample.stamp):
            return
        if self.state in ACTIVE and directions(self.sent) != directions(limited):
            if self.diag:
                self.diag_event('navigation_command_inhibited', severity='WARNING',
                                cause_code='DIRECTION_OR_DRIVEN_WHEEL_CHANGE',
                                command_accepted=False, rejection_reason='direction change requires STOP',
                                sent_wheel_rpm=self.sent, limited_wheel_rpm=limited)
            self.begin_stop('DIRECTION_OR_DRIVEN_WHEEL_CHANGE')
            return
        self.command_at = now - age / NS
        if self.diag:
            command_interval = ((sample.stamp - self.previous_command_stamp_ns) / 1e6
                                if self.previous_command_stamp_ns else None)
            self.diag_event('navigation_command_received', cause_code='COMMAND_ACCEPTED',
                            command_type='nonzero', command_interval_ms=command_interval)
            self.previous_command_stamp_ns = sample.stamp

    def send_velocity(self, starting):
        # Q and ARM_CONT are serial transactions. Take the depth-one sample again
        # before V, including a zero or a direction change received during Q.
        if self.refresh_command is not None:
            self.refresh_command()
        start = self.now()
        previous_send = self.last_send
        command_age = (self.wall_ns() - self.command_stamp_ns) / 1e6
        self.command_to_uart_ms = self.uart_velocity_ms = None
        super().send_velocity(starting)
        if self.last_send != previous_send:
            self.command_to_uart_ms = command_age
            self.uart_velocity_ms = (self.now() - start) * 1000
            if self.diag:
                self.diag_event('navigation_command_sent', cause_code='COMMAND_SENT',
                                command_to_uart_source_age_unverified_ms=self.command_to_uart_ms,
                                uart_velocity_ms=self.uart_velocity_ms,
                                sent_wheel_rpm=self.sent,
                                command_source_timestamp_ns=self.command_stamp_ns,
                                command_age_ms=command_age)

    def status(self):
        status = super().status()
        linked = self.writer is not None and self.now() < self.link_until
        authorized = (self.writer is not None and not self.stationary_only
                      and self.state in (*ACTIVE, State.READY, State.STOPPING)
                      and self.uart_startup_state == 'LINK_READY' and self.encoder_valid)
        status.update(
            navigation_input='twist_stamped',
            command_frame=self.command_frame,
            status_stamp_ns=self.wall_ns(),
            bridge_mode='stationary' if self.stationary_only else 'navigation',
            command_link_live=linked, last_command_ns=self.command_stamp_ns,
            last_revoke_reason=self.last_revoke_reason, last_revoke_ns=self.last_revoke_ns,
            uart_query_ms=self.uart_query_ms, joint_gap_ms=self.joint_gap_ms,
            loop_interval_ms=self.loop_interval_ms, loop_duration_ms=self.loop_duration_ms,
            uart_velocity_ms=self.uart_velocity_ms, command_dds_ms=self.command_dds_ms,
            command_to_uart_ms=self.command_to_uart_ms,
            automatic_recovery=self.auto_resume,
            estop_monitored=self.estop is not None,
            authority_state=('INHIBITED' if self.state == State.FAULT_LATCHED else
                             'OWNED' if authorized else 'DISABLED'),
            navigation_authorized=authorized, stationary_only=self.stationary_only,
        )
        return status


class ManualBridge(ContinuousBridge):
    """Accept one held direction while its velocity and the Pi laser are live."""

    def __init__(self, uart, *, refresh_command=None, **kwargs):
        super().__init__(uart, source='teleop', **kwargs)
        self.refresh_command = refresh_command
        self.writer = None
        self.press = self.last_press = self.last_sample = 0
        self.last_motion_sample = 0
        self.scan_at = 0
        self.clear = set()
        self.manual_reason = 'Waiting for fresh LiDAR and verified STOP'

    def update_scan(self, stamp, clear):
        self.scan_at, self.clear = stamp, clear

    def scan_fresh(self):
        return 0 <= self.wall_ns() - self.scan_at < SCAN_MAX_AGE_NS

    def update_writer(self, writer):
        if writer != self.writer:
            self.writer = writer
            self.last_press = max(self.last_press, self.wall_ns() + CLOCK_OFFSET_NS)
            if self.command_at is not None:
                self.stop_manual('MANUAL_SOURCE_CHANGED')

    def direction_clear(self, linear):
        direction = int(math.copysign(1, linear)) if linear else 0
        return self.scan_fresh() and direction in self.clear

    def stop_manual(self, reason):
        self.manual_reason = reason
        self.press = 0
        self.requested = self.limited = self.requested_body = self.limited_body = (0., 0.)
        if self.command_at is not None or self.state in ACTIVE:
            self.report(reason)
            self.begin_stop(reason)

    def expire(self):
        if self.command_at is None or self.state == State.FAULT_LATCHED:
            return
        if self.now() - self.command_at >= DEADMAN_S:
            self.stop_manual('MANUAL_COMMAND_EXPIRED')
        elif not self.scan_fresh():
            self.stop_manual('MANUAL_SCAN_EXPIRED')
        elif not self.direction_clear(self.requested_body[0]):
            self.stop_manual('MANUAL_PATH_BLOCKED')

    def ready(self):
        # A Laptop up to one skew bound behind the Pi must be able to press
        # as soon as READY is published and still clear the STOP timestamp.
        return (self.writer is not None and not self.stationary_only and self.state == State.READY
                and self.stop_verified and self.encoder_valid and self.uart_startup_state == 'LINK_READY'
                and self.wall_ns() > self.source_cutoff + 2 * CLOCK_OFFSET_NS)

    def receive(self, sample):
        if self.stationary_only or self.writer is None or sample.gid != self.writer:
            return
        age = self.wall_ns() - sample.stamp + CLOCK_OFFSET_NS
        if not 0 <= age < DEADMAN_NS or sample.stamp <= self.last_sample:
            return
        self.last_sample = sample.stamp
        press = manual_press(sample)
        if press is None:
            self.stop_manual('INVALID_MANUAL_COMMAND')
            return
        if not any(sample.components):
            self.last_press = max(self.last_press, press)
            self.stop_manual('MANUAL_RELEASED')
            return

        body = (sample.components[0], sample.components[5])
        if press != self.press:
            if press <= self.last_press:
                return
            self.last_press = press
            if self.press or not self.ready() or press <= self.source_cutoff + CLOCK_OFFSET_NS:
                self.stop_manual('MANUAL_WAIT_FOR_STOP')
                return
        else:
            if (sample.stamp - self.last_motion_sample >= DEADMAN_NS
                    or self.state in ACTIVE and self.now() - self.last_send >= DEADMAN_S):
                self.stop_manual('MANUAL_COMMAND_EXPIRED')
                return
            if body != self.requested_body:
                self.stop_manual('MANUAL_DIRECTION_CHANGED')
                return
        if not self.direction_clear(body[0]):
            self.stop_manual('MANUAL_SCAN_EXPIRED' if not self.scan_fresh() else 'MANUAL_PATH_BLOCKED')
            return

        requested, limited, limited_body = self.limits.targets(sample.components)
        if any(raw and abs(rpm) < MIN_ACTIVE_RPM for raw, rpm in zip(requested, limited)):
            self.stop_manual('LOW_SPEED_INHIBITED')
            return
        self.requested, self.limited, self.limited_body = requested, limited, limited_body
        self.requested_body = body
        self.press = press
        self.last_motion_sample = sample.stamp
        self.command_at = self.now() - age / NS
        self.manual_reason = 'Manual hold active'

    def send_velocity(self, starting):
        # A newer ROS command can arrive during synchronous UART ARM_CONT or Q.
        if self.refresh_command is not None:
            self.refresh_command()
        super().send_velocity(starting)

    def status(self):
        status = super().status()
        ready = self.ready() and self.command_at is None and self.scan_fresh() and bool(self.clear)
        active = self.command_at is not None and self.state not in (State.STOPPING, State.FAULT_LATCHED)
        status.update(
            status_stamp_ns=self.wall_ns(),
            bridge_mode='stationary' if self.stationary_only else 'manual',
            manual_ready=ready, manual_active=active,
            manual_reason=('Manual control ready' if ready and self.manual_reason != 'MANUAL_PATH_BLOCKED'
                           else self.manual_reason),
            authority_state=('INHIBITED' if self.state == State.FAULT_LATCHED else
                             'OWNED' if ready or active else 'DISABLED'),
            uart_query_ms=self.uart_query_ms, joint_gap_ms=self.joint_gap_ms,
            stationary_only=self.stationary_only,
        )
        return status


def run(port, library, stationary_only, estop_gpio, manual=False, auto_resume=False):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import get_rmw_implementation_identifier
    from sensor_msgs.msg import JointState, LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    if get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp':
        raise RuntimeError('Motor command metadata requires rmw_fastrtps_cpp')
    stopping = False

    def stop_requested(_signal, _frame):
        nonlocal stopping
        stopping = True

    # A launch supervisor can send a second signal during UART STOP verification.
    # Keep the handler installed through serial cleanup and finish the bounded STOP.
    signal.signal(signal.SIGINT, stop_requested)
    signal.signal(signal.SIGTERM, stop_requested)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    diagnostics = optional_log('amr_navigation_bridge')
    executor = SingleThreadedExecutor()
    node = rclpy.create_node(BRIDGE_NODE)
    executor.add_node(node)
    reader_node = rclpy.create_node('amr_motor_velocity_reader')
    try:
        estop = EstopContact(estop_gpio) if estop_gpio else None
        topic, source = (MANUAL_TOPIC, MANUAL_NODE) if manual else (MOTOR_TOPIC, SOURCE_NODE)
        reader = VelocityReader(reader_node, TwistStamped, topic, library, stamped=True)
        joint_pub = node.create_publisher(JointState, '/joint_states', joint_state_qos())
        status_pub = node.create_publisher(String, STATUS_TOPIC, status_qos(publisher=True))
        with exclusive_uart(port) as uart:
            loop_metrics = dict(last_periodic_ns=0, overrun_count=0,
                                graph_inspection_ms=None, command_read_ms=None)
            scan_observer = optional_scan_observer(diagnostics)

            def observe_scan(message, metadata=None):
                scan_observer.observe(message, metadata)

            def read_command(*, check_writer=True):
                started = time.monotonic_ns() if diagnostics else None
                try:
                    if check_writer:
                        previous = None if manual else bridge.writer
                        graph_started = time.monotonic_ns() if diagnostics else None
                        bridge.update_writer(endpoint(reader_node, topic, source, previous=previous))
                        if diagnostics:
                            loop_metrics['graph_inspection_ms'] = (time.monotonic_ns() - graph_started) / 1e6
                    sample = reader.read()
                    if sample:
                        bridge.receive(sample)
                except (RuntimeError, OSError) as exc:
                    bridge.latch(str(exc))
                finally:
                    if diagnostics:
                        loop_metrics['command_read_ms'] = (time.monotonic_ns() - started) / 1e6
            if manual:
                bridge = ManualBridge(uart, stationary_only=stationary_only, estop=estop,
                                      diagnostics=diagnostics, refresh_command=read_command)
                buffer = Buffer()
                listener = TransformListener(buffer, node, spin_thread=False)

                def read_scan(message):
                    if diagnostics:
                        observe_scan(message)
                    stamp = scan_stamp(message)
                    clear = set()
                    if 0 < stamp <= bridge.wall_ns():
                        try:
                            transform = buffer.lookup_transform('base_link', 'laser_frame',
                                                                rclpy.time.Time()).transform
                            clear = safe_directions(message, transform)
                        except TransformException:
                            pass
                    bridge.update_scan(stamp, clear)

                node.create_subscription(LaserScan, '/scan', read_scan, qos_profile_sensor_data)
            else:
                bridge = NavigationBridge(uart, stationary_only=stationary_only, estop=estop,
                                          diagnostics=diagnostics,
                                          auto_resume=auto_resume,
                                          refresh_command=lambda: read_command(check_writer=False))
                if diagnostics:
                    node.create_subscription(LaserScan, '/scan', observe_scan, qos_profile_sensor_data)

            def tick():
                tick_started = time.monotonic()
                if bridge.last_loop_started is not None:
                    bridge.loop_interval_ms = (tick_started - bridge.last_loop_started) * 1000
                bridge.last_loop_started = tick_started
                read_command()
                previous = bridge.feedback
                bridge.tick()
                feedback = bridge.feedback
                if feedback is not previous and bridge.encoder_valid:
                    stamp = bridge.feedback_stamp_ns
                    if bridge.last_joint_ns and stamp > bridge.last_joint_ns:
                        bridge.joint_gap_ms = (stamp - bridge.last_joint_ns) / 1e6
                    bridge.last_joint_ns = stamp
                    msg = JointState()
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, NS)
                    msg.name = ['left_wheel_joint', 'right_wheel_joint']
                    msg.position = [ticks * 2 * math.pi / CPR for ticks in feedback.ticks]
                    msg.velocity = [rpm * 2 * math.pi / 60 for rpm in feedback.measured]
                    publish_started_ns = time.monotonic_ns() if diagnostics else None
                    joint_pub.publish(msg)
                    if diagnostics:
                        bridge.joint_publish_ms = (time.monotonic_ns() - publish_started_ns) / 1e6
                        bridge.joint_publish_wall_ns = time.time_ns()
                        emit_best_effort(diagnostics, 'joint_states_published',
                                     encoder_measurement_timestamp_ns=None,
                                     pi_encoder_query_response_timestamp_ns=stamp,
                                     joint_state_header_timestamp_ns=stamp,
                                     encoder_measurement_timestamp_available=False,
                                     encoder_timestamp_semantics=(
                                         'Pi receive/parse time of Q response; firmware has no timestamp'),
                                     encoder_feedback_received_wall_ns=getattr(
                                         bridge, 'feedback_received_wall_ns', None),
                                     joint_state_publish_timestamp_ns=bridge.joint_publish_wall_ns,
                                     joint_publish_duration_ms=bridge.joint_publish_ms,
                                     encoder_ticks=feedback.ticks, measured_wheel_rpm=feedback.measured,
                                     joint_positions_rad=msg.position, joint_velocities_rad_s=msg.velocity,
                                     joint_gap_ms=bridge.joint_gap_ms, firmware_boot_id=feedback.boot,
                                     process_instance=getattr(diagnostics, 'instance', None))
                status_started_ns = time.monotonic_ns() if diagnostics else None
                status_pub.publish(String(data=json.dumps(bridge.status(), allow_nan=False)))
                if diagnostics:
                    bridge.status_publish_ms = (time.monotonic_ns() - status_started_ns) / 1e6
                    bridge.status_publish_wall_ns = time.time_ns()
                bridge.loop_duration_ms = (time.monotonic() - tick_started) * 1000
                if diagnostics and log_loop_overrun(
                        diagnostics, duration_ms=bridge.loop_duration_ms,
                        period_ms=LOOP_PERIOD_S * 1000,
                        overrun_count=loop_metrics['overrun_count'] + 1,
                        loop_interval_ms=bridge.loop_interval_ms,
                        command_read_ms=loop_metrics['command_read_ms'],
                        graph_inspection_ms=loop_metrics['graph_inspection_ms'],
                        uart_query_ms=bridge.uart_query_ms,
                        uart_velocity_ms=bridge.uart_velocity_ms,
                        joint_publish_ms=getattr(bridge, 'joint_publish_ms', None),
                        status_publish_ms=bridge.status_publish_ms,
                        bridge_state=bridge.state.value,
                        process_instance=getattr(diagnostics, 'instance', None)):
                    loop_metrics['overrun_count'] += 1
                now_ns = time.monotonic_ns() if diagnostics else 0
                if diagnostics and now_ns - loop_metrics['last_periodic_ns'] >= 1_000_000_000:
                    loop_metrics['last_periodic_ns'] = now_ns
                    emit_best_effort(diagnostics, 'bridge_tick',
                                     **bridge_tick_fields(bridge, loop_metrics,
                                                          loop_metrics['overrun_count']))

            try:
                bridge.start()
                print(f'UART startup complete. Stationary-only={stationary_only}', flush=True)
                node.create_timer(LOOP_PERIOD_S, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
                while rclpy.ok() and not stopping:
                    executor.spin_once(timeout_sec=.10)
            finally:
                stopped = bridge.shutdown(stationary=True)
            return int(not stopped)
    finally:
        if diagnostics:
            diagnostics.close()
        executor.shutdown()
        reader_node.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--library', required=True)
    parser.add_argument('--stationary-only', action='store_true')
    parser.add_argument('--estop-gpio', help='Monitored active-high E-stop safety contact, /dev/gpiochipN:offset')
    parser.add_argument('--manual', action='store_true')
    parser.add_argument('--auto-resume', action='store_true')
    args = parser.parse_args()
    if args.auto_resume and args.manual:
        parser.error('--auto-resume requires Navigation')
    raise SystemExit(run(args.port, args.library, args.stationary_only, args.estop_gpio,
                         args.manual, args.auto_resume))
