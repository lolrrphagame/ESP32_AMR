"""Best-effort bounded JSONL diagnostics; failures never propagate to control."""
from collections import deque
from functools import wraps
import math
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import queue
import socket
import sys
import threading
import time
import uuid


class JsonlDiagnostics:
    def __init__(self, node, *, directory=None, max_bytes=4_000_000, backups=3, capacity=1024):
        self.node = node
        self.host = socket.gethostname()
        self.instance = uuid.uuid4().hex
        self.max_bytes, self.backups = max_bytes, backups
        root = Path(directory or os.environ.get('AMR_DIAGNOSTICS_DIR', '~/.ros/amr-bringup/diagnostics')).expanduser()
        root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.path = root / f'{self.host}-{node}-{self.instance[:8]}.jsonl'
        self.events = queue.Queue(maxsize=capacity)
        self.dropped = 0
        self.closed = False
        self.thread = threading.Thread(target=self._writer, name='amr-jsonl', daemon=True)
        self.thread.start()

    def emit(self, event, *, severity='INFO', **fields):
        try:
            record = {'wall_time_ns': time.time_ns(),
                      'wall_time': datetime.now(timezone.utc).isoformat(),
                      'monotonic_ns': time.monotonic_ns(), 'host': self.host,
                      'node': self.node, 'event': event, 'severity': severity,
                      'process_instance': self.instance, 'dropped_events': self.dropped, **fields}
            if self.closed:
                return False
            self.events.put_nowait(record)
            return True
        except Exception:
            self.dropped += 1
            return False

    def _rotate(self):
        try:
            if self.path.exists() and self.path.stat().st_size >= self.max_bytes:
                oldest = self.path.with_suffix(self.path.suffix + f'.{self.backups}')
                oldest.unlink(missing_ok=True)
                for i in range(self.backups - 1, 0, -1):
                    src = self.path.with_suffix(self.path.suffix + f'.{i}')
                    if src.exists(): src.replace(self.path.with_suffix(self.path.suffix + f'.{i + 1}'))
                self.path.replace(self.path.with_suffix(self.path.suffix + '.1'))
        except OSError:
            self.dropped += 1

    def _writer(self):
        while not self.closed or not self.events.empty():
            try: record = self.events.get(timeout=.2)
            except queue.Empty: continue
            try:
                self._rotate()
                with self.path.open('a', encoding='utf-8') as stream:
                    stream.write(json.dumps(record, separators=(',', ':'), allow_nan=False) + '\n')
            except Exception:
                self.dropped += 1
            finally: self.events.task_done()

    def close(self, timeout=1.):
        self.closed = True
        self.thread.join(timeout)


def optional_log(node):
    if os.environ.get('AMR_DIAGNOSTICS') != '1':
        return None
    try:
        return JsonlDiagnostics(node)
    except Exception as exc:
        # Diagnostics remain best-effort at runtime, but an explicitly enabled
        # logger that cannot start must be visible to the operator.
        try:
            print(f'AMR diagnostics unavailable for {node}: {type(exc).__name__}: {exc}',
                  file=sys.stderr, flush=True)
        except Exception:
            pass
        return None


def emit_best_effort(log, event, *, severity='INFO', **fields):
    """Enqueue an event without letting diagnostics failures reach control."""
    if log is None:
        return False
    try:
        return log.emit(event, severity=severity, **fields)
    except Exception:
        try:
            log.dropped += 1
        except Exception:
            pass
        return False
def diagnostic_hook(method):
    """Keep observational failures outside the control path."""
    @wraps(method)
    def guarded(self, *args, **kwargs):
        if getattr(self, 'diag', None) is not None:
            try:
                return method(self, *args, **kwargs)
            except Exception:
                self.diag.dropped += 1
        return None
    return guarded


def dds_timing(metadata, callback_wall_ns, *, offset_bounds_ns=None):
    """Offset bounds are source minus receiver, from independent clock evidence."""
    info = metadata if isinstance(metadata, dict) else {}
    source, receipt = (info.get(k) for k in ('source_timestamp', 'received_timestamp'))
    source = source if type(source) is int and source > 0 else None
    receipt = receipt if type(receipt) is int and receipt > 0 else None
    delivery = None
    clock = 'unavailable'
    if source and receipt and offset_bounds_ns is not None:
        low, high = offset_bounds_ns
        clock = 'bounded'
        if low > high or receipt - source + high < 0:
            clock = 'timestamp_inconsistent_with_bounds'
        else:
            delivery = [max(0, receipt - source + low) / 1e6,
                        (receipt - source + high) / 1e6]
    return dict(source_timestamp_ns=source, received_timestamp_ns=receipt,
                callback_delay_ms=(callback_wall_ns - receipt) / 1e6
                if receipt and callback_wall_ns >= receipt else None,
                dds_delivery_bounds_ms=delivery,
                dds_metadata_available=source is not None and receipt is not None,
                clock_verification=clock)


def finite(value):
    return value if math.isfinite(value) else None


class GateTrace:
    def __init__(self, log):
        self.diag = log
        self.history = deque(maxlen=25)
        self.last_signature = None
        self.last_rejection = None
        self.blocked_command_reported = False
        self.last_periodic_ns = 0
        self.last_scan_ns = self.last_command_ns = 0
        self.previous_tick_ns = 0
        self.scan_seen = False

    @diagnostic_hook
    def scan(self, msg, metadata, header, usable, wall, start, end, end_wall):
        metrics = dds_timing(metadata, wall)
        source = metrics['source_timestamp_ns']
        self.diag.emit(
            'scan_sample', **metrics, header_stamp_ns=header,
            scan_header_age_ms=(wall - header) / 1e6 if header > 0 else None,
            publisher_minus_header_ms=(source - header) / 1e6 if source and header > 0 else None,
            callback_start_wall_ns=wall, callback_start_monotonic_ns=start,
            callback_end_wall_ns=end_wall, callback_end_monotonic_ns=end,
            callback_duration_ms=(end - start) / 1e6,
            callback_interval_ms=(start - self.last_scan_ns) / 1e6 if self.scan_seen else None,
            frame_id=msg.header.frame_id, scan_time=finite(msg.scan_time),
            time_increment=finite(msg.time_increment), range_count=len(msg.ranges),
            valid=usable, missing_samples=None)
        self.last_scan_ns, self.scan_seen = start, True

    @diagnostic_hook
    def tick(self, snapshot, command, start):
        end = time.monotonic_ns()
        snapshot.update(tick_duration_ms=(end - start) / 1e6,
                        tick_interval_ms=(start - self.previous_tick_ns) / 1e6
                        if self.previous_tick_ns else None, tick_start_monotonic_ns=start)
        self.previous_tick_ns = start
        if command:
            snapshot['controller_command'] = command
            rejection = command['rejection_reason']
            if rejection and rejection != self.last_rejection:
                self.diag.emit('controller_command_rejected', task_id=snapshot['task_id'],
                               native_goal_id=snapshot['native_goal_id'], **command)
            self.last_rejection = rejection
        signature = (snapshot['allowed'], snapshot['holding'], tuple(snapshot['causes']),
                     snapshot['task_id'])
        if signature != self.last_signature:
            self.blocked_command_reported = False
            self.diag.emit('gate_state', **snapshot, pre_event_history=list(self.history))
            self.last_signature = signature
        if snapshot['command_state'] == 'valid_nonzero_blocked' and not self.blocked_command_reported:
            self.diag.emit('gate_nonzero_blocked', **snapshot)
            self.blocked_command_reported = True
        if end - self.last_periodic_ns >= 1_000_000_000:
            self.diag.emit('gate_tick', **snapshot)
            self.last_periodic_ns = end
        self.history.append(snapshot)

    @diagnostic_hook
    def command(self, sample, rejection, wall):
        if not sample:
            return None
        metrics = dds_timing(sample.info, wall, offset_bounds_ns=(0, 0)
                             if rejection != 'unexpected_writer' else None)
        source = metrics['source_timestamp_ns']
        details = dict(**metrics, publisher_gid=sample.gid.hex(),
                       linear=finite(sample.components[0]), angular=finite(sample.components[5]),
                       accepted=rejection is None, rejection_reason=rejection,
                       command_age_ms=(wall - source) / 1e6 if source else None,
                       command_interval_ms=(source - self.last_command_ns) / 1e6
                       if source and source > self.last_command_ns > 0 else None)
        if source and rejection != 'unexpected_writer':
            self.last_command_ns = max(source, self.last_command_ns)
        return details


def task_identity(task):
    return dict(task_id=bytes(task.operator.goal_id.uuid).hex(),
                native_goal_id=task.native_id.hex() or None, phase=task.phase)
