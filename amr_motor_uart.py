"""Motor UART transactions, differential-drive limits and verified STOP."""
from contextlib import contextmanager
from dataclasses import dataclass, replace
from enum import Enum
import math
import re
import secrets
import sys
import time

CPR = 3960.0
WHEEL_RADIUS_M = 0.0435
WHEEL_SEPARATION_M = 0.300
UART_BAUD = 57600
UART_TIMEOUT_S = 0.075
LOOP_PERIOD_S = 0.06
DEADMAN_S = 0.23
SESSION_MAX_S = 15.0
SESSION_STOP_MARGIN_S = 0.40  # UART deadline, 300 ms firmware watchdog and a control tick.
MAX_LINEAR_MPS = 0.06
MAX_ANGULAR_RPS = 0.35
MAX_WHEEL_RPM = 15.0
MIN_ACTIVE_RPM = 5.0
RAMP_RPM_PER_S = 15.0
SETTLE_S = 0.25
SETTLE_TIMEOUT_S = 2.0
STATIONARY_RPM = 1.0
BENCH_TOPIC = '/amr_bridge/bench_cmd_vel'
VERSION_REPLY = 'VERSION PV=3 CAP=ARM_CONT,STICKY_FAULT,STATIONARY,BOOT_ID'
ZERO = (0.0, 0.0)


class State(str, Enum):
    READ_ONLY = 'READ_ONLY'
    READY = 'READY'
    RUNNING = 'RUNNING'
    STOPPING = 'STOPPING'
    FAULT_LATCHED = 'FAULT_LATCHED'


class ProtocolError(RuntimeError):
    pass


class Uart:
    def __init__(self, serial_port, monotonic=time.monotonic):
        self.port = serial_port
        self.monotonic = monotonic
        self.buffer = bytearray()

    def exchange(self, command, expected, *, prefix=False, drain=False,
                 reply_limit=256, timeout=UART_TIMEOUT_S):
        deadline = self.monotonic() + timeout
        frame = (command + '\r').encode('ascii')
        if self.port.write(frame) != len(frame):
            raise ProtocolError(f'incomplete UART write for {command!r}')
        while self.monotonic() < deadline:
            end = self.buffer.find(b'\n')
            if end < 0:
                if len(self.buffer) >= reply_limit:
                    self.buffer.clear()
                    raise ProtocolError('oversized UART reply')
                self.buffer.extend(self.port.read(max(1, min(self.port.in_waiting, 256))))
                continue
            line = bytes(self.buffer[:end]).removesuffix(b'\r')
            del self.buffer[:end + 1]
            if not line or len(line) >= reply_limit or not all(32 <= value <= 126 for value in line):
                if drain:
                    continue
                raise ProtocolError('malformed UART reply')
            reply = line.decode('ascii')
            if (reply.startswith(expected) if prefix else reply == expected):
                return reply
            if not drain:
                raise ProtocolError(f'{command!r} returned {reply!r}, expected {expected!r}')
        # The next transaction can discard a delayed fragment at its delimiter.
        raise ProtocolError(f'UART timeout waiting for {expected!r} after {command!r}')


@dataclass(frozen=True)
class Feedback:
    armed: bool
    running: bool
    measured: tuple
    duty: tuple
    ticks: tuple
    counters: tuple
    mode: str | None
    fault: bool | None
    reason: str | None
    stationary: bool | None
    boot: str | None

    @classmethod
    def parse(cls, reply):
        def flag(value):
            if value not in ('0', '1'):
                raise ValueError('invalid bit')
            return value == '1'

        try:
            tokens = reply.split()[1:]
            fields = dict(token.split('=', 1) for token in tokens)
            if len(tokens) != len(fields):
                raise ValueError('duplicate status fields')
            armed, running = flag(fields['A']), flag(fields['RUN'])
            if running and not armed:
                raise ValueError('running while disarmed')
            wheel = [tuple(float(value) for value in fields[key].split('/')) for key in ('L', 'R')]
            if any(len(pair) != 2 or not all(map(math.isfinite, pair)) for pair in wheel):
                raise ValueError('invalid wheel feedback')
            duty = tuple(float(fields[key]) if key in fields else None for key in ('DL', 'DR'))
            if any(value is not None and not 0.0 <= value <= 45.0 for value in duty):
                raise ValueError('invalid PWM duty')
            ticks = tuple(int(fields[key]) for key in ('TL', 'TR'))
            counters = tuple(int(fields[key]) for key in ('UE', 'CF'))
            if (any(not 0 <= n <= 0xFFFFFFFF for n in counters)
                    or any(not -(2**31) <= n < 2**31 for n in ticks)):
                raise ValueError('invalid fault or encoder counter')
            extras = {'MODE', 'FL', 'FR', 'ST', 'BOOT'}
            if not extras.intersection(fields):
                return cls(armed, running, (wheel[0][1], wheel[1][1]), duty, ticks,
                           counters, None, None, None, None, None)
            mode, fault, stationary = fields['MODE'], flag(fields['FL']), flag(fields['ST'])
            reason, boot = fields['FR'], fields['BOOT']
            if (mode not in ('IDLE', 'LEGACY', 'CONT') or armed != (mode != 'IDLE')
                    or (fault and (armed or running)) or (stationary and running)
                    or fault != (reason != 'NONE') or not re.fullmatch(r'[0-9a-f]{8}', boot)):
                raise ValueError('inconsistent protocol 3 status')
            return cls(armed, running, (wheel[0][1], wheel[1][1]), duty, ticks,
                       counters, mode, fault, reason if fault else None, stationary, boot)
        except (KeyError, ValueError) as exc:
            raise ProtocolError(f'invalid Q status: {reply!r}') from exc


def wheel_targets(components):
    vx, lateral, vertical, roll, pitch, wz = components
    if not all(map(math.isfinite, components)):
        raise ValueError('non-finite Twist')
    if any((lateral, vertical, roll, pitch)):
        raise ValueError('unsupported lateral or 3D Twist')
    scale = 60.0 / (2.0 * math.pi * WHEEL_RADIUS_M)
    turn = wz * WHEEL_SEPARATION_M / 2.0
    requested = ((vx - turn) * scale, (vx + turn) * scale)
    if not all(map(math.isfinite, requested)):
        raise ValueError('Twist overflows wheel RPM calculation')
    # Leave room at the body-speed boundaries for UART and firmware float rounding.
    ratio = max(1.0, abs(vx) / (MAX_LINEAR_MPS * (1 - 1e-7)),
                abs(wz) / (MAX_ANGULAR_RPS * (1 - 1e-7)),
                *(abs(rpm) / MAX_WHEEL_RPM for rpm in requested))
    limited = tuple(rpm / ratio for rpm in requested)
    if any(rpm and not bounded for rpm, bounded in zip(requested, limited)):
        raise ValueError('unsupported wheel RPM below 5 RPM after limiting')
    return requested, limited


def directions(target):
    return tuple((rpm > 0) - (rpm < 0) for rpm in target)


class MotorDrive:
    def __init__(self, uart, bench=False, monotonic=time.monotonic, wall_ns=time.time_ns,
                 report=lambda message: print(message, file=sys.stderr, flush=True)):
        self.uart = uart
        self.bench = bench
        self.now = monotonic
        self.wall_ns = wall_ns
        self.report = report
        self.state = State.STOPPING if bench else State.READ_ONLY
        self.protocol = None
        self.feedback = None
        self.feedback_at = None
        self.baseline = None
        self.fault_reason = None
        self.requested = self.limited = self.sent = ZERO
        self.command_at = None
        self.source_cutoff = self.last_source = 0
        self.session_deadline = None
        self.stop_deadline = None
        self.quiet_at = None
        self.quiet_ticks = None
        self.last_send = None
        self.sequence = secrets.randbelow(1_000_000)

    def verify_stop(self):
        ack_error = None
        try:
            self.uart.exchange('STOP', 'OK STOP', drain=True)
        except (RuntimeError, OSError):
            # A partial outbound frame can consume the first STOP delimiter.
            try:
                self.uart.exchange('STOP', 'OK STOP', drain=True)
            except (RuntimeError, OSError) as exc:
                ack_error = exc
        self.sequence = (self.sequence + 1) % 1_000_000
        self.uart.exchange(f'T {self.sequence:06d}', f'ACK {self.sequence:06d}', drain=True)
        feedback = self.query()
        if feedback.armed or feedback.running:
            raise ProtocolError('firmware still armed or running after STOP')
        if ack_error is not None:
            raise ProtocolError(f'Q reports idle but STOP acknowledgement failed: {ack_error}')
        self.sent = ZERO

    def latch(self, reason):
        if self.state == State.FAULT_LATCHED:
            return
        self.state = State.FAULT_LATCHED
        self.fault_reason = reason
        stop_error = None
        try:
            self.verify_stop()
        except (RuntimeError, OSError) as exc:
            stop_error = exc
        self.report(f'FAULT_LATCHED: {reason}')
        if stop_error is not None:
            self.report(f'STOP verification failed: {stop_error}. CUT MOTOR POWER PHYSICALLY.')

    def begin_stop(self):
        self.state = State.STOPPING
        self.command_at = None
        self.quiet_at = self.quiet_ticks = None
        self.stop_deadline = self.now() + SETTLE_TIMEOUT_S
        self.verify_stop()
        self.check_feedback(armed=False, running=False)

    def require_fresh(self):
        if self.command_at is None or self.now() - self.command_at >= DEADMAN_S:
            raise ProtocolError('bench command deadman expired')

    def settle(self):
        now = self.now()
        if now >= self.stop_deadline:
            raise ProtocolError('wheel stationary verification timed out')
        feedback = self.feedback
        if not feedback.stationary or any(abs(rpm) >= STATIONARY_RPM for rpm in feedback.measured):
            self.quiet_at = self.quiet_ticks = None
            return
        if self.quiet_ticks != feedback.ticks:
            self.quiet_at, self.quiet_ticks = now, feedback.ticks
        elif now - self.quiet_at >= SETTLE_S:
            self.source_cutoff = self.wall_ns()
            self.state = State.READY

    def send_velocity(self, starting):
        self.require_fresh()
        now = self.now()
        if starting:
            target = tuple(direction * MIN_ACTIVE_RPM for direction in directions(self.limited))
        else:
            deltas = tuple(goal - current for current, goal in zip(self.sent, self.limited))
            step = RAMP_RPM_PER_S * min(LOOP_PERIOD_S, now - self.last_send)
            largest = max(map(abs, deltas))
            fraction = min(1.0, step / largest) if largest else 1.0
            target = tuple(current + fraction * delta for current, delta in zip(self.sent, deltas))
        formatted = tuple(f'{rpm:.9f}' for rpm in target)
        self.uart.exchange(f'V {formatted[0]} {formatted[1]}', 'OK V')
        self.sent = tuple(map(float, formatted))
        self.last_send = now
        self.state = State.RUNNING

    def status(self):
        feedback = self.feedback
        return {
            'version': '3.0',
            'firmware_protocol_version': self.protocol,
            'state': self.state.value,
            'requested_rpm': self.requested,
            'limited_rpm': self.limited,
            'sent_rpm': self.sent,
            'measured_rpm': feedback.measured if feedback else None,
            'pwm_duty_percent': feedback.duty if feedback else None,
            'command_age_s': self.now() - self.command_at if self.command_at is not None else None,
            'feedback_age_s': self.now() - self.feedback_at if feedback else None,
            'firmware_armed': feedback.armed if feedback else None,
            'firmware_running': feedback.running if feedback else None,
            'firmware_mode': feedback.mode if feedback else None,
            'firmware_fault': feedback.fault if feedback else None,
            'firmware_fault_reason': feedback.reason if feedback else None,
            'fault_latched': self.state == State.FAULT_LATCHED,
            'fault_reason': self.fault_reason,
            'uart_errors': feedback.counters[0] if feedback else None,
            'control_faults': feedback.counters[1] if feedback else None,
        }

    def shutdown(self):
        try:
            self.verify_stop()
        except (RuntimeError, OSError) as exc:
            self.report(f'FINAL STOP UNVERIFIED: {exc}. CUT MOTOR POWER PHYSICALLY.')
            return False
        self.report('Final STOP confirmed by Q: A=0 RUN=0')
        return True


LOW_CANDIDATES = (2, 3, 4, 5)
SYNC_MARGIN_RPM = 1.0
MPS_PER_RPM = 2 * math.pi * WHEEL_RADIUS_M / 60


class Mode(str, Enum):
    READ_ONLY = 'read-only'
    CONTINUOUS = 'continuous-bench'
    LOW = 'low-speed-bench'


class Transition(str, Enum):
    STARTING = 'STARTING'


@contextmanager
def exclusive_uart(port_name):
    import fcntl
    import termios
    import serial

    port = serial.Serial(port_name, UART_BAUD, timeout=0.004, write_timeout=0.025,
                         exclusive=True)
    try:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        try:
            yield Uart(port)
        finally:
            # Release the kernel TTY claim before the next explicitly staged session.
            # pyserial still holds its advisory lock until close.
            fcntl.ioctl(port.fileno(), termios.TIOCNXCL)
    finally:
        port.close()


class MotorFeedback(MotorDrive):
    extended_version = '3.1'

    def __init__(self, uart, mode=Mode.READ_ONLY, low_rpm=None, **kwargs):
        self.mode = Mode(mode)
        if ((self.mode == Mode.LOW and (type(low_rpm) is not int or abs(low_rpm) not in LOW_CANDIDATES))
                or (self.mode != Mode.LOW and low_rpm is not None)):
            raise ValueError('a signed candidate of 2, 3, 4 or 5 RPM is required only in low mode')
        self.low_rpm = low_rpm
        super().__init__(uart, bench=self.mode != Mode.READ_ONLY, **kwargs)
        self.extended_status = False
        self.low_capable = False
        self.low_run_consumed = False
        self.feedback_version = None
        self.sync_correction = None
        self.acknowledged = None
        self.acknowledged_at = None
        self.stop_verified = False

    def query(self):
        return self._parse_feedback(self.uart.exchange('Q', 'STATUS ', prefix=True))

    def _parse_feedback(self, reply):
        tokens = reply.split()
        versions = [token[3:] for token in tokens if token.startswith('PV=')]
        corrections = [token[3:] for token in tokens if token.startswith('SC=')]
        if versions not in ([], [self.extended_version]) or len(versions) != len(corrections):
            raise ProtocolError('invalid firmware version or sync fields in Q')
        try:
            correction = float(corrections[0]) if corrections else None
        except ValueError as exc:
            raise ProtocolError('invalid straight-sync correction') from exc
        if correction is not None and not -SYNC_MARGIN_RPM <= correction <= SYNC_MARGIN_RPM:
            raise ProtocolError('straight-sync correction exceeds advertised bound')
        is_low = 'MODE=LOW' in tokens
        if is_low:
            if versions != [self.extended_version] or correction != 0:
                raise ProtocolError('invalid low-mode feedback')
            # V3 validates all shared fields and the armed/mode invariants.
            tokens[tokens.index('MODE=LOW')] = 'MODE=CONT'
        feedback = Feedback.parse(' '.join(tokens))
        if versions and (feedback.boot is None or None in feedback.duty):
            raise ProtocolError('extended Q is missing boot identity or PWM feedback')
        self.feedback = replace(feedback, mode='LOW') if is_low else feedback
        self.feedback_at = self.now()
        self.feedback_version = versions[0] if versions else None
        self.sync_correction = correction
        return self.feedback

    def check_feedback(self, *, armed=None, running=None):
        feedback = self.feedback
        if feedback.fault:
            raise ProtocolError(f'firmware fault {feedback.reason}')
        if (feedback.boot, feedback.counters) != self.baseline:
            raise ProtocolError('firmware reset or fault counters changed')
        if (self.feedback_version == self.extended_version) != self.extended_status:
            raise ProtocolError('firmware status version changed')
        if armed is not None and feedback.armed != armed:
            raise ProtocolError('unexpected firmware arm state')
        if running is not None and feedback.running != running:
            raise ProtocolError('unexpected firmware run state')
        expected_mode = 'LOW' if self.mode == Mode.LOW else 'CONT'
        if self.bench and feedback.armed and feedback.mode != expected_mode:
            raise ProtocolError('firmware armed in unexpected mode')

    def verify_stop(self):
        self.stop_verified = False
        super().verify_stop()
        if any(duty not in (0.0, None) for duty in self.feedback.duty):
            raise ProtocolError('firmware reports nonzero PWM after STOP')
        self.stop_verified = True

    def send_velocity(self, starting):
        if self.mode == Mode.LOW:
            self.check_session()
            self.require_fresh()
            self.uart.exchange(f'V {self.low_rpm} {self.low_rpm}', 'OK V')
            self.sent = (self.low_rpm, self.low_rpm)
            self.low_run_consumed = True
        else:
            super().send_velocity(starting)
        self.acknowledged = self.sent
        self.acknowledged_at = self.now()
        self.state = Transition.STARTING if starting else State.RUNNING

    def status(self):
        status = super().status()
        age = status['feedback_age_s']
        status.update({
            'version': '3.1',
            'bridge_mode': self.mode.value,
            'acknowledged_rpm': self.acknowledged,
            'acknowledgement_age_s': (self.now() - self.acknowledged_at
                                       if self.acknowledged_at is not None else None),
            'firmware_run_confirmed': self.state == State.RUNNING and bool(
                self.feedback and self.feedback.running and age < DEADMAN_S),
            'firmware_stationary': self.feedback.stationary if self.feedback else None,
            'stationary_ready': self.state == State.READY and self.stop_verified and bool(
                self.feedback and self.feedback.stationary and age < DEADMAN_S),
            'stop_verified': self.stop_verified,
            'encoder_ticks': self.feedback.ticks if self.feedback else None,
            'boot_id': self.feedback.boot if self.feedback else None,
            'straight_sync_correction_rpm': self.sync_correction,
            'low_speed_capable': self.low_capable,
            'low_rpm': self.low_rpm,
            'low_run_consumed': self.low_run_consumed,
        })
        return status

    def verify_stationary_stop(self, sleep=time.sleep):
        """Repeat STOP verification and observe quiet feedback even after a fault."""
        if self.state != State.FAULT_LATCHED:
            self.state = State.STOPPING
            self.command_at = None
        self.verify_stop()
        boot = self.feedback.boot
        if boot is None or (self.baseline is not None and boot != self.baseline[0]):
            raise ProtocolError('firmware boot identity unavailable or changed before final stop')
        deadline = self.now() + SETTLE_TIMEOUT_S
        quiet_at = ticks = None
        while self.now() < deadline:
            feedback = self.query()
            now = self.now()
            if feedback.boot != boot or feedback.armed or feedback.running or feedback.duty != ZERO:
                raise ProtocolError('reset, activity or invalid PWM during final stationary verification')
            quiet = feedback.stationary and all(abs(rpm) < STATIONARY_RPM for rpm in feedback.measured)
            if not quiet:
                quiet_at = ticks = None
            elif ticks != feedback.ticks:
                quiet_at, ticks = now, feedback.ticks
            elif now - quiet_at >= SETTLE_S:
                if self.state != State.FAULT_LATCHED:
                    self.source_cutoff = self.wall_ns()
                    self.state = State.READY
                return feedback
            sleep(LOOP_PERIOD_S)
        raise ProtocolError('final wheel stationary verification timed out')
