"""Motor limits, encoder continuity and stationary shutdown shared by native and commissioning control."""
from dataclasses import dataclass
import time

from amr_ground_protocol import DEADMAN_NS, NS
from amr_motor_uart import (CPR, MAX_ANGULAR_RPS, MAX_LINEAR_MPS, MAX_WHEEL_RPM,
                                MIN_ACTIVE_RPM, ProtocolError, State, WHEEL_SEPARATION_M,
                                directions, wheel_targets)
from amr_motor_uart import MotorFeedback, Mode, MPS_PER_RPM, SYNC_MARGIN_RPM, Transition

ACTIVE = (Transition.STARTING, State.RUNNING)
REENTRY_RPM = 5.5
REENTRY_S = 0.12
MIN_START_LINEAR = MIN_ACTIVE_RPM * MPS_PER_RPM
MIN_START_ANGULAR = 2 * MIN_START_LINEAR / WHEEL_SEPARATION_M


@dataclass(frozen=True)
class Limits:
    linear: float = MAX_LINEAR_MPS
    angular: float = MAX_ANGULAR_RPS
    wheel: float = MAX_WHEEL_RPM

    def __post_init__(self):
        if not (MIN_START_LINEAR <= self.linear <= MAX_LINEAR_MPS
                and MIN_START_ANGULAR <= self.angular <= MAX_ANGULAR_RPS
                and MIN_ACTIVE_RPM <= self.wheel <= MAX_WHEEL_RPM):
            raise ValueError('commissioning limits must contain the 5 RPM startup pair and obey phase maxima')

    def targets(self, components):
        requested, _ = wheel_targets(components)
        vx, wz = components[0], components[5]
        # Reserve trim even for asymmetric forward pairs. Interpolated setpoints
        # can cross the firmware sync band while slewing between those pairs.
        margin = SYNC_MARGIN_RPM if min(requested) > 0 and self.wheel >= 6.99999 else 0.0
        roundoff = 1 - 1e-7
        linear_cap = max(MIN_START_LINEAR, self.linear * roundoff)
        angular_cap = max(MIN_START_ANGULAR, self.angular * roundoff)
        ratio = max(1.0, abs(vx) / linear_cap, abs(wz) / angular_cap,
                    max(map(abs, requested)) / (self.wheel - margin))
        return requested, tuple(rpm / ratio for rpm in requested), (vx / ratio, wz / ratio)


class WheelDrive(MotorFeedback):
    def __init__(self, uart, mode=Mode.READ_ONLY, *, limits=Limits(), metrics=None, **kwargs):
        super().__init__(uart, mode, **kwargs)
        self.metrics, self.limits = metrics, limits
        self.requested_body = self.limited_body = None
        self.stop_reason = None
        self.low_inhibited = False
        self.zero_after_inhibit = False
        self.reentry = None
        self.encoder_boot = None
        self.encoder_valid = False
        self.encoder_invalid_reason = None
        self.previous_encoder = None
        self.feedback_stamp_ns = None

    def query(self):
        previous = self.previous_encoder
        started = time.monotonic() if self.metrics else None
        try:
            feedback = super().query()
            self.feedback_stamp_ns = self.wall_ns()
        finally:
            if self.metrics:
                self.metrics.sample('uart_query_ms', (time.monotonic() - started) * 1000)
        if self.encoder_boot is None:
            self.encoder_boot = feedback.boot
        if self.encoder_boot is None:
            self.encoder_valid = False
        elif feedback.boot != self.encoder_boot:
            self.encoder_invalid_reason = 'firmware boot identity changed'
        elif feedback.reason == 'ENCODER':
            self.encoder_invalid_reason = 'firmware encoder fault'
        elif previous is not None:
            previous_ticks, previous_at = previous
            # Bound jumps by the firmware's existing 160 RPM measured speed ceiling.
            max_delta = 200 + (self.feedback_at - previous_at) * 160 * CPR / 60
            if any(abs(a - b) > max_delta for a, b in zip(feedback.ticks, previous_ticks)):
                self.encoder_invalid_reason = 'discontinuous encoder count'
        self.previous_encoder = feedback.ticks, self.feedback_at
        self.encoder_valid = self.encoder_boot is not None and self.encoder_invalid_reason is None
        return feedback

    def check_feedback(self, **kwargs):
        if self.encoder_invalid_reason:
            raise ProtocolError(self.encoder_invalid_reason)
        super().check_feedback(**kwargs)

    def begin_stop(self, reason='PREFLIGHT'):
        self.stop_reason = reason
        self.reentry = None
        super().begin_stop()

    def readmit(self, source_ns):
        minimum = MIN_ACTIVE_RPM if self.zero_after_inhibit else REENTRY_RPM
        if any(0 < abs(rpm) < minimum for rpm in self.limited):
            self.reentry = None
            return False
        pattern = directions(self.limited)
        if self.reentry:
            since, last, previous_pattern, count = self.reentry
        else:
            since, last, previous_pattern, count = source_ns, source_ns, pattern, 0
        if pattern != previous_pattern or source_ns - last >= DEADMAN_NS:
            since, count = source_ns, 0
        self.reentry = (since, source_ns, pattern, count + 1)
        if count + 1 >= 3 and source_ns - since >= round(REENTRY_S * NS):
            self.low_inhibited = self.zero_after_inhibit = False
            self.reentry = None
            return True
        return False

    def shutdown(self, *, stationary=False):
        if not self.bench and not stationary:
            return super().shutdown()
        if self.bench:
            self.latch('operator cancellation or ROS shutdown')
        try:
            self.verify_stationary_stop()
        except (RuntimeError, OSError) as exc:
            self.report(f'FINAL STATIONARY STOP UNVERIFIED: {exc}. CUT MOTOR POWER PHYSICALLY.')
            return False
        self.report('Final STOP and stationary feedback verified')
        return True
