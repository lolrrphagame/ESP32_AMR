#!/usr/bin/env python3
"""AMR Bridge V3.3 with UART safe startup for ROS 2 Humble."""
import sys
from functools import partial

from amr_ground_protocol import CLOCK_OFFSET_NS
from amr_ros2_bridge_v3 import DEADMAN_S, ProtocolError, State, ZERO
from amr_ros2_bridge_v3_2 import ACTIVE, BridgeV32, main as commissioning_cli, run_ros as run_commissioning

from amr_firmware_link import (CAPS, LOW_CAPS, STARTUP_TIMEOUT_S, UART_EVENTS, VERSION,
                               VERSION_READ_ONLY, FirmwareLink, UartDiagnostics)


class BridgeV33(FirmwareLink, BridgeV32):
    """Legacy commissioning bridge using the safe UART handshake."""

    def tick(self):
        super().tick()
        self.poll_fault_diagnostics()


run_ros = partial(run_commissioning, bridge_class=BridgeV33)


class ManagedNavBridge(BridgeV33):
    """Gate the protected Nav2 writer behind a supervised operator release."""

    starts_arm_budget = False

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.navigation_authorized = False
        self.feedback_deadline = None
        self.navigation_paused = False
        self.goal_at = 0
        self.authorization_cutoff = None

    def manage(self, command):
        if self.state == State.FAULT_LATCHED:
            return
        try:
            if command == 'pause':
                self.pause_navigation()
                return
            if not (command == 'authorize' and not self.navigation_authorized
                    and self.state == State.READY and self.command_at is None and self.stop_verified
                    and self.feedback.stationary and self.now() - self.feedback_at < DEADMAN_S):
                raise ProtocolError('Navigation release requires fresh stationary STOP')
            self.require_authority()
            self.authorization_cutoff = self.source_cutoff = self.wall_ns()
            self.navigation_authorized = True
            self.navigation_paused = False
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))

    def pause_navigation(self):
        if not self.navigation_authorized:
            return
        self.navigation_authorized = False
        self.navigation_paused = True
        self.feedback_deadline = None
        if self.command_at is not None or self.state in ACTIVE:
            self.begin_stop('NAVIGATION_FEEDBACK_PAUSE')

    def navigation_command_age(self, stamp, wall, age):
        if wall + CLOCK_OFFSET_NS >= stamp.health_until_ns:
            return None
        return age

    def tick(self):
        try:
            if self.feedback_expired():
                self.pause_navigation()
        except (RuntimeError, OSError) as exc:
            self.latch(str(exc))
        super().tick()

    def feedback_expired(self):
        return (self.command_at is not None and self.feedback_deadline is not None
                and self.wall_ns() + CLOCK_OFFSET_NS >= self.feedback_deadline)

    def send_velocity(self, starting):
        if self.feedback_expired():
            self.pause_navigation()
            return
        super().send_velocity(starting)

    def command(self, components, stamp, info):
        if self.navigation_authorized:
            super().command(components, stamp, info)

    def admit_motion(self, stamp, active):
        if stamp.goal_at_ns is None or not 0 < stamp.goal_at_ns <= stamp.source_ns:
            raise ProtocolError('missing or invalid Nav2 goal timestamp')
        if (self.authorization_cutoff is not None
                and stamp.goal_at_ns - CLOCK_OFFSET_NS <= self.authorization_cutoff):
            return False
        if stamp.goal_at_ns < self.goal_at:
            return False
        if stamp.goal_at_ns > self.goal_at:
            self.goal_at = stamp.goal_at_ns
            if active or self.command_at is not None:
                self.begin_stop('NAV2_GOAL_CHANGED')
                return False
        self.feedback_deadline = stamp.health_until_ns
        return True

    def status(self):
        result = super().status()
        result['navigation_authorized'] = self.navigation_authorized
        result['navigation_paused'] = self.navigation_paused
        return result


def main():
    return commissioning_cli(runner=run_ros, description=__doc__)


if __name__ == '__main__':
    sys.exit(main())
