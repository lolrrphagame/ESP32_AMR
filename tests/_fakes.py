"""Shared fake-firmware test infrastructure (Clock, Firmware) for the active-path
ESP32_AMR test files (test_amr_manual_safety.py, test_amr_navigation.py, ...).

Firmware simulates the real V3.3 SAFE_STARTUP wire protocol implemented in
amr_firmware_link.FirmwareLink: the VER/CAPS exchange, the LINK_BEGIN/LINK_STEP/
LINK_COMMIT handshake that FirmwareLink.start() performs before admitting any
motion command, Q status with the PV=3.3/LS=/SU= fields FirmwareLink._parse_feedback
checks, UART_DIAG, and plain ARM_CONT/V motor commands.

This is NOT legacy bridge logic. amr_firmware_link.py is an active module used by
ContinuousBridge/NavigationBridge/ManualBridge (amr_navigation_bridge.py) --
every one of them performs this exact handshake in .start() via FirmwareLink.
The retired amr_ros2_bridge_v3_3.py/test_amr_uart_startup.py tested an earlier
copy of the same protocol under its original commissioning name (BridgeV33,
Firmware33); this fake is a trimmed port of that fixture with the ARM_LOW
bench-characterization mode and per-event UART_DIAG breakdowns removed, since no
active bridge test exercises them -- only the handshake and ordinary motion.
"""
from amr_firmware_link import CAPS, LOW_CAPS, UART_EVENTS, VERSION, VERSION_READ_ONLY
from amr_motor_uart import ZERO

FORWARD = (0.05, 0, 0, 0, 0, 0)
REVERSE = (-0.05, 0, 0, 0, 0, 0)
STOPPED = (0, 0, 0, 0, 0, 0)

_ZERO_EVENTS = ','.join('0' for _ in UART_EVENTS)


class Clock:
    def __init__(self):
        self.seconds = 1.0

    def now(self):
        return self.seconds

    def wall(self):
        return 1_700_000_000_000_000_000 + round(self.seconds * 1e9)


class Firmware:
    """Fake V3.3 SAFE_STARTUP firmware UART."""

    def __init__(self, clock, read_only=False):
        self.clock = clock
        self.read_only = read_only
        self.rx = bytearray()
        self.log = []
        self.override = {}
        self.armed = self.running = False
        self.still = True
        self.fault = None
        self.boot = 'aaccee01'
        self.ue = self.cf = 0
        self.speed = ZERO
        self.duty = (0.0, 0.0)
        self.ticks = (0, 0)
        self.arm_at = self.last_v = None
        self.link = 'WAIT_LINK'
        self.challenge = None
        self.attempts = 0
        self.proofs = 0
        self.stopped = False
        self.last_event = 'NONE'
        self.last_us = 0
        self.established = False

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, size):
        if not self.rx:
            self.clock.seconds += 0.004
        result = bytes(self.rx[:size])
        del self.rx[:size]
        return result

    def expire(self):
        if self.running and self.clock.now() - self.last_v >= 0.30:
            self.trip('HEARTBEAT')
        elif self.armed and not self.running and self.arm_at is not None and self.clock.now() - self.arm_at >= 5:
            self.armed = False

    def trip(self, reason):
        self.fault = reason
        self.cf += 1
        self.armed = self.running = False
        if self.established:
            self.link = 'FAULT_LATCHED'

    def reply(self, line):
        if line == 'VER':
            return VERSION_READ_ONLY if self.read_only else VERSION
        if line == 'CAPS':
            return LOW_CAPS
        if line == 'Q':
            status = (f'STATUS A={int(self.armed)} RUN={int(self.running)} '
                      f'L=+0.0/{self.speed[0]} R=+0.0/{self.speed[1]} '
                      f'TL={self.ticks[0]} TR={self.ticks[1]} UE={self.ue} CF={self.cf} '
                      f'DL={self.duty[0]} DR={self.duty[1]} '
                      f'MODE={"CONT" if self.armed else "IDLE"} FL={int(bool(self.fault))} '
                      f'FR={self.fault or "NONE"} ST={int(self.still and not self.running)} '
                      f'BOOT={self.boot}')
            return f'{status} PV=3.3 SC=+0.00 LS={self.link} SU=0'
        if line == 'UART_DIAG':
            return (f'UART_DIAG BOOT={self.boot} LS={self.link} '
                    f'READY={int(self.link == "LINK_READY")} SU=0 UE=0 '
                    f'LAST={self.last_event} US={self.last_us} S={_ZERO_EVENTS} O={_ZERO_EVENTS}')
        if line == 'STOP':
            self.running = self.armed = False
            self.speed = ZERO
            self.duty = (0.0, 0.0)
            if self.link == 'HANDSHAKE':
                self.stopped = True
                self.proofs = 0
            return 'OK STOP'
        if line.startswith('T '):
            return 'ACK ' + line[2:]
        if line.startswith('LINK_BEGIN '):
            if self.fault:
                return 'ERR FAULT'
            self.link = 'HANDSHAKE'
            self.attempts += 1
            self.challenge = f'{self.attempts:016x}'
            self.stopped = False
            self.proofs = 0
            client = line.split()[1]
            return f'LINK_BEGIN {self.boot} {client} {self.challenge}'
        if line.startswith(('LINK_STEP ', 'LINK_COMMIT ')):
            command, boot, token, *steps = line.split()
            if self.fault:
                return 'ERR FAULT'
            if self.link != 'HANDSHAKE' or boot != self.boot or token != self.challenge or not self.stopped:
                return 'ERR LINK_PROOF'
            if command == 'LINK_STEP':
                if int(steps[0]) != self.proofs + 1:
                    return 'ERR LINK_PROOF'
                self.proofs += 1
            elif self.proofs < 5 or not self.still or self.armed or self.running:
                return 'ERR LINK_PROOF'
            else:
                self.link = 'LINK_READY'
                self.established = True
                self.challenge = None
            return 'OK ' + line
        if line in ('ARM', 'ARM_CONT'):
            if self.link != 'LINK_READY':
                return 'ERR FAULT' if self.fault else 'ERR LINK_NOT_READY'
            if self.fault or not self.still:
                return 'ERR ARM'
            self.armed = True
            self.arm_at = self.clock.now()
            return 'OK ARMED CONT'
        if line.startswith('V '):
            if self.link != 'LINK_READY':
                return 'ERR FAULT' if self.fault else 'ERR LINK_NOT_READY'
            if self.armed:
                self.running = True
                self.last_v = self.clock.now()
                self.duty = (15.2, 14.0)
                return 'OK V'
        return 'ERR COMMAND'

    def write(self, frame):
        self.expire()
        line = frame.decode('ascii').removesuffix('\r')
        self.log.append(line)
        response = self.override[line] if line in self.override else self.reply(line)
        if response is not None:
            self.rx.extend((response + '\r\n').encode('ascii'))
        return len(frame)

    def fileno(self):
        return -1

    def close(self):
        self.closed = True
