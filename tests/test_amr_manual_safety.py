"""Manual command admission tests with the real V3.3 bridge and a simulated UART."""
import math
from types import SimpleNamespace

from amr_manual_safety import SCAN_MAX_AGE_NS, safe_directions, scan_stamp
from amr_navigation_bridge import ManualBridge
from amr_navigation_link import VelocitySample, ZERO_TWIST
from amr_ros2_bridge_v3 import State, Uart
from test_amr_ros2_bridge_v3 import Clock
from test_amr_uart_startup import Firmware33

FORWARD = (.045, 0., 0., 0., 0., 0.)
REVERSE = (-.045, 0., 0., 0., 0., 0.)


class Controls:
    def __init__(self):
        self.clock = Clock()
        self.firmware = Firmware33(self.clock)
        self.bridge = ManualBridge(Uart(self.firmware, self.clock.now), monotonic=self.clock.now,
                                   wall_ns=self.clock.wall, sleep=self.advance, report=lambda _: None)
        self.bridge.start()
        self.bridge.update_writer(b'owner')
        self.settle()

    def advance(self, seconds):
        self.clock.seconds += seconds

    def settle(self):
        for _ in range(12):
            self.advance(.06)
            self.bridge.tick()
        assert self.bridge.state == State.READY

    def press(self):
        self.advance(.04)
        return self.clock.wall()

    def send(self, press, components=FORWARD, *, gid=b'owner', age=0., scan=True):
        self.advance(.06)
        now = self.clock.wall()
        if scan:
            self.bridge.update_scan(now, {-1, 0, 1})
        self.bridge.receive(VelocitySample(components, {}, gid, now - round(age * 1e9), f'manual/{press}'))
        self.bridge.tick()


def test_foreign_and_old_commands_cannot_arm():
    control = Controls()
    control.send(control.press(), gid=b'unselected')
    control.send(control.press(), age=.25)
    assert not control.firmware.armed
    control.send(control.press())
    assert control.firmware.running


def test_release_and_direction_change_retire_the_press():
    control = Controls()
    press = control.press()
    control.send(press)
    control.send(press, REVERSE)
    assert not control.firmware.armed
    control.settle()
    control.send(press, REVERSE)
    assert not control.firmware.armed
    fresh = control.press()
    control.send(fresh, REVERSE)
    assert control.firmware.running
    control.send(fresh, ZERO_TWIST)
    assert not control.firmware.armed


def test_source_watchdog_and_estop_require_new_admission():
    control = Controls()
    press = control.press()
    control.send(press)
    control.advance(.24)
    control.bridge.tick()
    assert control.bridge.manual_reason == 'MANUAL_COMMAND_EXPIRED'
    control.settle()
    control.send(press)
    assert not control.firmware.armed

    control.send(control.press())
    assert control.firmware.running
    control.bridge.estop = SimpleNamespace(healthy=lambda: False)
    control.bridge.tick()
    assert control.bridge.state == State.FAULT_LATCHED
    control.bridge.estop.healthy = lambda: True
    control.send(control.press())
    assert not control.firmware.armed


def test_stale_scan_stops_while_fresh_commands_continue():
    control = Controls()
    press = control.press()
    control.send(press)
    while control.clock.wall() - control.bridge.scan_at < SCAN_MAX_AGE_NS:
        control.send(press, scan=False)
    assert control.bridge.manual_reason == 'MANUAL_SCAN_EXPIRED'
    assert not control.firmware.armed
    control.settle()
    control.send(press)
    assert not control.firmware.armed


def test_unknown_rear_is_outside_the_forward_sweep():
    scan = SimpleNamespace(header=SimpleNamespace(frame_id='laser_frame',
                                                  stamp=SimpleNamespace(sec=100, nanosec=0)),
                           range_min=.15, range_max=12., angle_min=-math.pi, angle_max=math.pi,
                           angle_increment=math.pi / 180,
                           ranges=[math.nan if i < 25 or i > 335 else 3. for i in range(361)])
    fixed = SimpleNamespace(translation=SimpleNamespace(x=.03, y=-.01, z=.1),
                            rotation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    assert scan_stamp(scan) > 0
    assert safe_directions(scan, fixed) == {1}
    scan.ranges[180] = .22
    assert not safe_directions(scan, fixed)
    scan.range_max = .18
    assert not safe_directions(scan, fixed)
