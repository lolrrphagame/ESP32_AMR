"""The single DDS command boundary between local Humble Nav2 and the Pi UART."""
import ctypes as ct
import fcntl
import math
import os
from pathlib import Path
import time
from dataclasses import dataclass

from amr_ground_protocol import AuthorityError, CLOCK_OFFSET_NS, NS, command_qos

CONTROLLER_TOPIC = '/amr/nav2_cmd_vel'
# A distinct topic makes a mixed-version rollout fail closed.
MOTOR_TOPIC = '/amr/navigation_cmd_vel'
COMMAND_FRAME = 'base_link'
NAVIGATION_STATE = '/amr/navigation_state'
BRIDGE_NODE = 'amr_serial_bridge'
SOURCE_NODE = 'amr_navigation_velocity'
ZERO_TWIST = (0.,) * 6
LINEAR_SPEEDS = (.045, .05)
ANGULAR_SPEEDS = (.20, .25)


def endpoint(node, topic, name, namespace='/', *, previous=None):
    writers = node.get_publishers_info_by_topic(topic)
    return sole_writer(writers, name, namespace) if writers else previous


def sole_writer(writers, name, namespace='/'):
    if len(writers) == 1 and (writers[0].node_namespace, writers[0].node_name) == (namespace, name):
        return bytes(writers[0].endpoint_gid)
    return None


class EstopContact:
    """Watch the Pi input from the independently wired E-stop auxiliary contact."""

    def __init__(self, device):
        import gpiod

        chip, separator, offset = device.rpartition(':')
        if not separator or not chip.startswith('/dev/gpiochip') or not offset.isdecimal():
            raise ValueError('E-stop GPIO must be /dev/gpiochipN:offset')
        self.chip = gpiod.Chip(chip)
        self.line = self.chip.get_line(int(offset))
        self.line.request(consumer='amr-estop', type=gpiod.LINE_REQ_EV_BOTH_EDGES,
                          flags=gpiod.LINE_REQ_FLAG_BIAS_PULL_DOWN)

    def healthy(self):
        # Latch even a press/release that happened entirely between two UART ticks.
        if self.line.event_wait(sec=0):
            self.line.event_read()
            return False
        return self.line.get_value() == 1


@dataclass(frozen=True)
class VelocitySample:
    components: tuple
    info: dict
    gid: bytes
    stamp: int
    frame: str


class VelocityReader:
    """Use an unspun node to take depth-one samples with their exact DDS writer."""

    def __init__(self, node, message, topic, library, *, stamped=False):
        self.node, self.topic = node, topic
        self.subscription = node.create_subscription(message, topic, lambda _: None, command_qos())
        self.take = ct.CDLL(library).amr_take_velocity
        self.take.argtypes = [ct.c_void_p, ct.POINTER(ct.c_double), ct.POINTER(ct.c_int64),
                              ct.POINTER(ct.c_uint8), ct.POINTER(ct.c_char), ct.c_int]
        self.take.restype = ct.c_int
        self.values, self.stamps = (ct.c_double * 6)(), (ct.c_int64 * 3)()
        self.gid, self.frame = (ct.c_uint8 * 24)(), ct.create_string_buffer(160)
        self.stamped = stamped

    def local_writer(self, name, previous=None):
        writer = endpoint(self.node, self.topic, name, previous=previous)
        # A DDS endpoint retains its host identity for the lifetime of its GID.
        # Still inspect the current publisher set on every call to reject conflicts.
        if writer is None or writer == previous:
            return writer
        for sub in self.node.get_subscriptions_info_by_topic(self.topic):
            if (sub.node_namespace, sub.node_name) == ('/', self.node.get_name()):
                # Fast DDS uses the first four GUID bytes for same-host comparison.
                if bytes(sub.endpoint_gid)[:4] == writer[:4]:
                    return writer
        return None

    def read(self):
        with self.subscription.handle:
            result = self.take(self.subscription.handle.pointer, self.values, self.stamps,
                               self.gid, self.frame, self.stamped)
        if result < 0:
            raise AuthorityError('Failed to read velocity sample and DDS metadata')
        if result == 0:
            return None
        try:
            frame = self.frame.value.decode('ascii')
        except UnicodeDecodeError:
            frame = ''
        return VelocitySample(tuple(self.values), dict(source_timestamp=self.stamps[0],
                                                         received_timestamp=self.stamps[1]),
                              bytes(self.gid), self.stamps[2], frame)


def is_web_goal(goal_id):
    return bytes(goal_id.uuid).startswith(b'PBL4')


def web_goal_lease(goal_id):
    """Read a same-host lease which the kernel releases on owner exit."""
    token = bytes(goal_id.uuid)
    if len(token) != 16 or not is_web_goal(goal_id):
        return b''
    path = Path('/tmp') / f'my-amr-bringup-{os.getuid()}' / f'web-{token.hex()}'
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
        try:
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                lease = os.pread(fd, 24, 0)
                if len(lease) >= 8 and time.monotonic_ns() < int.from_bytes(lease[:8], 'big'):
                    return lease
            return b''
        finally:
            os.close(fd)
    except OSError:
        return b''


def web_goal_owned(goal_id):
    return bool(web_goal_lease(goal_id))


def valid_pose(position, rotation):
    return (all(math.isfinite(v) for v in (position.x, position.y, position.z))
            and abs(sum(v * v for v in (rotation.x, rotation.y, rotation.z, rotation.w)) - 1.) < .01)


def usable_scan(msg):
    return (msg.header.frame_id == 'laser_frame'
            and all(math.isfinite(value) for value in (
                msg.range_min, msg.range_max, msg.angle_min, msg.angle_max, msg.angle_increment))
            and 0. <= msg.range_min < msg.range_max and msg.range_max >= .1
            and 0. < msg.angle_increment and msg.angle_min < msg.angle_max
            and len(msg.ranges) > 1
            and any(math.isfinite(r) and r > 0. and msg.range_min <= r <= msg.range_max
                    for r in msg.ranges))


class FeedbackWindow:
    # Oldest scan/AMCL stamp: reported 256 ms scan time + 263 ms publication gap.
    lifetime = dict(scan=520_000_000, localization=520_000_000, odom=300_000_000)

    def __init__(self, amcl_tolerance):
        self.stamps = dict(scan=0, odom=0, localization=0)
        self.observed = {}
        self.last_update = {}
        self.interval_ms = {}
        self.amcl_offset = round(amcl_tolerance * NS)

    def record(self, key, header, offset=0, *, valid=True):
        ns = header.stamp.sec * NS + header.stamp.nanosec - offset
        self.observed[key] = ns
        now = time.monotonic_ns()
        if key in self.last_update:
            self.interval_ms[key] = (now - self.last_update[key]) / 1e6
        self.last_update[key] = now
        if not valid or not 0 < ns <= time.time_ns():
            self.stamps[key] = 0
        else:
            self.stamps[key] = ns

    def scan(self, msg):
        self.record('scan', msg.header, valid=usable_scan(msg))

    def odom(self, msg):
        pose = msg.pose.pose
        valid = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                 and valid_pose(pose.position, pose.orientation))
        self.record('odom', msg.header, valid=valid)

    def tf(self, msg):
        for transform in msg.transforms:
            if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                self.record('localization', transform.header, self.amcl_offset,
                            valid=valid_pose(transform.transform.translation, transform.transform.rotation))

    def valid_until(self):
        return min(self.deadline(key) for key in self.stamps)

    def deadline(self, key):
        return self.stamps[key] + self.lifetime[key] - CLOCK_OFFSET_NS

    def failures(self, wall):
        return [key for key in self.stamps if wall >= self.deadline(key)]

    def describe(self, key, wall):
        stamp = self.observed.get(key)
        age = f'{(wall - stamp)/1e6:.1f}' if stamp else 'missing'
        return (f'{key} valid={bool(self.stamps[key])} age_ms={age} limit_ms={(self.lifetime[key]-CLOCK_OFFSET_NS)/1e6:.0f} '
                f'update_interval_ms={self.interval_ms.get(key, float("nan")):.1f}')

    def subscribe(self, node, register=None):
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import qos_profile_sensor_data
        subscribe = register or node.create_subscription
        for msg, topic, callback in ((LaserScan, '/scan', self.scan), (Odometry, '/odom', self.odom),
                                     (TFMessage, '/tf', self.tf)):
            subscribe(msg, topic, callback, qos_profile_sensor_data)
