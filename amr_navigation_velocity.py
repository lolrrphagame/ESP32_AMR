#!/usr/bin/env python3
"""Stop velocity and cancel affected native actions on feedback loss and retain eligible tasks across short LiDAR gaps."""
import argparse
from dataclasses import dataclass
import json
import math
import time

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, CommandStamp, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, command_qos, metadata_executor, token_valid)
from amr_navigation_link import (BRIDGE_NODE, CONTROLLER_TOPIC, MOTOR_TOPIC, NAVIGATION_STATE,
                                 SOURCE_NODE, ZERO_TWIST, FeedbackWindow, VelocityReader, endpoint,
                                 is_web_goal, valid_pose, web_goal_owned)
from amr_ros2_bridge_v3 import wheel_targets

NAVIGATE = '/navigate_to_pose'
ROUTE = '/navigate_through_poses'
WAYPOINTS = '/follow_waypoints'
FOLLOW_PATH = '/follow_path'
ACTIONS = (NAVIGATE, ROUTE, WAYPOINTS, FOLLOW_PATH)
ACCEPTED, EXECUTING, CANCELING, CANCELED, ABORTED = (1, 2, 3, 5, 6)
# The 500 ms motion deadline is unchanged. Bound task retention to two
# observation periods to allow one new scan, a costmap cycle and UART settle.
SCAN_HOLD_S = 1.0
COSTMAP_FOOTPRINT = '/local_costmap/published_footprint'


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def goal_id(info):
    return bytes(info.goal_id.uuid)


@dataclass
class ScanHold:
    started: float
    goal: bytes
    watched: frozenset
    scan_stamp: int
    child: bytes | None
    recovered_at: int = 0
    canceled: bool = False


class NavigationFeedback(FeedbackWindow):
    lifetime = {**FeedbackWindow.lifetime, 'odom_tf': FeedbackWindow.lifetime['odom']}

    def __init__(self, tolerance):
        super().__init__(tolerance)
        self.stamps['odom_tf'] = 0
        self.invalid = {}
        self.invalid_since_check = {}
        self.scan_timing = None

    def scan_with_timing(self, msg, metadata):
        wall = time.time_ns()
        self.scan(msg)
        self.scan_timing = None
        if metadata and metadata.get('source_timestamp', 0) > 0 and metadata.get('received_timestamp', 0) > 0:
            source, received = metadata['source_timestamp'], metadata['received_timestamp']
            acquisition_ms = (source - stamp_ns(msg.header.stamp)) / 1e6
            self.scan_timing = (msg.scan_time * 1000, acquisition_ms, (received - source) / 1e6,
                                (wall - received) / 1e6, (wall - stamp_ns(msg.header.stamp)) / 1e6)

    def record(self, key, header, offset=0, *, valid=True):
        stamp = stamp_ns(header.stamp) - offset
        wall = time.time_ns()
        # Wheel and LiDAR stamps originate on the Pi. AMCL publishes locally.
        skew = 0 if key == 'localization' else CLOCK_OFFSET_NS
        super().record(key, header, offset, valid=valid)
        if valid and 0 < stamp <= wall + skew:
            self.stamps[key] = stamp
            self.invalid.pop(key, None)
        else:
            self.stamps[key] = 0
            self.invalid[key] = (f'future timestamp ({(stamp - wall) / 1e6:.1f} ms)'
                                 if valid and stamp > wall + skew else 'invalid sample')
            self.invalid_since_check[key] = self.invalid[key]

    def odom(self, msg):
        pose = msg.pose.pose
        twist = msg.twist.twist
        valid = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                 and valid_pose(pose.position, pose.orientation)
                 and all(math.isfinite(getattr(vector, axis))
                         for vector in (twist.linear, twist.angular) for axis in 'xyz'))
        self.record('odom', msg.header, valid=valid)
        if not valid:
            self.invalid['odom'] = (f'frames {msg.header.frame_id!r}/{msg.child_frame_id!r}'
                                    if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_link')
                                    else 'nonfinite odometry or invalid quaternion')
            self.invalid_since_check['odom'] = self.invalid['odom']

    def tf(self, msg):
        super().tf(msg)
        for transform in msg.transforms:
            if (transform.header.frame_id, transform.child_frame_id) == ('odom', 'base_link'):
                self.record('odom_tf', transform.header,
                            valid=valid_pose(transform.transform.translation, transform.transform.rotation))

    def describe(self, key, wall):
        text = super().describe(key, wall)
        if key in self.invalid:
            return f'{text} ({self.invalid[key]})'
        if key == 'scan' and self.scan_timing is not None:
            scan, acquisition, dds, queue, receipt_age = self.scan_timing
            return (f'{text}, scan_time_ms={scan:.1f}, stamp_to_publish_ms={acquisition:.1f}, '
                    f'dds_ms={dds:.1f}, executor_ms={queue:.1f}, age_at_callback_ms={receipt_age:.1f}')
        return text


class GoalAdmission:
    """Native status is used only to retire old motion and enforce the selected interface."""

    def __init__(self, web_only):
        self.web_only = web_only
        self.cutoff = time.time_ns()
        self.recovering = True

    def recover(self, healthy, active, wall):
        if not healthy:
            self.recovering = True
        if self.recovering and healthy and not any(active.values()):
            self.cutoff = wall
            self.recovering = False
        return not self.recovering

    def select(self, active):
        roots = {name: entries for name, entries in active.items() if entries and name != FOLLOW_PATH}
        if not roots:
            return None, bool(active.get(FOLLOW_PATH))
        if WAYPOINTS in roots and ROUTE not in roots:
            # Native Waypoint Follower is the parent of its NavigateToPose goals.
            roots.pop(NAVIGATE, None)
        elif len(roots) != 1:
            return None, True
        name, entries = next(iter(roots.items()))
        for entry in entries:
            info = entry.goal_info
            if stamp_ns(info.stamp) <= self.cutoff:
                return None, True
            if self.web_only:
                if not web_goal_owned(info.goal_id):
                    return None, True
            elif is_web_goal(info.goal_id):
                return None, True
        if name == WAYPOINTS:
            # The stock follower creates ordinary child IDs under the RViz owner.
            # Web sends NavigateThroughPoses, whose UUID retains its backend lease.
            if self.web_only or any(is_web_goal(entry.goal_info.goal_id) for entry in active.get(NAVIGATE, ())):
                return None, True
        executing = [entry for entry in entries if entry.status == EXECUTING]
        if any(entry.status == CANCELING for entry in entries) or len(executing) != 1:
            return None, False
        return executing[0].goal_info, False


class NavigationVelocity:
    def __init__(self, node, reader_node, executor, library, tolerance, *, web_only, stationary_only):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import PolygonStamped, Twist, TwistStamped
        from lifecycle_msgs.msg import State, TransitionEvent
        from lifecycle_msgs.srv import GetState
        from rclpy.qos import qos_profile_action_status_default
        from rclpy.time import Time
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self.reader = VelocityReader(reader_node, Twist, CONTROLLER_TOPIC, library)
        self.publisher = node.create_publisher(TwistStamped, MOTOR_TOPIC, command_qos())
        self.readiness = node.create_publisher(String, NAVIGATION_STATE, qos_profile_action_status_default)
        self.twist_message, self.string_message = TwistStamped, String
        self.feedback = NavigationFeedback(tolerance)
        def feedback_subscription(kind, topic, callback, qos):
            if topic == '/scan':
                return executor.subscribe(node, kind, topic, self.feedback.scan_with_timing, qos)
            return node.create_subscription(kind, topic, callback, qos)

        self.feedback.subscribe(node, feedback_subscription)
        # Humble publishes this after updating layers. Use the DDS publication
        # stamp because its header carries the robot pose's measurement time.
        executor.subscribe(node, PolygonStamped, COSTMAP_FOOTPRINT, self.costmap_updated, 1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.time = Time
        self.latest_time = Time()
        self.web_only = web_only and not stationary_only
        self.stationary_only = stationary_only
        self.admission = GoalAdmission(self.web_only)
        self.status = {}
        self.drive = {}
        self.epoch = None
        self.feedback_stop_ns = 0
        self.costmap_updated_ns = 0
        self.hold = None
        self.bridge_writer = None
        self.controller = None
        self.last_motion = 0
        self.last_controller_stamp = 0
        self.last_motion_scan_limited = False
        self.last_motion_goal = None
        self.last_publish = 0
        self.last_reason = None
        self.last_readiness = None
        self.last_status_publish = 0.
        self.next_cancel = 0
        self.cancel_request = CancelGoal.Request
        self.active_state = State.PRIMARY_STATE_ACTIVE
        self.lifecycle = {}
        self.lifecycle_pending = {}
        self.lifecycle_request = GetState.Request
        self.lifecycle_clients = {name: node.create_client(GetState, f'/{name}/get_state')
                                  for name in ('controller_server', 'bt_navigator', 'waypoint_follower')}
        for name in self.lifecycle_clients:
            def transition(message, server=name):
                self.lifecycle[server] = message.goal_state.id
            node.create_subscription(TransitionEvent, f'/{name}/transition_event', transition, 10)
        self.clients = {name: node.create_client(CancelGoal, name + '/_action/cancel_goal')
                        for name in ACTIONS}
        for name in ACTIONS:
            node.create_subscription(GoalStatusArray, name + '/_action/status',
                                     lambda msg, action=name: self.actions(action, msg),
                                     qos_profile_action_status_default)
        node.create_subscription(String, STATUS_TOPIC, self.bridge_status, command_qos())
        node.create_timer(.02, self.tick)

    def actions(self, name, message):
        if self.hold and any(goal_id(entry.goal_info) in self.hold.watched
                             and (entry.status in (CANCELING, CANCELED)
                                  or name != FOLLOW_PATH and entry.status == ABORTED)
                             for entry in message.status_list):
            self.hold.canceled = True
        self.status[name] = [entry for entry in message.status_list
                             if entry.status in (ACCEPTED, EXECUTING, CANCELING)]

    def costmap_updated(self, _, metadata):
        source = metadata.get('source_timestamp', 0) if metadata else 0
        if self.costmap_updated_ns < source <= time.time_ns():
            self.costmap_updated_ns = source

    def retained_goal(self, goal, active, failed, authority_ok, bridge_stopped, now):
        hold = self.hold
        # AMCL may retain the timestamp of the last scan, so its freshness can
        # lapse alongside the scan. Independent TF or odometry faults stay hard.
        scan_only = set(failed) <= {'scan', 'localization'} and all(
            self.feedback.stamps[key] for key in failed)
        if 'localization' in failed:
            reference = hold.scan_stamp if hold else self.feedback.stamps['scan']
            scan_only = scan_only and abs(self.feedback.stamps['localization'] - reference) <= CLOCK_OFFSET_NS
        if not (authority_ok and goal and scan_only):
            self.hold = None
            return False
        if not (hold or 'scan' in failed or bridge_stopped and self.last_motion_scan_limited):
            return False
        if any(entry.status == CANCELING for entries in active.values() for entry in entries):
            self.hold = None
            return False
        # FollowWaypoints owns its current NavigateToPose child. Require the
        # same child to avoid treating a competing native pose goal as recovery.
        children = active[NAVIGATE]
        child = (goal_id(children[0].goal_info) if active[WAYPOINTS] and len(children) == 1
                 else None)
        if hold is None:
            if self.last_motion_goal != goal_id(goal) or (active[WAYPOINTS] and child is None):
                return False
            watched = frozenset(goal_id(entry.goal_info)
                                for entries in active.values() for entry in entries)
            self.hold = ScanHold(now, goal_id(goal), watched, self.feedback.stamps['scan'], child)
            return True
        if (hold.canceled or goal_id(goal) != hold.goal or child != hold.child
                or now - hold.started >= SCAN_HOLD_S):
            self.hold = None
            return False
        if failed or bridge_stopped:
            hold.recovered_at = 0
        return True

    def lifecycle_ready(self):
        # Seed from GetState on discovery. Subsequent updates come from native transitions.
        for name, client in self.lifecycle_clients.items():
            pending = self.lifecycle_pending.get(name)
            if not client.service_is_ready():
                self.lifecycle.pop(name, None)
                if pending is not None:
                    pending.cancel()
                    del self.lifecycle_pending[name]
            elif pending is not None and pending.done():
                result = pending.result()
                if result is not None:
                    self.lifecycle.setdefault(name, result.current_state.id)
                del self.lifecycle_pending[name]
            elif name not in self.lifecycle and pending is None:
                self.lifecycle_pending[name] = client.call_async(self.lifecycle_request())
        return all(self.lifecycle.get(name) == self.active_state for name in self.lifecycle_clients)

    def bridge_status(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if (isinstance(status, dict) and token_valid(status.get('command_epoch'))
                and type(status.get('status_stamp_ns')) is int):
            self.drive = status

    def cancel(self, active, now):
        if now < self.next_cancel:
            return
        self.next_cancel = now + .25
        for name, entries in active.items():
            client = self.clients[name]
            if client.service_is_ready():
                for entry in entries:
                    if entry.status != CANCELING:
                        request = self.cancel_request()
                        request.goal_info.goal_id = entry.goal_info.goal_id
                        client.call_async(request)

    def send(self, components, source, deadline):
        now = time.time_ns()
        stamp = CommandStamp(self.epoch, self.epoch, 'nav2', source, now, deadline)
        message = self.twist_message()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(now, NS)
        message.header.frame_id = stamp.frame
        (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
         message.twist.angular.x, message.twist.angular.y, message.twist.angular.z) = components
        self.publisher.publish(message)
        self.last_publish = now
        self.last_motion = source if any(components) else 0

    def tick(self):
        wall, now = time.time_ns(), time.monotonic()
        drive = self.drive
        epoch = drive.get('command_epoch')
        bridge_writer = endpoint(self.node, STATUS_TOPIC, BRIDGE_NODE)
        bridge_age = wall - drive.get('status_stamp_ns', 0)
        bridge_live = bridge_writer is not None and -CLOCK_OFFSET_NS <= bridge_age < DEADMAN_NS
        controller = self.reader.local_writer('controller_server')
        changed = ((self.epoch is not None and self.epoch != epoch)
                   or (self.bridge_writer is not None and self.bridge_writer != bridge_writer)
                   or (self.controller is not None and self.controller != controller))
        self.epoch = epoch if bridge_live else None
        self.bridge_writer, self.controller = bridge_writer, controller
        active = {name: self.status.get(name, []) for name in ACTIONS}
        failed = self.feedback.failures(wall)
        invalid = self.feedback.invalid_since_check
        problems = [self.feedback.describe(key, wall) for key in failed]
        problems.extend(f'{key}: {reason}' for key, reason in invalid.items() if key not in failed)
        tf_ok = self.buffer.can_transform('map', 'laser_frame', self.latest_time)
        if not tf_ok:
            problems.append('TF map → laser_frame unavailable')
        nav_ok = self.lifecycle_ready() and controller and all(
            client.service_is_ready() for client in self.clients.values())
        if not nav_ok:
            problems.append('Nav2 action or controller unavailable')
        bridge_ok = bridge_live and drive.get('navigation_authorized') and not changed
        if not bridge_ok:
            problems.append('Motor Bridge unavailable or awaiting a fresh command link')
        stationary = self.stationary_only or drive.get('stationary_only')
        if stationary:
            problems.append('Stationary-only bringup')
        feedback_stop = drive.get('feedback_stop_ns', 0)
        bridge_stopped = bridge_ok and feedback_stop != self.feedback_stop_ns and bool(feedback_stop)
        self.feedback_stop_ns = feedback_stop
        info, forbidden = self.admission.select(active) if not self.admission.recovering else (None, True)
        was_holding = self.hold is not None
        holding = self.retained_goal(info, active, failed, (
            not invalid and tf_ok and nav_ok and bridge_ok and not stationary and
            drive.get('scan_resume_allowed') is True and not forbidden
        ), bridge_stopped, now)
        invalid.clear()
        if not holding and (was_holding or bridge_stopped):
            problems.append('LiDAR hold ended without a safe continuation')
        ready = self.admission.recover(holding or not problems, active, wall)
        if not ready or forbidden:
            self.cancel(active, now)
        goal = stamp_ns(info.stamp) if ready and not forbidden and info else None
        resume_after = 0
        if holding:
            hold = self.hold
            scan = self.feedback.stamps['scan']
            scan_tf = not failed and scan > hold.scan_stamp and self.buffer.can_transform(
                'odom', 'laser_frame', self.time(nanoseconds=scan))
            if scan_tf and drive.get('stationary_ready') is True:
                if not hold.recovered_at:
                    hold.recovered_at = wall
                if (self.costmap_updated_ns > hold.recovered_at
                        and endpoint(self.node, COSTMAP_FOOTPRINT, 'local_costmap', '/local_costmap')
                        and sum(entry.status == EXECUTING for entry in active[FOLLOW_PATH]) == 1):
                    resume_after = self.costmap_updated_ns
            else:
                hold.recovered_at = 0
            if not resume_after:
                goal = None

        sample = self.reader.read()
        sent = False
        if self.epoch and goal is not None and sample and sample.gid == controller:
            try:
                stamp = DDSStamp.read(sample.info, time.time_ns())
                wheel_targets(sample.components)
            except (AuthorityError, ValueError):
                pass
            else:
                if (stamp.source > max(goal, self.admission.cutoff, self.last_controller_stamp, resume_after)
                        and (not holding or any(sample.components))):
                    self.last_controller_stamp = stamp.source
                    deadline = self.feedback.valid_until()
                    if any(sample.components):
                        self.last_motion_goal = goal_id(info)
                        self.last_motion_scan_limited = deadline == self.feedback.deadline('scan')
                    self.send(sample.components, stamp.source, deadline)
                    sent = True
                    self.hold = None
                    holding = False
        if self.epoch and not sent and (holding or goal is None or not self.last_motion
                                       or wall - self.last_motion >= DEADMAN_NS - CLOCK_OFFSET_NS):
            if self.last_motion or wall - self.last_publish >= 50_000_000:
                stamp = time.time_ns()
                self.send(ZERO_TWIST, stamp, stamp)
        # During a normal controller stop (direction change or terminal zero),
        # retain command transport but wait for measured STOP before idle readiness.
        ready = ready and not forbidden and not holding and (
            bool(goal) or drive.get('stationary_ready') is True)
        if holding:
            reason = 'LiDAR hold; waiting for a fresh scan, costmap update and verified STOP'
            if problems:
                reason += ' — ' + ', '.join(problems)
        else:
            reason = ('Navigation ready' if ready else
                      ', '.join(problems) or 'Waiting for measured STOP and native actions to retire')
        changed_reason = reason != self.last_reason
        if changed_reason and (ready or reason.split(' age_ms=')[0] !=
                                           (self.last_reason or '').split(' age_ms=')[0]):
            print(reason, flush=True)
        self.last_reason = reason
        safe_drive = drive if bridge_live else {}
        fault = safe_drive.get('fault_latched', False)
        if now - self.last_status_publish < .10 and self.last_readiness == (ready, fault):
            return
        self.last_status_publish = now
        self.last_readiness = (ready, fault)
        self.readiness.publish(self.string_message(data=json.dumps(dict(
            ready=ready,
            fault=fault,
            reason=reason, web_control=self.web_only,
            drive=safe_drive, sent_monotonic_ns=time.monotonic_ns(),
        ))))


def run(library, tolerance, web_only, stationary_only):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import get_rmw_implementation_identifier

    if get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp':
        raise RuntimeError('Navigation command metadata requires rmw_fastrtps_cpp')
    rclpy.init(args=[])
    node = rclpy.create_node(SOURCE_NODE)
    reader = rclpy.create_node('amr_controller_velocity_reader')
    executor = metadata_executor()
    try:
        NavigationVelocity(node, reader, executor, library, tolerance, web_only=web_only,
                           stationary_only=stationary_only)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        reader.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True)
    parser.add_argument('--amcl-tolerance', type=float, required=True)
    parser.add_argument('--web-control', action='store_true')
    parser.add_argument('--stationary-only', action='store_true')
    args = parser.parse_args()
    run(args.library, args.amcl_tolerance, args.web_control, args.stationary_only)
