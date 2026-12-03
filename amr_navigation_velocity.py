#!/usr/bin/env python3
"""Gate Nav2 velocity and stop independently of the operator task lifecycle."""
import argparse
from hashlib import sha256
from pathlib import Path
import json
import math
import time

from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, DDSStamp,
                                 DEADMAN_NS, NS, STATUS_TOPIC, command_qos, metadata_executor)
from amr_navigation_link import (BRIDGE_NODE, COMMAND_FRAME, CONTROLLER_TOPIC, MOTOR_TOPIC, NAVIGATION_STATE,
                                 SOURCE_NODE, ZERO_TWIST, FeedbackWindow, VelocityReader, endpoint,
                                 valid_pose)
from amr_ros2_bridge_v3 import wheel_targets

from amr_navigation_task import (ACCEPTED, ACTIONS, CANCELING, EXECUTING, FOLLOW_PATH,
                                 NATIVE_PREFIX, NAVIGATE, WAYPOINTS, NavigationTasks)

COSTMAPS = {'local_costmap': 500_000_000, 'global_costmap': 900_000_000}


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def goal_id(info):
    return bytes(info.goal_id.uuid)


class NavigationFeedback(FeedbackWindow):
    lifetime = {**FeedbackWindow.lifetime, 'odom_tf': FeedbackWindow.lifetime['odom']}

    def __init__(self, tolerance):
        super().__init__(tolerance)
        self.stamps['odom_tf'] = 0
        self.invalid = {}
        self.invalid_since_check = {}
        self.scan_timing = None

    def timed(self, callback, topic, msg, metadata):
        callback(msg)
        if topic == '/odom':
            self.odom_timing = self.timing(msg.header, metadata)
        elif topic == '/tf':
            for transform in msg.transforms:
                if (transform.header.frame_id, transform.child_frame_id) == ('odom', 'base_link'):
                    self.odom_tf_timing = self.timing(transform.header, metadata)

    @staticmethod
    def timing(header, metadata):
        source = metadata.get('source_timestamp', 0) if metadata else 0
        received = metadata.get('received_timestamp', 0) if metadata else 0
        if source > 0 and received > 0:
            return ((source - stamp_ns(header.stamp)) / 1e6, (received - source) / 1e6,
                    (time.time_ns() - received) / 1e6)
        return None

    def scan_with_timing(self, msg, metadata):
        wall = time.time_ns()
        self.scan(msg)
        if self.invalid.get('scan') == 'invalid sample':
            reason = (f'invalid LaserScan range_min={msg.range_min:g}, '
                      f'range_max={msg.range_max:g}, beams={len(msg.ranges)}')
            self.invalid['scan'] = self.invalid_since_check['scan'] = reason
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
        timing = getattr(self, key + '_timing', None)
        if key in ('odom', 'odom_tf') and timing is not None:
            production, dds, executor = timing
            return (f'{text}, source_pipeline_ms={production:.1f}, DDS_ms={dds:.1f}, '
                    f'executor_ms={executor:.1f}')
        if key == 'scan' and self.scan_timing is not None:
            scan, acquisition, dds, queue, receipt_age = self.scan_timing
            return (f'{text}, scan_time_ms={scan:.1f}, stamp_to_publish_ms={acquisition:.1f}, '
                    f'dds_ms={dds:.1f}, executor_ms={queue:.1f}, age_at_callback_ms={receipt_age:.1f}')
        return text


def native_goal(task, active):
    """Only the dispatched root and the stock follower's pose child can drive."""
    roots = {key: entries for key, entries in active.items() if entries and key != FOLLOW_PATH}
    child = None
    if task and task.native_kind == WAYPOINTS:
        children = roots.pop(NAVIGATE, ())
        if len(children) > 1:
            return None, True
        if children:
            child_id = goal_id(children[0].goal_info)
            parents = roots.get(WAYPOINTS, ())
            if len(parents) == 1 and goal_id(parents[0].goal_info) == task.native_id:
                task.child_id = child_id
                child = children[0]
            elif child_id != task.child_id:
                return None, True
    if not roots:
        return None, bool(active[FOLLOW_PATH]) and task is None
    if task is None or set(roots) != {task.native_kind} or len(roots[task.native_kind]) != 1:
        return None, True
    entry = roots[task.native_kind][0]
    if goal_id(entry.goal_info) != task.native_id:
        return None, True
    if task.native_kind == WAYPOINTS:
        return (child.goal_info if child and child.status == entry.status == EXECUTING else None), False
    return (entry.goal_info if entry.status == EXECUTING else None), False


class NavigationVelocity:
    def __init__(self, node, reader_node, executor, library, tolerance, *, web_only, stationary_only, rviz_owner=False, map_file=None):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import PolygonStamped, Twist, TwistStamped
        from lifecycle_msgs.msg import State, TransitionEvent
        from lifecycle_msgs.srv import GetState
        from nav_msgs.msg import Path as RosPath
        from rclpy.qos import qos_profile_sensor_data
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
            return executor.subscribe(node, kind, topic,
                                      lambda msg, info: self.feedback.timed(callback, topic, msg, info), qos)

        self.feedback.subscribe(node, feedback_subscription)
        # Humble publishes this after updating layers. Use the DDS publication
        # stamp because its header carries the robot pose's measurement time.
        for name in COSTMAPS:
            executor.subscribe(
                node, PolygonStamped, f'/{name}/published_footprint',
                lambda msg, metadata, key=name: self.costmap_updated(key, metadata), 1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.time = Time
        self.latest_time = Time()
        self.web_only = web_only and not stationary_only
        self.stationary_only = stationary_only
        map_path = Path(map_file).resolve() if map_file else None
        self.map_name = map_path.stem if map_path else None
        self.map_id = sha256(str(map_path).encode()).hexdigest() if map_path else None
        self.legacy_home_map = map_path == (Path.home() / 'dev_ws/maps/amr_home_trial_01.yaml').resolve()
        self.tasks = NavigationTasks(node, executor, web_only=self.web_only, rviz_owner=rviz_owner)
        self.path_type = RosPath
        self.path_task = None
        self.paths = {}
        for raw, visual in (('/plan', '/amr/visualization/global_plan'),
                            ('/received_global_plan', '/amr/visualization/local_plan')):
            self.paths[raw] = node.create_publisher(RosPath, visual, qos_profile_action_status_default)
            executor.subscribe(node, RosPath, raw, lambda msg, meta, topic=raw: self.path(topic, msg, meta),
                               qos_profile_sensor_data)
        self.status = {}
        self.drive = {}
        self.drive_writer = b''
        self.last_bridge_event = 0
        self.costmap_updates = dict.fromkeys(COSTMAPS, 0)
        self.bridge_writer = None
        self.controller = None
        self.last_motion = 0
        self.last_controller_stamp = 0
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
                                  for name in ('controller_server', 'planner_server', 'bt_navigator', 'waypoint_follower')}
        for name in self.lifecycle_clients:
            def transition(message, server=name):
                self.lifecycle[server] = message.goal_state.id
            node.create_subscription(TransitionEvent, f'/{name}/transition_event', transition, 10)
        self.clients = {name: node.create_client(CancelGoal, self.action_name(name) + '/_action/cancel_goal')
                        for name in ACTIONS}
        for name in ACTIONS:
            node.create_subscription(GoalStatusArray, self.action_name(name) + '/_action/status',
                                     lambda msg, action=name: self.actions(action, msg),
                                     qos_profile_action_status_default)
        executor.subscribe(node, String, STATUS_TOPIC, self.bridge_status, command_qos())
        node.create_timer(.02, self.tick)

    @staticmethod
    def action_name(name):
        return name if name == FOLLOW_PATH else NATIVE_PREFIX + name

    def actions(self, name, message):
        self.status[name] = [entry for entry in message.status_list
                             if entry.status in (ACCEPTED, EXECUTING, CANCELING)]
        task = self.tasks.task
        if (task and task.native_kind == name
                and task.native_status in ('pending', 'accepted', 'executing', 'canceling')):
            for entry in self.status[name]:
                if goal_id(entry.goal_info) == task.native_id:
                    task.native_status = {ACCEPTED: 'accepted', EXECUTING: 'executing',
                                          CANCELING: 'canceling'}[entry.status]

    def clear_finished_paths(self):
        task = self.tasks.task
        key = task.started_ns if task else None
        if key == self.path_task:
            return
        self.path_task = key
        empty = self.path_type()
        empty.header.frame_id = 'map'
        empty.header.stamp = self.node.get_clock().now().to_msg()
        for publisher in self.paths.values():
            publisher.publish(empty)

    def path(self, topic, msg, metadata):
        task = self.tasks.task
        if task is None or task.phase != 'running' or not msg.poses:
            return
        source = metadata.get('source_timestamp', 0) if metadata else 0
        if source <= task.dispatch_ns or stamp_ns(msg.header.stamp) < task.dispatch_ns:
            return
        self.clear_finished_paths()
        self.paths[topic].publish(msg)

    def costmap_updated(self, name, metadata):
        source = metadata.get('source_timestamp', 0) if metadata else 0
        if self.costmap_updates[name] < source <= time.time_ns():
            self.costmap_updates[name] = source

    def costmap_stamp(self, wall):
        stamps = []
        for name, limit in COSTMAPS.items():
            stamp = self.costmap_updates[name]
            if (not 0 <= wall - stamp < limit
                    or not endpoint(self.node, f'/{name}/published_footprint', name, f'/{name}')):
                return 0
            stamps.append(stamp)
        return min(stamps)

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

    def bridge_status(self, message, metadata):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if (isinstance(status, dict) and status.get('navigation_input') == 'twist_stamped'
                and type(status.get('status_stamp_ns')) is int and metadata):
            self.drive = status
            # Humble's Python binding may expose timestamps without a publisher GID.
            gid = metadata.get('publisher_gid')
            self.drive_writer = bytes(gid) if gid else self.bridge_writer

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

    def send(self, components, source):
        message = self.twist_message()
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(source, NS)
        message.header.frame_id = COMMAND_FRAME
        (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
         message.twist.angular.x, message.twist.angular.y, message.twist.angular.z) = components
        self.publisher.publish(message)
        self.last_publish = time.time_ns()
        self.last_motion = source if any(components) else 0

    def tick(self):
        wall, now = time.time_ns(), time.monotonic()
        bridge_writer = endpoint(self.node, STATUS_TOPIC, BRIDGE_NODE)
        controller = self.reader.local_writer('controller_server')
        writer_changed = ((bridge_writer is not None and self.bridge_writer not in (None, bridge_writer))
                          or (self.controller is not None and self.controller != controller))
        self.bridge_writer = bridge_writer or self.bridge_writer
        self.controller = controller
        drive = self.drive if bridge_writer and self.drive_writer == bridge_writer else {}
        bridge_age = wall - drive.get('status_stamp_ns', 0)
        bridge_live = -CLOCK_OFFSET_NS <= bridge_age < DEADMAN_NS
        if bridge_live:
            self.tasks.automatic_enabled = (drive.get('automatic_recovery') is True
                                            and drive.get('estop_monitored') is True)
        fault = (drive.get('fault_latched') is True or drive.get('firmware_fault') is True
                 or drive.get('encoder_continuity_valid') is False
                 or drive.get('uart_link_ready') is False)
        link_lost = (not -CLOCK_OFFSET_NS <= bridge_age < 2 * DEADMAN_NS
                     or bridge_live and wall - drive.get('last_command_ns', 0) >= 2 * DEADMAN_NS)
        bridge_ok = bridge_live and drive.get('navigation_authorized') is True
        event = drive.get('last_revoke_ns', 0)
        command_expired = bridge_live and event > self.last_bridge_event
        if bridge_live:
            self.last_bridge_event = event

        active = {name: self.status.get(name, []) for name in ACTIONS}
        task = self.tasks.task
        info, forbidden = native_goal(task, active)
        following = [entry.goal_info for entry in active[FOLLOW_PATH] if entry.status == EXECUTING]
        follow = following[0] if len(following) == 1 else None
        stationary = self.stationary_only or drive.get('stationary_only')
        nav_ok = self.lifecycle_ready() and controller is not None
        failed = self.feedback.failures(wall)
        invalid = self.feedback.invalid_since_check
        problems = [self.feedback.describe(key, wall) for key in failed]
        problems.extend(f'{key}: {reason}' for key, reason in invalid.items() if key not in failed)
        invalid_sample = bool(invalid)
        invalid.clear()
        tf_ok = self.buffer.can_transform('map', 'laser_frame', self.latest_time)
        if not tf_ok:
            problems.append('TF map → laser_frame unavailable')
        costmaps = self.costmap_stamp(wall)
        if not costmaps:
            problems.append('Costmap updates unavailable')
        if not nav_ok:
            problems.append('Nav2 or controller unavailable')
        if not bridge_ok:
            problems.append('Motor Bridge waiting for fresh commands and STOP')
        if stationary:
            problems.append('Stationary-only bringup')
        if fault:
            problems.append(drive.get('fault_reason') or 'Motor Bridge fault')
        if writer_changed or link_lost or forbidden:
            problems.append('Navigation control link or writer lost')
        if command_expired:
            problems.append(drive.get('last_revoke_reason') or 'Motor command watchdog stopped motion')

        last_command = self.last_controller_stamp
        sample = self.reader.read()
        command = None
        if sample and sample.gid == controller:
            try:
                stamp = DDSStamp.read(sample.info, time.time_ns())
                wheel_targets(sample.components)
            except (AuthorityError, ValueError):
                pass
            else:
                if stamp.source > last_command:
                    self.last_controller_stamp = stamp.source
                    command = sample.components, stamp.source

        command_gap = (task is not None and task.handle is not None and info is not None and follow is not None
                       and self.last_controller_stamp > max(task.dispatch_ns, stamp_ns(follow.stamp))
                       and wall - self.last_controller_stamp >= DEADMAN_NS)
        if command_gap:
            problems.append('Nav2 controller command expired')
        healthy = bool(nav_ok and bridge_ok and not stationary and not fault and not forbidden
                       and not (failed or invalid_sample) and tf_ok and costmaps)
        safety_event = (writer_changed or link_lost or stationary or forbidden or fault
                        or (command_expired and drive.get('last_revoke_reason') != 'NAVIGATION_COMMAND_EXPIRED'))
        if safety_event:
            self.tasks.hold(', '.join(problems) or 'Navigation authority lost', confirmation=True, retire=True)
        elif not healthy or command_gap or command_expired:
            self.tasks.hold(', '.join(problems), confirmation=not self.tasks.automatic_enabled)
        if forbidden or (task and task.phase != 'running' and task.handle is None
                         and task.native_status in ('unavailable', 'rejected')):
            self.cancel(active, now)

        settled = (bridge_live and drive.get('stationary_ready') is True
                   and drive.get('stop_verified') is True)
        if task and task.phase != 'running':
            settled = settled and drive['status_stamp_ns'] > task.stopped_after + CLOCK_OFFSET_NS
        self.tasks.update(now, wall, safe=healthy and not safety_event and not command_expired and not command_gap,
                          automatic=bridge_live and self.tasks.automatic_enabled and not fault,
                          settled=settled, local_costmap=self.costmap_updates['local_costmap'], active=active)

        holding = task is not None and task.phase != 'running'
        allowed = (healthy and not safety_event and not command_expired and info and follow and task is self.tasks.task
                   and task and task.handle is not None and not holding)
        if (allowed and command and
                command[1] > max(stamp_ns(info.stamp), stamp_ns(follow.stamp), task.dispatch_ns, task.command_after_ns)):
            self.send(*command)
        elif not allowed or not self.last_motion:
            # A zero is local safety output. Moving samples always keep the controller's DDS stamp.
            if self.last_motion or wall - self.last_publish >= 50_000_000:
                self.send(ZERO_TWIST, time.time_ns())

        self.clear_finished_paths()
        idle = (not any(active.values()) and self.tasks.task is None and settled
                and drive['status_stamp_ns'] > self.tasks.finished_ns + CLOCK_OFFSET_NS)
        self.tasks.admit = healthy and not safety_event and idle
        ready = healthy and not safety_event and not holding and (bool(info) or idle)
        if holding:
            reason = task.reason
        elif ready and task and not follow:
            reason = 'Waiting for safe path'
        else:
            reason = ('Navigation ready' if ready else
                      ', '.join(problems) or 'Waiting for measured STOP and native actions to retire')
        changed_reason = reason != self.last_reason
        phase = task.phase if holding else None
        safe_drive = drive if bridge_live else {}
        readiness = (ready, fault, phase, self.tasks.resume_ready)
        if changed_reason and (readiness != self.last_readiness or reason.split(' age_ms=')[0] !=
                               (self.last_reason or '').split(' age_ms=')[0]):
            print(reason, flush=True)
        self.last_reason = reason
        if now - self.last_status_publish < .10 and self.last_readiness == readiness:
            return
        self.last_status_publish = now
        self.last_readiness = readiness
        self.readiness.publish(self.string_message(data=json.dumps(dict(
            ready=ready, mode='navigation', map_name=self.map_name, map_id=self.map_id,
            legacy_home_map=self.legacy_home_map,
            fault=fault,
            reason=reason, web_control=self.web_only,
            drive=safe_drive, task=self.tasks.report(), result=self.tasks.last_result,
            path_executing=bool(allowed),
            sent_monotonic_ns=time.monotonic_ns(),
        ))))


def run(library, tolerance, web_only, stationary_only, rviz_owner, map_file):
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
                           stationary_only=stationary_only, rviz_owner=rviz_owner, map_file=map_file)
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
    parser.add_argument('--rviz-owner', action='store_true')
    parser.add_argument('--map-file')
    args = parser.parse_args()
    run(args.library, args.amcl_tolerance, args.web_control, args.stationary_only, args.rviz_owner, args.map_file)
