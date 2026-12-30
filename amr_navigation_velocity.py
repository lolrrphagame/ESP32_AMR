#!/usr/bin/env python3
"""Gate Nav2 velocity and stop independently of the operator task lifecycle."""
import argparse
from hashlib import sha256
from pathlib import Path
import json
import time

from amr_diagnostics import GateTrace, diagnostic_hook, optional_log, task_identity
from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, DDSStamp,
                                 BRIDGE_STATUS_MAX_AGE_NS, DEADMAN_NS, NS, STATUS_TOPIC,
                                 command_qos, metadata_executor, status_qos, token_valid)
from amr_manual_safety import SCAN_MAX_AGE_NS
from amr_navigation_link import (BRIDGE_NODE, COMMAND_FRAME, CONTROLLER_TOPIC, MOTOR_TOPIC, NAVIGATION_STATE,
                                 SOURCE_NODE, ZERO_TWIST, VelocityReader, sole_writer, usable_scan)
from amr_motor_uart import MAX_LINEAR_MPS, wheel_targets

from amr_navigation_task import (ACCEPTED, ACTIONS, BACKUP, CANCELING, EXECUTING, FOLLOW_PATH,
                                 NATIVE_PREFIX, NAVIGATE, WAYPOINTS, NavigationTasks)

# behavior_server has its own topic (navigation_servers.launch.py), so the
# controller remains the only writer on CONTROLLER_TOPIC.
BACKUP_TOPIC = '/amr/nav2_backup_cmd_vel'


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def goal_id(info):
    return bytes(info.goal_id.uuid)


def native_goal(task, active):
    """Only the dispatched root and (for FollowWaypoints) its pose child can drive."""
    roots = {key: entries for key, entries in active.items()
             if entries and key not in (FOLLOW_PATH, BACKUP)}
    child = None
    if task and task.kind == WAYPOINTS:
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
        return None, bool(active[FOLLOW_PATH] or active[BACKUP]) and task is None
    if task is None or set(roots) != {task.kind} or len(roots[task.kind]) != 1:
        return None, True
    entry = roots[task.kind][0]
    if goal_id(entry.goal_info) != task.native_id:
        return None, True
    if task.kind == WAYPOINTS:
        return (child.goal_info if child and child.status == entry.status == EXECUTING else None), False
    return (entry.goal_info if entry.status == EXECUTING else None), False


def backup_writers(node, topic):
    """GIDs of the local behavior_server, or nothing if anyone else writes here.

    Every Humble behavior plugin (backup, wait, spin, ...) creates its own
    publisher, so one behavior_server legitimately owns several endpoints.
    """
    writers = node.get_publishers_info_by_topic(topic)
    if any((w.node_namespace, w.node_name) != ('/', 'behavior_server') for w in writers):
        return set()
    # Fast DDS uses the first four GUID bytes for same-host comparison.
    hosts = {bytes(sub.endpoint_gid)[:4] for sub in node.get_subscriptions_info_by_topic(topic)
             if (sub.node_namespace, sub.node_name) == ('/', node.get_name())}
    gids = {bytes(w.endpoint_gid) for w in writers}
    return gids if all(gid[:4] in hosts for gid in gids) else set()


def straight_reverse(components):
    """BackUp may only stop or drive straight backwards within the motor limit."""
    return -MAX_LINEAR_MPS <= components[0] <= 0. and not any(components[1:])


def running_session_continuity(task, verified_session, drive, drive_writer, bridge_writer):
    """Keep an active native task through status loss only on its pinned session."""
    return bool(
        task is not None and task.phase == 'running' and task.handle is not None
        and task.native_status == 'executing' and verified_session is not None
        and drive_writer == bridge_writer
        and (drive.get('command_frame'), drive.get('boot_id')) == verified_session
        and drive.get('navigation_authorized') is True
    )


class NavigationVelocity:
    def __init__(self, node, reader_node, executor, library, *, web_only, stationary_only,
                 rviz_owner=False, map_file=None, start_nav2=False):
        from action_msgs.msg import GoalStatusArray
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import PolygonStamped, Twist, TwistStamped
        from lifecycle_msgs.msg import State, TransitionEvent
        from lifecycle_msgs.srv import GetState
        from nav_msgs.msg import Path as RosPath
        from nav2_msgs.srv import ManageLifecycleNodes
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.qos import qos_profile_action_status_default
        from rclpy.time import Time
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self.diag = optional_log(SOURCE_NODE)
        self.trace = GateTrace(self.diag) if self.diag else None
        self.reader = VelocityReader(reader_node, Twist, CONTROLLER_TOPIC, library)
        self.backup_reader = VelocityReader(reader_node, Twist, BACKUP_TOPIC, library)
        self.publisher = node.create_publisher(TwistStamped, MOTOR_TOPIC, command_qos())
        self.readiness = node.create_publisher(String, NAVIGATION_STATE, qos_profile_action_status_default)
        self.twist_message, self.string_message = TwistStamped, String
        # Humble's ObservationBuffer tracks arrival, so a late or malformed
        # sweep can make the layer look current. Verify acquisition here.
        self.scan_stamp = 0
        self.scan_usable = False
        if self.trace:
            executor.subscribe(node, LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        else:
            node.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        # Require one native layer update after a safety hold, without an
        # independent watchdog on periodic costmap publications.
        executor.subscribe(node, PolygonStamped, '/local_costmap/published_footprint',
                           self.costmap_updated, 1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.latest_time = Time()
        self.web_only = web_only and not stationary_only
        self.stationary_only = stationary_only
        map_path = Path(map_file).resolve() if map_file else None
        self.map_name = map_path.stem if map_path else None
        self.map_id = sha256(str(map_path).encode()).hexdigest() if map_path else None
        self.legacy_home_map = map_path == (Path.home() / 'dev_ws/maps/amr_home_trial_01.yaml').resolve()
        self.tasks = NavigationTasks(node, executor, web_only=self.web_only, rviz_owner=rviz_owner,
                                     diagnostics=self.diag)
        self.path_type = RosPath
        self.path_task = None
        self.paths = {}
        for raw, visual in (('/plan', '/amr/visualization/global_plan'),
                            ('/received_global_plan', '/amr/visualization/local_plan')):
            self.paths[raw] = node.create_publisher(RosPath, visual, qos_profile_action_status_default)
            executor.subscribe(node, RosPath, raw, lambda msg, meta, topic=raw: self.path(topic, msg, meta),
                               qos_profile_sensor_data)
        self.status = {name: [] for name in ACTIONS}
        self.drive = {}
        self.drive_writer = b''
        self.last_bridge_event = 0
        self.bridge_session = None
        self.last_tick = time.monotonic()
        self.local_costmap_stamp = 0
        self.bridge_writer = None
        self.bridge_discovered = False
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
        self.lifecycle_poll = 0.
        self.lifecycle_request = GetState.Request
        self.lifecycle_clients = {name: node.create_client(GetState, f'/{name}/get_state')
                                  for name in ('controller_server', 'smoother_server', 'planner_server',
                                               'behavior_server', 'bt_navigator', 'waypoint_follower')}
        self.startup_client = (node.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
                               if start_nav2 else None)
        self.startup_discovered = None
        self.startup_error = ''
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
        executor.subscribe(node, String, STATUS_TOPIC, self.bridge_status, status_qos())
        node.create_timer(.02, self.tick)

    @staticmethod
    def action_name(name):
        return name if name in (FOLLOW_PATH, BACKUP) else NATIVE_PREFIX + name

    def actions(self, name, message):
        self.status[name] = [entry for entry in message.status_list
                             if entry.status in (ACCEPTED, EXECUTING, CANCELING)]
        task = self.tasks.task
        if (task and task.kind == name
                and task.native_status in ('pending', 'accepted', 'executing', 'canceling')):
            for entry in self.status[name]:
                if goal_id(entry.goal_info) == task.native_id:
                    previous = task.native_status
                    task.native_status = {ACCEPTED: 'accepted', EXECUTING: 'executing',
                                          CANCELING: 'canceling'}[entry.status]
                    if entry.status == EXECUTING and previous != task.native_status:
                        self.tasks.observe(task, 'GOAL_EXECUTING')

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

    def scan(self, msg, metadata=None):
        if self.trace:
            start, wall = time.monotonic_ns(), time.time_ns()
        self.scan_stamp = stamp_ns(msg.header.stamp)
        self.scan_usable = usable_scan(msg)
        if self.trace:
            end = time.monotonic_ns()
            self.trace.scan(msg, metadata, self.scan_stamp, self.scan_usable,
                            wall, start, end, time.time_ns())

    def costmap_updated(self, _, metadata):
        source = metadata.get('source_timestamp', 0) if metadata else 0
        if self.local_costmap_stamp < source <= time.time_ns():
            self.local_costmap_stamp = source

    def poll_lifecycle(self):
        for name, client in self.lifecycle_clients.items():
            pending = self.lifecycle_pending.get(name)
            if not client.service_is_ready():
                self.lifecycle.pop(name, None)
                if pending is not None:
                    pending.cancel()
                    del self.lifecycle_pending[name]
            elif pending is not None:
                if not pending.done():
                    pending.cancel()
                elif pending.exception() is None:
                    result = pending.result()
                    if result is not None and self.lifecycle.get(name) != self.active_state:
                        self.lifecycle[name] = result.current_state.id
                del self.lifecycle_pending[name]
            elif pending is None and self.lifecycle.get(name) != self.active_state:
                self.lifecycle_pending[name] = client.call_async(self.lifecycle_request())

    def lifecycle_ready(self, now):
        # Wait for round-trip discovery before asking the native manager to
        # configure its servers. The manager owns the transition order.
        if now >= self.lifecycle_poll:
            self.lifecycle_poll = now + .25
            self.poll_lifecycle()
        if (self.startup_client is not None and self.startup_client.service_is_ready()
                and len(self.lifecycle) == len(self.lifecycle_clients)):
            if self.startup_discovered is None:
                self.startup_discovered = now
            elif now - self.startup_discovered >= 1.:
                client, self.startup_client = self.startup_client, None
                request = client.srv_type.Request()
                request.command = request.STARTUP
                def started(future):
                    if future.exception() is not None or not future.result().success:
                        self.startup_error = 'Nav2 Lifecycle Manager could not start all servers'
                client.call_async(request).add_done_callback(started)
        return all(self.lifecycle.get(name) == self.active_state for name in self.lifecycle_clients)

    def bridge_status(self, message, metadata):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if (isinstance(status, dict) and status.get('navigation_input') == 'twist_stamped'
                and type(status.get('status_stamp_ns')) is int and metadata):
            # Humble's Python binding may expose timestamps without a publisher GID.
            gid = metadata.get('publisher_gid')
            if not gid and not self.bridge_discovered:
                return
            self.drive = status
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
        message.header.frame_id = self.bridge_session[0] if any(components) else COMMAND_FRAME
        (message.twist.linear.x, message.twist.linear.y, message.twist.linear.z,
         message.twist.angular.x, message.twist.angular.y, message.twist.angular.z) = components
        self.publisher.publish(message)
        self.last_publish = time.time_ns()
        self.last_motion = source if any(components) else 0

    def tick(self):
        if not self.trace:
            return self.control_tick()
        started = time.monotonic_ns()
        self.tick_snapshot = None
        self.control_tick()
        if self.tick_snapshot:
            snapshot, command = self.tick_snapshot
            self.trace.tick(snapshot, command, started)

    @diagnostic_hook
    def observe_gate(self, task, sample, rejection, command_wall, snapshot):
        self.tick_snapshot = (
            dict(snapshot, **(task_identity(task) if task else
                             dict(task_id=None, native_goal_id=None, phase=None))),
            self.trace.command(sample, rejection, command_wall),
        )

    def control_tick(self):
        wall, now = time.time_ns(), time.monotonic()
        graph_started = time.monotonic_ns() if self.trace else 0
        publishers = self.node.get_publishers_info_by_topic(STATUS_TOPIC)
        bridge_writer = sole_writer(publishers, BRIDGE_NODE)
        self.bridge_discovered = bridge_writer is not None
        bridge_conflict = bridge_writer is None and bool(publishers)
        if bridge_writer is None and not bridge_conflict:
            bridge_writer = self.bridge_writer
        controller = self.reader.local_writer('controller_server', self.controller)
        graph_ms = (time.monotonic_ns() - graph_started) / 1e6 if self.trace else None
        writer_changed = ((bridge_writer is not None and self.bridge_writer not in (None, bridge_writer))
                          or (controller is not None and self.controller not in (None, controller)))
        self.bridge_writer = bridge_writer or self.bridge_writer
        self.controller = controller or self.controller
        drive = self.drive if bridge_writer and self.drive_writer == bridge_writer else {}
        bridge_stamp = drive.get('status_stamp_ns', 0)
        bridge_age = wall - bridge_stamp
        bridge_live = -CLOCK_OFFSET_NS <= bridge_age < BRIDGE_STATUS_MAX_AGE_NS
        frame, boot = drive.get('command_frame'), drive.get('boot_id')
        session = ((frame, boot) if bridge_live and isinstance(frame, str)
                   and frame.startswith(COMMAND_FRAME + '/') and token_valid(frame[len(COMMAND_FRAME) + 1:])
                   and isinstance(boot, str) and boot and drive.get('encoder_continuity_valid') is True
                   and drive.get('uart_link_ready') is True else None)
        session_changed = session is not None and self.bridge_session not in (None, session)
        if session is not None:
            self.bridge_session = session
        # A stopped local supervisor cannot account for motion while it was
        # suspended. A gap in remote DDS delivery can recover on the same GID.
        supervision_lost = now - self.last_tick >= 2 * DEADMAN_NS / NS
        self.last_tick = now
        if bridge_live:
            self.tasks.automatic_enabled = session is not None and drive.get('automatic_recovery') is True
        fault = (drive.get('fault_latched') is True or drive.get('firmware_fault') is True
                 or drive.get('encoder_continuity_valid') is False
                 or drive.get('uart_link_ready') is False)
        task = self.tasks.task
        active = self.status
        current_session_authorized = session is not None and drive.get('navigation_authorized') is True
        task_continuity = (not bridge_live and running_session_continuity(
            task, self.bridge_session, drive, self.drive_writer, bridge_writer))
        bridge_ok = current_session_authorized or task_continuity
        event = drive.get('last_revoke_ns', 0)
        command_expired = bridge_live and event > self.last_bridge_event
        if bridge_live:
            self.last_bridge_event = event

        info, forbidden = native_goal(task, active)
        following = [entry.goal_info for entry in active[FOLLOW_PATH] if entry.status == EXECUTING]
        # BackUp (behavior_server) is a second, equally trusted source of
        # motion: it only ever runs as a recovery step of an already-
        # authorized root mission (see native_goal()), never on its own.
        backing_up = [entry.goal_info for entry in active[BACKUP] if entry.status == EXECUTING]
        reversing = not following and len(backing_up) == 1
        # A replanned path preempts FollowPath: until the controller picks it up,
        # both goals of the same mission report EXECUTING. Follow the newest one,
        # because a gap here would command an unnecessary measured STOP.
        follow = backing_up[0] if reversing else max(
            following, key=lambda goal: stamp_ns(goal.stamp), default=None)
        stationary = self.stationary_only or drive.get('stationary_only')
        nav_ok = self.lifecycle_ready(now) and controller is not None
        scan_age = wall - self.scan_stamp
        scan_ok = self.scan_usable and -CLOCK_OFFSET_NS <= scan_age < SCAN_MAX_AGE_NS
        # A cached TF lookup is useful for initial pose admission. Once
        # executing, leave the transforms consumed by control to Nav2.
        localized = task is not None or self.buffer.can_transform('map', 'laser_frame', self.latest_time)
        problems = []
        if not scan_ok:
            age = f'{scan_age / 1e6:.1f}' if self.scan_stamp else 'missing'
            problems.append(f'LiDAR unavailable: usable={self.scan_usable} age_ms={age}')
        if not localized:
            problems.append('Initial pose or TF map → laser_frame unavailable')
        if not nav_ok:
            problems.append(self.startup_error or 'Nav2 or controller unavailable')
        if not bridge_ok:
            problems.append('Waiting for Motor Bridge status' if not bridge_live else
                            'Motor Bridge is not available for Navigation')
        if stationary:
            problems.append('Stationary-only bringup')
        if fault:
            problems.append(drive.get('fault_reason') or 'Motor Bridge fault')
        if writer_changed or supervision_lost or forbidden:
            problems.append('Motor bridge supervision or control writer lost')
        if session_changed:
            problems.append('Motor Bridge or firmware session restarted')
        elif bridge_conflict or (bridge_live and session is None):
            problems.append('Motor Bridge session continuity could not be verified')
        if command_expired:
            problems.append(drive.get('last_revoke_reason') or 'Motor command watchdog stopped motion')

        last_command = self.last_controller_stamp
        # Take both topics every tick so neither can hand over a stale sample.
        sample, backup_sample = self.reader.read(), self.backup_reader.read()
        trusted = {controller}
        if reversing:
            sample = backup_sample
            trusted = backup_writers(self.backup_reader.node, BACKUP_TOPIC) if sample else set()
        command = None
        accepted = bool(sample) and sample.gid in trusted and (
            not reversing or straight_reverse(sample.components))
        rejection = 'unexpected_writer' if self.trace and sample and not accepted else None
        command_wall = wall
        if accepted:
            try:
                command_wall = time.time_ns()
                stamp = DDSStamp.read(sample.info, command_wall)
                wheel_targets(sample.components)
            except (AuthorityError, ValueError) as exc:
                if self.trace:
                    rejection = f'{type(exc).__name__}: {exc}'
            else:
                if stamp.source > last_command:
                    self.last_controller_stamp = stamp.source
                    command = sample.components, stamp.source
                elif self.trace:
                    rejection = 'non_advancing_timestamp'

        healthy = nav_ok and bridge_ok and not stationary and not fault and not forbidden and scan_ok and localized
        safety_event = (writer_changed or session_changed or bridge_conflict or (bridge_live and session is None)
                        or supervision_lost or stationary or forbidden or fault
                        or (command_expired and drive.get('last_revoke_reason') != 'NAVIGATION_COMMAND_EXPIRED'))
        safe = healthy and not safety_event and not command_expired
        if safety_event:
            self.tasks.hold(', '.join(problems) or 'Navigation authority lost', confirmation=True, retire=True,
                            wait_for_costmap=not scan_ok)
        elif not healthy or command_expired:
            self.tasks.hold(', '.join(problems), confirmation=not self.tasks.automatic_enabled,
                            wait_for_costmap=not scan_ok)
        if forbidden or (task and task.phase != 'running' and task.handle is None
                         and task.native_status in ('unavailable', 'rejected')):
            self.cancel(active, now)

        settled = (bridge_live and drive.get('stationary_ready') is True
                   and drive.get('stop_verified') is True)
        if task and task.phase != 'running':
            settled = settled and drive['status_stamp_ns'] > task.stopped_after + CLOCK_OFFSET_NS
        self.tasks.update(now, wall, safe=safe,
                          automatic=bridge_live and self.tasks.automatic_enabled and not fault,
                          settled=settled, local_costmap=self.local_costmap_stamp, active=active,
                          recovery_reason=', '.join(problems))

        holding = task is not None and task.phase != 'running'
        allowed = (safe and info and follow and task is self.tasks.task
                   and task and task.handle is not None and not holding)
        output = 'none'
        if (allowed and command and
                command[1] > max(stamp_ns(info.stamp), stamp_ns(follow.stamp), task.dispatch_ns, task.command_after_ns)):
            self.send(*command)
            output = 'forwarded_nonzero' if any(command[0]) else 'forwarded_nav2_zero'
        elif not allowed or not self.last_motion:
            # A zero is local safety output. Moving samples always keep the controller's DDS stamp.
            if self.last_motion or wall - self.last_publish >= 50_000_000:
                self.send(ZERO_TWIST, time.time_ns())
                output = 'gate_zero'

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
        if self.trace:
            conditions = dict(
                healthy=healthy, safety_event=safety_event, allowed=allowed, scan_ok=scan_ok,
                bridge_ok=bridge_ok, nav_ok=nav_ok, localized=localized,
                command_expired=command_expired, writer_changed=writer_changed,
                session_changed=session_changed, supervision_lost=supervision_lost,
                forbidden=forbidden, holding=holding, settled=settled,
            )
            scan_state = (
                'missing_scan' if not self.trace.scan_seen else
                'invalid_scan' if not self.scan_usable or self.scan_stamp <= 0 else
                'scan_timestamp_ahead' if scan_age < -CLOCK_OFFSET_NS else
                'stale_scan_header' if not scan_ok else 'fresh'
            )
            causes = [name for name, failed in (
                (scan_state, not scan_ok),
                ('localization_unavailable', not localized),
                ('nav2_lifecycle_unavailable', any(self.lifecycle.get(n) != self.active_state
                                                  for n in self.lifecycle_clients)),
                ('controller_unavailable', controller is None),
                ('bridge_status_stale', not bridge_ok and not bridge_live),
                ('bridge_unauthorized', not bridge_ok and bridge_live),
                ('stationary_only', stationary), ('bridge_fault', fault),
                ('writer_changed', writer_changed), ('session_changed', session_changed),
                ('bridge_writer_conflict', bridge_conflict),
                ('bridge_session_unverified', bridge_live and session is None),
                ('supervision_lost', supervision_lost), ('forbidden_goal', forbidden),
                ('bridge_revoke', command_expired), ('native_goal_not_ready', not info),
                ('follow_path_not_ready', not follow), ('task_holding', holding),
                ('task_handle_not_ready', task and task.handle is None),
            ) if failed]
            command_state = (
                'missing_new_sample' if sample is None else
                'rejected_sample' if command is None else
                'valid_nonzero_blocked' if any(command[0]) and not allowed else
                'valid_nonzero_before_action' if any(command[0]) and output != 'forwarded_nonzero' else
                'valid_nonzero' if any(command[0]) else 'nav2_zero'
            )
            self.observe_gate(task, sample, rejection, command_wall, dict(
                **{key: bool(value) for key, value in conditions.items()},
                decision='ALLOW' if allowed else 'BLOCK', output=output, reason=reason,
                causes=causes, command_state=command_state, scan_state=scan_state,
                scan_header_age_ms=scan_age / 1e6 if self.scan_stamp else None,
                controller_available=controller is not None, lifecycle=dict(self.lifecycle),
                bridge_status_age_ms=bridge_age / 1e6 if bridge_stamp else None,
                bridge_status_fresh=bridge_live, session_verified=session is not None,
                session_continuity=task_continuity, bridge_session=frame, bridge_boot_id=boot,
                local_costmap_footprint_source_ns=self.local_costmap_stamp or None,
                native_status=task.native_status if task else None,
                follow_path_status=[entry.status for entry in active[FOLLOW_PATH]],
                controller_sample_fresh=command is not None, graph_inspection_ms=graph_ms,
            ))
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
            bridge_status_age_ms=(bridge_age / 1e6 if bridge_stamp else None),
            bridge_status_fresh=bridge_live,
            sent_monotonic_ns=time.monotonic_ns(),
        ))))


def run(library, web_only, stationary_only, rviz_owner, map_file, start_nav2):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import get_rmw_implementation_identifier

    if get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp':
        raise RuntimeError('Navigation command metadata requires rmw_fastrtps_cpp')
    rclpy.init(args=[])
    node = rclpy.create_node(SOURCE_NODE)
    reader = rclpy.create_node('amr_controller_velocity_reader')
    executor = metadata_executor()
    gate = None
    try:
        gate = NavigationVelocity(node, reader, executor, library, web_only=web_only,
                                  stationary_only=stationary_only, rviz_owner=rviz_owner, map_file=map_file,
                                  start_nav2=start_nav2)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if gate and gate.diag:
            gate.diag.close()
        reader.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--library', required=True)
    parser.add_argument('--start-nav2', action='store_true')
    parser.add_argument('--web-control', action='store_true')
    parser.add_argument('--stationary-only', action='store_true')
    parser.add_argument('--rviz-owner', action='store_true')
    parser.add_argument('--map-file')
    args = parser.parse_args()
    run(args.library, args.web_control, args.stationary_only, args.rviz_owner, args.map_file, args.start_nav2)
