"""Keep one operator task while its native Nav2 action stops or restarts."""
from copy import deepcopy
from dataclasses import dataclass
import secrets
import time

from amr_ground_protocol import AuthorityError, DDSStamp, NS, check_dds_publisher
from amr_navigation_link import endpoint, is_web_goal, valid_pose, web_goal_lease, web_goal_owned

NAVIGATE = '/navigate_to_pose'
ROUTE = '/navigate_through_poses'
WAYPOINTS = '/follow_waypoints'
FOLLOW_PATH = '/follow_path'
ROOTS = (NAVIGATE, ROUTE, WAYPOINTS)
ACTIONS = (*ROOTS, FOLLOW_PATH)
NATIVE_PREFIX = '/amr/native'
ACCEPTED, EXECUTING, CANCELING, SUCCEEDED, CANCELED, ABORTED = range(1, 7)
SHORT_GAP_S = 1.0
AUTO_HOLD_S = 3.0
STABLE_S = .35


@dataclass
class Task:
    kind: str
    operator: object
    started_ns: int = 0
    dispatch_ns: int = 0
    native_id: bytes = b''
    child_id: bytes | None = None
    handle: object = None
    done: object = None
    accepted: bool = False
    offset: int = 0
    current: int = 0
    phase: str = 'running'
    paused_at: float = 0.
    recovered_at: int = 0
    recovery_scan: int = 0
    auto_execution: tuple = ()
    sent_at: float = 0.
    auto: bool = False
    cancel_sent: bool = False
    retiring: bool = False
    cancel_at: float = 0.
    validate_restart_path: bool = False
    reason: str = ''
    native_status: str = 'pending'
    blocked_at: float = 0.
    rviz_writer: bytes | None = None
    web_resume_seen: int = 0


class NavigationTasks:
    def __init__(self, node, executor, *, web_only, rviz_owner):
        from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
        from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
        from rclpy.task import Future
        from std_msgs.msg import Empty
        from std_srvs.srv import Trigger
        from unique_identifier_msgs.msg import UUID

        self.node, self.web_only, self.rviz_owner = node, web_only, rviz_owner
        self.future, self.uuid = Future, UUID
        self.types = dict(zip(ROOTS, (NavigateToPose, NavigateThroughPoses, FollowWaypoints)))
        self.clients = {kind: ActionClient(node, action, NATIVE_PREFIX + kind)
                        for kind, action in self.types.items()}
        self.task = None
        self.last_result = None
        self.admit = self.resume_ready = False
        self.rviz_seen = 0.
        self.rviz_writer = None
        self.executions = {}
        self.servers = []

        def cancel(handle):
            if self.task and handle == self.task.operator:
                self.block('Operator canceled')
            return CancelResponse.ACCEPT

        async def execute(handle):
            return await self.executions.pop(bytes(handle.goal_id.uuid))

        for kind, action in self.types.items():
            def goal(request, kind=kind):
                poses = [request.pose] if kind == NAVIGATE else request.poses
                valid = (poses and not getattr(request, 'behavior_tree', '')
                         and all(p.header.frame_id == 'map'
                                 and valid_pose(p.pose.position, p.pose.orientation) for p in poses))
                return (GoalResponse.ACCEPT if self.admit and self.task is None and valid
                        else GoalResponse.REJECT)

            def accepted(handle, kind=kind):
                task = Task(kind, handle, started_ns=time.time_ns(), done=Future(),
                            rviz_writer=self.rviz_writer)
                self.task = task
                self.executions[bytes(handle.goal_id.uuid)] = task.done
                handle.execute()
                if handle.is_cancel_requested or not self.owner_live(task):
                    self.finish(task, ABORTED, reason='Operator ownership unavailable')
                else:
                    self.dispatch(task)

            self.servers.append(ActionServer(
                node, action, kind, execute_callback=execute, goal_callback=goal,
                cancel_callback=cancel, handle_accepted_callback=accepted))
        if rviz_owner:
            executor.subscribe(node, Empty, '/amr/rviz_heartbeat', self.heartbeat, 1)
        node.create_service(Trigger, '/amr/resume_navigation', self.resume)
        node.create_service(Trigger, '/amr/stop_navigation', self.stop)

    def heartbeat(self, _, metadata):
        writer = endpoint(self.node, '/amr/rviz_heartbeat', 'amr_rviz')
        if writer is None:
            return
        wall = time.time_ns()
        try:
            stamp = DDSStamp.read(metadata, wall)
            check_dds_publisher(metadata, tuple(writer))
        except AuthorityError:
            return
        self.rviz_writer = writer
        self.rviz_seen = time.monotonic() - (wall - stamp.source) / NS

    def owner_live(self, task):
        uuid = task.operator.goal_id
        if self.web_only:
            return web_goal_owned(uuid)
        return not is_web_goal(uuid) and (
            not self.rviz_owner or (
                task.rviz_writer is not None and task.rviz_writer == self.rviz_writer
                and time.monotonic() - self.rviz_seen < .8))

    def dispatch(self, task):
        task.native_id = secrets.token_bytes(16)
        task.child_id = None
        task.handle = None
        task.accepted = task.cancel_sent = task.retiring = False
        task.offset = task.current
        task.native_status = 'pending'
        task.sent_at = time.monotonic()
        task.dispatch_ns = time.time_ns()
        request = deepcopy(task.operator.request)
        if task.kind != NAVIGATE:
            request.poses = request.poses[task.offset:]
        stamp = self.node.get_clock().now().to_msg()
        for pose in [request.pose] if task.kind == NAVIGATE else request.poses:
            pose.header.stamp = stamp
        client = self.clients[task.kind]
        try:
            pending = client.send_goal_async(
                request, goal_uuid=self.uuid(uuid=list(task.native_id)),
                feedback_callback=lambda msg: self.feedback(task, msg))
        except (RuntimeError, ValueError) as exc:
            self.finish(task, ABORTED, reason=f'Native goal submission failed: {exc}')
            return
        pending.add_done_callback(lambda future: self.acceptance(task, future))

    def acceptance(self, task, future):
        if future.exception() is not None or not future.result().accepted:
            if self.task is task:
                if task.phase == 'paused':
                    task.accepted = True
                    task.native_status = 'rejected'
                    task.auto = False
                else:
                    self.finish(task, ABORTED, reason='Native goal rejected or acknowledgement failed')
            return
        handle = future.result()
        if self.task is not task:
            handle.cancel_goal_async()
            return
        task.handle = handle
        task.accepted = True
        if task.native_status == 'pending':
            task.native_status = 'accepted'
        handle.get_result_async().add_done_callback(lambda result: self.result(task, result))
        if task.phase == 'blocked' or (task.phase == 'paused' and not task.auto):
            self.cancel_native(task)

    def feedback(self, task, message):
        if self.task is not task or bytes(message.goal_id.uuid) != task.native_id:
            return
        feedback = message.feedback
        if task.kind == WAYPOINTS:
            count = len(task.operator.request.poses)
            index = task.offset + feedback.current_waypoint
            if task.current <= index < count:
                task.current = index
            feedback.current_waypoint = task.current
        elif task.kind == ROUTE:
            count = len(task.operator.request.poses)
            remaining = feedback.number_of_poses_remaining
            if 0 < remaining <= count - task.offset:
                task.current = max(task.current, count - remaining)
        if task.phase == 'running':
            task.operator.publish_feedback(feedback)

    def result(self, task, future):
        if self.task is not task:
            return
        response = None if future.exception() is not None else future.result()
        status = response.status if response is not None else ABORTED
        task.native_status = {SUCCEEDED: 'succeeded', CANCELED: 'canceled',
                              ABORTED: 'aborted'}.get(status, 'unavailable')
        task.handle = None
        if task.phase == 'blocked' or task.operator.is_cancel_requested:
            self.finish(task, CANCELED, response)
        elif status == SUCCEEDED:
            self.finish(task, status, response)
        elif task.validate_restart_path and status == ABORTED:
            self.pause('Native Nav2 aborted before confirming the restarted path', time.monotonic(),
                       allow_auto=False, execution=())
        elif task.phase in ('paused', 'resume_requested') and response is not None and (
                status == ABORTED or status == CANCELED and task.retiring):
            # Humble's generic ABORTED status does not establish why Nav2 stopped.
            if status == ABORTED:
                task.auto = False
        else:
            self.finish(task, status, response, reason=f'Native Nav2 result: {task.native_status}')

    def finish(self, task, status, response=None, *, reason=None):
        if task.operator.is_cancel_requested:
            task.operator.canceled()
        elif status == SUCCEEDED:
            task.operator.succeed()
        else:
            task.operator.abort()
        result = response.result if response is not None else self.types[task.kind].Result()
        if task.kind == WAYPOINTS and task.offset:
            result.missed_waypoints = [index + task.offset for index in result.missed_waypoints]
        outcome = 'succeeded' if status == SUCCEEDED else (
            'canceled' if task.operator.is_cancel_requested else 'aborted')
        reason = reason or task.reason or 'Native Nav2 completed the goal'
        self.last_result = dict(status=outcome, reason=reason)
        print(f'Navigation task {task.kind} {outcome}: {reason}', flush=True)
        self.task = None
        self.resume_ready = False
        task.done.set_result(result)

    def cancel_native(self, task):
        if task.handle is not None and not task.cancel_sent:
            if time.monotonic() < task.cancel_at + .25:
                return
            task.cancel_sent = task.retiring = True
            task.cancel_at = time.monotonic()
            try:
                pending = task.handle.cancel_goal_async()
            except (RuntimeError, ValueError):
                task.cancel_sent = False
                return

            def canceled(future):
                if (self.task is task and task.handle is not None
                        and (future.exception() is not None or not future.result().goals_canceling)):
                    task.cancel_sent = False

            pending.add_done_callback(canceled)

    def pause(self, reason, now, *, allow_auto, execution):
        task = self.task
        if task and task.phase in ('running', 'resume_requested'):
            task.phase, task.reason = 'paused', reason
            task.paused_at = now
            task.auto = allow_auto
            task.validate_restart_path = False
            task.auto_execution = execution
        if task and task.phase == 'paused':
            task.recovered_at = 0
            self.resume_ready = False
            if not allow_auto or now - task.paused_at >= SHORT_GAP_S:
                task.auto = False
                self.cancel_native(task)

    def block(self, reason):
        task = self.task
        self.resume_ready = False
        if task and task.phase != 'blocked':
            task.phase, task.reason = 'blocked', reason
            task.blocked_at = time.monotonic()
            self.cancel_native(task)

    def stop(self, _, response):
        if self.web_only:
            response.message = 'Use the active Dashboard control session'
            return response
        self.block('Operator requested STOP')
        response.success, response.message = True, 'STOP requested'
        return response

    def resume(self, _, response):
        if self.web_only:
            response.message = 'Use the active Dashboard control session'
            return response
        task = self.task
        if not (self.resume_ready and task and task.phase == 'paused' and self.owner_live(task)
                and not task.operator.is_cancel_requested):
            response.message = 'Resume requires a retained task, fresh feedback and verified STOP'
            return response
        # Recheck live feedback and authority on the gate's next tick.
        task.phase = 'resume_requested'
        self.resume_ready = False
        response.success, response.message = True, 'Resume requested'
        return response

    def update(self, now, wall, *, safe, automatic, settled, costmap, active, scan, execution):
        task = self.task
        was_resume_ready = self.resume_ready
        self.resume_ready = False
        if task is None:
            return 0
        if self.web_only:
            lease = web_goal_lease(task.operator.goal_id)
            request = int.from_bytes(lease[8:], 'big')
            if request > task.web_resume_seen:
                task.web_resume_seen = request
                if was_resume_ready and 0 <= time.monotonic_ns() - request < 250_000_000:
                    task.phase = 'resume_requested'
            owner_live = bool(lease)
        else:
            owner_live = self.owner_live(task)
        if not owner_live or task.operator.is_cancel_requested:
            self.block('Operator canceled or control connection lost')
        if task.phase == 'running' and not task.accepted and now - task.sent_at >= 3.:
            self.pause('Waiting for native Nav2 acknowledgement', now, allow_auto=False, execution=())
        if task.phase == 'blocked':
            self.cancel_native(task)
            if (task.accepted and task.handle is None
                    or now - task.blocked_at >= 3. and not any(active.values())):
                self.finish(task, CANCELED)
            return 0
        if task.phase not in ('paused', 'resume_requested'):
            return 0
        if task.auto and (not automatic or now - task.paused_at >= AUTO_HOLD_S
                          or not task.recovered_at and now - task.paused_at >= SHORT_GAP_S):
            task.auto = False
        keep_native = (task.auto and not task.retiring and execution
                       and execution == task.auto_execution)
        if not keep_native:
            self.cancel_native(task)
        if not safe:
            task.recovered_at = 0
            task.phase = 'paused'
            return 0
        if not task.recovered_at:
            task.recovered_at = wall
            task.recovery_scan = scan
        if (not settled or scan <= task.recovery_scan or costmap <= task.recovered_at
                or wall - task.recovered_at < STABLE_S * 1e9):
            return 0
        if keep_native and task.handle is not None:
            # The gate still requires a new controller command after this costmap update.
            return costmap
        self.resume_ready = (task.accepted and task.handle is None and not any(active.values()))
        if self.resume_ready and (task.auto or task.phase == 'resume_requested'):
            task.phase = 'running'
            task.validate_restart_path = task.auto
            task.reason = ''
            self.resume_ready = False
            self.dispatch(task)
        return 0

    def report(self):
        task = self.task
        if task is None:
            return None
        total = 1 if task.kind == NAVIGATE else len(task.operator.request.poses)
        return dict(phase=task.phase, reason=task.reason, action=task.kind[1:],
                    started_ns=task.started_ns,
                    native_status=task.native_status, resume_ready=self.resume_ready,
                    waypoint=task.current + 1, total=total)
