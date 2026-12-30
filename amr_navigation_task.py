"""Keep one operator task while its native Nav2 action stops or restarts."""
from copy import deepcopy
from dataclasses import dataclass
from math import atan2
import secrets
import time

from amr_diagnostics import diagnostic_hook, task_identity
from amr_ground_protocol import AuthorityError, DDSStamp, NS, check_dds_publisher
from amr_navigation_link import endpoint, is_web_goal, valid_pose, web_goal_lease, web_goal_owned

NAVIGATE = '/navigate_to_pose'
ROUTE = '/navigate_through_poses'
WAYPOINTS = '/follow_waypoints'
FOLLOW_PATH = '/follow_path'
# behavior_server's BackUp recovery action. Tracked the same way as
# FOLLOW_PATH (a native, non-root action): the velocity gate trusts its
# EXECUTING status as a second, equally valid reason to pass velocity
# through, alongside FollowPath, while the owning root task (NAVIGATE/
# ROUTE/WAYPOINTS) is still the authorized one. It is deliberately not a
# ROOT: the operator never dispatches it directly, the BT does, as part of
# an already-authorized mission's own recovery step.
BACKUP = '/backup'
ROOTS = (NAVIGATE, ROUTE, WAYPOINTS)
ACTIONS = (*ROOTS, FOLLOW_PATH, BACKUP)
NATIVE_PREFIX = '/amr/native'
ACCEPTED, EXECUTING, CANCELING, SUCCEEDED, CANCELED, ABORTED = range(1, 7)
ACK_TIMEOUT_S = 3.
RETRY_DELAY_S = 2.
MAX_AUTOMATIC_RETRIES = 1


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
    recovered_at: int = 0
    stopped_after: int = 0
    sent_at: float = 0.
    confirmation_required: bool = False
    confirmation_after_ns: int = 0
    resume_requested: bool = False
    resume_waiting: str = ''
    resume_notice: str = ''
    wait_for_costmap: bool = False
    retire_native: bool = False
    command_after_ns: int = 0
    retry_at: float = 0.
    automatic_retries: int = 0
    cancel_sent: bool = False
    cancel_at: float = 0.
    reason: str = ''
    native_status: str = 'pending'
    cancel_requested_at: float = 0.
    rviz_writer: bytes | None = None
    web_resume_seen: int = 0
    web_stop_seen: int = 0

    @property
    def poses(self):
        request = self.operator.request
        return [request.pose] if self.kind == NAVIGATE else request.poses


class NavigationTasks:
    def __init__(self, node, executor, *, web_only, rviz_owner, diagnostics=None):
        from nav2_msgs.action import FollowWaypoints, NavigateThroughPoses, NavigateToPose
        from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
        from rclpy.task import Future
        from std_msgs.msg import Empty
        from std_srvs.srv import Trigger
        from unique_identifier_msgs.msg import UUID

        self.diag = diagnostics
        self.hold_started_ns = self.stage_started_ns = None
        self.recovery_stage = None
        self.node, self.web_only, self.rviz_owner = node, web_only, rviz_owner
        self.future, self.uuid = Future, UUID
        self.types = dict(zip(ROOTS, (NavigateToPose, NavigateThroughPoses, FollowWaypoints)))
        self.clients = {kind: ActionClient(node, action, NATIVE_PREFIX + kind)
                        for kind, action in self.types.items()}
        self.task = None
        self.last_result = None
        self.finished_ns = 0
        self.admit = self.resume_ready = self.automatic_enabled = False
        self.rviz_seen = 0.
        self.rviz_writer = None
        self.executions = {}
        self.servers = []

        def cancel(handle):
            if self.task and handle == self.task.operator:
                self.cancel_task()
            return CancelResponse.ACCEPT

        async def execute(handle):
            return await self.executions.pop(bytes(handle.goal_id.uuid))

        for kind, action in self.types.items():
            def goal(request, kind=kind):
                poses = [request.pose] if kind == NAVIGATE else request.poses
                valid = (0 < len(poses) <= 32 and not getattr(request, 'behavior_tree', '')
                         and all(p.header.frame_id == 'map'
                                 and valid_pose(p.pose.position, p.pose.orientation) for p in poses))
                return (GoalResponse.ACCEPT if self.admit and self.task is None and valid
                        else GoalResponse.REJECT)

            def accepted(handle, kind=kind, action_type=action):
                task = Task(kind, handle, started_ns=time.time_ns(), done=Future(),
                            rviz_writer=self.rviz_writer)
                self.executions[bytes(handle.goal_id.uuid)] = task.done
                handle.execute()
                self.observe(task, 'GOAL_ACCEPTED')
                if self.task is not None or not self.admit or not self.owner_live(task):
                    handle.abort()
                    self.observe(task, 'GOAL_ABORTED', reason='Operator admission lost')
                    task.done.set_result(action_type.Result())
                    return
                self.admit = False
                self.task = task
                if handle.is_cancel_requested:
                    self.cancel_task()
                    task.accepted = True
                else:
                    self.dispatch(task)

            self.servers.append(ActionServer(
                node, action, kind, execute_callback=execute, goal_callback=goal,
                cancel_callback=cancel, handle_accepted_callback=accepted))
        if rviz_owner:
            executor.subscribe(node, Empty, '/amr/rviz_heartbeat', self.heartbeat, 1)
        node.create_service(Trigger, '/amr/resume_navigation', self.resume)
        node.create_service(Trigger, '/amr/stop_navigation', self.stop)

    @diagnostic_hook
    def observe(self, task, event, **details):
        self.diag.emit(event, **task_identity(task), **details)

    @diagnostic_hook
    def observe_stage(self, task, stage, reason=None):
        if stage == self.recovery_stage:
            return
        now = time.monotonic_ns()
        if self.recovery_stage:
            self.observe(task, 'RECOVERY_STAGE_END', stage=self.recovery_stage,
                         duration_ms=(now - self.stage_started_ns) / 1e6)
        self.recovery_stage = stage
        self.stage_started_ns = now if stage else None
        if stage:
            self.observe(task, stage, reason=reason)

    @diagnostic_hook
    def observe_hold(self, task, reason):
        self.hold_started_ns = time.monotonic_ns()
        self.observe(task, 'HOLD_ENTER', reason=reason,
                     requires_confirmation=task.confirmation_required)

    @diagnostic_hook
    def observe_hold_exit(self, task, outcome):
        if self.hold_started_ns is None:
            return
        self.observe_stage(task, None)
        self.observe(task, 'HOLD_EXIT', outcome=outcome,
                     hold_duration_ms=(time.monotonic_ns() - self.hold_started_ns) / 1e6)
        self.hold_started_ns = None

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
        previous_native_id = task.native_id
        task.native_id = native_id = secrets.token_bytes(16)
        task.child_id = None
        task.handle = None
        task.accepted = task.cancel_sent = task.retire_native = False
        task.offset = task.current
        task.native_status = 'pending'
        task.sent_at = time.monotonic()
        task.dispatch_ns = time.time_ns()
        if task.kind == NAVIGATE:
            request = deepcopy(task.operator.request)
            poses = [request.pose]
        else:
            request = self.types[task.kind].Goal(poses=deepcopy(task.poses[task.offset:]))
            poses = request.poses
        stamp = self.node.get_clock().now().to_msg()
        for pose in poses:
            pose.header.stamp = stamp
        client = self.clients[task.kind]
        try:
            pending = client.send_goal_async(
                request, goal_uuid=self.uuid(uuid=list(native_id)),
                feedback_callback=lambda msg: self.feedback(task, msg))
        except (RuntimeError, ValueError) as exc:
            task.accepted = True
            task.native_status = 'unavailable'
            self.hold(f'Native goal submission failed: {exc}', confirmation=True)
            return
        pending.add_done_callback(lambda future: self.acceptance(task, native_id, future))
        if previous_native_id:
            self.observe(task, 'NATIVE_ACTION_RESTART', previous_native_goal_id=previous_native_id.hex())

    def acceptance(self, task, native_id, future):
        handle = None if future.exception() is not None else future.result()
        if self.task is not task or task.native_id != native_id:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        task.accepted = True
        if handle is None or not handle.accepted:
            task.native_status = 'rejected' if handle is not None else 'unavailable'
            self.hold('Native goal rejected or acknowledgement failed', confirmation=True)
            return
        task.handle = handle
        if task.native_status == 'pending':
            task.native_status = 'accepted'
        handle.get_result_async().add_done_callback(lambda result: self.result(task, native_id, result))
        if task.retire_native or task.phase == 'canceling':
            self.cancel_native(task)

    def feedback(self, task, message):
        if (self.task is not task or task.handle is None
                or bytes(message.goal_id.uuid) != task.native_id):
            return
        feedback = message.feedback
        if task.kind == ROUTE:
            remaining = feedback.number_of_poses_remaining
            remaining_count = len(task.poses) - task.offset
            index = min(len(task.poses) - 1, len(task.poses) - remaining)
            if 0 <= remaining <= remaining_count and task.current < index:
                previous = task.current
                task.current = index
                self.observe(task, 'WAYPOINT_CHANGED', waypoint=index + 1,
                             previous_waypoint=previous + 1)
        elif task.kind == WAYPOINTS:
            index = task.offset + feedback.current_waypoint
            if task.current <= index < len(task.poses):
                previous = task.current
                task.current = index
                if previous != index:
                    self.observe(task, 'WAYPOINT_CHANGED', waypoint=index + 1)
            feedback.current_waypoint = task.current
        if task.phase == 'running':
            task.operator.publish_feedback(feedback)

    def result(self, task, native_id, future):
        if self.task is not task or task.native_id != native_id:
            return
        response = None if future.exception() is not None else future.result()
        status = response.status if response is not None else ABORTED
        task.native_status = {SUCCEEDED: 'succeeded', CANCELED: 'canceled',
                              ABORTED: 'aborted'}.get(status, 'unavailable')
        task.handle = None
        if status == ABORTED:
            self.observe(task, 'GOAL_ABORTED', scope='native',
                         reason='Native Nav2 aborted' if response is not None else 'Result unavailable')
        missed = response.result.missed_waypoints if response and task.kind == WAYPOINTS else ()
        if missed:
            task.current = min(task.current, task.offset + min(missed))
        if task.phase == 'canceling' or task.operator.is_cancel_requested:
            self.finish(task, CANCELED)
        elif status == SUCCEEDED and not missed and self.owner_live(task):
            self.finish(task, status, response)
        elif task.phase == 'running' or not task.confirmation_required:
            if response is None:
                task.native_status = 'unavailable'
            # Humble does not expose a planner error code on NavigateToPose.
            # An abort can be retried from fresh Nav2 inputs at a bounded rate.
            recoverable = response is not None and status in (ABORTED, CANCELED)
            reason = ('Waiting for safe path' if status == ABORTED else
                      f'Native Nav2 result: {task.native_status}')
            # A paused action can terminate while its sensor input is unavailable.
            # Only failures during normal execution consume the mission retry.
            interrupted = task.phase == 'paused' and not task.confirmation_required
            auto_retry = (recoverable and self.automatic_enabled and not task.confirmation_required
                          and (interrupted or task.automatic_retries < MAX_AUTOMATIC_RETRIES))
            self.hold(reason, confirmation=not auto_retry)
            if auto_retry:
                if not interrupted:
                    task.automatic_retries += 1
                task.retry_at = time.monotonic() + RETRY_DELAY_S
            else:
                task.retry_at = 0.

    def finish(self, task, status, response=None, *, reason=None):
        if task.operator.is_cancel_requested:
            task.operator.canceled()
        elif status == SUCCEEDED:
            task.operator.succeed()
        else:
            task.operator.abort()
        result = response.result if response is not None else self.types[task.kind].Result()
        outcome = 'succeeded' if status == SUCCEEDED else 'canceled'
        reason = reason or task.reason or 'Native Nav2 completed the goal'
        self.finished_ns = time.time_ns()
        self.last_result = dict(status=outcome, reason=reason, finished_ns=self.finished_ns)
        print(f'Navigation task {task.kind} {outcome}: {reason}', flush=True)
        self.observe_hold_exit(task, outcome)
        terminal = {SUCCEEDED: 'GOAL_SUCCEEDED', CANCELED: 'GOAL_CANCELED'}.get(status, 'GOAL_ABORTED')
        self.observe(task, terminal, scope='operator', reason=reason)
        self.task = None
        self.resume_ready = False
        task.done.set_result(result)

    def cancel_native(self, task):
        if task.handle is not None and not task.cancel_sent:
            if time.monotonic() < task.cancel_at + .25:
                return
            task.cancel_sent = True
            handle = task.handle
            task.cancel_at = time.monotonic()
            try:
                pending = task.handle.cancel_goal_async()
            except (RuntimeError, ValueError):
                task.cancel_sent = False
                return

            def canceled(future):
                if (self.task is task and task.handle is handle
                        and (future.exception() is not None or not future.result().goals_canceling)):
                    task.cancel_sent = False

            pending.add_done_callback(canceled)

    def hold(self, reason, *, confirmation=False, retire=False, wait_for_costmap=False):
        task = self.task
        if task is None or task.phase == 'canceling':
            return
        entering_hold = task.phase != 'paused'
        if entering_hold:
            task.stopped_after = time.time_ns()
            task.resume_notice = ''
        if not task.confirmation_required or (confirmation and retire):
            task.reason = reason
        task.confirmation_required |= confirmation
        task.wait_for_costmap |= wait_for_costmap
        task.retire_native |= retire
        task.phase = 'paused'
        if entering_hold:
            self.observe_hold(task, reason)
        if confirmation and retire:
            if task.resume_requested:
                task.resume_notice = f'Resume cleared · {reason}'
            task.resume_requested = False
            task.confirmation_after_ns = time.monotonic_ns()
        self.resume_ready = False

    def cancel_task(self):
        task = self.task
        self.resume_ready = False
        if task and task.phase != 'canceling':
            task.phase, task.reason = 'canceling', 'Operator canceled'
            self.observe(task, 'OPERATOR_CANCEL', reason=task.reason)
            self.observe_hold_exit(task, 'canceling')
            task.cancel_requested_at = time.monotonic()
            self.cancel_native(task)

    def stop(self, _, response):
        if self.web_only:
            response.message = 'Use the active Dashboard control session'
            return response
        if self.task:
            self.observe(self.task, 'OPERATOR_PAUSE', reason='Operator requested STOP')
        self.hold('Operator requested STOP', confirmation=True, retire=True)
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
        task.resume_requested = True
        task.resume_notice = ''
        task.automatic_retries = 0
        self.observe(task, 'OPERATOR_RESUME', reason='Resume queued')
        response.success, response.message = True, 'Resume queued; waiting for safe motion'
        return response

    def update(self, now, wall, *, safe, automatic, settled, local_costmap, active, recovery_reason=''):
        task = self.task
        self.resume_ready = False
        if task is None:
            return
        if task.operator.is_cancel_requested:
            self.cancel_task()
        if task.phase == 'canceling':
            self.cancel_native(task)
            if not any(active.values()) and (task.handle is None and task.accepted
                                             or now - task.cancel_requested_at >= ACK_TIMEOUT_S):
                self.finish(task, CANCELED)
            return

        owner_live = self.owner_live(task) if not self.web_only else False
        if self.web_only:
            lease = web_goal_lease(task.operator.goal_id)
            owner_live = bool(lease)
            stop = int.from_bytes(lease[16:24], 'big')
            resume = int.from_bytes(lease[8:16], 'big')
            if stop > task.web_stop_seen:
                task.web_stop_seen = stop
                self.observe(task, 'OPERATOR_PAUSE', reason='Dashboard STOP')
                self.hold('Operator requested STOP', confirmation=True, retire=True)
            if resume > task.web_resume_seen:
                task.web_resume_seen = resume
                if (owner_live and resume > max(stop, task.confirmation_after_ns)
                        and task.phase == 'paused' and task.confirmation_required):
                    task.resume_requested = True
                    task.resume_notice = ''
                    task.automatic_retries = 0
                    self.observe(task, 'OPERATOR_RESUME', reason='Dashboard Resume queued')

        if not owner_live:
            self.hold('Operator connection or control authority lost', confirmation=True, retire=True)
        if task.phase == 'running':
            if not task.accepted and now - task.sent_at >= ACK_TIMEOUT_S:
                self.hold('Waiting for native Nav2 acknowledgement', confirmation=True, retire=True)
            return
        if task.retire_native:
            self.cancel_native(task)
        if not safe:
            task.recovered_at = 0
            task.resume_waiting = recovery_reason or 'Waiting for safe navigation inputs'
            self.observe_stage(task, 'WAITING_FOR_SAFE_INPUTS', task.resume_waiting)
            return
        if task.wait_for_costmap and not task.recovered_at:
            task.recovered_at = wall
        if not settled:
            task.resume_waiting = 'Waiting for measured STOP'
            self.observe_stage(task, 'WAITING_FOR_MEASURED_STOP', task.resume_waiting)
            return
        if task.wait_for_costmap and local_costmap <= task.recovered_at:
            task.resume_waiting = 'Waiting for local costmap update after LiDAR recovery'
            self.observe_stage(task, 'WAITING_FOR_COSTMAP_UPDATE', task.resume_waiting)
            return

        can_continue = task.handle is not None and not task.retire_native
        can_restart = task.accepted and task.handle is None and not any(active.values())
        if not (can_continue or can_restart):
            task.resume_waiting = 'Waiting for the previous native action to settle'
            self.observe_stage(task, 'WAITING_FOR_NATIVE_ACTION', task.resume_waiting)
            return
        self.resume_ready = task.confirmation_required and (owner_live or self.web_only)
        if not owner_live or not (task.resume_requested or automatic and not task.confirmation_required):
            self.observe_stage(task, 'WAITING_FOR_AUTHORIZATION')
            return
        if can_restart and now < task.retry_at and not task.resume_requested:
            self.observe_stage(task, 'WAITING_FOR_RETRY')
            return
        task.command_after_ns = wall
        task.phase = 'running'
        task.reason = ''
        if task.resume_requested:
            task.resume_notice = 'Resume applied'
        else:
            self.observe(task, 'AUTO_RECOVERY', native_restart=can_restart, reason='Recovery conditions met')
        self.observe_hold_exit(task, 'operator_resume' if task.resume_requested else 'automatic')
        task.confirmation_required = task.resume_requested = False
        task.wait_for_costmap = False
        task.recovered_at = 0
        self.resume_ready = False
        if can_restart:
            self.dispatch(task)

    def report(self):
        task = self.task
        if task is None:
            return None
        poses = [dict(x=p.pose.position.x, y=p.pose.position.y,
                      yaw=atan2(2 * (p.pose.orientation.w * p.pose.orientation.z
                                     + p.pose.orientation.x * p.pose.orientation.y),
                                1 - 2 * (p.pose.orientation.y ** 2 + p.pose.orientation.z ** 2)))
                 for p in task.poses]
        return dict(phase=task.phase, reason=task.reason, action=task.kind[1:],
                    started_ns=task.started_ns, dispatch_ns=task.dispatch_ns,
                    native_status=task.native_status, resume_ready=self.resume_ready,
                    resume_waiting=task.resume_waiting if task.resume_requested and task.phase == 'paused' else None,
                    resume_notice=task.resume_notice or None,
                    automatic=task.phase == 'paused' and not task.confirmation_required,
                    waypoint=task.current + 1, total=len(poses), poses=poses,
                    operator_id=bytes(task.operator.goal_id.uuid).hex() if self.web_only else None)
