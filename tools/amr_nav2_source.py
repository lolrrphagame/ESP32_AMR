#!/usr/bin/env python3
"""Laptop source for the Pi-local Nav2 command adapter."""
import argparse
import ctypes as ct
import math
import multiprocessing
import os
import socket
import json
import select
from pathlib import Path
import secrets
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_ground_protocol import (AuthorityError, CLOCK_OFFSET_NS, DDSStamp, DEADMAN_NS, NS,
                                 SOURCE_TOPICS, WallClockGuard, command_qos, token_valid)
from amr_navigation_link import FeedbackWindow, is_web_goal, web_goal_owned
from amr_nav2_peer import PeerSocket
from amr_ros2_bridge_v3 import wheel_targets


def clock_responder(link, channel, instance, clock):
    # No ROS or DDS operations in this process. It can prove time only.
    while multiprocessing.parent_process().is_alive():
        if not select.select([link.sock], [], [], .1)[0]:
            continue
        for (nonce,) in link.receive():
            try:
                t2 = clock.check()
                challenge = [nonce, t2, time.monotonic()]
                link.send(['clock', nonce, instance, None, t2, clock.check()])
            except AuthorityError as exc:
                link.send(['fault', nonce, instance, None, 0, 0, str(exc)])
                return
            try:
                channel.send(json.dumps(challenge).encode())
            except BlockingIOError:
                pass


def run(session, pi, library, tolerance, *, actions=('/navigate_to_pose',)):
    import rclpy
    from action_msgs.msg import GoalStatus, GoalStatusArray
    from rclpy.qos import qos_profile_action_status_default
    from geometry_msgs.msg import Twist
    from rclpy._rclpy_pybind11 import RCLError
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import get_rmw_implementation_identifier

    if get_rmw_implementation_identifier() != 'rmw_fastrtps_cpp':
        raise AuthorityError('Nav2 writer host verification requires rmw_fastrtps_cpp')

    take = ct.CDLL(str(library.resolve())).amr_take_twist
    take.argtypes = [ct.c_void_p, ct.POINTER(ct.c_double), ct.POINTER(ct.c_int64), ct.POINTER(ct.c_uint8)]
    take.restype = ct.c_int
    link = PeerSocket(session, pi, pi=False)
    clock = WallClockGuard()
    rclpy.init(args=[])
    node = rclpy.create_node('amr_nav2_source')
    # A separate unspun node lets rcl_take consume the Twist AND its rmw_message_info.
    reader = rclpy.create_node('amr_nav2_writer_reader')
    topic = SOURCE_TOPICS['nav2']
    sub = reader.create_subscription(Twist, topic, lambda _: None, command_qos())
    values, stamps, writer = (ct.c_double * 6)(), (ct.c_int64 * 2)(), (ct.c_uint8 * 24)()
    web_only = os.environ.get('AMR_WEB_CONTROL') == '1'
    health = FeedbackWindow(tolerance)
    health.subscribe(node)
    instance = secrets.token_hex(16)
    unresolved = {}

    def goals(message, action):
        unresolved[action] = [state for state in message.status_list if state.status in
                              (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                               GoalStatus.STATUS_CANCELING)]

    for action in actions:
        node.create_subscription(GoalStatusArray, action + '/_action/status',
                                 lambda message, name=action: goals(message, name),
                                 qos_profile_action_status_default)
    rx, tx = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
    rx.setblocking(False)
    tx.setblocking(False)
    worker = multiprocessing.get_context('spawn').Process(
        target=clock_responder, args=(link, tx, instance, clock), daemon=True)
    worker.start()
    tx.close()
    local_prefix = None
    owner = challenge = fault = None
    last_source = next_graph = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.002)
            try:
                clock.check()
            except AuthorityError as exc:
                fault = str(exc)
            for _ in range(8):
                try:
                    challenge = json.loads(rx.recv(256))
                except BlockingIOError:
                    break
                nonce = challenge[0]
                if fault:
                    link.send(['fault', nonce, instance, owner, 0, 0, fault])
                elif owner:
                    link.send(['ready', nonce, instance, owner, challenge[1], time.time_ns()])
            try:
                with sub.handle:
                    rc = take(sub.handle.pointer, values, stamps, writer)
                if rc < 0:
                    raise AuthorityError('failed to take DDS Twist with metadata')
                now = time.monotonic()
                if rc or now >= next_graph:
                    next_graph = now + .04
                    if local_prefix is None:
                        local = [ep for ep in reader.get_subscriptions_info_by_topic(topic)
                                 if ep.node_name == reader.get_name() and ep.node_namespace == reader.get_namespace()]
                        if len(local) > 1:
                            raise AuthorityError('multiple Nav2 source readers')
                        if not local:
                            continue
                        # Fast DDS GUID_t::is_on_same_host_as compares the first four bytes.
                        local_prefix = bytes(local[0].endpoint_gid)[:4]
                    endpoints = reader.get_publishers_info_by_topic(topic)
                    if len(endpoints) > 1 or (owner and not endpoints):
                        raise AuthorityError('Nav2 publisher conflict or loss')
                    if endpoints:
                        ep = endpoints[0]
                        gid = bytes(ep.endpoint_gid).hex()
                        if (ep.node_namespace, ep.node_name) == ('/', 'controller_server'):
                            if bytes(ep.endpoint_gid)[:4] != local_prefix:
                                raise AuthorityError('Nav2 writer is outside the verified laptop clock domain')
                            if owner and gid != owner:
                                raise AuthorityError('controller_server writer GID changed')
                            owner = gid
                        elif owner:
                            raise AuthorityError(f'unexpected Nav2 publisher {ep.node_namespace}/{ep.node_name}')
                if not rc or fault or not owner or not challenge:
                    continue
                if bytes(writer).hex() != owner:
                    raise AuthorityError('Nav2 DDS sample writer mismatch')
                wall = clock.check()
                stamp = DDSStamp.read(dict(source_timestamp=stamps[0], received_timestamp=stamps[1]), wall)
                if stamp.source <= last_source:
                    continue
                last_source = stamp.source
                wheel_targets(values)
                goal_at = 0
                current = [state for states in unresolved.values() for state in states]
                if len(current) == 1 and current[0].status == GoalStatus.STATUS_EXECUTING:
                    stamp_goal = current[0].goal_info.stamp
                    goal_at = stamp_goal.sec * NS + stamp_goal.nanosec
                if any(values):
                    if ((web_only and (not goal_at or not web_goal_owned(current[0].goal_info.goal_id)))
                            or (not web_only and goal_at and is_web_goal(current[0].goal_info.goal_id))):
                        # Send a fresh authenticated neutral command. Killing the
                        # web backend must stop even before a ROS cancel is processed.
                        outgoing = [0.] * 6
                    elif not goal_at:
                        continue
                    else:
                        outgoing = list(values)
                else:
                    outgoing = list(values)
                nonce, t2, received_at = challenge
                if time.monotonic() - received_at >= DEADMAN_NS / NS:
                    continue
                until = health.valid_until()
                if any(outgoing) and wall >= until:
                    continue  # The Pi still enforces the last admitted feedback deadline.
                link.send(['cmd', nonce, instance, owner, t2, clock.check(),
                           stamp.source, stamp.received, outgoing, until, goal_at])
            except (AuthorityError, ValueError) as exc:
                if fault is None:
                    fault = str(exc)
                    print(f'Nav2 source inhibited: {fault}', file=sys.stderr, flush=True)
    except ExternalShutdownException:
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        worker.terminate()
        worker.join()
        rx.close()
        link.sock.close()
        reader.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--session', required=True)
    p.add_argument('--pi', required=True)
    p.add_argument('--library', type=Path, default=Path(__file__).resolve().parents[1] / 'build/nav2_take.so')
    p.add_argument('--amcl-tolerance', type=float, default=.5)
    args = p.parse_args()
    if not token_valid(args.session) or not math.isfinite(args.amcl_tolerance) or args.amcl_tolerance < 0:
        p.error('invalid session or AMCL transform tolerance')
    try:
        run(args.session, args.pi, args.library, args.amcl_tolerance)
    except KeyboardInterrupt:
        pass
