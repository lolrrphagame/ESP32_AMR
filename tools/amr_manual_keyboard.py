#!/usr/bin/env python3
"""Desktop W/A/S/D hold source for exclusive Manual mode."""
import argparse
import json
from pathlib import Path
import sys
import time
import tkinter as tk

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_action_status_default
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_ground_protocol import command_qos
from amr_manual_velocity import INTENT_TOPIC


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, choices=(.045, .05), default=.045)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('amr_manual_keyboard')
    pub = node.create_publisher(TwistStamped, INTENT_TOPIC, command_qos())
    root = tk.Tk()
    root.title('AMR keyboard hold-to-drive')
    tk.Label(root, text='Hold W/A/S/D. Release or press Space to STOP.', padx=20, pady=22).pack()
    label = tk.StringVar(value='Waiting for verified STOP')
    tk.Label(root, textvariable=label, pady=8).pack()
    state = {}
    blocked = set()
    unblock_timers = {}

    def receive(message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        if isinstance(report, dict):
            state.clear()
            state.update(report)

    node.create_subscription(String, '/amr/navigation_state', receive, qos_profile_action_status_default)

    def fresh():
        return 0 <= time.monotonic_ns() - state.get('sent_monotonic_ns', 0) < 400_000_000

    def ready():
        return fresh() and state.get('manual_ready') is True and not state.get('manual_web')
    directions = dict(w=(args.speed, 0.), s=(-args.speed, 0.), a=(0., .25), d=(0., -.25))
    held = None
    press = 0
    release_timer = None
    repeat_timer = None

    def publish(phase):
        if not rclpy.ok():
            return
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = f'manual/{press}'
        if held is not None and phase != 'stop':
            msg.twist.linear.x, msg.twist.angular.z = directions[held]
        pub.publish(msg)

    def halt(event=None, *, inhibit=False):
        nonlocal held, release_timer
        if held is not None and (inhibit or event is not None):
            blocked.add(held)
        if release_timer is not None:
            root.after_cancel(release_timer)
            release_timer = None
        if held is not None:
            held = None
            publish('stop')

    def edge(event):
        nonlocal held, press, release_timer
        key = event.keysym.lower()
        pending = unblock_timers.pop(key, None)
        if pending is not None:
            root.after_cancel(pending)
        if key in ('escape', 'space'):
            halt(inhibit=True)
        elif key in directions and key not in blocked:
            if key == held and release_timer is not None:
                root.after_cancel(release_timer)
                release_timer = None
            elif held is None:
                if ready():
                    held, press = key, time.time_ns()
                    publish('start')
                else:
                    blocked.add(key)
            elif key != held:
                blocked.add(key)
                halt(inhibit=True)

    def release(event):
        nonlocal release_timer
        key = event.keysym.lower()
        if key in blocked:
            def unblock():
                unblock_timers.pop(key, None)
                blocked.discard(key)
            if key not in unblock_timers:
                unblock_timers[key] = root.after(30, unblock)
        if held is not None and key == held and release_timer is None:
            release_timer = root.after(30, halt)

    def keepalive():
        nonlocal repeat_timer
        if not rclpy.ok():
            root.destroy()
            return
        rclpy.spin_once(node, timeout_sec=0.)
        if held is not None:
            if not fresh() or state.get('fault'):
                halt(inhibit=True)
            else:
                publish('hold')
        label.set('Hold active' if held else 'Ready' if ready() else 'Waiting for verified STOP')
        repeat_timer = root.after(65, keepalive)

    def close():
        halt()
        if repeat_timer is not None:
            root.after_cancel(repeat_timer)
        root.destroy()

    root.bind('<KeyPress>', edge)
    root.bind('<KeyRelease>', release)
    root.bind('<FocusOut>', halt)
    root.bind('<Unmap>', halt)
    root.protocol('WM_DELETE_WINDOW', close)
    try:
        keepalive()
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
