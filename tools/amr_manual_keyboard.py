#!/usr/bin/env python3
"""Desktop W/A/S/D hold source for exclusive Manual mode."""
import argparse
from pathlib import Path
import secrets
import sys
import tkinter as tk

import rclpy
from geometry_msgs.msg import TwistStamped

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
    directions = dict(w=(args.speed, 0.), s=(-args.speed, 0.), a=(0., .25), d=(0., -.25))
    held = None
    token = ''
    release_timer = None
    repeat_timer = None

    def publish(phase):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = f'{phase}/{token}'
        if held is not None and phase != 'stop':
            msg.twist.linear.x, msg.twist.angular.z = directions[held]
        pub.publish(msg)

    def halt(_=None):
        nonlocal held, release_timer
        if release_timer is not None:
            root.after_cancel(release_timer)
            release_timer = None
        if held is not None:
            held = None
            publish('stop')

    def edge(event):
        nonlocal held, token, release_timer
        key = event.keysym.lower()
        if key in ('escape', 'space'):
            halt()
        elif key in directions:
            if key == held and release_timer is not None:
                root.after_cancel(release_timer)
                release_timer = None
            elif held is None:
                held, token = key, secrets.token_hex(16)
                publish('start')
            elif key != held:
                halt()

    def release(event):
        nonlocal release_timer
        if held is not None and event.keysym.lower() == held and release_timer is None:
            release_timer = root.after(30, halt)

    def keepalive():
        nonlocal repeat_timer
        if not rclpy.ok():
            root.destroy()
            return
        if held is not None:
            publish('hold')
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
