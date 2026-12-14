"""Isolated Gazebo Transport input. Only ROS mode subscribes to ROS 2."""
import os
import sys
import time
from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist


def axes(keys):
    if 'space' in keys:
        return (0., 0., 0.)
    speed = 1. if keys & {'shift_l', 'shift_r'} else .6
    return (speed * (('w' in keys) - ('s' in keys)),
            .3 * (('a' in keys) - ('d' in keys)),
            .65 * (('q' in keys) - ('e' in keys)))


def keyboard(send, alive, connected):
    import tkinter as tk
    view = tk.Tk()
    view.title('ME332 | Go2 Keyboard')
    view.configure(bg='#122137')
    view.attributes('-topmost', True)
    held = set()
    mouse = set()
    status = tk.StringVar()
    label = tk.StringVar()
    header = tk.Label(view, textvariable=status, bg='#122137', font=('Sans', 13, 'bold'), pady=9)
    header.pack()
    pad = tk.Frame(view, bg='#122137')
    pad.pack()
    buttons = {}

    def stop(event=None):
        held.clear()
        mouse.clear()
        send()

    def press(key):
        view.focus_set()
        mouse.clear()
        mouse.add(key)

    for i, (key, name) in enumerate(zip('qweasd', ['Turn L','Forward','Turn R','Left','Back','Right'])):
        b = tk.Label(pad, text=key.upper()+'  '+name, width=12, pady=12,
                     font=('Sans', 12), cursor='hand2')
        b.grid(row=i//3, column=i%3, padx=2, pady=2)
        b.bind('<ButtonPress-1>', lambda e, k=key: press(k))
        b.bind('<Leave>', lambda e: mouse.clear())
        buttons[key] = b
    tk.Label(view, text='Hold a button or key  |  Shift+W fast  |  Esc exit',
             fg='white', bg='#122137', font=('Sans', 11), pady=7).pack()
    bar = tk.Label(view, text='STOP   /   SPACE', bg='#993846', fg='white',
                   cursor='hand2', font=('Sans', 12, 'bold'), pady=7)
    bar.pack(fill='x')
    bar.bind('<ButtonPress-1>', stop)
    tk.Label(view, textvariable=label, fg='#55ebc1', bg='#122137',
             font=('Monospace', 11), pady=10).pack()
    view.bind('<ButtonRelease-1>', lambda e: mouse.clear())
    view.bind('<Button-1>', lambda e: view.focus_set())
    view.bind('<KeyPress>', lambda e: held.add(e.keysym.lower()))
    view.bind('<KeyRelease>', lambda e: held.discard(e.keysym.lower()))
    view.bind('<FocusOut>', stop)
    view.bind('<Escape>', lambda e: view.destroy())

    def update():
        if not alive():
            view.destroy()
            return
        ready = connected()
        focused = view.focus_displayof() is not None
        if not ready or not focused:
            stop()
        status.set('Connecting to Gazebo...' if not ready else
                   'READY   /   Hold W to walk' if focused else 'CLICK HERE to enable keys')
        header.configure(fg='#55ebc1' if ready and focused else '#ffcb70')
        keys = held | mouse
        for key, button in buttons.items():
            button.configure(bg='#55ebc1' if key in keys else '#d7e8ff')
        command = axes(keys)
        send(*command)
        label.set('vx %+.2f     vy %+.2f     yaw %+.2f' % command)
        view.after(40, update)
    view.after(100, view.focus_force)
    update()
    view.mainloop()


def ros(send, alive, test):
    import rclpy
    from geometry_msgs.msg import Twist as RosTwist
    rclpy.init(args=[])
    bridge = rclpy.create_node('me332_go2_input')
    topic = '/go2_rl/cmd_vel'
    bridge.create_subscription(RosTwist, topic,
        lambda msg: send(msg.linear.x, msg.linear.y, msg.angular.z), 1)
    if test:
        source = bridge.create_publisher(RosTwist, topic, 1)
    start = time.monotonic()
    try:
        while alive() and rclpy.ok():
            if test:
                elapsed = time.monotonic() - start
                if elapsed > 7:
                    break
                # Stop publishing to test the plugin watchdog.
                if elapsed < 4:
                    msg = RosTwist()
                    msg.linear.x = axes({'w'})[0] if elapsed > 1 else 0.
                    source.publish(msg)
            rclpy.spin_once(bridge, timeout_sec=.02)
            if test:
                time.sleep(.02)
    finally:
        bridge.destroy_node()
        rclpy.try_shutdown()


def main(mode, server):
    node = Node()
    pub = node.advertise('/go2_rl/cmd_vel', Twist)
    def send(x=0., y=0., yaw=0.):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = x, y, yaw
        pub.publish(msg)
    def alive():
        return os.path.isdir(f'/proc/{server}')
    try:
        if mode == 'keyboard':
            keyboard(send, alive, pub.has_connections)
        else:
            ros(send, alive, mode == 'bridge-test')
    finally:
        send()


if __name__ == '__main__':
    main(sys.argv[1], int(sys.argv[2]))
