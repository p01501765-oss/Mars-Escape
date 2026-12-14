"""Run inside the private Gazebo session created by launch.sh."""
import os
import math
from pathlib import Path
import subprocess
import sys
import signal
import time
import rclpy
import run_me332_chain as chain
import run_stair_demo as stairs
signal.signal(signal.SIGINT,lambda *_: sys.exit(130))
from drive import Drive

out = Path(sys.argv[1])
color = sys.argv[2]
if color not in chain.PICK_X or not os.environ.get('GZ_PARTITION','').startswith('mars_escape_'):
    raise SystemExit('Invalid simulation or color')


def receive(*choices):
    while True:
        print('READY', *choices, flush=True)
        line = sys.stdin.buffer.raw.readline().decode()
        if not line or line.strip() == 'quit':
            raise SystemExit(20 if '--cross' in sys.argv else 0)
        if line.strip() in choices:
            print('BUSY', line.strip(), flush=True)
            return line.strip()


def pause(active):
    result = subprocess.check_output([
        'gz','service','-s','/world/default/control','--reqtype','gz.msgs.WorldControl',
        '--reptype','gz.msgs.Boolean','--timeout','4000','--req',
        'pause: ' + str(active).lower()], text=True, timeout=8)
    if 'data: true' not in result:
        raise RuntimeError(result)


class Summit(stairs.LivePose):
    waiting = True
    paused_seconds = 0.

    def read(self):
        scene = super().read()
        p, rot = self.pose(scene,'mars_escape')
        if self.waiting and p[0] <= -2.35:
            if not (-2.70 < p[0] and p[2] > .46 and rot[2,2] > .85):
                raise RuntimeError(f'Unexpected summit pose {p}')
            Summit.waiting = False
            pause(True)
            started = time.monotonic()
            print('Summit pause requested at', p)
            receive('descend')
            Summit.paused_seconds += time.monotonic() - started
            pause(False)
            return super().read()
        return scene


if '--cross' in sys.argv:
    stairs.LivePose = Summit
    # Exclude intentional pauses from the stair runner's stuck timer.
    stairs.monotonic = lambda: time.monotonic() - Summit.paused_seconds
    sys.argv = ['stairs','--confirm-course','--me332','--live-pose','--handoff',
                '--csv',str(out/'stairs.csv'),'--feet-csv',str(out/'feet.csv')]
    if os.getenv('GESTURE_LOAD'):
        sys.argv.extend(['--carry',color])
    if stairs.main() != 0 or Summit.waiting:
        raise RuntimeError('Stair traversal incomplete')
    raise SystemExit


def place_here(stream):
    import sample_grasp as grasp
    base,_=stream.pose(stream.read(),'mars_escape')
    # Local floor target, preserving the original contact and drift checks.
    grasp.ME332_GOAL=base[:2].copy()
    grasp.ME332_GOAL_SURFACE_Z=0.
    arm=grasp.SampleGrasp()
    try:
        print('Local placement on floor near',base)
        arm.place_course_ball_at_goal(color)
    finally:
        arm.destroy_node()


def floor():
    global color
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('gesture_sim')
    stream = chain.LivePose()
    try:
        stairs.stow_arm()
        drive=Drive(node,stream)
        while True:
            base,_=drive.pose()
            missions=('pick_red','pick_green','pick_blue','ascend','goal') if math.hypot(*base[:2])<.245 and base[2]>.21 else ()
            cmd = receive('come','away','left','right','up','sit',*missions)
            if cmd=='goal':
                chain.execute('run_me332_navigation','--destination','goal','--timeout',600,'--csv',out/'goal.csv')
                print('DONE')
                receive()
            if cmd.startswith('pick_'):
                color=cmd[5:]
                cmd='pick'
            if cmd in ('pick','ascend'):
                break
            drive.run(cmd)
            if drive.reason=='wall' or drive.reason=='stand':
                print('BLOCKED',drive.reason)
        node.destroy_publisher(drive.pub)
        chain.execute('run_me332_navigation','--destination','stairs','--timeout',450,
                      '--csv',out/'approach.csv')
        # Existing grasp and stair routines both expect the neutral arm.
        arm=chain.SampleGrasp()
        try:
            import numpy as np
            import sample_grasp as grasp
            expected=dict(zip(grasp.JOINTS,stairs.ARM_STOW))
            expected[grasp.arm.FINGER]=grasp.OPEN
            arm.prepare(expected)
            arm.last=np.array([arm.feedback[j] for j in grasp.JOINTS])
            arm.move_checked(np.zeros(4),grasp.OPEN)
        finally:
            arm.destroy_node()
        if cmd == 'pick':
            chain.align(stream,node,chain.PICK_X[color],-3.55)
            chain.execute('sample_grasp','--confirm-clear','--course-color',color)
            chain.check_ball(stream,color)
            if receive('ascend','place')=='place':
                place_here(stream)
                print('DONE')
                receive()
            chain.transport_arm(stream,color)
            chain.align(stream,node,-.745,-3.75,load=(color,))
        else:
            chain.align(stream,node,-.745,-3.75)
        return cmd == 'pick'
    finally:
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()


loaded = floor()
chain.physics_step(2)
cross = subprocess.run([sys.executable,'-u',__file__,str(out),color,'--cross'],
                       env=dict(os.environ,GESTURE_LOAD=color if loaded else ''))
if cross.returncode == 20:
    raise SystemExit
cross.check_returncode()
chain.physics_step(1)
if loaded:
    receive('place')
    rclpy.init()
    node=rclpy.create_node('gesture_unload')
    stream=chain.LivePose()
    try:
        chain.align(stream,node,-3.82,-3.76,tolerance=.035,load=(color,))
        chain.transport_arm(stream,color,reverse=True)
        place_here(stream)
    finally:
        stream.close()
        node.destroy_node()
        rclpy.try_shutdown()
print('DONE')
receive()
