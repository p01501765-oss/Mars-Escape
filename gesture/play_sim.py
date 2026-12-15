"""Dedicated flat Gazebo play session. Use the existing Go2 manual velocity input."""
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from gz.transport13 import Node
from gz.msgs10.twist_pb2 import Twist

ROOT = Path(__file__).resolve().parents[1]
CACHE = Path(os.environ.get('MARS_PLAY_CACHE', Path.home()/'mars-b-test'))
RUN = Path(tempfile.mkdtemp(prefix='play-', dir=CACHE))


def prepare():
    (RUN/'base.urdf').symlink_to(CACHE/'paired.urdf')
    (RUN/'libMe332RL.so').symlink_to(CACHE/'libMe332RL.so')
    subprocess.run([sys.executable, ROOT/'tools/go2_rl/prepare.py', RUN,
                    CACHE/'policy.pt', '--course', '--manual'], check=True)
    f = RUN/'flat.sdf'
    scene = ET.parse(f)
    world = scene.find('world')
    # Only the floor and robot remain in this temporary sandbox.
    for m in world.findall('model'):
        if m.get('name') not in ('ground_plane','mars_escape'):
            world.remove(m)
    robot = world.find("model[@name='mars_escape']")
    robot.find('pose').text = '0 0 0.36 0 0 0'
    for mesh in robot.findall('.//mesh/uri'):
        if mesh.text.startswith('file://') and not Path(mesh.text[7:]).is_file():
            raise FileNotFoundError(mesh.text)
    scene.write(f)
    gui = RUN/'course.config'
    text = re.sub('<camera_pose>.*?</camera_pose>',
                  '<camera_pose>0.85 -1.35 0.87 0 0.30 2.086</camera_pose>',gui.read_text())
    gui.write_text(re.sub('<plugin filename="(?:EntityTree|ComponentInspector)".*?</plugin>',
                          '',text,flags=re.S))


def velocity(action, t):
    # Smooth oscillations complete whole cycles and finish at zero.
    if action == 'wiggle' and t < 2.8:
        return 0., .96*math.sin(4*math.pi*t/2.8)
    if action == 'dance' and t < 4.4:
        beat = 4*math.pi*t/4.4
        return .28*math.sin(beat), .72*math.sin(2*beat)
    if action == 'spin' and t < 7:
        return 0., (2*math.pi/6.6)*min(1.,t/.4,(7-t)/.4)
    return 0., 0.


def main():
    prepare()
    print('Session', RUN, flush=True)
    args = ['gz','sim','-r']
    if '--test' in sys.argv:
        args.append('-s')
    else:
        args.extend(['--gui-config',str(RUN/'course.config')])
    server = subprocess.Popen([*args, str(RUN/'flat.sdf')], stdin=subprocess.DEVNULL,
                              stdout=(RUN/'gazebo.log').open('w'), stderr=subprocess.STDOUT,
                              start_new_session=True)
    node = Node()
    pub = node.advertise('/go2_rl/cmd_vel', Twist)
    trajectory = RUN/'trajectory.csv'

    def clock():
        deadline = time.monotonic()+6
        while server.poll() is None and time.monotonic()<deadline:
            if trajectory.exists():
                with trajectory.open('rb') as f:
                    f.seek(max(0,trajectory.stat().st_size-2048))
                    lines = f.read().split(b'\n')
                if len(lines)>2 and lines[-2][:1].isdigit():
                    row = list(map(float,lines[-2].split(b',')))
                    if not all(map(math.isfinite,row)) or row[3]<.18 or max(map(abs,row[4:6]))>.7:
                        raise RuntimeError('Unstable pose')
                    return row
            time.sleep(.03)
        raise RuntimeError('No Gazebo state')

    def send(y=0., turn=0., x=0.):
        msg=Twist()
        msg.linear.x=x
        msg.linear.y=y
        msg.angular.z=turn
        pub.publish(msg)

    try:
        deadline=time.monotonic()+35
        while not pub.has_connections() or clock()[0]<2:
            if server.poll() is not None or time.monotonic()>deadline:
                raise RuntimeError('Gazebo startup failed')
            time.sleep(.1)
        actions={'wiggle':2.8,'dance':4.4,'spin':7.}
        import select
        import itertools
        # Correct slow drift of the walking policy between tricks.
        def center(row):
            _,x,y,_,_,_,yaw=row[:7]
            c,s=math.cos(yaw),math.sin(yaw)
            def trim(v):
                return max(-.22,min(.22,-1.9*v)) if abs(v)>.028 else 0.
            send(trim(-s*x+c*y),trim(math.remainder(yaw,2*math.pi)),trim(c*x+s*y))

        for step in itertools.count():
            print('READY',*actions,flush=True)
            if '--test' in sys.argv:
                if step==len(actions):
                    break
                action=list(actions)[step]
            else:
                while not select.select([sys.stdin],[],[],.075)[0]:
                    center(clock())
                action=sys.stdin.readline().strip()
                if not action or action=='quit':
                    break
            if action not in actions:
                continue
            start=clock()
            print('BUSY',action,start[0],flush=True)
            deadline=time.monotonic()+35
            while True:
                row=clock()
                t=row[0]-start[0]
                if t>=actions[action]+.85:
                    break
                if time.monotonic()>deadline:
                    raise RuntimeError('Simulation paused or too slow')
                if '--test' not in sys.argv and select.select([sys.stdin],[],[],0)[0]:
                    if sys.stdin.readline().strip() in ('','quit'):
                        return
                if t>=actions[action]:
                    center(row)
                else:
                    send(*velocity(action,t))
                time.sleep(.02)
            send()
            print('FINISH',action,row[0],flush=True)
    finally:
        send()
        if server.poll() is None:
            os.killpg(server.pid,signal.SIGINT)
            try:
                server.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid,signal.SIGTERM)
                server.wait(timeout=5)


if __name__=='__main__':
    main()
