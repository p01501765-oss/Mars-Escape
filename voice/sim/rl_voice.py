"""WSL Harmonic: run the existing B-arm mission, pausing between voice steps."""
import os
import csv
import math
import re
import select
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

root = Path(__file__).resolve().parents[2]
cache = Path.home()/'mars-b-test'
run = Path(tempfile.mkdtemp(prefix='voice-', dir=cache))
sys.path.insert(0, str(cache/'social/usr/lib/python3/dist-packages'))
os.environ.update(GZ_PARTITION=run.name, GZ_SIM_PHYSICS_ENGINE_PATH=str(cache/'plugins'),
                  GZ_RENDERING_PLUGIN_PATH=str(cache/'plugins'),
                  GZ_RENDERING_RESOURCE_PATH=str(cache/'rendering'),
                  LIBGL_ALWAYS_SOFTWARE='1', LP_NUM_THREADS='4', QT_QPA_PLATFORM='xcb',
                  GZ_IP=subprocess.check_output(['hostname','-I'],text=True).split()[0])
from gz.transport13 import Node
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.cameratrack_pb2 import CameraTrack

gui = sys.argv[1]=='true'
mode,color = sys.argv[2].split('_')
assert color in ('red','green','blue') and mode in ('pick','deliver')
print('Session',run,flush=True)
(run/'base.urdf').symlink_to(cache/'paired.urdf')
(run/'libMe332RL.so').symlink_to(cache/('libVoiceRL.so' if mode=='pick' else 'libMe332RL.so'))
tools = root/'tools/go2_rl'
subprocess.run([sys.executable,tools/'prepare.py',run,cache/'policy.pt','--course',
                '--stairs','--ball',color,'--mission'],check=True)
scene=ET.parse(run/'flat.sdf')
if mode=='pick':
    plugin=scene.find('.//plugin[@name="Go2Policy"]')
    ET.SubElement(plugin,'release_request').text=str(run/'release')
for model in scene.findall('world/model'):
    if model.get('name') in ('wall_simple','maze_walls'):
        for visual in model.findall('link/visual'):
            size=visual.find('geometry/box/size')
            if size is not None:
                size.text=' '.join(size.text.split()[:2]+['0.09'])
                visual.find('pose').text='0 0 0.045 0 0 0'
scene.write(run/'flat.sdf')
config=run/'course.config'
args=['gz','sim','-r']
if gui:
    text=re.sub('<camera_pose>.*?</camera_pose>',
                '<camera_pose>-1.17 -0.23 0.94 0 0.41 0.19</camera_pose>',config.read_text())
    config.write_text(re.sub('<plugin filename="(?:EntityTree|ComponentInspector)".*?</plugin>',
                             '',text,flags=re.S))
    args.extend(['--gui-config',str(config)])
else:
    args.append('-s')
server=subprocess.Popen([*args,str(run/'flat.sdf')],stdin=subprocess.DEVNULL,
                        start_new_session=True,stdout=(run/'sim.log').open('w'),stderr=subprocess.STDOUT)
node=Node()


def control(paused):
    ok,response=node.request('/world/default/control',WorldControl(pause=paused),WorldControl,Boolean,1000)
    return ok and response.data


def check(timeout=.025):
    if server.poll() is not None:
        raise RuntimeError('Gazebo closed')
    if select.select([sys.stdin],[],[],timeout)[0]:
        line=sys.stdin.buffer.raw.readline().strip()
        if line in (b'stop',b'quit',b''):
            raise SystemExit()
        return line.decode()


def audit_place(log,origin):
    with log.open() as f:
        data=list(csv.DictReader(f))
    opened=next(r for r in data if r['phase']=='16' and float(r['grip'])<.01)
    last=data[-50:]
    def xy(r):
        return float(r['bx']),float(r['by'])
    target=xy(data[0]) if origin else xy(opened)
    error=max(math.dist(xy(r),target) for r in last)
    drift=max(math.dist(xy(r),xy(last[0])) for r in last)
    print('LOCAL PLACE',color,'error',error,'drift',drift,flush=True)
    if not (error<.025 and drift<.005 and float(opened['gap'])<.015 and
            all(r['phase']=='17' and abs(float(r['bz'])-.015)<.003
                and float(r['gap'])>.4 and float(r['arm_error'])<.08 for r in last)):
        raise RuntimeError('Local placement check failed')


def mission():
    deadline=time.monotonic()+45
    camera=node.advertise('/gui/track',CameraTrack)
    while not control(False) or (gui and not camera.has_connections()):
        check(.1)
        if time.monotonic()>deadline:
            raise RuntimeError('Gazebo startup timeout')
    if gui:
        msg=CameraTrack(track_mode=CameraTrack.FOLLOW,follow_pgain=.2,track_pgain=.2)
        msg.follow_target.name=msg.track_target.name='mars_escape'
        msg.follow_offset.x,msg.follow_offset.y,msg.follow_offset.z=.23,-1.17,.58
        for _ in range(3):
            camera.publish(msg)
            check(.3)
    last=-1
    next_track=1.
    stage=0 if mode=='pick' else 3
    folded=None
    landed=None
    log=run/'trajectory.csv'
    while True:
        if last!=-1 and not control(False):
            raise RuntimeError('Resume failed')
        deadline=time.monotonic()+280
        while True:
            check()
            if time.monotonic()>deadline:
                raise RuntimeError('No progress')
            if not log.exists():
                continue
            with log.open('rb') as f:
                f.seek(max(0,log.stat().st_size-2048))
                rows=f.read().split(b'\n')
            if len(rows)<3 or not rows[-2][:1].isdigit():
                continue
            r=list(map(float,rows[-2].split(b',')))
            t,x,z,phase,gap,elapsed,failed=r[0],r[1],r[3],int(r[26]),r[45],r[46],r[48]
            # The GUI may subscribe before the scene has created its robot visual.
            if gui and next_track<=6 and t>=next_track:
                camera.publish(msg)
                next_track+=1.
            if phase!=last:
                print('PHASE',phase,flush=True)
                last=phase
            if failed or (t>2 and z<.12) or (phase==5 and t>51):
                raise RuntimeError('Mission failed, reset scene')
            if stage<3 and t>55:
                raise RuntimeError('Missed stage')
            if stage==4:
                if phase==17:
                    if folded is None:
                        folded=t
                    if t-folded>1.5:
                        break
                if t>65:
                    raise RuntimeError('Local placement timed out')
            # Do not freeze the GUI at the first, possibly transient touchdown.
            if stage==2 and phase==6:
                supported=all(abs(r[i]-.020)<.006 for i in (29,32,35,38))
                if not supported:
                    landed=None
                elif landed is None:
                    landed=t
                elif t-landed>=.4 and gap<.025:
                    break
            if ((stage==0 and phase==4 and elapsed>=13 and gap<.025 and r[41]>.4)
                or (stage==1 and phase==5 and x<=-2.32 and z>.52 and gap<.025)
                or (stage==3 and t>=97)):
                break
        if not control(True):
            raise RuntimeError('Pause failed')
        print('PAUSED',stage,t,x,z,gap,flush=True)
        if stage in (3,4):
            if stage==4:
                audit_place(log,origin)
            else:
                subprocess.run([Path.home()/'.cache/tactilerua-venv/bin/python',
                                tools/'audit_mission.py',log,color],check=True)
            print('DONE',flush=True)
            while True:
                check(.25)
        choices=(('ascend','place'),('descend',),('finish_delivery','place'))[stage]
        print('READY',*choices,flush=True)
        while (cmd:=check(.1)) not in choices:
            continue
        if cmd=='place':
            origin=stage==0
            (run/'release').touch()
            stage=4
        else:
            stage+=1


try:
    mission()
finally:
    if server.poll() is None:
        os.killpg(server.pid,signal.SIGINT)
        try:
            server.wait(8)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid,signal.SIGTERM)
