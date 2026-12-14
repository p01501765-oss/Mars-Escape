from pathlib import Path
import subprocess,sys,hashlib,zipfile
import xml.etree.ElementTree as ET

work=Path(sys.argv[1]).resolve()
weights=Path(sys.argv[2])
if hashlib.sha256(weights.read_bytes()).hexdigest() != '9f14cb95e74ac9e5e30954da0fc0c33eaa41e337852ebed19fcee869279ade0b':
    raise ValueError('Expected the pinned rl_sar Go2 robot_lab TorchScript archive')
# Read only the eight float32 buffers of the pinned, identity-normalized ELU actor.
with zipfile.ZipFile(weights) as z:
    (work/'actor.bin').write_bytes(b''.join(z.read(f'policy/data/{i}') for i in range(8)))
robot=ET.parse(work/'base.urdf').getroot()
for node in list(robot):
    if node.tag in ['ros2_control','gazebo','transmission']:
        robot.remove(node)
# All three fingers have separate torque loops in course mode. DART does
# not implement the URDF mimic constraint, so omit it in this copy only.
if '--course' in sys.argv:
    for joint in robot.findall('joint'):
        mimic=joint.find('mimic')
        if mimic is not None and mimic.get('joint')=='finger_joint_1':
            joint.remove(mimic)
ET.ElementTree(robot).write(work/'plain.urdf')
model=ET.fromstring(subprocess.check_output(['gz','sdf','-p',str(work/'plain.urdf')])).find('model')
base=model.find('link').get('name')
print('Base link:',base)
ET.SubElement(model,'pose').text='0 0 0.36 0 0 0'
plugin=ET.SubElement(model,'plugin',name='Go2Policy',filename=str(work/'libMe332RL.so'))
for key,val in dict(weights=work/'actor.bin',record=work/'trajectory.csv',base=base,manual=int('--manual' in sys.argv)).items():
    ET.SubElement(plugin,key).text=str(val)
scene=ET.fromstring("""<sdf version="1.10"><world name="go2_test">
<physics name="flat" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<light name="sun" type="directional"><pose>0 0 9 0 0 0</pose><direction>-.4 .3 -1</direction><diffuse>1 1 1 1</diffuse><cast_shadows>true</cast_shadows></light>
<model name="floor"><static>true</static><link name="floor">
<collision name="plane"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry></collision>
<visual name="plane"><geometry><plane><normal>0 0 1</normal><size>30 30</size></plane></geometry><material><ambient>.45 .5 .54 1</ambient></material></visual>
</link></model></world></sdf>""")
# Visual-only reference lines at 1 m intervals. The collision plane remains flat.
floor=scene.find('world/model/link')
for axis in range(2):
    for k in range(-5, 6):
        pos=f'{k} 0' if axis else f'0 {k}'
        size='.014 10' if axis else '10 .014'
        floor.append(ET.fromstring(f'''<visual name="grid_{axis}_{k}">
          <pose>{pos} .0005 0 0 0</pose>
          <geometry><box><size>{size} .001</size></box></geometry>
          <material><ambient>.18 .29 .32 1</ambient><diffuse>.2 .33 .34 1</diffuse></material></visual>'''))
if '--course' in sys.argv:
    scene=ET.parse(Path(__file__).resolve().parents[2]/'src/quadx/quadx_gazebo/world/me332_course.sdf').getroot()
    world=scene.find('world')
    # No rendering sensors are used by the proprioceptive actor.
    for node in world.findall('plugin'):
        if node.get('name')=='gz::sim::systems::Sensors':
            world.remove(node)
    model.find('pose').text='0 0 0.36 0 0 -1.57079632679'
    ET.SubElement(plugin,'course').text='1'
    if '--stairs' in sys.argv:
        ET.SubElement(plugin,'stairs').text='0.70'
    if '--ball' in sys.argv:
        color=sys.argv[sys.argv.index('--ball')+1]
        ET.SubElement(plugin,'ball').text=color
        (work/'ball.txt').write_text(color+'\n')
    camera='-1.7 -2.85 7.6 0 1.43 1.570796'
    if '--mission' in sys.argv:
        ET.SubElement(plugin,'mission').text='1'
        camera='-3 -4.15 13.5 0 1.485 1.570796'
    gui=(Path.home()/'.gz/sim/8/gui.config')
    if gui.exists():
        import re
        (work/'course.config').write_text(re.sub(r'<camera_pose>.*?</camera_pose>',
            f'<camera_pose>{camera}</camera_pose>',gui.read_text()))
scene.find('world').append(model)
ET.ElementTree(scene).write(work/'flat.sdf')
