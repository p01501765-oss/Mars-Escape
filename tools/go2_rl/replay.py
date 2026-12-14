"""Create an offline top-down playback of measured Gazebo telemetry."""
import csv, json, sys
from pathlib import Path
import xml.etree.ElementTree as ET

world=ET.parse(Path(__file__).resolve().parents[2]/'src/quadx/quadx_gazebo/world/me332_course.sdf')
boxes=[]
def vec(s):
    return list(map(float,(s or '0 0 0').split()))
for m in world.findall('world/model'):
    for l in m.findall('link'):
        size=l.findtext('collision/geometry/box/size')
        if size and (m.get('name') in ('maze_walls','wall_simple') or m.get('name').startswith('me332_stair_')):
            a,b,c=(vec(e.findtext('pose')) for e in (m,l,l.find('collision')))
            boxes.append([a[0]+b[0]+c[0],a[1]+b[1]+c[1],*vec(size)])
data=[]
for i,r in enumerate(csv.DictReader(open(sys.argv[1]))):
    if i%2: continue
    data.append([round(float(r[k]),4) for k in 't x y z yaw phase bx by bz padx pady padz grip rf_x rf_y lf_x lf_y rh_x rh_y lh_x lh_y'.split()])
page=Path(__file__).with_name('replay.html').read_text()
Path(sys.argv[3]).write_text(page.replace('/*DATA*/',json.dumps(data)).replace('/*BOXES*/',json.dumps(boxes)).replace('COLOR_NAME',sys.argv[2]))
