"""Rebuild the cosmetic B fairings. Dimensions in mm, binary STL in metres."""
from collections import defaultdict
from math import sin, cos, tau, hypot
from pathlib import Path
import struct

OUT = Path(__file__).resolve().parents[1] / 'src/mars_arm_description/urdf/b'
parts = defaultdict(list)


def loft(part, rings):
    """Join CCW cross sections, viewed from the positive extrusion axis."""
    tris = parts[part]
    for a, b in zip(rings, rings[1:]):
        for i in range(len(a)):
            tris.extend([(a[i-1], a[i], b[i]), (a[i-1], b[i], b[i-1])])
    for ring in (rings[0][::-1], rings[-1]):
        for i in range(2, len(ring)):
            tris.append((ring[0], ring[i-1], ring[i]))


def disc(part, axis, center, radius, depth, bevel=0.5, count=40):
    rings = []
    for t, r in [(-depth/2, radius-bevel), (-depth/2+bevel, radius),
                 (depth/2-bevel, radius), (depth/2, radius-bevel)]:
        ring = []
        for i in range(count):
            v = [t, r*cos(tau*i/count), r*sin(tau*i/count)]
            ring.append(tuple(center[j] + v[(j-axis) % 3] for j in range(3)))
        rings.append(ring)
    loft(part, rings)


def shell(part, stations, cy=0, cz=0):
    rings = []
    for x, w, h, c in stations:
        yz = [(w, h-c), (w-c, h), (c-w, h), (-w, h-c),
              (-w, c-h), (c-w, -h), (w-c, -h), (w, c-h)]
        rings.append([(x, y+cy, z+cz) for y, z in yz])
    loft(part, rings)


def vents(part, start, width):
    for side in (-1, 1):
        for i in range(4):
            x = start + i*8
            # Slanted louvers on a recessed graphite insert.
            loft(part, [[(x+u, side*width+y, z) for z,u in
                         [(-7,0),(7,5),(7,9),(-7,4)]] for y in (-0.45,0.45)])


def hub(link, x, y, r, thickness):
    for s in (-1, 1):
        disc(link+'_graphite', 1, (x, s*y, 0), r, thickness, 1)
        edge = y+thickness/2
        disc(link+'_orange', 1, (x, s*(edge+0.8), 0), r-1.5, 2.4, 0.7)
        disc(link+'_graphite', 1, (x, s*(edge+2), 0), r-5, 2, 0.6)
        for i in range(3):
            angle = tau*i/3
            disc(link+'_black', 1, (x+(r-9)*cos(angle), s*(edge+3), (r-9)*sin(angle)),
                 1.6, 0.8, 0.15, 8)


def build():
    shell('base_graphite', [(-60,39,3,2),(-57,42,5,3),(57,42,5,3),(60,39,3,2)], cz=5)
    disc('base_graphite',2,(0,0,17),43,14,2)
    disc('base_white',2,(0,0,34),34,22,2)
    for x in (-50,50):
        for y in (-32,32):
            disc('base_black',2,(x,y,11),4,3,0.6,8)
    disc('turret_white',2,(0,0,17.5),40,35,4)
    disc('turret_graphite',2,(0,0,4),40.3,4)
    shell('pedestal_white',[(-24,15,25,5),(-17,22,32,7),(17,22,32,7),(24,15,25,5)],cz=57)
    disc('turret_graphite',1,(0,0,95),34,54,2)

    # Each clevis stays open over the moving central motor.
    hub('shoulder',0,37,30,10)
    hub('upper',220,28,28,10)
    for s in (-1,1):
        side = 'left' if s > 0 else 'right'
        shell('shoulder_'+side+'_white',[(10,5,20,3),(41,5,24,3),(61,5,20,3)],s*37)
        shell('elbow_'+side+'_white',[(159,5,17,3),(186,5,21,3),(211,5,18,3)],s*28)
        shell('wrist_'+side+'_white',[(174,6,15,3),(195,6,17,3),(214,6,13,3)],s*23)
    shell('upper_white',[(42,41,21,6),(55,42,24,8),(82,27,22,6),
                         (151,27,22,6),(170,33,21,6),(180,33,19,5)])
    vents('upper_graphite',98,27)
    disc('fore_graphite',1,(0,0,0),25,32,2)
    shell('fore_white',[(12,15,15,4),(39,18,20,5),(74,20,19,5),
                        (155,20,18,5),(178,29,18,5),(188,29,16,4)])
    vents('intake_graphite',96,20)
    hub('fore',220,23,22,10)
    disc('wrist_graphite',1,(0,0,0),20,26,2)
    shell('wrist_white',[(10,12,12,4),(28,16,17,5),(59,16,16,6),(76,14,14,5)])
    disc('wrist_orange',0,(73,0,0),18,11,1)
    disc('wrist_graphite',0,(79,0,0),17,2)
    disc('palm_graphite',0,(8,0,0),32,16,3)
    disc('palm_black',0,(20,0,0),16,8)
    disc('finger_black',0,(26.5,0,0),6,53)
    disc('finger_black',0,(62,0,0),4,26)
    # Root trim on the outside only. Leave the contact pad exposed.
    shell('finger_orange',[(1,4,2,1),(5,6,3,1),(24,5,3,1),(29,4,2,1)],cz=4)
    disc('finger_black',2,(8,0,7),2.4,1.2,0.25,10)


def write_stl(path, tris):
    with path.open('wb') as f:
        f.write(struct.pack('<80sI', b'Mars Escape B', len(tris)))
        for a,b,c in tris:
            u,v,w = [x-y for x,y in zip(b,a)]
            x,y,z = [i-j for i,j in zip(c,a)]
            n = (v*z-w*y,w*x-u*z,u*y-v*x)
            f.write(struct.pack('<12fH', *(i/hypot(*n) for i in n),
                                *(i/1000 for i in a+b+c), 0))


if __name__ == '__main__':
    OUT.mkdir(exist_ok=True)
    build()
    for key, triangles in parts.items():
        write_stl(OUT/(key+'.stl'), triangles)
