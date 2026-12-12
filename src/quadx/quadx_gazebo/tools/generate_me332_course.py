#!/usr/bin/env python3
"""Build the Harmonic course and its planar Nav2 map from the supplied SDF."""
import argparse
import math
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
ENTRY_X, CENTER_Y = -1.35, -3.76
EDGES = (0., .32, .64, 1.46, 1.78, 2.10)
LEVELS = (.10, .20, .30, .20, .10)
WIDTH = .85


def box(parent, name, x, y, width, depth, height):
    model = ET.SubElement(parent, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x:.3f} {y:.3f} {height/2:.3f} 0 0 0'
    link = ET.SubElement(model, 'link', name='body')
    for element in ('collision', 'visual'):
        part = ET.SubElement(link, element, name=element)
        shape = ET.SubElement(ET.SubElement(part, 'geometry'), 'box')
        ET.SubElement(shape, 'size').text = f'{width:.3f} {depth:.3f} {height:.3f}'
        if element == 'visual':
            mat = ET.SubElement(part, 'material')
            ET.SubElement(mat, 'ambient').text = '.36 .54 .67 1'
            ET.SubElement(mat, 'diffuse').text = '.36 .54 .67 1'


def add_stairs(world, obstacles):
    for index, (a, b, z) in enumerate(zip(EDGES, EDGES[1:], LEVELS), 1):
        x = ENTRY_X - (a + b)/2
        if any(abs(x-u) < ((b-a)+p)/2 and abs(CENTER_Y-v) < (WIDTH+q)/2
               for u, v, p, q in obstacles):
            raise ValueError(f'Stair tread {index} overlaps a collision object')
        box(world, f'me332_stair_{index}', x, CENTER_Y, b-a, WIDTH, z)
    for name, x, rgba in [('red', -1.20, '1 .05 .05 1'),
                          ('green', -1.07, '.05 1 .05 1'),
                          ('blue', -.94, '.08 .25 1 1')]:
        model = ET.SubElement(world, 'model', name=f'me332_stair_marker_{name}')
        # The finger mounts are on a 24 mm radius. The official 90 mm
        # diameter sample cannot fit this arm's three-finger tool.
        ET.SubElement(model, 'pose').text = f'{x} -3.36 .015 0 0 0'
        link = ET.SubElement(model, 'link', name='marker')
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = '.02'
        inertia = ET.SubElement(inertial, 'inertia')
        for axis in ('ixx', 'iyy', 'izz'):
            ET.SubElement(inertia, axis).text = '1.8e-6'
        visual = ET.SubElement(link, 'visual', name='marker')
        sphere = ET.SubElement(ET.SubElement(visual, 'geometry'), 'sphere')
        ET.SubElement(sphere, 'radius').text = '.015'
        material = ET.SubElement(visual, 'material')
        ET.SubElement(material, 'ambient').text = rgba
        ET.SubElement(material, 'diffuse').text = rgba
        collision = ET.SubElement(link, 'collision', name='marker')
        shape = ET.SubElement(ET.SubElement(collision, 'geometry'), 'sphere')
        ET.SubElement(shape, 'radius').text = '.015'
        friction = ET.SubElement(ET.SubElement(ET.SubElement(collision, 'surface'), 'friction'), 'ode')
        ET.SubElement(friction, 'mu').text = '1.0'
        ET.SubElement(friction, 'mu2').text = '1.0'
        obstacles.append((x, -3.36, .03, .03))

    # The planar planner treats the stairs as occupied. Crossing them uses the
    # separate leg controller; this avoids routing an ordinary gait over a riser.
    obstacles.append((ENTRY_X - EDGES[-1]/2, CENTER_Y, EDGES[-1], WIDTH))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--basic', action='store_true', help='Preserve the maze without stairs')
    args = parser.parse_args()
    stem = 'me332_basic' if args.basic else 'me332_course'
    tree = ET.parse(args.source)
    world = tree.find("world[@name='default']")
    empty = ET.parse(ROOT / 'world/empty.sdf')
    for plugin in empty.findall('world/plugin'):
        if not any(p.get('name') == plugin.get('name') for p in world.findall('plugin')):
            world.insert(0, plugin)

    obstacles = []
    for name in ('wall_simple', 'maze_walls'):
        for link in world.findall(f"model[@name='{name}']/link"):
            x, y, *_ = map(float, link.findtext('pose').split())
            width, depth, _ = map(float, link.findtext('collision/geometry/box/size').split())
            obstacles.append((x, y, width, depth))
    if not args.basic:
        add_stairs(world, obstacles)
    for model in world.findall('model'):
        if model.get('name', '').startswith('target_'):
            x, y, *_ = map(float, model.findtext('pose').split())
            obstacles.append((x, y, .09, .09))
    ET.indent(tree)
    tree.write(ROOT / f'world/{stem}.sdf', encoding='utf-8', xml_declaration=True)

    origin, resolution, count = -8., .025, 400
    pixels = bytearray([254]) * (count * count)
    for x, y, width, depth in obstacles:
        left = max(0, math.floor((x-width/2-origin)/resolution))
        right = min(count-1, math.floor((x+width/2-origin)/resolution))
        bottom = max(0, math.floor((y-depth/2-origin)/resolution))
        top = min(count-1, math.floor((y+depth/2-origin)/resolution))
        for row in range(bottom, top+1):
            i = (count-1-row)*count + left
            pixels[i:i+right-left+1] = bytes(right-left+1)
    (ROOT / f'maps/{stem}.pgm').write_bytes(f'P5\n{count} {count}\n255\n'.encode() + pixels)
    (ROOT / f'maps/{stem}.yaml').write_text(
        f'image: {stem}.pgm\nmode: trinary\nresolution: 0.025\n'
        'origin: [-8.0, -8.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n',
        encoding='utf-8')


if __name__ == '__main__':
    main()
