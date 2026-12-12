#!/usr/bin/env python3
"""Generate matching 4x4 Gazebo maze and Nav2 occupancy map."""

from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'world' / 'mission_maze.sdf'
MAP = ROOT / 'maps' / 'mission_maze.pgm'
YAML = ROOT / 'maps' / 'mission_maze.yaml'
CELL = 1.2
HALF = CELL / 2
THICK = .10
GAP = .86
RES = .025
ORIGIN = (-4.2, -.6)
SIZE = (192, 192)
ROUTE = [(-3, 0), (-3, 1), (-2, 1), (-2, 2), (-1, 2),
         (-1, 1), (-1, 0), (0, 0)]
OPEN = {frozenset((a, b)) for a, b in zip(ROUTE, ROUTE[1:])}
walls = []


def wall(x, y, sx, sy):
    walls.append((x, y, sx, sy))


# Boundary, then interior cell dividers with explicit door openings.
for y in range(4):
    cy = y * CELL
    wall(-3 * CELL - HALF, cy, THICK, CELL)
    wall(HALF, cy, THICK, CELL)
for x in range(-3, 1):
    cx = x * CELL
    wall(cx, -HALF, CELL, THICK)
    wall(cx, 3 * CELL + HALF, CELL, THICK)
for x in range(-3, 0):
    for y in range(4):
        edge = frozenset(((x, y), (x + 1, y)))
        wx, wy = x * CELL + HALF, y * CELL
        if edge in OPEN:
            segment = (CELL - GAP) / 2
            for sign in (-1, 1):
                wall(wx, wy + sign * (GAP + segment) / 2, THICK, segment)
        else:
            wall(wx, wy, THICK, CELL)
for x in range(-3, 1):
    for y in range(3):
        edge = frozenset(((x, y), (x, y + 1)))
        wx, wy = x * CELL, y * CELL + HALF
        if edge in OPEN:
            segment = (CELL - GAP) / 2
            for sign in (-1, 1):
                wall(wx + sign * (GAP + segment) / 2, wy, segment, THICK)
        else:
            wall(wx, wy, CELL, THICK)

tree = ET.parse(ROOT / 'world' / 'empty.sdf')
world = tree.getroot().find('world')
for i, (x, y, sx, sy) in enumerate(walls):
    model = ET.SubElement(world, 'model', name=f'maze_wall_{i:02d}')
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x} {y} 0.3 0 0 0'
    link = ET.SubElement(model, 'link', name='wall')
    for kind in ('collision', 'visual'):
        part = ET.SubElement(link, kind, name=kind)
        ET.SubElement(ET.SubElement(part, 'geometry'), 'box').append(
            ET.Element('size'))
        part.find('geometry/box/size').text = f'{sx} {sy} 0.6'
        if kind == 'visual':
            material = ET.SubElement(part, 'material')
            ET.SubElement(material, 'ambient').text = '.22 .32 .48 1'
            ET.SubElement(material, 'diffuse').text = '.25 .38 .57 1'
ET.indent(tree)
tree.write(WORLD, encoding='unicode', xml_declaration=True)

width, height = SIZE
pixels = bytearray([254]) * (width * height)
for row in range(height):
    y = ORIGIN[1] + (height - row - .5) * RES
    for col in range(width):
        x = ORIGIN[0] + (col + .5) * RES
        if any(abs(x - wx) <= sx / 2 and abs(y - wy) <= sy / 2
               for wx, wy, sx, sy in walls):
            pixels[row * width + col] = 0
MAP.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels)
YAML.write_text(f'image: {MAP.name}\nmode: trinary\nresolution: {RES}\n'
                f'origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
print(f'{len(walls)} walls; route: {ROUTE}')
