#!/usr/bin/env python3
"""Build the ME332 bonus obstacle course: three 10 cm steps up and down."""

from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
tree = ET.parse(ROOT / 'world' / 'empty.sdf')
world = tree.getroot().find('world')


def model(name, x, y, z, shape, dimensions, color):
    body = ET.SubElement(world, 'model', name=name)
    ET.SubElement(body, 'static').text = 'true'
    ET.SubElement(body, 'pose').text = f'{x} {y} {z} 0 0 0'
    link = ET.SubElement(body, 'link', name='body')
    for kind in ('collision', 'visual'):
        part = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(part, 'geometry')
        object_shape = ET.SubElement(geometry, shape)
        ET.SubElement(object_shape, 'size' if shape == 'box' else 'radius').text = dimensions
        if kind == 'visual':
            material = ET.SubElement(part, 'material')
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color


# Each riser is exactly 0.10 m; each tread is 0.50 m deep, width 1.8 m.
# Box bottoms stay at z=0 so there are no unsupported gaps.
for index, (left, length, height) in enumerate([
    (0.0, .5, .1), (.5, .5, .2), (1.0, .5, .3),
    (1.5, 1.0, .3), (2.5, .5, .2), (3.0, .5, .1),
]):
    model(f'stair_tread_{index + 1}', left + length / 2, 0, height / 2,
          'box', f'{length} 1.8 {height}', '.37 .42 .50 1')

# Three distinguishable objects on the ground before ascent, outside the lane.
for color, x, y, rgba in [
    ('red', -1.7, -1.3, '1 .08 .08 1'),
    ('green', -1.4, -1.3, '.08 1 .08 1'),
    ('blue', -1.1, -1.3, '.08 .18 1 1'),
]:
    model(f'pre_stair_{color}_ball', x, y, .08, 'sphere', '.08', rgba)

ET.indent(tree)
destination = ROOT / 'world' / 'stair_course.sdf'
tree.write(destination, encoding='unicode', xml_declaration=True)
print(destination)
