"""Compare two expanded robot URDFs and validate the B shell's installed assets."""
import argparse
from pathlib import Path
import struct
import xml.etree.ElementTree as ET


def signature(filename, check_assets=False):
    root = ET.parse(filename).getroot()
    meshes = set()
    for link in root.findall('link'):
        visuals = link.findall('visual')
        # Preserve per-link visual counts to avoid unnecessary entity ordering changes.
        link.set('visual_count', str(len(visuals)))
        for visual in visuals:
            mesh = visual.find('geometry/mesh')
            if check_assets and mesh is not None:
                uri = mesh.get('filename')
                if '/mars_arm_description/urdf/b/' in uri:
                    path = Path(uri.removeprefix('file://'))
                    data = path.read_bytes()
                    count, = struct.unpack_from('<I', data, 80)
                    if not count or len(data) != 84 + 50 * count:
                        raise ValueError(f'Invalid STL: {path}')
                    if visual.find('material/color') is None:
                        raise ValueError(f'Missing inline color: {path}')
                    meshes.add(path)
            link.remove(visual)
    for material in root.findall('material'):
        root.remove(material)
    if check_assets and len(meshes) != 31:
        raise ValueError(f'Expected 31 unique shell meshes, got {len(meshes)}')
    return ET.canonicalize(ET.tostring(root), strip_text=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('original')
    parser.add_argument('candidate')
    args = parser.parse_args()
    if signature(args.original) != signature(args.candidate, True):
        raise SystemExit('FAIL: nonvisual URDF or visual counts changed')
    print('PASS: nonvisual URDF and visual counts identical, 31 shell meshes present')
