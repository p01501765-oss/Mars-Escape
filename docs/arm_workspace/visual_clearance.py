#!/usr/bin/env python3
"""Check a stationary Go2 grasp path against its rendered link meshes."""

import argparse
import csv
import json
from pathlib import Path
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull

from analyze import ARM, Model, compose, origin, vec


def dae_vertices(path):
    """Read the metre-scale single-instance COLLADA meshes shipped with Go2."""
    model = ET.parse(path).getroot()
    if (model.findtext('.//{*}up_axis') != 'Z_UP'
            or float(model.find('.//{*}asset/{*}unit').get('meter')) != 1):
        raise ValueError(f'Unexpected COLLADA scale or axes: {path}')
    node, = model.findall('.//{*}visual_scene/{*}node')
    matrix = np.fromstring(node.findtext('{*}matrix'), sep=' ').reshape(4, 4)
    mesh_id = node.find('{*}instance_geometry').get('url')[1:]
    mesh = model.find(f".//{{*}}geometry[@id='{mesh_id}']/{{*}}mesh")
    points_id = mesh.find("{*}vertices/{*}input[@semantic='POSITION']").get('source')[1:]
    xyz = np.fromstring(mesh.findtext(f"{{*}}source[@id='{points_id}']/{{*}}float_array"), sep=' ').reshape(-1, 3)
    return xyz @ matrix[:3, :3].T + matrix[:3, 3]


class VisualClearance:
    def __init__(self, model, urdf):
        self.model = model
        upright = model.fk(np.zeros((1, 4)), 0)
        self.meshes = []
        self.primitive_names = [
            entry.get('name', '') for link in ET.parse(urdf).findall('link')
            for entry in link.findall('collision')
        ]
        mesh_cache = {}
        for link in ET.parse(urdf).findall('link'):
            name = link.get('name')
            if name in model.arm_links:
                continue
            for visual in link.findall('visual'):
                mesh = visual.find('geometry/mesh')
                if mesh is None:
                    continue
                uri = urlparse(mesh.get('filename'))
                path = Path(unquote(uri.path))
                if path not in mesh_cache:
                    mesh_cache[path] = dae_vertices(path)
                t, r = compose(*upright[name], *origin(visual.find('origin')))
                scale = vec(mesh, 'scale', '1 1 1')
                vertices = (mesh_cache[path] * scale) @ r[0].T + t[0]
                hull = ConvexHull(vertices)
                self.meshes.append((name, vertices, vertices[hull.vertices], hull.equations))

    def blockers(self, q, fingers=0.0, margin=.010):
        """Flag uncertain separations with convex hulls of Go2's visual meshes."""
        boxes = self.model.boxes(self.model.fk(q, fingers))
        blocked = np.zeros(len(q), dtype=bool)
        for g, (centre, rotation, half, extent, _) in zip(self.model.geometry, boxes):
            if g[0] not in self.model.arm_links or g[0] == 'mars_arm_base_link':
                continue
            for _, _, hull, planes in self.meshes:
                mask = ~blocked & np.all(centre + extent + margin >= hull.min(0), axis=1)
                mask &= np.all(centre - extent - margin <= hull.max(0), axis=1)
                if not mask.any():
                    continue
                axes = planes[:, :3]
                projection = centre[mask] @ axes.T + planes[:, 3]
                reach = abs(np.einsum('fi,nij->nfj', axes, rotation[mask])) @ half
                possible = np.all(projection <= reach + margin, axis=1)
                indices = np.flatnonzero(mask)[possible]
                if not len(indices):
                    continue
                # A Go2 hull must also overlap the arm box along its three axes.
                hull_local = np.einsum('nvi,nij->nvj', hull[None] - centre[indices, None], rotation[indices])
                blocked[indices] = np.all((hull_local.min(1) <= half + margin)
                                          & (hull_local.max(1) >= -half - margin), axis=1)
        return blocked

    def intersections(self, q):
        """Identify Go2 mesh vertices inside actual arm primitives at one posture."""
        visual_hits = []
        boxes = self.model.boxes(self.model.fk(q[None], 0))
        for g, name, (centre, rotation, half, extent, _) in zip(self.model.geometry, self.primitive_names, boxes):
            if g[0] not in self.model.arm_links or g[0] == 'mars_arm_base_link':
                continue
            for link, vertices, _, _ in self.meshes:
                delta = vertices - centre[0]
                nearby = delta[np.all(abs(delta) <= extent[0], axis=1)] @ rotation[0]
                if g[4] == 'box':
                    inside = np.all(abs(nearby) < half, axis=1)
                else:
                    inside = (np.linalg.norm(nearby[:, :2], axis=1) < half[0]) & (abs(nearby[:, 2]) < half[2])
                if inside.any():
                    visual_hits.append((link, g[0], name, int(inside.sum())))
        return visual_hits


def vertical_path(target, height=.08):
    """Keep the pad XY and gripper inclination fixed during the approach."""
    yaw, shoulder, elbow, wrist = target
    pitch = shoulder + elbow + wrist
    length = .22
    horizontal = length * (np.cos(shoulder) + np.cos(shoulder + elbow))
    down = length * (np.sin(shoulder) + np.sin(shoulder + elbow)) - np.linspace(0, height, 41)
    cos_elbow = (horizontal**2 + down**2 - 2*length**2) / (2*length**2)
    if np.max(abs(cos_elbow)) > 1:
        return None
    elbow = np.arccos(cos_elbow)
    shoulder = np.arctan2(down, horizontal) - elbow/2
    return np.column_stack((np.full_like(elbow, yaw), shoulder, elbow, pitch - shoulder - elbow))


def assess(urdf, data):
    model = Model(urdf, json.loads((data/'standing_pose.json').read_text()))
    visual = VisualClearance(model, urdf)
    findings = json.loads((data/'summary.json').read_text())
    old = np.array(findings['recommended_examples']['left']['joint_rad'])
    print('Old candidate mesh intersections:', visual.intersections(old), flush=True)
    with (data/'ground_candidates.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    poses = np.array([[float(row[name]) for name in ARM] for row in rows])
    end_clear = ~visual.blockers(poses)
    indices = np.flatnonzero(end_clear)
    print(f'10 mm mesh screen: {len(indices)}/{len(poses)} final poses', flush=True)
    points = np.array([[float(row[key]) for key in ('pad_x_m','pad_y_m','pad_z_m')] for row in rows])
    rank = sorted(indices, key=lambda i: (
        points[i, 1] < .18, abs(np.pi/2 - poses[i, 1:].sum()), abs(points[i, 2]-.042)
    ))
    solution = None
    lo, hi = model.limits.T
    for i in rank:
        lift = vertical_path(poses[i])
        if lift is None or np.any((lift < lo) | (lift > hi)):
            continue
        turned = np.array([poses[i, 0], 0, 0, 0])
        # Turn with the arm high, then move to a hover over the sample.
        approach = np.vstack((np.linspace(np.zeros(4), turned, 85), np.linspace(turned, lift[-1], 140)))
        opened = np.vstack((approach, lift))
        states = [(opened, 0.0), (lift, .15)]
        states.extend((lift[:1], finger) for finger in (.03, .06, .09, .12))
        for path, finger in states:
            _, _, floor, body, arm = model.evaluate(path, finger)
            if (floor < .005).any() or body.any() or arm.any() or visual.blockers(path, finger).any():
                break
        else:
            solution = {'pad': points[i].tolist(), 'approach': approach.tolist(),
                        'lift': lift.tolist(), 'target_rad': poses[i].tolist()}
            print('Revised candidate:', points[i], poses[i], flush=True)
            break
    return solution


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = assess(args.urdf, Path(__file__).parent)
    if result is None:
        raise SystemExit('No screened path found')
    args.output.write_text(json.dumps(result, indent=2) + '\n')
