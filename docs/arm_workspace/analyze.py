#!/usr/bin/env python3
"""Sample V4.1 workspace from an expanded URDF and a measured standing pose."""

import argparse
import csv
import itertools
import json
from pathlib import Path
from xml.etree import ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import brentq
from scipy.spatial.transform import Rotation
from scipy.stats import qmc

ARM = ('base_joint', 'shoulder_joint', 'elbow_joint', 'wrist_joint')
FINGERS = tuple(f'finger_joint_{i}' for i in range(1, 4))
ARM_ROOT = 'mars_arm_base_link'
MARGIN = 0.005  # m
DOWN_MIN = np.cos(np.deg2rad(30))


def vec(element, key, default='0 0 0'):
    return np.fromstring(element.get(key, default) if element is not None else default, sep=' ')


def origin(element):
    return vec(element, 'xyz'), Rotation.from_euler('xyz', vec(element, 'rpy')).as_matrix()


def dot(a, b):
    return np.einsum('...i,...i->...', a, b)


def compose(t, r, offset, rotation):
    return t + np.einsum('...ij,j->...i', r, offset), r @ rotation


class Model:
    def __init__(self, path, stance):
        root = ET.parse(path).getroot()
        self.joints = root.findall('joint')
        self.links = root.findall('link')
        self.stance = stance
        limits = [root.find(f"joint[@name='{name}']/limit") for name in ARM]
        self.limits = np.array([(float(el.get('lower')), float(el.get('upper'))) for el in limits])
        self.arm_links = {ARM_ROOT}
        self.pairs = {frozenset((j.find('parent').get('link'), j.find('child').get('link')))
                      for j in self.joints}
        for joint in self.joints:
            if joint.find('parent').get('link') in self.arm_links:
                self.arm_links.add(joint.find('child').get('link'))
        self.geometry = []
        self.pad = None
        for link in self.links:
            name = link.get('name')
            for collision in link.findall('collision'):
                shape, = collision.find('geometry')
                if shape.tag == 'box':
                    half = vec(shape, 'size') / 2
                elif shape.tag == 'cylinder':
                    rad = float(shape.get('radius'))
                    half = np.array([rad, rad, float(shape.get('length')) / 2])
                elif shape.tag == 'sphere':
                    half = np.full(3, float(shape.get('radius')))
                else:
                    raise ValueError(f'Unsupported collision primitive {shape.tag}')
                offset, rotation = origin(collision.find('origin'))
                self.geometry.append((name, offset, rotation, half, shape.tag))
                if name == 'finger_link_1' and collision.get('name') == 'finger_pad':
                    self.pad = offset[0]
        if self.pad is None:
            raise ValueError('V4.1 pad collision not found')
        transforms = self.fk(np.zeros((1, 4)), 0.0)
        self.pad_offset = (transforms['finger_link_1'][0][0, 0]
                           - transforms['gripper_base'][0][0, 0] + self.pad)
        neutral = self.boxes(transforms)
        self.checks = []
        for i, j in itertools.combinations(range(len(self.geometry)), 2):
            a, b = self.geometry[i][0], self.geometry[j][0]
            if a == b or (a not in self.arm_links and b not in self.arm_links):
                continue
            # Only exclude intended, already touching neighboring primitive pairs,
            # plus the rigid wrist/gripper seam and the stationary mounting assembly.
            if {a, b} == {'wrist_link', 'gripper_base'}:
                continue
            if ARM_ROOT in (a, b) and (a not in self.arm_links or b not in self.arm_links):
                continue
            if frozenset((a, b)) in self.pairs and self.overlap(neutral[i], neutral[j], 1e-6)[0]:
                continue
            robot = a not in self.arm_links or b not in self.arm_links
            pair = frozenset((a, b))
            pair_margin = .001 if pair in self.pairs else MARGIN
            if 'gripper_base' in pair and any(link.startswith('finger_link_') for link in pair):
                pair_margin = 0.0  # Check overlap at finger hinges without a stand-off.
            self.checks.append((i, j, robot, pair_margin))

    def fk(self, q, finger):
        size = len(q)
        moving = dict(zip(ARM, q.T))
        moving.update(dict.fromkeys(FINGERS, finger))
        result = {'base_link': (
            np.broadcast_to([0, 0, self.stance['base_height_m']], (size, 3)),
            np.broadcast_to(np.eye(3), (size, 3, 3)),
        )}
        pending = self.joints.copy()
        while pending:
            for joint in tuple(pending):
                parent = joint.find('parent').get('link')
                if parent not in result:
                    continue
                pending.remove(joint)
                t, r = compose(*result[parent], *origin(joint.find('origin')))
                name = joint.get('name')
                angle = moving.get(name, self.stance['leg_joints_rad'].get(name))
                if angle is not None:
                    axis = vec(joint.find('axis'), 'xyz')
                    r = r @ Rotation.from_rotvec(np.asarray(angle)[..., None] * axis).as_matrix()
                result[joint.find('child').get('link')] = t, r
            if not any(j.find('parent').get('link') in result for j in pending) and pending:
                raise ValueError('URDF is not connected to base_link')
        return result

    def boxes(self, transforms):
        boxes = []
        for name, offset, rotation, half, kind in self.geometry:
            t, r = compose(*transforms[name], offset, rotation)
            extents = np.abs(r) @ half
            if kind == 'cylinder':
                z_radius = half[0] * np.linalg.norm(r[:, 2, :2], axis=1) + half[2] * abs(r[:, 2, 2])
            elif kind == 'sphere':
                z_radius = half[0]
            else:
                z_radius = extents[:, 2]
            boxes.append((t, r, half, extents, t[:, 2] - z_radius))
        return boxes

    @staticmethod
    def overlap(a, b, margin):
        at, ar, ah, ae, _ = a
        bt, br, bh, be, _ = b
        delta = bt - at
        mask = np.all(abs(delta) <= ae + be + margin, axis=1)
        if not mask.any():
            return mask
        delta, ar, br = delta[mask], ar[mask], br[mask]
        ar, br = ar.transpose(0, 2, 1), br.transpose(0, 2, 1)
        cross = np.cross(ar[:, :, None, :], br[:, None, :, :]).reshape(-1, 9, 3)
        axes = np.concatenate((ar, br, cross), axis=1)
        d = abs(np.einsum('nki,ni->nk', axes, delta))
        span_a = abs(np.einsum('nki,nji->nkj', axes, ar)) @ ah
        span_b = abs(np.einsum('nki,nji->nkj', axes, br)) @ bh
        mask[mask] = np.all(d <= span_a + span_b + margin * np.linalg.norm(axes, axis=2) + 1e-10, axis=1)
        return mask

    def evaluate(self, q, finger=0.0, margin=MARGIN, pair_counts=None):
        points, directions, floors, robot, arm = [], [], [], [], []
        for batch in np.array_split(q, max(1, int(np.ceil(len(q) / 1024)))):
            tf = self.fk(batch, finger)
            t, r = tf['gripper_base']
            boxes = self.boxes(tf)
            floor = np.min([b[4] for g, b in zip(self.geometry, boxes) if g[0] in self.arm_links], axis=0)
            robot_hit = np.zeros(len(batch), bool)
            arm_hit = robot_hit.copy()
            pair_flags = {}
            for i, j, is_robot, pair_margin in self.checks:
                result = robot_hit if is_robot else arm_hit
                if pair_counts is not None or not result.all():
                    hits = self.overlap(boxes[i], boxes[j], min(margin, pair_margin))
                    result |= hits
                    if pair_counts is not None and hits.any():
                        names = f'{self.geometry[i][0]} / {self.geometry[j][0]}'
                        flags = pair_flags.setdefault(names, np.zeros(len(batch), bool))
                        flags |= hits
            if pair_counts is not None:
                for names, hits in pair_flags.items():
                    pair_counts[names] = pair_counts.get(names, 0) + int(hits.sum())
            points.append(t + r[:, :, 0] * self.pad_offset)
            directions.append(r[:, 2, 0])
            floors.append(floor)
            robot.append(robot_hit)
            arm.append(arm_hit)
        return tuple(np.concatenate(x) for x in (points, directions, floors, robot, arm))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('--stance', type=Path, default=Path(__file__).with_name('standing_pose.json'))
    parser.add_argument('--output', type=Path, default=Path(__file__).parent)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    model = Model(args.urdf, json.loads(args.stance.read_text()))
    lo, hi = model.limits.T

    q = qmc.scale(qmc.Sobol(4, seed=41).random_base2(15), lo, hi)
    p, direction, floor, body_hit, arm_hit = model.evaluate(q)
    clear = (floor >= MARGIN) & ~body_hit & ~arm_hit
    print('Workspace sampled', int(clear.sum()), 'clear of', len(q), flush=True)

    # Bias a second sample toward steep, front-facing approaches close to the ground.
    cloud = qmc.Sobol(4, seed=42).random_base2(17)
    j1 = (cloud[:, 0] - 0.5) * np.deg2rad(120)
    j2 = -0.7 + cloud[:, 1] * 1.9
    j3 = 0.0 + cloud[:, 2] * 2.4
    pitch = np.deg2rad(60 + cloud[:, 3] * 30)
    trial = np.column_stack((j1, j2, j3, pitch - j2 - j3))
    trial = trial[np.all((trial >= lo) & (trial <= hi), axis=1)]
    tf = model.fk(trial, 0.0)
    t, r = tf['gripper_base']
    points = t + r[:, :, 0] * model.pad_offset
    trial = trial[(points[:, 2] >= 0.012) & (points[:, 2] <= 0.050) & (points[:, 0] > 0)]
    pair_counts = {}
    gp, gz, gf, gb, ga = model.evaluate(trial, pair_counts=pair_counts)
    floor_ok = gf >= MARGIN
    body_ok = ~gb
    arm_ok = ~ga
    possible = (gz <= -DOWN_MIN + 1e-10) & floor_ok & body_ok & arm_ok
    print('Near-ground screened', int(possible.sum()), 'clear of', len(trial), flush=True)

    candidates, locations = trial[possible], gp[possible]
    min_floor = gf[possible]
    closing_clear = np.ones(len(candidates), dtype=bool)
    # Check the opened fingers and 5 additional aperture settings through 0.15 rad.
    if len(candidates):
        for closure in np.linspace(0.03, 0.15, 5):
            _, _, f, b, a = model.evaluate(candidates, closure)
            min_floor = np.minimum(min_floor, f)
            closing_clear &= (f >= MARGIN) & ~b & ~a
    candidates, locations, min_floor = candidates[closing_clear], locations[closing_clear], min_floor[closing_clear]
    print('Open/close screened', len(candidates), flush=True)

    # Report a bounded, sampled joint-space approach from the verified neutral pose.
    path_indices = []
    if len(candidates):
        ranked = np.argsort(np.linalg.norm(locations - [0.32, 0.0, 0.03], axis=1))
        for index in ranked[:180]:
            target = candidates[index]
            intervals = max(2, int(np.ceil(abs(target).max() / .015)))
            path = np.linspace(np.zeros(4), target, intervals + 1)
            _, _, f, b, a = model.evaluate(path)
            if np.all((f >= MARGIN) & ~b & ~a):
                path_indices.append(index)
            if len(path_indices) >= 20:
                break
    print('Neutral-to-goal sampled straight paths', len(path_indices), flush=True)

    def box(points):
        if not len(points):
            return None
        return {'min_xyz_m': points.min(axis=0).tolist(), 'max_xyz_m': points.max(axis=0).tolist(),
                'max_horizontal_radius_m': float(np.linalg.norm(points[:, :2], axis=1).max())}

    # Explicit pad touch candidates: find poses with collision shapes just above the
    # floor, then distinguish pad-lowest touches from fingertips touching first.
    contact_q = trial[(gf >= -.001) & (gf <= .005) & body_ok & arm_ok]
    contact_floor = gf[(gf >= -.001) & (gf <= .005) & body_ok & arm_ok]
    touch = None
    if len(contact_q):
        at_floor = contact_q[np.argmin(abs(contact_floor))].copy()

        def tip_height(shoulder):
            q_at = at_floor.copy()
            q_at[1] = shoulder
            return model.evaluate(q_at[None, :])[2][0]

        left = max(lo[1], at_floor[1] - .005)
        right = min(hi[1], at_floor[1] + .005)
        if tip_height(left) * tip_height(right) <= 0:
            at_floor[1] = brentq(tip_height, left, right)
        pt, tilt, height, hit_body, hit_arm = model.evaluate(at_floor[None, :])
        boxes = model.boxes(model.fk(at_floor[None, :], 0.0))
        lowest = min((box[4][0], g[0]) for g, box in zip(model.geometry, boxes)
                     if g[0] in model.arm_links)
        if not hit_body[0] and not hit_arm[0]:
            touch = {
                'joint_rad': at_floor.tolist(), 'pad_xyz_m': pt[0].tolist(),
                'lowest_arm_collision_z_m': float(height[0]), 'lowest_link': lowest[1],
                'approach_below_horizontal_deg': float(np.rad2deg(np.arcsin(-tilt[0]))),
            }

    examples = {}
    for side, sign in (('right', -1), ('left', 1)):
        choices = np.array([idx for idx in path_indices if locations[idx, 1] * sign > 0])
        if len(choices):
            index = choices[np.argmin(np.linalg.norm(locations[choices] - [.29, sign*.085, .043], axis=1))]
            angle = np.rad2deg(candidates[index, 1:].sum())
            examples[side] = {
                'pad_xyz_m': locations[index].tolist(), 'joint_rad': candidates[index].tolist(),
                'approach_below_horizontal_deg': float(angle),
                'lowest_arm_collision_through_closure_m': float(min_floor[index]),
                'sampled_path_bounds': box(locations[choices]),
            }

    stats = {
        'workspace_sample_count': len(q),
        'workspace_clear_count': int(clear.sum()),
        'workspace_model_interference': {'go2': int(body_hit.sum()), 'arm': int(arm_hit.sum()),
                                         'ground_margin': int((floor < MARGIN).sum())},
        'unfiltered': box(p), 'clear': box(p[clear]),
        'near_ground_trials': len(trial),
        'near_ground_flags': {'go2': int(gb.sum()), 'arm': int(ga.sum()),
                              'ground_margin': int((gf < MARGIN).sum())},
        'near_ground_clear_open': int(possible.sum()),
        'near_ground_clear_open_close': len(candidates),
        'near_ground_clear_open_close_range': box(locations),
        'straight_path_clear_count': len(path_indices),
        'straight_path_clear_range': box(locations[path_indices]),
        'near_floor_touch_count': len(contact_q),
        'near_floor_touch_example': touch,
        'near_ground_link_pairs': dict(sorted(pair_counts.items(), key=lambda pair: -pair[1])[:10]),
        'recommended_examples': examples,
        'neutral_geometry_clear': bool(model.evaluate(np.zeros((1, 4)))[2][0] >= MARGIN
                                       and not any(x[0] for x in model.evaluate(np.zeros((1, 4)))[3:])),
    }
    (args.output / 'summary.json').write_text(json.dumps(stats, indent=2) + '\n')
    with (args.output / 'ground_candidates.csv').open('w', newline='') as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(['pad_x_m', 'pad_y_m', 'pad_z_m', *ARM, 'min_arm_floor_m', 'sampled_neutral_path'])
        paths = set(path_indices)
        writer.writerows([*pt, *ang, height, idx in paths] for idx, (pt, ang, height)
                         in enumerate(zip(locations, candidates, min_floor)))

    fig = plt.figure(figsize=(12, 5.5))
    fig.subplots_adjust(left=.045, right=.98, bottom=.12, top=.91, wspace=.31)
    ax = fig.add_subplot(121, projection='3d')
    ax.scatter(*p[::4].T, s=.9, c='#b1b9c0', alpha=.23, label='Joint limits only')
    ax.scatter(*p[clear][::3].T, s=1.6, alpha=.38, c='#147d88', label='Clearance screen passed')
    if len(locations):
        ax.scatter(*locations[::max(1, len(locations)//1000)].T, s=5, c='#e48237', label='Near-ground grip candidates')
    ax.set(xlabel='X forward (m)', ylabel='Y left (m)', zlabel='Height (m)', title='3D workspace')
    ax.set_box_aspect((1, 1, .75))
    ax.zaxis.labelpad = 3
    ax.legend(loc='upper left', markerscale=2, fontsize=8)
    ax = fig.add_subplot(122)
    radius = np.linalg.norm(p[:, :2], axis=1)
    ax.scatter(radius[::3], p[::3, 2], color='#b1b9c0', s=3, alpha=.27, label='Joint limits only')
    ax.scatter(radius[clear][::2], p[clear][::2, 2], color='#147d88', s=4, alpha=.40, label='Clearance screen passed')
    if len(locations):
        ax.scatter(np.linalg.norm(locations[:, :2], axis=1), locations[:, 2], s=7, alpha=.5, c='#e48237')
    ax.axhline(0, color='#273641', linewidth=1, linestyle='--', label='Floor')
    ax.set(xlabel='Horizontal radius from Go2 centre (m)', ylabel='Pad-centre height (m)',
           title='Height versus horizontal radius')
    ax.grid(alpha=.16)
    ax.legend(loc='lower right', markerscale=2, fontsize=8)
    fig.savefig(args.output / 'workspace.png', dpi=170)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7.8, 5.8), layout='constrained')
    if len(locations):
        plotted = ax.scatter(locations[:, 0], locations[:, 1], c=locations[:, 2] * 1000, s=11,
                             cmap='viridis', alpha=.73)
        fig.colorbar(plotted, ax=ax, label='Pad-centre height (mm)')
    if path_indices:
        selected = locations[path_indices]
        ax.scatter(selected[:, 0], selected[:, 1], marker='+', s=55, c='#cb430c',
                   label='Sampled approach from neutral')
        ax.legend(loc='upper left')
    ax.set(xlabel='X forward (m)', ylabel='Y left (m)', title='Screened near-ground grasp candidates')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(alpha=.19)
    fig.savefig(args.output / 'ground_region.png', dpi=170)
    print(json.dumps(stats, indent=2), flush=True)


if __name__ == '__main__':
    main()
