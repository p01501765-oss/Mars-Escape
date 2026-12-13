"""Plot ME332 recorded trajectories and audit the major success conditions."""
from argparse import ArgumentParser
from pathlib import Path
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--full', action='store_true', help='Require uninterrupted pickup to release')
    args = parser.parse_args()
    problems = []
    root = args.run
    world = Path(__file__).resolve().parents[1] / 'src/quadx/quadx_gazebo/world/me332_course.sdf'
    fig = plt.figure(figsize=(12, 6.5))
    axes = fig.add_gridspec(2, 2, width_ratios=(1.04, 1))
    route = fig.add_subplot(axes[:, 0])
    heights = fig.add_subplot(axes[0, 1])
    offsets = fig.add_subplot(axes[1, 1])
    for m in ET.parse(world).findall('world/model'):
        if m.get('name') not in ('wall_simple', 'maze_walls'):
            continue
        for link in m.findall('link'):
            x, y, *_ = map(float, link.findtext('pose').split())
            w, h, _ = map(float, link.findtext('collision/geometry/box/size').split())
            route.add_patch(Rectangle((x-w/2, y-h/2), w, h, color='#42566A'))
    route.add_patch(Rectangle((-3.45, -4.185), 2.10, .85, color='#b4d8ed'))
    for name, label, color in [('approach', 'Approach', '#1d827b'), ('exit', 'Exit route', '#6f43a8')]:
        if (root / (name+'.csv')).exists():
            nav = np.loadtxt(root / (name+'.csv'), delimiter=',', skiprows=1, ndmin=2)
            route.plot(nav[:, 1], nav[:, 2], color=color, lw=2, label=label)
    c = np.loadtxt(root/'start_carry.csv', delimiter=',', skiprows=1, ndmin=2)
    if not np.isfinite(c).all() or len(c) < 2:
        raise ValueError('Missing or non-finite telemetry')
    if np.any(np.diff(c[:, 0]) <= 0):
        problems.append('Unordered timestamps')
    if c[:, 10].max() > .035 or c[:, 6].min() < .04:
        problems.append('Load separated from pads or dropped')
    if np.linalg.norm(c[-1, 1:3] + 6) > .05:
        problems.append('No final base alignment')
    route.plot(c[:, 1], c[:, 2], color='#C25F15', lw=1.6, label='Carrying')
    route.scatter([0., -6.], [0., -6.], color=['#099f98','#b13783'], s=90)
    route.set(xlabel='World X (m)', ylabel='World Y (m)', aspect='equal', title='ME332 | Measured robot path')
    route.legend(ncol=3, loc='lower center', bbox_to_anchor=(.50, -.22), frameon=False)
    time = c[:, 0] - c[0, 0]
    heights.plot(time, c[:, 6], label='Ball center', color='#166c9c')
    heights.plot(time, c[:, 3], label='Base', color='#C25F15')
    heights.set(ylabel='Height (m)', title='Loaded motion')
    heights.legend(loc='upper right', frameon=False)
    gap = np.linalg.norm(c[:, 4:7]-c[:, 7:10], axis=1)*1000
    np.testing.assert_allclose(gap, c[:, 10]*1000, atol=.0001)
    offsets.plot(time, gap, color='#1d827b')
    offsets.set(xlabel='Transport time (wall seconds)', ylabel='Offset (mm)',
                title=f'Ball to pad center | peak {gap.max():.2f} mm')
    for ax in (heights, offsets):
        ax.grid(axis='y', color='#e2e6ea')
        ax.spines['top'].set_visible(False)
        ax.spines['right'].set_visible(False)
    fig.tight_layout()
    fig.savefig(root/'mission_summary.png', dpi=160)
    print(f'{len(c)} samples, {time[-1]:.1f} s, max gap {gap.max():.2f} mm')
    if (root/'feet.csv').exists():
        f = np.loadtxt(root/'feet.csv', delimiter=',', skiprows=1)[:,1:].reshape(-1,4,3)
        a = np.loadtxt(root/'stairs.csv', delimiter=',', skiprows=1)
        if not np.isfinite(f).all() or not np.isfinite(a).all():
            problems.append('Non-finite foot or base samples')
        if np.max(np.abs(f[-1, :, 2])) > .006:
            problems.append('Feet not level at exit')
        print('Peak |roll|, |pitch| rad:', np.abs(a[:,3:]).max(0).round(4))
        print('Exit foot heights (mm):', (f[-1,:,2]*1000).round(2))
        for j, name in enumerate(('FR','FL','RR','RL')):
            pos = 0
            for z, left, right in [(0., -1., -.02), (.1,.02,.30), (.2,.34,.62),
                                    (.3,.66,1.44), (.2,1.48,1.76), (.1,1.80,2.08), (0.,2.12,4.)]:
                x, _, bottom = f[pos:, j,:].T
                hits = np.flatnonzero((x > left) & (x < right) & (np.abs(bottom-z) < .006))
                if not len(hits):
                    problems.append(f'{name}: no clean contact recorded on {z:.2f} m tread after x={left}')
                    break
                pos += int(hits[0])+1
            else:
                print(f'{name}: all seven surfaces recorded in order')

    else:
        problems.append('Missing feet.csv')
    if args.full:
        for stem, goal in [('approach', (-.85, -3.76)), ('exit', (-6., -6.))]:
            nav = np.loadtxt(root/(stem+'.csv'), delimiter=',', skiprows=1, ndmin=2)
            if len(nav) < 2 or not np.isfinite(nav).all() or np.linalg.norm(nav[-1, 1:3]-goal) > .2:
                problems.append(stem+' telemetry incomplete')
        mission = (root/'mission.log').read_text()
        if any(marker in mission for marker in ('Traceback (most recent call last)', 'Grasp test stopped:')):
            problems.append('Execution interrupted')
        pos = 0
        for marker in ('NAV PASS: stairs', 'Vision target', 'PHYSICAL PICK PASS:', 'UP 1:', 'UP 2:',
                       'UP 3:', 'DOWN 1:', 'DOWN 2:', 'DOWN 3:', 'STAIR PASS:', 'NAV PASS: goal',
                       'GOAL RELEASE:', 'GOAL PLACE PASS:', 'ME332 stage complete from start'):
            index = mission.find(marker, pos)
            if index < 0:
                problems.append('Missing or out of order: '+marker)
                break
            pos = index + len(marker)
    if problems:
        raise SystemExit('FAIL: ' + ', '.join(problems))
    print('PASS: ' + ('complete mission' if args.full else 'loaded travel only, release not checked'))


if __name__ == '__main__':
    main()
