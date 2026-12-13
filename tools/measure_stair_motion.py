"""Compare motion on the ME332 stairs, using the same 35 ms recording loop."""
from argparse import ArgumentParser
from pathlib import Path
import re

import numpy as np


def measure(folder):
    log = (folder / 'mission.log').read_text(encoding='utf-8')
    def stamp(event):
        match = re.search(r'^.*?\[(\d+\.\d+)\].*?' + re.escape(event), log, re.M)
        return float(match[1]) if match else None
    start = stamp('Starting stair traversal')
    end = stamp('STAIR PASS')
    print(folder.name, 'complete' if end else 'incomplete')
    for event in ('UP 3:', 'TOP:', 'DOWN 1:', 'DOWN 3:', 'STAIR PASS'):
        now = stamp(event)
        if now and start:
            print(f'{event} {now-start:.2f} s')
    base = np.loadtxt(folder/'stairs.csv', delimiter=',', skiprows=1, ndmin=2)
    feet = np.loadtxt(folder/'feet.csv', delimiter=',', skiprows=1, ndmin=2)[:,1:].reshape(-1,4,3)
    if len(base) != len(feet) or not np.isfinite(base).all() or not np.isfinite(feet).all():
        raise ValueError('Invalid or unpaired frames')
    x = -1.35 - base[:, 0]
    print('Peak absolute roll, pitch (deg)', np.degrees(abs(base[:, 3:5]).max(axis=0)).round(2))
    # Short displacements describe near-stationary windows, not contact forces.
    for lo, hi in [(-.5, .96), (.96, 2.42)]:
        segment = x[(x >= lo) & (x < hi)]
        if len(segment) > 6:
            delta = segment[6:] - segment[:-6]
            print(f'x {lo} to {hi}, six-sample windows below 2 mm: {np.mean(abs(delta)<.002):.1%}')
    for i, name in enumerate(('FR', 'FL', 'RR', 'RL')):
        count = 0
        offset = 0
        for lo, hi, z in [(-1,-.02,0), (.02,.30,.1), (.34,.62,.2), (.66,1.44,.3),
                          (1.48,1.76,.2), (1.80,2.08,.1), (2.12,4,0)]:
            forward, lateral, bottom = feet[offset:,i].T
            hits = np.flatnonzero((forward > lo) & (forward < hi) &
                                  (abs(lateral)<.425) & (abs(bottom-z)<.006))
            if not len(hits):
                break
            count += 1
            offset += hits[0] + 1
        print(f'{name}: {count}/7 ordered surfaces')
        if end and count != 7:
            raise ValueError('Incomplete contact sequence')


def plot(folders, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.6), sharex=True,
                             gridspec_kw={'height_ratios':[1,1,1.45]}, layout='constrained')
    colors = ['#65768d', '#007e79']
    for i, folder in enumerate(folders):
        base = np.loadtxt(folder/'stairs.csv', delimiter=',', skiprows=1)
        log = (folder/'mission.log').read_text()
        def event_time(token):
            return float(re.search(r'^.*?\[(\d+\.\d+)\].*?' + token, log, re.M)[1])
        elapsed = event_time('STAIR PASS') - event_time('Starting stair traversal')
        t = np.linspace(0., elapsed, len(base))
        x = -1.35 - base[:, 0]
        axes[0].plot(t, x, color=colors[i], lw=2, label=f'{folder.name}   {elapsed:.1f} s')
        axes[1].plot(t, np.degrees(base[:, 3]), color=colors[i], lw=1.1, alpha=.85)
    axes[0].legend(loc='lower right', frameon=False)
    axes[0].set_ylabel('Travel coordinate (m)')
    axes[1].set_ylabel('Body roll (deg)')
    feet = np.loadtxt(folders[-1]/'feet.csv', delimiter=',', skiprows=1)[:,1:].reshape(-1,4,3)
    ax = axes[2]
    for j, label in enumerate(('Front right','Front left','Rear right','Rear left')):
        ax.plot(t, feet[:,j,2] + (3-j)*.54, lw=1.4, color=['#157f75','#376d99','#bb632e','#785398'][j])
    ax.set_yticks([.15+i*.54 for i in range(4)], ['Rear left','Rear right','Front left','Front right'])
    ax.set_title('New gait  /  Foot height, separate baselines (m)', loc='left')
    ax.set_xlabel('Estimated wall time (s)  /  evenly spaced samples within logged stage duration')
    axes[0].set_title('ME332   /   Loaded stair traversal', loc='left', weight='bold')
    for ax in axes:
        ax.grid(alpha=.22)
        ax.spines[['top','right']].set_visible(False)
    fig.savefig(path, dpi=155)
    plt.close(fig)
if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--plot', type=Path, help='Chart two completed traversals')
    args = parser.parse_args()
    if args.plot and len(args.runs) != 2:
        parser.error('--plot requires two runs')
    for folder in args.runs:
        measure(folder)

    if args.plot:
        plot(args.runs, args.plot)
