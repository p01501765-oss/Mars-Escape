"""Compare recorded ME332 wall times, keeping incomplete stages out of the results."""
import argparse
import csv
from pathlib import Path
import re


def durations(folder):
    log = (folder / 'mission.log').read_text(encoding='utf-8')
    times = {}
    for label, first, last in [
        ('Vision to confirmed pickup', 'Vision target', 'PHYSICAL PICK PASS:'),
        ('Stair control to third riser', 'Stair controller active', 'UP 3:'),
        ('Stair control to navigation', 'Stair controller active', 'Navigation controller active'),
        ('Lower and release', 'GOAL PLACE:', 'GOAL PLACE PASS:'),
    ]:
        def stamp(event):
            hit = re.search(r'^.*?\[(\d+\.\d+)\].*?' + re.escape(event), log, re.M)
            return float(hit[1]) if hit else None
        start, end = stamp(first), stamp(last)
        if start is not None and end is not None and end > start:
            times[label] = end - start
    for name, marker in [('approach', 'stairs'), ('exit', 'goal')]:
        path = folder / (name + '.csv')
        if path.exists() and 'NAV PASS: ' + marker in log:
            with path.open(newline='') as f:
                rows = list(csv.DictReader(f))
            if rows:
                times['Navigation ' + name] = float(rows[-1]['elapsed_s'])
    return times


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('baseline', type=Path)
    parser.add_argument('trial', type=Path)
    args = parser.parse_args()
    before = durations(args.baseline)
    after = durations(args.trial)
    print('Stage                                  baseline     trial   change')
    for key in dict.fromkeys([*before, *after]):
        a, b = before.get(key), after.get(key)
        left = f'{a:.2f}s' if a else '--'
        right = f'{b:.2f}s' if b else '--'
        diff = f'{(b/a - 1):+.1%}' if a and b else '--'
        print(f'{key:36} {left:>10} {right:>9} {diff:>8}')
    print('Stage timings only. Use check_me332_run.py --full to verify completion.')


if __name__ == '__main__':
    main()
