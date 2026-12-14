"""Flat-ground acceptance check using measured body-frame velocities."""
import sys
import numpy as np

d = np.genfromtxt(sys.argv[1], names=True, delimiter=',')
t = d['t']
if len(t) < 1050 or t[-1] < 21 or not np.isfinite(d.tolist()).all():
    raise SystemExit('Incomplete or invalid run')
def mean(field, start, end):
    return d[field][(t >= start) & (t < end)].mean()

height = d['z'][t >= 1].min()
roll = np.degrees(abs(d['roll'][t >= 1]).max())
pitch = np.degrees(abs(d['pitch'][t >= 1]).max())
forward = mean('vx', 3, 7)
drift = abs(d['y'][np.searchsorted(t, 7)] - d['y'][np.searchsorted(t, 2)])
turn = mean('wz', 8.5, 11)
side = mean('vy', 12.5, 15)
back = mean('vx', 16.5, 19)
stop = np.hypot(mean('vx', 20, 21), mean('vy', 20, 21))
print(f'Forward {forward:.3f} m/s, lateral displacement {drift:.3f} m, turn {turn:.3f} rad/s')
print(f'Side {side:.3f} m/s, reverse {back:.3f} m/s, final mean velocity norm {stop:.3f} m/s')
print(f'Min height {height:.3f} m, peak roll {roll:.2f} deg, peak pitch {pitch:.2f} deg')
if not (height > .20 and max(roll,pitch) < 20 and forward > .45 and drift < .25
        and turn > .35 and side > .1 and back < -.1 and stop < .08):
    raise SystemExit('FAIL: check tracking and posture')
print('PASS: unladen Go2, flat floor')
