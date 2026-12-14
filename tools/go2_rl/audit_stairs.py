"""Audit a continuous ME332 run from the start marker through the stairs."""
import sys
import numpy as np

d = np.atleast_1d(np.genfromtxt(sys.argv[1], names=True, delimiter=','))
if len(d) < 100 or not np.isfinite(d.view(float)).all():
    raise SystemExit('FAIL incomplete or invalid telemetry')
seq = d['phase'][np.r_[True, np.diff(d['phase']) != 0]]
loaded='gap' in d.dtype.names
expected=[0,1,2,3,4,7,5,6] if loaded else np.arange(7)
if not np.array_equal(seq, expected):
    raise SystemExit(f'FAIL incomplete route {seq}')
a = d[np.isin(d['phase'],[5,6])]
end = d[-50:]
lane = d[d['phase'] == 1]
top = a[(a['x'] < -2.23) & (a['x'] > -2.57)]
legs = ['rf','lf','rh','lh']
# Foot sphere centres are 2 cm above a tread at rest. These are geometric
# proximity measurements, not force readings.
edges = [1.35,1.67,1.99,2.81,3.13,3.45]
near = []
for lo, hi, h in zip(edges, edges[1:], [.1,.2,.3,.2,.1]):
    near.append([leg for leg in legs if np.count_nonzero(
        (-a[leg+'_x'] > lo) & (-a[leg+'_x'] < hi) &
        (abs(a[leg+'_y']+3.76) < .425) & (abs(a[leg+'_z']-h-.02) < .012)) >= 2])
checks = {
    'corridor': abs(lane['x']).max() < .18 and lane['y'].min() < -3.6,
    'upright': d['z'].min() > .22 and abs(d['roll']).max() < .30 and abs(d['pitch']).max() < .5,
    'stow': d['arm_error'][d['phase']!=4].max() < .08,
    'alignment': abs(a['y']+3.76).max() < .17,
    'summit': len(top) > 5 and .54 < top['z'].mean() < .67,
    'treads': all(near),
    'clear': all((end[k+'_x'] < -3.45).all() and abs(end[k+'_z']-.02).max() < .012 for k in legs),
    'stop': (end['phase']==6).all() and np.hypot(end['vx'],end['vy']).max() < .08
            and abs(end['x']+3.70).max() < .06 and a['x'].min() > -3.77 and abs(end['z']-.30).max() < .05,
}
if loaded:
    color=sys.argv[2]
    start_x={'red':-1.2,'green':-1.07,'blue':-.94}[color]
    # Detect the actual closing command for both standalone and faster mission arms.
    closing=np.flatnonzero(d['grip']>0)
    if not len(closing):
        raise SystemExit('FAIL fingers never commanded closed')
    close_time=d['elapsed'][closing[0]]
    before=d[:closing[0]]
    lifted=d[d['elapsed']>=close_time+1.40]
    closed=d[(d['elapsed']>=close_time+.36)&(d['elapsed']<close_time+.48)]
    checks.update({
        'selected': abs(before['bx']-start_x).max()<.01 and abs(before['by']+3.36).max()<.01,
        'close': len(closed)>0 and closed['gap'].max()<.006 and
                 all((closed[k]>.02).all() and (closed[k]<.13).all() for k in ('f1','f2','f3')),
        'lift': len(lifted)>0 and lifted['bz'].min()>.055,
        'carry': not d['failed'].any() and lifted['gap'].max()<.015 and a['bz'].min()>.5,
        'fold': d['arm_error'][d['phase']==7].max()<.08 and end['bz'].min()>.5,
    })
    print('Ball %s, peak offset after lift %.2f mm, final height %.3f m' %
          (color,lifted['gap'].max()*1000,end['bz'][-1]))
print('Feet near each tread:', near)
print('Crossing %.2fs, final (%.3f, %.3f), max z %.3fm, peak roll/pitch %.1f/%.1f deg, max arm error %.2f deg' %
      (d['t'][d['phase']==6][0]-a['t'][0],end['x'][-1],end['y'][-1],a['z'].max(),
       *np.degrees([abs(a[k]).max() for k in ('roll','pitch','arm_error')])))
if not all(checks.values()):
    raise SystemExit('FAIL ' + str(checks))
print('PASS', ', '.join(checks))
