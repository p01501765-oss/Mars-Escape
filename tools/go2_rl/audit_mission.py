"""Verify one continuous 50 Hz Gazebo trajectory including release and withdrawal."""
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess
import sys
import numpy as np

path=Path(sys.argv[1])
d=np.atleast_1d(np.genfromtxt(path,names=True,delimiter=','))
if not len(d) or not np.isfinite(d.view(float)).all() or not np.allclose(np.diff(d['t']),.02):
    raise SystemExit('FAIL invalid or discontinuous telemetry')
seq=d['phase'][np.r_[True,np.diff(d['phase'])!=0]]
if list(seq)!=[0,1,2,3,4,7,5,6,*range(8,18)]:
    raise SystemExit(f'FAIL route {seq}')
with TemporaryDirectory() as tmp:
    # Reuse the original carry checks on the prefix through the landing.
    prefix=Path(tmp)/'carry.csv'
    prefix.write_text(''.join(path.read_text().splitlines(True)[:1+np.count_nonzero(d['phase']<8)]))
    subprocess.run([sys.executable,str(Path(__file__).with_name('audit_stairs.py')),str(prefix),sys.argv[2]],check=True)
trip=d[(d['phase']>=8)&(d['phase']<16)]
place=d[d['phase']==16]
end=d[d['phase']==17]
if len(end)<150 or not (place['grip']<.01).any():
    raise SystemExit('FAIL missing release or insufficient settling time')
opened=place[place['grip']<.01][0]
retreat=d[d['t']>=opened['t']+.6]
radius=np.hypot(retreat['bx']+6,retreat['by']+6)
drift=np.hypot(retreat['bx']-retreat['bx'][0],retreat['by']-retreat['by'][0])
checks={
    'held':trip['gap'].max()<.015 and trip['bz'].min()>.45 and not d['failed'].any(),
    'arrived':np.hypot(place['x']+6,place['y']+6).max()<.24,
    'lowered':abs(opened['bz']-.036)<.01 and opened['gap']<.015,
    'released':radius.max()<.385 and abs(retreat['bz']-.036).max()<.005,
    'settled':drift.max()<.015,
    'withdrawn':end['gap'].min()>.45 and end['arm_error'].max()<.08 and
                all(abs(end[k]).max()<.035 for k in ['f1','f2','f3']),
    'parked':np.hypot(end['vx'][-100:],end['vy'][-100:]).max()<.08 and
             np.hypot(end['x']+6,end['y']+6).max()<.24,
}
print('Release %.2fs, folded %.2fs, ball (%.4f, %.4f, %.4f), radius %.3fm, drift %.2fmm' %
      (opened['t'],end['t'][0],end['bx'][-1],end['by'][-1],end['bz'][-1],radius[-1],1000*drift.max()))
if not all(checks.values()):
    raise SystemExit('FAIL '+str(checks))
print('PASS',', '.join(checks))
