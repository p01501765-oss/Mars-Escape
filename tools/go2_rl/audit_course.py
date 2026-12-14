"""Check the loaded Go2 approach using measured Gazebo poses and arm errors."""
import sys
import numpy as np

d = np.atleast_1d(np.genfromtxt(sys.argv[1], names=True, delimiter=','))
if len(d) < 800 or not np.isfinite(d.view(float)).all():
    raise SystemExit('FAIL incomplete or invalid telemetry')
end = d[-50:]
lane = d[d['phase'] == 1]
checks = {
    'sequence': np.array_equal(np.unique(d['phase']), np.arange(5)),
    'corridor': len(lane) and abs(lane['x']).max() < .18 and lane['y'].min() < -3.6,
    'upright': d['z'].min() > .22 and max(abs(d['roll']).max(), abs(d['pitch']).max()) < .32,
    'stow': d['arm_error'].max() < .08,
    'approach': abs(end['x']+.8).max() < .15 and abs(end['y']+3.76).max() < .14,
    'heading': abs(abs(end['yaw'])-np.pi).max() < .14,
    'stop': np.hypot(end['vx'], end['vy']).max() < .08 and (end['phase']==4).all(),
}
print('distance %.2f m, final (%.3f, %.3f), yaw %.1f deg, max arm error %.2f deg' %
      (np.hypot(np.diff(d['x']),np.diff(d['y'])).sum(),d['x'][-1],d['y'][-1],
       np.degrees(d['yaw'][-1]),np.degrees(d['arm_error'].max())))
if not all(checks.values()):
    raise SystemExit('FAIL ' + str(checks))
print('PASS', ', '.join(checks))
