"""Find position jumps of the ESKF (no soft reset) on a CARLA bag and what update made them."""
import math, sys
import numpy as np
sys.path.insert(0, '.')
import bagio, replay, metrics
from falcon_localization.eskf import engine as eng, updates
bag = sys.argv[1]
replay.GEO.update(wheelbase=1.525, track=1.192, track_rear=0.722)
d = bagio.read(bag)
tr = d['truth']; T0 = tr[0, 0]
cfg = dict(replay.CONFIGS['eskf_iw'][1]); cfg['soft_reset_tau'] = 0.0
e = eng.Engine(geometry=updates.Geometry(**replay.GEO), lag=0.0, **cfg)
e.log = []
for ev in replay.events(d, use_lio=False):
    e.push(ev)
prev = None; jumps = []
for t in d['imu'][:, 0]:
    n_log = len(e.log)
    e.process(now=t)
    if not e.f.initialized:
        continue
    pb, R = e.f.base_pose(e.geo.imu)
    if prev is not None:
        step = pb[:2] - prev[1][:2]
        v = R.T @ e.f.v
        expect = (R @ v)[:2] * (t - prev[0])
        dj = np.linalg.norm(step - expect)
        if dj > 0.01:
            new = e.log[n_log:]
            jumps.append((t - T0, dj, e.stats.get('velocity_resets', None), [(x[0], bool(x[2]), round(float(x[3]), 1), x[4]) for x in new][:6]))
    prev = (t, pb.copy())
print('jumps > 2 cm per IMU step:', len(jumps))
import collections
agg = collections.defaultdict(lambda: [0, 0.0, 0.0])
for j in jumps:
    a = agg[int(j[0])]; a[0] += 1; a[1] += j[1]; a[2] = max(a[2], j[1])
for k in sorted(agg):
    print(f'  second {k:4d}: {agg[k][0]:3d} jumps, sum {agg[k][1]:.3f} m, max {agg[k][2]:.3f}')
big = [j for j in jumps if j[1] > 0.08]
for j in big[:12]:
    print(f'  t {j[0]:7.2f}  jump {j[1]:.3f}  updates {j[3]}')
print('stats', {k: v for k, v in e.stats.items()})
