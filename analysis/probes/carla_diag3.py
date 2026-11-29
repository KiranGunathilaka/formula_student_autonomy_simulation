"""Where does RPE10 come from on a CARLA bag?  Per-segment errors and the yaw error."""
import math, sys
import numpy as np
sys.path.insert(0, '.')
import bagio, replay, metrics
bag = sys.argv[1]
import os
if 'carla' in bag:
    replay.GEO.update(wheelbase=1.525, track=1.192, track_rear=0.722)
d = bagio.read(bag)
tr = d['truth']
runs = {'ekf6': replay.run_ekf6(d)[0]}
for name, base, extra in (('eskf_iw', 'eskf_iw', {}), ('eskf_lio', 'eskf_lio', {}),
                          ('eskf_lio_fixed', 'eskf_lio_fixed', {})):
    cfg = dict(replay.CONFIGS[base][1]); cfg.update(extra)
    runs[name] = replay.run_eskf(d, cfg, planar_lidar='tilt' in bag)[0]
for name, traj in runs.items():
    traj, _, _ = metrics.align_start(tr, traj, np.zeros((0, 4)), np.zeros((0, 2)))[:3]
    t = traj[:, 0]; sel = (t >= tr[0, 0]) & (t <= tr[-1, 0]); traj = traj[sel]; t = t[sel]
    T = metrics.interp_truth(tr, t)
    s = metrics.distance_along(tr, t)
    est = traj[:, 1:4]; tru = T[:, :3]
    # yaw error over time
    dyaw = np.degrees(metrics.wrap(est[:, 2] - tru[:, 2]))
    # 10 m segments, non-overlapping
    fe = math.hypot(*(est[-1, :2] - tru[-1, :2]))
    vx = np.sqrt(np.mean((traj[:, 4] - T[:, 3]) ** 2))
    print(f'== {name}: RPE10 {metrics.rpe(est, tru, s)[0]:.3f}  final {fe:.2f} m ({100 * fe / s[-1]:.2f} %)  vx rms {vx:.3f}')
    if len(sys.argv) > 2:
        continue
    marks = np.searchsorted(s, np.arange(0, s[-1], 10.0))
    rows = []
    for i, j in zip(marks[:-1], marks[1:]):
        def rel(a, b):
            c, sn = math.cos(a[2]), math.sin(a[2]); dx, dy = b[0] - a[0], b[1] - a[1]
            return np.array([c * dx + sn * dy, -sn * dx + c * dy, metrics.wrap(b[2] - a[2])])
        de, dt_ = rel(est[i], est[j]), rel(tru[i], tru[j])
        rows.append((t[i] - tr[0, 0], math.hypot(*(de[:2] - dt_[:2])), math.degrees(de[2] - dt_[2]),
                     de[0] - dt_[0], de[1] - dt_[1], abs(math.degrees(dt_[2]))))
    rows = np.array(rows)
    print('  seg t, err, dyaw_deg, dfwd, dside, true turn deg  (worst 6)')
    for r in rows[np.argsort(-rows[:, 1])][:6]:
        print('   ' + ' '.join(f'{x:7.3f}' for x in r))
    print(f'  yaw err deg: p50 {np.percentile(np.abs(dyaw), 50):.2f} p95 {np.percentile(np.abs(dyaw), 95):.2f} max {np.abs(dyaw).max():.2f}; '
          f'segments mean err straight {rows[rows[:,5] < 10, 1].mean():.3f}  turning {rows[rows[:,5] >= 10, 1].mean():.3f}')
