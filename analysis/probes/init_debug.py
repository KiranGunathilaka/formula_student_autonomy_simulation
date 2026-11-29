import sys, math
import numpy as np
sys.path.insert(0, '../falcon_ws/src/falcon_localization')
sys.path.insert(0, '.')
import bagio, replay
from falcon_localization.eskf import engine as eng, updates, so3
d = bagio.read(sys.argv[1])
e = eng.Engine(geometry=updates.Geometry(wheelbase=1.525, track=0.957), lag=0.0, use_lidar=False, use_gnss_velocity=False)
evs = replay.events(d, use_lio=False)
for ev in evs:
    e.push(ev)
t0 = d['truth'][0, 0]
imu_t = d['imu'][:, 0]
for t in imu_t[:400]:
    was = e.f.initialized
    e.process(now=t)
    if e.f.initialized and not was:
        r, p, _ = so3.rpy(e.f.R)
        print(f'initialized at t={t - t0:.3f} moving_start={e.moving_start} pitch {math.degrees(p):+.2f} deg buffer {len(e._init)}')
        break
print('init buffer accel mean', np.round(np.mean([s[1] for s in e._init], axis=0), 3) if e._init else None)
imu = d['imu']
for k in (0, 50, 100, 120, 140, 160):
    print(f'  imu t={imu[k,0]-t0:.3f} ax {imu[k,4]:+.3f}')
print('--- after start')
tr = d['truth']; w = d['wheels']
nxt = 0.65
for t in imu_t[imu_t - t0 > 0.63][:500]:
    e.process(now=t)
    if t - t0 >= nxt:
        nxt += 0.1
        r, p, _ = so3.rpy(e.f.R)
        vb = e.f.body_velocity()
        j = np.searchsorted(w[:, 0], t) - 1
        print(f't {t-t0:.2f} pitch {math.degrees(p):+.2f} k {e.f.k:.4f} vx {vb[0]:.3f} vz {vb[2]:+.3f} truth {np.interp(t, tr[:,0], tr[:,4]):.3f} '
              f'wheels {np.round(w[j,1:5],3).tolist()} ba_x {e.f.ba[0]:+.3f} stats {e.stats["wheel"]} {e.stats["zupt"]}')
