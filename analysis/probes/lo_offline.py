"""Run the lidar odometry again on the recorded thinned clouds (/lidar/points_ds), with
other settings, and compare each scan motion with the truth.
  python3 lo_offline.py <bag> key=value ...   (several runs: separate them with --)"""
import math, sys, time
import numpy as np
sys.path.insert(0, '.')
sys.path.insert(0, '../falcon_ws/src/falcon_localization')
import bagio
from rosbags.rosbag2 import Reader
from falcon_localization.lidar_odometry import LidarOdometry
from falcon_localization.eskf import so3

bag = sys.argv[1]
runs, cur = [], {}
for a in sys.argv[2:] + ['--']:
    if a == '--':
        runs.append(cur); cur = {}
    else:
        k, v = a.split('='); cur[k] = eval(v)
d = bagio.read(bag); tr = d['truth']; T0 = tr[0, 0]
ts = bagio.typestore()
clouds = []
with Reader(bag) as r:
    conns = [c for c in r.connections if c.topic == '/lidar/points_ds']
    for conn, _, raw in r.messages(connections=conns):
        m = ts.deserialize_cdr(raw, conn.msgtype)
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
        clouds.append((t, np.frombuffer(bytes(m.data), np.float32).reshape(-1, 3).astype(float)))
def pose(t):
    x, y = np.interp(t, tr[:, 0], tr[:, 1]), np.interp(t, tr[:, 0], tr[:, 2])
    a = np.interp(t, tr[:, 0], np.unwrap(tr[:, 3]))
    T = np.eye(4); T[:3, :3] = so3.rot_z(a); T[:3, 3] = (x, y, 0.0)
    return T
print(f'{len(clouds)} clouds')
for cfg in runs:
    lo = LidarOdometry(**cfg)
    err, prev, n_valid, ms = [], None, 0, []
    for t, pts in clouds:
        guess = None if prev is None else np.linalg.inv(pose(prev)) @ pose(t)
        o = lo.process(t, pts, guess)
        ms.append(o['ms'])
        if o['valid'] and prev is not None:
            n_valid += 1
            dt_ = np.linalg.inv(pose(prev)) @ pose(t)
            e = o['delta'][:3, 3] - dt_[:3, 3]
            ey = math.atan2(o['delta'][1, 0], o['delta'][0, 0]) - math.atan2(dt_[1, 0], dt_[0, 0])
            ev, V = np.linalg.eigh(o['info'][:3, :3])
            sig_fw = 1 / math.sqrt(max(o['info'][0, 0], 1e-12))
            err.append((t - T0, e[0], e[1], e[2], ey, sig_fw))
        prev = t
    a = np.array(err)
    print(f'{cfg}: valid {n_valid}/{len(clouds) - 1}, {np.median(ms):.0f} ms; rms fw {np.sqrt(np.mean(a[:,1]**2)):.3f} '
          f'side {np.sqrt(np.mean(a[:,2]**2)):.3f} z {np.sqrt(np.mean(a[:,3]**2)):.3f} yaw {np.sqrt(np.mean(a[:,4]**2)):.4f}; '
          f'p95 fw {np.percentile(np.abs(a[:,1]), 95):.3f}; median claimed fw sigma {np.median(a[:,5]):.3f}')
