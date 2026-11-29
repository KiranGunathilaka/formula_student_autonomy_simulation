"""
Replay a recorded run through several estimator setups and the cone SLAM, offline.

Every setup sees the same recorded sensor data (IMU, wheels, GNSS, lidar odometry
results, lidar cones), so the comparison is fair: only the estimator changes.  The car
was driven by the setup that ran online, so closed-loop effects are not replayed.

  python3 analysis/replay.py <bag dir> [--out <dir>] [--configs a,b,...] [--planar-lidar]

Writes <out>/replay.npz (trajectories) and <out>/metrics.json, then the figures
(plots.py).
"""

import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'falcon_ws/src/falcon_localization'))

from falcon_localization.eskf import engine as eng  # noqa: E402
from falcon_localization.eskf import so3, updates  # noqa: E402
from falcon_localization.odometry import OdometryEKF  # noqa: E402
from falcon_localization.slam import ConeSLAM  # noqa: E402

import bagio  # noqa: E402
import metrics  # noqa: E402

GNSS_ORIGIN = (52.0786, -1.0169, 150.0)
GEO = dict(wheelbase=1.53, track=1.20, wheel_radius=0.2525, imu_in_base=(0.0, 0.0, 0.2525),
           track_rear=0.0)

# name -> (label, engine settings).  'ekf6' is the planar 6-state EKF the ESKF replaces.
CONFIGS = {
    'ekf6': ('Baseline planar EKF (IMU + wheels)', None),
    'eskf_iw': ('ESKF: IMU + wheels', {'use_lidar': False, 'use_gnss_velocity': False}),
    'eskf_lio_fixed': ('ESKF + lidar, fixed noise, no test',
                       {'lidar_mode': 'fixed', 'gate_lidar': False, 'use_gnss_velocity': False}),
    'eskf_lio': ('ESKF + lidar, split + test (proposed)', {'use_gnss_velocity': False}),
    'eskf_lio_cal': ('Proposed, information x 30 (Gazebo calibration)',
                     {'use_gnss_velocity': False, 'lidar_info_scale': 30.0}),
    'eskf_lio_gnss': ('Proposed + GNSS velocity', {}),
    'eskf_lio_gnss_pos': ('Proposed + GNSS velocity and position', {'use_gnss_position': True}),
}


def lla_to_enu(lat, lon, h, origin=GNSS_ORIGIN):
    lat0, lon0, h0 = origin
    s = math.sin(math.radians(lat0))
    a, e2 = 6378137.0, 6.69437999014e-3
    rn = a / math.sqrt(1.0 - e2 * s * s)
    rm = rn * (1.0 - e2) / (1.0 - e2 * s * s)
    return np.array([math.radians(lon - lon0) * rn * math.cos(math.radians(lat0)),
                     math.radians(lat - lat0) * rm, h - h0])


def events(d, use_lio=True):
    ev = [('imu', r[0], r[1:4], r[4:7]) for r in d['imu']]
    ev += [('wheels', r[0], r[1:5], r[5]) for r in d['wheels']]
    vel = {round(r[0], 3): r for r in d['gnss_vel']}
    for r in d['gnss_fix']:
        v = vel.get(round(r[0], 3))
        if v is None or r[6] < 0:
            continue
        ev.append(('gnss', r[0], lla_to_enu(r[1], r[2], r[3]), v[1:4], r[4], r[5], v[4]))
    if use_lio:
        for row in d['lio']:
            f = bagio.lio_fields(row)
            if f['valid']:
                ev.append(('lidar', f['t'], f['t_prev'], f['dp'], f['dR'], f['info']))
    return ev


def run_eskf(d, settings, planar_lidar=False):
    cfg = dict(settings)
    if planar_lidar:
        cfg['lidar_dof_mask'] = [True, True, False, False, False, True]
    e = eng.Engine(geometry=updates.Geometry(**GEO), lag=0.0, **cfg)
    e.log = []
    for ev in events(d, use_lio=cfg.get('use_lidar', True)):
        e.push(ev)
    imu_t = d['imu'][:, 0]
    out = np.full((len(imu_t), 20), np.nan)
    t0 = time.perf_counter()
    for i, t in enumerate(imu_t):
        e.process(now=t)
        f = e.f
        if not f.initialized:
            continue
        pb, R = f.base_pose(e.geo.imu)
        vb = R.T @ f.v + np.cross(f.omega, -e.geo.imu)
        if e.cfg['soft_reset_tau'] > 0:              # the published (smooth) pose
            pb = pb.copy()
            pb[:2] += e.e_xy
            R = so3.rot_z(e.e_yaw) @ R
        roll, pitch, yaw = so3.rpy(R)
        out[i, :] = (t, pb[0], pb[1], yaw, vb[0], vb[1], f.omega[2],
                     f.P[0, 0], f.P[0, 1], f.P[1, 1], f.P[8, 8], f.k, roll, pitch, f.bg[2],
                     np.nan, np.nan, np.nan, 0.0, 0.0)
        Pv = R.T @ f.P[3:6, 3:6] @ R
        out[i, 15:18] = (Pv[0, 0], Pv[0, 1], Pv[1, 1])
        if e.gnss_aligned:
            pe = so3.rot_z(f.psi) @ pb + f.tg
            out[i, 18:20] = pe[:2]
    ms = (time.perf_counter() - t0) / max(len(imu_t), 1) * 1e3
    log = np.array([(k, t, ok, nis, -1 if x is None else (x if isinstance(x, (int, float)) else
                                                         'fl fr rl rr'.split().index(x)))
                    for k, t, ok, nis, x in e.log], dtype=object)
    return out[~np.isnan(out[:, 0])], log, ms, e.gnss_aligned


def run_ekf6(d):
    tr = GEO['track'] if GEO.get('track_rear', 0) <= 0 else 0.5 * (GEO['track'] + GEO['track_rear'])
    f = OdometryEKF(wheelbase=GEO['wheelbase'], track=tr, wheel_radius=GEO['wheel_radius'])
    k_rpm = 2.0 * math.pi * GEO['wheel_radius'] / 60.0
    ev = sorted([(r[0], 0, r) for r in d['imu']] + [(r[0], 1, r) for r in d['wheels']],
                key=lambda x: (x[0], x[1]))
    out, last = [], None
    for t, kind, r in ev:
        if kind == 0:
            if last is not None:
                f.predict(r[3], r[4], r[5], t - last)
            last = t
            x = f.x
            out.append((t, x[0], x[1], x[2], x[3], x[4], f.yaw_rate, f.P[0, 0], f.P[0, 1],
                        f.P[1, 1], f.P[2, 2], 1.0, 0.0, 0.0, x[5], f.P[3, 3], f.P[3, 4], f.P[4, 4],
                        np.nan, np.nan))
        else:
            f.update_wheels(np.asarray(r[1:5]) / k_rpm, r[5])
    return np.array(out), np.zeros((0, 5), dtype=object), 0.0, False


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], so3.wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def run_slam(d, traj, sensor_xy=(0.423, 0.0), **slam_kw):
    """The cone EKF-SLAM on the recorded cones with this odometry (as slam_node.py does)."""
    slam = ConeSLAM((0.0, 0.0, 0.0), sensor_xy=list(sensor_xy), **slam_kw)
    t = traj[:, 0]
    last = (0.0, 0.0, 0.0)
    out = []
    for tc, z in zip(d['cones_t'], d['cones']):
        if tc < t[0] or tc > t[-1]:
            continue
        i = int(np.searchsorted(t, tc))
        i = min(max(i, 1), len(t) - 1)
        u = (tc - t[i - 1]) / max(t[i] - t[i - 1], 1e-9)
        pose = (traj[i - 1, 1] + u * (traj[i, 1] - traj[i - 1, 1]),
                traj[i - 1, 2] + u * (traj[i, 2] - traj[i - 1, 2]),
                so3.wrap(traj[i - 1, 3] + u * so3.wrap(traj[i, 3] - traj[i - 1, 3])))
        slam.predict(*compose(inverse(last), pose))
        last = pose
        slam.update(tc, np.asarray(z, float).reshape(-1, 2))
        x, y, yaw = (float(v) for v in slam.pose)
        out.append((tc, x, y, yaw))
    return np.array(out), np.array(slam.landmarks, float).reshape(-1, 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default=None)
    ap.add_argument('--configs', default=','.join(CONFIGS))
    ap.add_argument('--planar-lidar', action='store_true',
                    help='lidar may give forward, sideways and yaw only (runs with imu_tilt)')
    ap.add_argument('--refresh', action='store_true')
    ap.add_argument('--set', action='append', default=[], help='key=value for every ESKF setup')
    ap.add_argument('--wheelbase', type=float, default=GEO['wheelbase'])
    ap.add_argument('--track', type=float, default=GEO['track'],
                    help='front track (CARLA Microlino: 1.192)')
    ap.add_argument('--track-rear', type=float, default=0.0,
                    help='rear track, 0 = same as the front (CARLA Microlino: 0.722). '
                         'The old EKF has one track and gets the mean, as it had online.')
    ap.add_argument('--sensor-x', type=float, default=0.423, help='lidar x in base_footprint (CARLA: 1.25)')
    ap.add_argument('--no-plots', action='store_true')
    a = ap.parse_args()
    out = a.out or os.path.join(a.bag, 'analysis')
    os.makedirs(out, exist_ok=True)
    GEO.update(wheelbase=a.wheelbase, track=a.track, track_rear=a.track_rear)
    d = bagio.read(a.bag, refresh=a.refresh)
    print(f"bag: {len(d['imu'])} imu, {len(d['wheels'])} wheels, {len(d['gnss_fix'])} gnss, "
          f"{len(d['lio'])} lidar odometry, {len(d['cones_t'])} cone scans, {len(d['truth'])} truth")
    has_gnss = len(d['gnss_fix']) > 0
    has_lio = len(d['lio']) > 0
    results, save = {}, {}
    for name in a.configs.split(','):
        label, settings = CONFIGS[name]
        if settings is not None and ('gnss' in name and not has_gnss):
            continue
        if settings is not None and 'lio' in name and not has_lio:
            continue
        t0 = time.perf_counter()
        if settings is not None and a.set:
            settings = {**settings, **{k: float(v) for k, v in (kv.split('=') for kv in a.set)}}
        traj, log, ms, aligned = run_ekf6(d) if settings is None else run_eskf(d, settings, a.planar_lidar)
        slam_traj, landmarks = run_slam(d, traj, sensor_xy=(a.sensor_x, 0.0))
        m = metrics.evaluate(d, traj, slam_traj, landmarks, log)
        m.update(label=label, ms_per_imu=ms, gnss_aligned=aligned, wall_s=time.perf_counter() - t0)
        results[name] = m
        save[f'{name}_traj'], save[f'{name}_slam'], save[f'{name}_lm'] = traj, slam_traj, landmarks
        save[f'{name}_log'] = log
        print(f"{name:20s} odom final {m['odom']['final_error_m']:.2f} m "
              f"({m['odom']['drift_pct']:.2f} %), RPE10 {m['odom']['rpe10_rmse_m']:.3f} m, "
              f"v rmse {m['velocity']['vx_rmse']:.3f}/{m['velocity']['vy_rmse']:.3f} m/s, "
              f"map ATE {m['map']['ate_rmse_m']:.3f} m p95 {m['map']['ate_p95_m']:.3f} m")
    np.savez_compressed(os.path.join(out, 'replay.npz'), **save)
    with open(os.path.join(out, 'metrics.json'), 'w') as f:
        json.dump(results, f, indent=1, default=float)
    if not a.no_plots:
        import plots
        plots.make_all(d, save, results, out)
    print(f'wrote {out}')


if __name__ == '__main__':
    main()
