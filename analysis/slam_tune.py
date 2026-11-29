"""
Run the cone SLAM again on a finished replay with another odometry noise, to see how
much of the odometry's accuracy the map layer can use.

  python3 analysis/slam_tune.py <bag dir> [--sensor-x 1.25]

The SLAM's motion noise (2 % of the distance forward, 1 % sideways, 2 % of the turn and
0.0005 rad per m) was set for the old planar EKF.  The script compares it with a noise
sized to the ESKF (0.5 %, 0.5 %, 1 %, 0.0002 rad per m).
"""
import argparse
import json
import os

import numpy as np

import bagio
import metrics
import replay

TUNED = dict(odom_sigma_rel=(0.005, 0.005, 0.01), yaw_sigma_per_m=0.0002)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--sensor-x', type=float, default=0.423)
    a = ap.parse_args()
    d = bagio.read(a.bag)
    with np.load(os.path.join(a.bag, 'analysis', 'replay.npz'), allow_pickle=True) as z:
        save = {k: z[k] for k in z.files}
    out = {}
    for name in ('ekf6', 'eskf_iw', 'eskf_lio'):
        if f'{name}_traj' not in save:
            continue
        traj = save[f'{name}_traj']
        for label, kw in (('default', {}), ('tuned', TUNED)):
            st, lm = replay.run_slam(d, traj, sensor_xy=(a.sensor_x, 0.0), **kw)
            m = metrics.evaluate(d, traj, st, lm, np.zeros((0, 5), dtype=object))['map']
            out[f'{name}/{label}'] = m
            print(f"{name:9s} {label:8s} map pose RMS {m['ate_rmse_m']:.3f}  p95 {m['ate_p95_m']:.3f}")
    with open(os.path.join(a.bag, 'analysis', 'slam_tune.json'), 'w') as fh:
        json.dump(out, fh, indent=1, default=float)


if __name__ == '__main__':
    main()
