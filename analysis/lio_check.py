"""Lidar odometry against the truth: error of each scan-to-scan motion, per direction,
and how it compares with the spread its information matrix claims.

  python3 analysis/lio_check.py <bag dir>
"""
import math
import sys

import numpy as np

import bagio


def truth_pose(tr, t):
    x = np.interp(t, tr[:, 0], tr[:, 1])
    y = np.interp(t, tr[:, 0], tr[:, 2])
    yaw = np.interp(t, tr[:, 0], np.unwrap(tr[:, 3]))
    return x, y, yaw


def main(bag):
    d = bagio.read(bag)
    tr = d['truth']
    rows = []
    for r in d['lio']:
        f = bagio.lio_fields(r)
        if not f['valid'] or f['t_prev'] <= 0:
            continue
        x0, y0, a0 = truth_pose(tr, f['t_prev'])
        x1, y1, a1 = truth_pose(tr, f['t'])
        c, s = math.cos(a0), math.sin(a0)
        dx, dy = c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0)
        dyaw_meas = math.atan2(f['dR'][1, 0], f['dR'][0, 0])
        e = np.array([f['dp'][0] - dx, f['dp'][1] - dy, (dyaw_meas - (a1 - a0) + math.pi) % (2 * math.pi) - math.pi])
        info = f['info']
        cov = np.linalg.pinv(info)
        sd = np.sqrt(np.maximum(np.diag(cov)[[0, 1, 5]], 0))
        rows.append((f['t'] - tr[0, 0], *e, *sd, f['points_used'], f['dropped'], f['fitness'], f['ms'],
                     math.hypot(dx, dy)))
    a = np.array(rows)
    print(f'{len(a)} valid scan motions')
    for k, name in enumerate(['forward x (m)', 'sideways y (m)', 'yaw (rad)']):
        e = a[:, 1 + k]
        print(f'{name:16s} error rms {np.sqrt(np.mean(e**2)):.4f}  p95 {np.percentile(np.abs(e),95):.4f}  '
              f'max {np.abs(e).max():.4f}  claimed sd median {np.median(a[:, 4 + k]):.2e}')
    print(f'points used median {np.median(a[:,7]):.0f}, dropped {np.median(a[:,8]):.0f}, '
          f'fitness {np.median(a[:,9]):.3f}, ms median {np.median(a[:,10]):.1f} p95 {np.percentile(a[:,10],95):.1f}')
    worst = np.argsort(-np.abs(a[:, 1]))[:8]
    print('worst forward errors (t, ex, ey, eyaw, step):')
    for i in worst:
        print(f'  {a[i,0]:7.2f}  {a[i,1]:+.3f} {a[i,2]:+.3f} {a[i,3]:+.4f}  {a[i,11]:.3f}')


if __name__ == '__main__':
    main(sys.argv[1])
