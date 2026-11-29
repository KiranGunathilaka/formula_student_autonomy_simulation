"""
Where the odometry's error comes from at speed: the estimator's speed against the truth,
and each wheel's reading against the true speed at that wheel, from recorded runs.

  python3 analysis/odom_at_speed.py <bag dir> [<bag dir> ...]
      [--wheelbase 1.53 --track 1.2 --rear-axle 0.765]

For every bag it prints:
  - the forward and sideways speed error of /localization/odom against the truth, by
    band of lateral acceleration, and while braking (a_x < -2 m/s^2) or accelerating;
  - the true sideways speed of the rear axle centre in each band (the no-side-slip rule
    assumes it is zero);
  - each wheel's rolling-speed error (the CAN reading against the true speed of that
    wheel centre along the wheel's heading), on straights and in corners;
  - the wheel scale the estimator learned (from its last status message).
"""

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bagio  # noqa: E402


def report(bag, L, track, rr):
    d = bagio.read(bag)
    tr, od, w = np.asarray(d['truth']), np.asarray(d['odom']), np.asarray(d['wheels'])
    t, vx, vy, r = tr[:, 0], tr[:, 4], tr[:, 5], tr[:, 6]
    ovx, ovy = np.interp(t, od[:, 0], od[:, 4]), np.interp(t, od[:, 0], od[:, 5])
    ax, ay = np.gradient(vx, t), vx * r
    vy_rear = vy - rr * r
    mv = vx > 1.0
    print(f'== {os.path.basename(os.path.normpath(bag))}')
    print('  |a_y| (m/s^2)  samples  v_x error (est - true)   v_y error   true rear-axle side speed')
    for lo, hi in ((0, 1), (1, 3), (3, 5), (5, 9)):
        m = mv & (np.abs(ay) >= lo) & (np.abs(ay) < hi)
        if m.sum() < 20:
            continue
        print(f'  {lo} to {hi}         {m.sum():6d}  {np.mean(ovx[m] - vx[m]):+.3f} m/s ({100 * np.mean((ovx[m] - vx[m]) / vx[m]):+.2f} %)'
              f'   {np.mean(ovy[m] - vy[m]):+.3f} m/s   {np.mean(np.abs(vy_rear[m])):.3f} m/s')
    for lab, m in (('braking, a_x < -2', mv & (ax < -2)), ('accelerating, a_x > 1', mv & (ax > 1))):
        if m.sum() >= 20:
            print(f'  {lab:22s} v_x error {np.mean(ovx[m] - vx[m]):+.3f} m/s ({m.sum()} samples)')
    wt, st = w[:, 0], w[:, 5]
    T, V, RZ = np.interp(wt, t, vx), np.interp(wt, t, vy), np.interp(wt, t, r)
    AY = T * RZ
    for k, (name, px, py) in enumerate((('front left', L - rr, track / 2), ('front right', L - rr, -track / 2),
                                        ('rear left', -rr, track / 2), ('rear right', -rr, -track / 2))):
        ux, uy = T - RZ * py, V + RZ * px
        a = st if k < 2 else 0.0
        roll = ux * np.cos(a) + uy * np.sin(a)
        e = (w[:, 1 + k] - roll) / np.maximum(roll, 0.1)
        straight, corner = (T > 1.0) & (np.abs(AY) < 1), (T > 1.0) & (np.abs(AY) > 3)
        c = f'{100 * np.mean(e[corner]):+.2f} %' if corner.sum() >= 20 else '--'
        print(f'  wheel {name:11s}: reads {100 * np.mean(e[straight]):+.2f} % on straights, {c} in corners')
    if len(d['status']):
        s = json.loads(d['status'][-1])
        print(f"  learned wheel scale {s.get('wheel_scale')}; lidar accepted/rejected {s.get('stats', {}).get('lidar')}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--wheelbase', type=float, default=1.53)
    ap.add_argument('--track', type=float, default=1.2)
    ap.add_argument('--rear-axle', type=float, default=0.765, help='base_footprint to rear axle (m)')
    a = ap.parse_args()
    for b in a.bags:
        report(b, a.wheelbase, a.track, a.rear_axle)


if __name__ == '__main__':
    main()
