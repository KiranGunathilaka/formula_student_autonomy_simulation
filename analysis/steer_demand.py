"""
How much steering the car needs against its lateral acceleration, from recorded laps.

  python3 analysis/steer_demand.py <bag dir> [<bag dir> ...] [--wheelbase 1.53]

For every sample of steady cornering (forward speed above 2.5 m/s, speed changing by
less than 0.8 m/s^2, steering moving by less than 0.15 rad/s, steering above 2 deg) it
compares the steering angle the car reported on CAN with the kinematic angle for the
true turn radius, atan(L / R), R = v_x / yaw rate.  The difference is the steering
that the tyres' slip angles take.  It prints that difference per 1 m/s^2 band of
lateral acceleration, and the true turn radius of the samples at full lock (21 deg).
"""

import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bagio  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--wheelbase', type=float, default=1.53)
    ap.add_argument('--full-lock-deg', type=float, default=20.9)
    a = ap.parse_args()
    D, A, R = [], [], []
    for bag in a.bags:
        d = bagio.read(bag)
        tr, w = np.asarray(d['truth']), np.asarray(d['wheels'])
        t, vx, r = tr[:, 0], tr[:, 4], tr[:, 6]
        st = np.interp(t, w[:, 0], w[:, 5])
        ok = (vx > 2.5) & (np.abs(np.gradient(vx, t)) < 0.8) & (np.abs(np.gradient(st, t)) < 0.15) \
            & (np.abs(st) > np.radians(2.0)) & (np.abs(r) > 1e-3)
        D.append(np.abs(st[ok]))
        A.append(np.abs(vx[ok] * r[ok]))
        R.append(np.abs(vx[ok] / r[ok]))
    D, A, R = map(np.concatenate, (D, A, R))
    extra = np.degrees(D - np.arctan(a.wheelbase / R))
    full = D > np.radians(a.full_lock_deg)
    print(f'{len(D)} samples of steady cornering from {len(a.bags)} laps')
    print('lateral acc. (m/s^2)  samples  steering above kinematic (deg, median)  full-lock samples  radius at full lock (m, median)')
    for lo in np.arange(0.0, 9.0, 1.0):
        m = (A >= lo) & (A < lo + 1)
        if m.sum() < 20:
            continue
        f = m & full
        rad = f'{np.median(R[f]):.2f}' if f.sum() >= 5 else '--'
        print(f'{lo:4.0f} to {lo + 1:.0f}            {m.sum():6d}  {np.median(extra[m]):6.2f}'
              f'                                  {f.sum():5d}              {rad}')
    print(f'kinematic radius of the rear axle at full lock: {a.wheelbase / np.tan(np.radians(21.0)):.2f} m')


if __name__ == '__main__':
    main()
