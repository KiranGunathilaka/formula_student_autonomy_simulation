"""Calibrate info_scale of the lidar odometry from recorded runs with the truth.

For every valid scan motion the script splits the reported information into its
eigen-directions (rotation scaled by 10 m), keeps those with a spread under 5 cm, and
normalises the true error along each kept direction by its claimed spread.  If the
information were right, the squared normalised errors would follow a chi-square with one
degree of freedom (median 0.455).  The script prints the scale that makes the median
right, per run and pooled.

  python3 analysis/lio_calibrate.py <bag dir> [<bag dir> ...]
"""
import math
import sys

import numpy as np

import bagio

S = np.diag([1, 1, 1, 10.0, 10.0, 10.0])
SINV = np.linalg.inv(S)


def rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def so3_log(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    a = math.acos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return 0.5 * w if a < 1e-8 else a / (2 * math.sin(a)) * w


def normalised(bag, keep_sigma=0.05):
    d = bagio.read(bag)
    tr = d['truth']
    yaw_u = np.unwrap(tr[:, 3])
    out, dims = [], []
    for r in d['lio']:
        f = bagio.lio_fields(r)
        if not f['valid'] or f['t_prev'] <= tr[0, 0] or f['t'] > tr[-1, 0]:
            continue
        x0, y0, a0 = (np.interp(f['t_prev'], tr[:, 0], c) for c in (tr[:, 1], tr[:, 2], yaw_u))
        x1, y1, a1 = (np.interp(f['t'], tr[:, 0], c) for c in (tr[:, 1], tr[:, 2], yaw_u))
        c, s = math.cos(a0), math.sin(a0)
        dp_true = np.array([c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0), 0.0])
        r6 = np.concatenate([f['dp'] - dp_true, so3_log(rz(a1 - a0).T @ f['dR'])])
        info_s = SINV @ f['info'] @ SINV
        lam, U = np.linalg.eigh(0.5 * (info_s + info_s.T))
        keep = lam > 1.0 / keep_sigma ** 2
        dims.append(int(keep.sum()))
        for j in np.where(keep)[0]:
            out.append((U[:, j] @ (S @ r6)) * math.sqrt(lam[j]))
    return np.array(out), np.array(dims)


def per_direction(bag):
    """True errors of forward, sideways and yaw against the claimed marginal spreads."""
    d = bagio.read(bag)
    tr = d['truth']
    yaw_u = np.unwrap(tr[:, 3])
    rat = []
    for r in d['lio']:
        f = bagio.lio_fields(r)
        if not f['valid'] or f['t_prev'] <= tr[0, 0] or f['t'] > tr[-1, 0]:
            continue
        x0, y0, a0 = (np.interp(f['t_prev'], tr[:, 0], c) for c in (tr[:, 1], tr[:, 2], yaw_u))
        x1, y1, a1 = (np.interp(f['t'], tr[:, 0], c) for c in (tr[:, 1], tr[:, 2], yaw_u))
        c, s = math.cos(a0), math.sin(a0)
        e = np.array([f['dp'][0] - (c * (x1 - x0) + s * (y1 - y0)),
                      f['dp'][1] - (-s * (x1 - x0) + c * (y1 - y0)),
                      (math.atan2(f['dR'][1, 0], f['dR'][0, 0]) - (a1 - a0) + math.pi) % (2 * math.pi) - math.pi])
        sd = np.sqrt(np.abs(np.diag(np.linalg.pinv(f['info']))[[0, 1, 5]]))
        ok = sd < np.array([0.05, 0.05, 0.005])     # only directions the filter would use
        rat.append(np.where(ok, e / np.maximum(sd, 1e-9), np.nan))
    rat = np.array(rat)
    out = []
    for k, n in enumerate(['forward', 'sideways', 'yaw']):
        z = rat[:, k][np.isfinite(rat[:, k])]
        out.append((n, len(z), float(np.median(z ** 2)) if len(z) else float('nan')))
    return out


def main(bags):
    for b in bags:
        for n, cnt, med in per_direction(b):
            print(f'  {b.split("/")[-1]} {n:9s}: {cnt:5d} used, median z^2 {med:.3g} -> scale {0.455 / med if med == med else float("nan"):.3g}')
    pooled = []
    for b in bags:
        z, dims = normalised(b)
        pooled.append(z)
        med = np.median(z ** 2) if len(z) else float('nan')
        print(f'{b}: {len(dims)} scans, kept dims mean {dims.mean():.2f}, '
              f'median z^2 {med:.3g} -> info_scale {0.455 / med:.3g}')
    z = np.concatenate(pooled)
    med = np.median(z ** 2)
    print(f'pooled: median z^2 {med:.3g} -> info_scale {0.455 / med:.3g}; '
          f'share |z| < 3 after scaling: {np.mean(np.abs(z) * math.sqrt(0.455 / med) < 3):.3f}')


if __name__ == '__main__':
    main(sys.argv[1:])
