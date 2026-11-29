"""LO scan motion against truth, scan by scan (forward step, sideways, yaw)."""
import math, sys
import numpy as np
sys.path.insert(0, '.')
import bagio
d = bagio.read(sys.argv[1]); tr = d['truth']; T0 = tr[0, 0]
def pose(t):
    return (np.interp(t, tr[:, 0], tr[:, 1]), np.interp(t, tr[:, 0], tr[:, 2]),
            np.interp(t, tr[:, 0], np.unwrap(tr[:, 3])))
rows = []
for r in d['lio']:
    f = bagio.lio_fields(r)
    if f['t_prev'] <= 0:
        continue
    x0, y0, a0 = pose(f['t_prev']); x1, y1, a1 = pose(f['t'])
    c, s = math.cos(a0), math.sin(a0)
    fw, sd = c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0)
    yaw_lo = math.atan2(f['dR'][1, 0], f['dR'][0, 0])
    rows.append((f['t'] - T0, f['t'] - f['t_prev'], fw, f['dp'][0], sd, f['dp'][1], a1 - a0, yaw_lo, f['valid'],
                 *[f.get(k, np.nan) for k in ('fitness', 'inliers')]))
a = np.array(rows, float)
print('keys', list(bagio.lio_fields(d['lio'][5]).keys()))
print('  t      dt    fw_true fw_lo   sd_true sd_lo  yaw_true yaw_lo valid fitness inliers')
for r in a[::12][:45]:
    print(' '.join(f'{x:7.3f}' for x in r))
v = a[:, 8] > 0
for lag in (-2, -1, 0, 1, 2):
    e = a[v, 3] - np.roll(a[:, 2], lag)[v]
    print(f'lag {lag:+d} scans: forward error rms {np.sqrt(np.mean(e[5:-5] ** 2)):.3f}')
