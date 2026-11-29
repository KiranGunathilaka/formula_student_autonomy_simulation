import math, sys
import numpy as np
sys.path.insert(0, '.')
import bagio
d = bagio.read(sys.argv[1])
tr = d['truth']; yu = np.unwrap(tr[:, 3])
rows = []
for r in d['lio']:
    f = bagio.lio_fields(r)
    if not f['valid'] or f['t_prev'] <= tr[0, 0]:
        continue
    x0, y0, a0 = (np.interp(f['t_prev'], tr[:, 0], c) for c in (tr[:, 1], tr[:, 2], yu))
    x1, y1, a1 = (np.interp(f['t'], tr[:, 0], c) for c in (tr[:, 1], tr[:, 2], yu))
    c, s = math.cos(a0), math.sin(a0)
    dx = c * (x1 - x0) + s * (y1 - y0)
    rows.append((dx, f['dp'][0], f['t'] - f['t_prev']))
a = np.array(rows)
print('n', len(a), 'true step median', np.median(a[:, 0]).round(3), 'measured median', np.median(a[:, 1]).round(3),
      'ratio median', np.median(a[:, 1] / np.maximum(a[:, 0], 1e-3)).round(3), 'dt median', np.median(a[:, 2]).round(3))
fit = np.polyfit(a[:, 0], a[:, 1], 1)
print('measured = %.3f * true + %.3f' % tuple(fit))
