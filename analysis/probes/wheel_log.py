import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
b = sys.argv[1]; T = float(sys.argv[2])
d = bagio.read(b); z = np.load(b + '/analysis/replay.npz', allow_pickle=True)
t0 = d['truth'][0, 0]
log = z['eskf_iw_log']
names = ['fl', 'fr', 'rl', 'rr']
for k in range(4):
    rows = [r for r in log if r[0] == 'wheel' and r[4] == k and r[1] - t0 < T]
    ok = np.array([bool(r[2]) for r in rows]); nis = np.array([r[3] for r in rows], float)
    print(names[k], 'accepted %.2f' % ok.mean(), 'NIS median %.2f p95 %.1f' % (np.median(nis), np.percentile(nis, 95)))
resets = [r for r in log if r[0] == 'reset']
print('velocity resets', len(resets), [round(r[1] - t0, 1) for r in resets[:10]])
w = d['wheels']; tr = d['truth']
sel = (w[:, 0] - t0 > 5) & (w[:, 0] - t0 < 25)
vx = np.interp(w[sel, 0], tr[:, 0], tr[:, 4])
for k in range(4):
    print(names[k], 'wheel speed / truth vx: median %.3f' % np.median(w[sel, 1 + k] / np.maximum(vx, 0.5)))
