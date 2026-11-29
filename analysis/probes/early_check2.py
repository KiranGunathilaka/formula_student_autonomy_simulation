import sys, math
import numpy as np
sys.path.insert(0, '.')
import bagio
b = sys.argv[1]; T = float(sys.argv[2])
d = bagio.read(b); z = np.load(sys.argv[3], allow_pickle=True)
tr = d['truth']; t0 = tr[0, 0]
for name in [n for n in ("ekf6", "eskf_iw", "eskf_lio") if n + "_traj" in z]:
    tj = z[f'{name}_traj']; sel = (tj[:, 0] - t0 < T) & (tj[:, 0] >= t0)
    tj = tj[sel]; t = tj[:, 0]
    vx = np.interp(t, tr[:, 0], tr[:, 4]); mv = vx > 1
    x = np.interp(t, tr[:, 0], tr[:, 1]); y = np.interp(t, tr[:, 0], tr[:, 2])
    yaw = np.interp(t, tr[:, 0], np.unwrap(tr[:, 3]))
    e = np.hypot(tj[:, 1] - x, tj[:, 2] - y)
    ey = np.degrees((tj[:, 3] - yaw + np.pi) % (2 * np.pi) - np.pi)
    s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    print(f'{name:9s} first {T:.0f} s ({s[-1]:.0f} m): vx bias {np.mean(tj[mv,4]-vx[mv]):+.3f} m/s, pos err end {e[-1]:.2f} m, yaw err end {ey[-1]:+.2f} deg, k {tj[-1,11]:.4f}')
