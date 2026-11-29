import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
b = sys.argv[1]
d = bagio.read(b)
z = np.load(b + '/analysis/replay.npz', allow_pickle=True)
tr = d['truth']
for name in ('eskf_iw', 'eskf_lio'):
    tj = z[f'{name}_traj']
    t = tj[:, 0]
    vx_t = np.interp(t, tr[:, 0], tr[:, 4])
    e = tj[:, 4] - vx_t
    i = np.argmax(np.abs(e) > 0.3) if np.any(np.abs(e) > 0.3) else None
    print(name, 'first |vx err|>0.3 at t', None if i is None else round(t[i] - tr[0, 0], 2),
          'k at end', tj[-1, 11].round(4), 'k min/max', tj[:, 11].min().round(3), tj[:, 11].max().round(3))
    log = z[f'{name}_log']
    if i is not None:
        ti = t[i]
        near = [r for r in log if abs(r[1] - ti) < 1.0]
        kinds = {}
        for r in near:
            kinds.setdefault(r[0], [0, 0])[0 if r[2] else 1] += 1
        print('   updates within 1 s:', kinds)
        w = d['wheels']; j = np.searchsorted(w[:, 0], ti)
        print('   wheels around:', np.round(w[j - 3:j + 3, 1:6], 3).tolist())
        print('   truth vx around:', np.round(np.interp(w[j - 3:j + 3, 0], tr[:, 0], tr[:, 4]), 3).tolist())
        imu = d['imu']; k = np.searchsorted(imu[:, 0], ti)
        print('   imu around (gz, ax, ay, az):', np.round(imu[k - 2:k + 3, [3, 4, 5, 6]], 3).tolist())
