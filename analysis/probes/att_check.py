import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
b = sys.argv[1]
d = bagio.read(b); z = np.load(b + '/analysis/replay.npz', allow_pickle=True)
t0 = d['truth'][0, 0]; tr = d['truth']
tj = z['eskf_iw_traj']
for T in (1, 2, 3, 5, 8, 12, 16, 20, 25):
    i = np.searchsorted(tj[:, 0] - t0, T)
    vx = np.interp(tj[i, 0], tr[:, 0], tr[:, 4])
    print(f't {T:4.1f}  roll {np.degrees(tj[i,12]):+6.2f}  pitch {np.degrees(tj[i,13]):+6.2f} deg  k {tj[i,11]:.4f}  vx est {tj[i,4]:.3f} truth {vx:.3f}  bgz {tj[i,14]:+.5f}')
imu = d['imu']
print('imu first samples (gx gy gz ax ay az):', np.round(imu[:3, 1:7], 3).tolist())
print('imu mean first 0.5 s:', np.round(imu[:100, 1:7].mean(axis=0), 4).tolist())
w = d['wheels']; print('first wheel msgs t-t0:', np.round(w[:3, 0] - t0, 3).tolist(), 'speeds', np.round(w[:3, 1:5], 3).tolist())
print('first moving wheel at', round(w[np.argmax(w[:, 1] > 0.05), 0] - t0, 3))
