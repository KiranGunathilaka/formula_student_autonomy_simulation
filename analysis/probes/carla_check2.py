import sys, math
import numpy as np
sys.path.insert(0, '.')
import bagio
d = bagio.read(sys.argv[1], refresh=True)
tr, imu, w, od = d['truth'], d['imu'], d['wheels'], d['odom']
t = tr[:, 0]
L = 1.525
r = tr[:, 6]; vx = tr[:, 4]; vy = tr[:, 5]
vy_rear = vy - r * L / 2
mv = vx > 1.0
print('truth: vy at base median/p95 |.|: %.3f %.3f; vy at rear axle p95 |.|: %.3f, max %.3f' % (
    np.median(np.abs(vy[mv])), np.percentile(np.abs(vy[mv]), 95), np.percentile(np.abs(vy_rear[mv]), 95), np.abs(vy_rear[mv]).max()))
print('truth vy_rear vs r*vx corr %.3f' % np.corrcoef(vy_rear[mv], (r * vx)[mv])[0, 1])
# Online odometry vs truth: error growth, heading error
oy = np.interp(t, od[:, 0], np.unwrap(od[:, 3]))
ox = np.interp(t, od[:, 0], od[:, 1]); oyy = np.interp(t, od[:, 0], od[:, 2])
yaw_t = np.unwrap(tr[:, 3])
e_yaw = np.degrees((oy - yaw_t + np.pi) % (2 * np.pi) - np.pi)
e_pos = np.hypot(ox - tr[:, 1], oyy - tr[:, 2])
s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(tr[:, 1]), np.diff(tr[:, 2])))])
for frac in (0.05, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0):
    i = min(int(frac * (len(t) - 1)), len(t) - 1)
    print(f'  t {t[i]-t[0]:6.1f} s  dist {s[i]:6.1f} m  pos err {e_pos[i]:.2f} m  yaw err {e_yaw[i]:+.2f} deg  odom vx {np.interp(t[i], od[:,0], od[:,4]):.2f} truth vx {vx[i]:.2f}')
print('truth z range', round(tr[:, 0].min(), 1))
