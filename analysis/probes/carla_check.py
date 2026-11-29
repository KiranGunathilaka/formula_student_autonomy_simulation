import sys, math
import numpy as np
sys.path.insert(0, '.')
import bagio
d = bagio.read(sys.argv[1])
tr, imu, w = d['truth'], d['imu'], d['wheels']
yaw = np.unwrap(tr[:, 3]); t = tr[:, 0]
dyaw = np.gradient(yaw, t)
gz = np.interp(t, imu[:, 0], imu[:, 3])
mv = np.abs(dyaw) > 0.05
print('yaw rate: truth d(yaw)/dt vs gyro z: corr %.3f, ratio median %.3f' % (np.corrcoef(dyaw[mv], gz[mv])[0, 1], np.median(gz[mv] / dyaw[mv])))
print('truth twist r vs d(yaw)/dt ratio median %.3f' % np.median(tr[mv, 6] / dyaw[mv]))
vx = np.hypot(np.gradient(tr[:, 1], t), np.gradient(tr[:, 2], t))
print('truth vx vs speed from positions ratio median %.3f' % np.median(tr[vx > 1, 4] / vx[vx > 1]))
fw = np.interp(t, w[:, 0], 0.5 * (w[:, 1] + w[:, 2]))
print('front wheel speed / truth vx median %.3f' % np.median(fw[tr[:, 4] > 1] / tr[tr[:, 4] > 1, 4]))
st = np.interp(t, w[:, 0], w[:, 5])
L = 1.525
kin = np.where(tr[:, 4] > 1, tr[:, 4] * np.tan(st) / L, np.nan)
ok = np.isfinite(kin) & mv
print('steer-kinematic yaw rate / d(yaw)/dt median %.3f, corr %.3f' % (np.median(kin[ok] / dyaw[ok]), np.corrcoef(kin[ok], dyaw[ok])[0, 1]))
ax = np.interp(t, imu[:, 0], imu[:, 4]); ay = np.interp(t, imu[:, 0], imu[:, 5])
print('ay vs r*vx: ratio median %.3f' % np.median(ay[mv & (tr[:, 4] > 1)] / (dyaw * tr[:, 4])[mv & (tr[:, 4] > 1)]))
