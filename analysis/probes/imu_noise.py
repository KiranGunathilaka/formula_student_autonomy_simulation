import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
for b in sys.argv[1:]:
    d = bagio.read(b); imu = d['imu']; tr = d['truth']
    t = imu[:, 0]
    vx = np.interp(t, tr[:, 0], tr[:, 4])
    r = np.interp(t, tr[:, 0], tr[:, 6])
    steady = (vx > 2.5) & (np.abs(r) < 0.02)
    ax = imu[steady, 4]; ay = imu[steady, 5]; az = imu[steady, 6]
    # true accel from truth speed
    ax_true = np.gradient(np.interp(t, tr[:, 0], tr[:, 4]), t)[steady]
    print(b.split('/')[-1], 'steady straight samples', steady.sum(),
          f'ax mean {ax.mean():+.3f} std {ax.std():.3f}  (true dv/dt mean {ax_true.mean():+.3f})  ay std {ay.std():.3f}  az mean {az.mean():.3f} std {az.std():.3f}')
    k = np.arange(len(ax)) // 20
    print('   ax std after 0.1 s averaging', np.std([ax[k == i].mean() for i in np.unique(k)]).round(3))
