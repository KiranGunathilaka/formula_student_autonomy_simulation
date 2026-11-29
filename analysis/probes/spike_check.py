import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
for b in sys.argv[1:]:
    d = bagio.read(b)
    imu, tr = d['imu'], d['truth']
    dt = np.diff(imu[:, 0])
    acc = np.linalg.norm(imu[:, 4:6], axis=1)
    big = np.where(acc > 30)[0]
    print(b.split('/')[-1], 'imu dt min/median/max', dt.min().round(4), np.median(dt).round(4), dt.max().round(4),
          '| |a_xy|>30:', len(big), 'max', acc.max().round(1), 'at t', (imu[big[:5], 0] - imu[0, 0]).round(2) if len(big) else '')
    tdt = np.diff(tr[:, 0]); v = np.hypot(tr[:, 4], tr[:, 5])
    print('   truth dt max', tdt.max().round(3), 'speed jumps >1 m/s per sample:', int((np.abs(np.diff(v)) > 1).sum()))
