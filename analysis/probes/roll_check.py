import sys, math
import numpy as np
sys.path.insert(0, '.')
import bagio
for b in sys.argv[1:]:
    d = bagio.read(b); tr = d['truth']; imu = d['imu']
    t = tr[:, 0]; vx, vy, r = tr[:, 4], tr[:, 5], tr[:, 6]
    dvy = np.gradient(vy, t); dvx = np.gradient(vx, t)
    ay_kin = dvy + r * vx; ax_kin = dvx - r * vy
    fy = np.interp(t, imu[:, 0], imu[:, 5]); fx = np.interp(t, imu[:, 0], imu[:, 4])
    mv = (vx > 1.5) & (np.abs(r) > 0.1)
    res = fy - ay_kin
    print(b.split('/')[-1], f'corners: fy - (dvy/dt + r vx): median {np.median(res[mv]):+.3f}, corr with ay {np.corrcoef(res[mv], ay_kin[mv])[0,1]:+.3f}, '
          f'slope {np.polyfit(ay_kin[mv], res[mv], 1)[0]:+.3f} -> implied roll per g {math.degrees(np.polyfit(ay_kin[mv], res[mv], 1)[0]):+.2f} deg/g ; '
          f'fx - kin median {np.median((fx - ax_kin)[vx > 1.5]):+.3f}')
