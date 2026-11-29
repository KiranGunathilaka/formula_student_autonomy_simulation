import sys
import time
import numpy as np
sys.path.insert(0, 'test')
import test_lidar_odometry as T
for name, W in (('flat', T.world(buildings=False, cones=False)), ('cones', T.world(buildings=False)),
                ('buildings', T.world())):
    outs = T.drive(W, n=6)
    o = outs[-1][0]
    cov = np.linalg.pinv(o['info'])
    sd = np.sqrt(np.abs(np.diag(cov)))
    errs = [np.r_[oo['delta'][:3, 3] - Tt[:3, 3]] for oo, Tt in outs[1:]]
    print(name, 'claimed sd x y z r p yaw:', np.round(sd, 5))
    print('   actual err x y z (last 5):', np.round(np.abs(np.array(errs)).max(axis=0), 4),
          'eig(scaled) sorted', np.round(np.sort(o['eigen']), 1), 'ms %.1f' % np.mean([oo['ms'] for oo, _ in outs[1:]]))
