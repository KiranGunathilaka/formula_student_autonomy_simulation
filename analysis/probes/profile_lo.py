import cProfile
import pstats
import sys
import time
import numpy as np
sys.path.insert(0, 'test')
import test_lidar_odometry as T
from falcon_localization import lidar_odometry as L

rng = np.random.default_rng(0)
W = T.world()
# Densify to an ATX-like scan size (~380k points before thinning).
W = np.vstack([W + rng.normal(0, 0.05, W.shape) for _ in range(6)])
lo = L.LidarOdometry(num_threads=int(sys.argv[1]) if len(sys.argv) > 1 else 4)
scans = [T.scan(W, k * 0.5, 0.0, 0.0) for k in range(8)]
print('points per scan', len(scans[0]))
lo.process(0.0, scans[0])
pr = cProfile.Profile()
t0 = time.perf_counter()
pr.enable()
for k in range(1, 8):
    d = np.eye(4); d[0, 3] = 0.5
    lo.process(k * 0.1, scans[k], d)
pr.disable()
print('ms per scan', (time.perf_counter() - t0) / 7 * 1e3)
pstats.Stats(pr).sort_stats('cumulative').print_stats(14)
