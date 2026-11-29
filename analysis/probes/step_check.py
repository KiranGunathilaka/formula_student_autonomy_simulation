"""How far does CARLA's clock advance per tick for a given fixed_delta_seconds?"""
import sys

import carla
import numpy as np

c = carla.Client('localhost', int(sys.argv[2]) if len(sys.argv) > 2 else 2000)
c.set_timeout(120)
w = c.get_world()
for dt in [float(v) for v in sys.argv[1].split(',')]:
    s = w.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, dt
    w.apply_settings(s)
    for _ in range(20):
        w.tick()
    ts = []
    for _ in range(400):
        w.tick()
        ts.append(w.get_snapshot().timestamp.elapsed_seconds)
    d = np.diff(ts)
    print(f'asked {dt}: step mean {d.mean():.5f} s, min {d.min():.5f}, max {d.max():.5f}; '
          f'ticks at twice the step {np.mean(d > 1.5 * dt):.0%}', flush=True)
s = w.get_settings()
s.synchronous_mode, s.fixed_delta_seconds = False, None
w.apply_settings(s)
