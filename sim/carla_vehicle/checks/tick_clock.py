"""How far does CARLA's clock advance per tick for a given fixed_delta_seconds?

    python tick_clock.py 0.005,0.00625,0.01 [port] [--bridge] [--car [--lidar]]

Prints the mean, smallest and largest step of the world clock over 400 ticks.  With
the bridge's earlier substepping settings (max_substep_delta_time equal to a 5 ms
tick) the recorded PhysX runs advanced 10 ms per tick; this script with CARLA's
default substepping shows exact steps.  Check here before trusting a tick length."""
import sys

import carla
import numpy as np

bridge = '--bridge' in sys.argv          # the bridge's substepping settings
car = '--car' in sys.argv                # with a PhysX ADS-DV and an IMU, as in a run
lidar = '--lidar' in sys.argv            # and the bridge's lidar on the car
args = [v for v in sys.argv[1:] if not v.startswith('--')]
c = carla.Client('localhost', int(args[1]) if len(args) > 1 else 2000)
c.set_timeout(120)
w = c.get_world()
actors = []
if car:
    lib = w.get_blueprint_library()
    v = w.spawn_actor(lib.find('vehicle.falcon.adsdv'), carla.Transform(carla.Location(x=60, y=-40, z=0.3)))
    imu = w.spawn_actor(lib.find('sensor.other.imu'), carla.Transform(), attach_to=v)
    imu.listen(lambda m: None)
    actors = [imu, v]
    if lidar:
        lb = lib.find('sensor.lidar.ray_cast')
        for k, val in (('channels', '64'), ('range', '200'), ('points_per_second', '1200000'),
                       ('rotation_frequency', '10'), ('horizontal_fov', '120'), ('upper_fov', '10'),
                       ('lower_fov', '-10'), ('sensor_tick', '0.0')):
            lb.set_attribute(k, val)
        ld = w.spawn_actor(lb, carla.Transform(carla.Location(x=0.4, z=1.1)), attach_to=v)
        ld.listen(lambda m: None)
        actors.insert(0, ld)
for dt in [float(v) for v in args[0].split(',')]:
    s = w.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds = True, dt
    if bridge:
        s.substepping, s.max_substep_delta_time, s.max_substeps = True, min(0.01, dt), 10
    w.apply_settings(s)
    for _ in range(20):
        w.tick()
    ts = []
    for _ in range(400):
        w.tick()
        ts.append(w.get_snapshot().timestamp.elapsed_seconds)
    d = np.diff(ts)
    print(f'{"bridge settings" if bridge else "CARLA defaults"}{", car" if car else ""}{", lidar" if lidar else ""}: asked {dt}: step mean {d.mean():.5f} s, min {d.min():.5f}, max {d.max():.5f}; '
          f'ticks at twice the step {np.mean(d > 1.5 * dt):.0%}', flush=True)
for a in actors:
    a.destroy()
s = w.get_settings()
s.synchronous_mode, s.fixed_delta_seconds = False, None
w.apply_settings(s)
