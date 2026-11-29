"""Wall time per tick and wheel-speed chatter of the Chrono ADS-DV for several Chrono
steps, with rendering on and off (no_rendering_mode), with the bridge's lidar.

    python speed_bench.py 0.00025,0.0005,0.001 [render|norender|both] [tyre json] [throttle]
    python speed_bench.py 0.0005 norender adsdv/ADSDV_TMsimpleTire.json 0.4

The car cruises at a constant throttle (0.12 gives about 0.75 m/s, 0.4 about 3.8 m/s).
For each step it prints the wall time per 6.25 ms tick and the RMS change of each
wheel's speed (omega * r) from one tick to the next over the last 3 s: the chatter
that made the ESKF reject wheel updates at long Chrono steps.
"""
import os
import sys
import time

import carla
import numpy as np

dt = 0.00625
base = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'chrono', '')
base = os.path.abspath(base) + '/'
subs = [float(v) for v in sys.argv[1].split(',')]
modes = {'render': [False], 'norender': [True], 'both': [False, True]}[sys.argv[2] if len(sys.argv) > 2 else 'both']
tire = sys.argv[3] if len(sys.argv) > 3 else 'adsdv/ADSDV_TMeasyTire.json'
thr = float(sys.argv[4]) if len(sys.argv) > 4 else 0.12
c = carla.Client('localhost', 2000)
c.set_timeout(300)
w = c.load_world('FalconFSUK')
lib = w.get_blueprint_library()
for norender in modes:
    s = w.get_settings()
    s.synchronous_mode, s.fixed_delta_seconds, s.no_rendering_mode = True, dt, norender
    w.apply_settings(s)
    for sub in subs:
        car = w.spawn_actor(lib.find('vehicle.falcon.adsdv'), carla.Transform(carla.Location(x=60, y=-40, z=0.3)))
        lb = lib.find('sensor.lidar.ray_cast')
        for k, v in (('channels', '64'), ('range', '200'), ('points_per_second', '1200000'),
                     ('rotation_frequency', '10'), ('horizontal_fov', '120'), ('upper_fov', '10'),
                     ('lower_fov', '-10'), ('sensor_tick', '0.0')):
            lb.set_attribute(k, v)
        lid = w.spawn_actor(lb, carla.Transform(carla.Location(x=0.4, z=1.1)), attach_to=car)
        n_pts = []
        lid.listen(lambda m: n_pts.append(len(m)))
        for _ in range(int(0.5 / dt)):
            w.tick()
        car.enable_chrono_physics(5000, sub, 'adsdv/ADSDV_Vehicle.json',
                                  'adsdv/ADSDV_Engine.json:adsdv/ADSDV_Transmission.json',
                                  tire, base)
        for _ in range(int(0.5 / dt)):
            w.tick()
        om, walls = [], []
        for k in range(int(6 / dt)):
            car.apply_control(carla.VehicleControl(throttle=thr, steer=0.0, brake=0.0))
            t0 = time.perf_counter()
            w.tick()
            walls.append(time.perf_counter() - t0)
            if k * dt > 3:
                om.append([abs(x.omega) * 0.256 for x in car.get_telemetry_data().wheels[:4]] + [car.get_velocity().length()])
        om = np.array(om)
        d = np.diff(om, axis=0)
        wl = np.array(walls) * 1e3
        print(f'{tire.split("/")[-1][6:-9]:8s} thr {thr}: substep {sub * 1e3:.2f} ms: tick wall {wl.mean():.1f} ms '
              f'(p95 {np.percentile(wl, 95):.1f}) = {dt * 1e3 / wl.mean():.2f}x real time; speed {om[:, 4].mean():.2f} m/s; '
              f'wheel change rms per tick ' + ' '.join(f'{v:.3f}' for v in d[:, :4].std(axis=0)) +
              f' m/s; lidar pts/tick {np.mean(n_pts):.0f}', flush=True)
        lid.stop()
        lid.destroy()
        car.destroy()
        w.tick()
s = w.get_settings()
s.synchronous_mode, s.fixed_delta_seconds, s.no_rendering_mode = False, None, False
w.apply_settings(s)
