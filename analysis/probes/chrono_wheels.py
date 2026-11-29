"""Scatter of the Chrono wheel speeds of the ADS-DV at a constant throttle (no speed
controller), for several Chrono substeps.  Prints the sample-to-sample spread of each
wheel's omega * r over the last 3 s of a straight cruise."""
import os
import sys

import carla
import numpy as np

dt = 0.00625
base = os.path.expanduser('~/falcon_dev/falcon_autonomy/sim/carla_vehicle/chrono/')
c = carla.Client('localhost', 2000)
c.set_timeout(300)
w = c.load_world('FalconFSUK')
s = w.get_settings()
s.synchronous_mode, s.fixed_delta_seconds = True, dt
w.apply_settings(s)
for sub in [float(v) for v in sys.argv[1].split(',')]:
    thr = float(sys.argv[2]) if len(sys.argv) > 2 else 0.12
    car = w.spawn_actor(w.get_blueprint_library().find('vehicle.falcon.adsdv'),
                        carla.Transform(carla.Location(x=60, y=-40, z=0.3)))
    for _ in range(int(1 / dt)):
        w.tick()
    car.enable_chrono_physics(5000, sub, 'adsdv/ADSDV_Vehicle.json',
                              'adsdv/ADSDV_Engine.json:adsdv/ADSDV_Transmission.json',
                              'adsdv/ADSDV_TMeasyTire.json', base)
    for _ in range(int(1 / dt)):
        w.tick()
    om = []
    for k in range(int(7 / dt)):
        car.apply_control(carla.VehicleControl(throttle=thr, steer=0.0, brake=0.0))
        w.tick()
        if k * dt > 4:
            om.append([abs(x.omega) * 0.256 for x in car.get_telemetry_data().wheels[:4]] + [car.get_velocity().length()])
    om = np.array(om)
    d = np.diff(om, axis=0)
    print(f'substep {sub}: speed {om[:, 4].mean():.2f} m/s; sample-to-sample wheel change rms FL FR RL RR '
          + ' '.join(f'{v:.3f}' for v in d[:, :4].std(axis=0)) + f' m/s; body speed change rms {d[:, 4].std():.4f}',
          flush=True)
    car.destroy()
    w.tick()
s.synchronous_mode, s.fixed_delta_seconds = False, None
w.apply_settings(s)
