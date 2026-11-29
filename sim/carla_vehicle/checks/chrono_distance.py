"""Does CARLA move a Chrono car as far as Chrono says?

Cruises at about 5 m/s and compares the actor's displacement per tick with the Chrono
speed.  In this CARLA build the ratio was 2.0 at ticks of 0.005, 0.01, 0.02, 0.03 and
0.04 s and 1.0 at 0.004, 0.00625, 0.008, 0.0125, 0.025, 0.034 and 0.05 s, for the
ADS-DV and for Chrono's own sedan, while the world clock advanced by exactly the tick
(tick_clock.py).  The bridge checks the same ratio in every run (_check_chrono).

    python chrono_distance.py [--car adsdv|sedan] [--dt 0.00625] [--substep 0.0005]
"""
import argparse
import os

import carla
import numpy as np

here = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument('--car', default='adsdv', choices=('adsdv', 'sedan'))
ap.add_argument('--dt', type=float, default=0.00625)
ap.add_argument('--substep', type=float, default=0.0005)
ap.add_argument('--chrono-data', default=os.path.expanduser('~/chrono/data/vehicle/'),
                help="Chrono's vehicle data folder (for --car sedan)")
a = ap.parse_args()
if a.car == 'adsdv':
    base = os.path.join(here, '..', 'chrono', '')
    files = ('adsdv/ADSDV_Vehicle.json', 'adsdv/ADSDV_Engine.json:adsdv/ADSDV_Transmission.json',
             'adsdv/ADSDV_TMsimpleTire.json')
    bp = 'vehicle.falcon.adsdv'
else:
    base = os.path.join(a.chrono_data, '')
    files = ('sedan/vehicle/Sedan_Vehicle.json',
             'sedan/powertrain/Sedan_EngineSimpleMap.json:sedan/powertrain/Sedan_AutomaticTransmissionSimpleMap.json',
             'sedan/tire/Sedan_TMeasyTire.json')
    bp = 'vehicle.micro.microlino'
c = carla.Client('localhost', 2000)
c.set_timeout(300)
w = c.load_world('FalconFSUK')
s = w.get_settings()
s.synchronous_mode, s.fixed_delta_seconds = True, a.dt
w.apply_settings(s)
car = w.spawn_actor(w.get_blueprint_library().find(bp), carla.Transform(carla.Location(x=60, y=-40, z=0.3)))
for _ in range(int(1 / a.dt)):
    w.tick()
car.enable_chrono_physics(5000, a.substep, files[0], files[1], files[2], os.path.abspath(base) + '/')
for _ in range(int(1.5 / a.dt)):
    w.tick()
rows, prev = [], None
for k in range(int(12 / a.dt)):
    u = 0.5 * (5.0 - car.get_velocity().length())
    car.apply_control(carla.VehicleControl(throttle=max(0.0, min(1.0, u)), brake=max(0.0, -u)))
    frame = w.tick()
    snap = w.get_snapshot()
    loc = car.get_location()
    if prev is not None and k * a.dt > 6:
        rows.append((loc.distance(prev[0]) / a.dt, car.get_velocity().length(),
                     snap.timestamp.elapsed_seconds - prev[1], frame - prev[2]))
    prev = (loc, snap.timestamp.elapsed_seconds, frame)
r = np.array(rows)
print(f'{a.car} dt {a.dt} s, Chrono step {a.substep} s: speed from displacement {r[:, 0].mean():.2f} m/s, '
      f'Chrono speed {r[:, 1].mean():.2f} m/s, ratio {r[:, 0].mean() / r[:, 1].mean():.3f} (1.000 is right); '
      f'clock step {r[:, 2].mean() * 1e3:.2f} ms, frames per tick() {r[:, 3].mean():.2f}')
car.destroy()
s.synchronous_mode, s.fixed_delta_seconds = False, None
w.apply_settings(s)
