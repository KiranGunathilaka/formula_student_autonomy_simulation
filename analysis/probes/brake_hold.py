"""Wheel speed of the braked Chrono ADS-DV at standstill, then a launch and a stop."""
import os, sys
import carla
import numpy as np
dt = 0.00625
base = os.path.expanduser('~/falcon_dev/falcon_autonomy/sim/carla_vehicle/chrono/')
veh = sys.argv[1]
c = carla.Client('localhost', 2000); c.set_timeout(300)
w = c.load_world('FalconFSUK')
s = w.get_settings(); s.synchronous_mode, s.fixed_delta_seconds = True, dt; w.apply_settings(s)
car = w.spawn_actor(w.get_blueprint_library().find('vehicle.falcon.adsdv'), carla.Transform(carla.Location(x=60, y=-40, z=0.3)))
for _ in range(int(1 / dt)): w.tick()
car.enable_chrono_physics(5000, 0.0005, veh, 'adsdv/ADSDV_Engine.json:adsdv/ADSDV_Transmission.json', 'adsdv/ADSDV_TMsimpleTire.json', base)
om = []
for k in range(int(3.5 / dt)):
    car.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0)); w.tick()
    if k * dt > 0.5:
        om.append([x.omega * 60 / (2 * np.pi) for x in car.get_telemetry_data().wheels[:4]])
om = np.abs(np.array(om))
print(f'{veh}: braked at standstill: wheel rpm max {om.max():.2f}, mean {om.mean():.3f}, share >= 1 rpm {np.mean(om >= 1.0) * 100:.0f} %')
for k in range(int(3 / dt)):
    car.apply_control(carla.VehicleControl(throttle=1.0)); w.tick()
v0 = car.get_velocity().length()
n = 0
while car.get_velocity().length() > 0.05 and n < int(4 / dt):
    car.apply_control(carla.VehicleControl(brake=1.0)); w.tick(); n += 1
print(f'  3 s full throttle: {v0:.2f} m/s; full brake to stop in {n * dt:.2f} s ({v0 / max(n * dt, 1e-3):.1f} m/s^2)')
car.destroy(); s.synchronous_mode, s.fixed_delta_seconds = False, None; w.apply_settings(s)
