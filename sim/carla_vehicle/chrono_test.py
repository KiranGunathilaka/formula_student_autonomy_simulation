#!/usr/bin/env python3
"""Check the ADS-DV under Project Chrono in a running CARLA server (editor game mode).

    python3 chrono_test.py [--base ~/falcon_dev/falcon_autonomy/sim/carla_vehicle/chrono/]

Loads the Falcon map, spawns vehicle.falcon.adsdv, hands it to Chrono and prints:
the ride height and attitude at rest, the speed after 1, 3 and 5 s at full throttle
(a simple model of the specification gives 2.5, 7.5 and 11 m/s), the braking
deceleration, and a steady full-lock turn at 4 m/s (wheel angles, radius, tyre
telemetry).  The server reads the model files, so --base is a path on its machine.
"""
import argparse
import math
import os

import carla

ap = argparse.ArgumentParser()
ap.add_argument('--host', default='localhost')
ap.add_argument('--port', type=int, default=2000)
ap.add_argument('--base', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'chrono', ''))
ap.add_argument('--dt', type=float, default=0.00625)
ap.add_argument('--substep', type=float, default=0.0005, help='Chrono step inside each CARLA tick (s)')
ap.add_argument('--tire', default='adsdv/ADSDV_TMsimpleTire.json')
a = ap.parse_args()

client = carla.Client(a.host, a.port)
client.set_timeout(300.0)
world = client.load_world('FalconFSUK')
s = world.get_settings()
s.synchronous_mode, s.fixed_delta_seconds = True, a.dt
world.apply_settings(s)
bp = world.get_blueprint_library().find('vehicle.falcon.adsdv')
car = world.spawn_actor(bp, carla.Transform(carla.Location(x=60.0, y=-40.0, z=0.3), carla.Rotation(yaw=0.0)))
n = lambda sec: int(round(sec / a.dt))  # noqa: E731
for _ in range(n(1.0)):
    world.tick()
z_physx = car.get_location().z
car.enable_chrono_physics(5000, a.substep, 'adsdv/ADSDV_Vehicle.json',
                          'adsdv/ADSDV_Engine.json:adsdv/ADSDV_Transmission.json',
                          a.tire, os.path.join(os.path.expanduser(a.base), ''))
for _ in range(n(1.5)):
    world.tick()
tf = car.get_transform()
print(f'at rest: z {tf.location.z:.3f} m (PhysX {z_physx:.3f}), pitch {tf.rotation.pitch:+.2f} deg, '
      f'roll {tf.rotation.roll:+.2f} deg')


_chk = {'d': 0.0, 'v': 0.0, 'prev': None}


def speed():
    return car.get_velocity().length()


def tick():
    world.tick()
    loc = car.get_location()
    if _chk['prev'] is not None:
        _chk['d'] += loc.distance(_chk['prev'])
        _chk['v'] += speed() * a.dt
    _chk['prev'] = loc


def steer_deg():
    return [car.get_wheel_steer_angle(getattr(carla.VehicleWheelLocation, w)) for w in ('FL_Wheel', 'FR_Wheel')]


# Full throttle from standstill.
t, marks, x0 = 0.0, {}, car.get_location()
prev = x0
while t < 5.0 + 1e-9:
    car.apply_control(carla.VehicleControl(throttle=1.0, steer=0.0, brake=0.0))
    tick()
    t += a.dt
    for m in (1.0, 3.0, 5.0):
        if abs(t - m) < a.dt / 2:
            marks[m] = speed()
    if abs(t / 0.5 - round(t / 0.5)) < a.dt / 1.0 and round(t / 0.5) > 0 and abs(t - round(t / 0.5) * 0.5) < a.dt / 2:
        loc = car.get_location()
        tel = car.get_telemetry_data()
        print(f'  t {t:.1f} s: speed {speed():.2f} m/s, from position {loc.distance(prev) / 0.5:.2f} m/s, '
              f'motor {tel.engine_rpm:.0f} rpm, rear wheel {abs(tel.wheels[2].omega):.1f} rad/s, gear {tel.gear}')
        prev = loc
tf = car.get_transform()
print('full throttle: ' + ', '.join(f'{m:.0f} s {v:.1f} m/s' for m, v in marks.items()) +
      f'; pitch under power {tf.rotation.pitch:+.2f} deg; {car.get_location().distance(x0):.1f} m')
# Brake from that speed.
v0, t = speed(), 0.0
while speed() > 0.3 and t < 10:
    car.apply_control(carla.VehicleControl(throttle=0.0, steer=0.0, brake=1.0))
    tick()
    t += a.dt
print(f'full brake: {v0:.1f} m/s to 0 in {t:.2f} s, {v0 / max(t, 1e-6):.1f} m/s^2; '
      f'pitch {car.get_transform().rotation.pitch:+.2f} deg')
for _ in range(n(1.0)):
    car.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0))
    world.tick()

# Steady full lock to the left at 4 m/s (a P speed loop on the throttle).
pts, t = [], 0.0
while t < 14.0:
    u = 0.6 * (4.0 - speed())
    car.apply_control(carla.VehicleControl(throttle=max(0.0, min(1.0, u)), brake=max(0.0, min(1.0, -u)), steer=-1.0))
    tick()
    t += a.dt
    if t > 8.0:
        loc = car.get_location()
        pts.append((loc.x, loc.y))
cx = sum(p[0] for p in pts) / len(pts)
cy = sum(p[1] for p in pts) / len(pts)
radius = sum(math.hypot(p[0] - cx, p[1] - cy) for p in pts) / len(pts)
w = car.get_angular_velocity().z
print(f'full lock at {speed():.1f} m/s: wheel angles FL/FR {steer_deg()[0]:.1f}/{steer_deg()[1]:.1f} deg, '
      f'radius {radius:.2f} m (kinematic {1.53 / math.tan(math.radians(21.0)):.2f} m), yaw rate {abs(w):.1f} deg/s, '
      f'roll {car.get_transform().rotation.roll:+.2f} deg')
try:
    tel = car.get_telemetry_data()
    for name, wh in zip(('FL', 'FR', 'RL', 'RR'), tel.wheels[:4]):
        print(f'  {name}: omega {wh.omega:+.2f} rad/s, load {wh.tire_load:.0f} N, '
              f'long slip {wh.long_slip:+.3f}, slip angle {wh.lat_slip:+.2f} deg, mu {wh.tire_friction:.2f}')
except Exception as e:                                  # noqa: BLE001
    print('telemetry:', e)
print(f"distance moved / distance from Chrono's speed: {_chk['d'] / max(_chk['v'], 1e-9):.3f} (1.000 expected)")
car.destroy()
s.synchronous_mode, s.fixed_delta_seconds = False, None
world.apply_settings(s)
