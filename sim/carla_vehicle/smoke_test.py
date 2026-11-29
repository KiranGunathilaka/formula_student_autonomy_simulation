#!/usr/bin/env python3
"""Check the ADS-DV in a running CARLA server (Falcon map loaded).

    python3 smoke_test.py [--host localhost] [--out /tmp/adsdv]

Spawns vehicle.falcon.adsdv on the pad, prints its wheel positions, wheelbase, tracks
and bounding box, drives it for a few seconds and saves chase and side images.
"""
import argparse
import math
import os
import queue
import time

import carla

ap = argparse.ArgumentParser()
ap.add_argument('--host', default='localhost')
ap.add_argument('--port', type=int, default=2000)
ap.add_argument('--out', default='/tmp/adsdv')
ap.add_argument('--wait', type=float, default=600.0, help='s to wait for the server')
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)

t0 = time.time()
while True:
    try:
        client = carla.Client(a.host, a.port)
        client.set_timeout(20.0)
        world = client.get_world()
        break
    except RuntimeError as e:
        if time.time() - t0 > a.wait:
            raise
        print('waiting for the server ...', str(e)[:60])
        time.sleep(10)
print('map', world.get_map().name)
lib = world.get_blueprint_library()
ids = [b.id for b in lib.filter('vehicle.falcon.*')]
print('falcon blueprints', ids)
bp = lib.find('vehicle.falcon.adsdv')

s = world.get_settings()
s.synchronous_mode = True
s.fixed_delta_seconds = 0.01
world.apply_settings(s)
X, Y = 60.0, -40.0                     # clear ground on the pad, away from the origin
hit = world.ground_projection(carla.Location(X, Y, 20.0), 50.0)
print('ground at (%.0f, %.0f): %s %s' % (X, Y, hit.location.z if hit else None, hit.label if hit else ''))
car = None
for z in (0.3, 0.6, 1.0, 2.0):
    car = world.try_spawn_actor(bp, carla.Transform(carla.Location(X, Y, (hit.location.z if hit else 0.0) + z), carla.Rotation()))
    if car is not None:
        print('spawned at z', z)
        break
if car is None:
    raise SystemExit('could not spawn the car')
for _ in range(150):
    world.tick()
pc = car.get_physics_control()
tf = car.get_transform()
print('mass', pc.mass, 'max_rpm', pc.max_rpm, 'final_ratio', pc.final_ratio, 'gears', len(pc.forward_gears))
wl = []
for w in pc.wheels:
    p = carla.Location(w.position.x / 100.0, w.position.y / 100.0, w.position.z / 100.0)
    local = tf.inverse_transform(p) if hasattr(tf, 'inverse_transform') else p
    wl.append(local)
    print('wheel r %.3f m  max steer %.1f  at (%.3f, %.3f, %.3f)' % (w.radius / 100.0, w.max_steer_angle, p.x - tf.location.x, p.y - tf.location.y, p.z - tf.location.z))
fl, fr, rl, rr = [(w.position.x / 100.0, w.position.y / 100.0) for w in pc.wheels]
print('wheelbase %.3f  front track %.3f  rear track %.3f' % (
    0.5 * (fl[0] + fr[0]) - 0.5 * (rl[0] + rr[0]), math.dist(fl, fr), math.dist(rl, rr)))
bb = car.bounding_box
print('bounding box extent', bb.extent, 'centre', bb.location)
print('car z after settling %.3f' % tf.location.z)

# Cameras
imgs = queue.Queue()
cams = []
for name, loc, rot in (('chase', carla.Location(-4.5, 0, 1.8), carla.Rotation(pitch=-12)),
                       ('side', carla.Location(0.2, -4.0, 0.9), carla.Rotation(yaw=90, pitch=-5)),
                       ('front', carla.Location(4.0, 1.8, 1.0), carla.Rotation(yaw=-155, pitch=-8))):
    cb = lib.find('sensor.camera.rgb')
    cb.set_attribute('image_size_x', '1600')
    cb.set_attribute('image_size_y', '900')
    cb.set_attribute('fov', '70')
    cam = world.spawn_actor(cb, carla.Transform(loc, rot), attach_to=car)
    cam.listen(lambda img, n=name: imgs.put((n, img)))
    cams.append(cam)
for _ in range(20):
    world.tick()
saved = set()
while not imgs.empty():
    n, img = imgs.get()
    if n not in saved:
        img.save_to_disk(os.path.join(a.out, f'{n}_still.png'))
        saved.add(n)

# Drive as the bridge does (throttle and steering): 3 s straight, then 3 s at 21 deg left.
pc.torque_curve = [carla.Vector2D(r, 2.5 * (55.7 if r < 857 else 5000.0 / (r * math.pi / 30.0)))   # as the bridge
                   for r in (0.0, 857.0, 1500.0, 2000.0, 3000.0, 4000.0)]
wheels = pc.wheels                     # a copy: change it, then assign it back
for w in wheels[:2]:
    w.max_steer_angle = 21.0
pc.wheels = wheels
car.apply_physics_control(pc)
for i in range(600):
    v = car.get_velocity()
    speed = math.hypot(v.x, v.y)
    thr = max(0.0, min(1.0, 0.5 * (4.0 - speed)))
    car.apply_control(carla.VehicleControl(throttle=thr, brake=0.0, steer=0.0 if i < 300 else -1.0))
    world.tick()
    if i % 100 == 99:
        v = car.get_velocity()
        print('t %.1f s speed %.2f m/s yaw %.1f deg' % ((i + 1) * 0.01, math.hypot(v.x, v.y), car.get_transform().rotation.yaw))
while not imgs.empty():
    imgs.get()
for _ in range(5):
    world.tick()
saved = set()
time.sleep(1.0)
while not imgs.empty():
    n, img = imgs.get()
    if n not in saved:
        img.save_to_disk(os.path.join(a.out, f'{n}_drive.png'))
        saved.add(n)
for c in cams:
    c.destroy()
car.destroy()
s.synchronous_mode = False
world.apply_settings(s)
print('images in', a.out)
