"""Spawn the FS-AI cones of the Falcon map next to the ADS-DV, save a close-up photo,
and count the lidar points on one small cone at 5 m.

    python cone_look.py [out dir]

Prints each cone's bounding box (half sizes: 0.114 x 0.114 x 0.162 m for the small
cones, 0.142 x 0.142 x 0.252 m for the big one) and the lidar hits on the blue cone
(106 with a 64-channel, 20 deg lidar at 5 m).  Right after a content build the first
photos show grey cones until the materials' shaders have compiled."""
import os
import queue
import sys

import carla
import numpy as np

out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/cone_shot'
os.makedirs(out, exist_ok=True)
c = carla.Client('localhost', 2000)
c.set_timeout(300)
w = c.load_world('FalconFSUK')
s = w.get_settings()
s.synchronous_mode, s.fixed_delta_seconds = True, 0.05
w.apply_settings(s)
lib = w.get_blueprint_library()
actors = []
x0, y0 = 60.0, -40.0
names = ['SM_FSCone_Blue', 'SM_FSCone_Yellow', 'SM_FSCone_Orange', 'SM_FSCone_BigOrange']
for i, n in enumerate(names):
    bp = lib.find('static.prop.mesh')
    bp.set_attribute('mesh_path', f'/Game/Falcon/Props/Cones/{n}.{n}')
    a = w.spawn_actor(bp, carla.Transform(carla.Location(x=x0 + 5.0, y=y0 - 1.5 + i * 1.0, z=0.0)))
    actors.append(a)
car = w.spawn_actor(lib.find('vehicle.falcon.adsdv'), carla.Transform(carla.Location(x=x0, y=y0 + 2.0, z=0.3)))
actors.append(car)
for _ in range(20):
    w.tick()
for a in actors[:4]:
    bb = a.bounding_box
    print(a.type_id, a.attributes.get('mesh_path', ''), 'bbox extent (m)', round(bb.extent.x, 3), round(bb.extent.y, 3), round(bb.extent.z, 3))

cam_bp = lib.find('sensor.camera.rgb')
cam_bp.set_attribute('image_size_x', '1600')
cam_bp.set_attribute('image_size_y', '900')
cam_bp.set_attribute('fov', '50')
cam = w.spawn_actor(cam_bp, carla.Transform(carla.Location(x=x0 + 1.0, y=y0 + 1.2, z=1.0), carla.Rotation(pitch=-12, yaw=-12)))
q = queue.Queue()
cam.listen(q.put)
lid_bp = lib.find('sensor.lidar.ray_cast')
for k, v in (('channels', '64'), ('range', '50'), ('points_per_second', '1300000'), ('rotation_frequency', '20'),
             ('upper_fov', '10'), ('lower_fov', '-10'), ('horizontal_fov', '120'), ('sensor_tick', '0.05')):
    lid_bp.set_attribute(k, v)
lid = w.spawn_actor(lid_bp, carla.Transform(carla.Location(x=x0, y=y0 - 1.5, z=0.8)))
lq = queue.Queue()
lid.listen(lq.put)
for _ in range(30):
    w.tick()
img = None
while not q.empty():
    img = q.get()
img.save_to_disk(os.path.join(out, 'cones.png'))
pts = None
while not lq.empty():
    m = lq.get()
    pts = np.frombuffer(m.raw_data, dtype=np.float32).reshape(-1, 4)
# the blue cone is 5 m ahead of the lidar (x forward); count points within 0.3 m of it
d = np.hypot(pts[:, 0] - 5.0, pts[:, 1] - 0.0)
on = pts[(d < 0.3) & (pts[:, 2] > -0.75)]
print('lidar points on the blue cone at 5 m:', len(on), 'height span (m)', round(float(on[:, 2].max() - on[:, 2].min()), 3) if len(on) else None)
for a in [cam, lid] + actors:
    a.destroy()
s.synchronous_mode, s.fixed_delta_seconds = False, None
w.apply_settings(s)
