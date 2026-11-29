"""CARLA smoke test for the Falcon FSUK world: pad, assets, car geometry, telemetry, screenshot."""
import math
import sys
import time

import numpy as np

sys.path.insert(0, '/home/kirangunathilaka/falcon_dev/falcon_autonomy/falcon_ws/src/falcon_carla_bridge')
sys.path.insert(0, '/home/kirangunathilaka/falcon_dev/falcon_autonomy/falcon_ws/src/falcon_sim_sensors')
import carla  # noqa: E402
from falcon_carla_bridge import fsuk_world, track, convert  # noqa: E402

client = carla.Client('localhost', 2000)
client.set_timeout(120.0)
print('server', client.get_server_version())
world = fsuk_world.load(client, carla, length=520.0)
print('map', world.get_map().name)
lib = world.get_blueprint_library()
print('static.prop.mesh available:', bool(lib.filter('static.prop.mesh')))
if lib.filter('static.prop.mesh'):
    print('  attributes:', [a.id for a in lib.filter('static.prop.mesh')[0]])
for kind, opts in fsuk_world.ASSETS.items():
    ok = []
    for a in opts:
        if a.startswith('/Game/'):
            ok.append((a.split('/')[-1], 'mesh'))
        else:
            ok.append((a, bool(lib.filter(a))))
    print(f'  {kind:10s}', ok)
cones = [b.id for b in lib.filter('static.prop.*cone*')]
print('cone props:', cones)
s = world.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = 0.05; world.apply_settings(s)
csv = '/home/kirangunathilaka/falcon_dev/falcon_autonomy/falcon_ws/src/falcon_bringup/tracks/lidar_test_track.csv'
c0, start = track.read_csv(csv)
cx = sum(c[1] for c in c0) / len(c0); cy = sum(c[2] for c in c0) / len(c0)
origin = (-cx, -cy, 0.0)
cones_tr, start = track.place(world, csv, origin, carla)
print('cones placed', len(cones_tr), 'actors', len(world.get_actors().filter('static.prop.*')))
cw = [track.track_to_world(x, y, origin) for _, x, y in cones_tr]
actors, movers = fsuk_world.build(world, carla, cw, 'dynamic', 3)
print('scenery actors', len(actors), 'movers', len(movers))
sx, sy = track.track_to_world(start[0], start[1], origin)
for vid in ('vehicle.micro.microlino', 'vehicle.mini.cooper_s', 'vehicle.audi.a2'):
    bp = lib.filter(vid)
    if not bp:
        print(vid, 'missing'); continue
    z = track.ground_z(world, sx, sy, carla) + 0.3
    v = world.try_spawn_actor(bp[0], carla.Transform(convert.to_carla_location(sx, sy, z, carla),
                                                     convert.to_carla_rotation(0, 0, origin[2] + start[2], carla)))
    if v is None:
        print(vid, 'spawn failed'); continue
    for _ in range(20):
        world.tick()
    pc = v.get_physics_control()
    tf = v.get_transform()
    R = convert.rot_matrix(*convert.rpy(tf.rotation)); o = convert.loc(tf.location)
    loc = [R.T @ (convert.loc(w.position) / 100.0 - o) for w in pc.wheels]
    L = 0.5 * (loc[0][0] + loc[1][0]) - 0.5 * (loc[2][0] + loc[3][0])
    T = abs(0.5 * (loc[0][1] - loc[1][1]) + 0.5 * (loc[2][1] - loc[3][1]))
    print(f'{vid}: mass {pc.mass:.0f} kg, wheelbase {L:.3f} m, track {T:.3f} m, radius {pc.wheels[0].radius/100:.3f} m, '
          f'max steer {pc.wheels[0].max_steer_angle:.1f} deg, bbox {v.bounding_box.extent}')
    try:
        tel = v.get_telemetry_data()
        print('   telemetry wheel fields:', [n for n in dir(tel.wheels[0]) if not n.startswith('_')])
    except Exception as e:
        print('   telemetry:', e)
    if vid == 'vehicle.micro.microlino':
        cam_bp = lib.find('sensor.camera.rgb')
        cam_bp.set_attribute('image_size_x', '1920'); cam_bp.set_attribute('image_size_y', '1080'); cam_bp.set_attribute('fov', '90')
        cam = world.spawn_actor(cam_bp, carla.Transform(carla.Location(x=-6, z=3.0), carla.Rotation(pitch=-12)), attach_to=v)
        imgs = []
        cam.listen(imgs.append)
        for _ in range(40):
            world.tick()
        if imgs:
            imgs[-1].save_to_disk('/home/kirangunathilaka/falcon_dev/logs/carla_smoke_chase.png')
            print('screenshot saved')
        cam.destroy()
    v.destroy()
s.synchronous_mode = False; s.fixed_delta_seconds = None; world.apply_settings(s)
