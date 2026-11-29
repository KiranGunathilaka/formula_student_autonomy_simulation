"""
Screenshots of the FSUK-style CARLA world, without ROS.

The script builds the world, places the track's cones and the scenery, then moves the
car (physics off) along a recorded path and saves images from a chase camera, a high
camera behind the car and an overhead camera at the chosen times.

  python3 -m falcon_carla_bridge.shots <track.csv> <path.npy> <out dir> [--times 5,20,...]

path.npy holds rows (t, x, y, yaw) in the map frame, which starts at the car's spawn
pose, as /ground_truth/state does.  Start the CARLA server first (Epic quality for the
report: carla_server.sh start Epic).  For the ADS-DV on the Falcon map (server in editor
game mode: carla_server.sh editor Epic):

  python3 -m falcon_carla_bridge.shots <track.csv> <path.npy> <out dir> --world falcon \
      --vehicle vehicle.falcon.adsdv
"""

import argparse
import math
import os
import queue

import numpy as np

from falcon_carla_bridge import convert, fsuk_world, track


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('path_npy')
    ap.add_argument('out')
    ap.add_argument('--times', default='4,18,30,45,60,75,90,105,120')
    ap.add_argument('--scenery', default='static')
    ap.add_argument('--seed', type=int, default=3)
    ap.add_argument('--vehicle', default='vehicle.micro.microlino')
    ap.add_argument('--weather', default='', help="a carla.WeatherParameters preset; empty = the map's own weather")
    ap.add_argument('--world', default='fsuk', help='fsuk (generated pad) | falcon (the Falcon map)')
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=2000)
    a = ap.parse_args()
    import carla
    os.makedirs(a.out, exist_ok=True)
    client = carla.Client(a.host, a.port)
    client.set_timeout(300.0)
    if a.world == 'falcon':
        world = client.load_world('FalconFSUK')
    else:
        world = fsuk_world.load(client, carla, length=520.0)
    s = world.get_settings()
    s.synchronous_mode = True
    s.fixed_delta_seconds = 0.05
    world.apply_settings(s)
    if a.weather:
        world.set_weather(getattr(carla.WeatherParameters, a.weather))

    # The same track frame as the bridge: the track's centre at the world origin.
    cones0, _ = track.read_csv(a.csv)
    origin = (-sum(c[1] for c in cones0) / len(cones0), -sum(c[2] for c in cones0) / len(cones0), 0.0)
    cones, start = track.place(world, a.csv, origin, carla, fs_cones='Falcon' in world.get_map().name)
    fsuk_world.build(world, carla, [track.track_to_world(x, y, origin) for _, x, y in cones],
                     a.scenery, a.seed)
    sx, sy = track.track_to_world(start[0], start[1], origin)
    syaw = origin[2] + start[2]
    lib = world.get_blueprint_library()
    bp = lib.find(a.vehicle)
    car = world.spawn_actor(bp, carla.Transform(
        convert.to_carla_location(sx, sy, track.ground_z(world, sx, sy, carla) + 0.05, carla),
        convert.to_carla_rotation(0.0, 0.0, syaw, carla)))
    car.set_simulate_physics(False)

    cams = {}
    cam_bp = lib.find('sensor.camera.rgb')
    cam_bp.set_attribute('image_size_x', '1920')
    cam_bp.set_attribute('image_size_y', '1080')
    for name, tf, fov, attach in (
            ('chase', carla.Transform(carla.Location(x=-6.5, z=3.2), carla.Rotation(pitch=-14)), 90, True),
            ('high', carla.Transform(carla.Location(x=-18.0, z=14.0), carla.Rotation(pitch=-32)), 80, True),
            ('top', carla.Transform(carla.Location(x=0.0, y=0.0, z=150.0), carla.Rotation(pitch=-90)), 70, False)):
        cam_bp.set_attribute('fov', str(fov))
        cam = world.spawn_actor(cam_bp, tf, attach_to=car if attach else None)
        q = queue.Queue()
        cam.listen(q.put)
        cams[name] = (cam, q)

    path = np.load(a.path_npy)
    t0 = path[0, 0]
    c0, s0 = math.cos(syaw), math.sin(syaw)
    yaw_u = np.unwrap(path[:, 3])
    try:
        for i, tt in enumerate(float(v) for v in a.times.split(',')):
            t = t0 + tt
            x, y = np.interp(t, path[:, 0], path[:, 1]), np.interp(t, path[:, 0], path[:, 2])
            yaw = np.interp(t, path[:, 0], yaw_u)
            wx, wy = sx + c0 * x - s0 * y, sy + s0 * x + c0 * y
            z = track.ground_z(world, wx, wy, carla)
            car.set_transform(carla.Transform(convert.to_carla_location(wx, wy, z + 0.05, carla),
                                              convert.to_carla_rotation(0.0, 0.0, syaw + yaw, carla)))
            for _ in range(20):                  # let the streaming and exposure settle
                world.tick()
            frame = world.tick()
            for name, (cam, q) in cams.items():
                if name == 'top' and i > 0:
                    continue
                img = q.get(timeout=60.0)
                while img.frame < frame:
                    img = q.get(timeout=60.0)
                img.save_to_disk(os.path.join(a.out, f'{name}_{tt:05.1f}.png'))
            for _, q in cams.values():
                with q.mutex:
                    q.queue.clear()
            print(f'saved t = {tt:.1f} s')
    finally:
        for cam, _ in cams.values():
            cam.stop()
            cam.destroy()
        car.destroy()
        s.synchronous_mode = False
        world.apply_settings(s)


if __name__ == '__main__':
    main()
