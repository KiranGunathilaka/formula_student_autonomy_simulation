"""
Cones in CARLA from a track CSV (the eufs_tracks format of falcon_bringup/tracks).

`place()` puts the track's frame at `origin` = (x, y, yaw) in the CARLA world (ROS
axes), spawns one prop per cone on the ground, and returns the cones as
(tag, x, y) in the track frame.  On the Falcon map the cones are FS-AI cones with the
sizes and colours of the specification.  The same world can hold any track: `clear()` removes
the cones of the previous one, so tracks change without restarting CARLA.

  ros2 run falcon_carla_bridge spawn_track <track.csv> <x> <y> <yaw_deg> [--host H --port P]
"""

import argparse
import csv
import math

from falcon_carla_bridge import convert

# Prop per cone tag on CARLA's own maps: stock CARLA cones.  constructioncone is the
# nearest to FS size; trafficcone02 stands in for the big orange cone.
PROPS = {'blue': 'static.prop.constructioncone', 'yellow': 'static.prop.constructioncone',
         'orange': 'static.prop.constructioncone', 'big_orange': 'static.prop.trafficcone02'}
# FS-AI cones of the Falcon map (sim/carla_vehicle/build_cones.py and ue_build.py):
# the sizes and colours of the FS-AI cone specification, spawned by mesh path.
FS_MESHES = {tag: f'/Game/Falcon/Props/Cones/{name}.{name}' for tag, name in (
    ('blue', 'SM_FSCone_Blue'), ('yellow', 'SM_FSCone_Yellow'),
    ('orange', 'SM_FSCone_Orange'), ('big_orange', 'SM_FSCone_BigOrange'))}
ROLE = 'falcon_cone'


def read_csv(path):
    cones, start = [], (0.0, 0.0, 0.0)
    with open(path) as f:
        for r in csv.DictReader(f):
            if r['tag'] == 'car_start':
                start = (float(r['x']), float(r['y']), float(r.get('direction', 0.0) or 0.0))
            elif r['tag'] in PROPS:
                cones.append((r['tag'], float(r['x']), float(r['y'])))
    return cones, start


def track_to_world(x, y, origin):
    ox, oy, oyaw = origin
    c, s = math.cos(oyaw), math.sin(oyaw)
    return ox + c * x - s * y, oy + s * x + c * y


def clear(world):
    for a in world.get_actors().filter('static.prop.*'):
        if a.attributes.get('role_name') == ROLE:
            a.destroy()


def ground_z(world, x, y, carla, z_from=50.0):
    loc = convert.to_carla_location(x, y, z_from, carla)
    hit = world.ground_projection(loc, 100.0)
    return hit.location.z if hit is not None else 0.0


def place(world, path, origin, carla, fs_cones=False):
    """Spawn the cones of `path` with the track frame at `origin`; returns (cones, start).

    fs_cones: use the FS-AI cone meshes (only the Falcon map holds them; elsewhere
    static.prop.mesh would spawn empty actors without an error)."""
    clear(world)
    lib = world.get_blueprint_library()
    cones, start = read_csv(path)
    for tag, x, y in cones:
        if fs_cones:
            bp = lib.find('static.prop.mesh')
            bp.set_attribute('mesh_path', FS_MESHES[tag])
        else:
            bp = lib.find(PROPS[tag])
        if bp.has_attribute('role_name'):
            bp.set_attribute('role_name', ROLE)
        wx, wy = track_to_world(x, y, origin)
        z = ground_z(world, wx, wy, carla)
        world.try_spawn_actor(bp, carla.Transform(convert.to_carla_location(wx, wy, z + (0.0 if fs_cones else 0.02), carla),
                                                  carla.Rotation()))
    return cones, start


def main():
    import carla
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('x', type=float)
    ap.add_argument('y', type=float)
    ap.add_argument('yaw_deg', type=float)
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=2000)
    a = ap.parse_args()
    world = carla.Client(a.host, a.port).get_world()
    fs = 'Falcon' in world.get_map().name
    cones, _ = place(world, a.csv, (a.x, a.y, math.radians(a.yaw_deg)), carla, fs_cones=fs)
    print(f'{len(cones)} cones placed')


if __name__ == '__main__':
    main()
