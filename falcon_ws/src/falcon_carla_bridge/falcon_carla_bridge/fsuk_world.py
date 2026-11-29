"""
An FSUK-style CARLA world, built at run time from code (no Unreal editor work).

  1. Ground: CARLA's OpenDRIVE standalone mode turns `pad_xodr()` into a world.  The
     "road" is one straight road with many 10 m lanes, which gives a flat asphalt area
     of pad_length x pad_width, with sidewalk-type lanes around it as the outer ground.
     The header puts the GNSS origin near Silverstone.
  2. Far field: falcon_sim_sensors/scenery.py lays out the same kinds of objects as in
     Gazebo (pit garages, a grandstand, the fence and tyre walls, trucks, containers,
     marquees, light towers, trees), 40-200 m beyond the track.  Here each one is a real
     CARLA asset: a static mesh through the `static.prop.mesh` blueprint, or a parked
     vehicle with physics off.
  3. Moving objects (scenery:=dynamic): the movers of scenery.py, moved by the bridge at
     every tick (people walk with WalkerControl, cars and trailers are placed).

Cones come from track.py, so one world holds any track.  Asset paths that the running
CARLA build does not have are skipped with a warning.
"""

import math

from falcon_carla_bridge import convert

LANE_W = 10.0


def pad_xodr(length=320.0, lanes_each_side=12, outer_lanes=8, lat0=52.0786, lon0=-1.0169):
    """OpenDRIVE text: a straight road along x from -length/2, centred on y = 0."""
    def lanes(side, n_drive, n_outer):
        sign = 1 if side == 'left' else -1
        out = []
        for i in range(1, n_drive + n_outer + 1):
            kind = 'driving' if i <= n_drive else 'sidewalk'
            out.append(f'<lane id="{sign * i}" type="{kind}" level="false">'
                       f'<width sOffset="0" a="{LANE_W}" b="0" c="0" d="0"/></lane>')
        if side == 'left':
            out.reverse()
        return ''.join(out)
    return f'''<?xml version="1.0" standalone="yes"?>
<OpenDRIVE>
  <header revMajor="1" revMinor="4" name="FalconFSUK" version="1.0" north="0" south="0" east="0" west="0">
    <geoReference><![CDATA[+proj=tmerc +lat_0={lat0} +lon_0={lon0} +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs]]></geoReference>
  </header>
  <road name="pad" length="{length}" id="1" junction="-1">
    <link/>
    <planView>
      <geometry s="0" x="{-length / 2}" y="0" hdg="0" length="{length}"><line/></geometry>
    </planView>
    <elevationProfile><elevation s="0" a="0" b="0" c="0" d="0"/></elevationProfile>
    <lateralProfile/>
    <lanes>
      <laneSection s="0">
        <left>{lanes('left', lanes_each_side, outer_lanes)}</left>
        <center><lane id="0" type="none" level="false"/></center>
        <right>{lanes('right', lanes_each_side, outer_lanes)}</right>
      </laneSection>
    </lanes>
  </road>
</OpenDRIVE>
'''


def load(client, carla, length=320.0, lanes_each_side=12, outer_lanes=8):
    """Generate the pad world and return it."""
    params = carla.OpendriveGenerationParameters(
        vertex_distance=2.0, max_road_length=50.0, wall_height=0.0, additional_width=0.6,
        smooth_junctions=True, enable_mesh_visibility=True)
    return client.generate_opendrive_world(pad_xodr(length, lanes_each_side, outer_lanes), params)


# Kind of object (scenery.py model name prefix) -> CARLA assets to try in turn.
# A string is a blueprint id ('vehicle.*' ids are parked vehicles).  A dict is a static
# mesh (static.prop.mesh) with a uniform scale, chosen so that it has about the size of
# the Gazebo box of that kind, and its pieces: (dx, dy, dyaw) in the Gazebo model's
# frame.  Only meshes that a shipped CARLA map uses are cooked into the shipping build;
# these were checked to load (a mesh that does not load spawns an empty actor).
S = '/Game/Carla/Static/'


def _mesh(path, scale=1.0, pieces=((0.0, 0.0, 0.0),)):
    name = path.rsplit('/', 1)[1]
    return {'mesh': f'{S}{path}.{name}', 'scale': scale, 'pieces': pieces}


ASSETS = {
    # Gazebo garage 10 x 12 x 5.5 m: a scaled CARLA garage.
    'garage': [_mesh('Building/SM_Garage01', 1.6)],
    # Gazebo grandstand 60 m long, 12 m deep, up to 8 m high: two low blocks side by side.
    'grandstand': [_mesh('Building/SM_Block10_3', 1.0, ((-17.5, 0.0, 0.0), (17.5, 0.0, 0.0)))],
    # Gazebo fence segment 9 m x 2 m (long side along y): four pieces of a solid low wall
    # (a balustrade wall gave posts that the cone detector took for cones).
    'fence': [_mesh('Fence/SM_Wall09', 1.0, tuple((0.0, d, 1.5708) for d in (-3.75, -1.25, 1.25, 3.75)))],
    'truck': ['vehicle.carlamotors.carlacola', 'vehicle.carlamotors.european_hgv',
              'vehicle.tesla.cybertruck'],
    # Gazebo container 6 x 2.4 x 2.6 m: a small cabin.
    'container': [_mesh('Building/SM_Garage01', 0.6), 'vehicle.carlamotors.firetruck'],
    # Gazebo marquee 10 x 6 m roof at 3 m.
    'marquee': [_mesh('Building/SM_Kiosk02', 2.0)],
    # Gazebo light tower 15 m.
    'light': [_mesh('Pole/SM_TrafficLight02', 1.6)],
    # Gazebo trees 4-9 m.
    'tree': [_mesh('Vegetation/Trees/SM_Oak_M_v3', 0.8), _mesh('Vegetation/Trees/SM_Maple_S_v4', 1.6),
             _mesh('Vegetation/Trees/SM_Pine_Base_S_v5', 2.2)],
    'person': ['walker.pedestrian.0001', 'walker.pedestrian.0005', 'walker.pedestrian.0012'],
    'car': ['vehicle.audi.a2', 'vehicle.mini.cooper_s', 'vehicle.nissan.patrol'],
    'trailer': ['vehicle.carlamotors.european_hgv', 'vehicle.carlamotors.carlacola'],
}
ROLE = 'falcon_scenery'


def _kind(name):
    base = name.replace('scn_', '').rsplit('_', 1)[0]
    return base


def _blueprint(lib, kind, i):
    """(blueprint or mesh dict, is_vehicle_or_walker) for the i-th object of a kind."""
    options = ASSETS.get(kind, [])
    for k in range(len(options)):
        a = options[(i + k) % len(options)]
        if isinstance(a, dict):
            return a, False
        found = lib.filter(a)
        if found:
            return found[0], a.startswith(('vehicle.', 'walker.'))
    return None, False


def _place_mesh(world, carla, lib, spec, x, y, yaw):
    """Spawn the pieces of a mesh spec centred on (x, y), bottoms on the ground."""
    bp = lib.find('static.prop.mesh')
    bp.set_attribute('mesh_path', spec['mesh'])
    bp.set_attribute('scale', str(spec['scale']))
    bp.set_attribute('role_name', ROLE)
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for dx, dy, dyaw in spec['pieces']:
        px, py = x + c * dx - s * dy, y + s * dx + c * dy
        z = _ground(world, carla, px, py)
        rot = convert.to_carla_rotation(0.0, 0.0, yaw + dyaw, carla)
        a = world.try_spawn_actor(bp, carla.Transform(convert.to_carla_location(px, py, z, carla), rot))
        if a is None:
            continue
        # Scenery never moves.  With physics on, touching pieces made PhysX work at every
        # step and the simulation crawled (7 s of sim time in 19 min).
        a.set_simulate_physics(False)
        # Mesh pivots differ (a corner, an end, below the floor).  The box centre comes
        # back in world axes for these actors; take whichever reading is near the actor.
        tf = a.get_transform()
        bb = a.bounding_box
        cands = [bb.location, tf.transform(bb.location)]
        centre = min(cands, key=lambda q: q.distance(tf.location))
        target = convert.to_carla_location(px, py, z, carla)
        loc = carla.Location(x=tf.location.x + target.x - centre.x, y=tf.location.y + target.y - centre.y,
                             z=tf.location.z + z - (centre.z - bb.extent.z))
        a.set_transform(carla.Transform(loc, rot))
        out.append(a)
    return out


def build(world, carla, cones_world, mode='static', seed=3, logger=None):
    """Spawn the far field around the cones (N, 2 in world ROS axes).

    Returns (actors, movers): the actors spawned, and the movers of scenery.py with each
    one's actor (dynamic mode)."""
    from falcon_sim_sensors import scenery
    if mode == 'none':
        return [], []
    import re
    sdf, movers = scenery.build(cones_world, mode, seed=seed)
    lib = world.get_blueprint_library()
    actors, counts = [], {}
    for name, x, y, yaw in re.findall(r'<model name="(\w+)"><static>true</static><pose>([-\d.]+) ([-\d.]+) 0 0 0 ([-\d.]+)</pose>', sdf):
        x, y, yaw = float(x), float(y), float(yaw)
        kind = _kind(name)
        i = counts.get(kind, 0)
        counts[kind] = i + 1
        bp, dynamic_bp = _blueprint(lib, kind, i)
        if bp is None:
            if logger:
                logger.warn(f'no CARLA asset for {kind}; skipped')
            continue
        if isinstance(bp, dict):
            actors += _place_mesh(world, carla, lib, bp, x, y, yaw)
            continue
        if bp.has_attribute('role_name'):
            bp.set_attribute('role_name', ROLE)
        z = _ground(world, carla, x, y)
        tf = carla.Transform(convert.to_carla_location(x, y, z + (0.5 if dynamic_bp else 0.0), carla),
                             convert.to_carla_rotation(0.0, 0.0, yaw, carla))
        a = world.try_spawn_actor(bp, tf)
        if a is None:
            continue
        # Parked cars and moving cars have no physics: the movers are placed by
        # set_transform, and with physics on a car falls through the ground.
        # Walkers keep physics, as WalkerControl moves them.
        if dynamic_bp and a.type_id.startswith('vehicle.'):
            a.set_simulate_physics(False)
        actors.append(a)
        for m in movers:
            if m['name'] == name:
                m['actor'] = a
    if logger:
        logger.info(f'scenery: {len(actors)} actors for {sum(counts.values())} objects')
    return actors, [m for m in movers if 'actor' in m]


def _ground(world, carla, x, y):
    hit = world.ground_projection(convert.to_carla_location(x, y, 50.0, carla), 100.0)
    return hit.location.z if hit is not None else 0.0


def move(movers, t, carla):
    """Move the dynamic scenery to time t (called by the bridge at every tick)."""
    from falcon_sim_sensors.scenery import pose_at
    for m in movers:
        a = m['actor']
        x, y, yaw = pose_at(m, t)
        if m['kind'] == 'walk' and a.type_id.startswith('walker.'):
            x2, y2, _ = pose_at(m, t + 0.1)
            d = math.hypot(x2 - x, y2 - y)
            if d > 1e-6:
                a.apply_control(carla.WalkerControl(
                    direction=carla.Vector3D(x=(x2 - x) / d, y=-(y2 - y) / d, z=0.0),
                    speed=float(m['speed'])))
        else:
            loc = a.get_location()
            a.set_transform(carla.Transform(convert.to_carla_location(x, y, loc.z, carla),
                                            convert.to_carla_rotation(0.0, 0.0, yaw, carla)))


def clear(world):
    for a in world.get_actors():
        if a.attributes.get('role_name') == ROLE:
            a.destroy()
