"""
Scenery beyond the track for Gazebo: what a LiDAR with 230 m range sees around an FS event.

A Formula Student dynamic area is a flat lot, but the Hesai ATX also sees what stands
around it: pit and paddock buildings, a grandstand, the circuit fence and tyre walls,
marquees, parked trucks, light towers and trees.  These give lidar odometry something to
lock onto, and some of them move (people, cars, a trailer parked somewhere else after a
break).  `build()` places such objects around a track and returns

  sdf     the <model> elements to put in the world (static boxes and cylinders, with a
          visual for gpu_ray and a collision for the CPU ray sensor)
  movers  a list of dicts for scenery_mover_node.py (people walking back and forth,
          cars on a loop, trailers that jump to a new spot every `period_s`)

Modes: none (nothing), static (fixed objects only), dynamic (static plus movers).  The
layout depends only on the track's cones and `seed`, so a run can be repeated.  Every
object stays at least `clear_m` from every cone, so nothing blocks the track.
"""

import math

import numpy as np

GREY = 'Gazebo/Grey'
DARK = 'Gazebo/DarkGrey'
WHITE = 'Gazebo/White'
GREEN = 'Gazebo/Green'
WOOD = 'Gazebo/Wood'
RED = 'Gazebo/Red'
BLUE = 'Gazebo/Blue'


def _material(name):
    return ('<material><script><uri>file://media/materials/scripts/gazebo.material</uri>'
            f'<name>{name}</name></script></material>')


def _box_link(name, size, z, material, xy=(0.0, 0.0)):
    sx, sy, sz = size
    geo = f'<geometry><box><size>{sx:.2f} {sy:.2f} {sz:.2f}</size></box></geometry>'
    return (f'<link name="{name}"><pose>{xy[0]:.2f} {xy[1]:.2f} {z:.2f} 0 0 0</pose>'
            f'<collision name="c">{geo}</collision><visual name="v">{geo}{_material(material)}'
            '</visual></link>')


def _cyl_link(name, radius, length, z, material, xy=(0.0, 0.0)):
    geo = f'<geometry><cylinder><radius>{radius:.2f}</radius><length>{length:.2f}</length></cylinder></geometry>'
    return (f'<link name="{name}"><pose>{xy[0]:.2f} {xy[1]:.2f} {z:.2f} 0 0 0</pose>'
            f'<collision name="c">{geo}</collision><visual name="v">{geo}{_material(material)}'
            '</visual></link>')


def _sphere_link(name, radius, z, material, xy=(0.0, 0.0)):
    geo = f'<geometry><sphere><radius>{radius:.2f}</radius></sphere></geometry>'
    return (f'<link name="{name}"><pose>{xy[0]:.2f} {xy[1]:.2f} {z:.2f} 0 0 0</pose>'
            f'<collision name="c">{geo}</collision><visual name="v">{geo}{_material(material)}'
            '</visual></link>')


def _model(name, x, y, yaw, links):
    return (f'    <model name="{name}"><static>true</static>'
            f'<pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.4f}</pose>{"".join(links)}</model>\n')


class _Layout:
    def __init__(self, cones, seed, clear_m):
        self.cones = np.asarray(cones, float).reshape(-1, 2)
        self.c = self.cones.mean(axis=0)
        self.R = float(np.max(np.hypot(*(self.cones - self.c).T)))
        self.rng = np.random.default_rng(seed)
        self.clear = clear_m
        self.models, self.movers, self.taken = [], [], []

    def free(self, x, y, radius):
        if np.min(np.hypot(self.cones[:, 0] - x, self.cones[:, 1] - y)) < self.clear + radius:
            return False
        return all(math.hypot(x - a, y - b) > radius + r for a, b, r in self.taken)

    def ring_point(self, d_min, d_max, radius, tries=200, sector=None):
        for _ in range(tries):
            ang = self.rng.uniform(*(sector or (-math.pi, math.pi)))
            d = self.R + self.rng.uniform(d_min, d_max)
            x, y = self.c[0] + d * math.cos(ang), self.c[1] + d * math.sin(ang)
            if self.free(x, y, radius):
                return x, y, ang
        return None

    def add(self, name, x, y, yaw, links, radius):
        self.models.append(_model(name, x, y, yaw, links))
        self.taken.append((x, y, radius))


def build(cones, mode='static', seed=3, clear_m=12.0):
    """(sdf string, movers list) for scenery around `cones` (N, 2) in world coordinates."""
    if mode not in ('none', 'static', 'dynamic'):
        raise ValueError(f'scenery mode {mode!r}: use none, static or dynamic')
    if mode == 'none' or len(cones) == 0:
        return '', []
    L = _Layout(cones, seed, clear_m)
    c, R = L.c, L.R
    face = lambda x, y: math.atan2(c[1] - y, c[0] - x)  # noqa: E731  (yaw facing the track)

    # Pit and paddock: a row of garages 55-65 m beyond the track edge, facing it.
    base_ang = L.rng.uniform(-math.pi, math.pi)
    d = R + 60.0
    bx, by = c[0] + d * math.cos(base_ang), c[1] + d * math.sin(base_ang)
    yaw = face(bx, by)
    tx, ty = -math.sin(yaw), math.cos(yaw)                 # along the row
    for i in range(8):
        s = (i - 3.5) * 14.0
        x, y = bx + tx * s, by + ty * s
        if L.free(x, y, 8.0):
            L.add(f'scn_garage_{i}', x, y, yaw, [_box_link('b', (10, 12, 5.5), 2.75, GREY)], 8.0)
    # Grandstand: three stepped tiers, 70-90 m out on the far side.
    p = L.ring_point(70, 90, 32.0, sector=(base_ang + 2.2, base_ang + 4.0))
    if p:
        x, y, _ = p
        links = [_box_link(f't{k}', (60, 4, 3 + 2.5 * k), (3 + 2.5 * k) / 2, WHITE, (0.0, -4.0 * k))
                 for k in range(3)]
        L.add('scn_grandstand', x, y, face(x, y) + math.pi / 2, links, 32.0)
    # Circuit fence and tyre wall: segments on a ring 38-44 m out, with gaps.
    for i in range(18):
        ang = base_ang + math.pi / 3 + i * (2 * math.pi / 24)
        dd = R + 40.0 + L.rng.uniform(-2, 4)
        x, y = c[0] + dd * math.cos(ang), c[1] + dd * math.sin(ang)
        if not L.free(x, y, 5.0):
            continue
        links = [_box_link('fence', (0.08, 9.0, 2.0), 1.0, DARK)]
        if i % 3 == 0:
            links.append(_box_link('tyres', (0.9, 9.0, 1.0), 0.5, DARK, (-1.2, 0.0)))
        L.add(f'scn_fence_{i}', x, y, ang, links, 5.0)
    # Trucks, trailers, containers, marquees.
    for i in range(5):
        p = L.ring_point(48, 75, 7.0)
        if p:
            x, y, ang = p
            L.add(f'scn_truck_{i}', x, y, ang + L.rng.normal(0, 0.4),
                  [_box_link('cab', (2.4, 2.5, 3.2), 1.6, BLUE, (5.6, 0)),
                   _box_link('box', (10.5, 2.5, 4.0), 2.0, WHITE, (-0.8, 0))], 7.0)
    for i in range(6):
        p = L.ring_point(45, 110, 4.0)
        if p:
            x, y, ang = p
            L.add(f'scn_container_{i}', x, y, ang + L.rng.uniform(-0.5, 0.5),
                  [_box_link('b', (6.06, 2.44, 2.59), 1.3, RED)], 4.0)
    for i in range(3):
        p = L.ring_point(45, 70, 7.0)
        if p:
            x, y, ang = p
            L.add(f'scn_marquee_{i}', x, y, ang,
                  [_box_link('roof', (10, 6, 0.3), 3.1, WHITE)]
                  + [_cyl_link(f'leg{k}', 0.06, 3.0, 1.5, GREY, (sx * 4.9, sy * 2.9))
                     for k, (sx, sy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)])], 7.0)
    # Light towers and trees, farther out.
    for i in range(6):
        p = L.ring_point(50, 120, 1.5)
        if p:
            x, y, _ = p
            L.add(f'scn_light_{i}', x, y, 0.0, [_cyl_link('pole', 0.25, 15.0, 7.5, GREY),
                                                 _box_link('lamp', (1.5, 0.6, 0.6), 15.2, WHITE)], 1.5)
    for i in range(22):
        p = L.ring_point(90, 190, 3.5)
        if p:
            x, y, _ = p
            h = L.rng.uniform(4.0, 9.0)
            L.add(f'scn_tree_{i}', x, y, 0.0, [_cyl_link('trunk', 0.25, h * 0.45, h * 0.225, WOOD),
                                                _sphere_link('crown', h * 0.32, h * 0.7, GREEN)], 3.5)

    if mode == 'dynamic':
        # People walking 20-55 m from the track edge, back and forth at 1.2-1.6 m/s.
        for i in range(8):
            p = L.ring_point(20, 55, 1.0)
            if not p:
                continue
            x, y, ang = p
            head = ang + math.pi / 2 + L.rng.normal(0, 0.5)
            length = L.rng.uniform(15, 40)
            q = (x + length * math.cos(head), y + length * math.sin(head))
            if not L.free(q[0], q[1], 1.0):
                q = (x - length * math.cos(head), y - length * math.sin(head))
            name = f'scn_person_{i}'
            L.models.append(_model(name, x, y, 0.0, [_cyl_link('body', 0.25, 1.75, 0.875, DARK)]))
            L.movers.append({'name': name, 'kind': 'walk', 'path': [[x, y], list(q)],
                             'speed': float(L.rng.uniform(1.2, 1.6)), 'z': 0.0})
        # Cars on a service-road loop about 55 m beyond the track edge.
        loop = [[c[0] + (R + 55) * math.cos(a), c[1] + (R + 55) * math.sin(a)]
                for a in np.linspace(0, 2 * math.pi, 37)[:-1]]
        for i in range(3):
            name = f'scn_car_{i}'
            x, y = loop[i * 12]
            L.models.append(_model(name, x, y, 0.0, [_box_link('body', (4.5, 1.8, 1.5), 0.75, BLUE)]))
            L.movers.append({'name': name, 'kind': 'loop', 'path': loop,
                             'speed': float(L.rng.uniform(6.0, 10.0)), 'offset': i * 12, 'z': 0.0})
        # Trailers that are parked somewhere else after every break (every 60 s).
        for i in range(2):
            spots = [p[:2] for p in (L.ring_point(45, 80, 7.0) for _ in range(5)) if p]
            if len(spots) < 2:
                continue
            name = f'scn_trailer_{i}'
            L.models.append(_model(name, spots[0][0], spots[0][1], 0.0,
                                   [_box_link('box', (12, 2.5, 4.0), 2.0, WHITE)]))
            L.movers.append({'name': name, 'kind': 'jump', 'spots': [list(s) for s in spots],
                             'period_s': 60.0, 'z': 0.0})
    return ''.join(L.models), L.movers


def pose_at(mover, t):
    """(x, y, yaw) of a mover at time t (s)."""
    if mover['kind'] == 'walk':
        (x0, y0), (x1, y1) = mover['path']
        length = math.hypot(x1 - x0, y1 - y0)
        if length < 1e-6:
            return x0, y0, 0.0
        s = (mover['speed'] * t) % (2 * length)
        back = s > length
        u = (2 * length - s) / length if back else s / length
        yaw = math.atan2(y1 - y0, x1 - x0) + (math.pi if back else 0.0)
        return x0 + u * (x1 - x0), y0 + u * (y1 - y0), yaw
    if mover['kind'] == 'loop':
        pts = mover['path']
        seg = [math.hypot(pts[(i + 1) % len(pts)][0] - pts[i][0],
                          pts[(i + 1) % len(pts)][1] - pts[i][1]) for i in range(len(pts))]
        total = sum(seg)
        start = sum(seg[:mover.get('offset', 0)])
        s = (start + mover['speed'] * t) % total
        for i, l in enumerate(seg):
            if s <= l:
                a, b = pts[i], pts[(i + 1) % len(pts)]
                u = s / l if l > 0 else 0.0
                return a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), \
                    math.atan2(b[1] - a[1], b[0] - a[0])
            s -= l
        return pts[0][0], pts[0][1], 0.0
    if mover['kind'] == 'jump':
        spots = mover['spots']
        k = int(t // mover['period_s']) % len(spots)
        return spots[k][0], spots[k][1], 0.3 * k
    raise ValueError(mover['kind'])
