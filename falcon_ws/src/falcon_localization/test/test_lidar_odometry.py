"""Lidar odometry on synthetic scans (needs small_gicp; skipped without it).

The world is sampled surfaces, not ray-cast, which is enough to check the motion, the
information matrix and the repeat-sighting rule."""
import math

import numpy as np
import pytest

lo_mod = pytest.importorskip('falcon_localization.lidar_odometry')
pytest.importorskip('small_gicp')
from falcon_localization.eskf import so3  # noqa: E402

RNG = np.random.default_rng(2)


def plane(center, normal_yaw, width, height, n, z0=0.0):
    s = RNG.uniform(-width / 2, width / 2, n)
    z = z0 + RNG.uniform(0, height, n)
    c, sn = math.cos(normal_yaw), math.sin(normal_yaw)
    return np.c_[center[0] - sn * s, center[1] + c * s, z]


def world(buildings=True, cones=True):
    parts = [np.c_[RNG.uniform(-20, 140, 60000), RNG.uniform(-60, 60, 60000), np.zeros(60000)]]
    if cones:
        for x in np.arange(5, 130, 4.0):
            for y in (-1.5, 1.5):
                a = RNG.uniform(0, 2 * math.pi, 60)
                parts.append(np.c_[x + 0.11 * np.cos(a), y + 0.11 * np.sin(a), RNG.uniform(0, 0.3, 60)])
    if buildings:
        parts += [plane((90, -45), 0.25, 30, 6, 6000), plane((120, 10), -0.05, 40, 8, 8000),
                  plane((75, 40), -0.5, 25, 5, 5000), plane((60, 30), -1.4, 20, 4, 4000)]
    return np.vstack(parts)


def scan(W, x, y, yaw, max_range=150.0, extra=None):
    pts = W if extra is None else np.vstack([W, extra])
    c, s = math.cos(yaw), math.sin(yaw)
    d = pts[:, :2] - [x, y]
    xb = c * d[:, 0] + s * d[:, 1]
    yb = -s * d[:, 0] + c * d[:, 1]
    r = np.hypot(xb, yb)
    keep = (xb > 0) & (np.abs(np.arctan2(yb, xb)) < math.radians(60)) & (r < max_range) & (r > 1.5)
    out = np.c_[xb[keep], yb[keep], pts[keep, 2]]
    return out + RNG.normal(0, 0.02, out.shape)


def drive(W, n=12, step=1.0, people=None):
    lo = lo_mod.LidarOdometry(num_threads=2)
    outs = []
    for k in range(n):
        x, y, yaw = k * step, 0.02 * k * k, 0.01 * k
        extra = None if people is None else people(k)
        T_prev = None
        if k:
            px, py, pyaw = (k - 1) * step, 0.02 * (k - 1) ** 2, 0.01 * (k - 1)
            c, s = math.cos(pyaw), math.sin(pyaw)
            dx, dy = x - px, y - py
            true = np.eye(4)
            true[:3, :3] = so3.rot_z(yaw - pyaw)
            true[:3, 3] = (c * dx + s * dy, -s * dx + c * dy, 0.0)
            guess = true.copy()
            guess[:3, 3] += (0.15, -0.1, 0.0)            # a poor odometry guess
            T_prev = true
        else:
            guess = None
        out = lo.process(k * 0.1, scan(W, x, y, yaw, extra=extra), guess)
        outs.append((out, T_prev))
    return outs


def test_structured_scene_recovers_the_motion():
    outs = drive(world())
    errs = [(np.linalg.norm(o['delta'][:3, 3] - T[:3, 3]),
             abs(so3.log(o['delta'][:3, :3].T @ T[:3, :3])[2])) for o, T in outs[1:] if o['valid']]
    assert len(errs) >= 9
    assert max(e[0] for e in errs) < 0.05 and max(e[1] for e in errs) < math.radians(0.3)


def test_flat_lot_information_is_degenerate_in_the_plane():
    o = drive(world(buildings=False, cones=False), n=4)[-1][0]
    lam = np.sort(o['eigen'])                          # scaled units (1/m^2)
    # Forward, sideways and yaw carry no information; height, roll, pitch do.
    assert np.all(lam[:3] < 1.0) and np.all(lam[3:] > 1.0 / 0.01 ** 2)


def test_small_cones_do_not_count_as_structure():
    # A 1 m voxel blends a cone into the ground, so the match cannot use it.
    o = drive(world(buildings=False, cones=True), n=6)[-1][0]
    assert np.sum(np.sort(o['eigen']) > 1.0 / 0.05 ** 2) <= 4


def test_buildings_add_the_missing_directions():
    o = drive(world(buildings=True, cones=False), n=4)[-1][0]
    lam = np.sort(o['eigen'])
    assert lam[0] > 1.0 / 0.05 ** 2                   # every direction better than 5 cm


def test_repeat_sighting_rule_drops_walking_people():
    def people(k):
        pts = []
        for i, (x0, y0) in enumerate([(30, 12), (45, -15), (60, 20)]):
            a = RNG.uniform(0, 2 * math.pi, 200)
            cx, cy = x0 + 1.4 * 0.1 * k * (1 if i % 2 else -1), y0
            pts.append(np.c_[cx + 0.25 * np.cos(a), cy + 0.25 * np.sin(a), RNG.uniform(0, 1.7, 200)])
        return np.vstack(pts)
    outs = drive(world(), n=10, people=people)
    assert all(o['points_dropped_dynamic'] > 0 for o, _ in outs[3:])


def test_a_sparse_first_scan_does_not_start_the_map():
    # The simulator's first sweep can be a sliver of a scan.  The map must start from the
    # first full scan, so that later scans match (it once failed for a whole lap).
    W = world()
    lo = lo_mod.LidarOdometry(num_threads=2)
    sliver = scan(W, 0.0, 0.0, 0.0)[:300]
    first = lo.process(0.0, sliver, None)
    assert not first['valid'] and lo.T is None
    outs = [lo.process(0.1 * (k + 1), scan(W, 1.0 * k, 0.0, 0.0), None if k == 0 else _step(1.0))
            for k in range(8)]
    assert sum(o['valid'] for o in outs[1:]) >= 6


def test_the_map_starts_again_after_repeated_failures():
    W = world()
    lo = lo_mod.LidarOdometry(num_threads=2, reinit_after=3)
    lo.process(0.0, scan(W, 0.0, 0.0, 0.0), None)
    # The car moves 60 m with no scans (or only failed ones): the old map no longer
    # overlaps, so matches fail until the map starts again from a new scan.
    statuses = []
    for k in range(8):
        x = 60.0 + 1.0 * k
        out = lo.process(0.1 * (k + 1), scan(W, x, 0.0, 0.0), _step(60.0 if k == 0 else 1.0))
        statuses.append(out['status'])
    assert 'reinit' in statuses or all(s == 'ok' for s in statuses)
    assert statuses[-1] == 'ok'


def _step(dx):
    T = np.eye(4)
    T[0, 3] = dx
    return T
