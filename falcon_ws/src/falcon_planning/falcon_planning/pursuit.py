"""
Pure pursuit geometry (no ROS imports, so it can be tested offline).

Points are in the vehicle frame of ``base_footprint`` (x forward, y left).  EUFS puts
``base_footprint`` under the middle of the wheelbase, but pure pursuit's steering law
is exact about the rear axle, so the path is shifted by ``rear_axle_x`` (negative:
the rear axle is behind ``base_footprint``) before the law is applied.

The old controller aimed at the nearest waypoint beyond the lookahead distance,
anywhere on the path.  With waypoints 3-5 m apart that point could be far past the
lookahead circle or across a corner, so the car cut corners.  This one walks the
path from its closest point to the car and takes the exact point where the path
leaves the lookahead circle.
"""

import math

import numpy as np


def lookahead_point(path, L, origin=(0.0, 0.0)):
    """First point at distance L from `origin` along the path, after its closest point.

    path: (N, 2).  Returns (x, y) or None.  If the whole path is inside the circle,
    returns its last point (so the car still heads for the end of a short path).
    """
    if path is None or len(path) == 0:
        return None
    o = np.asarray(origin, dtype=float)
    rel = path - o
    d = np.hypot(rel[:, 0], rel[:, 1])
    start = int(np.argmin(d))
    for i in range(start, len(path) - 1):
        a, b = rel[i], rel[i + 1]
        if d[i] < L <= d[i + 1]:
            # Solve |a + t (b - a)| = L for t in [0, 1].
            ab = b - a
            qa = ab @ ab
            qb = 2.0 * (a @ ab)
            qc = a @ a - L * L
            disc = max(0.0, qb * qb - 4.0 * qa * qc)
            t = (-qb + math.sqrt(disc)) / (2.0 * qa) if qa > 1e-12 else 1.0
            t = min(1.0, max(0.0, t))
            pt = a + t * ab + o
            return float(pt[0]), float(pt[1])
    last = path[-1]
    if last[0] - o[0] > 0.0 or len(path) == 1:
        return float(last[0]), float(last[1])
    return None


def steering_angle(target, wheelbase, rear_axle_x=0.0):
    """Pure pursuit steering angle (rad) to reach `target` from the rear axle."""
    tx = target[0] - rear_axle_x
    ty = target[1]
    ld2 = tx * tx + ty * ty
    if ld2 < 1e-6:
        return 0.0
    # delta = atan(2 L sin(alpha) / ld) == atan(2 L y / ld^2)
    return math.atan2(2.0 * wheelbase * ty, ld2)


def braking_speed(path, v_max, v_min, max_lat_accel, max_decel, curvature_fn, v_end=None,
                  curvature_step_m=2.0):
    """Highest speed now from which the car can brake in time for every point ahead.

    Each path point at distance s ahead (from the point closest to the car) with
    curvature k may be driven at v_c = sqrt(max_lat_accel / k); braking at max_decel
    the car reaches it from at most sqrt(v_c^2 + 2 max_decel s).  The end of the path
    is the edge of what the car has seen, so it must be able to slow to v_end there
    (default v_min).  max_decel <= 0 drops the braking distance: the corner limits of
    the whole path apply at once.  Curvature is taken over points about
    curvature_step_m apart: on the planner's 0.5 m centreline, three neighbouring
    points turn small midpoint jitters into curvature spikes several times a hairpin's.
    """
    if path is None or len(path) < 2:
        return v_max
    path = np.asarray(path, dtype=float)
    start = int(np.argmin(np.hypot(path[:, 0], path[:, 1])))
    ahead = path[start:]
    v_end = v_min if v_end is None else v_end
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(ahead, axis=0).T))])
    if len(ahead) > 2 and curvature_step_m > 0.0:
        keep = [0]
        for i in range(1, len(ahead)):
            if s[i] - s[keep[-1]] >= curvature_step_m:
                keep.append(i)
        if keep[-1] != len(ahead) - 1:
            keep.append(len(ahead) - 1)
        ahead, s = ahead[keep], s[keep]
    vc = np.full(len(ahead), float(v_max))
    if max_lat_accel > 0.0 and len(ahead) >= 3:
        k = np.asarray(curvature_fn(ahead), dtype=float)
        bend = k > 1e-6
        vc[bend] = np.sqrt(max_lat_accel / k[bend])
    vc[-1] = min(vc[-1], v_end)
    allowed = np.sqrt(vc ** 2 + 2.0 * max_decel * s) if max_decel > 0.0 else vc
    return float(max(v_min, min(v_max, float(np.min(allowed)))))


def speed_for_path(path, v_max, v_min, max_lat_accel, preview_m, curvature_fn):
    """Highest speed that keeps lateral acceleration under the limit over the preview."""
    if path is None or len(path) < 3 or max_lat_accel <= 0.0:
        return v_max
    seg = np.hypot(*np.diff(path, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    k = curvature_fn(path)
    k_max = float(np.max(k[s <= preview_m])) if np.any(s <= preview_m) else 0.0
    if k_max < 1e-6:
        return v_max
    return max(v_min, min(v_max, math.sqrt(max_lat_accel / k_max)))
