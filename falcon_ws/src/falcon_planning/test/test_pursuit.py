import math

import numpy as np

from falcon_planning import centerline, pursuit


def straight_then_arc(straight_m, radius, step=0.5):
    """A path in the car frame: straight ahead, then a left arc of the given radius."""
    xs = np.arange(0.0, straight_m, step)
    pts = [(x, 0.0) for x in xs]
    for a in np.arange(0.0, math.pi / 2, step / radius):
        pts.append((straight_m + radius * math.sin(a), radius * (1 - math.cos(a))))
    return np.array(pts)


def test_brakes_early_enough_for_a_corner_ahead():
    path = straight_then_arc(10.0, 5.0)
    v_corner = math.sqrt(6.0 / (1 / 5.0))
    v = pursuit.braking_speed(path, 16.0, 1.0, 6.0, 6.0, centerline.path_curvature, v_end=16.0)
    # From v, braking at 6 m/s^2 over the 10 m straight reaches the corner speed; the
    # curvature is measured over 2 m steps, so the arc may start up to 2 m later.
    assert math.sqrt(v_corner ** 2 + 2 * 6.0 * 10.0) - 0.1 < v < \
        math.sqrt(v_corner ** 2 + 2 * 6.0 * 12.0) + 0.1
    assert v < 16.0
    near = pursuit.braking_speed(straight_then_arc(5.0, 5.0), 16.0, 1.0, 6.0, 6.0,
                                 centerline.path_curvature, v_end=16.0)
    assert near < v


def test_end_of_the_seen_path_limits_speed():
    path = np.array([(x, 0.0) for x in np.arange(0.0, 20.0, 0.5)])
    v = pursuit.braking_speed(path, 30.0, 1.0, 6.0, 5.0, centerline.path_curvature)
    assert abs(v - math.sqrt(1.0 + 2 * 5.0 * 19.5)) < 1e-6


def test_points_behind_the_car_are_ignored():
    behind = np.array([(x, 0.0) for x in np.arange(-10.0, 0.0, 0.5)])
    # A tight wiggle behind the car, then a long straight ahead.
    behind[5:8, 1] = [0.5, -0.5, 0.5]
    ahead = np.array([(x, 0.0) for x in np.arange(0.0, 60.0, 0.5)])
    v = pursuit.braking_speed(np.vstack([behind, ahead]), 10.0, 1.0, 3.0, 5.0,
                              centerline.path_curvature)
    assert v == 10.0
