"""Scenery layout (run: python3 -m pytest test/)."""
import csv
import math
import os
import xml.dom.minidom

import numpy as np

from falcon_sim_sensors import scenery

TRACK = os.path.join(os.path.dirname(__file__), '..', '..', 'falcon_bringup', 'tracks',
                     'lidar_test_track.csv')


def cones():
    with open(TRACK) as f:
        return np.array([[float(r['x']), float(r['y'])] for r in csv.DictReader(f)
                         if r['tag'] != 'car_start'])


def test_none_is_empty_and_static_has_no_movers():
    assert scenery.build(cones(), 'none') == ('', [])
    sdf, movers = scenery.build(cones(), 'static')
    assert movers == [] and sdf.count('<model ') > 30


def test_sdf_is_well_formed_and_clear_of_cones():
    sdf, movers = scenery.build(cones(), 'dynamic', clear_m=12.0)
    doc = xml.dom.minidom.parseString('<world>' + sdf + '</world>')
    c = cones()
    for m in doc.getElementsByTagName('model'):
        x, y = (float(v) for v in m.getElementsByTagName('pose')[0].firstChild.data.split()[:2])
        assert np.min(np.hypot(c[:, 0] - x, c[:, 1] - y)) > 12.0
    assert {m['kind'] for m in movers} == {'walk', 'loop', 'jump'}


def test_movers_move_at_their_speed_and_stay_clear():
    _, movers = scenery.build(cones(), 'dynamic')
    c = cones()
    for m in movers:
        for t in np.linspace(0, 300, 61):
            x, y, _ = scenery.pose_at(m, t)
            assert np.min(np.hypot(c[:, 0] - x, c[:, 1] - y)) > 10.0
        if m['kind'] != 'jump':
            a, b = scenery.pose_at(m, 10.0), scenery.pose_at(m, 10.1)
            assert math.hypot(b[0] - a[0], b[1] - a[1]) <= m['speed'] * 0.1 + 1e-6


def test_layout_repeats_for_a_seed():
    assert scenery.build(cones(), 'dynamic', seed=5) == scenery.build(cones(), 'dynamic', seed=5)
