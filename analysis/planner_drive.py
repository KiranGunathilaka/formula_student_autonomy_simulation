"""
Drive the centreline planner around a track offline and report its path lengths.

For each track CSV the script puts a point car at `car_start`, plans from all cones
in the planner's window (as a complete cone map would give), moves the car `step` m
along the planned path, and repeats until the car is back at the start.  It reports:

  - the planned path length at every step (median, 10th percentile, share under 6 m);
  - the smallest distance from the car to any cone (a path that leaves the corridor
    must pass close to a cone of the boundary it crosses);
  - whether the lap closed.

Run it with planner parameters to compare them, for example the cell diagonals off
(the planner before the fix) and on:

  python3 analysis/planner_drive.py --set max_diagonal_m=0 falcon_ws/src/falcon_bringup/tracks/lidar_test_track.csv
  python3 analysis/planner_drive.py falcon_ws/src/eufs_sim/eufs_tracks/csv/*.csv
"""

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                'falcon_ws', 'src', 'falcon_planning'))
from falcon_planning import centerline  # noqa: E402


def load(path):
    rows = list(csv.DictReader(open(path)))
    get = lambda tags: np.array([[float(r['x']), float(r['y'])] for r in rows  # noqa: E731
                                 if r['tag'] in tags], float).reshape(-1, 2)
    start = [r for r in rows if r['tag'] == 'car_start']
    pose = (float(start[0]['x']), float(start[0]['y']), float(start[0].get('direction') or 0.0)) \
        if start else (0.0, 0.0, 0.0)
    return get({'blue'}), get({'yellow'}), get({'orange', 'big_orange'}), pose


def to_body(p, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    q = p - (x, y)
    return np.stack([c * q[:, 0] + s * q[:, 1], -s * q[:, 0] + c * q[:, 1]], 1)


def to_world(p, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([c * p[:, 0] - s * p[:, 1] + x, s * p[:, 0] + c * p[:, 1] + y], 1)


def drive(track, params, step=0.5, max_m=3000.0):
    blue, yellow, orange, pose = load(track)
    cones = np.vstack([blue, yellow, orange])
    start = np.array(pose[:2])
    lengths, clear = [], []
    travelled, away, prev_world = 0.0, False, None
    while travelled < max_m:
        prev = to_body(prev_world, pose) if prev_world is not None else None
        path, _, _ = centerline.plan_centerline(to_body(blue, pose), to_body(yellow, pose), params,
                                                to_body(orange, pose), prev_path=prev)
        if len(path) < 2:
            return lengths, clear, travelled, False, 'no path'
        seg = np.hypot(*np.diff(path, axis=0).T)
        lengths.append(float(seg.sum()))
        s = np.concatenate([[0.0], np.cumsum(seg)])
        k = min(step, s[-1])
        nx, ny = np.interp(k, s, path[:, 0]), np.interp(k, s, path[:, 1])
        j = min(int(np.searchsorted(s, k)), len(path) - 1)
        h = path[j] - path[max(j - 1, 0)] if j > 0 else path[1] - path[0]
        prev_world = to_world(path, pose)
        new = to_world(np.array([[nx, ny]]), pose)[0]
        pose = (new[0], new[1], pose[2] + math.atan2(h[1], h[0]))
        travelled += k
        clear.append(float(np.min(np.hypot(*(cones - new).T))))
        d = float(np.hypot(*(new - start)))
        away = away or d > 10.0
        if away and d < 2.0 and travelled > 30.0:
            return lengths, clear, travelled, True, 'closed'
        if k < 1e-3:
            return lengths, clear, travelled, False, 'stuck'
    return lengths, clear, travelled, False, 'too long'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('tracks', nargs='+')
    ap.add_argument('--set', action='append', default=[], help='planner parameter, name=value')
    ap.add_argument('--step', type=float, default=0.5)
    a = ap.parse_args()
    params = {}
    for kv in a.set:
        k, v = kv.split('=')
        params[k] = type(centerline.DEFAULTS[k])(float(v))
    print(f'{"track":34s} {"lap m":>7s} {"closed":>7s} {"path median":>11s} {"p10":>5s} '
          f'{"<6 m":>5s} {"min clear":>9s}')
    for t in a.tracks:
        L, C, m, ok, why = drive(t, params, a.step)
        L, C = np.array(L), np.array(C)
        print(f'{os.path.basename(t):34s} {m:7.0f} {why:>7s} {np.median(L):11.1f} '
              f'{np.percentile(L, 10):5.1f} {np.mean(L < 6):5.2f} {C.min():9.2f}')


if __name__ == '__main__':
    main()
