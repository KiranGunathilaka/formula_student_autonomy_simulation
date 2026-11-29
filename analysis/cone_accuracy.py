"""
Cone perception accuracy of a recorded run, per stage (lidar, camera, fused).

  python3 analysis/cone_accuracy.py <bag dir> [--range 15]

Each cone of /falcon/lidar_cones, /falcon/camera_cones and /falcon/fused_cones is moved
into the map frame with the TRUE pose of the car at the message stamp
(/ground_truth/state, base_footprint), so localisation error does not enter, and matched
to the nearest cone of /ground_truth/track.  Within --range m of the car it prints:

  position   median and 90th-percentile distance to the nearest real cone, and the share
             farther than 0.5 m (false or badly placed cones)
  colour     of the coloured cones within 0.5 m of a real cone, the share with that
             cone's colour, per true colour; and the share of matched cones left unknown
  recall     (fused) of the real cones within 10 m ahead and +-55 deg (the camera's half
             view), the share with a fused cone within 0.5 m

The offline twin of falcon_evaluation's perception_check, which needs the run's TF live.
"""

import argparse
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bagio  # noqa: E402

STAGES = (('lidar', '/falcon/lidar_cones'), ('camera', '/falcon/camera_cones'),
          ('fused', '/falcon/fused_cones'))
COLOURS = ('blue', 'yellow', 'orange', 'big_orange', 'unknown')


def cones_of(m):
    """(n, 3) array of x, y and colour index (COLOURS) of a ConeArrayWithCovariance."""
    pts = []
    for k, arr in enumerate((m.blue_cones, m.yellow_cones, m.orange_cones,
                             m.big_orange_cones, m.unknown_color_cones)):
        pts += [(c.point.x, c.point.y, k) for c in arr]
    return np.array(pts, float).reshape(-1, 3)


def read(bag):
    from rosbags.rosbag2 import Reader
    ts = bagio.typestore()
    topics = {t for _, t in STAGES} | {'/ground_truth/state', '/ground_truth/track'}
    msgs, truth, track, frames = {n: [] for n, _ in STAGES}, [], None, set()
    name_of = {t: n for n, t in STAGES}
    with Reader(bag) as reader:
        conns = [c for c in reader.connections if c.topic in topics]
        for conn, _, raw in reader.messages(connections=conns):
            m = ts.deserialize_cdr(raw, conn.msgtype)
            if conn.topic == '/ground_truth/state':
                p = m.pose.pose
                truth.append((bagio._t(m.header.stamp), p.position.x, p.position.y,
                              bagio._yaw(p.orientation)))
            elif conn.topic == '/ground_truth/track':
                track = cones_of(m) if track is None else track
            else:
                frames.add(m.header.frame_id)
                msgs[name_of[conn.topic]].append((bagio._t(m.header.stamp), cones_of(m)))
    truth = np.array(sorted(truth))
    truth[:, 3] = np.unwrap(truth[:, 3])
    return msgs, truth, track, frames


def pose_at(truth, t):
    return (np.interp(t, truth[:, 0], truth[:, 1]), np.interp(t, truth[:, 0], truth[:, 2]),
            np.interp(t, truth[:, 0], truth[:, 3]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--range', type=float, default=15.0, help='only cones this close to the car (m)')
    args = ap.parse_args()
    msgs, truth, track, frames = read(args.bag)
    print(f'{args.bag}: {len(track)} real cones, cone frames {sorted(frames)}')
    T = track[:, :2]
    t0, t1 = truth[0, 0], truth[-1, 0]
    for name, _ in STAGES:
        rows, recall = [], []
        for t, P in msgs[name]:
            if not (t0 <= t <= t1):
                continue
            x, y, yaw = pose_at(truth, t)
            c, s = math.cos(yaw), math.sin(yaw)
            if len(P):
                Q = np.stack([x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]], 1)
                D = np.hypot(Q[:, None, 0] - T[None, :, 0], Q[:, None, 1] - T[None, :, 1])
                j = D.argmin(axis=1)
                rows += [(D[i, j[i]], math.hypot(*P[i, :2]), P[i, 2], track[j[i], 2])
                         for i in range(len(P))]
            if name == 'fused':
                # Real cones 10 m ahead within the camera's half view, in the body frame.
                bx = c * (T[:, 0] - x) + s * (T[:, 1] - y)
                by = -s * (T[:, 0] - x) + c * (T[:, 1] - y)
                ahead = (bx > 0) & (np.hypot(bx, by) <= 10.0) & (np.abs(np.arctan2(by, bx)) <= math.radians(55))
                if ahead.any():
                    if len(P):
                        d = np.hypot(bx[ahead, None] - P[None, :, 0], by[ahead, None] - P[None, :, 1]).min(axis=1)
                        recall += list(d <= 0.5)
                    else:
                        recall += [False] * int(ahead.sum())
        R = np.array(rows, float).reshape(-1, 4)
        R = R[R[:, 1] <= args.range]
        print(f'\n{name}: {len(msgs[name])} messages, {len(R)} cones within {args.range:.0f} m')
        if not len(R):
            continue
        d = R[:, 0]
        print(f'  position: median {np.median(d):.2f} m, p90 {np.percentile(d, 90):.2f} m, '
              f'{100 * np.mean(d > 0.5):.1f} % farther than 0.5 m')
        for lo, hi in ((0, 5), (5, 10), (10, 15), (15, 20)):
            sel = (R[:, 1] > lo) & (R[:, 1] <= hi)
            if sel.any():
                print(f'    {lo:2d}-{hi:2d} m: {sel.sum():6d} cones, median {np.median(d[sel]):.2f} m, '
                      f'{100 * np.mean(d[sel] > 0.5):5.1f} % > 0.5 m')
        if name == 'lidar':
            continue
        M = R[d <= 0.5]
        known = M[M[:, 2] != 4]
        if len(M):
            print(f'  colour: {100 * np.mean(M[:, 2] == 4):.1f} % of the matched cones unknown; '
                  f'of the coloured ones {100 * np.mean(known[:, 2] == known[:, 3]):.1f} % right' if len(known) else
                  '  colour: no coloured cones')
            for k, col in enumerate(COLOURS[:4]):
                sel = known[:, 3] == k
                if sel.any():
                    wrong = known[sel & (known[:, 2] != k), 2].astype(int)
                    as_ = ', '.join(f'{COLOURS[w]} {np.sum(wrong == w)}' for w in sorted(set(wrong)))
                    print(f'    true {col:10s}: {sel.sum():6d} coloured, {100 * np.mean(known[sel, 2] == k):5.1f} % right'
                          + (f' (wrong as: {as_})' if as_ else ''))
        if recall:
            print(f'  recall: {100 * np.mean(recall):.1f} % of the real cones within 10 m ahead (+-55 deg) '
                  f'have a fused cone within 0.5 m ({len(recall)} cone sightings)')


if __name__ == '__main__':
    main()
