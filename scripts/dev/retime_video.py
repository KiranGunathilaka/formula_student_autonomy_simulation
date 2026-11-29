#!/usr/bin/env python3
"""
Play a recorded run at real (simulation) speed, frame by frame.

record_run.sh grabs the windows at 20 frames per second of wall time, while the
simulation runs slower than real time, and not at a constant rate (0.32 to 0.36 times
real time in 5 s windows in one lap).  A constant speed-up is right on average only.
This script maps every frame to simulation time instead:

  1. The run's bag stores each message's wall-clock receive time and its simulation
     stamp; /ground_truth/state gives that pair about 50 times a second.
  2. A video frame k was grabbed at wall time t0 + k / fps, where t0 is the start of the
     grab (the video file's end time less its length, or --start).
  3. Each output frame, every 1/out_fps s of simulation time, takes the input frame
     closest to it in simulation time.  The simulation clock, and the lap clock between
     the timing-line crossings, are drawn on the frame.

Usage (needs the bag folder and the video; numpy, OpenCV and ffmpeg):
  scripts/dev/retime_video.py <video.mp4> <bag dir> <out.mp4> [--start WALL_S]
      [--crossings 22.10,74.83] [--fps 30]
"""

import argparse
import os
import subprocess
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'analysis'))


def clock_map(bag):
    """(wall s, sim s) arrays from /ground_truth/state, sorted by wall time."""
    import bagio
    from rosbags.rosbag2 import Reader
    ts = bagio.typestore()
    w, s = [], []
    with Reader(bag) as r:
        conns = [c for c in r.connections if c.topic == '/ground_truth/state']
        for c, t_wall, raw in r.messages(connections=conns):
            m = ts.deserialize_cdr(raw, c.msgtype)
            w.append(t_wall * 1e-9)
            s.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    o = np.argsort(w)
    return np.asarray(w)[o], np.asarray(s)[o]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('video')
    ap.add_argument('bag', help='bag folder, or a CSV of "wall,sim" lines')
    ap.add_argument('out')
    ap.add_argument('--start', type=float, default=None,
                    help='wall time (s since epoch) of the first frame; default: file end time less length')
    ap.add_argument('--crossings', default='', help='timing-line crossings in sim time, comma separated')
    ap.add_argument('--fps', type=float, default=30.0)
    a = ap.parse_args()

    if a.bag.endswith('.csv'):
        d = np.loadtxt(a.bag, delimiter=',')
        w, s = d[:, 0], d[:, 1]
    else:
        w, s = clock_map(a.bag)
    cap = cv2.VideoCapture(a.video)
    fps_in = cap.get(cv2.CAP_PROP_FPS)
    n_in = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    t0 = a.start if a.start is not None else os.path.getmtime(a.video) - n_in / fps_in
    sim_in = np.interp(t0 + np.arange(n_in) / fps_in, w, s, left=np.nan, right=np.nan)
    ok = np.flatnonzero(np.isfinite(sim_in))
    out_t = np.arange(sim_in[ok[0]], sim_in[ok[-1]], 1.0 / a.fps)
    pick = ok[np.clip(np.searchsorted(sim_in[ok], out_t), 0, len(ok) - 1)]
    cross = [float(x) for x in a.crossings.split(',') if x]
    print(f'{n_in} frames at {fps_in} fps of wall time -> {len(out_t)} frames at {a.fps} fps of sim time '
          f'(sim {out_t[0]:.2f} to {out_t[-1]:.2f} s)')

    enc = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                            '-s', f'{width}x{height}', '-r', str(a.fps), '-i', '-', '-c:v', 'libx264',
                            '-preset', 'veryfast', '-crf', '23', '-pix_fmt', 'yuv420p', a.out],
                           stdin=subprocess.PIPE)
    k, frame = -1, None
    for t, want in zip(out_t, pick):
        while k < want:
            good, img = cap.read()
            if not good:
                break
            frame, k = img, k + 1
        img = frame.copy()
        text = f'simulation time {t:6.2f} s'
        if len(cross) >= 1 and t >= cross[0]:
            lap = min(t, cross[1]) - cross[0] if len(cross) >= 2 else t - cross[0]
            text += f'   lap {lap:5.2f} s' + ('  (finished)' if len(cross) >= 2 and t >= cross[1] else '')
        for col, th in (((0, 0, 0), 5), ((255, 255, 255), 2)):
            cv2.putText(img, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, th, cv2.LINE_AA)
        enc.stdin.write(img.tobytes())
    enc.stdin.close()
    enc.wait()
    print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
