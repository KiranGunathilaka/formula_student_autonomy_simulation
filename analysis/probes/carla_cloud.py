import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
from rosbags.rosbag2 import Reader
ts = bagio.typestore()
n = 0
with Reader(sys.argv[1]) as r:
    conns = [c for c in r.connections if c.topic == '/lidar/points_ds']
    for conn, _, raw in r.messages(connections=conns):
        n += 1
        if n not in (300, 700):
            continue
        m = ts.deserialize_cdr(raw, conn.msgtype)
        p = np.frombuffer(bytes(m.data), np.float32).reshape(-1, 3)
        rr = np.hypot(p[:, 0], p[:, 1])
        print(f'scan {n}: {len(p)} thinned pts; range pct 50/90/99 {np.percentile(rr,[50,90,99]).round(1)} max {rr.max():.0f}')
        for lo, hi in ((0, 25), (25, 40), (40, 100), (100, 250)):
            s = (rr >= lo) & (rr < hi)
            if s.any():
                print(f'   {lo:3d}-{hi:3d} m: {s.sum():5d} pts, above 0.5 m: {(p[s,2] > 0.5).sum()}')
