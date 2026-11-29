import sys
import numpy as np
sys.path.insert(0, '.')
import bagio
from rosbags.rosbag2 import Reader
ts = bagio.typestore()
bag = sys.argv[1]
n = 0
with Reader(bag) as r:
    conns = [c for c in r.connections if c.topic == '/lidar/points_ds']
    for conn, _, raw in r.messages(connections=conns):
        n += 1
        if n not in (200, 600):
            continue
        m = ts.deserialize_cdr(raw, conn.msgtype)
        p = np.frombuffer(bytes(m.data), np.float32).reshape(-1, 3)
        rr = np.hypot(p[:, 0], p[:, 1])
        print(f'scan {n}: {len(p)} pts; range pct 50/90/99/max {np.percentile(rr,[50,90,99]).round(1)} {rr.max():.1f}')
        for lo, hi in ((0, 10), (10, 40), (40, 100), (100, 250)):
            s = (rr >= lo) & (rr < hi)
            if s.any():
                z = p[s, 2]
                print(f'   {lo:3d}-{hi:3d} m: {s.sum():6d} pts, z pct 5/50/95 {np.percentile(z,[5,50,95]).round(2)}, '
                      f'above 0.1 m: {(z > 0.1).sum()}, az range {np.degrees(np.arctan2(p[s,1],p[s,0])).min():.0f}..{np.degrees(np.arctan2(p[s,1],p[s,0])).max():.0f}')
        hi_pts = p[(rr > 40) & (p[:, 2] > 0.1)]
        if len(hi_pts):
            print('   sample far points above ground:', np.round(hi_pts[:6], 1).tolist())
