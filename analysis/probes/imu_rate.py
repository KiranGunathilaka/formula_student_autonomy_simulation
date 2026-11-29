"""IMU, wheel and lidar message spacing (in sim time, from the header stamps) of a bag."""
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

ts = get_typestore(Stores.ROS2_HUMBLE)
with AnyReader([Path(sys.argv[1])], default_typestore=ts) as r:
    for topic in ('/imu/data', '/lidar/points_ds'):
        conns = [c for c in r.connections if c.topic == topic]
        if not conns:
            continue
        st = []
        for c, t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            st.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        d = np.diff(np.array(st))
        print(f'{topic}: {len(st)} msgs over {st[-1] - st[0]:.1f} s sim, spacing median {np.median(d) * 1e3:.2f} ms')
