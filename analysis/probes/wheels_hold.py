"""Wheel speeds (rpm from the CAN message) during the first seconds of a bag."""
import sys
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

ts = get_typestore(Stores.ROS2_HUMBLE)
with AnyReader([Path(sys.argv[1])], default_typestore=ts) as r:
    conns = [c for c in r.connections if c.topic == '/ros_can/wheel_speeds']
    print(conns[0].msgtype)
    print(conns[0].msgdef.data if hasattr(conns[0], 'msgdef') else '')
