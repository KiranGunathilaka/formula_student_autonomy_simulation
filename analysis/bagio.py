"""
Read a recorded run (ros2 bag) into numpy arrays, without ROS (the `rosbags` package).

The bag's message definitions for eufs_msgs and falcon_msgs come from the workspace, so
the same code reads bags on any machine that has the repo.  The arrays are cached next
to the bag as data.npz.
"""

import glob
import math
import os

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MSG_DIRS = {'eufs_msgs': os.path.join(REPO, 'falcon_ws/src/eufs_msgs/msg'),
            'falcon_msgs': os.path.join(REPO, 'falcon_ws/src/falcon_msgs/msg')}
WHEEL_RADIUS = 0.2525


def typestore():
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore
    ts = get_typestore(Stores.ROS2_HUMBLE)
    types = {}
    for pkg, d in MSG_DIRS.items():
        for f in sorted(glob.glob(os.path.join(d, '*.msg'))):
            name = os.path.splitext(os.path.basename(f))[0]
            with open(f) as fh:
                types.update(get_types_from_msg(fh.read(), f'{pkg}/msg/{name}'))
    ts.register(types)
    return ts


def _t(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag, refresh=False):
    """dict of arrays for one bag directory (see the keys at the end)."""
    cache = os.path.join(bag, 'data.npz')
    if os.path.isfile(cache) and not refresh:
        return dict(np.load(cache, allow_pickle=True))
    from rosbags.rosbag2 import Reader
    ts = typestore()
    rows = {k: [] for k in ('imu', 'wheels', 'gnss_fix', 'gnss_vel', 'lio', 'cones', 'truth',
                            'att', 'slip', 'fixtype', 'odom', 'slam_pose', 'status', 'track')}
    k_rpm = 2.0 * math.pi * WHEEL_RADIUS / 60.0
    with Reader(bag) as reader:
        wanted = {'/imu/data', '/ros_can/wheel_speeds', '/gnss/fix', '/gnss/vel',
                  '/localization/lidar_odometry', '/falcon/lidar_cones', '/ground_truth/state',
                  '/ground_truth/attitude', '/ground_truth/wheel_slip', '/ground_truth/gnss_fix',
                  '/localization/odom', '/localization/pose', '/localization/estimator_status',
                  '/ground_truth/track'}
        conns = [c for c in reader.connections if c.topic in wanted]
        for conn, _, raw in reader.messages(connections=conns):
            try:
                m = ts.deserialize_cdr(raw, conn.msgtype)
            except Exception:
                continue
            top = conn.topic
            if top == '/imu/data':
                w, a = m.angular_velocity, m.linear_acceleration
                rows['imu'].append((_t(m.header.stamp), w.x, w.y, w.z, a.x, a.y, a.z))
            elif top == '/ros_can/wheel_speeds':
                s = m.speeds
                rows['wheels'].append((_t(m.header.stamp), s.lf_speed * k_rpm, s.rf_speed * k_rpm,
                                       s.lb_speed * k_rpm, s.rb_speed * k_rpm, s.steering))
            elif top == '/gnss/fix':
                rows['gnss_fix'].append((_t(m.header.stamp), m.latitude, m.longitude, m.altitude,
                                         math.sqrt(max(m.position_covariance[0], 0)),
                                         math.sqrt(max(m.position_covariance[8], 0)), m.status.status))
            elif top == '/gnss/vel':
                v = m.twist.twist.linear
                rows['gnss_vel'].append((_t(m.header.stamp), v.x, v.y, v.z,
                                         math.sqrt(max(m.twist.covariance[0], 0))))
            elif top == '/localization/lidar_odometry':
                d = m.delta
                rows['lio'].append([_t(m.header.stamp), _t(m.prev_stamp), float(m.valid),
                                    d.position.x, d.position.y, d.position.z,
                                    d.orientation.x, d.orientation.y, d.orientation.z, d.orientation.w,
                                    m.points_in, m.points_used, m.points_dropped_dynamic,
                                    m.fitness, m.time_ms]
                                   + list(m.information) + list(m.information_near)
                                   + list(m.information_far) + list(m.eigenvalues))
            elif top == '/falcon/lidar_cones':
                pts = [(c.point.x, c.point.y) for arr in (m.blue_cones, m.yellow_cones, m.orange_cones,
                                                         m.big_orange_cones, m.unknown_color_cones)
                       for c in arr]
                rows['cones'].append((_t(m.header.stamp), np.array(pts, float).reshape(-1, 2)))
            elif top == '/ground_truth/state':
                tw = m.twist.twist
                rows['truth'].append((_t(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                                      _yaw(m.pose.pose.orientation), tw.linear.x, tw.linear.y,
                                      tw.angular.z))
            elif top == '/ground_truth/attitude':
                rows['att'].append((_t(m.header.stamp), m.vector.x, m.vector.y, m.vector.z))
            elif top == '/ground_truth/wheel_slip':
                rows['slip'].append(tuple(m.data))
            elif top == '/ground_truth/gnss_fix':
                rows['fixtype'].append(m.data)
            elif top == '/localization/odom':
                tw = m.twist.twist
                rows['odom'].append((_t(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
                                     _yaw(m.pose.pose.orientation), tw.linear.x, tw.linear.y,
                                     tw.angular.z))
            elif top == '/localization/pose':
                rows['slam_pose'].append((_t(m.header.stamp), m.pose.pose.position.x,
                                          m.pose.pose.position.y, _yaw(m.pose.pose.orientation)))
            elif top == '/localization/estimator_status':
                rows['status'].append(m.data)
            elif top == '/ground_truth/track' and not rows['track']:
                pts = [(c.point.x, c.point.y) for arr in (m.blue_cones, m.yellow_cones, m.orange_cones,
                                                         m.big_orange_cones, m.unknown_color_cones)
                       for c in arr]
                rows['track'] = pts
    out = {}
    for k in ('imu', 'wheels', 'gnss_fix', 'gnss_vel', 'truth', 'att', 'odom', 'slam_pose'):
        out[k] = np.array(sorted(rows[k]), float) if rows[k] else np.zeros((0, 7))
    out['lio'] = np.array(sorted(rows['lio']), float) if rows['lio'] else np.zeros((0, 129))
    out['slip'] = np.array(rows['slip'], float)
    out['fixtype'] = np.array(rows['fixtype'], dtype=object)
    out['status'] = np.array(rows['status'], dtype=object)
    out['track'] = np.array(rows['track'], float).reshape(-1, 2)
    rows['cones'].sort(key=lambda r: r[0])
    out['cones_t'] = np.array([r[0] for r in rows['cones']], float)
    out['cones'] = np.array([r[1] for r in rows['cones']] + [None], dtype=object)[:-1]
    np.savez_compressed(cache, **out)
    return out


def lio_fields(row):
    """Split one /localization/lidar_odometry row into named parts."""
    q = row[6:10]
    x, y, z, w = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    return {'t': row[0], 't_prev': row[1], 'valid': bool(row[2]), 'dp': row[3:6], 'dR': R,
            'points_in': row[10], 'points_used': row[11], 'dropped': row[12], 'fitness': row[13],
            'ms': row[14], 'info': row[15:51].reshape(6, 6), 'info_near': row[51:87].reshape(6, 6),
            'info_far': row[87:123].reshape(6, 6), 'eigen': row[123:129]}
