"""
Lidar odometry node: lidar_odometry.py on every scan, for the ESKF.

  in   /lidar/points                   sensor_msgs/PointCloud2 in the lidar frame
       /localization/odom3d            nav_msgs/Odometry from the ESKF: the guess for
                                       the motion between two scans
  out  /localization/lidar_odometry    falcon_msgs/LidarOdometry: the motion since the
                                       previous scan and its information matrix
       /lidar/points_ds                sensor_msgs/PointCloud2: the thinned scan in
                                       base_footprint (small enough to record in a bag)
       /localization/lidar_pose        geometry_msgs/PoseStamped: the pose in the lidar's
                                       own map (it drifts; for debugging)

The lidar mount (x, y, z, roll, pitch, yaw in base_footprint) comes from the vehicle
profile through the launch.  Scans are processed in a worker thread, so a slow match
never blocks the callbacks; a scan that arrives while the last one is still running is
skipped and counted.
"""

import array
import bisect
import collections
import math
import threading

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header

from falcon_localization.eskf import so3
from falcon_localization.lidar_odometry import DEFAULTS, LidarOdometry
from falcon_msgs.msg import LidarOdometry as LidarOdometryMsg


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def to_time(t):
    sec = math.floor(t)
    return Time(sec=int(sec), nanosec=int(round((t - sec) * 1e9)) % 1000000000)


def cloud_xyz(msg):
    """(n, 3) float64 points of a PointCloud2 with float32 x, y, z fields, and the
    per-point time offsets (s, relative to the header stamp) if the cloud has a float32
    `t` or `time` field, else None."""
    off = {f.name: f.offset for f in msg.fields}
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
    xyz = np.empty((n, 3))
    for i, k in enumerate('xyz'):
        xyz[:, i] = buf[:, off[k]:off[k] + 4].copy().view(np.float32).ravel()
    tkey = 't' if 't' in off else ('time' if 'time' in off else None)
    times = None
    if tkey is not None:
        times = buf[:, off[tkey]:off[tkey] + 4].copy().view(np.float32).ravel().astype(float)
    return xyz, times


def xyz_cloud(points, frame, stamp):
    msg = PointCloud2()
    msg.header = Header(frame_id=frame, stamp=stamp)
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, k in enumerate('xyz')]
    msg.is_bigendian, msg.point_step, msg.is_dense = False, 12, True
    msg.row_step = 12 * len(points)
    # array('B'), not bytes: rclpy checks a bytes value byte by byte in Python, which took
    # about 0.2 s for one scan.
    msg.data = array.array('B', np.asarray(points, np.float32).tobytes())
    return msg


def pose_matrix(o):
    q = o.pose.pose.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    p = o.pose.pose.position
    T[:3, 3] = (p.x, p.y, p.z)
    return T


class LidarOdometryNode(Node):
    def __init__(self):
        super().__init__('lidar_odometry')
        p = self.declare_parameter
        p('lidar_mount', [0.423, 0.0, 0.57, 0.0, 0.0, 0.0])   # x y z (m), roll pitch yaw (deg)
        p('base_frame', 'base_footprint')
        p('points_topic', '/lidar/points')
        p('deskewed_topic', '')               # also publish the de-skewed full cloud here
        p('odom_topic', '/localization/odom3d')   # motion guess (the old EKF: /localization/odom)
        for k, v in DEFAULTS.items():
            p(k, [float(x) for x in v] if isinstance(v, list) else v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        cfg = {k: g(k) for k in DEFAULTS}
        self.lo = LidarOdometry(**cfg)
        m = [float(v) for v in g('lidar_mount')]
        self.T_bl = np.eye(4)
        self.T_bl[:3, :3] = so3.from_rpy(*(math.radians(a) for a in m[3:6]))
        self.T_bl[:3, 3] = m[0:3]
        self.base_frame = g('base_frame')
        self._odom_t = collections.deque(maxlen=2000)
        self._odom_T = collections.deque(maxlen=2000)
        self._busy = False
        self._skipped = 0
        self._last_scan_odom = None
        self.pub = self.create_publisher(LidarOdometryMsg, '/localization/lidar_odometry', 20)
        self.ds_pub = self.create_publisher(PointCloud2, '/lidar/points_ds', 5)
        self.pose_pub = self.create_publisher(PoseStamped, '/localization/lidar_pose', 10)
        self.deskew_pub = (self.create_publisher(PointCloud2, g('deskewed_topic'), 5)
                           if g('deskewed_topic') else None)
        self.create_subscription(Odometry, g('odom_topic'), self._odom_cb, 100)
        self.create_subscription(PointCloud2, g('points_topic'), self._cloud_cb,
                                 qos_profile_sensor_data)
        self.get_logger().info(
            f"Lidar odometry on {g('points_topic')}: voxels {cfg['near_voxel']}/{cfg['far_voxel']} m "
            f"split at {cfg['near_range']} m, map {cfg['map_voxel']} m for {cfg['map_horizon']} scans, "
            f"repeat-sighting {cfg['rule_hits']}/{cfg['rule_window']}")

    def _odom_cb(self, msg):
        self._odom_t.append(stamp_s(msg.header.stamp))
        self._odom_T.append(pose_matrix(msg))

    def _odom_at(self, t):
        ts = self._odom_t
        if len(ts) < 2 or t < ts[0] or t > ts[-1] + 0.05:
            return None
        i = min(max(bisect.bisect_left(ts, t), 1), len(ts) - 1)
        a, b = self._odom_T[i - 1], self._odom_T[i]
        u = 0.0 if ts[i] == ts[i - 1] else min(max((t - ts[i - 1]) / (ts[i] - ts[i - 1]), 0.0), 1.0)
        T = b.copy()
        T[:3, 3] = a[:3, 3] + u * (b[:3, 3] - a[:3, 3])
        T[:3, :3] = a[:3, :3] @ so3.exp(u * so3.log(a[:3, :3].T @ b[:3, :3]))
        return T

    def _deskew(self, pts, times, t, T_end, bins=20):
        """Move every point to where it would be at the scan stamp t.

        A spinning or scanning lidar takes about 0.1 s per scan, and at 15 m/s the car
        moves 1.5 m in that time.  Each point is moved by the ESKF's motion between its
        own time and t (in `bins` time slices, which is enough at 10 Hz)."""
        T_end_inv = np.linalg.inv(T_end)
        edges = np.linspace(times.min(), times.max() + 1e-9, bins + 1)
        idx = np.clip(np.digitize(times, edges) - 1, 0, bins - 1)
        out = pts.copy()
        for b in range(bins):
            sel = idx == b
            if not np.any(sel):
                continue
            T_b = self._odom_at(t + 0.5 * (edges[b] + edges[b + 1]))
            if T_b is None:
                continue
            M = T_end_inv @ T_b
            out[sel] = pts[sel] @ M[:3, :3].T + M[:3, 3]
        return out

    def _cloud_cb(self, msg):
        if self._busy:
            self._skipped += 1
            return
        self._busy = True
        threading.Thread(target=self._work, args=(msg,), daemon=True).start()

    def _work(self, msg):
        try:
            t = stamp_s(msg.header.stamp)
            pts, times = cloud_xyz(msg)
            pts = pts @ self.T_bl[:3, :3].T + self.T_bl[:3, 3]
            T_odom = self._odom_at(t)
            if times is not None and T_odom is not None:
                pts = self._deskew(pts, times, t, T_odom)
            if self.deskew_pub is not None:
                # For the cone detector: a scan that takes 0.1 s smears a cone by the
                # car's motion (0.3 m at 3 m/s), and the SLAM then rejects its sightings.
                self.deskew_pub.publish(xyz_cloud(pts[np.isfinite(pts[:, 0])], self.base_frame,
                                                  msg.header.stamp))
            guess = None
            if T_odom is not None and self._last_scan_odom is not None:
                guess = np.linalg.inv(self._last_scan_odom) @ T_odom
            prev_t = self.lo.t_prev
            out = self.lo.process(t, pts, guess)
            self._last_scan_odom = T_odom
            self._publish(msg.header.stamp, prev_t, out, guess is None)
        except Exception as e:                        # keep the node alive
            self.get_logger().error(f'lidar odometry failed: {e!r}')
        finally:
            self._busy = False

    def _publish(self, stamp, prev_t, out, no_guess):
        if len(out['thinned']):
            self.ds_pub.publish(xyz_cloud(out['thinned'], self.base_frame, stamp))
        m = LidarOdometryMsg()
        m.header.stamp = stamp
        m.header.frame_id = self.base_frame
        m.prev_stamp = to_time(prev_t) if prev_t is not None else Time()
        m.valid = bool(out['valid']) and prev_t is not None
        m.status = out['status'] + (' no_guess' if no_guess else '')
        m.points_in = int(out['points_in'])
        m.points_used = int(out['points_used'])
        m.points_dropped_dynamic = int(out['points_dropped_dynamic'])
        m.fitness = float(out['fitness'])
        m.time_ms = float(out['ms'])
        m.near_range = float(self.lo.cfg['near_range'])
        m.rot_length = 10.0
        if 'delta' in out:
            d = out['delta']
            m.delta.position.x, m.delta.position.y, m.delta.position.z = (float(v) for v in d[:3, 3])
            q = _quat(d[:3, :3])
            m.delta.orientation.x, m.delta.orientation.y, m.delta.orientation.z, m.delta.orientation.w = q
            m.information = [float(v) for v in out['info'].ravel()]
            m.information_near = [float(v) for v in out['info_near'].ravel()]
            m.information_far = [float(v) for v in out['info_far'].ravel()]
            m.eigenvalues = [float(v) for v in out['eigen']]
        else:
            m.delta.orientation.w = 1.0
        self.pub.publish(m)
        if 'T' in out:
            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = 'lidar_map'
            T = out['T']
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in T[:3, 3])
            q = _quat(T[:3, :3])
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
            self.pose_pub.publish(ps)


def _quat(R):
    from falcon_localization.eskf_node import quat
    return quat(R)


def main(args=None):
    rclpy.init(args=args)
    node = LidarOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
