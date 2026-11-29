"""
ESKF node: the error-state EKF (eskf/) on the IMU, the wheel speeds, the GNSS and the
lidar odometry.  It replaces odometry_node.py and publishes the same topics, so the cone
SLAM and the rest of the stack run unchanged.

  in   /imu/data                       sensor_msgs/Imu (MTi-8, 200 Hz)
       /ros_can/wheel_speeds           eufs_msgs/WheelSpeedsStamped (rpm, steer angle)
       /gnss/fix, /gnss/vel            sensor_msgs/NavSatFix, TwistWithCovarianceStamped
                                       (east/north/up), when GNSS is on
       /localization/lidar_odometry    falcon_msgs/LidarOdometry (lidar_odometry_node.py)
  out  /localization/odom              nav_msgs/Odometry, odom frame: planar pose of
                                       base_footprint (x, y, yaw), body velocity and yaw rate
       TF odom -> base_footprint       planar, at every IMU sample
       /localization/odom3d            nav_msgs/Odometry with roll and pitch and z
       /localization/gnss_pose         geometry_msgs/PoseStamped in east/north/up, once
                                       the GNSS is aligned (the global layer)
       /localization/estimator_status  std_msgs/String, JSON at 10 Hz: accepted and
                                       rejected updates per sensor, last NIS, lidar
                                       directions used, biases, wheel scale

Measurements arrive late (lidar matching, GNSS receiver), so the node holds every message
for `lag_s` and runs them in stamp order (eskf/engine.py); what it publishes is moved
forward to the newest IMU sample, so there is no added delay.
"""

import json
import math

import numpy as np
import rclpy
from eufs_msgs.msg import WheelSpeedsStamped
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from falcon_localization.eskf import engine as eng
from falcon_localization.eskf import so3, updates
from falcon_localization.eskf.filter import DEFAULTS as FILTER_DEFAULTS

try:
    from falcon_msgs.msg import LidarOdometry
except ImportError:                       # falcon_msgs built before LidarOdometry existed
    LidarOdometry = None

WGS84_A, WGS84_E2 = 6378137.0, 6.69437999014e-3


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def lla_to_enu(lat, lon, h, origin):
    lat0, lon0, h0 = origin
    s = math.sin(math.radians(lat0))
    rn = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)
    rm = rn * (1.0 - WGS84_E2) / (1.0 - WGS84_E2 * s * s)
    return np.array([math.radians(lon - lon0) * rn * math.cos(math.radians(lat0)),
                     math.radians(lat - lat0) * rm, h - h0])


def quat(R):
    """(x, y, z, w) of a rotation matrix."""
    t = np.trace(R)
    if t > 0:
        s = 0.5 / math.sqrt(t + 1.0)
        return ((R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s)
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
    q = [0.0, 0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (R[j, i] + R[i, j]) / s
    q[k] = (R[k, i] + R[i, k]) / s
    q[3] = (R[k, j] - R[j, k]) / s
    return tuple(q)


class EskfNode(Node):
    def __init__(self):
        super().__init__('eskf')
        p = self.declare_parameter
        p('odom_frame', 'odom')
        p('base_frame', 'base_footprint')
        p('wheelbase', 1.53)
        p('track', 1.20)                  # front track
        p('track_rear', 0.0)              # 0 = same as the front
        p('wheel_radius', 0.2525)
        p('imu_in_base', [0.0, 0.0, 0.2525])
        p('lag_s', 0.2)
        p('publish_every', 1)             # publish at every n-th IMU sample
        p('gnss_origin', [0.0])           # lat, lon, h; [0.0] = first fix
        p('lidar_dof_mask', [True] * 6)   # tx ty tz rx ry rz the lidar update may use
        for k, v in {**eng.DEFAULTS, **FILTER_DEFAULTS}.items():
            if k in ('lidar_dof_mask',):
                continue
            if isinstance(v, (list, tuple)):
                p(k, [float(x) for x in v])
            elif v is None:
                continue
            else:
                p(k, v)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        cfg = {k: g(k) for k in {**eng.DEFAULTS, **FILTER_DEFAULTS} if self.has_parameter(k)}
        mask = [bool(x) for x in g('lidar_dof_mask')]
        cfg['lidar_dof_mask'] = None if all(mask) else mask
        geo = updates.Geometry(g('wheelbase'), g('track'), g('wheel_radius'), g('imu_in_base'),
                               track_rear=g('track_rear'))
        self.eng = eng.Engine(geometry=geo, lag=float(g('lag_s')), **cfg)
        self.radius = float(g('wheel_radius'))
        self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
        origin = [float(x) for x in g('gnss_origin')]
        self.origin = tuple(origin) if len(origin) == 3 else None
        self.pub_every = max(1, int(g('publish_every')))
        self._n_imu = 0
        self._vel = {}                    # GNSS velocities by stamp
        self._ms = []

        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/localization/odom', 50)
        self.odom3d_pub = self.create_publisher(Odometry, '/localization/odom3d', 50)
        self.gnss_pose_pub = self.create_publisher(PoseStamped, '/localization/gnss_pose', 10)
        self.status_pub = self.create_publisher(String, '/localization/estimator_status', 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(WheelSpeedsStamped, '/ros_can/wheel_speeds', self._wheel_cb, 50)
        self.create_subscription(NavSatFix, '/gnss/fix', self._fix_cb, 10)
        self.create_subscription(TwistWithCovarianceStamped, '/gnss/vel', self._vel_cb, 10)
        if LidarOdometry is not None:
            self.create_subscription(LidarOdometry, '/localization/lidar_odometry',
                                     self._lidar_cb, 20)
        self.create_timer(0.1, self._status)
        self.get_logger().info(
            f"ESKF: IMU + wheels + NHC + ZUPT, GNSS vel {'on' if cfg['use_gnss_velocity'] else 'off'}"
            f" / pos {'on' if cfg['use_gnss_position'] else 'off'}, lidar "
            f"{cfg['lidar_mode'] if cfg['use_lidar'] else 'off'} (dofs {mask}), lag {g('lag_s')} s")

    # ------------------------------------------------------------------ #
    def _imu_cb(self, msg):
        t = stamp_s(msg.header.stamp)
        w, a = msg.angular_velocity, msg.linear_acceleration
        self.eng.push(('imu', t, (w.x, w.y, w.z), (a.x, a.y, a.z)))
        t0 = self.get_clock().now().nanoseconds
        self.eng.process(now=t)
        self._ms.append((self.get_clock().now().nanoseconds - t0) * 1e-6)
        self._n_imu += 1
        if self._n_imu % self.pub_every == 0:
            self._publish(msg.header.stamp)

    def _wheel_cb(self, msg):
        s = msg.speeds
        k = 2.0 * math.pi * self.radius / 60.0
        self.eng.push(('wheels', stamp_s(msg.header.stamp),
                       (s.lf_speed * k, s.rf_speed * k, s.lb_speed * k, s.rb_speed * k),
                       float(s.steering)))

    def _vel_cb(self, msg):
        v = msg.twist.twist.linear
        sv = math.sqrt(max(msg.twist.covariance[0], 1e-6))
        self._vel[round(stamp_s(msg.header.stamp), 3)] = ((v.x, v.y, v.z), sv)
        if len(self._vel) > 50:
            self._vel.pop(next(iter(self._vel)))

    def _fix_cb(self, msg):
        if msg.status.status < 0:
            return
        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude, msg.altitude)
        t = stamp_s(msg.header.stamp)
        vel = self._vel.pop(round(t, 3), None)
        if vel is None:
            return
        pos = lla_to_enu(msg.latitude, msg.longitude, msg.altitude, self.origin)
        sh = math.sqrt(max(msg.position_covariance[0], 1e-6))
        sv = math.sqrt(max(msg.position_covariance[8], 1e-6))
        self.eng.push(('gnss', t, pos, np.asarray(vel[0]), sh, sv, vel[1]))

    def _lidar_cb(self, msg):
        if not msg.valid:
            return
        q = msg.delta.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        dR = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                       [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                       [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        dp = np.array([msg.delta.position.x, msg.delta.position.y, msg.delta.position.z])
        info = np.asarray(msg.information, float).reshape(6, 6)
        self.eng.push(('lidar', stamp_s(msg.header.stamp), stamp_s(msg.prev_stamp), dp, dR, info))

    # ------------------------------------------------------------------ #
    def _publish(self, stamp):
        out = self.eng.base_output()
        if out is None:
            return
        _, pb, R, vb, w = out
        f = self.eng.f
        yaw = so3.yaw(R)
        cov = np.zeros(36)
        cov[0], cov[1], cov[6], cov[7] = f.P[0, 0], f.P[0, 1], f.P[1, 0], f.P[1, 1]
        cov[14] = cov[21] = cov[28] = 1e-3
        cov[35] = f.P[8, 8]
        tw = np.zeros(36)
        Rt = R.T
        Pv = Rt @ f.P[3:6, 3:6] @ R
        tw[0], tw[1], tw[6], tw[7] = Pv[0, 0], Pv[0, 1], Pv[1, 0], Pv[1, 1]
        tw[14] = tw[21] = tw[28] = 1e-3
        tw[35] = f.P[11, 11] + self.eng.cfg['gyro_noise_density'] ** 2 / max(f.imu_dt, 1e-3)

        for pub, planar in ((self.odom_pub, True), (self.odom3d_pub, False)):
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = self.odom_frame
            o.child_frame_id = self.base_frame
            o.pose.pose.position.x, o.pose.pose.position.y = float(pb[0]), float(pb[1])
            if planar:
                o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            else:
                o.pose.pose.position.z = float(pb[2])
                (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
                 o.pose.pose.orientation.z, o.pose.pose.orientation.w) = quat(R)
            o.pose.covariance = cov.tolist()
            o.twist.twist.linear.x, o.twist.twist.linear.y = float(vb[0]), float(vb[1])
            o.twist.twist.linear.z = 0.0 if planar else float(vb[2])
            o.twist.twist.angular.z = float(w[2])
            o.twist.covariance = tw.tolist()
            pub.publish(o)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x, tf.transform.translation.y = float(pb[0]), float(pb[1])
        tf.transform.rotation.z, tf.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tf)

        if self.eng.gnss_aligned:
            g = PoseStamped()
            g.header.stamp = stamp
            g.header.frame_id = 'enu'
            pe = so3.rot_z(f.psi) @ pb + f.tg
            g.pose.position.x, g.pose.position.y, g.pose.position.z = (float(v) for v in pe)
            ye = yaw + f.psi
            g.pose.orientation.z, g.pose.orientation.w = math.sin(ye / 2), math.cos(ye / 2)
            self.gnss_pose_pub.publish(g)

    def _status(self):
        f = self.eng.f
        if not f.initialized:
            return
        if not getattr(self, '_start_logged', False):
            self._start_logged = True
            self.get_logger().info(
                f"ESKF started at t {f.t:.3f} s ({'moving start: the car was already rolling' if self.eng.moving_start else 'static start'}); "
                f"gyro bias {[round(x, 5) for x in f.bg]} rad/s")
        roll, pitch, _ = so3.rpy(f.R)
        ms = self._ms[-200:]
        s = {
            't': f.t,
            'stats': self.eng.stats,
            'nis': {k: round(v, 3) for k, v in self.eng.last_nis.items()},
            'wheel_scale': round(f.k, 5),
            'gyro_bias': [round(x, 6) for x in f.bg],
            'accel_bias': [round(x, 4) for x in f.ba],
            'roll_pitch_deg': [round(math.degrees(roll), 3), round(math.degrees(pitch), 3)],
            'gnss_aligned': self.eng.gnss_aligned,
            'velocity_resets': self.eng.resets,
            'psi_deg': round(math.degrees(f.psi), 3),
            'ms_per_imu': round(float(np.mean(ms)), 4) if ms else None,
        }
        self.status_pub.publish(String(data=json.dumps(s)))


def main(args=None):
    rclpy.init(args=args)
    node = EskfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
