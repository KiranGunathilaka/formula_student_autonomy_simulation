"""
MPC Controller Node
-------------------
Follows /planning/path (nav_msgs/Path) with the model predictive controller of mpc.py
and publishes Ackermann commands, in place of the pure pursuit node.

Every control step:
  1. move the path into `base_frame` with the latest TF (as pure pursuit does);
  2. read the forward speed from the odometry (`odom_topic`, the estimator's output);
  3. solve the MPC (mpc.solve) from the last steering command;
  4. send the first steering angle and a speed that rises at most `max_accel` per
     second towards the allowed speed of the path ahead.  Set `max_accel` above what
     the car can do (mpc.accel_limit: 2.4 m/s^2 at most), so the speed command leads
     the car and the throttle stays full until the braking point.

It also publishes the predicted path of the car on `prediction_topic` for RViz, and
logs the solve time and the lateral error every `log_period_sec`.

Safety (as pure pursuit):
  - no path within `path_timeout_sec` (ROS time): stop;
  - /planning/finished: the speed ramps down at `stop_decel` to a stop, still
    steering along the path.
"""

import math
import time

import numpy as np
import rclpy
import rclpy.duration
import rclpy.time
import tf2_ros
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool

from falcon_planning import mpc


class MpcNode(Node):

    def __init__(self):
        super().__init__('mpc_node')
        p = self.declare_parameter
        p('path_topic', '/planning/path')
        p('finished_topic', '/planning/finished')
        p('cmd_topic', '/cmd')
        p('odom_topic', '/localization/odom')
        p('prediction_topic', '/planning/mpc_prediction')
        p('base_frame', 'base_footprint')
        p('wheelbase', 1.53)
        p('rear_axle_x', float('nan'))          # nan: -wheelbase / 2 (base_footprint mid-wheelbase)
        p('max_steering_angle', 0.3665)        # rad, ADS-DV AI limit (21 deg)
        p('target_speed', 6.0)                 # m/s
        p('min_speed', 1.0)
        p('max_lateral_accel', 4.0)            # m/s^2
        p('max_accel', 3.0)                    # m/s^2
        p('max_decel', 4.0)                    # m/s^2
        p('stop_decel', 4.0)
        p('horizon', 25)
        p('step_sec', 0.06)
        p('delay_sec', 0.1)                    # actuator delay predicted over
        p('speed_lead_sec', 0.4)               # send the speed allowed this far ahead
        p('end_speed', float('nan'))           # m/s at the end of the seen path: nan = min_speed,
                                               # -1 = the speed of a full-lock corner (mpc.end_speed)
        p('max_lateral_accel_tight', 4.5)      # m/s^2 in corners near the steering limit
        # Drive limits for the planned acceleration (mpc.accel_limit); vehicle_mass 0:
        # a constant max_accel instead.
        p('vehicle_mass', 300.0)               # kg
        p('wheel_radius', 0.254)               # m
        p('axle_torque_max', 195.0)            # N m
        p('power_max', 5000.0)                 # W
        p('rolling_coeff', 0.015)
        p('drag_area', 0.229)                  # m^2
        p('q_lateral', 10.0)
        p('q_heading', 3.0)
        p('r_rate', 100.0)
        p('r_feedforward', 0.5)
        p('control_rate_hz', 20.0)
        p('path_timeout_sec', 0.5)
        p('log_period_sec', 10.0)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        L = float(g('wheelbase'))
        rear = float(g('rear_axle_x'))
        self._cfg = mpc.MpcConfig(
            wheelbase=L, l_r=(L / 2.0 if math.isnan(rear) else -rear), horizon=int(g('horizon')),
            dt=float(g('step_sec')), delta_max=float(g('max_steering_angle')), delay=float(g('delay_sec')),
            q_y=float(g('q_lateral')), q_psi=float(g('q_heading')), r_rate=float(g('r_rate')),
            r_ff=float(g('r_feedforward')), v_max=float(g('target_speed')), v_min=float(g('min_speed')),
            a_lat=float(g('max_lateral_accel')), a_max=float(g('max_accel')), a_dec=float(g('max_decel')),
            speed_lead=float(g('speed_lead_sec')), a_lat_tight=float(g('max_lateral_accel_tight')),
            v_end=None if math.isnan(float(g('end_speed'))) else float(g('end_speed')),
            mass=float(g('vehicle_mass')), wheel_radius=float(g('wheel_radius')),
            axle_torque_max=float(g('axle_torque_max')), power_max=float(g('power_max')),
            rolling_coeff=float(g('rolling_coeff')), drag_area=float(g('drag_area')))
        self._base_frame = g('base_frame')
        self._max_accel = float(g('max_accel'))
        self._stop_decel = float(g('stop_decel'))
        self._path_timeout = float(g('path_timeout_sec'))
        self._dt = 1.0 / float(g('control_rate_hz'))
        self._log_period = float(g('log_period_sec'))

        self._path_pts = None
        self._path_frame = None
        self._path_time = None
        self._v = 0.0
        self._last_speed = 0.0
        self._last_steer = 0.0
        self._finished = False
        self._stop_speed = None
        self._stats = {'solve': [], 'e_y': []}
        self._last_log = None

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self.create_subscription(Path, g('path_topic'), self._path_cb, 10)
        self.create_subscription(Odometry, g('odom_topic'), self._odom_cb, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, g('finished_topic'), self._finished_cb, latched)
        self._cmd_pub = self.create_publisher(AckermannDriveStamped, g('cmd_topic'), 10)
        self._pred_pub = self.create_publisher(Path, g('prediction_topic'), 10)
        self.create_timer(self._dt, self._control_loop)
        c = self._cfg
        acc = (f'acc<=motor ({mpc.accel_limit(0.0, c):.2f} m/s^2 at 0, {mpc.accel_limit(10.0, c):.2f} at 10 m/s)'
               if c.mass > 0 else f'acc<={c.a_max}')
        self.get_logger().info(
            f'MPC ready | N={c.horizon} x {c.dt}s | delay {c.delay}s | v<={c.v_max}m/s | lat<={c.a_lat} '
            f'{acc} dec<={c.a_dec} m/s^2 | path end {mpc.end_speed(c):.2f} m/s | wb={c.wheelbase}m | '
            f'steer<={c.delta_max:.3f}rad | '
            f'cmd -> {g("cmd_topic")}')

    def _path_cb(self, msg):
        self._path_pts = np.array([(q.pose.position.x, q.pose.position.y) for q in msg.poses],
                                  dtype=float).reshape(-1, 2)
        self._path_frame = msg.header.frame_id or self._base_frame
        self._path_time = self.get_clock().now()

    def _odom_cb(self, msg):
        self._v = float(msg.twist.twist.linear.x)

    def _finished_cb(self, msg):
        if msg.data and not self._finished:
            self.get_logger().info(f'Laps done: braking to a stop at {self._stop_decel} m/s^2 along the path')
        self._finished = msg.data

    def _control_loop(self):
        if self._path_pts is None or len(self._path_pts) < 2 or \
                (self.get_clock().now() - self._path_time).nanoseconds * 1e-9 > self._path_timeout:
            self._publish_cmd(0.0, 0.0)
            return
        path = self._path_in_base()
        if path is None:
            self._publish_cmd(0.0, 0.0)
            return
        ahead = path[int(np.argmin(np.hypot(path[:, 0], path[:, 1]))):]
        if len(ahead) < 2:
            self._publish_cmd(0.0, self._last_steer)
            return
        t0 = self.get_clock().now()
        w0 = time.perf_counter()
        r = mpc.solve(ahead, self._v, self._last_steer, self._cfg)
        self._stats['solve'].append(time.perf_counter() - w0)
        self._stats['e_y'].append(abs(r.e_y))
        speed = min(r.speed, self._last_speed + self._max_accel * self._dt)
        if self._finished:
            if self._stop_speed is None:
                self._stop_speed = self._last_speed
            self._stop_speed = max(0.0, self._stop_speed - self._stop_decel * self._dt)
            speed = min(speed, self._stop_speed)
        self._publish_cmd(speed, r.steering if r.ok else self._last_steer)
        self._publish_prediction(r.predicted, t0)
        self._log()

    def _path_in_base(self):
        if self._path_frame == self._base_frame:
            return self._path_pts
        try:
            tf = self._tf_buffer.lookup_transform(self._base_frame, self._path_frame, rclpy.time.Time(),
                                                  timeout=rclpy.duration.Duration(seconds=0.02))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            self.get_logger().warn(f'No TF {self._path_frame} -> {self._base_frame}: {e}',
                                   throttle_duration_sec=2.0)
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        p = self._path_pts
        return np.stack([c * p[:, 0] - s * p[:, 1] + tf.transform.translation.x,
                         s * p[:, 0] + c * p[:, 1] + tf.transform.translation.y], axis=1)

    def _publish_cmd(self, speed, steering):
        self._last_speed, self._last_steer = float(speed), float(steering)
        cmd = AckermannDriveStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = self._base_frame
        cmd.drive.speed = float(speed)
        cmd.drive.steering_angle = float(steering)
        self._cmd_pub.publish(cmd)

    def _publish_prediction(self, pts, stamp):
        out = Path()
        out.header.stamp = stamp.to_msg()
        out.header.frame_id = self._base_frame
        for x, y in pts:
            ps = PoseStamped()
            ps.header = out.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            out.poses.append(ps)
        self._pred_pub.publish(out)

    def _log(self):
        now = self.get_clock().now()
        if self._last_log is None:
            self._last_log = now
        if (now - self._last_log).nanoseconds * 1e-9 < self._log_period or not self._stats['solve']:
            return
        t = np.array(self._stats['solve']) * 1e3
        e = np.array(self._stats['e_y'])
        self.get_logger().info(f'MPC solve ms (median/p95/max) {np.median(t):.1f}/{np.percentile(t, 95):.1f}/'
                               f'{t.max():.1f}; |e_y| m (median/p95/max) {np.median(e):.3f}/'
                               f'{np.percentile(e, 95):.3f}/{e.max():.3f}; speed {self._v:.2f} m/s')
        self._stats = {'solve': [], 'e_y': []}
        self._last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = MpcNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
