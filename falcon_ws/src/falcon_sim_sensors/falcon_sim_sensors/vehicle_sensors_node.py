"""
Simulated ADS-DV CAN, Xsens MTi-8 and ZED-F9P GNSS, from the simulator's true state.

The stack's localisation reads only what the real car gives it, so in simulation
this node stands in for three drivers:

  /ros_can/wheel_speeds  eufs_msgs/WheelSpeedsStamped, 100 Hz: four wheel speeds in
                         whole rpm and the steer angle in rad (left positive), as the
                         EUFS / Bristol ros_can bridge publishes them from the ADS-DV's
                         VCU2AI_Speeds and VCU2AI_Steer messages
  /imu/data              sensor_msgs/Imu, every true-state message (200 Hz): MTi-8
                         angular rate and specific force with its noise and bias, no
                         orientation (the Xsens ROS 2 driver's topic)
  /gnss/fix, /gnss/vel   sensor_msgs/NavSatFix and geometry_msgs/TwistWithCovariance-
                         Stamped (east/north/up, frame `enu`) at `gnss_rate_hz`, only
                         when gnss_mode is single or rtk (models.GnssModel)

For the evaluation it also publishes what no real sensor gives:
  /ground_truth/attitude   geometry_msgs/Vector3Stamped: true roll, pitch (body tilt
                           of models.TiltModel) and yaw in the map frame (rad)
  /ground_truth/wheel_slip std_msgs/Float64MultiArray: slip ratio of fl, fr, rl, rr
  /ground_truth/gnss_fix   std_msgs/String: the receiver's true fix type per epoch

Inputs (EUFS race car plugin): /ground_truth/state (map frame = the car's spawn pose,
body velocities, 200 Hz) and /ground_truth/wheel_speeds (its `steering` is the applied
steer angle).  `spawn_pose` (x, y, yaw in the world, which is also east/north) turns the
map-frame truth into world coordinates for the GNSS.

Optional effects, each off by default so older runs stay comparable:
  slip_model  wheel slip under throttle and braking, spin and lock events
  imu_tilt    pitch and roll from the suspension and a ground slope (`ground_grade`),
              so gravity leaks into the accelerometer as on a real car.  The Gazebo
              lidar stays level, so lidar odometry in this mode must not use roll,
              pitch or height.

`rolling_radius_error` is an assumption: the tyre's effective rolling radius is not the
nominal one (the EUFS wheel mesh is 505 mm, the ADS-DV CAD tyre 515 mm, 2 % apart);
+1 % means the true radius is 1 % larger than the radius the localisation uses, so it
reads speeds 1 % low.  Every run uses the same `seed`; each model draws from its own
stream, so switching GNSS or slip on does not change the IMU noise.
"""

import collections
import math

import numpy as np
import rclpy
from eufs_msgs.msg import CarState, WheelSpeedsStamped
from geometry_msgs.msg import TwistWithCovarianceStamped, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from std_msgs.msg import Float64MultiArray, String

from falcon_sim_sensors import models


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class VehicleSensorsSim(Node):
    def __init__(self):
        super().__init__('vehicle_sensors_sim')
        p = self.declare_parameter
        p('wheelbase', 1.53)                 # ADS-DV Specifications & Dimensions, section 5
        p('track', 1.20)
        p('wheel_radius', 0.2525)            # nominal (EUFS wheel mesh 505 mm)
        p('rolling_radius_error', 0.01)      # assumption, see the module docstring
        p('wheel_rate_hz', 100.0)            # VCU2AI_Speeds every 10 ms (SIS p. 9)
        p('rpm_step', 1.0)                   # uint16 rpm (fs-ai_api.c)
        p('steer_step_deg', 0.1)             # 0.1 deg raw scaling (fs-ai_api.c)
        p('steer_offset_deg', 0.0)
        p('imu_frame', 'imu_link')
        p('gyro_noise_density_dps', 0.003)   # MTi-8 leaflet, deg/s/sqrt(Hz)
        p('gyro_bias_stability_dph', 6.0)    # deg/h
        p('accel_noise_density_ug', 70.0)    # ug/sqrt(Hz)
        p('accel_bias_stability_ug', 40.0)   # ug
        p('bias_tau_s', 100.0)               # Gauss-Markov time constant (assumption)
        p('seed', 1)
        p('spawn_pose', [0.0, 0.0, 0.0])     # x, y, yaw of the map frame in the world
        p('slip_model', False)
        p('imu_tilt', False)
        p('pitch_per_g_deg', 1.5)            # assumption: stiff race-car suspension
        p('roll_per_g_deg', 2.0)
        p('ground_grade', [0.01, 0.005])     # m/m east and north (a 1 % car park slope)
        p('gnss_mode', 'off')                # off | single | rtk
        p('gnss_rate_hz', 10.0)              # ZED-F9P navigation rate
        p('gnss_latency_s', 0.05)            # fix arrives this late (its stamp is the epoch)
        p('gnss_lever_arm', [0.463, 0.068, 0.477])   # antenna in base_footprint (ADS-DV)
        p('gnss_origin', [52.0786, -1.0169, 150.0])  # lat, lon, h of world (0, 0, 0)
        p('gnss_outages', [0.0])             # flat list of start, end pairs (s); [0.0] = none
        p('imu_time_offset_s', 0.0)          # added to the IMU stamps (clock error)
        p('wheel_time_offset_s', 0.0)        # added to the CAN stamps
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self._L, self._t = float(g('wheelbase')), float(g('track'))
        self._lf = self._lr = self._L / 2    # base_footprint is mid-wheelbase
        self._radius_true = float(g('wheel_radius')) * (1.0 + float(g('rolling_radius_error')))
        self._wheel_period = 1.0 / float(g('wheel_rate_hz'))
        self._rpm_step = float(g('rpm_step'))
        self._steer_step = float(g('steer_step_deg')) * models.DEG
        self._steer_offset = float(g('steer_offset_deg')) * models.DEG
        self._imu_frame = g('imu_frame')
        seed = int(g('seed'))
        self._rng = np.random.default_rng(seed)            # the IMU's stream, as before
        self._imu = None
        self._imu_args = dict(
            gyro_noise_density=float(g('gyro_noise_density_dps')) * models.DEG,
            gyro_bias_stability=float(g('gyro_bias_stability_dph')) * models.DEG / 3600.0,
            accel_noise_density=float(g('accel_noise_density_ug')) * models.UG,
            accel_bias_stability=float(g('accel_bias_stability_ug')) * models.UG,
            bias_tau_s=float(g('bias_tau_s')))
        self._spawn = [float(v) for v in g('spawn_pose')]
        self._slip = (models.SlipModel(np.random.default_rng([seed, 1]))
                      if g('slip_model') else None)
        self._tilt = (models.TiltModel(float(g('pitch_per_g_deg')), float(g('roll_per_g_deg')),
                                       [float(v) for v in g('ground_grade')])
                      if g('imu_tilt') else None)
        out = [float(v) for v in g('gnss_outages')]
        outages = list(zip(out[0::2], out[1::2])) if len(out) >= 2 else []
        self._gnss = models.GnssModel(str(g('gnss_mode')), np.random.default_rng([seed, 2]),
                                      outages=outages)
        self._gnss_period = 1.0 / float(g('gnss_rate_hz'))
        self._gnss_latency = float(g('gnss_latency_s'))
        self._lever = np.array([float(v) for v in g('gnss_lever_arm')])
        self._origin = tuple(float(v) for v in g('gnss_origin'))
        self._imu_dt_off = float(g('imu_time_offset_s'))
        self._wheel_dt_off = float(g('wheel_time_offset_s'))

        self._steer = 0.0
        self._prev = None            # (t, v_x, v_y)
        self._acc = np.zeros(2)      # low-passed body acceleration (a_x, a_y)
        self._next_wheel_t = None
        self._next_gnss_t = None
        self._gnss_queue = collections.deque()

        self.create_subscription(CarState, '/ground_truth/state', self._state_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(WheelSpeedsStamped, '/ground_truth/wheel_speeds',
                                 self._steer_cb, qos_profile_sensor_data)
        self._wheel_pub = self.create_publisher(WheelSpeedsStamped, '/ros_can/wheel_speeds', 10)
        self._imu_pub = self.create_publisher(Imu, '/imu/data', 50)
        self._att_pub = self.create_publisher(Vector3Stamped, '/ground_truth/attitude', 50)
        self._slip_pub = self.create_publisher(Float64MultiArray, '/ground_truth/wheel_slip', 10)
        if self._gnss.mode != 'off':
            self._fix_pub = self.create_publisher(NavSatFix, '/gnss/fix', 10)
            self._vel_pub = self.create_publisher(TwistWithCovarianceStamped, '/gnss/vel', 10)
            self._fixtype_pub = self.create_publisher(String, '/ground_truth/gnss_fix', 10)
        self.get_logger().info(
            f'ADS-DV CAN (1 rpm, 0.1 deg, 100 Hz, rolling radius '
            f'{g("rolling_radius_error"):+.1%}), MTi-8 IMU, GNSS {self._gnss.mode}, '
            f'slip {"on" if self._slip else "off"}, tilt {"on" if self._tilt else "off"}')

    def _steer_cb(self, msg):
        self._steer = float(msg.speeds.steering)

    @staticmethod
    def _stamp(t):
        from builtin_interfaces.msg import Time
        sec = math.floor(t)
        return Time(sec=int(sec), nanosec=int(round((t - sec) * 1e9)) % 1000000000)

    def _state_cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        v_x, v_y = msg.twist.twist.linear.x, msg.twist.twist.linear.y
        r = msg.twist.twist.angular.z
        if self._prev is None:
            self._prev = (t, v_x, v_y)
            self._next_wheel_t = t
            self._next_gnss_t = t
            return
        dt = t - self._prev[0]
        if dt <= 1e-6:
            return                    # paused or repeated state
        if self._imu is None:
            self._imu = models.ImuModel(1.0 / dt, self._rng, **self._imu_args)
        # Body acceleration: dv/dt + omega x v (the specific force before gravity).
        a = np.array([(v_x - self._prev[1]) / dt - r * v_y, (v_y - self._prev[2]) / dt + r * v_x])
        self._prev = (t, v_x, v_y)
        self._acc += (a - self._acc) * (1.0 - math.exp(-dt / 0.05))
        yaw_map = yaw_of(msg.pose.pose.orientation)
        yaw_world = yaw_map + self._spawn[2]

        roll = pitch = 0.0
        if self._tilt is not None:
            roll, pitch = self._tilt.step(dt, self._acc[0], self._acc[1], yaw_world)
            omega, f = models.TiltModel.imu(roll, pitch, self._tilt.rates[0], self._tilt.rates[1],
                                            r, a[0], a[1])
        else:
            omega, f = (0.0, 0.0, r), (a[0], a[1], models.G)
        gyro, accel = self._imu.sample(omega, f, dt)
        self._publish_imu(self._stamp(t + self._imu_dt_off), gyro, accel)
        att = Vector3Stamped()
        att.header.stamp = msg.header.stamp
        att.header.frame_id = 'map'
        att.vector.x, att.vector.y, att.vector.z = float(roll), float(pitch), float(yaw_map)
        self._att_pub.publish(att)

        if t + 1e-6 >= self._next_wheel_t:
            self._next_wheel_t = max(self._next_wheel_t + self._wheel_period, t)
            kappa = self._slip.step(t, self._wheel_period, self._acc[0]) if self._slip \
                else np.zeros(4)
            self._publish_wheels(self._stamp(t + self._wheel_dt_off), v_x, v_y, r, kappa)

        if self._gnss.mode != 'off':
            if t + 1e-6 >= self._next_gnss_t:
                self._next_gnss_t = max(self._next_gnss_t + self._gnss_period, t)
                self._gnss_epoch(t, msg, yaw_world, v_x, v_y, r)
            while self._gnss_queue and self._gnss_queue[0][0] <= t:
                _, fix, vel, ftype = self._gnss_queue.popleft()
                self._fix_pub.publish(fix)
                self._vel_pub.publish(vel)
                self._fixtype_pub.publish(String(data=ftype))

    def _gnss_epoch(self, t, msg, yaw_world, v_x, v_y, r):
        """Antenna position and velocity in east/north/up, then the receiver model."""
        sx, sy, syaw = self._spawn
        c0, s0 = math.cos(syaw), math.sin(syaw)
        mx, my = msg.pose.pose.position.x, msg.pose.pose.position.y
        X, Y = sx + c0 * mx - s0 * my, sy + s0 * mx + c0 * my
        c, s = math.cos(yaw_world), math.sin(yaw_world)
        lx, ly, lz = self._lever
        pos = (X + c * lx - s * ly, Y + s * lx + c * ly, lz)
        vbx, vby = v_x - r * ly, v_y + r * lx                 # v + omega x lever (body)
        vel = (c * vbx - s * vby, s * vbx + c * vby, 0.0)
        out = self._gnss.sample(t, pos, vel)
        if out is None:
            return
        p, v, ftype, ch, cv, sv = out
        lat, lon, h = models.enu_to_lla(p[0], p[1], p[2], self._origin)
        fix = NavSatFix()
        fix.header.stamp = msg.header.stamp
        fix.header.frame_id = 'gps_base_link'
        fix.status.status = (NavSatStatus.STATUS_GBAS_FIX if ftype in ('fixed', 'float')
                             else NavSatStatus.STATUS_FIX)
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude, fix.longitude, fix.altitude = float(lat), float(lon), float(h)
        fix.position_covariance = [ch * ch, 0.0, 0.0, 0.0, ch * ch, 0.0, 0.0, 0.0, cv * cv]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        tw = TwistWithCovarianceStamped()
        tw.header.stamp = msg.header.stamp
        tw.header.frame_id = 'enu'
        tw.twist.twist.linear.x, tw.twist.twist.linear.y, tw.twist.twist.linear.z = (
            float(x) for x in v)
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = sv * sv
        cov[21] = cov[28] = cov[35] = -1.0          # no angular velocity
        tw.twist.covariance = cov
        self._gnss_queue.append((t + self._gnss_latency, fix, tw, ftype))

    def _publish_imu(self, stamp, gyro, accel):
        m = Imu()
        m.header.stamp = stamp
        m.header.frame_id = self._imu_frame
        m.orientation_covariance[0] = -1.0          # no orientation
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (
            float(v) for v in accel)
        gs, as_ = self._imu.gyro_sigma ** 2, self._imu.accel_sigma ** 2
        m.angular_velocity_covariance = [gs, 0.0, 0.0, 0.0, gs, 0.0, 0.0, 0.0, gs]
        m.linear_acceleration_covariance = [as_, 0.0, 0.0, 0.0, as_, 0.0, 0.0, 0.0, as_]
        self._imu_pub.publish(m)

    def _publish_wheels(self, stamp, v_x, v_y, r, kappa):
        speeds = models.wheel_speeds(v_x, v_y, r, self._steer, self._L, self._t,
                                     self._lf, self._lr)
        rpm = [abs(models.quantize(models.to_rpm(s * (1.0 + k), self._radius_true),
                                   self._rpm_step))
               for s, k in zip(speeds, kappa)]
        m = WheelSpeedsStamped()
        m.header.stamp = stamp
        m.header.frame_id = 'base_footprint'
        m.speeds.steering = float(models.quantize(self._steer + self._steer_offset,
                                                  self._steer_step))
        m.speeds.lf_speed, m.speeds.rf_speed, m.speeds.lb_speed, m.speeds.rb_speed = (
            float(v) for v in rpm)
        self._wheel_pub.publish(m)
        self._slip_pub.publish(Float64MultiArray(data=[float(k) for k in kappa]))


def main(args=None):
    rclpy.init(args=args)
    node = VehicleSensorsSim()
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


if __name__ == '__main__':
    main()
