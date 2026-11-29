"""
CARLA bridge for the Falcon stack.

It runs CARLA in synchronous mode at `dt` (200 Hz by default) and publishes what the
real car's drivers publish, so the stack runs unchanged:

  /imu/data               sensor_msgs/Imu: CARLA's IMU (real 3D motion and gravity) with
                          the MTi-8 noise and bias of falcon_sim_sensors on top
  /ros_can/wheel_speeds   eufs_msgs/WheelSpeedsStamped, 100 Hz: whole rpm and the steer
                          angle; from CARLA's wheel spin when its telemetry has it (real
                          PhysX slip), else from the body motion at each wheel
  /gnss/fix, /gnss/vel    the ZED-F9P model of falcon_sim_sensors (gnss_mode), from truth
  /lidar/points           sensor_msgs/PointCloud2 at 10 Hz in lidar_link with a per-point
                          time `t` (s, <= 0, relative to the stamp): the partial sweeps of
                          every tick joined, so the scan has real motion distortion
  /zed/image_raw, /zed/depth/image_raw, /zed/camera_info   (camera:=true)
                          the ZED2: CARLA's rendered left image (bgr8) and a depth image
                          (32FC1, m) with the error of stereo matching, which grows with
                          the square of the range; stamped at capture, published
                          `camera_latency` later, in zed_depth_camera_frame (x forward,
                          as the Gazebo camera, so YOLO and cone_depth_localizer run as is)
  /ros_can/state          eufs_msgs/CanState: AS_READY until "Go", then AS_DRIVING
  /clock                  sim time

and, only with sim_cones:=true (a stand-in for perception, for tests without it):
  /cones                  eufs_msgs/ConeArrayWithCovariance, 25 Hz: the true cones
                          (colour to `colour_range`, uncoloured to `cone_range`, 180 deg),
                          as the EUFS simulator gives them

and, for the evaluation only:
  /ground_truth/state     eufs_msgs/CarState: pose in the map frame (the car's spawn pose,
                          as in EUFS) and body velocity of base_footprint
  /ground_truth/track     the cones in the map frame
  TF map -> base_footprint_gt

It drives the car from /cmd (ackermann_msgs/AckermannDriveStamped: speed and steer
angle).  The steer request goes through the steering actuator of the organisers' VCU
model (delay, rate limit, backlash), and the speed loop runs on the wheel speeds the car
reports, as a controller on the car would.  Frames follow REP 103 (convert.py).
"""

import array
import collections
import math
import queue
import threading
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Time
from eufs_msgs.msg import (CanState, CarState, ConeArrayWithCovariance, ConeWithCovariance,
                           WheelSpeedsStamped)
from geometry_msgs.msg import TransformStamped, TwistWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster

from falcon_carla_bridge import convert, track, vcu
from falcon_sim_sensors import models

G = 9.80665


def stamp(t):
    sec = math.floor(t)
    return Time(sec=int(sec), nanosec=int(round((t - sec) * 1e9)) % 1000000000)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Bridge(Node):
    def __init__(self):
        super().__init__('carla_bridge')
        p = self.declare_parameter
        p('host', 'localhost')
        p('port', 2000)
        p('map', '')                          # load this map first ('' = keep the current one)
        p('world', '')                        # 'fsuk': generate the FSUK-style pad world (fsuk_world.py);
                                              # 'falcon': the Falcon map (sim/carla_vehicle), same pad
        p('scenery', 'static')                # with world:=fsuk: none | static | dynamic
        p('scenery_seed', 3)
        p('dt', 0.005)
        p('realtime_factor', 1.0)             # never run faster than this (0 = as fast as possible)
        p('vehicle', 'vehicle.micro.microlino')
        p('track_csv', '')
        p('track_origin', [0.0])              # x, y (m), yaw (rad) of the track frame; [0.0] = centre it
        p('lidar_mount', [0.423, 0.0, 0.57, 0.0, 0.0, 0.0])   # in base_footprint, deg
        p('lidar_channels', 64)
        p('lidar_range', 200.0)
        p('lidar_points_per_second', 1200000)
        p('lidar_hfov', 120.0)
        p('lidar_vfov', [-10.0, 10.0])
        p('lidar_rate', 10.0)
        p('seed', 1)
        p('gnss_mode', 'off')
        p('gnss_lever_arm', [0.463, 0.068, 0.477])
        p('gnss_origin', [52.0786, -1.0169, 150.0])
        p('rolling_radius_error', 0.01)
        # m; the radius that turns a Chrono wheel's spin into its rolling speed.  The tyre
        # rolls on its loaded radius, about 2 mm under the 0.256 m of the mesh: on straights
        # at 3 m/s the free-rolling front wheels gave 0.2541 m.  With the unloaded radius
        # the rolling speed came out 1 % high and cancelled rolling_radius_error.
        p('chrono_rolling_radius', 0.2541)
        p('slip_model', False)                # extra slip on top of PhysX's (kinematic wheels only)
        # /cones: the true cones as a stand-in for perception.  Off when the stack runs its
        # own camera + lidar perception, so no node can see the true track.
        p('sim_cones', True)
        p('cone_range', 20.0)
        p('colour_range', 15.0)
        # ZED2 stand-in.  Mount of the camera centre in base_footprint (x, y, z m; roll,
        # pitch, yaw deg, pitch > 0 down), as in falcon_description's vehicle profile; the
        # images come from the left lens, baseline / 2 to the left of the centre.
        p('camera', False)
        p('camera_mount', [0.375, 0.0, 0.62, 0.0, 15.0, 0.0])
        p('camera_size', '1280x720')
        p('camera_hfov', 110.0)               # deg; ZED2 (120 deg is its diagonal)
        p('camera_rate', 15.0)                # Hz of sim time
        p('camera_baseline', 0.12)            # m, ZED2
        p('camera_depth', True)               # also /zed/depth/image_raw
        p('depth_range', [0.3, 20.0])         # m, the ZED2's depth range; NaN outside it
        # px; stereo depth error sigma_z = z^2 * sigma_d / (f * baseline).  0.2 px gives 3 %
        # of the range at 10 m and 4.5 % at 15 m, inside the ZED2's "< 5 % to 15 m".  The
        # error is drawn per 16 x 16 pixel block: stereo matching errs over patches, and
        # per-pixel noise would vanish in any median over a few pixels.
        p('depth_disparity_sigma', 0.2)
        p('camera_latency', 0.06)             # s from capture to publish (exposure, USB, SDK)
        # Steering actuator, as the organisers' VCU model of the ADS-DV (FS-AI HiL,
        # FSAI_VehicleModel.c): the request waits 5 steps of 10 ms, moves at most 0.4 deg
        # per step (40 deg/s) and then through 0.9 deg of backlash.  The car reports the
        # angle after all three.  steer_actuator:=false applies the request at once.
        p('steer_actuator', True)
        p('steer_delay', 0.05)                # s
        p('steer_rate_deg', 40.0)             # deg/s at the wheels
        p('steer_backlash_deg', 0.9)          # deg
        p('max_steer_deg', 21.0)
        p('mass', 0.0)                        # > 0: override the vehicle mass (kg)
        p('max_accel', 4.0)                   # m/s^2 for CARLA's Ackermann speed controller
        p('weather', '')                      # '' = the map's own weather (ClearNoon is much brighter)
        p('screenshot_dir', '')               # save chase and overhead camera images here
        p('screenshot_period', 10.0)          # s of sim time between images
        p('screenshot_cameras', 'chase,top')  # which cameras save images
        p('screenshot_ext', 'png')            # png | jpg (jpg for video frames)
        p('screenshot_size', '1920x1080')
        p('spectator', 'none')                # none | chase | top: the CARLA window's view follows the car
        p('profile_period', 0)                # > 0: log the wall time of each part of a tick every N ticks
        # s of sim time at the start in which the car stays braked whatever the controller
        # asks: the staging of an FS-AI run ("AS Ready", at least 5 s, until the RES "Go"),
        # so the estimators start on a car that stands still.  /ros_can/state shows it.
        p('go_delay', 5.0)
        # Vehicle dynamics: 'physx' (CARLA's default) or 'chrono' (Project Chrono multibody:
        # double wishbones, rack and pinion, TMsimple tyres, motor map; sim/carla_vehicle/chrono).
        p('physics', 'physx')
        p('chrono_base_path', '')             # folder that holds adsdv/ (absolute, ends with /)
        p('chrono_vehicle', 'adsdv/ADSDV_Vehicle.json')
        p('chrono_powertrain', 'adsdv/ADSDV_Engine.json:adsdv/ADSDV_Transmission.json')
        p('chrono_tire', 'adsdv/ADSDV_TMsimpleTire.json')
        # s; Chrono steps this small inside each CARLA tick.  The tyre and wheel equations are
        # stiff: at 2 ms the wheel speeds jumped by about 0.5 m/s from tick to tick and the ESKF
        # rejected most wheel updates.  At 0.5 ms TMsimple is smooth above about 3 m/s
        # (0.04 m/s tick to tick at 2.3 m/s, 0.06 at 1.6 m/s) and twice as fast as 0.25 ms,
        # which TMeasy needed.
        p('chrono_substep', 0.0005)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        import carla
        self.carla = carla
        self.client = carla.Client(g('host'), int(g('port')))
        # At Epic quality the first ticks after the world is built take over 30 s
        # (shaders of the new assets); later ticks are fast.
        self.client.set_timeout(180.0)
        from falcon_carla_bridge import fsuk_world
        self.fsuk = fsuk_world
        if g('world') == 'fsuk':
            self.world = fsuk_world.load(self.client, carla, length=520.0)
        elif g('world') == 'falcon':
            # Load the map at every start, as the generated world is built at every
            # start: the scenery and cars of an earlier run would otherwise stay, and
            # the new scenery would stand on top of the old.
            self.world = self.client.load_world('FalconFSUK')
        elif g('map'):
            self.world = self.client.load_world(g('map'))
        else:
            self.world = self.client.get_world()
        self.dt = float(g('dt'))
        s = self.world.get_settings()
        s.synchronous_mode = True
        s.fixed_delta_seconds = self.dt
        s.substepping = True
        s.max_substep_delta_time = min(0.01, self.dt)
        s.max_substeps = 10
        self.world.apply_settings(s)
        if g('weather') and hasattr(carla.WeatherParameters, g('weather')):
            self.world.set_weather(getattr(carla.WeatherParameters, g('weather')))

        # Track and car.
        o = [float(v) for v in g('track_origin')]
        if len(o) == 3:
            origin = tuple(o)
        elif g('track_csv'):
            cones0, _ = track.read_csv(g('track_csv'))
            cx = sum(c[1] for c in cones0) / len(cones0)
            cy = sum(c[2] for c in cones0) / len(cones0)
            origin = (-cx, -cy, 0.0)                     # the track's centre at the world origin
        else:
            origin = (0.0, 0.0, 0.0)
        self.cones, start = ([], (0.0, 0.0, 0.0))
        if g('track_csv'):
            self.cones, start = track.place(self.world, g('track_csv'), origin, carla,
                                            fs_cones=g('world') == 'falcon')
        self.movers = []
        if g('world') in ('fsuk', 'falcon') and self.cones:
            cw = [track.track_to_world(x, y, origin) for _, x, y in self.cones]
            _, self.movers = fsuk_world.build(self.world, carla, cw, g('scenery'),
                                              int(g('scenery_seed')), self.get_logger())
        sx, sy = track.track_to_world(start[0], start[1], origin)
        syaw = origin[2] + start[2]
        self.vehicle = self._spawn_vehicle(sx, sy, syaw)
        # Let the car drop onto the ground and settle: the wheel positions in the physics
        # control are only right after a few physics steps.
        for _ in range(int(1.0 / self.dt)):
            self.world.tick()
        self._limit_steering()
        for _ in range(10):
            self.world.tick()
        self._geometry()
        self._chrono = str(g('physics')).lower() == 'chrono'
        if self._chrono:
            self._enable_chrono()

        # Map frame = the car's spawn pose (base_footprint), as in EUFS.
        self.T0 = self._base_pose()
        self.T0_inv = np.linalg.inv(self.T0)
        loc = self.vehicle.get_location()
        self.get_logger().info(f'spawn asked ({sx:.2f}, {sy:.2f}) yaw {syaw:.3f}; car at ROS ({loc.x:.2f}, {-loc.y:.2f}, {loc.z:.2f}); '
                               f'T0 ({self.T0[0, 3]:.2f}, {self.T0[1, 3]:.2f}); origin {origin}; '
                               f'first cone world {track.track_to_world(self.cones[0][1], self.cones[0][2], origin) if self.cones else None}')
        self.track_map = []
        for tag, x, y in self.cones:
            wx, wy = track.track_to_world(x, y, origin)
            pm = self.T0_inv @ np.array([wx, wy, 0.0, 1.0])
            self.track_map.append((tag, pm[0], pm[1]))

        # Sensors.
        self._q = {}
        self._sensors = []
        self._spawn_sensors()
        self._shots = []
        if g('screenshot_dir'):
            self._spawn_cameras(g('screenshot_dir'), float(g('screenshot_period')))
        self._spectator_mode = str(g('spectator')).lower()
        self._spectator = self.world.get_spectator() if self._spectator_mode in ('chase', 'top') else None

        seed = int(g('seed'))
        self.imu = None
        self.rng_imu = np.random.default_rng(seed)
        self.gnss = models.GnssModel(g('gnss_mode'), np.random.default_rng([seed, 2]))
        self.slip = models.SlipModel(np.random.default_rng([seed, 1])) if g('slip_model') else None
        self.lever = np.array([float(v) for v in g('gnss_lever_arm')])
        self.origin_lla = tuple(float(v) for v in g('gnss_origin'))

        # ROS.
        self.tf = TransformBroadcaster(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = {
            'clock': self.create_publisher(Clock, '/clock', 10),
            'imu': self.create_publisher(Imu, '/imu/data', 50),
            'wheels': self.create_publisher(WheelSpeedsStamped, '/ros_can/wheel_speeds', 20),
            'fix': self.create_publisher(NavSatFix, '/gnss/fix', 10),
            'vel': self.create_publisher(TwistWithCovarianceStamped, '/gnss/vel', 10),
            'fixtype': self.create_publisher(String, '/ground_truth/gnss_fix', 10),
            'lidar': self.create_publisher(PointCloud2, '/lidar/points', 5),
            'truth': self.create_publisher(CarState, '/ground_truth/state', 50),
            'track': self.create_publisher(ConeArrayWithCovariance, '/ground_truth/track', latched),
            'can_state': self.create_publisher(CanState, '/ros_can/state', 10),
        }
        if g('sim_cones'):
            self.pub['cones'] = self.create_publisher(ConeArrayWithCovariance, '/cones', 10)
        if g('camera'):
            self.pub['image'] = self.create_publisher(Image, '/zed/image_raw', 5)
            self.pub['depth'] = self.create_publisher(Image, '/zed/depth/image_raw', 5)
            self.pub['camera_info'] = self.create_publisher(CameraInfo, '/zed/camera_info', 5)
        self.create_subscription(AckermannDriveStamped, '/cmd', self._cmd_cb, 10)
        self._cmd = (0.0, 0.0)
        self._i_speed = 0.0
        self._v_wheels = 0.0                       # m/s, mean reported wheel speed (speed loop)
        self._as_state = CanState.AS_READY
        self._steer_actuator = (vcu.SteeringActuator(g('steer_delay'), g('steer_rate_deg'),
                                                     g('steer_backlash_deg'))
                                if g('steer_actuator') else None)
        self._steer_applied = 0.0                  # rad, the road-wheel angle
        self._cam_frames = {}                      # frame -> {'rgb': img, 'depth': img}
        self._cam_queue = collections.deque()      # (publish at, [(publisher, msg), ...])
        self._depth_rng = np.random.default_rng([seed, 3])
        self._vel_hist = collections.deque(maxlen=5)
        self._pos_hist = collections.deque(maxlen=5)
        self._prev = None
        self._lidar_parts = []
        self._gnss_queue = collections.deque()
        self._tick = 0
        self._last_due = {}
        self._extra_frames = [0, 0]                # loops with more than one frame, loops (for the warning)
        self._publish_track()
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(
            f"CARLA bridge: {self.world.get_map().name}, {g('vehicle')} (wheelbase {self.L:.3f} m, "
            f"track {self.track_w:.3f} m: front {self.track_fr[0]:.3f}, rear {self.track_fr[1]:.3f}, "
            f"wheel radius {self.radius:.3f} m), {len(self.cones)} cones, "
            f"dt {self.dt} s, wheels from {'telemetry' if self._telemetry else 'body motion'}")

    # ------------------------------------------------------------------ #
    def _spawn_vehicle(self, x, y, yaw):
        carla = self.carla
        bp = self.world.get_blueprint_library().find(self.g('vehicle'))
        if bp.has_attribute('role_name'):
            bp.set_attribute('role_name', 'hero')
        z = track.ground_z(self.world, x, y, carla) + 0.3
        tf = carla.Transform(convert.to_carla_location(x, y, z, carla),
                             convert.to_carla_rotation(0.0, 0.0, yaw, carla))
        return self.world.spawn_actor(bp, tf)

    def _limit_steering(self):
        """Steering limit (and mass) of the ADS-DV, applied once the physics control is
        real: read right after the spawn it still holds placeholder values, and writing
        those back cripples the car."""
        carla = self.carla
        pc = self.vehicle.get_physics_control()
        wheels = pc.wheels                      # a copy: modify, then assign back
        for w in wheels[:2]:
            w.max_steer_angle = float(self.g('max_steer_deg'))
        pc.wheels = wheels
        if float(self.g('mass')) > 0:
            pc.mass = float(self.g('mass'))
        if self.g('vehicle').startswith('vehicle.falcon.adsdv'):
            # ADS-DV drive (Specifications & Dimensions, section 2): Saietta 119R-68,
            # 55.7 Nm peak up to the 5 kW limit (857 rpm), then 5 kW, 4000 rpm at most;
            # the 3.5:1 belt is the final ratio of the car's one gear.  CARLA's PhysX
            # drivetrain delivers only about 40 % of that torque (measured for the stock
            # cars too), so the curve is scaled by 2.5: from standstill the car then
            # reaches 2.9, 8.7 and 11.5 m/s after 1, 3 and 5 s (spec model 2.5, 7.5, 11).
            pc.torque_curve = [carla.Vector2D(rpm, 2.5 * (min(55.7, 5000.0 / (rpm * math.pi / 30.0)) if rpm > 0 else 55.7))
                               for rpm in (0.0, 857.0, 1500.0, 2000.0, 3000.0, 4000.0)]
            pc.max_rpm = 4000.0
            pc.final_ratio = 3.5
        self.vehicle.apply_physics_control(pc)

    def _enable_chrono(self):
        """Hand the car's dynamics to Project Chrono at its settled pose.  The server
        reads the model files itself, so the path must exist on the server's machine.
        The call is asynchronous: only the server log ('Loaded JSON') confirms it."""
        import os
        base = os.path.join(os.path.expanduser(str(self.g('chrono_base_path'))), '')
        self.vehicle.enable_chrono_physics(5000, float(self.g('chrono_substep')),
                                           str(self.g('chrono_vehicle')), str(self.g('chrono_powertrain')),
                                           str(self.g('chrono_tire')), base)
        for _ in range(int(0.5 / self.dt)):
            self.world.tick()
        self.get_logger().info(f"Chrono physics requested ({base}{self.g('chrono_vehicle')}); "
                               f"car now at z {self.vehicle.get_location().z:.3f} m")

    def _geometry(self):
        """Wheelbase, track, wheel radius and base_footprint (mid-wheelbase, on the ground)."""
        pc = self.vehicle.get_physics_control()
        tf = self.vehicle.get_transform()
        R = convert.rot_matrix(*convert.rpy(tf.rotation))
        o = convert.loc(tf.location)
        local = [R.T @ (convert.loc(w.position) / 100.0 - o) for w in pc.wheels]   # cm -> m
        fl, fr, rl, rr = local[0], local[1], local[2], local[3]
        self.L = float(0.5 * (fl[0] + fr[0]) - 0.5 * (rl[0] + rr[0]))
        self.track_w = float(abs(0.5 * (fl[1] - fr[1]) + 0.5 * (rl[1] - rr[1])))
        # The ESKF needs both (the Microlino: front 1.192 m, rear 0.722 m).
        self.track_fr = (float(abs(fl[1] - fr[1])), float(abs(rl[1] - rr[1])))
        self.radius = float(pc.wheels[0].radius) / 100.0
        mid = 0.25 * (fl + fr + rl + rr)
        self.base_offset = np.array([mid[0], 0.0, mid[2] - self.radius])   # vehicle origin -> base
        self.wheel_local = [w - mid for w in local]
        # Footprint of the body in base_footprint (x from, x to, half width), for the
        # geometric cone-touch count, a check on the collision sensor that does not
        # depend on how the physics engine reports contacts.
        bb = self.vehicle.bounding_box
        cx = bb.location.x - self.base_offset[0]
        self.footprint = (cx - bb.extent.x, cx + bb.extent.x, bb.extent.y)
        self._touched = set()
        try:
            self.vehicle.get_telemetry_data()
            self._telemetry = True
        except Exception:
            self._telemetry = False

    def _base_pose(self):
        tf = self.vehicle.get_transform()
        R = convert.rot_matrix(*convert.rpy(tf.rotation))
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = convert.loc(tf.location) + R @ self.base_offset
        return T

    def _spawn_sensors(self):
        carla, g = self.carla, self.g
        lib = self.world.get_blueprint_library()
        m = [float(v) for v in g('lidar_mount')]
        lidar_xyz = np.array(m[:3]) - self.base_offset    # base_footprint -> vehicle origin
        bp = lib.find('sensor.lidar.ray_cast')
        for k, v in {'channels': g('lidar_channels'), 'range': g('lidar_range'),
                     'points_per_second': g('lidar_points_per_second'),
                     'rotation_frequency': g('lidar_rate'), 'horizontal_fov': g('lidar_hfov'),
                     'upper_fov': g('lidar_vfov')[1], 'lower_fov': g('lidar_vfov')[0],
                     'sensor_tick': 0.0, 'noise_stddev': 0.02, 'dropoff_general_rate': 0.0}.items():
            if bp.has_attribute(k):
                bp.set_attribute(k, str(v))
        tf = carla.Transform(convert.to_carla_location(*lidar_xyz, carla),
                             convert.to_carla_rotation(*(math.radians(a) for a in m[3:6]), carla))
        self._add_sensor('lidar', bp, tf)
        bp = lib.find('sensor.other.imu')
        for k in ('noise_accel_stddev_x', 'noise_accel_stddev_y', 'noise_accel_stddev_z',
                  'noise_gyro_stddev_x', 'noise_gyro_stddev_y', 'noise_gyro_stddev_z'):
            if bp.has_attribute(k):
                bp.set_attribute(k, '0.0')
        bp.set_attribute('sensor_tick', '0.0')
        imu_xyz = np.array([0.0, 0.0, 0.2525]) - self.base_offset
        self._add_sensor('imu', bp, carla.Transform(convert.to_carla_location(*imu_xyz, carla)))
        if g('camera'):
            self._spawn_camera(lib)
        # CARLA cones are static props and stop the car like a wall. A real cone is
        # knocked over, so a cone the car touches is removed and counted.
        self.cones_hit = 0
        s = self.world.spawn_actor(lib.find('sensor.other.collision'), carla.Transform(),
                                   attach_to=self.vehicle)
        s.listen(self._on_collision)
        self._sensors.append(s)

    def _spawn_camera(self, lib):
        """The ZED2's left lens (and a depth camera at the same place): a pinhole camera
        without lens distortion, as the ZED's rectified images are."""
        carla, g = self.carla, self.g
        m = [float(v) for v in g('camera_mount')]
        R = convert.rot_matrix(*(math.radians(a) for a in m[3:6]))
        lens = np.array(m[:3]) + R @ np.array([0.0, 0.5 * float(g('camera_baseline')), 0.0])
        xyz = lens - self.base_offset                     # base_footprint -> vehicle origin
        tf = carla.Transform(convert.to_carla_location(*xyz, carla),
                             convert.to_carla_rotation(*(math.radians(a) for a in m[3:6]), carla))
        w, h = (int(v) for v in str(g('camera_size')).lower().split('x'))
        hfov = float(g('camera_hfov'))
        self.cam_w, self.cam_h = w, h
        self.cam_f = 0.5 * w / math.tan(math.radians(hfov) / 2.0)   # px, fx = fy
        tick = str(1.0 / float(g('camera_rate')))
        kinds = [('cam_rgb', 'sensor.camera.rgb')]
        if g('camera_depth'):
            kinds.append(('cam_depth', 'sensor.camera.depth'))
        for name, kind in kinds:
            bp = lib.find(kind)
            for k, v in {'image_size_x': w, 'image_size_y': h, 'fov': hfov,
                         'sensor_tick': tick}.items():
                bp.set_attribute(k, str(v))
            self._add_sensor(name, bp, tf)
        self.get_logger().info(
            f'camera: {w} x {h}, {hfov:.0f} deg, f {self.cam_f:.1f} px, {g("camera_rate")} Hz, '
            f'lens at base_footprint ({lens[0]:.3f}, {lens[1]:.3f}, {lens[2]:.3f}), pitch {m[4]:.1f} deg down, '
            f'depth {"on" if g("camera_depth") else "off"}, latency {g("camera_latency")} s')

    def _on_collision(self, ev):
        a = ev.other_actor
        if a is None or not (a.attributes.get('role_name') == track.ROLE or 'cone' in a.type_id):
            return
        try:
            a.destroy()
        except RuntimeError:
            return                                  # already removed
        self.cones_hit += 1
        self.get_logger().warn(f'cone hit and removed ({self.cones_hit} so far)')

    def _spawn_cameras(self, out_dir, period):
        """A chase camera on the car and a camera high over the track, saving JPEG/PNG
        images every `period` s of sim time."""
        import os
        carla = self.carla
        os.makedirs(out_dir, exist_ok=True)
        which = [c.strip() for c in str(self.g('screenshot_cameras')).split(',') if c.strip()]
        ext = str(self.g('screenshot_ext')).lstrip('.')
        w, h = str(self.g('screenshot_size')).lower().split('x')
        bp = self.world.get_blueprint_library().find('sensor.camera.rgb')
        bp.set_attribute('image_size_x', w)
        bp.set_attribute('image_size_y', h)
        bp.set_attribute('sensor_tick', str(period))
        cams = []
        if 'chase' in which:
            bp.set_attribute('fov', '90')
            cams.append(('chase', self.world.spawn_actor(
                bp, carla.Transform(carla.Location(x=-6.5, z=3.2), carla.Rotation(pitch=-14)),
                attach_to=self.vehicle)))
        if 'top' in which:
            bp.set_attribute('fov', '70')
            cams.append(('top', self.world.spawn_actor(
                bp, carla.Transform(carla.Location(x=0.0, y=0.0, z=140.0), carla.Rotation(pitch=-90)))))
        # Name by frame number when the images make a video (ffmpeg -pattern_type glob).
        video = period < 1.0
        for name, cam in cams:
            cam.listen(lambda img, n=name: img.save_to_disk(os.path.join(
                out_dir, f'{n}_{img.frame:08d}.{ext}' if video else f'{n}_{img.timestamp:07.1f}.{ext}')))
            self._shots.append(cam)

    def _follow_spectator(self):
        """Move the CARLA window's camera with the car (spectator:=chase or top)."""
        carla = self.carla
        tf = self.vehicle.get_transform()
        if self._spectator_mode == 'top':
            loc = tf.location + carla.Location(z=35.0)
            rot = carla.Rotation(pitch=-90.0, yaw=tf.rotation.yaw)
        else:
            back = tf.get_forward_vector()
            loc = tf.location - 6.5 * back + carla.Location(z=3.2)
            rot = carla.Rotation(pitch=-14.0, yaw=tf.rotation.yaw)
        self._spectator.set_transform(carla.Transform(loc, rot))

    def _add_sensor(self, name, bp, tf):
        q = queue.Queue()
        s = self.world.spawn_actor(bp, tf, attach_to=self.vehicle)
        s.listen(q.put)
        self._q[name] = q
        self._sensors.append(s)

    def _get(self, name, frame, timeout=2.0):
        q = self._q[name]
        while True:
            d = q.get(timeout=timeout)
            if d.frame >= frame:
                return d

    # ------------------------------------------------------------------ #
    def _cmd_cb(self, msg):
        self._cmd = (float(msg.drive.speed), float(msg.drive.steering_angle))

    def _control(self, speed, steer, t):
        """Speed PI on throttle and brake, steer angle through the steering actuator.

        CARLA's own Ackermann controller left this car in neutral (gear 0) in a test, so
        the bridge closes the speed loop itself.  It runs on the mean wheel speed the car
        reports (whole rpm of a tyre 1 % larger than nominal), not on the true speed: the
        car's own speed controller has only those readings.

        The integral stops while the output is saturated in the direction of the error
        (anti-windup).  Without that, a straight at full throttle filled the integral to
        +1, and the brakes came on only after it ran down again: up to 1 s late."""
        carla = self.carla
        v = self._v_wheels
        e = speed - v
        u = 0.5 * e + self._i_speed
        if not ((u >= 1.0 and e > 0.0) or (u <= -1.0 and e < 0.0)):
            self._i_speed = max(-1.0, min(1.0, self._i_speed + e * self.dt * 0.3))
            u = 0.5 * e + self._i_speed
        if speed <= 0.01 and v < 0.2:
            u, self._i_speed = -1.0, 0.0
        lim = math.radians(float(self.g('max_steer_deg')))
        angle = self._steering(max(-lim, min(lim, steer)), t)
        return carla.VehicleControl(throttle=float(max(0.0, min(1.0, u))),
                                    brake=float(max(0.0, min(1.0, -u))),
                                    steer=float(max(-1.0, min(1.0, -angle / lim))))

    def _steering(self, request, t):
        """Road-wheel angle (rad) the steering actuator holds at sim time t (vcu.py)."""
        self._steer_applied = (self._steer_actuator.step(request, t)
                               if self._steer_actuator is not None else request)
        return self._steer_applied

    def _loop(self):
        carla = self.carla
        rtf = float(self.g('realtime_factor'))
        wall0 = None
        # Wall time per part of a tick (s), logged every `profile_period` ticks.
        prof_n = int(self.g('profile_period'))
        prof = {k: [] for k in ('control', 'movers', 'tick', 'sensors', 'publish', 'spectator', 'all')}
        steps = []                                 # (sim time step, frame step) per loop
        last = None
        clock = time.perf_counter
        go_at = None
        while self._running and rclpy.ok():
            c0 = clock()
            speed, steer = self._cmd
            if self._prev is not None:
                if go_at is None:
                    go_at = self._prev[0] + float(self.g('go_delay'))
                if self._prev[0] < go_at:
                    speed, steer = 0.0, 0.0                # staged: braked until "Go"
                elif go_at > -1.0:
                    self.get_logger().info(f'Go at t {self._prev[0]:.2f} s: the car may drive')
                    go_at = -1.0
                    self._as_state = CanState.AS_DRIVING
            self.vehicle.apply_control(self._control(speed, steer,
                                                     self._prev[0] if self._prev is not None else 0.0))
            c1 = clock()
            if self.movers:
                self.fsuk.move(self.movers, self._prev[0] if self._prev else 0.0, carla)
            c2 = clock()
            frame = self.world.tick()
            snap = self.world.get_snapshot()
            t = snap.timestamp.elapsed_seconds
            c3 = clock()
            if last is not None:
                if prof_n > 0:
                    steps.append((t - last[0], snap.frame - last[1], frame - last[2]))
                self._check_frames(frame - last[2])
            last = (t, snap.frame, frame)
            if wall0 is None:
                wall0, sim0 = time.monotonic(), t
            try:
                imu = self._get('imu', frame)
                lid = self._get('lidar', frame)
            except queue.Empty:
                self.get_logger().warn('sensor data late; skipping a tick')
                continue
            c4 = clock()
            try:
                self._publish(t, imu, lid)
            except Exception:
                if not (self._running and rclpy.ok()):
                    break                          # shutting down: the publishers are gone
                raise
            c5 = clock()
            if self._spectator is not None:
                self._follow_spectator()
            c6 = clock()
            self._tick += 1
            if prof_n > 0:
                for k, v in zip(prof, (c1 - c0, c2 - c1, c3 - c2, c4 - c3, c5 - c4, c6 - c5, c6 - c0)):
                    prof[k].append(v)
                if len(prof['all']) >= prof_n:
                    st = np.array(steps) if steps else np.zeros((1, 3))
                    self.get_logger().info('tick wall ms (mean/p95/max): ' + ', '.join(
                        f'{k} {1e3 * np.mean(v):.1f}/{1e3 * np.percentile(v, 95):.1f}/{1e3 * np.max(v):.0f}'
                        for k, v in prof.items()) +
                        f'; per loop: sim {1e3 * st[:, 0].mean():.2f} ms (max {1e3 * st[:, 0].max():.2f}), '
                        f'snapshot frames {st[:, 1].mean():.2f}, tick() frames {st[:, 2].mean():.2f}')
                    for v in prof.values():
                        v.clear()
                    steps.clear()
            if rtf > 0:
                ahead = (t - sim0) / rtf - (time.monotonic() - wall0)
                if ahead > 0:
                    time.sleep(ahead)

    # ------------------------------------------------------------------ #
    def _publish(self, t, imu_d, lidar_d):
        st = stamp(t)
        self.pub['clock'].publish(Clock(clock=st))
        T = self._base_pose()
        Tm = self.T0_inv @ T
        roll, pitch, yaw = self._rpy(Tm[:3, :3])
        R = T[:3, :3]
        w_body = convert.rate(imu_d.gyroscope)                  # rad/s, body frame
        # Velocity and acceleration of base_footprint itself, from its own positions
        # (4-tick differences), so the truth and the IMU describe the same point.  The
        # actor velocity is not at that point: with it, the sideways acceleration in
        # corners read 6.6 % above r * v_x, and the filter took that as extra speed.
        self._pos_hist.append((t, T[:3, 3].copy()))
        if len(self._pos_hist) >= 5:
            (ta, pa), (tb, pb) = self._pos_hist[-5], self._pos_hist[-1]
            v_world = (pb - pa) / max(tb - ta, 1e-6)
        else:
            v_world = convert.vec(self.vehicle.get_velocity())
        v_body = R.T @ v_world
        if self._prev is not None:
            dt = t - self._prev[0]
        else:
            dt = self.dt
        self._prev = (t, v_body.copy())

        # Truth.
        cs = CarState()
        cs.header.stamp, cs.header.frame_id = st, 'map'
        cs.child_frame_id = 'base_footprint_gt'
        cs.pose.pose.position.x, cs.pose.pose.position.y, cs.pose.pose.position.z = (
            float(v) for v in Tm[:3, 3])
        cs.pose.pose.orientation.z, cs.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cs.twist.twist.linear.x, cs.twist.twist.linear.y = float(v_body[0]), float(v_body[1])
        cs.twist.twist.angular.z = float(w_body[2])
        self.pub['truth'].publish(cs)
        tfm = TransformStamped()
        tfm.header.stamp, tfm.header.frame_id, tfm.child_frame_id = st, 'map', 'base_footprint_gt'
        tfm.transform.translation.x, tfm.transform.translation.y = float(Tm[0, 3]), float(Tm[1, 3])
        tfm.transform.rotation.z, tfm.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tf.sendTransform(tfm)

        # IMU: specific force from the PhysX state (true 3D motion and tilt, gravity added)
        # + the MTi-8 model.  CARLA's own accelerometer differentiates positions over
        # tiny steps and read a steady -5.7 m/s^2 on a crawling car in a test.
        if self.imu is None:
            self.imu = models.ImuModel(1.0 / self.dt, self.rng_imu)
        # get_acceleration() was not usable either (+5.5 m/s^2 on a car at rest), so
        # differentiate the base point's velocity over the last 4 ticks (20 ms).
        self._vel_hist.append((t, v_world))
        if len(self._vel_hist) >= 5:
            (t0, v0), (t1, v1) = self._vel_hist[-5], self._vel_hist[-1]
            a_world = (v1 - v0) / max(t1 - t0, 1e-6)
        else:
            a_world = np.zeros(3)
        acc = R.T @ (a_world + np.array([0.0, 0.0, G]))
        gyro, accel = self.imu.sample(w_body, acc, self.dt)
        m = Imu()
        m.header.stamp, m.header.frame_id = st, 'imu_link'
        m.orientation_covariance[0] = -1.0
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in gyro)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = (
            float(v) for v in accel)
        self.pub['imu'].publish(m)

        if self._due('wheels', t, 0.01):              # 100 Hz, as the ADS-DV CAN
            self._publish_wheels(st, t, v_body, w_body, accel[0])
        if self._due('cones', t, 0.04):
            self._check_touches(Tm)
            if 'cones' in self.pub:
                self._publish_cones(st, Tm)
        if self._due('can_state', t, 0.1):
            self.pub['can_state'].publish(CanState(as_state=self._as_state,
                                                   ami_state=CanState.AMI_TRACK_DRIVE))
        if 'image' in self.pub:
            self._camera(t)
        if self.gnss.mode != 'off' and self._due('gnss', t, 0.1):
            self._gnss_epoch(st, t, T, v_world, w_body)
        while self._gnss_queue and self._gnss_queue[0][0] <= t:
            _, fix, vel, ft = self._gnss_queue.popleft()
            self.pub['fix'].publish(fix)
            self.pub['vel'].publish(vel)
            self.pub['fixtype'].publish(String(data=ft))
        self._accumulate_lidar(st, t, lidar_d)

    def _due(self, key, t, period):
        """True at the first tick of each `period` of sim time (rates that do not depend
        on the tick length)."""
        k = int(t / period + 1e-6)
        if self._last_due.get(key) == k:
            return False
        self._last_due[key] = k
        return True

    def _check_frames(self, n):
        """Warn if one world.tick() advanced more than one frame.  In this CARLA build a
        tick of 0.005 or 0.01 s advanced about two frames once the car moved (0.02, 0.03
        and 0.04 s did too; 0.00625 s never did): the clock and the car then move two
        steps per loop, and the sensors run at half their rates.  The PhysX runs of the
        report at 0.005 s had the IMU at 100 Hz, the wheels at 50 Hz and the lidar at 5 Hz."""
        e = self._extra_frames
        e[0] += int(n > 1)
        e[1] += 1
        if e[1] >= int(round(2.0 / self.dt)):
            if e[0] > 0.05 * e[1]:
                self.get_logger().error(
                    f'{100.0 * e[0] / e[1]:.0f} % of the ticks advanced more than one CARLA frame: a CARLA '
                    f'fault at this tick length ({self.dt} s); the sensors run slower than asked. '
                    f'Use sim_dt 0.00625.')
            e[0] = e[1] = 0

    @staticmethod
    def _rpy(R):
        return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
                math.atan2(R[1, 0], R[0, 0]))

    def _publish_wheels(self, st, t, v_body, w_body, ax):
        carla = self.carla
        L, tw, r = self.L, self.track_w, self.radius
        if self._chrono:
            r = float(self.g('chrono_rolling_radius'))
            # CARLA reads 0 for the wheel angles of a Chrono car; Chrono's rack follows
            # the input at once, so the applied angle is the wheel angle.
            fl = fr = self._steer_applied
        else:
            fl = math.radians(-self.vehicle.get_wheel_steer_angle(carla.VehicleWheelLocation.FL_Wheel))
            fr = math.radians(-self.vehicle.get_wheel_steer_angle(carla.VehicleWheelLocation.FR_Wheel))
        delta = 0.5 * (fl + fr)
        speeds = None
        if self._telemetry:
            try:
                tel = self.vehicle.get_telemetry_data()
                speeds = [abs(w.omega) * r for w in tel.wheels[:4]]
            except Exception:
                speeds = None
        if speeds is None:
            speeds = list(models.wheel_speeds(v_body[0], v_body[1], w_body[2], delta, L, tw, L / 2, L / 2))
            if self.slip is not None:
                k = self.slip.step(t, 0.01, ax)
                speeds = [s * (1 + ki) for s, ki in zip(speeds, k)]
        # As the ADS-DV reports them: the wheel's rolling speed as rpm of a tyre that is
        # rolling_radius_error larger than the stack's nominal 0.2525 m (as in Gazebo).
        k_rpm = 60.0 / (2 * math.pi * 0.2525 * (1.0 + float(self.g('rolling_radius_error'))))
        msg = WheelSpeedsStamped()
        msg.header.stamp, msg.header.frame_id = st, 'base_footprint'
        msg.speeds.steering = float(round(delta / math.radians(0.1)) * math.radians(0.1))
        rpm = [float(round(abs(s) * k_rpm)) for s in speeds]
        msg.speeds.lf_speed, msg.speeds.rf_speed, msg.speeds.lb_speed, msg.speeds.rb_speed = rpm
        self.pub['wheels'].publish(msg)
        # What the car's speed controller sees: the reported rpm at the nominal radius.
        self._v_wheels = float(np.mean(rpm)) * 2.0 * math.pi * 0.2525 / 60.0

    def _check_touches(self, Tm):
        """Count each cone whose base (half side about 0.11 m) reaches under the body:
        a geometric check for the evaluation, which does not depend on how the physics
        engine reports contacts."""
        Tinv = np.linalg.inv(Tm)
        x0, x1, yh = self.footprint
        for i, (tag, x, y) in enumerate(self.track_map):
            if i in self._touched:
                continue
            pb = Tinv @ np.array([x, y, 0.0, 1.0])
            if x0 - 0.11 <= pb[0] <= x1 + 0.11 and abs(pb[1]) <= yh + 0.11:
                self._touched.add(i)
                self.get_logger().warn(f'cone touched: {tag} at map ({x:.2f}, {y:.2f}); '
                                       f'{len(self._touched)} so far')

    def _publish_cones(self, st, Tm):
        Tinv = np.linalg.inv(Tm)
        out = ConeArrayWithCovariance()
        out.header.stamp, out.header.frame_id = st, 'base_footprint'
        cr, cc = float(self.g('cone_range')), float(self.g('colour_range'))
        for i, (tag, x, y) in enumerate(self.track_map):
            pb = Tinv @ np.array([x, y, 0.0, 1.0])
            d = math.hypot(pb[0], pb[1])
            if pb[0] < 0 or d > cr:
                continue
            c = ConeWithCovariance()
            c.point.x, c.point.y = float(pb[0]), float(pb[1])
            c.covariance = [0.01, 0.0, 0.0, 0.01]
            if d > cc:
                out.unknown_color_cones.append(c)
            else:
                getattr(out, {'blue': 'blue_cones', 'yellow': 'yellow_cones', 'orange': 'orange_cones',
                              'big_orange': 'big_orange_cones'}[tag]).append(c)
        self.pub['cones'].publish(out)
        if self._tick % 2000 == 0:
            n = sum(len(getattr(out, k)) for k in ('blue_cones', 'yellow_cones', 'orange_cones',
                                                 'big_orange_cones', 'unknown_color_cones'))
            near = min(self.track_map, key=lambda c: math.hypot(c[1] - Tm[0, 3], c[2] - Tm[1, 3]))
            pbn = Tinv @ np.array([near[1], near[2], 0.0, 1.0])
            self.get_logger().info(f'cones sent {n}; car in map ({Tm[0, 3]:.2f}, {Tm[1, 3]:.2f}); '
                                   f'nearest cone {near} -> base ({pbn[0]:.2f}, {pbn[1]:.2f})')

    def _publish_track(self):
        out = ConeArrayWithCovariance()
        out.header.frame_id = 'map'
        for tag, x, y in self.track_map:
            c = ConeWithCovariance()
            c.point.x, c.point.y = float(x), float(y)
            getattr(out, {'blue': 'blue_cones', 'yellow': 'yellow_cones', 'orange': 'orange_cones',
                          'big_orange': 'big_orange_cones'}[tag]).append(c)
        self.pub['track'].publish(out)

    def _camera(self, t):
        """Collect the camera images CARLA has delivered, turn each complete frame into
        ROS messages stamped at its capture time, and publish those whose latency is up."""
        for name in ('cam_rgb', 'cam_depth'):
            q = self._q.get(name)
            while q is not None:
                try:
                    img = q.get_nowait()
                except queue.Empty:
                    break
                self._cam_frames.setdefault(img.frame, {})[name] = img
        need = ('cam_rgb', 'cam_depth') if 'cam_depth' in self._q else ('cam_rgb',)
        for frame in sorted(self._cam_frames):
            parts = self._cam_frames[frame]
            if not all(k in parts for k in need):
                continue
            del self._cam_frames[frame]
            self._camera_frame(parts)
        newest = max(self._cam_frames, default=0)
        for frame in [f for f in self._cam_frames if f < newest - 200]:
            del self._cam_frames[frame]            # a half frame that will never complete
        while self._cam_queue and self._cam_queue[0][0] <= t:
            for pub, msg in self._cam_queue.popleft()[1]:
                self.pub[pub].publish(msg)

    def _camera_frame(self, parts):
        rgb = parts['cam_rgb']
        tc = float(rgb.timestamp)
        st = stamp(tc)
        frame_id = 'zed_depth_camera_frame'
        w, h, f = self.cam_w, self.cam_h, self.cam_f
        bgra = np.frombuffer(rgb.raw_data, dtype=np.uint8).reshape(h, w, 4)
        im = Image()
        im.header = Header(stamp=st, frame_id=frame_id)
        im.height, im.width, im.encoding, im.is_bigendian, im.step = h, w, 'bgr8', 0, 3 * w
        im.data = array.array('B', np.ascontiguousarray(bgra[:, :, :3]).tobytes())
        out = [('image', im)]
        if 'cam_depth' in parts:
            d = np.frombuffer(parts['cam_depth'].raw_data, dtype=np.uint8).reshape(h, w, 4).astype(np.float32)
            # CARLA packs the planar depth into R, G, B: 1000 m * (R + 256 G + 65536 B) / (2^24 - 1).
            z = 1000.0 * (d[:, :, 2] + 256.0 * d[:, :, 1] + 65536.0 * d[:, :, 0]) / 16777215.0
            z = vcu.stereo_depth(z, f, float(self.g('camera_baseline')), float(self.g('depth_disparity_sigma')),
                                 self._depth_rng, z_range=tuple(float(v) for v in self.g('depth_range')))
            dm = Image()
            dm.header = Header(stamp=st, frame_id=frame_id)
            dm.height, dm.width, dm.encoding, dm.is_bigendian, dm.step = h, w, '32FC1', 0, 4 * w
            dm.data = array.array('B', z.astype(np.float32).tobytes())
            out.append(('depth', dm))
        ci = CameraInfo()
        ci.header = Header(stamp=st, frame_id=frame_id)
        ci.height, ci.width = h, w
        ci.distortion_model = 'plumb_bob'
        ci.d = [0.0] * 5
        cx, cy = 0.5 * w, 0.5 * h
        ci.k = [f, 0.0, cx, 0.0, f, cy, 0.0, 0.0, 1.0]
        ci.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        ci.p = [f, 0.0, cx, 0.0, 0.0, f, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        out.append(('camera_info', ci))
        self._cam_queue.append((tc + float(self.g('camera_latency')), out))

    def _gnss_epoch(self, st, t, T, v_world, w_body):
        R = T[:3, :3]
        pos = T[:3, 3] + R @ self.lever
        vel = v_world + R @ np.cross(w_body, self.lever)
        out = self.gnss.sample(t, pos, vel)
        if out is None:
            return
        p, v, ft, ch, cv, sv = out
        lat, lon, h = models.enu_to_lla(p[0], p[1], p[2], self.origin_lla)
        fix = NavSatFix()
        fix.header.stamp, fix.header.frame_id = st, 'gps_base_link'
        fix.status.status = NavSatStatus.STATUS_GBAS_FIX if ft in ('fixed', 'float') else NavSatStatus.STATUS_FIX
        fix.latitude, fix.longitude, fix.altitude = float(lat), float(lon), float(h)
        ch2, cv2 = float(ch) ** 2, float(cv) ** 2          # the message wants floats only
        fix.position_covariance = [ch2, 0.0, 0.0, 0.0, ch2, 0.0, 0.0, 0.0, cv2]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        tw = TwistWithCovarianceStamped()
        tw.header.stamp, tw.header.frame_id = st, 'enu'
        tw.twist.twist.linear.x, tw.twist.twist.linear.y, tw.twist.twist.linear.z = (float(x) for x in v)
        cov = [0.0] * 36
        cov[0] = cov[7] = cov[14] = float(sv) ** 2
        tw.twist.covariance = cov
        self._gnss_queue.append((t + 0.05, fix, tw, ft))

    def _accumulate_lidar(self, st, t, d):
        n = len(d)
        if n:
            pts = np.frombuffer(d.raw_data, dtype=np.float32).reshape(n, 4).copy()
            pts[:, 1] *= -1.0                              # left-handed -> ROS
            self._lidar_parts.append((t, pts))
        if self._tick % int(round(1.0 / (float(self.g('lidar_rate')) * self.dt))) != 0:
            return
        if not self._lidar_parts:
            return
        tt = np.concatenate([np.full(len(p), ti - t, np.float32) for ti, p in self._lidar_parts])
        pts = np.concatenate([p for _, p in self._lidar_parts])
        self._lidar_parts = []
        cloud = np.empty(len(pts), dtype=[('x', 'f4'), ('y', 'f4'), ('z', 'f4'), ('intensity', 'f4'), ('t', 'f4')])
        cloud['x'], cloud['y'], cloud['z'], cloud['intensity'], cloud['t'] = (
            pts[:, 0], pts[:, 1], pts[:, 2], pts[:, 3], tt)
        msg = PointCloud2()
        msg.header = Header(stamp=st, frame_id='lidar_link')
        msg.height, msg.width = 1, len(cloud)
        msg.fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate(('x', 'y', 'z', 'intensity', 't'))]
        msg.is_bigendian, msg.point_step, msg.row_step, msg.is_dense = False, 20, 20 * len(cloud), True
        # array('B'), not bytes: rclpy checks a bytes value byte by byte in Python, which
        # took about 0.2 s per scan and stalled the simulation every 20 ticks.
        msg.data = array.array('B', cloud.tobytes())
        self.pub['lidar'].publish(msg)

    def destroy_node(self):
        self._running = False
        try:
            self._thread.join(timeout=2.0)
            for s in self._sensors + self._shots:
                s.stop()
                s.destroy()
            self.vehicle.destroy()
            st = self.world.get_settings()
            st.synchronous_mode = False
            st.fixed_delta_seconds = None
            self.world.apply_settings(st)
            track.clear(self.world)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
