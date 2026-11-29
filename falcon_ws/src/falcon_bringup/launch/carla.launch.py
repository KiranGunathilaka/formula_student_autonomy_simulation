"""
Falcon stack on CARLA (start the CARLA server first; see docs/DEVELOPMENT.md, section 5,
and sim/carla_vehicle/README.md).

  ros2 launch falcon_bringup carla.launch.py track:=lidar_test_track scenery:=dynamic

The bridge (falcon_carla_bridge) builds the FSUK-style world, places the track's cones,
spawns the car and its sensors, and publishes the same topics as the Gazebo setup, so the
estimator, the cone SLAM, the planner and the controller are the ones sim.launch.py runs.

car:=microlino (default) is a stock CARLA car on the generated pad world; it runs on the
CARLA shipping build.  car:=adsdv is the ADS-DV built by sim/carla_vehicle on the Falcon
map; it needs the CARLA source tree in game mode (scripts/dev/carla_server.sh editor),
and its dynamics run in Project Chrono (physics:=physx for CARLA's PhysX).
The car sets the world, the blueprint, the geometry for the estimators, the lidar mount
and the body box; any of those arguments overrides it.  The geometry must match what the
bridge prints at start-up.  See docs/DEVELOPMENT.md.

cones:=perception (default) runs the stack as on the car: the bridge renders the ZED2
(colour and stereo depth) and publishes no true cones; YOLO, cone_depth_localizer and
cone_fuser give the planner and the cone map their cones, with colour from the camera
only.  cones:=sim gives them the bridge's true cones instead (no camera).  Only the
evaluation (localization_eval) reads the ground truth.
"""

import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, Shutdown, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Per car: world, blueprint, geometry (m), lidar mount (x,y,z m, roll,pitch,yaw deg in
# base_footprint) and body box [x_min, x_max, y_half, z_max] (lidar points of the car).
CARS = {
    'microlino': {'world': 'fsuk', 'vehicle_bp': 'vehicle.micro.microlino', 'wheelbase': '1.525',
                  'track_width': '0.957', 'track_front': '1.192', 'track_rear': '0.722',
                  'lidar_mount': '1.25,0.0,0.60,0,0,0', 'body_box': [-1.25, 1.2, 0.8, 1.6],
                  'camera_mount': '1.20,0.0,0.80,0,12,0',
                  'physics': 'physx', 'sim_dt': '0.005'},
    # ADS-DV spec: wheelbase 1530 mm, track 1200 mm; lidar and camera on the sensor plate
    # as in falcon_description/config/vehicles/ads_dv.yaml.
    'adsdv': {'world': 'falcon', 'vehicle_bp': 'vehicle.falcon.adsdv', 'wheelbase': '1.53',
              'track_width': '1.2', 'track_front': '1.2', 'track_rear': '1.2',
              'lidar_mount': '0.423,0.0,0.57,0,0,0', 'body_box': [-1.45, 1.55, 0.85, 0.85],
              'camera_mount': '0.375,0.0,0.62,0,15,0',
              # Project Chrono dynamics (sim/carla_vehicle/chrono).  6.25 ms ticks (IMU at
              # 160 Hz): this CARLA build moves a Chrono car twice as far as it should at
              # 5 ms ticks.  physics:=physx sim_dt:=0.005 is the older PhysX car.
              'physics': 'chrono', 'sim_dt': '0.00625'},
}

ARGS = [
    ('carla_host', 'localhost', 'CARLA server'),
    ('carla_port', '2000', ''),
    ('car', 'microlino', 'microlino (stock CARLA car, shipping build) | adsdv (the ADS-DV, Falcon map, editor game mode)'),
    ('world', '', 'empty = from the car; fsuk (generated pad world) | falcon (the Falcon map) | a CARLA map name'),
    ('scenery', 'static', 'world:=fsuk: none | static | dynamic (people, cars, moved trailers)'),
    ('scenery_seed', '3', ''),
    ('track', 'lidar_test_track', 'track CSV: a path, or a name in falcon_bringup/tracks'),
    ('vehicle_bp', '', 'CARLA vehicle blueprint (empty = from the car)'),
    ('wheelbase', '', 'of the CARLA car (m), as the bridge prints it (empty = from the car)'),
    ('track_width', '', 'mean track (m), for the old EKF (empty = from the car)'),
    ('track_front', '', 'front track (m), for the ESKF (empty = from the car)'),
    ('track_rear', '', 'rear track (m), for the ESKF (empty = from the car)'),
    ('lidar_channels', '128', 'CARLA ray-cast lidar shaped like the ATX: 120 x 20 deg, 200 m'),
    ('lidar_points_per_second', '2400000', ''),
    ('lidar_mount', '', 'x,y,z (m), roll,pitch,yaw (deg) in base_footprint (empty = from the car)'),
    ('cones', 'perception', 'perception: the planner and the cone map get the camera (YOLO) + lidar '
                            'fused cones, as on the car | sim: the true cones from the bridge, '
                            'coloured to 15 m (the stack before 23 Nov 2026; no camera)'),
    ('camera_mount', '', 'ZED2 centre: x,y,z (m), roll,pitch,yaw (deg, pitch > 0 down) in '
                         'base_footprint (empty = from the car)'),
    ('camera_size', '1280x720', 'ZED2 HD720'),
    ('camera_rate', '15', 'Hz'),
    ('camera_latency', '0.06', 's from capture to publish'),
    ('steer_actuator', 'true', 'steering through the delay, rate limit and backlash of the '
                               "organisers' VCU model (false: the request at once, before 23 Nov 2026)"),
    ('gnss_mode', 'off', 'off | single | rtk'),
    ('sensor_seed', '1', ''),
    ('realtime_factor', '1.0', 'cap on sim speed (0 = as fast as CARLA runs)'),
    ('weather', '', "empty = the map's own weather; or a carla.WeatherParameters preset such as ClearNoon"),
    ('screenshot_dir', '', 'save chase and overhead camera images here'),
    ('screenshot_period', '10.0', 's of sim time between images (0.05 = 20 fps video frames)'),
    ('screenshot_cameras', 'chase,top', 'chase | top | chase,top'),
    ('screenshot_ext', 'png', 'png | jpg'),
    ('screenshot_size', '1920x1080', ''),
    ('spectator', 'none', 'none | chase | top: the CARLA window view follows the car'),
    ('rviz', 'false', 'RViz with the Falcon layout (needs a display)'),
    ('rviz_view', 'default', 'default (follows behind the car) | iso (top isometric view that follows the car)'),
    ('physics', '', 'empty = from the car; physx | chrono (Project Chrono multibody dynamics, ADS-DV only)'),
    ('sim_dt', '', 'CARLA step (s), empty = from the car; the IMU comes at 1/sim_dt'),
    ('profile_period', '0', '> 0: the bridge logs the wall time of each part of a tick every N ticks'),
    ('localization', 'eskf', 'eskf | slam (the old odometry EKF)'),
    ('lio', 'true', ''),
    ('lio_fuse', 'true', ''),
    ('lio_mode', 'split', ''),
    ('gnss_position', 'false', ''),
    ('controller', 'pure_pursuit', 'pure_pursuit | mpc (falcon_planning/mpc.py)'),
    ('target_speed', '3.0', ''),
    ('max_lateral_accel', '3.0', ''),
    ('max_accel', '', "controller's acceleration limit (m/s^2; empty = its config file)"),
    ('max_decel', '', "controller's planned braking (m/s^2; empty = its config file)"),
    ('laps', '0', 'laps for the planner; after them the car brakes to a stop (0 = unlimited)'),
    ('coverage_laps', '1', 'laps before the localisation report'),
    ('lap_end', 'line', 'a report lap ends on the timing line between the big orange cones (line) '
                        'or back at the start point (start, the rule before 23 Nov 2026)'),
    ('cell_diagonals', 'true', 'planner crosses corridor-cell diagonals longer than the track width '
                               '(false: the planner before 23 Nov 2026, short paths on 5 m straights)'),
    ('drive_limits', 'true', 'MPC plans acceleration from the motor limits (false: constant max_accel)'),
    ('end_speed', '', 'MPC: m/s it must be able to slow to at the end of the seen path '
                      '(empty: its config; -1: the speed of a full-lock corner)'),
    ('exit_on_finish', 'false', 'end the launch when the report is written'),
    ('run_name', '', ''),
    ('output_dir', '', 'default $FALCON_RUNS_DIR or ~/falcon_runs'),
    ('detector_max_range', '40', 'cone detector range for the SLAM (m)'),
    ('record', '', 'ros2 bag record into this directory'),
]

RECORD_TOPICS = ['/imu/data', '/ros_can/wheel_speeds', '/gnss/fix', '/gnss/vel', '/lidar/points_ds',
                 '/falcon/lidar_cones', '/falcon/camera_cones', '/falcon/fused_cones',
                 '/ground_truth/state', '/ground_truth/gnss_fix',
                 '/ground_truth/track', '/localization/odom', '/localization/pose',
                 '/localization/status', '/localization/lidar_odometry',
                 '/localization/estimator_status', '/tf', '/tf_static']


def _track_csv(track):
    if track.endswith('.csv') and os.path.isfile(os.path.expanduser(track)):
        return os.path.expanduser(track)
    own = os.path.join(get_package_share_directory('falcon_bringup'), 'tracks', f'{track}.csv')
    if os.path.isfile(own):
        return own
    runs = os.path.join(os.path.expanduser(os.environ.get('FALCON_RUNS_DIR', '~/falcon_runs')),
                        'tracks', f'{track}.csv')
    if os.path.isfile(runs):
        return runs
    raise RuntimeError(f'track:={track}: no CSV found')


def _chrono_base():
    """sim/carla_vehicle/chrono of this repository, which holds the ADS-DV Chrono model.
    The CARLA server reads it, so it must be on the server's machine at this path."""
    src = os.environ.get('FALCON_SRC', '')
    if not src:                                  # .../falcon_ws/install/share/falcon_bringup
        src = os.path.abspath(os.path.join(get_package_share_directory('falcon_bringup'),
                                           '..', '..', '..', '..'))
    return os.path.join(src, 'sim', 'carla_vehicle', 'chrono', '')


def _viz_urdf():
    """The ADS-DV URDF of the Gazebo setup, for the RViz car model only.  Every link but
    base_footprint gets a 'viz_' prefix, because the CARLA stack publishes its own
    lidar_link and imu_link at the CARLA mount.  Every joint is fixed, and the Gazebo
    plugins and the meshes that RViz cannot find are removed."""
    import xml.etree.ElementTree as ET
    from falcon_description import config as cfg
    from falcon_description.urdf_builder import build
    root = ET.fromstring(build(cfg.load_vehicle('ads_dv', {}), cfg.load_lidar('hesai_atx', {}),
                               simulate_perception=False))
    for el in list(root):
        if el.tag in ('gazebo', 'transmission', 'ros2_control'):
            root.remove(el)
    ren = lambda n: n if n == 'base_footprint' else f'viz_{n}'  # noqa: E731
    for link in root.findall('link'):
        link.set('name', ren(link.get('name')))
        for el in link.findall('collision') + [v for v in link.findall('visual')
                                               if '$(find' in ET.tostring(v, encoding='unicode')]:
            link.remove(el)
    for j in root.findall('joint'):
        j.set('type', 'fixed')
        for el in [e for e in j if e.tag in ('limit', 'axis', 'dynamics', 'mimic', 'safety_controller')]:
            j.remove(el)
        for end in ('parent', 'child'):
            j.find(end).set('link', ren(j.find(end).get('link')))
    return ET.tostring(root, encoding='unicode')


def _setup(context):
    a = {n: LaunchConfiguration(n).perform(context) for n, _, _ in ARGS}
    if a['car'] not in CARS:
        raise RuntimeError(f"car:={a['car']}: use one of {sorted(CARS)}")
    car = CARS[a['car']]
    for k in ('world', 'vehicle_bp', 'wheelbase', 'track_width', 'track_front', 'track_rear', 'lidar_mount',
              'camera_mount', 'physics', 'sim_dt'):
        if not a[k]:
            a[k] = car[k]
    if a['cones'] not in ('perception', 'sim'):
        raise RuntimeError(f"cones:={a['cones']}: use perception or sim")
    perception = a['cones'] == 'perception'
    cones_topic = '/falcon/fused_cones' if perception else '/cones'
    on = lambda k: a[k].lower() in ('true', '1', 'yes')  # noqa: E731
    sim = {'use_sim_time': True}
    blas1 = {'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'}
    mount = [float(v) for v in a['lidar_mount'].split(',')]
    L, T, R = float(a['wheelbase']), float(a['track_width']), 0.2525
    body_box = car['body_box']
    csv = _track_csv(a['track'])
    eskf = a['localization'] == 'eskf'
    # Big shared-memory segments, so dense lidar clouds (2-5 MB) arrive whole (as in sim.launch.py).
    actions = [SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', os.path.join(
        get_package_share_directory('falcon_bringup'), 'config', 'fastdds_sim.xml'))]

    def static_tf(child, xyz, rpy=(0.0, 0.0, 0.0)):
        import math
        return Node(package='tf2_ros', executable='static_transform_publisher', name=f'tf_{child}',
                    arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                               '--roll', str(math.radians(rpy[0])), '--pitch', str(math.radians(rpy[1])),
                               '--yaw', str(math.radians(rpy[2])), '--frame-id', 'base_footprint',
                               '--child-frame-id', child],
                    parameters=[sim])
    actions += [static_tf('lidar_link', mount[:3], mount[3:6]),
                static_tf('imu_link', (0.0, 0.0, 0.2525)),
                static_tf('gps_base_link', (0.463, 0.068, 0.477))]
    cam = [float(v) for v in a['camera_mount'].split(',')]
    if perception:
        # The ZED2's left lens, 0.06 m left of its centre, in the Gazebo camera's frame
        # name and convention (x forward): the bridge stamps its images in it, and
        # cone_depth_localizer reads the camera pose from this transform.
        import math
        r, p, y = (math.radians(v) for v in cam[3:6])
        lens = [cam[0] + 0.06 * (math.cos(y) * math.sin(p) * math.sin(r) - math.sin(y) * math.cos(r)),
                cam[1] + 0.06 * (math.sin(y) * math.sin(p) * math.sin(r) + math.cos(y) * math.cos(r)),
                cam[2] + 0.06 * math.cos(p) * math.sin(r)]
        actions.append(static_tf('zed_depth_camera_frame', lens, cam[3:6]))

    actions.append(Node(
        package='falcon_carla_bridge', executable='carla_bridge', name='carla_bridge', output='screen',
        additional_env={'OPENBLAS_NUM_THREADS': '2'},
        parameters=[{'host': a['carla_host'], 'port': int(a['carla_port']), 'world': a['world'],
                     'scenery': a['scenery'], 'scenery_seed': int(a['scenery_seed']),
                     'vehicle': a['vehicle_bp'], 'track_csv': csv, 'lidar_mount': mount,
                     'lidar_channels': int(a['lidar_channels']),
                     'lidar_points_per_second': int(a['lidar_points_per_second']),
                     'gnss_mode': a['gnss_mode'], 'seed': int(a['sensor_seed']),
                     'realtime_factor': float(a['realtime_factor']), 'weather': a['weather'],
                     'screenshot_dir': os.path.expanduser(a['screenshot_dir']),
                     'screenshot_period': float(a['screenshot_period']),
                     'screenshot_cameras': a['screenshot_cameras'],
                     'screenshot_ext': a['screenshot_ext'],
                     'screenshot_size': a['screenshot_size'], 'spectator': a['spectator'],
                     'dt': float(a['sim_dt']), 'profile_period': int(a['profile_period']),
                     'physics': a['physics'],
                     'chrono_base_path': _chrono_base(),
                     'sim_cones': not perception, 'camera': perception, 'camera_mount': cam,
                     'camera_size': a['camera_size'], 'camera_rate': float(a['camera_rate']),
                     'camera_latency': float(a['camera_latency']),
                     'steer_actuator': on('steer_actuator')}]))
    if on('rviz'):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz', output='log',
            arguments=['-d', os.path.join(get_package_share_directory('falcon_bringup'),
                                          'config', 'falcon_iso.rviz' if a['rviz_view'] == 'iso' else 'falcon.rviz')],
            parameters=[sim]))
        if a['car'] == 'adsdv':
            # The car model in RViz (the stock Microlino has no URDF).
            actions.append(Node(
                package='robot_state_publisher', executable='robot_state_publisher',
                name='robot_state_publisher', output='log',
                parameters=[{'robot_description': _viz_urdf(), **sim}],
                arguments=['--ros-args', '--log-level', 'warn']))

    wheel = {'wheelbase': L, 'track': T, 'wheel_radius': R, **sim}
    if eskf:
        actions.append(Node(
            package='falcon_localization', executable='eskf', name='eskf', output='screen',
            additional_env=blas1,
            parameters=[{**wheel, 'track': float(a['track_front']),
                         'track_rear': float(a['track_rear']), 'imu_in_base': [0.0, 0.0, 0.2525],
                         'gnss_lever_base': [0.463, 0.068, 0.477],
                         'use_gnss_velocity': a['gnss_mode'] != 'off',
                         'use_gnss_position': on('gnss_position') and a['gnss_mode'] != 'off',
                         'gnss_origin': [52.0786, -1.0169, 150.0],
                         'use_lidar': on('lio') and on('lio_fuse'), 'lidar_mode': a['lio_mode']}]))
    else:
        actions.append(Node(package='falcon_localization', executable='odometry_ekf',
                            name='odometry_ekf', output='screen', additional_env=blas1,
                            parameters=[wheel]))
    if on('lio'):
        # Also with the old EKF in the loop: the recording then holds the lidar odometry
        # for the replay, and the cone detector gets the de-skewed cloud.
        actions.append(Node(
            package='falcon_localization', executable='lidar_odometry', name='lidar_odometry',
            output='screen', additional_env={'OPENBLAS_NUM_THREADS': '2', 'OMP_NUM_THREADS': '4'},
            parameters=[{'lidar_mount': mount, 'body_box': body_box, 'max_range': 200.0,
                         'deskewed_topic': '/lidar/points_deskewed',
                         'odom_topic': '/localization/odom3d' if eskf else '/localization/odom', **sim}]))
    actions += [
        Node(package='falcon_localization', executable='cone_slam', name='cone_slam', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '4'},
             parameters=[{'initial_pose': [0.0, 0.0, 0.0], 'sensor_xy': mount[:2], **sim}]),
        Node(package='falcon_cone_perception', executable='lidar_cone_detector_3d.py',
             name='lidar_cone_detector', output='screen', additional_env=blas1,
             # On the de-skewed cloud of the lidar odometry when it runs (CARLA scans take
             # 0.1 s and smear the cones), else on the raw cloud.
             # Ground plane per scan: the CARLA cars pitch and roll on their suspension.
             # The Falcon map has FS-AI cones, so the detector keeps its FS cone sizes; CARLA's
             # own maps use its larger construction cones.
             parameters=[{'body_box': body_box, 'max_range_m': float(a['detector_max_range']),
                          **({} if a['world'] == 'falcon' else {'max_z_m': 1.0, 'max_cluster_size_m': 0.6}),
                          'ground_plane_fit': True,
                          'points_topic': '/lidar/points_deskewed' if on('lio') else '/lidar/points',
                          **sim}]),
    ]
    if perception:
        # The perception of the car: YOLO (FSOCO-trained) finds and colours the cones in the
        # ZED image, the depth image places them, and the fuser matches them to the lidar
        # cones above (/falcon/lidar_cones) and keeps the camera's colour.
        percep = get_package_share_directory('falcon_cone_perception')
        actions += [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                os.path.join(percep, 'launch', 'camera_cone_detection.launch.py'))),
            Node(package='falcon_cone_perception', executable='cone_depth_localizer.py',
                 name='cone_depth_localizer', output='screen', additional_env=blas1,
                 parameters=[sim]),
            Node(package='falcon_cone_perception', executable='cone_fuser.py',
                 name='cone_fuser', output='screen', parameters=[sim]),
        ]
    planning = get_package_share_directory('falcon_planning')
    actions += [
        Node(package='falcon_cone_map_builder', executable='falcon_cone_map_builder_node',
             name='falcon_cone_map_builder_node', output='screen',
             parameters=[os.path.join(get_package_share_directory('falcon_cone_map_builder'),
                                      'config', 'cone_map_builder.yaml'),
                         {'input_topic': cones_topic, **sim}]),
        Node(package='falcon_planning', executable='path_planner_node', name='path_planner_node',
             output='screen', parameters=[os.path.join(planning, 'config', 'path_planner.yaml'),
                                         {'cones_topic': cones_topic, 'total_laps': int(a['laps']),
                                          **({} if on('cell_diagonals') else {'max_diagonal_m': 0.0}),
                                          **sim}]),
        Node(package='falcon_planning',
             executable='mpc_node' if a['controller'] == 'mpc' else 'pure_pursuit_node',
             name='mpc_node' if a['controller'] == 'mpc' else 'pure_pursuit_node', output='screen',
             parameters=[os.path.join(planning, 'config',
                                      'mpc.yaml' if a['controller'] == 'mpc' else 'pure_pursuit.yaml'),
                         {'cmd_topic': '/falcon/cmd_auto', 'wheelbase': L,
                          'max_steering_angle': 0.3665,
                          'target_speed': float(a['target_speed']),
                          'max_lateral_accel': float(a['max_lateral_accel']),
                          **{k: float(a[k]) for k in ('max_accel', 'max_decel') if a[k]},
                          **({} if on('drive_limits') or a['controller'] != 'mpc' else {'vehicle_mass': 0.0}),
                          **({'end_speed': float(a['end_speed'])} if a['end_speed'] and a['controller'] == 'mpc' else {}),
                          **sim}]),
        Node(package='falcon_teleop', executable='cmd_mux', name='cmd_mux', output='screen',
             parameters=[sim]),
    ]
    info = {'simulator': 'carla', 'controller': a['controller'], 'car': a['car'], 'world': a['world'], 'scenery': a['scenery'], 'track': a['track'],
            'vehicle': a['vehicle_bp'], 'localization': a['localization'], 'lio': on('lio'),
            'lio_fuse': on('lio_fuse'), 'gnss_mode': a['gnss_mode'], 'target_speed': float(a['target_speed']),
            'physics': a['physics'], 'sim_dt': float(a['sim_dt']),
            'max_lateral_accel': float(a['max_lateral_accel']), 'max_accel': a['max_accel'],
            'max_decel': a['max_decel'], 'laps': int(a['laps']), 'lap_end': a['lap_end'],
            'cell_diagonals': on('cell_diagonals'), 'drive_limits': on('drive_limits'),
            'end_speed': a['end_speed'], 'cones': a['cones'], 'steer_actuator': on('steer_actuator')}
    out = {'output_dir': a['output_dir']} if a['output_dir'] else {}
    import datetime
    run = a['run_name'] or f"carla_{datetime.datetime.now():%Y%m%d_%H%M%S}"
    actions.append(Node(
        package='falcon_evaluation', executable='localization_eval', name='localization_eval',
        output='screen', additional_env=blas1,
        parameters=[{'laps': int(a['coverage_laps']), 'run_name': run, 'lap_end': a['lap_end'],
                     'exit_on_finish': on('exit_on_finish'), 'run_info_json': json.dumps(info),
                     **out, **sim}],
        on_exit=[Shutdown(reason='report written')] if on('exit_on_finish') else None))
    if a['record']:
        actions.append(TimerAction(period=1.0, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.expanduser(a['record']),
                 '--include-hidden-topics'] + RECORD_TOPICS, output='screen')]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(n, default_value=d, description=h)
                              for n, d, h in ARGS] + [OpaqueFunction(function=_setup)])
