# Working on the state estimator

This guide shows how to run, test and change the pose estimator of the Falcon stack.
It covers the error-state EKF, the lidar odometry, the Gazebo and CARLA runs, and the
offline replay that compares estimators on one recording.

The README tells you how to install the stack and start the simulation. Read it first.

## Contents

1. [The parts and where they are](#1-the-parts-and-where-they-are)
2. [Set up a run machine](#2-set-up-a-run-machine)
3. [The work loop](#3-the-work-loop)
4. [Run one Gazebo lap](#4-run-one-gazebo-lap)
5. [Run one CARLA lap](#5-run-one-carla-lap)
6. [Replay a recording offline](#6-replay-a-recording-offline)
7. [Read the results](#7-read-the-results)
8. [Change the filter](#8-change-the-filter)
9. [Run the tests](#9-run-the-tests)
10. [Batch runs](#10-batch-runs)
11. [Problems and fixes](#11-problems-and-fixes)

## 1. The parts and where they are

The **ESKF** (error-state extended Kalman filter) estimates the pose and velocity of the
car. The IMU moves the state forward at every sample. The wheels, the lidar odometry and
the GNSS then correct it. The **cone SLAM** builds the cone map on top of the ESKF and
gives the pose in the map frame.

| Part | File | What it does |
|---|---|---|
| Filter core | `falcon_ws/src/falcon_localization/falcon_localization/eskf/filter.py` | state, IMU prediction, Joseph update, clone of the pose |
| Measurement models | `.../eskf/updates.py` | wheels, no-side-slip rule (NHC), standstill (ZUPT), GNSS, lidar |
| Event loop | `.../eskf/engine.py` | sorts the measurements by time, runs the updates, holds `DEFAULTS` (every setting) |
| ROS node | `.../eskf_node.py` | topics in and out; every key of `DEFAULTS` is also a ROS parameter |
| Lidar odometry | `.../lidar_odometry.py`, `lidar_odometry_node.py` | scan matching with small_gicp, its information matrix, the far-field rules |
| Old odometry EKF | `.../odometry.py` | the planar 6-state EKF that the ESKF replaces (`localization:=slam`) |
| Cone SLAM | `.../slam.py` | EKF-SLAM on the lidar cones |
| Simulated sensors | `falcon_ws/src/falcon_sim_sensors/` | IMU, wheel, GNSS, slip and tilt models for Gazebo |
| CARLA bridge | `falcon_ws/src/falcon_carla_bridge/` | the FSUK-style world, the cones, the car and its sensors on CARLA |
| CARLA car | `sim/carla_vehicle/` | builds the ADS-DV as a CARLA vehicle (EUFS meshes, spec dimensions) and its CARLA map |
| Offline analysis | `analysis/` | replay, metrics and figures |
| Run scripts | `scripts/dev/` | sync, build, single runs, batches, replays |

```mermaid
flowchart LR
  IMU[/imu/data/] --> ESKF
  CAN[/ros_can/wheel_speeds/] --> ESKF
  GNSS[/gnss/fix, /gnss/vel/] --> ESKF
  LID[/lidar/points/] --> LO[lidar odometry] --> ESKF
  ESKF -->|/localization/odom, TF odom to base_footprint| SLAM[cone SLAM]
  LID --> DET[cone detector] --> SLAM
  SLAM -->|TF map to odom| PLAN[planner and controller]
```
*Figure 1: data flow. The ESKF replaces the old odometry EKF. The topics and frames stay the same, so the SLAM and the planner do not change.*

## 2. Set up a run machine

You can run everything on one machine. The scripts also support two machines: you edit
on your laptop, and a stronger machine with an NVIDIA GPU runs the simulators. This
guide calls the second machine the **run machine**.

The scripts in `scripts/dev` read their paths from `scripts/dev/env.sh`. The defaults
suit the current run machine. To change a path, set the variable in your shell first:

| Variable | Default | Holds |
|---|---|---|
| `FALCON_DEV` | `~/falcon_dev` | `bags/`, `runs/`, `logs/`, `venv/` |
| `FALCON_SRC` | `$FALCON_DEV/falcon_autonomy` | this repository |
| `FALCON_VENV` | `$FALCON_DEV/venv` | Python packages for the lidar odometry and the analysis |
| `CARLA_ROOT` | `~/carla-server` | CARLA source tree (editor mode) |
| `CARLA_DIST` | first folder in `$CARLA_ROOT/Dist` | CARLA shipping build |
| `ROS_DOMAIN_ID` | `57` | keeps the runs away from other ROS machines |

Do these steps once on the run machine:

1. Install ROS 2 Humble and the packages that the README lists.
2. Make the run folder: `mkdir -p ~/falcon_dev`.
3. Make the Python environment. Use `--system-site-packages` so that ROS stays visible:
   ```bash
   python3 -m venv --system-site-packages ~/falcon_dev/venv
   ~/falcon_dev/venv/bin/pip install small_gicp rosbags numpy scipy matplotlib pytest
   ```
4. For CARLA, install the CARLA Python package that matches the server. CARLA 0.9.16
   ships it as a wheel in `PythonAPI/carla/dist/` of the build:
   ```bash
   ~/falcon_dev/venv/bin/pip install $CARLA_DIST/PythonAPI/carla/dist/carla-0.9.16-cp310-*.whl
   ```
5. From your laptop, copy the repository over and build it:
   ```bash
   scripts/dev/sync.sh user@run-machine --build
   ```
   After the first build, colcon rebuilds only the packages that changed. On the
   current run machine that takes under 1 minute.

If you use one machine, clone the repository to `~/falcon_dev/falcon_autonomy` (or set
`FALCON_SRC`), then run `scripts/dev/build.sh`.

The Python packages are installed with `--symlink-install`. Thus a change to a `.py`
file works at the next launch without a rebuild. A new file, a new launch argument in
`setup.py` or a C++ change needs a rebuild.

## 3. The work loop

Most changes follow the same loop. The offline replay is fast and repeatable, so do most
of the work there. Use a closed-loop run to confirm a change at the end.

```mermaid
flowchart LR
  A[record a run once] --> B[change a setting or a model]
  B --> C[replay the recording]
  C --> D{better on the metrics?}
  D -- no --> B
  D -- yes --> E[run the unit tests]
  E --> F[closed-loop run in Gazebo, then CARLA]
  F --> G[commit]
```
*Figure 2: the work loop. On the current run machine, one replay of a lap through every setup takes 1 to 3 minutes, and one closed-loop Gazebo lap takes about 3 minutes.*

A **closed-loop run** is a run where the stack drives the car with its own estimate. A
bad estimate then changes the path. A **replay** feeds a recording to the estimator
offline. All setups then see the same sensor data, so the comparison is fair.

## 4. Run one Gazebo lap

To watch a lap with the Gazebo window and RViz, launch it directly:

```bash
source scripts/setup_falcon.sh --setup
ros2 launch falcon_bringup sim.launch.py track:=lidar_test_track localization:=eskf \
    scenery:=static detector_max_range:=40
```

The arguments for the estimator:

| Argument | Values | Effect |
|---|---|---|
| `localization` | `eskf`, `slam`, `ground_truth` | `eskf`: the new filter. `slam`: the old odometry EKF. Both have the cone SLAM on top. |
| `lio` | `true`, `false` | run the lidar odometry |
| `lio_fuse` | `true`, `false` | feed the lidar odometry to the ESKF (`false`: record it only) |
| `lio_mode` | `split`, `fixed` | `split` uses only the directions that the scan measures; `fixed` uses one noise for all |
| `gnss_mode` | `off`, `single`, `rtk` | simulated GNSS receiver |
| `scenery` | `none`, `static`, `dynamic` | objects beyond the track: none, buildings and trees, or also people and cars that move |
| `slip`, `imu_tilt` | `true`, `false` | wheel slip, and body pitch and roll in the IMU |
| `detector_max_range` | metres | range of the SLAM's cone detector (use 40 with scenery) |
| `record` | a folder | record the estimator inputs and the truth as a ROS bag |
| `go_hold` | seconds | sim time the car stands still before it may drive, as a real car waits in AS Ready (the main runs use 5) |
| `gazebo_camera` | `default`, `iso` | `iso`: the Gazebo window follows the car from above and behind (top isometric view) |
| `rviz_view` | `default`, `iso` | `iso`: RViz uses the same kind of view (also in `carla.launch.py`) |

Why `go_hold` matters: the estimators learn the gyroscope bias while the car stands
still. Without a hold the Gazebo car drives off about 0.4 s after the stack starts, and
a quarter of a second of still samples gives the bias to only about 1e-4 rad/s; on an
empty lot that bias error turns into most of the heading drift.

To run a lap headless, recorded and scored, use the script on the run machine:

```bash
scripts/dev/run_sim.sh t1_static 600 track:=lidar_test_track localization:=eskf \
    scenery:=static detector_max_range:=40
```

The script writes three outputs:

- the evaluation: `$FALCON_RUNS_DIR/t1_static/localization.json` (errors after one lap);
- the bag: `$FALCON_DEV/bags/t1_static/` (for the replay);
- the log: `$FALCON_DEV/logs/t1_static.log`.

The run stops after one lap or after the timeout (600 s here).

## 5. Run one CARLA lap

CARLA runs as a separate server. The bridge connects to it and publishes the same
topics as Gazebo, so the stack does not change.

1. Start the server and wait about 20 s:
   ```bash
   scripts/dev/carla_server.sh start Low
   ```
2. Run a lap:
   ```bash
   scripts/dev/run_carla.sh t2_carla_static 1800 track:=lidar_test_track \
       scenery:=static localization:=eskf
   ```
3. Stop the server when you finish:
   ```bash
   scripts/dev/carla_server.sh stop
   ```

`Low` quality is enough for runs, because the CARLA lidar does not depend on the
graphics quality. Use `Epic` for screenshots. To save chase and overhead images during a
run, add `screenshot_dir:=/some/folder`.

The bridge builds the world at the start of each run. The first ticks of a new world
can take a minute. The bridge prints the wheelbase, the front and rear tracks and the
wheel radius of the car. The ESKF needs those values (`wheelbase`, `track_front`,
`track_rear` in `carla.launch.py`). A wrong track makes the filter learn a wrong wheel
scale in every corner.

Do not run Gazebo and CARLA at the same time with the scripts. They use the same
`ROS_DOMAIN_ID`, so each would see the other's topics.

### The ADS-DV car

`car:=microlino` (the default) is a stock CARLA car with a narrow rear track. The first
CARLA runs used it (`scripts/dev/lists/early/`, runs k and m). `car:=adsdv` is the ADS-DV, built from the EUFS ADS-DV
meshes to the dimensions of the ADS-DV specification. It has the ADS-DV mass and drive,
and it runs on the Falcon map: the same pad, with textured asphalt.

The ADS-DV is not in the CARLA shipping build. So run CARLA from the source tree in game
mode:

1. Build the car once (about 1 minute; see `sim/carla_vehicle/README.md`):
   ```bash
   sim/carla_vehicle/build_vehicle.sh
   ```
2. Start the server in game mode. The first start compiles shaders for some minutes:
   ```bash
   scripts/dev/carla_server.sh editor Low
   ```
3. Run a lap:
   ```bash
   scripts/dev/run_carla.sh t3_adsdv 2400 car:=adsdv track:=lidar_test_track scenery:=static
   ```

The ADS-DV's dynamics run in Project Chrono by default: double wishbones, TMsimple tyres
and the specification's motor map (see `sim/carla_vehicle/README.md`, "Chrono
dynamics"). It ticks at 6.25 ms, so the IMU comes at 160 Hz. The Falcon map has FS-AI
cones (blue, yellow, orange, big orange) at the sizes of the specification. The car stays
braked for the first `go_delay` (5 s) of sim time, like an FS-AI car staged in "AS Ready"
until the "Go", so the ESKF starts on a still car. `physics:=physx` gives the PhysX car
of the first ADS-DV runs (`scripts/dev/lists/carla_adsdv.txt`); the main runs are in
`scripts/dev/lists/carla_adsdv_chrono.txt`.

`controller:=mpc` drives with the model predictive controller (`falcon_planning/mpc.py`)
in place of pure pursuit, in Gazebo and in CARLA. It follows the planner's path with a
kinematic bicycle over 1.5 s, reads the forward speed from `/localization/odom`, and
publishes its predicted path on `/planning/mpc_prediction` (yellow in RViz). It sends
the speed allowed 0.4 s ahead (`speed_lead_sec`), because the car's speed loop brakes
later than the plan, and holds corners near full lock to 4.5 m/s^2
(`max_lateral_accel_tight`). `scripts/dev/lists/carla_adsdv_speed.txt` drives the lap
at rising targets: with `max_lateral_accel:=5.0` it stays clean up to
`target_speed:=12.0`, and at 6 m/s^2 it runs wide and touches cones. `max_accel` and
`max_decel` set the controller's limits (empty: its config file).

Those sweep laps took about 77 s because of a planner fault, not the car: the planner
refused left-right cone edges longer than 6 m, so on a straight with cones 5 m apart
(diagonal 6.1 m) its path shrank to 3-4.5 m at every cone pair, and the MPC, which plans
to slow to 1 m/s at the end of the seen path, held about 4 m/s on every straight. The
planner now crosses such an edge when it is the diagonal of one corridor cell
(`max_diagonal_m`, 7.5 m; `cell_diagonals:=false` brings the old rule back), and the
MPC plans its acceleration from the ADS-DV's drive (`mpc.accel_limit`: 195 N m at the
axle, 5 kW, 300 kg; `drive_limits:=false` for a constant `max_accel`), with 8 m/s^2 of
braking and the 30 m/s motor ceiling in `config/mpc.yaml` (sources there).
`end_speed:=-1` lets it plan to slow only to the full-lock corner speed (4.2 m/s) at the
end of the seen path. `scripts/dev/lists/carla_adsdv_profile.txt` (and `_repeat`)
compares the settings: 75.6 s a lap before, 52.9 s with all of it, no cone touched.

CARLA laps end on the timing line between the big orange cones (`lap_end:=line`, the
default in `carla.launch.py`): the first crossing starts the clock, and after the last
lap the evaluation waits until the car stands still. With `laps:=1` the planner also sends
the stop after the line, so the car brakes to a stop as at an event. The lap times are
in `localization.json` (`timing`), and `analysis/lap_profile.py` makes the table and
the speed-along-the-lap figure from the run folders. `analysis/planner_drive.py` drives
the planner offline around track CSVs to check a planner change, and
`analysis/steer_demand.py` measures from bags how much steering the tyres need against
lateral acceleration (the reason for the corner limits).

The bridge leaves the map's own weather unless `weather:=` names a CARLA preset
(`ClearNoon` is much brighter).

### What the stack gets from CARLA

Since 23 Nov 2026 the CARLA stack gets only what the car's own sensors and VCU give it.
Only the evaluation (`localization_eval`, `perception_check`) reads the ground truth.

| Input | From | As on the car |
|---|---|---|
| Cones and their colour | `cones:=perception` (default): YOLO on the ZED image, `cone_depth_localizer`, `cone_fuser` with the lidar cones, into `/falcon/fused_cones` | yes |
| Camera | the bridge renders the ZED2's left lens (1280 x 720, 110 deg, 15 Hz, on the sensor plate, 15 deg down) and a depth image with stereo error (`vcu.stereo_depth`: 3 % of the range at 10 m, NaN past 20 m); 60 ms latency | yes |
| Steering | through the organisers' VCU model (`vcu.SteeringActuator`: 50 ms delay, 40 deg/s, 0.9 deg backlash); the CAN angle is the angle after it | yes |
| Speed loop | runs on the reported wheel rpm, not on the true speed | yes |
| AS state | `/ros_can/state`: AS_READY for `go_delay` (5 s), then AS_DRIVING | yes |
| IMU, wheels, GNSS, lidar | CARLA's motion with the MTi-8, CAN and F9P models; ray-cast lidar with per-point time | simulated sensors |

`cones:=sim` brings back the bridge's true cones (`/cones`, coloured to 15 m, no camera);
`steer_actuator:=false` applies the steering request at once. Those are the settings of
the runs before 23 Nov 2026. YOLO needs `torch` and `ultralytics` in the run venv
(`requirements.txt` of `yolo_ros`). If pip cannot download them,
`scripts/dev/yolo_from_image.sh` copies them from the `falcon_autonomy` Docker image.
YOLO runs on the GPU when torch sees one
(`FALCON_YOLO_DEVICE` overrides it). The fuser moves the camera cones to the lidar
scan's time through the odometry before it matches them (`motion_compensation`): at
10 m/s the car moves 1 m between the two sensors' stamps, more than the 0.6 m match
distance. `ros2 run falcon_evaluation perception_check` prints the cone position error
of each stage and the share of right colours of the camera, the fused cones and the
cone map. In the run of 29 Nov 2026 it counted no cones, so use the offline check
instead. `analysis/cone_accuracy.py <bag>` gives the position error per range band, the
colour accuracy and the recall from the bag. It uses the true pose, so localisation
error does not enter.

`car:=` sets the world, the blueprint, the geometry for the estimators, the lidar mount,
the body box, the physics and the tick length together. For a replay of an ADS-DV bag, give the ADS-DV geometry:
`--track 1.2 --wheelbase 1.53 --sensor-x 0.423`.

### Which CARLA build

Each car needs a different CARLA server:

| Setup | Server mode | CARLA build |
|---|---|---|
| `car:=microlino` | `carla_server.sh start` (shipping build) | any CARLA 0.9.16 build. The public release works. |
| `car:=adsdv physics:=physx` | `carla_server.sh editor` (source tree in game mode) | a CARLA 0.9.16 source tree with Unreal Engine 4.26, and `Content/Falcon` from `sim/carla_vehicle/build_vehicle.sh` |
| `car:=adsdv` (Chrono, the default) | `carla_server.sh editor` | the same, built with Chrono 10.0.0 |

Public CARLA 0.9.16 builds Chrono 6.0.0 (`CHRONO_TAG` in `Util/BuildTools/Setup.sh`).
The ADS-DV Chrono model (`sim/carla_vehicle/chrono/adsdv/`) was made and tested only on
Chrono 10.0.0. Its behaviour on Chrono 6.0.0 is not known.

The CARLA server of the main runs (the run machine, recorded on 29 Nov 2026):

| Part | Version |
|---|---|
| CARLA | a source tree that another project keeps: a fork of CARLA 0.9.16 (content 0.9.16, `20250912_2171890`) that builds Chrono 10.0.0. It is not public. The CARLA runs of 22 and 23 Nov 2026 used its commit `577cef6ef`, and `Content/Falcon` was built on that commit on 22 Nov. |
| Unreal Engine | `CarlaUnreal/UnrealEngine`, branch `carla`, commit `a288ae07e` (to see it, your GitHub account must be linked to Epic Games) |
| Blender | 3.0.1 (the Ubuntu 22.04 package), for `build_vehicle.sh` |
| CARLA Python API | `carla` 0.9.16 for Python 3.10, from the wheel of the build |
| Run venv | scipy 1.15.3, matplotlib 3.10.8, rosbags 0.11.10, small_gicp 1.0.1, opencv-python 4.11.0.86; numpy 2.2.6 from the user site (`~/.local`), which the venv sees (`pip list` shows a stale 1.26.4 entry); torch 2.11.0+cu130, torchvision 0.26.0 and ultralytics 8.4.37 from the Docker image (`scripts/dev/yolo_from_image.sh`, 29 Nov 2026) |

When the CARLA tree changes, the editor binaries change too. Then make the car again
(`build_vehicle.sh`), and run `smoke_test.py` and `chrono_test.py`. Compare their
output with the tables in `sim/carla_vehicle/README.md` before you make new runs.
`Content/Falcon` is a build output: the CARLA tree's git ignores it, and this
repository does not keep it.

### Watch or record a run

The server modes above render off screen. To watch a run, open CARLA in a window and
start RViz with the stack. Both windows open on the run machine's screen (`DISPLAY`,
`:1` by default in `scripts/dev/env.sh`).

1. Start CARLA in a 1600x900 window:
   ```bash
   scripts/dev/carla_server.sh window Epic
   ```
2. Start the stack with RViz. `spectator:=chase` moves the CARLA view with the car
   (`top` looks down from 35 m). With `car:=adsdv`, RViz also shows the ADS-DV model
   from the Gazebo URDF:
   ```bash
   source scripts/dev/env.sh && falcon_ros_env
   ros2 launch falcon_bringup carla.launch.py car:=adsdv scenery:=dynamic \
       rviz:=true spectator:=chase
   ```
3. Stop the stack with Ctrl+C, then stop the server with `scripts/dev/carla_server.sh stop`.

To record a run as video, start the server with `window` (step 1), then use
`record_run.sh` in place of `run_carla.sh`. The script starts RViz, makes the CARLA view
follow the car, grabs only the CARLA window and the RViz window from the screen (20
frames per second), and puts both side by side:

```bash
scripts/dev/record_run.sh demo_adsdv 900 car:=adsdv scenery:=dynamic
ls ~/falcon_dev/videos/demo_adsdv      # carla.mp4  rviz.mp4  combined.mp4
```

These videos are in wall time, so they play slower than the car drove, and the speed
of the simulation also changes during a run (0.32 to 0.36 times real time in one Epic
lap). `scripts/dev/retime_video.py` makes a real-time copy frame by frame: the run's bag
gives wall time against sim time for every `/ground_truth/state` message, and each
output frame takes the grabbed frame nearest to it in sim time. It also draws the sim
clock and the lap clock (`--crossings` from `localization.json`, `timing`):

```bash
scripts/dev/retime_video.py ~/falcon_dev/videos/demo_adsdv/combined.mp4 \
    ~/falcon_dev/bags/demo_adsdv combined_realtime.mp4 --crossings 22.10,74.83
```

The runs are slower than real time: the ADS-DV with Chrono runs at about 0.45 times real
time (14 ms of wall time per 6.25 ms tick), mostly in Chrono's 0.5 ms steps; rendering
costs almost nothing. The stack runs on sim time, so the results do not change. The MPC
at 6 m/s halves the length of a lap, so a run takes about 3 minutes. If the server runs off screen (`editor`), the script saves the car's chase
camera instead (`chase.mp4`).

## 6. Replay a recording offline

`analysis/replay.py` reads a bag and runs several estimator setups on it. It also runs
the cone SLAM on top of each setup.

```bash
$FALCON_VENV/bin/python analysis/replay.py $FALCON_DEV/bags/t1_static
```

For a CARLA bag, give the geometry of the CARLA car:

```bash
$FALCON_VENV/bin/python analysis/replay.py $FALCON_DEV/bags/t2_carla_static \
    --track 1.192 --track-rear 0.722 --wheelbase 1.525 --sensor-x 1.25
```

The setups are in `CONFIGS` at the top of `replay.py`:

| Setup | What it is |
|---|---|
| `ekf6` | the old planar EKF (IMU and wheels) |
| `eskf_iw` | ESKF with IMU and wheels only |
| `eskf_lio_fixed` | ESKF with the lidar at one fixed noise and no test |
| `eskf_lio` | the proposed filter: lidar split by direction, with the χ² test |
| `eskf_lio_cal` | the proposed filter with the lidar information × 30 (the Gazebo calibration) |
| `eskf_lio_gnss`, `eskf_lio_gnss_pos` | the proposed filter with GNSS velocity, and also position |

Useful options:

- `--configs eskf_iw,eskf_lio` runs only these setups.
- `--set key=value` changes one setting in every ESKF setup. The key is any key of
  `DEFAULTS` in `engine.py` or `filter.py`. Example: `--set wheel_sigma_rel=0.02`.
- `--out <folder>` writes the results to another folder. Use it when you compare
  settings, so that one replay does not overwrite another.
- `--no-plots` skips the figures.

The replay writes to `<bag>/analysis/` by default:

- `metrics.json`: the metrics of every setup;
- `replay.npz`: the paths, so that `python3 analysis/plots.py <bag>` can redraw the figures;
- the figures as PDF.

To add a setup, add a line to `CONFIGS`. To compare two values of one setting, run the
replay twice with `--set` and `--out`, then compare the two `metrics.json` files.

## 7. Read the results

`localization.json` (closed loop) and `metrics.json` (replay) use these metrics:

| Metric | Meaning | Good value |
|---|---|---|
| RPE10 | **relative pose error** over 10 m driven: the position error that builds up over a 10 m stretch | Gazebo about 0.03 m, CARLA about 0.1 m |
| ATE | **absolute trajectory error**: RMS position error over the lap | small, but it grows with the lap length |
| drift | final position error as a percentage of the distance | below 1 % |
| vx RMS | error of the forward speed | below 0.01 m/s in Gazebo |
| NEES | **normalised estimation error squared**: the error divided by the filter's own uncertainty | about 2 for position (2 values); far above 2 means the filter claims too much accuracy |
| NIS | the same test for each measurement | its χ² interval |
| map p50, p95 | the 50th and 95th percentile of the SLAM pose error | p95 below about 0.1 m in Gazebo |

Check the NEES as well as the error. A filter with a small error and a NEES far above 2
still claims too much accuracy, and a map layer that weighs the odometry by its
covariance (iSAM2, for example) then trusts it too much.

The log of a run also shows how many measurements the χ² test rejected, for each sensor
(`/localization/estimator_status`). Many rejections of one sensor mean that its model or
its noise is wrong.

## 8. Change the filter

### Change a setting

Every setting has a default in `DEFAULTS` (`engine.py`) or in `DEFAULTS` (`filter.py`).
Each key has a comment that gives its unit and its job.

1. Replay with the new value: `--set key=value --out /tmp/try1`.
2. Compare `metrics.json` with the replay at the default.
3. If the new value is better on RPE10 and NEES, change the default in the file.
4. Run the unit tests (section 9).
5. Do a closed-loop run in Gazebo and in CARLA.

The settings that matter most:

| Setting | Effect |
|---|---|
| `wheel_sigma_rel`, `driven_wheel_sigma_rel` | trust in the free and the driven wheels (fraction of the speed) |
| `slip_sigma_per_accel` | more wheel noise when the car accelerates |
| `nhc_lateral_sigma` | how hard the "no side slip" rule holds |
| `lidar_keep_sigma` | a lidar direction is used only if the scan measures it better than this (m) |
| `lidar_info_scale` | factor on the lidar information |
| `vehicle_model_keeps_position` | wheels, NHC and ZUPT do not move the position (keep `True`) |
| `soft_reset_tau` | time constant (s) that smooths a correction of the published pose |

### Add a measurement

A measurement update has three parts. Use the GNSS velocity update as a model.

1. In `updates.py`, write the model: a function that returns the expected measurement
   `h` and its Jacobian `H` (the derivative of `h` with respect to the error state).
2. In `updates.py`, write the update: it calls the model, then the filter's update with
   the noise `R`, the χ² test and the consider rows (the states that the update may not
   move).
3. In `engine.py`, add the event type and call the update when that event comes.
4. In `test/test_eskf.py`, add a test that checks `H` against finite differences, and a
   test that the update brings a simulated error back.
5. In `eskf_node.py`, subscribe to the topic and push the event to the engine.
6. In `analysis/bagio.py` and `replay.py`, read the topic from the bag, so that the
   replay can use the new measurement.

## 9. Run the tests

The tests need no ROS and no simulator:

```bash
cd falcon_ws/src/falcon_localization
$FALCON_VENV/bin/python -m pytest test -q
```

`test_eskf.py` checks the Jacobians, the consistency (NEES) on simulated drives, the
wheel scale and the lidar split. Run it after every change to `eskf/`.

## 10. Batch runs

A run list has one run on each line: a name, a timeout in seconds and the launch
arguments. The main lists are in `scripts/dev/lists/`.

1. Run a list:
   ```bash
   scripts/dev/batch.sh gazebo scripts/dev/lists/gazebo_main.txt
   ```
   The eight Gazebo runs took 18 minutes on the current run machine. Start the CARLA
   server first for `batch.sh carla`.
2. Replay the bags:
   ```bash
   scripts/dev/replay_all.sh f1_none f2_static f3_dynamic
   ```
3. Plot one replay:
   ```bash
   python3 analysis/plots.py $FALCON_DEV/bags/f2_static
   ```

`scripts/dev/stop_all.sh` stops a batch and every stack node. It does not stop the
CARLA server.

Long runs over ssh must not end when the ssh session ends. Start them in `tmux`, or
with `nohup ... &`.

## 11. Problems and fixes

| Problem | Cause | Fix |
|---|---|---|
| Poses jump back in time, laps count twice | another machine on the same ROS domain | set another `ROS_DOMAIN_ID` |
| `pkill -f <name>` over ssh closes the ssh session | the ssh command line also contains `<name>` | write the pattern as `[n]ame`, or use the stop scripts |
| CARLA: "time-out of 180000ms" at the start | shaders of a new world at Epic quality | start the server at `Low`, or wait and run again |
| CARLA car does not finish a lap, wheel scale wanders | wrong track widths for the ESKF | use the front and rear tracks that the bridge prints |
| The lidar makes the odometry worse | lidar information too high for this scene | check the NIS of the lidar; set `lidar_info_scale` from a calibration |
| Every ESKF setup in a replay gives the same numbers | the bag holds no valid lidar odometry (`valid` false in `/localization/lidar_odometry`) | check the lidar odometry log; it now skips a sparse first scan and starts its map again after 10 failed scans |
| The CARLA window moves, then freezes, about twice a second | a big message published from Python as `bytes`: rclpy checks every byte (0.2 s for a 1.6 MB scan) | publish `array.array('B', data)`, as the bridge and the lidar odometry do; `profile_period:=800` logs where a tick spends its time |
| A car moves twice as fast as its speed and wheels say, or the sensors run at half rate | a CARLA fault at some tick lengths (0.005, 0.01, 0.02 s): one tick advances two frames | use `sim_dt` 0.00625; the bridge logs an error when more than 5 % of the ticks advance more than one frame |
| The ESKF rejects most wheel updates on a Chrono car | the tyres chatter at long Chrono steps (2 ms) | keep `chrono_substep` at 0.0005 with TMsimple (`sim/carla_vehicle/checks/speed_bench.py` measures it) |
| The FS cones are grey in CARLA | their shaders are still compiling after a content build | wait a minute, or run `sim/carla_vehicle/checks/cone_look.py` until they show their colours |
| The ESKF's map pose is offset by 0.1-0.2 m for a whole lap | the filter made a moving start (the wheels read a speed before the car drove), and its first metres were frozen into the cone map | keep `go_delay` (3 s) and the Chrono `BrakeShafts` brakes, which read 0 rpm on a braked car; the ESKF log says "moving start" when it happens |
| Many false cones on the track | the body pitches on its suspension, so ground returns rise above the 4 cm ground limit of the cone detector | set `ground_plane_fit: true` on `lidar_cone_detector` (`carla.launch.py` does) |
| Gazebo lidar returns few points | see the README, "Gazebo's lidar returns too few points" | |
