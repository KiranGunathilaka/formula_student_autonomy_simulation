# The ADS-DV in CARLA

These scripts build the IMechE ADS-DV as a CARLA vehicle, and a CARLA map for it. With
it, the CARLA runs use a car with the size, wheel positions, mass and drive of the
ADS-DV in place of a stock CARLA car.

| | Stock car (`car:=microlino`) | ADS-DV (`car:=adsdv`) |
|---|---|---|
| Blueprint | `vehicle.micro.microlino` | `vehicle.falcon.adsdv` |
| Wheelbase | 1.525 m | 1.530 m |
| Track, front / rear | 1.192 / 0.722 m | 1.200 / 1.200 m |
| Wheel radius | 0.25 m | 0.256 m |
| Mass | 513 kg | 300 kg |
| Drive | CARLA default | rear-wheel drive, open differential, 55.7 Nm motor to 5 kW, 3.5:1 belt |
| Map | generated pad (`world:=fsuk`) | Falcon map (`world:=falcon`): the same pad, textured asphalt and grass |
| Cones | CARLA construction cones | FS-AI cones: blue, yellow, orange and big orange, at the sizes of the specification |
| CARLA build | shipping build | source tree in game mode |

## What the build makes

The build adds files only under `Content/Falcon` of the CARLA source tree. It does not
change a CARLA asset.

```mermaid
flowchart LR
  A[EUFS ADS-DV meshes<br/>chassis + wheels] --> B[Blender<br/>build_fbx.py]
  S[stock Isetta skeleton<br/>export_skeleton.py] --> B
  B --> C[SK_ADSDV.fbx<br/>SM_sc_ADSDV.fbx]
  P[build_pad.py] --> D[SM_FalconPad.fbx]
  K[build_cones.py] --> E[SM_FSCone_*.fbx]
  C --> U[Unreal Editor<br/>ue_build.py]
  D --> U
  E --> U
  X[FalconFSUK.xodr] --> U
  U --> F[Content/Falcon:<br/>BP_ADSDV, factory,<br/>game mode, map, cones]
```
*Figure 1: the build. Blender makes the meshes. The headless Unreal Editor makes the CARLA assets from them.*

The parts:

- **SK_ADSDV**: the car mesh. Each wheel is bound to a wheel bone, and the body to the
  root bone. It uses the bones of CARLA's stock Isetta (the "Microlino"), moved to the
  ADS-DV wheel centres. CARLA's vehicle animation needs exactly these bones, so the car
  can use the Isetta's animation blueprint.
- **Phys_SK_ADSDV**: the physics bodies. The body is two boxes (the tub and the sensor
  top), and each wheel is a sphere with the tyre radius.
- **SM_sc_ADSDV**: a coarse copy of the car. The lidar of another car sees this mesh.
- **BP_ADSDV**: the vehicle blueprint, a copy of the Isetta's with the new mesh, wheels,
  mass (300 kg), drag, rear-wheel drive and open differential.
- **BP_FalconVehicleFactory** and **BP_FalconGameMode**: CARLA lists a vehicle only
  through an actor factory of the game mode. The Falcon game mode is CARLA's game mode
  plus a factory with the ADS-DV, so CARLA's own files stay as they are.
- **Props/Cones**: the FS-AI cones of the *FS-AI Dynamic Events Setup and Cones
  Specification* (Table 2): small blue, yellow and orange cones of 228 × 228 × 325 mm
  and the big orange cone of 285 × 285 × 505 mm, each a square base plate and a round
  body with its stripes (white, black on yellow, two white on the big cone).
  `build_cones.py` makes them in Blender; the colours are the FBX materials. The
  bridge spawns them by mesh path (`static.prop.mesh`) when the world is `falcon`.
  The first start after a build draws them grey until their shaders have compiled.
- **Maps/FalconFSUK**: the pad world. It is CARLA's empty OpenDRIVE map with a static
  pad (520 m × 400 m of asphalt, grass out to 1.2 km) and the Falcon game mode. The
  ADS-DV exists only in this map.

## Where the car comes from

The car mesh is the EUFS simulator's ADS-DV mesh (`eufs_racecar/meshes`, MIT licence).
Its outline matches the official CAD within 2 to 3 cm. The wheels are placed at the
wheelbase and track of the *FS-AI ADS-DV Specifications & Dimensions* (1530 mm and
1200 mm).

The official CAD (`FS-AI_ADS-DV_CAD`, IMechE copyright) must not be uploaded anywhere
public. So no mesh made from it goes into this repository. `step_to_meshes.py` turns the
STEP file into meshes on your own machine, for a later version of the car. It needs
OpenCascade's Python bindings (`pip install cadquery-ocp`).

## Build it

You need the CARLA source tree with Unreal Engine 4.26, Blender 3.x and python3. The
paths come from `scripts/dev/env.sh` (`CARLA_ROOT`, `UE4_ROOT`). For the Chrono
dynamics, the tree must be built with Chrono 10.0.0. Public CARLA 0.9.16 builds Chrono
6.0.0. See "Which CARLA build" in `docs/DEVELOPMENT.md` for the versions of the
main runs.

1. Stop any CARLA server that runs from the source tree.
2. Run the build:
   ```bash
   sim/carla_vehicle/build_vehicle.sh
   ```
   It takes about 1 minute. It prints the steps and ends with
   `built: vehicle.falcon.adsdv in /Game/Falcon/Maps/FalconFSUK`. The editor can crash
   when it closes, after the last step. That does no harm: the files are saved.
3. Start CARLA from the source tree in game mode, on the Falcon map:
   ```bash
   scripts/dev/carla_server.sh editor Low
   ```
   The first start compiles the shaders of the new materials and takes a few minutes.
4. Check the car:
   ```bash
   $FALCON_VENV/bin/python sim/carla_vehicle/smoke_test.py --out /tmp/adsdv
   ```
   It prints the wheelbase (1.530), the tracks (1.200) and the wheel radius (0.256),
   drives the car for 6 s and saves chase, side and front images.
5. Run the stack with the car:
   ```bash
   scripts/dev/run_carla.sh a1_adsdv 2400 car:=adsdv track:=lidar_test_track scenery:=static
   ```

Each build deletes `Content/Falcon` and makes it again. Do not keep your own files
there.

## The drive

The bridge sets the drive when it spawns the car (`bridge_node.py`, `_limit_steering`):

- steering limit 21°, as the AI may request;
- the motor curve: 55.7 Nm up to 857 rpm (where 55.7 Nm makes 5 kW), then 5 kW, 4000 rpm at most;
- final ratio 3.5 (the belt), one gear.

CARLA's PhysX drivetrain delivers only about 40 % of the engine torque at the wheels.
The stock cars show the same loss. So the bridge scales the motor curve by 2.5. The car
then accelerates within about 15 % of a simple model of the specification (300 kg, the
motor curve through the belt, no drag): a little faster at the start and slower near
top speed.

| Time from standstill, full throttle | 1 s | 3 s | 5 s | 8 s |
|---|---|---|---|---|
| Speed, spec model | 2.5 m/s | 7.5 m/s | 11 m/s | 15 m/s |
| Speed, CARLA with the scaled curve | 2.9 m/s | 8.7 m/s | 11.5 m/s | 13.6 m/s |

These numbers are for PhysX (`physics:=physx`).  By default the ADS-DV now runs in
Project Chrono, below.  Run PhysX at `sim_dt:=0.00625` too: at 0.005 s CARLA advances
two frames per tick (fault 1 below).

## Chrono dynamics (the default)

CARLA can hand a car's dynamics to Project Chrono (`vehicle.enable_chrono_physics`).
The bridge does this for the ADS-DV, with the model in `chrono/adsdv/`:

- double wishbones front and rear, rack and pinion steering (21° at the wheels);
- springs of 35 kN/m (about 3 Hz at the wheel) and dampers;
- brakes of 220 Nm (front) and 160 Nm (rear) per wheel that lock a wheel at
  standstill (`BrakeShafts`).  Chrono's `BrakeSimple` flips its torque with the sign
  of the wheel speed, so a braked car's wheels read 1-2 rpm at 0.5 ms steps, and the
  ESKF took the car on the grid for a rolling one;
- 300 kg, 45 % on the front axle;
- the specification's motor map (55.7 Nm to 857 rpm, then 5 kW to 4000 rpm), one 3.5:1
  gear, rear-wheel drive through an open differential;
- TMsimple tyres of radius 0.256 m and width 0.18 m, friction 1.3 (Chrono's simpler
  TMeasy; `ADSDV_TMeasyTire.json` has the same tyre in TMeasy).

No torque scaling is needed.  The files are adapted from the sedan templates in Project
Chrono's data (BSD-3-Clause, Copyright (c) 2014 projectchrono.org).

| Time from standstill, full throttle | 1 s | 3 s | 5 s |
|---|---|---|---|
| Speed, spec model | 2.5 m/s | 7.5 m/s | 11 m/s |
| Speed, CARLA with Chrono | 2.3 m/s | 7.0 m/s | 10.4 m/s |

Full brake from 10.4 m/s: 6.4 m/s² on average.  Full lock at 3.8 m/s: radius 4.13 m
(3.99 m with no tyre slip).  Run `chrono_test.py` to measure these again.  TMeasy
gives the same launch, 6.2 m/s² and 4.14 m.

Two faults of this CARLA build decide the settings:

1. At some tick lengths one `world.tick()` advances about two CARLA frames once the
   car moves: at 0.005 and 0.01 s, 1.8 to 1.9 frames per tick (`checks/chrono_distance.py`
   prints both).  Each frame has the asked length, so the clock and the car move two
   steps per tick, and a bridge that publishes once per tick runs its sensors at half
   rate.  0.02, 0.03 and 0.04 s showed it too; 0.004, 0.00625, 0.008, 0.0125, 0.025,
   0.034 and 0.05 s did not.  PhysX cars show it as well: the PhysX runs at 0.005 s had
   the IMU at 100 Hz, the wheels at 50 Hz and the lidar at 5 Hz.  A bare client that
   only ticks (`checks/tick_clock.py`) gets exact single frames, so the fault needs the
   moving car.  The ADS-DV therefore runs at 6.25 ms ticks (IMU at 160 Hz), and the
   bridge logs an error when more than 5 % of the ticks advance more than one frame.
2. The tyre and wheel equations are stiff.  With Chrono steps of 2 ms the wheel speeds
   jumped by about 0.5 m/s from one tick to the next, and the ESKF rejected most wheel
   updates.  The chatter grows as the car slows down.  `checks/speed_bench.py` measured
   it (wheel speed change per tick, RMS) and the time per tick, with the lidar on:

   | Chrono step | TMsimple at 0.75 / 1.6 / 2.3 / 3.8 m/s | TMeasy at 0.75 / 3.8 m/s | Wall time per 6.25 ms tick |
   |---|---|---|---|
   | 0.25 ms | 0.00 / - / - / 0.00 m/s | 0.00 / 0.00 m/s | 12.7 ms |
   | 0.5 ms | 0.09 / 0.06 / 0.04 / 0.00 m/s | 0.09 / 0.01 m/s | 7.3 ms |
   | 1 ms | 0.27 / - / - / 0.11-0.18 m/s | 0.27 / 0.14-0.27 m/s | 4.4 ms |
   | 2 ms | 0.52 / - / - / 0.45-0.74 m/s | 0.51 / 0.51-0.76 m/s | 2.9 ms |

   So the ADS-DV uses TMsimple at 0.5 ms (`chrono_tire`, `chrono_substep`): smooth at
   track speed, and inside the ESKF's wheel noise except in the first second of a
   launch.  With the whole stack a tick takes about 14 ms of wall time, so the
   simulation runs at about 0.45 times real time.  Rendering costs almost nothing: the
   numbers are the same with `no_rendering_mode`.

CARLA reports 0 for the wheel angles of a Chrono car, so the bridge sends the applied
steering angle on the CAN topic; Chrono's rack follows the input at once.  The wheel
speeds come from Chrono's spindle speeds, so they include the real tyre slip.  The
bridge turns a spindle speed into a rolling speed with the tyre's loaded radius,
0.2541 m (`chrono_rolling_radius`, measured on the free-rolling front wheels at 3 m/s),
and then reports it, as in Gazebo, as the rpm of a tyre 1 % larger than the stack's
nominal 0.2525 m (`rolling_radius_error`).  With the unloaded 0.256 m the two errors
cancelled, and the wheels gave the true speed to 0.3 %, which no real car does.

## Package it (not done yet)

The car runs only in the editor's game mode, because the shipping build in `Dist/` does
not hold the new assets. A CARLA package (`Util/BuildTools/Package.sh --packages=Falcon`)
can cook the Falcon map and the car for the shipping build. It runs the Unreal cook,
which takes a long time; ask the owner of the CARLA tree first.

## Files

| File | Runs in | Does |
|---|---|---|
| `build_vehicle.sh` | shell | runs every step below |
| `export_skeleton.py` | Unreal Editor | exports the Isetta skeletal mesh as FBX |
| `build_fbx.py` | Blender | builds `SK_ADSDV.fbx` and `SM_sc_ADSDV.fbx` |
| `build_pad.py` | Blender | builds `SM_FalconPad.fbx` |
| `ue_build.py` | Unreal Editor | makes the assets, the factory, the game mode and the map |
| `smoke_test.py` | python3 + CARLA | spawns, measures and drives the car |
| `chrono/adsdv/*.json` | CARLA server (Chrono) | the ADS-DV's Chrono model |
| `chrono_test.py` | python3 + CARLA | measures the car under Chrono (ride height, launch, brake, full lock, tick-length check); `--tire`, `--substep` |
| `build_cones.py` | Blender | builds the four FS-AI cone meshes with their colours |
| `checks/*.py` | python3 + CARLA | the checks behind the numbers in this README: tick clock, Chrono distance, substep and tyre speed and chatter, cone look and lidar hits |
| `step_to_meshes.py` | python3 + OCP | turns the official STEP file into meshes (local use only) |
