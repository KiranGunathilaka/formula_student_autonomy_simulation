#!/bin/bash
# Build the ADS-DV car and the Falcon pad map into a CARLA source tree (UE 4.26).
#
# Usage: sim/carla_vehicle/build_vehicle.sh [build dir]
#
# Steps:
#   1. export the stock Isetta skeleton from CARLA (export_skeleton.py)
#   2. Blender: car mesh + lidar proxy (build_fbx.py), pad ground (build_pad.py), FS-AI
#      cones (build_cones.py)
#   3. the pad's OpenDRIVE file (falcon_carla_bridge.fsuk_world.pad_xodr)
#   4. remove $CARLA_ROOT/Unreal/CarlaUE4/Content/Falcon and rebuild it (ue_build.py)
#
# Only Content/Falcon changes in the CARLA tree.  The car mesh comes from the EUFS
# simulator's ADS-DV meshes (MIT licence), set to the ADS-DV spec dimensions; see README.md.
# Needs: blender (3.x), the Unreal Editor, python3.  Paths come from scripts/dev/env.sh.
set -e
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
source "$repo/scripts/dev/env.sh"
build=${1:-$FALCON_DEV/vehicle/build}
mkdir -p "$build"
meshes=$repo/falcon_ws/src/eufs_sim/eufs_racecar/meshes
editor="$UE4_ROOT/Engine/Binaries/Linux/UE4Editor-Cmd"
project="$CARLA_ROOT/Unreal/CarlaUE4/CarlaUE4.uproject"
ue() {  # run a Python script in the headless editor
  FALCON_VEHICLE_BUILD="$build" "$editor" "$project" -run=pythonscript -script="$1" \
    -unattended -nullrhi -nosplash -nopause -SCCProvider=None > "$build/$(basename "$1" .py).log" 2>&1
}

echo "1/4 export the Isetta skeleton"
[ -f "$build/isetta.fbx" ] || ue "$here/export_skeleton.py"
[ -f "$build/isetta.fbx" ] || { echo "export failed, see $build/export_skeleton.log"; exit 1; }

echo "2/4 Blender: car, pad and cones"
blender -b --factory-startup -P "$here/build_fbx.py" -- --skeleton "$build/isetta.fbx" \
  --chassis "$meshes/ads_dv_chassis.dae" --wheel-left "$meshes/ads_wheel_left.dae" \
  --wheel-right "$meshes/ads_wheel_right.dae" --out "$build" > "$build/blender_car.log" 2>&1
blender -b --factory-startup -P "$here/build_pad.py" -- --out "$build" > "$build/blender_pad.log" 2>&1
blender -b --factory-startup -P "$here/build_cones.py" -- --out "$build" > "$build/blender_cones.log" 2>&1
grep BUILD "$build/blender_car.log" | cut -c1-200
grep CONE "$build/blender_cones.log"

echo "3/4 OpenDRIVE"
PYTHONPATH="$repo/falcon_ws/src/falcon_carla_bridge" python3 -c "
from falcon_carla_bridge import fsuk_world
open('$build/FalconFSUK.xodr', 'w').write(fsuk_world.pad_xodr(520.0, 12, 8))"

echo "4/4 Unreal: rebuild Content/Falcon"
rm -rf "$CARLA_ROOT/Unreal/CarlaUE4/Content/Falcon"
ue "$here/ue_build.py" || true
cat "$build/ue_build_report.txt"
tail -1 "$build/ue_build_report.txt" | grep -q '^done' || { echo "Unreal step failed, see $build/ue_build.log"; exit 1; }
echo "built: vehicle.falcon.adsdv in /Game/Falcon/Maps/FalconFSUK"
