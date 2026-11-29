#!/bin/bash
# One CARLA run (start the server first: scripts/dev/carla_server.sh start).
# Usage: scripts/dev/run_carla.sh <run name> <timeout s> [carla.launch.py args ...]
# Outputs go to the same places as run_sim.sh.
name=$1; tmo=$2; shift 2
source "$(dirname "$0")/env.sh"
falcon_ros_env
rm -rf "$FALCON_DEV/bags/$name"
timeout --signal=INT --kill-after=20 "$tmo" ros2 launch falcon_bringup carla.launch.py \
  output_dir:="$FALCON_RUNS_DIR" run_name:="$name" exit_on_finish:=true \
  record:="$FALCON_DEV/bags/$name" \
  "$@" > "$FALCON_DEV/logs/$name.log" 2>&1
echo "run $name finished rc=$?"
