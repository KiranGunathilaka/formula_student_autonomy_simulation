#!/bin/bash
# One headless Gazebo run, recorded and scored.
# Usage: scripts/dev/run_sim.sh <run name> <timeout s> [sim.launch.py args ...]
#   report:  $FALCON_RUNS_DIR/<run name>/   (localization.json, coverage)
#   bag:     $FALCON_DEV/bags/<run name>/  (for analysis/replay.py)
#   log:     $FALCON_DEV/logs/<run name>.log
name=$1; tmo=$2; shift 2
source "$(dirname "$0")/env.sh"
falcon_ros_env
rm -rf "$FALCON_DEV/bags/$name"
timeout --signal=INT --kill-after=20 "$tmo" ros2 launch falcon_bringup sim.launch.py \
  coverage_output_dir:="$FALCON_RUNS_DIR" coverage_run_name:="$name" gazebo_gui:=false rviz:=false \
  record:="$FALCON_DEV/bags/$name" coverage_laps:=1 coverage_exit_on_finish:=true \
  "$@" > "$FALCON_DEV/logs/$name.log" 2>&1
rc=$?
pkill -INT -x gzserver; sleep 3; pkill -9 -x gzserver
echo "run $name finished rc=$rc"
