#!/bin/bash
# Build the workspace on the run machine (native ROS 2 Humble, no Docker).
# Usage: scripts/dev/build.sh [--clean] [colcon args, e.g. --packages-select falcon_localization]
source "$(dirname "$0")/env.sh"
source /opt/ros/humble/setup.bash
export EUFS_MASTER=$FALCON_SRC/falcon_ws
cd "$EUFS_MASTER" || exit 1
if [ "$1" = "--clean" ]; then rm -rf build install log; shift; fi
colcon build --merge-install --symlink-install --packages-skip yolo_ros yolo_bringup yolo_msgs \
  --event-handlers console_cohesion- "$@" --cmake-args -DBUILD_TESTING=OFF
