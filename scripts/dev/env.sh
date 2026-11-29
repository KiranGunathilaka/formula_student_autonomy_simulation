#!/bin/bash
# Paths and settings shared by the scripts in scripts/dev.  Source it, or let the
# scripts source it.  Set any of these in your shell first to override them.
#
#   FALCON_DEV      run folder: bags/, runs/, logs/, venv/      (default ~/falcon_dev)
#   FALCON_SRC      this repository on the run machine           (default $FALCON_DEV/falcon_autonomy)
#   FALCON_VENV     Python venv with small_gicp, rosbags, carla  (default $FALCON_DEV/venv)
#   CARLA_ROOT      CARLA source tree (editor mode)              (default ~/carla-server)
#   CARLA_DIST      CARLA shipping build (LinuxNoEditor folder)  (default: the first one in $CARLA_ROOT/Dist)
#   UE4_ROOT        Unreal Engine 4.26 (editor mode)             (default ~/UnrealEngine_4.26)
#   ROS_DOMAIN_ID   keep runs off other ROS machines             (default 57)

export FALCON_DEV=${FALCON_DEV:-$HOME/falcon_dev}
export FALCON_SRC=${FALCON_SRC:-$FALCON_DEV/falcon_autonomy}
export FALCON_VENV=${FALCON_VENV:-$FALCON_DEV/venv}
export FALCON_RUNS_DIR=${FALCON_RUNS_DIR:-$FALCON_DEV/runs}
export CARLA_ROOT=${CARLA_ROOT:-$HOME/carla-server}
if [ -z "$CARLA_DIST" ]; then
  CARLA_DIST=$(ls -d "$CARLA_ROOT"/Dist/*/LinuxNoEditor 2>/dev/null | head -1)
fi
export CARLA_DIST
export UE4_ROOT=${UE4_ROOT:-$HOME/UnrealEngine_4.26}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-57}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}

# Headless runs over ssh still need an X display for the GPU lidar and CARLA.
export DISPLAY=${DISPLAY:-:1}
if [ -z "$XAUTHORITY" ] && [ -f "/run/user/$(id -u)/gdm/Xauthority" ]; then
  export XAUTHORITY=/run/user/$(id -u)/gdm/Xauthority
fi
# Laptops with hybrid graphics: render on the NVIDIA GPU.
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia

mkdir -p "$FALCON_DEV/logs" "$FALCON_DEV/bags" "$FALCON_RUNS_DIR"

falcon_ros_env() {
  source /opt/ros/humble/setup.bash
  source "$FALCON_SRC/falcon_ws/install/setup.bash"
  export EUFS_MASTER=$FALCON_SRC/falcon_ws
  export PYTHONPATH=$FALCON_VENV/lib/python3.10/site-packages:$PYTHONPATH
}
