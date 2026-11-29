#!/bin/bash
# Stop every batch, launch, Gazebo and stack node started by these scripts.  It does
# not stop the CARLA server (scripts/dev/carla_server.sh stop does).
source "$(dirname "$0")/env.sh"
pkill -TERM -f "scripts/dev/batch.sh"     # a batch loop ignores SIGINT
pkill -INT -f "scripts/dev/run_sim.sh"
pkill -INT -f "scripts/dev/run_carla.sh"
pkill -INT -f "launch falcon_bringup sim.launch.py"
pkill -INT -f "launch falcon_bringup carla.launch.py"
sleep 6
pkill -9 -x gzserver
pkill -9 -x gzclient
pkill -9 -f "$FALCON_SRC/falcon_ws/install"
sleep 1
pgrep -fa "gzserver|falcon_ws/install" | head -5
echo stopped
