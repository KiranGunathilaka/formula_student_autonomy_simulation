#!/bin/bash
# Start or stop a CARLA server for the Falcon runs.
#
# Usage:
#   scripts/dev/carla_server.sh start [Low|Epic]          shipping build ($CARLA_DIST)
#   scripts/dev/carla_server.sh editor [Low|Epic] [map]   source tree in game mode: needed for
#                                                        content that is not packaged yet, such
#                                                        as the ADS-DV car (sim/carla_vehicle)
#   scripts/dev/carla_server.sh window [Low|Epic] [map]   as editor, but in a 1600x900 window on
#                                                        $DISPLAY, to watch a run (launch it with
#                                                        spectator:=chase so the view follows the car)
#   scripts/dev/carla_server.sh stop
#
# Low quality is enough for batch runs: the CARLA lidar ray-casts against the physics
# scene, so its points do not depend on the graphics quality.  Epic is for screenshots.
# Both modes listen on port 2000; the log is $FALCON_DEV/logs/carla_server.log.
source "$(dirname "$0")/env.sh"
log="$FALCON_DEV/logs/carla_server.log"
q=${2:-Low}
case "$1" in
  start)
    [ -x "$CARLA_DIST/CarlaUE4.sh" ] || { echo "no CARLA build at CARLA_DIST=$CARLA_DIST"; exit 1; }
    nohup "$CARLA_DIST/CarlaUE4.sh" -RenderOffScreen -prefernvidia -carla-rpc-port=2000 \
      -quality-level="$q" -nosound > "$log" 2>&1 < /dev/null &
    echo "started CARLA shipping build ($q), log $log"
    ;;
  editor)
    map=${3:-/Game/Falcon/Maps/FalconFSUK}
    nohup "$UE4_ROOT/Engine/Binaries/Linux/UE4Editor" "$CARLA_ROOT/Unreal/CarlaUE4/CarlaUE4.uproject" \
      "$map" -game -RenderOffScreen -prefernvidia -carla-rpc-port=2000 -quality-level="$q" \
      -nosound -unattended > "$log" 2>&1 < /dev/null &
    echo "started CARLA editor in game mode ($q, $map), log $log; the first start compiles shaders"
    ;;
  window)
    map=${3:-/Game/Falcon/Maps/FalconFSUK}
    nohup "$UE4_ROOT/Engine/Binaries/Linux/UE4Editor" "$CARLA_ROOT/Unreal/CarlaUE4/CarlaUE4.uproject" \
      "$map" -game -windowed -ResX=1600 -ResY=900 -prefernvidia -carla-rpc-port=2000 \
      -quality-level="$q" -nosound -unattended > "$log" 2>&1 < /dev/null &
    echo "started CARLA editor in a window on $DISPLAY ($q, $map), log $log"
    ;;
  stop)
    pkill -INT -f "CarlaUE4-Linux-Shipping"
    pkill -INT -f "UE4Editor .*CarlaUE4.uproject.* -game"
    sleep 5
    pkill -9 -f "CarlaUE4-Linux-Shipping"
    pkill -9 -f "UE4Editor .*CarlaUE4.uproject.* -game"
    echo stopped
    ;;
  *)
    echo "usage: $0 start [quality] | editor [quality] [map] | window [quality] [map] | stop"; exit 1 ;;
esac
