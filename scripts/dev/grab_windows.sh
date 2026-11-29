#!/bin/bash
# Save screenshots of chosen windows on $DISPLAY at intervals (for figures).
#
# Usage: scripts/dev/grab_windows.sh <out dir> <first after s> <period s> <count> <name=title regex> ...
#   scripts/dev/grab_windows.sh shots/gazebo 40 10 6 gazebo='Gazebo' rviz='[^"]*- RViz'
#
# Waits <first after s>, then every <period s> saves <out dir>/<name>_<k>.png for each
# window whose title matches its regex (xwininfo prints titles in quotes), <count> times.
# Only those windows are saved, not the rest of the screen.  Start the run first, with
# its windows on screen (sim.launch.py gazebo_gui:=true rviz:=true, or a CARLA server in
# window mode with carla.launch.py rviz:=true spectator:=chase).
source "$(dirname "$0")/env.sh"
out=$1; first=$2; period=$3; count=$4; shift 4
mkdir -p "$out"
find_window() {
  xwininfo -root -tree 2>/dev/null | grep -E "\"$1\"" | head -1 | awk '{print $1}'
}
sleep "$first"
for k in $(seq 1 "$count"); do
  for spec in "$@"; do
    name=${spec%%=*}; regex=${spec#*=}
    id=$(find_window "$regex")
    if [ -n "$id" ]; then
      import -window "$id" "$out/${name}_$k.png" && echo "saved $out/${name}_$k.png"
    else
      echo "no window matches '$regex'"
    fi
  done
  [ "$k" -lt "$count" ] && sleep "$period"
done
