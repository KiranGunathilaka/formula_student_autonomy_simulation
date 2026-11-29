#!/bin/bash
# Run a list of runs one after the other.
# Usage: scripts/dev/batch.sh gazebo|carla <list file>
# Each line of the list: <run name> <timeout s> [launch args ...]; '#' starts a comment.
# Example lists are in scripts/dev/lists/.
sim=$1; list=$2
case "$sim" in
  gazebo) runner=run_sim.sh ;;
  carla)  runner=run_carla.sh ;;
  *) echo "usage: $0 gazebo|carla <list file>"; exit 1 ;;
esac
dir=$(dirname "$0")
while read -r name tmo args; do
  [ -z "$name" ] && continue
  case "$name" in \#*) continue;; esac
  echo "=== $name $(date +%T)"
  # shellcheck disable=SC2086
  "$dir/$runner" "$name" "$tmo" $args
done < "$list"
echo "=== batch done $(date +%T)"
