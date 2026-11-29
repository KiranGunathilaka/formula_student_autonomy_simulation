#!/bin/bash
# Replay recorded runs through every estimator setup (analysis/replay.py), at low
# priority so that it can share the machine with a sim.
# Usage: scripts/dev/replay_all.sh <run name> [...]   (bags in $FALCON_DEV/bags)
# Runs named *tilt* replay with --planar-lidar (the Gazebo lidar does not tilt), and
# runs named *_carla* with the geometry of the CARLA Microlino (set CARLA_GEOMETRY to change
# it), and runs named *_adsdv* with the geometry of the CARLA ADS-DV (ADSDV_GEOMETRY).
source "$(dirname "$0")/env.sh"
cd "$FALCON_SRC" || exit 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
CARLA_GEOMETRY=${CARLA_GEOMETRY:---track 1.192 --track-rear 0.722 --wheelbase 1.525 --sensor-x 1.25}
ADSDV_GEOMETRY=${ADSDV_GEOMETRY:---track 1.2 --track-rear 1.2 --wheelbase 1.53 --sensor-x 0.423}
for b in "$@"; do
  extra=""
  case "$b" in *tilt*) extra="--planar-lidar";; *_carla*) extra="$CARLA_GEOMETRY";; *_adsdv*) extra="$ADSDV_GEOMETRY";; esac
  echo "=== $b $(date +%T)"
  # shellcheck disable=SC2086
  nice -n 15 "$FALCON_VENV/bin/python" analysis/replay.py "$FALCON_DEV/bags/$b" $extra 2>&1 | grep -v -i warn
done
echo "=== replay done $(date +%T)"
