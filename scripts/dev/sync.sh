#!/bin/bash
# Copy this working tree to the run machine (no git history, no build output), and
# optionally build it there.
#
# Usage: scripts/dev/sync.sh user@host [--build [colcon args]]
#   FALCON_DEV on the run machine defaults to ~/falcon_dev.
set -e
host=$1; shift || { echo "usage: $0 user@host [--build [colcon args]]"; exit 1; }
here=$(cd "$(dirname "$0")/../.." && pwd)
dest=${FALCON_REMOTE_DEV:-falcon_dev}
rsync -az --exclude '.git/' --exclude 'build/' --exclude 'install/' --exclude 'log/' \
  --exclude '__pycache__/' --exclude 'docs/videos/' --exclude 'runs/' \
  "$here/" "$host:$dest/falcon_autonomy/"
echo "synced to $host:$dest/falcon_autonomy"
if [ "$1" = "--build" ]; then
  shift
  ssh "$host" "bash -lc '\$HOME/$dest/falcon_autonomy/scripts/dev/build.sh $*'"
fi
