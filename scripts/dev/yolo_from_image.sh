#!/bin/bash
# Give the run venv the YOLO packages (torch, torchvision, ultralytics and the CUDA
# libraries) from the falcon_autonomy Docker image, with no download.  The image's
# /opt/falcon_venv has the same Python (3.10) as the host.  Use it when pip cannot
# fetch torch (about 3 GB), as on 29 Nov 2026.
#
# Usage: scripts/dev/yolo_from_image.sh [image]        (default falcon_autonomy:latest)
#
# It copies each package that Python on the host does not have yet, file by file from
# the package's RECORD. It also copies sympy and mpmath, because torch needs newer ones
# than Ubuntu's, and numpy 1.26: Humble's cv_bridge is built for numpy 1, and a numpy 2
# in ~/.local made yolo_node fail on its first image ("unknown is not a numpy array").
# The ROS nodes put the venv first on their path, so these copies win for them.
# Needs about 5 GB in the venv and 5 GB more while it runs.
set -e
source "$(dirname "$0")/env.sh"
image=${1:-falcon_autonomy:latest}
here=$(cd "$(dirname "$0")" && pwd)
sp=$("$FALCON_VENV/bin/python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')
work=$(mktemp -d "$FALCON_DEV/yolo_export.XXXX")
trap 'rm -rf "$work"' EXIT
"$FALCON_VENV/bin/python" -c '
import importlib.metadata as md, re
for d in md.distributions():
    print(re.sub(r"[-_.]+", "-", d.metadata["Name"]).lower(), d.version)' > "$work/host_dists.txt"
docker run --rm --user "$(id -u):$(id -g)" --entrypoint /opt/falcon_venv/bin/python \
  -v "$work:/out" -v "$here/export_image_pkgs.py:/export.py:ro" "$image" /export.py sympy mpmath numpy
tar -xf "$work/pkgs.tar" -C "$sp"
"$FALCON_VENV/bin/python" -c 'import torch, ultralytics
print("torch", torch.__version__, "cuda", torch.cuda.is_available(), "| ultralytics", ultralytics.__version__)'
