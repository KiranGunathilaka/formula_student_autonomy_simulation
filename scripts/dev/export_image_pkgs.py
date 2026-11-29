"""Runs inside the falcon_autonomy image (scripts/dev/yolo_from_image.sh).

Writes /out/pkgs.tar: the distributions of /opt/falcon_venv that the host lacks (by
name, from /out/host_dists.txt), plus the ones named on the command line. The files
come from each distribution's RECORD, relative to site-packages. Scripts outside
site-packages are left out.
"""
import importlib.metadata as md
import os
import re
import sys
import tarfile

SP = '/opt/falcon_venv/lib/python3.10/site-packages'


def norm(name):
    return re.sub(r'[-_.]+', '-', name).lower()


host = dict(line.split() for line in open('/out/host_dists.txt') if line.strip())
also = {norm(n) for n in sys.argv[1:]}
with tarfile.open('/out/pkgs.tar', 'w') as tar:
    for dist in sorted(md.distributions(path=[SP]), key=lambda d: norm(d.metadata['Name'])):
        name = norm(dist.metadata['Name'])
        if name in host and name not in also:
            continue
        size = 0
        for f in dist.files or []:
            path = os.path.normpath(os.path.join(SP, str(f)))
            if path.startswith(SP + '/') and os.path.isfile(path):
                tar.add(path, arcname=os.path.relpath(path, SP), recursive=False)
                size += os.path.getsize(path)
        print(f'copy {name} {dist.version} ({size / 1e6:.0f} MB)')
