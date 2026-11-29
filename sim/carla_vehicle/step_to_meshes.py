#!/usr/bin/env python3
"""Turn the official ADS-DV STEP file into meshes for the CARLA vehicle.

The STEP file is IMechE copyright and may not be uploaded anywhere public, so this
script and its outputs stay out of git: the outputs go to a local folder only.

Usage:
    step_to_meshes.py <FS-AI_ADS-DV_CAD_2026.step> <out dir> [--tree] [--deflection MM]

--tree only prints the assembly tree with the size of each part.  Without it the script
writes, in metres, x forward, y left, z up, origin on the ground under the middle of the
wheelbase (the frame of base_footprint):
    body.obj          everything that does not turn with a wheel, one material per colour
    wheel_fl.obj ...  each wheel (rim, tyre, hub), around its own centre
    geometry.json     wheel centres, wheelbase, tracks, tyre radius and width, body box

Needs OpenCascade's Python bindings: pip install cadquery-ocp
"""
import argparse
import json
import math
import os
import sys

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Bnd import Bnd_Box
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

# Parts that turn with a wheel: the wheel model and its hub carrier.  Everything else is
# body.  Names are those of the 2026 STEP file.
WHEEL_PARTS = ('13X7_WHEEL_MINI', 'MINI_850_HUB')
SKIP_PARTS = ('Copyright Notice', 'Origin')


def name_of(label):
    attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return attr.Get().ToExtString()
    return ''


def colour_of(ctool, label, shape=None):
    c = Quantity_Color()
    for kind in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if ctool.GetColor(label, kind, c):
            return (c.Red(), c.Green(), c.Blue())
        if shape is not None and ctool.GetColor(shape, kind, c):
            return (c.Red(), c.Green(), c.Blue())
    return None


def read(path):
    doc = TDocStd_Document(TCollection_ExtendedString('ads-dv'))
    r = STEPCAFControl_Reader()
    r.SetNameMode(True)
    r.SetColorMode(True)
    if r.ReadFile(path) != IFSelect_RetDone:
        sys.exit(f'cannot read {path}')
    r.Transfer(doc)
    return doc


def leaves(doc):
    """Yield (path of names, located shape, colour) for every part instance."""
    stool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ctool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    roots = TDF_LabelSequence()
    stool.GetFreeShapes(roots)

    def walk(label, loc, path, colour):
        nm = name_of(label)
        path = path + (nm,)
        if any(s in nm for s in SKIP_PARTS):
            return
        shape = XCAFDoc_ShapeTool.GetShape_s(label)
        colour = colour_of(ctool, label, shape) or colour
        if XCAFDoc_ShapeTool.IsAssembly_s(label):
            comps = TDF_LabelSequence()
            XCAFDoc_ShapeTool.GetComponents_s(label, comps, False)
            for i in range(1, comps.Length() + 1):
                c = comps.Value(i)
                ref = TDF_Label()
                XCAFDoc_ShapeTool.GetReferredShape_s(c, ref)
                cl = XCAFDoc_ShapeTool.GetLocation_s(c)
                ccol = colour_of(ctool, c) or colour
                walk(ref, loc.Multiplied(cl), path, ccol)
        else:
            yield_list.append((path, shape.Moved(loc), colour))

    yield_list = []
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), (), None)
    return yield_list


def bbox(shape):
    b = Bnd_Box()
    BRepBndLib.Add_s(shape, b)
    return np.array(b.Get())   # xmin ymin zmin xmax ymax zmax


def tessellate(shape, defl_mm):
    BRepMesh_IncrementalMesh(shape, defl_mm, False, 0.35, True)
    verts, faces = [], []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            trsf = loc.Transformation()
            base = len(verts)
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(trsf)
                verts.append((p.X(), p.Y(), p.Z()))
            rev = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                faces.append((base + a - 1, base + c - 1, base + b - 1) if rev else
                             (base + a - 1, base + b - 1, base + c - 1))
        exp.Next()
    return np.array(verts, float).reshape(-1, 3), np.array(faces, int).reshape(-1, 3)


def print_tree(parts):
    for path, shape, colour in parts:
        b = bbox(shape)
        size = b[3:] - b[:3]
        ctr = 0.5 * (b[3:] + b[:3])
        col = '' if colour is None else ' rgb(%.2f %.2f %.2f)' % colour
        print('%-90s size %7.0f %7.0f %7.0f  centre %7.0f %7.0f %7.0f%s'
              % (' / '.join(path[1:])[-90:], *size, *ctr, col))


def write_obj(path, groups):
    """groups: list of (material name, rgb, verts (n,3) m, faces (k,3))."""
    mtl = os.path.splitext(path)[0] + '.mtl'
    with open(mtl, 'w') as f:
        for name, rgb, _, _ in groups:
            f.write(f'newmtl {name}\nKd {rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f}\n\n')
    with open(path, 'w') as f:
        f.write(f'mtllib {os.path.basename(mtl)}\n')
        off = 1
        for name, _, v, fc in groups:
            f.write(f'o {name}\nusemtl {name}\n')
            for p in v:
                f.write(f'v {p[0]:.5f} {p[1]:.5f} {p[2]:.5f}\n')
            for t in fc:
                f.write(f'f {t[0] + off} {t[1] + off} {t[2] + off}\n')
            off += len(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('step')
    ap.add_argument('out')
    ap.add_argument('--tree', action='store_true')
    ap.add_argument('--deflection', type=float, default=1.5, help='tessellation chord error, mm')
    a = ap.parse_args()

    parts = leaves(read(a.step))
    if a.tree:
        print_tree(parts)
        return

    # Sort the part instances into wheels and body.
    wheel_items, body_items = [], []
    for path, shape, colour in parts:
        (wheel_items if any(w in n for n in path for w in WHEEL_PARTS) else body_items).append((path, shape, colour))

    # Wheel centres: the wheel model instances (one per corner).
    rims = [(p, s) for p, s, _ in wheel_items if any('13X7_WHEEL_MINI' in n for n in p)]
    centres = np.array([0.5 * (bbox(s)[:3] + bbox(s)[3:]) for _, s in rims])
    if len(centres) < 4:
        sys.exit(f'expected 4 wheels, found {len(centres)}')
    # A wheel model may hold several solids (rim, tyre): cluster the centres per corner.
    corners = []
    for c in centres:
        for k in corners:
            if np.linalg.norm(k[0] / k[1] - c) < 150.0:
                k[0] += c
                k[1] += 1
                break
        else:
            corners.append([c.copy(), 1])
    corners = np.array([k[0] / k[1] for k in corners])
    if len(corners) != 4:
        sys.exit(f'expected 4 wheel corners, found {len(corners)}: {corners}')

    # Axes of the CAD frame: the wheelbase is the larger spread of the corner centres.
    spread = corners.max(0) - corners.min(0)
    up = int(np.argmin(spread))
    lon, lat = sorted([i for i in range(3) if i != up], key=lambda i: -spread[i])
    # Forward is the direction of the nose.
    nose = [s for p, s, _ in body_items if any('NOSE' in n.upper() for n in p)]
    mid = 0.5 * (corners.max(0) + corners.min(0))
    nose_c = 0.5 * (bbox(nose[0])[:3] + bbox(nose[0])[3:]) if nose else mid + 1
    fwd = 1.0 if nose_c[lon] > mid[lon] else -1.0
    # Up: the body sits above the wheel centres on average.
    zs = np.concatenate([[bbox(s)[up], bbox(s)[up + 3]] for _, s, _ in body_items])
    upsign = 1.0 if np.median(zs) > mid[up] else -1.0
    R = np.zeros((3, 3))
    R[0, lon] = fwd
    R[2, up] = upsign
    R[1] = np.cross(R[2], R[0])                       # y = z x x (left)

    def to_car(v_mm):
        return (np.asarray(v_mm) - mid) @ R.T / 1000.0

    wc = to_car(corners)
    # Tyre radius and width from the wheel solids around each corner.
    radius, width = [], []
    for c in corners:
        bs = [bbox(s) for p, s, _ in wheel_items if np.linalg.norm(0.5 * (bbox(s)[:3] + bbox(s)[3:]) - c) < 400]
        lo = np.min([b[:3] for b in bs], 0)
        hi = np.max([b[3:] for b in bs], 0)
        size = np.abs(R @ (hi - lo))
        radius.append(0.5 * size[2] / 1000.0)
        width.append(size[1] / 1000.0)
    ground = float(np.mean(wc[:, 2]) - np.mean(radius))

    def name_corner(p):
        return ('f' if p[0] > 0 else 'r') + ('l' if p[1] > 0 else 'r')

    order = {name_corner(p): i for i, p in enumerate(wc)}
    if sorted(order) != ['fl', 'fr', 'rl', 'rr']:
        sys.exit(f'could not name the wheel corners: {wc}')

    os.makedirs(a.out, exist_ok=True)
    palette = {}

    def material(colour, path):
        if colour is None:
            colour = (0.3, 0.3, 0.3)
        key = tuple(round(x, 2) for x in colour)
        if key not in palette:
            palette[key] = f'mat{len(palette):02d}'
        return palette[key], key

    shift = np.array([0.0, 0.0, -ground])            # put the ground at z = 0

    # Body: one group per colour.
    body = {}
    for path, shape, colour in body_items:
        v, f = tessellate(shape, a.deflection)
        if not len(f):
            continue
        name, rgb = material(colour, path)
        v = to_car(v) + shift
        g = body.setdefault(name, [rgb, [], [], 0])
        g[1].append(v)
        g[2].append(f + g[3])
        g[3] += len(v)
    groups = [(n, g[0], np.vstack(g[1]), np.vstack(g[2])) for n, g in body.items()]
    write_obj(os.path.join(a.out, 'body.obj'), groups)
    ntri = sum(len(g[3]) for g in groups)

    # Wheels: each around its own centre.
    for cname, i in order.items():
        c = corners[i]
        wg = {}
        for path, shape, colour in wheel_items:
            b = bbox(shape)
            if np.linalg.norm(0.5 * (b[:3] + b[3:]) - c) > 400:
                continue
            v, f = tessellate(shape, a.deflection)
            if not len(f):
                continue
            name, rgb = material(colour, path)
            v = to_car(v) - wc[i]
            g = wg.setdefault(name, [rgb, [], [], 0])
            g[1].append(v)
            g[2].append(f + g[3])
            g[3] += len(v)
        groups = [(n, g[0], np.vstack(g[1]), np.vstack(g[2])) for n, g in wg.items()]
        write_obj(os.path.join(a.out, f'wheel_{cname}.obj'), groups)
        ntri += sum(len(g[3]) for g in groups)

    # Body box (base_footprint frame) from the body parts.
    allb = np.array([bbox(s) for _, s, _ in body_items])
    lo = to_car(allb[:, :3].min(0))
    hi = to_car(allb[:, 3:].max(0))
    box = np.vstack([np.minimum(lo, hi), np.maximum(lo, hi)]) + shift
    centres_m = {k: (wc[i] + shift).round(4).tolist() for k, i in order.items()}
    geo = {
        'wheel_centres': centres_m,
        'wheelbase': float(0.5 * (wc[order['fl']][0] + wc[order['fr']][0]) - 0.5 * (wc[order['rl']][0] + wc[order['rr']][0])),
        'track_front': float(abs(wc[order['fl']][1] - wc[order['fr']][1])),
        'track_rear': float(abs(wc[order['rl']][1] - wc[order['rr']][1])),
        'tyre_radius': float(np.mean(radius)),
        'tyre_width': float(np.mean(width)),
        'body_box_min': box[0].round(4).tolist(),
        'body_box_max': box[1].round(4).tolist(),
        'materials': {v: list(k) for k, v in palette.items()},
        'triangles': int(ntri),
        'cad_axes': {'forward': int(lon), 'up': int(up)},
    }
    with open(os.path.join(a.out, 'geometry.json'), 'w') as f:
        json.dump(geo, f, indent=2)
    print(json.dumps({k: geo[k] for k in ('wheelbase', 'track_front', 'track_rear', 'tyre_radius',
                                          'tyre_width', 'body_box_min', 'body_box_max', 'triangles')}, indent=1))


if __name__ == '__main__':
    main()
