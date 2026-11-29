"""Blender script: the FS-AI cones as FBX meshes for CARLA.

    blender -b --factory-startup -P build_cones.py -- --out <dir>

The sizes are those of the FS-AI Dynamic Events Setup and Cones Specification (Table 2,
WEMAS cones):

  small cone (blue, yellow, orange)  228 x 228 mm base, 325 mm high, one stripe
  big orange cone                    285 x 285 mm base, 505 mm high, two stripes

Writes SM_FSCone_Blue, _Yellow, _Orange and _BigOrange (.fbx).  Each is a square base
plate and a round cone body on it, with two materials: the body colour (slot 0: the
plate and the body) and the stripe colour (slot 1: the stripe bands).  The colours
are the materials' base colours, which the Unreal FBX import turns into its own
materials.  The origin is at the centre of the base on the ground.
"""
import argparse
import math
import os
import sys

import bmesh
import bpy

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--sides', type=int, default=32)
a = ap.parse_args(argv)
os.makedirs(a.out, exist_ok=True)

# shape: (base side, plate height, body radius at the plate, top radius, height,
#         stripe bands as (z from, z to)), metres.  The stripe heights follow the
#         pictures in the specification.
SHAPES = {
    'small': (0.228, 0.030, 0.095, 0.020, 0.325, [(0.130, 0.200)]),
    'big': (0.285, 0.035, 0.120, 0.025, 0.505, [(0.165, 0.235), (0.290, 0.360)]),
}
# Linear RGB of the colours in the specification's pictures.
COLOURS = {'Blue': (0.0, 0.07, 0.55), 'Yellow': (1.0, 0.62, 0.0), 'Orange': (0.95, 0.05, 0.0),
           'White': (0.75, 0.75, 0.75), 'Black': (0.015, 0.015, 0.015)}
CONES = {  # mesh: (shape, body colour, stripe colour)
    'SM_FSCone_Blue': ('small', 'Blue', 'White'),
    'SM_FSCone_Yellow': ('small', 'Yellow', 'Black'),
    'SM_FSCone_Orange': ('small', 'Orange', 'White'),
    'SM_FSCone_BigOrange': ('big', 'Orange', 'White'),
}


def material(colour):
    m = bpy.data.materials.get('M_FSCone_' + colour) or bpy.data.materials.new('M_FSCone_' + colour)
    rgb = COLOURS[colour]
    m.diffuse_color = (*rgb, 1.0)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = (*rgb, 1.0)
    bsdf.inputs['Roughness'].default_value = 0.55
    return m


def build(name, body, stripe, side, plate_h, r0, r1, height, stripes):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    me = bpy.data.meshes.new(name)
    ob = bpy.data.objects.new(name, me)
    bpy.context.collection.objects.link(ob)
    me.materials.append(material(body))
    me.materials.append(material(stripe))
    bm = bmesh.new()

    # Base plate: a box with the full base side.
    h = side / 2.0
    bot = [bm.verts.new((x, y, 0.0)) for x, y in ((-h, -h), (h, -h), (h, h), (-h, h))]
    top = [bm.verts.new((x, y, plate_h)) for x, y in ((-h, -h), (h, -h), (h, h), (-h, h))]
    bm.faces.new(list(reversed(bot)))
    for i in range(4):
        j = (i + 1) % 4
        bm.faces.new((bot[i], bot[j], top[j], top[i]))
    # Top of the plate: the area between the square and the foot of the cone body.
    # Each ring segment fans to the plate corner of its quarter (corners at 45, 135,
    # 225 and 315 deg); at the ring points on the quarter borders (0, 90, 180, 270 deg)
    # one triangle joins the ring to the two corners of that plate edge.
    n = a.sides                                         # a multiple of 4
    ring0 = [bm.verts.new((r0 * math.cos(2 * math.pi * k / n), r0 * math.sin(2 * math.pi * k / n), plate_h))
             for k in range(n)]
    corner_of_quarter = [top[2], top[3], top[0], top[1]]   # (h,h), (-h,h), (-h,-h), (h,-h)
    for k in range(n):
        quarter = (4 * k) // n                          # segment k..k+1 lies in this quarter
        bm.faces.new((ring0[k], ring0[(k + 1) % n], corner_of_quarter[quarter]))
    for q in range(4):
        kb = q * n // 4                                 # ring point on the border before quarter q
        bm.faces.new((corner_of_quarter[q - 1], ring0[kb], corner_of_quarter[q]))

    # Cone body: rings at the band edges, so each band is its own set of faces.
    zs = sorted({plate_h, height} | {z for s in stripes for z in s})
    rings = [ring0]
    for z in zs[1:]:
        r = r0 + (r1 - r0) * (z - plate_h) / (height - plate_h)
        rings.append([bm.verts.new((r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z))
                      for k in range(n)])
    for i in range(len(rings) - 1):
        zm = 0.5 * (zs[i] + zs[i + 1])
        mat = 1 if any(lo <= zm <= hi for lo, hi in stripes) else 0
        for k in range(n):
            f = bm.faces.new((rings[i][k], rings[i][(k + 1) % n], rings[i + 1][(k + 1) % n], rings[i + 1][k]))
            f.material_index = mat
    cap = bm.faces.new(rings[-1])
    cap.material_index = 0
    bm.normal_update()
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(me)
    bm.free()

    # Centimetres in the file, as for the car and the pad (build_fbx.bake_cm).
    bpy.context.scene.unit_settings.scale_length = 0.01
    ob.scale = (100.0, 100.0, 100.0)
    bpy.ops.object.select_all(action='DESELECT')
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bpy.ops.export_scene.fbx(filepath=os.path.join(a.out, name + '.fbx'), use_selection=True,
                             object_types={'MESH'}, apply_scale_options='FBX_SCALE_ALL',
                             mesh_smooth_type='FACE')
    dims = [round(d / 100.0, 3) for d in ob.dimensions]
    print('CONE', name, 'size (m)', dims, 'faces', len(me.polygons))


for name, (shape, body, stripe) in CONES.items():
    build(name, body, stripe, *SHAPES[shape])
