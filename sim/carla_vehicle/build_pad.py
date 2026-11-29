"""Blender script: the ground of the Falcon CARLA map (FBX).

    blender -b --factory-startup -P build_pad.py -- --out <dir> [--length 520 --width 400 --outer 1200]

Writes SM_FalconPad.fbx: an asphalt pad of length x width metres centred on the origin
(the area of the pad's OpenDRIVE road, fsuk_world.pad_xodr) and grass around it out to
--outer metres from the centre.  Both are flat at z = 0, in 20 m tiles, with UVs of one
unit per 4 m so that the tiling textures keep their real scale.  Material slots:
M_Pad (asphalt) and M_Grass.
"""
import argparse
import os
import sys

import bmesh
import bpy

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--length', type=float, default=520.0)
ap.add_argument('--width', type=float, default=400.0)
ap.add_argument('--outer', type=float, default=1200.0)
ap.add_argument('--tile', type=float, default=20.0)
ap.add_argument('--uv_m', type=float, default=4.0)
a = ap.parse_args(argv)
os.makedirs(a.out, exist_ok=True)

bpy.ops.wm.read_factory_settings(use_empty=True)
me = bpy.data.meshes.new('SM_FalconPad')
ob = bpy.data.objects.new('SM_FalconPad', me)
bpy.context.collection.objects.link(ob)
for name in ('M_Pad', 'M_Grass'):
    me.materials.append(bpy.data.materials.new(name))

bm = bmesh.new()
uv = bm.loops.layers.uv.new('UVMap')
hx, hy, R, t = a.length / 2, a.width / 2, a.outer, a.tile


def grid(x0, x1, y0, y1, mat):
    nx = max(1, int(round((x1 - x0) / t)))
    ny = max(1, int(round((y1 - y0) / t)))
    for i in range(nx):
        for j in range(ny):
            xa, xb = x0 + (x1 - x0) * i / nx, x0 + (x1 - x0) * (i + 1) / nx
            ya, yb = y0 + (y1 - y0) * j / ny, y0 + (y1 - y0) * (j + 1) / ny
            vs = [bm.verts.new((x, y, 0.0)) for x, y in ((xa, ya), (xb, ya), (xb, yb), (xa, yb))]
            f = bm.faces.new(vs)
            f.material_index = mat
            for loop in f.loops:
                loop[uv].uv = (loop.vert.co.x / a.uv_m, loop.vert.co.y / a.uv_m)


grid(-hx, hx, -hy, hy, 0)                              # asphalt
t = 100.0                                              # grass in coarser tiles
grid(-R, R, hy, R, 1)
grid(-R, R, -R, -hy, 1)
grid(-R, -hx, -hy, hy, 1)
grid(hx, R, -hy, hy, 1)
bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.001)
bm.to_mesh(me)
bm.free()

# Centimetres in the file, as for the car (build_fbx.bake_cm).
bpy.context.scene.unit_settings.scale_length = 0.01
ob.scale = (100.0, 100.0, 100.0)
bpy.ops.object.select_all(action='DESELECT')
ob.select_set(True)
bpy.context.view_layer.objects.active = ob
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
bpy.ops.export_scene.fbx(filepath=os.path.join(a.out, 'SM_FalconPad.fbx'), use_selection=True,
                         object_types={'MESH'}, apply_scale_options='FBX_SCALE_ALL',
                         mesh_smooth_type='FACE')
print('PAD', len(me.polygons), 'faces')
