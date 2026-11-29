"""Blender script: build the ADS-DV as a CARLA vehicle mesh (FBX).

Run with Blender 3.x (tested with 3.0.1):

    blender -b --factory-startup -P build_fbx.py -- \
        --skeleton isetta.fbx --chassis ads_dv_chassis.dae \
        --wheel-left ads_wheel_left.dae --wheel-right ads_wheel_right.dae --out <dir>

Inputs:
  --skeleton   a CARLA vehicle's skeletal mesh exported as binary FBX (export_skeleton.py).
               Its bones are kept as they are; only their positions move.  CARLA's vehicle
               animation needs exactly this bone set (Vehicle_Base and four wheels).
  --chassis    body mesh in the chassis frame: x forward, y left, z up, origin at the
               middle of the wheelbase at axle height (the EUFS ads_dv_chassis.dae, or a
               mesh made from the official CAD).
  --wheel-*    one wheel each, axis along its local z, origin at the hub centre.

Outputs in --out:
  SK_ADSDV.fbx      skeletal mesh: body on Vehicle_Base, each wheel on its wheel bone
  SM_sc_ADSDV.fbx   simple mesh for the ray-cast sensors (lidar) plus its convex hull
  vehicle.json      wheel centres, wheelbase, track and wheel radius used

Car frame of the outputs: origin on the ground under the middle of the wheelbase,
x forward, y left, z up (base_footprint).  Dimensions: FS-AI ADS-DV Specifications &
Dimensions (wheelbase 1530 mm, track 1200 mm front and rear).
"""
import argparse
import json
import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
ap = argparse.ArgumentParser()
ap.add_argument('--skeleton', required=True)
ap.add_argument('--chassis', required=True)
ap.add_argument('--wheel-left', required=True)
ap.add_argument('--wheel-right', required=True)
ap.add_argument('--out', required=True)
ap.add_argument('--wheelbase', type=float, default=1.530)
ap.add_argument('--track', type=float, default=1.200)
ap.add_argument('--wheel-tris', type=int, default=6000, help='triangles per wheel after decimation')
ap.add_argument('--rim-radius', type=float, default=0.170, help='m: faces outside this radius are tyre')
a = ap.parse_args(argv)
os.makedirs(a.out, exist_ok=True)

BONES = {'fl': 'Wheel_Front_Left', 'fr': 'Wheel_Front_Right',
         'rl': 'Wheel_Rear_Left', 'rr': 'Wheel_Rear_Right'}


def objects():
    return set(bpy.data.objects)


def import_dae(path):
    before = objects()
    bpy.ops.wm.collada_import(filepath=path)
    new = [o for o in bpy.data.objects if o not in before]
    meshes = [o for o in new if o.type == 'MESH']
    for o in new:
        if o.type != 'MESH':
            bpy.data.objects.remove(o, do_unlink=True)
    return meshes


def join(objs, name):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    if len(objs) > 1:
        bpy.ops.object.join()
    o = bpy.context.view_layer.objects.active
    o.name = name
    o.data.name = name
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    return o


def bounds(o):
    pts = [o.matrix_world @ v.co for v in o.data.vertices]
    return (Vector([min(p[i] for p in pts) for i in range(3)]),
            Vector([max(p[i] for p in pts) for i in range(3)]))


def material(name, rgb, rough=0.6, metal=0.0):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get('Principled BSDF')
    bsdf.inputs['Base Color'].default_value = (*rgb, 1.0)
    bsdf.inputs['Roughness'].default_value = rough
    bsdf.inputs['Metallic'].default_value = metal
    m.diffuse_color = (*rgb, 1.0)
    return m


def bake_cm(objs):
    """Scale the objects by 100 about the origin and bake it in, with a scene unit of
    1 cm, so that the FBX holds centimetres and no node carries a scale.  Unreal reads
    the values as cm; an import scale in Unreal would put a scale of 100 on the root
    bone and with it on every physics body of the car."""
    bpy.context.scene.unit_settings.scale_length = 0.01
    parents = {o: o.parent for o in objs}
    for o in objs:
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = Matrix.Scale(100.0, 4) @ mw
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.transform_apply(location=False, rotation=True, scale=True)
    for o, p in parents.items():
        if p is not None:
            o.parent = p
            o.matrix_parent_inverse = p.matrix_world.inverted()


bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.context.scene.unit_settings.system = 'METRIC'
bpy.context.scene.unit_settings.scale_length = 1.0

# ---------------------------------------------------------------- skeleton
before = objects()
bpy.ops.import_scene.fbx(filepath=a.skeleton)
imported = [o for o in bpy.data.objects if o not in before]
arm = next(o for o in imported if o.type == 'ARMATURE')
for o in imported:
    if o.type == 'MESH':
        bpy.data.objects.remove(o, do_unlink=True)
# Drop the root empty that the FBX import makes above the armature (UE would take it
# for an extra root bone) and bake its unit scale into the armature.
if arm.parent is not None:
    mw = arm.matrix_world.copy()
    root = arm.parent
    arm.parent = None
    arm.matrix_world = mw
    bpy.data.objects.remove(root, do_unlink=True)
bpy.ops.object.select_all(action='DESELECT')
arm.select_set(True)
bpy.context.view_layer.objects.active = arm
bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
root_name = arm.name                       # the armature object is the root bone (Vehicle_Base)

# ---------------------------------------------------------------- body
body_parts = import_dae(a.chassis)
body = join(body_parts, 'SK_ADSDV')
# Chassis frame -> car frame: lift by the wheel radius (measured from the wheel mesh below).
wl = join(import_dae(a.wheel_left), 'wheel_left_src')
wr = join(import_dae(a.wheel_right), 'wheel_right_src')
lo, hi = bounds(wl)
radius = 0.25 * ((hi.x - lo.x) + (hi.y - lo.y))
width = hi.z - lo.z
body.location.z += radius
bpy.ops.object.select_all(action='DESELECT')
body.select_set(True)
bpy.context.view_layer.objects.active = body
bpy.ops.object.transform_apply(location=True, rotation=False, scale=False)
# One material per CAD colour, renamed for Unreal.
for i, slot in enumerate(body.material_slots):
    m = slot.material
    if m is None:
        continue
    try:
        rgb = [float(x) for x in m.name.split('_')[:3]]
    except ValueError:
        rgb = list(m.diffuse_color)[:3]
    slot.material = material(f'M_ADSDV_Body{i:02d}', rgb, rough=0.45)

# ---------------------------------------------------------------- wheels
tyre = material('M_ADSDV_Tyre', (0.02, 0.02, 0.02), rough=0.9)
rim = material('M_ADSDV_Rim', (0.55, 0.56, 0.58), rough=0.35, metal=0.8)
L, T = a.wheelbase, a.track
centres = {'fl': Vector((L / 2, T / 2, radius)), 'fr': Vector((L / 2, -T / 2, radius)),
           'rl': Vector((-L / 2, T / 2, radius)), 'rr': Vector((-L / 2, -T / 2, radius))}
wheels = {}
for key, c in centres.items():
    src = wl if key[1] == 'l' else wr
    w = src.copy()
    w.data = src.data.copy()
    bpy.context.collection.objects.link(w)
    w.name = f'wheel_{key}'
    # Decimate to the triangle budget.
    ntri = sum(len(p.vertices) - 2 for p in w.data.polygons)
    if ntri > a.wheel_tris:
        mod = w.modifiers.new('dec', 'DECIMATE')
        mod.ratio = a.wheel_tris / ntri
        bpy.ops.object.select_all(action='DESELECT')
        w.select_set(True)
        bpy.context.view_layer.objects.active = w
        bpy.ops.object.modifier_apply(modifier='dec')
    # Tyre and rim materials by radius.
    w.data.materials.clear()
    w.data.materials.append(tyre)
    w.data.materials.append(rim)
    for p in w.data.polygons:
        cen = p.center
        p.material_index = 0 if math.hypot(cen.x, cen.y) > a.rim_radius else 1
    # Axis z -> y (the hub side of both meshes faces the car this way), then place.
    w.matrix_world = Matrix.Translation(c) @ Matrix.Rotation(-math.pi / 2, 4, 'X')
    bpy.ops.object.select_all(action='DESELECT')
    w.select_set(True)
    bpy.context.view_layer.objects.active = w
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    vg = w.vertex_groups.new(name=BONES[key])
    vg.add(list(range(len(w.data.vertices))), 1.0, 'REPLACE')
    wheels[key] = w
bpy.data.objects.remove(wl, do_unlink=True)
bpy.data.objects.remove(wr, do_unlink=True)

# ---------------------------------------------------------------- bones
bpy.ops.object.select_all(action='DESELECT')
arm.select_set(True)
bpy.context.view_layer.objects.active = arm
bpy.ops.object.mode_set(mode='EDIT')
inv = arm.matrix_world.inverted()
for key, name in BONES.items():
    eb = arm.data.edit_bones[name]
    d = eb.tail - eb.head
    eb.head = inv @ centres[key]
    eb.tail = eb.head + d                    # keep the bone's direction and length
bpy.ops.object.mode_set(mode='OBJECT')

# ---------------------------------------------------------------- skin and export
bpy.ops.object.select_all(action='DESELECT')
for o in [body] + list(wheels.values()):
    o.select_set(True)
bpy.context.view_layer.objects.active = body
bpy.ops.object.join()
sk = bpy.context.view_layer.objects.active
sk.name = 'SK_ADSDV'
sk.parent = arm
mod = sk.modifiers.new('Armature', 'ARMATURE')
mod.object = arm
ntri_total = sum(len(p.vertices) - 2 for p in sk.data.polygons)

body_lo, body_hi = bounds(sk)                # metres, for vehicle.json
sc_src = sk.copy()                           # metre copy for the sensor mesh below
sc_src.data = sk.data.copy()
sc_src.modifiers.clear()
sc_src.parent = None
sc_src.vertex_groups.clear()
bpy.context.collection.objects.link(sc_src)
bake_cm([arm, sk])
bpy.ops.object.select_all(action='DESELECT')
sk.select_set(True)
arm.select_set(True)
bpy.ops.export_scene.fbx(
    filepath=os.path.join(a.out, 'SK_ADSDV.fbx'), use_selection=True,
    object_types={'ARMATURE', 'MESH'}, apply_scale_options='FBX_SCALE_ALL',
    add_leaf_bones=False, bake_anim=False, mesh_smooth_type='FACE',
    use_armature_deform_only=False, armature_nodetype='NULL')

# ---------------------------------------------------------------- sensor mesh
# A coarse copy of the whole car for the lidar: the body decimated, the wheels as
# 16-sided cylinders.  Plus UCX_ (convex hull) so Unreal does not generate its own.
bpy.context.scene.unit_settings.scale_length = 1.0
bpy.ops.object.select_all(action='DESELECT')
sc = sc_src
sc.name = 'SM_sc_ADSDV'
sc.select_set(True)
bpy.context.view_layer.objects.active = sc
bpy.ops.object.mode_set(mode='EDIT')
bm = bmesh.from_edit_mesh(sc.data)
# Delete the detailed wheels (vertices within the tyre radius of a wheel centre).
gone = [v for v in bm.verts if any((v.co - c).length < radius + 0.01 and abs(v.co.y - c.y) < width for c in centres.values())]
bmesh.ops.delete(bm, geom=gone, context='VERTS')
bmesh.update_edit_mesh(sc.data)
bpy.ops.object.mode_set(mode='OBJECT')
mod = sc.modifiers.new('dec', 'DECIMATE')
mod.ratio = 0.25
bpy.ops.object.modifier_apply(modifier='dec')
for key, c in centres.items():
    bpy.ops.mesh.primitive_cylinder_add(vertices=16, radius=radius, depth=width,
                                        location=c, rotation=(math.pi / 2, 0, 0))
    cyl = bpy.context.view_layer.objects.active
    bpy.ops.object.select_all(action='DESELECT')
    cyl.select_set(True)
    sc.select_set(True)
    bpy.context.view_layer.objects.active = sc
    bpy.ops.object.join()
sc.data.materials.clear()
sc.data.materials.append(material('M_ADSDV_Proxy', (0.5, 0.5, 0.5)))
lo, hi = bounds(sc)
bpy.ops.mesh.primitive_cube_add(size=1.0, location=(lo + hi) / 2)
ucx = bpy.context.view_layer.objects.active
ucx.scale = hi - lo
ucx.name = 'UCX_SM_sc_ADSDV'
bpy.ops.object.select_all(action='DESELECT')
ucx.select_set(True)
bpy.context.view_layer.objects.active = ucx
bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
bake_cm([sc, ucx])
bpy.ops.object.select_all(action='DESELECT')
sc.select_set(True)
ucx.select_set(True)
bpy.ops.export_scene.fbx(filepath=os.path.join(a.out, 'SM_sc_ADSDV.fbx'), use_selection=True,
                         object_types={'MESH'}, apply_scale_options='FBX_SCALE_ALL',
                         mesh_smooth_type='FACE')

info = {'wheelbase': L, 'track': T, 'wheel_radius': radius, 'wheel_width': width,
        'wheel_centres': {k: list(v) for k, v in centres.items()},
        'bounds_min': list(body_lo), 'bounds_max': list(body_hi),
        'triangles': ntri_total, 'root_bone': root_name}
with open(os.path.join(a.out, 'vehicle.json'), 'w') as f:
    json.dump(info, f, indent=2)
print('BUILD', json.dumps(info))
