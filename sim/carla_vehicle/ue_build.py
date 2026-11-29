"""Unreal Editor script: put the ADS-DV and the Falcon map into a CARLA source tree.

Run it through build_vehicle.sh, which first removes Content/Falcon and then runs:

    UE4Editor-Cmd <carla>/Unreal/CarlaUE4/CarlaUE4.uproject -run=pythonscript \
        -script="<this file>" -unattended -nullrhi -nosplash -nopause -SCCProvider=None

It reads its inputs from the folder in the FALCON_VEHICLE_BUILD environment variable
(default ~/falcon_dev/vehicle/build): SK_ADSDV.fbx, SM_sc_ADSDV.fbx, SM_FalconPad.fbx,
the four SM_FSCone_*.fbx, FalconFSUK.xodr and vehicle.json.

Everything it makes is under /Game/Falcon (Content/Falcon); it changes no CARLA asset:
  Vehicles/ADSDV/       SK_ADSDV (skeletal mesh on the stock Isetta skeleton, so it can
                        use that car's animation blueprint), materials, Phys_SK_ADSDV,
                        SM_sc_ADSDV (lidar proxy), BP_ADSDV and its four wheel blueprints
  Blueprints/           BP_FalconVehicleFactory (lists the ADS-DV as vehicle.falcon.adsdv)
                        BP_FalconGameMode (CARLA's game mode plus that factory)
  Props/Cones/          SM_FSCone_Blue, _Yellow, _Orange, _BigOrange: the FS-AI cones
  Maps/FalconFSUK       the pad world: CARLA's OpenDRIVE map with a textured pad, and the
                        Falcon game mode as its game mode override
  Maps/OpenDrive/FalconFSUK.xodr

CARLA registers vehicles only through the actor factories of the game mode, so the
ADS-DV exists only in maps that use BP_FalconGameMode, that is FalconFSUK.
"""
import json
import os

import unreal

BUILD = os.environ.get('FALCON_VEHICLE_BUILD', os.path.expanduser('~/falcon_dev/vehicle/build'))
ROOT = '/Game/Falcon'
VEH = ROOT + '/Vehicles/ADSDV'
BPS = ROOT + '/Blueprints'
MAPS = ROOT + '/Maps'
BASE_BP = '/Game/Carla/Blueprints/Vehicles/BmwIsetta/BP_BmwIsetta'
BASE_WHEELS = {'FLW': 'BP_BMWIsetta_FLW', 'FRW': 'BP_BMWIsetta_FRW',
               'RLW': 'BP_BMWIsetta_RLW', 'RRW': 'BP_BMWIsetta_RRW'}
BASE_SKELETON = '/Game/Carla/Static/Car/4Wheeled/BmwIsetta/SK_BMWIsetta_Skeleton'
BASE_PHYS = '/Game/Carla/Static/Car/4Wheeled/BmwIsetta/Phys_SK_BMW_Isetta'
CARLA_FACTORY = '/Game/Carla/Blueprints/Vehicles/VehicleFactory'
CARLA_GAMEMODE = '/Game/Carla/Blueprints/Game/CarlaGameMode'
OPENDRIVE_MAP = '/Game/Carla/Maps/OpenDriveMap'
ASPHALT = '/Game/Carla/Static/GenericMaterials/RoadPainterMaterials/MI_Road_Asphalt'   # large-map road material, world-scale tiling
GRASS = '/Game/Carla/Static/GenericMaterials/M_Grass_Inst'

eal = unreal.EditorAssetLibrary
tools = unreal.AssetToolsHelpers.get_asset_tools()
report = []


REPORT = os.path.join(BUILD, 'ue_build_report.txt')
open(REPORT, 'w').close()


def log(*a):
    s = ' '.join(str(x) for x in a)
    report.append(s)
    with open(REPORT, 'a') as f:      # the commandlet log does not show unreal.log
        f.write(s + '\n')


def cm(m):
    return m * 100.0


with open(os.path.join(BUILD, 'vehicle.json')) as f:
    V = json.load(f)
R_CM = cm(V['wheel_radius'])
W_CM = cm(V['wheel_width'])
LO = [cm(x) for x in V['bounds_min']]
HI = [cm(x) for x in V['bounds_max']]


def fresh(path):
    # build_vehicle.sh removes Content/Falcon before the run: deleting assets inside the
    # editor (with the project's source control) crashed the commandlet.
    eal.make_directory(path)


def import_fbx(path, dest, skeletal, skeleton=None):
    # The FBX files hold centimetres (build_fbx.bake_cm), so no import scale.
    ui = unreal.FbxImportUI()
    ui.set_editor_property('import_mesh', True)
    ui.set_editor_property('import_textures', False)
    ui.set_editor_property('import_materials', True)
    ui.set_editor_property('import_animations', False)
    ui.set_editor_property('import_as_skeletal', skeletal)
    ui.set_editor_property('automated_import_should_detect_type', False)
    if skeletal:
        ui.set_editor_property('mesh_type_to_import', unreal.FBXImportType.FBXIT_SKELETAL_MESH)
        ui.set_editor_property('skeleton', skeleton)
        ui.set_editor_property('create_physics_asset', False)
        sd = ui.get_editor_property('skeletal_mesh_import_data')
        sd.set_editor_property('normal_import_method', unreal.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS)
        sd.set_editor_property('import_meshes_in_bone_hierarchy', True)
    else:
        ui.set_editor_property('mesh_type_to_import', unreal.FBXImportType.FBXIT_STATIC_MESH)
        sd = ui.get_editor_property('static_mesh_import_data')
        sd.set_editor_property('combine_meshes', True)
        sd.set_editor_property('auto_generate_collision', False)
        sd.set_editor_property('normal_import_method', unreal.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS)
    t = unreal.AssetImportTask()
    t.set_editor_property('filename', path)
    t.set_editor_property('destination_path', dest)
    t.set_editor_property('destination_name', os.path.splitext(os.path.basename(path))[0])
    t.set_editor_property('automated', True)
    t.set_editor_property('replace_existing', True)
    t.set_editor_property('save', True)
    t.set_editor_property('options', ui)
    tools.import_asset_tasks([t])
    paths = list(t.get_editor_property('imported_object_paths'))
    log('imported', os.path.basename(path), paths)
    return paths


def first(paths, cls):
    for p in paths:
        a = eal.load_asset(p)
        if isinstance(a, cls):
            return a
    return None


def component_template(bp_path, name):
    """The template of a component that the blueprint inherits from its parent (found
    by name, because Python cannot reach a blueprint's inherited components directly)."""
    pkg = bp_path.split('.')[0]
    for comp in unreal.ObjectIterator(unreal.ActorComponent):
        p = comp.get_path_name()
        if p.startswith(pkg + '.') and name in p.split(':')[-1]:
            return comp
    return None


# ------------------------------------------------------------------ vehicle assets
fresh(VEH)
skeleton = eal.load_asset(BASE_SKELETON)
sk = first(import_fbx(os.path.join(BUILD, 'SK_ADSDV.fbx'), VEH, True, skeleton), unreal.SkeletalMesh)
if sk is None:
    raise RuntimeError('SK_ADSDV did not import (bone set different from the Isetta skeleton?)')
sc = first(import_fbx(os.path.join(BUILD, 'SM_sc_ADSDV.fbx'), VEH, False), unreal.StaticMesh)
log('skeletal mesh', sk.get_path_name(), 'bounds', sk.get_bounds())

# Physics asset: a copy of the Isetta's, resized.  Body = two boxes (tub, sensor top),
# wheels = spheres of the tyre radius.
pa = eal.duplicate_asset(BASE_PHYS, VEH + '/Phys_SK_ADSDV')
boxes = [  # (centre, full extent), cm, in the root bone frame (ground, mid-wheelbase)
    ((0.5 * (LO[0] + HI[0]), 0.0, 25.0), (HI[0] - LO[0] - 10.0, 90.0, 40.0)),
    ((-10.0, 0.0, 0.5 * (45.0 + HI[2])), (60.0, 30.0, HI[2] - 45.0)),
]
for b in unreal.ObjectIterator(unreal.BodySetup):
    if b.get_outer() != pa:
        continue
    bone = str(b.get_editor_property('bone_name'))
    g = b.get_editor_property('agg_geom')
    if bone == 'Vehicle_Base':
        elems = []
        for c, e in boxes:
            be = unreal.KBoxElem()
            be.set_editor_property('center', unreal.Vector(*c))
            be.set_editor_property('x', e[0])
            be.set_editor_property('y', e[1])
            be.set_editor_property('z', e[2])
            elems.append(be)
        g.set_editor_property('convex_elems', [])
        g.set_editor_property('box_elems', elems)
    else:
        s = unreal.KSphereElem()
        s.set_editor_property('radius', R_CM)
        s.set_editor_property('center', unreal.Vector(0.0, 0.0, 0.0))
        g.set_editor_property('sphere_elems', [s])
    b.set_editor_property('agg_geom', g)
    log('body', bone, 'boxes', len(g.get_editor_property('box_elems')),
        'spheres', [x.get_editor_property('radius') for x in g.get_editor_property('sphere_elems')])
sk.set_editor_property('physics_asset', pa)
eal.save_loaded_asset(pa, False)
eal.save_loaded_asset(sk, False)

# Vehicle and wheel blueprints: copies of the Isetta's, pointed at the new assets.
base_dir = BASE_BP.rsplit('/', 1)[0]
wheel_cls = {}
for key, name in BASE_WHEELS.items():
    dst = f'{VEH}/BP_ADSDV_{key}'
    eal.duplicate_asset(f'{base_dir}/{name}', dst)
    cls = eal.load_blueprint_class(dst)
    w = unreal.get_default_object(cls)
    w.set_editor_property('shape_radius', R_CM)
    w.set_editor_property('shape_width', W_CM)
    w.set_editor_property('mass', 12.0)                 # 13 in wheel and tyre
    w.set_editor_property('steer_angle', 70.0 if key[0] == 'F' else 0.0)   # the bridge limits it to 21 deg
    w.set_editor_property('suspension_max_raise', 4.0)  # cm: a stiff single-seater
    w.set_editor_property('suspension_max_drop', 4.0)
    eal.save_asset(dst, False)
    wheel_cls[key] = cls

bp_path = VEH + '/BP_ADSDV'
eal.duplicate_asset(BASE_BP, bp_path)
cls = eal.load_blueprint_class(bp_path)
cdo = unreal.get_default_object(cls)
mesh = cdo.get_editor_property('mesh')
mesh.set_editor_property('skeletal_mesh', sk)
mv = cdo.get_editor_property('vehicle_movement')
setups = []
for ws in mv.get_editor_property('wheel_setups'):
    bone = str(ws.get_editor_property('bone_name'))
    key = ('F' if 'Front' in bone else 'R') + ('L' if 'Left' in bone else 'R') + 'W'
    ws.set_editor_property('wheel_class', wheel_cls[key])
    setups.append(ws)
mv.set_editor_property('wheel_setups', setups)
mv.set_editor_property('mass', 300.0)                   # EUFS ADS-DV model; 4 x 12 V lead-acid
mv.set_editor_property('drag_coefficient', 0.6)
mv.set_editor_property('chassis_width', HI[1] - LO[1])
mv.set_editor_property('chassis_height', HI[2] - LO[2])
mv.set_editor_property('inertia_tensor_scale', unreal.Vector(1.0, 1.0, 1.0))
try:  # rear-wheel drive, open differential (ADS-DV spec, section 5)
    d = mv.get_editor_property('differential_setup')
    d.set_editor_property('differential_type', unreal.VehicleDifferential4W.OPEN_REAR_DRIVE)
    mv.set_editor_property('differential_setup', d)
except Exception as e:
    log('differential not set:', e)
try:  # one Saietta 119R-68 motor, 3.5:1 belt: one gear, final ratio 3.5
    tr = mv.get_editor_property('transmission_setup')
    g1 = unreal.VehicleGearData()
    g1.set_editor_property('ratio', 1.0)
    g1.set_editor_property('down_ratio', 0.0)
    g1.set_editor_property('up_ratio', 1.0)
    tr.set_editor_property('forward_gears', [g1])
    tr.set_editor_property('final_ratio', 3.5)
    tr.set_editor_property('reverse_gear_ratio', 1.0)
    tr.set_editor_property('use_gear_auto_box', True)
    mv.set_editor_property('transmission_setup', tr)
except Exception as e:
    log('transmission not set:', e)
try:  # 55.7 Nm up to the 5 kW limit (857 rpm), then 5 kW; 4000 rpm at most
    en = mv.get_editor_property('engine_setup')
    en.set_editor_property('max_rpm', 4000.0)
    curve = en.get_editor_property('torque_curve')
    rich = curve.get_editor_property('editor_curve_data')
    for rpm in (0.0, 857.0, 1500.0, 2500.0, 4000.0):
        rich.add_key(rpm, min(55.7, 5000.0 / max(rpm * 3.14159 / 30.0, 1e-3)))
    curve.set_editor_property('editor_curve_data', rich)
    en.set_editor_property('torque_curve', curve)
    mv.set_editor_property('engine_setup', en)
except Exception as e:
    log('engine curve not set (the bridge sets it at spawn):', e)
bounds = cdo.get_editor_property('vehicle_bounds')
bounds.set_editor_property('box_extent', unreal.Vector(0.5 * (HI[0] - LO[0]), 0.5 * (HI[1] - LO[1]), 0.5 * (HI[2] - LO[2])))
bounds.set_editor_property('relative_location', unreal.Vector(0.5 * (HI[0] + LO[0]), 0.0, 0.5 * (HI[2] + LO[2])))
cc = component_template(bp_path, 'CustomCollision')
if cc is not None:
    cc.set_editor_property('static_mesh', sc)
    log('lidar proxy', cc.get_path_name())
else:
    log('WARNING: no CustomCollision template found')
eal.save_asset(bp_path, False)

# ------------------------------------------------------------------ factory and game mode
eal.save_directory(VEH, False, True)
eal.make_directory(BPS)
eal.duplicate_asset(CARLA_FACTORY, BPS + '/BP_FalconVehicleFactory')
fcls = eal.load_blueprint_class(BPS + '/BP_FalconVehicleFactory')
fcdo = unreal.get_default_object(fcls)
template = None
for v in fcdo.get_editor_property('vehicles'):
    if v.get_editor_property('model') == 'Microlino':
        template = v
entry = template if template is not None else unreal.VehicleParameters()
entry.set_editor_property('make', 'Falcon')
entry.set_editor_property('model', 'ADSDV')
entry.set_editor_property('class_', cls)
entry.set_editor_property('number_of_wheels', 4)
fcdo.set_editor_property('vehicles', [entry])
eal.save_asset(BPS + '/BP_FalconVehicleFactory', False)
log('factory: vehicle.falcon.adsdv ->', cls.get_name())

gm_parent = eal.load_blueprint_class(CARLA_GAMEMODE)
fac = unreal.BlueprintFactory()
fac.set_editor_property('parent_class', gm_parent)
gm_bp = tools.create_asset('BP_FalconGameMode', BPS, unreal.Blueprint, fac)
eal.save_loaded_asset(gm_bp, False)
gm_cls = eal.load_blueprint_class(BPS + '/BP_FalconGameMode')
gm_cdo = unreal.get_default_object(gm_cls)
facs = list(gm_cdo.get_editor_property('actor_factories'))
facs.append(fcls)
s = unreal.Set(unreal.Class)
for c in facs:
    s.add(c)
gm_cdo.set_editor_property('actor_factories', s)
eal.save_asset(BPS + '/BP_FalconGameMode', False)
eal.save_directory(BPS, False, True)
log('game mode factories', [c.get_name() for c in gm_cdo.get_editor_property('actor_factories')])

# ------------------------------------------------------------------ FS cones
# One mesh per cone type (build_cones.py), with its body and stripe colours as FBX
# materials, which the import turns into Unreal materials.  The bridge spawns the
# cones by path through the static.prop.mesh blueprint.
cone_dir = ROOT + '/Props/Cones'
fresh(cone_dir)
for name in ('SM_FSCone_Blue', 'SM_FSCone_Yellow', 'SM_FSCone_Orange', 'SM_FSCone_BigOrange'):
    m = first(import_fbx(os.path.join(BUILD, name + '.fbx'), cone_dir, False), unreal.StaticMesh)
    # Simple collision for the car (a 26-sided hull); the lidar's ray casts are complex
    # traces, so they hit the cone's own triangles.
    unreal.EditorStaticMeshLibrary.remove_collisions(m)
    unreal.EditorStaticMeshLibrary.add_simple_collisions(m, unreal.ScriptingCollisionShapeType.NDOP26)
    eal.save_loaded_asset(m, False)
    log('cone', m.get_path_name(), [str(sm.get_editor_property('material_interface').get_name())
                                    for sm in m.get_editor_property('static_materials')], m.get_bounds())
eal.save_directory(cone_dir, False, True)

# ------------------------------------------------------------------ map
pad_dir = ROOT + '/Maps/Pad'
fresh(pad_dir)
pad = first(import_fbx(os.path.join(BUILD, 'SM_FalconPad.fbx'), pad_dir, False), unreal.StaticMesh)
pad.set_material(0, eal.load_asset(ASPHALT))
pad.set_material(1, eal.load_asset(GRASS))
bs = pad.get_editor_property('body_setup')
bs.set_editor_property('collision_trace_flag', unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
eal.save_directory(pad_dir, False, True)
log('pad', pad.get_path_name(), pad.get_bounds())

map_path = MAPS + '/FalconFSUK'
content = unreal.Paths.project_content_dir()
# Load CARLA's OpenDRIVE map, change it in memory and save it under the Falcon path.
# The CARLA map itself is never saved.
unreal.EditorLoadingAndSavingUtils.load_map(OPENDRIVE_MAP)
world = unreal.EditorLevelLibrary.get_editor_world()
for act in unreal.EditorLevelLibrary.get_all_level_actors():
    if type(act).__name__ == 'OpenDriveGenerator':      # no procedural road: the pad is static
        unreal.EditorLevelLibrary.destroy_actor(act)
pad_actor = unreal.EditorLevelLibrary.spawn_actor_from_object(pad, unreal.Vector(0, 0, 0))
pad_actor.set_actor_label('FalconPad')
world.get_world_settings().set_editor_property('default_game_mode', gm_cls)
if not unreal.EditorLoadingAndSavingUtils.save_map(world, map_path):
    raise RuntimeError('could not save ' + map_path)
log('map', map_path, 'actors', sorted(type(a).__name__ for a in unreal.EditorLevelLibrary.get_all_level_actors()))

# OpenDRIVE file next to the map (CARLA finds it by the map name).
xodr_dir = os.path.join(content, 'Falcon', 'Maps', 'OpenDrive')
os.makedirs(xodr_dir, exist_ok=True)
with open(os.path.join(BUILD, 'FalconFSUK.xodr')) as f:
    xodr = f.read()
with open(os.path.join(xodr_dir, 'FalconFSUK.xodr'), 'w') as f:
    f.write(xodr)
log('xodr', os.path.join(xodr_dir, 'FalconFSUK.xodr'))
log('done')
