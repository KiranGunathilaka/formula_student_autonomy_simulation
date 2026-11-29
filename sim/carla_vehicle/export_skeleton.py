"""Unreal Editor script: export the stock CARLA Isetta (the "Microlino") skeletal mesh as
binary FBX, so that Blender can reuse its bones (build_fbx.py).  Writes isetta.fbx to the
folder in FALCON_VEHICLE_BUILD.  Changes nothing in the project."""
import os

import unreal

out = os.environ.get('FALCON_VEHICLE_BUILD', os.path.expanduser('~/falcon_dev/vehicle/build'))
eal = unreal.EditorAssetLibrary
cdo = unreal.get_default_object(eal.load_blueprint_class('/Game/Carla/Blueprints/Vehicles/BmwIsetta/BP_BmwIsetta'))
sk = cdo.get_editor_property('mesh').get_editor_property('skeletal_mesh')
task = unreal.AssetExportTask()
task.set_editor_property('object', sk)
task.set_editor_property('filename', os.path.join(out, 'isetta.fbx'))
task.set_editor_property('automated', True)
task.set_editor_property('prompt', False)
task.set_editor_property('replace_identical', True)
opts = unreal.FbxExportOption()
opts.set_editor_property('ascii', False)       # Blender reads binary FBX only
task.set_editor_property('options', opts)
unreal.Exporter.run_asset_export_task(task)
