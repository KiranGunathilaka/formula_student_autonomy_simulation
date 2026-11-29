"""Which static meshes are cooked into the shipping build?  Spawn each, read its box, remove."""
import os, sys
import carla
root = os.path.expanduser('~/carla-server/Unreal/CarlaUE4/Content/Carla/Static')
dirs = sys.argv[1:] or ['Fence', 'GuardRail', 'Building', 'Pole', 'StreetLight', 'Other', 'Static', 'Bridge', 'Truck', 'Vegetation/Trees']
c = carla.Client('localhost', 2000); c.set_timeout(30)
w = c.get_world()
bp = w.get_blueprint_library().find('static.prop.mesh')
loc = carla.Transform(carla.Location(x=0, y=-300, z=0.5))
for d in dirs:
    p = os.path.join(root, d)
    if not os.path.isdir(p):
        continue
    for f in sorted(os.listdir(p)):
        if not (f.startswith('SM_') and f.endswith('.uasset')):
            continue
        n = f[:-7]
        path = f'/Game/Carla/Static/{d}/{n}.{n}'
        bp.set_attribute('mesh_path', path)
        a = w.try_spawn_actor(bp, loc)
        if a is None:
            continue
        e = a.bounding_box.extent
        if e.x > -1e9 and e.x == e.x:
            print(f'OK {2*e.x:6.1f} {2*e.y:6.1f} {2*e.z:6.1f} {path}', flush=True)
        a.destroy()
