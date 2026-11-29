import carla
c = carla.Client('localhost', 2000); c.set_timeout(30)
w = c.get_world()
bp = w.get_blueprint_library().find('static.prop.mesh')
for path, sc in (('/Game/Carla/Static/Building/SM_Garage01.SM_Garage01', 1.0), ('/Game/Carla/Static/Building/SM_Garage01.SM_Garage01', 1.6),
                 ('/Game/Carla/Static/Fence/SM_WallBridge.SM_WallBridge', 1.0), ('/Game/Carla/Static/Building/SM_Block10_1.SM_Block10_1', 1.0)):
    bp.set_attribute('mesh_path', path); bp.set_attribute('scale', str(sc))
    a = w.spawn_actor(bp, carla.Transform(carla.Location(x=0, y=-300, z=0.0), carla.Rotation(yaw=30)))
    w.tick() if w.get_settings().synchronous_mode else w.wait_for_tick()
    bb = a.bounding_box
    centre = a.get_transform().transform(bb.location)
    print(path.split('.')[-1], sc, 'ext', round(2*bb.extent.x, 2), round(2*bb.extent.y, 2), round(2*bb.extent.z, 2),
          'bb.loc', round(bb.location.x, 2), round(bb.location.y, 2), round(bb.location.z, 2), 'centre', round(centre.x, 2), round(centre.y, 2))
    a.destroy()
