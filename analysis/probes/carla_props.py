import carla
c = carla.Client('localhost', 2000); c.set_timeout(20)
w = c.get_world()
lib = w.get_blueprint_library()
print('PROPS', ' '.join(b.id.replace('static.prop.', '') for b in lib.filter('static.prop.*')))
m = lib.find('static.prop.mesh')
print('MESH ATTRS', [a.id for a in m])
