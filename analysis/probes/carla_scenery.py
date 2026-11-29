import collections
import carla
c = carla.Client('localhost', 2000); c.set_timeout(20)
w = c.get_world()
cnt = collections.Counter()
for a in w.get_actors():
    if a.attributes.get('role_name') == 'falcon_scenery':
        bb = a.bounding_box.extent
        key = (a.type_id, a.attributes.get('mesh_path', '')[-40:], round(2 * bb.x, 1), round(2 * bb.y, 1), round(2 * bb.z, 1))
        cnt[key] += 1
for k, v in sorted(cnt.items()):
    print(v, k)
print('env objects (map buildings):', len(w.get_environment_objects(carla.CityObjectLabel.Buildings)))
lib = w.get_blueprint_library()
print('static.prop count', len(lib.filter('static.prop.*')))
print([b.id for b in lib.filter('static.prop.*')][:200])
