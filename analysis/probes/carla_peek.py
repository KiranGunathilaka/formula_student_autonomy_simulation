import math
import carla
c = carla.Client('localhost', 2000); c.set_timeout(10)
w = c.get_world()
veh = [a for a in w.get_actors().filter('vehicle.*')]
for v in veh:
    t = v.get_transform(); ctl = v.get_control()
    print(v.id, v.type_id, v.attributes.get('role_name'), 'loc', round(t.location.x, 2), round(t.location.y, 2), round(t.location.z, 2),
          'rpy', round(t.rotation.roll, 1), round(t.rotation.pitch, 1), round(t.rotation.yaw, 1))
    print('   control thr %.2f brk %.2f steer %.2f hand %s gear %d rev %s' % (ctl.throttle, ctl.brake, ctl.steer, ctl.hand_brake, ctl.gear, ctl.reverse))
    vel = v.get_velocity(); print('   vel', round(vel.x, 3), round(vel.y, 3), round(vel.z, 3))
    for a in w.get_actors():
        if a.id == v.id:
            continue
        d = a.get_location().distance(t.location)
        if d < 6:
            print('   near', a.id, a.type_id, round(d, 2), round(a.get_location().z, 2))
