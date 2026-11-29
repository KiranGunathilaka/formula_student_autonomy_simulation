import numpy as np
import carla
c = carla.Client('localhost', 2000); c.set_timeout(10)
w = c.get_world()
v = [a for a in w.get_actors().filter('vehicle.*') if a.attributes.get('role_name') == 'hero'][0]
pc = v.get_physics_control(); tf = v.get_transform()
M = np.array(tf.get_inverse_matrix())
loc = []
for wh in pc.wheels:
    p = M @ np.array([wh.position.x / 100, wh.position.y / 100, wh.position.z / 100, 1.0])
    loc.append(p[:3]); print('wheel', np.round(p[:3], 3), 'radius', wh.radius / 100, 'max steer', wh.max_steer_angle)
fl, fr, rl, rr = loc
print('wheelbase', round(0.5 * (fl[0] + fr[0] - rl[0] - rr[0]), 3), 'front track', round(abs(fl[1] - fr[1]), 3), 'rear track', round(abs(rl[1] - rr[1]), 3))
print('diff', pc.differential_type if hasattr(pc, 'differential_type') else 'n/a', 'mass', pc.mass)
