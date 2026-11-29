import math, sys, queue
import numpy as np
sys.path.insert(0, '/home/kirangunathilaka/falcon_dev/falcon_autonomy/falcon_ws/src/falcon_carla_bridge')
import carla
from falcon_carla_bridge import convert, track
c = carla.Client('localhost', 2000); c.set_timeout(60)
w = c.get_world()
for a in w.get_actors().filter('vehicle.*'): a.destroy()
for a in w.get_actors().filter('sensor.*'): a.destroy()
s = w.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = 0.005; s.substepping = True
s.max_substep_delta_time = 0.005; s.max_substeps = 10; w.apply_settings(s)
bp = w.get_blueprint_library().find('vehicle.micro.microlino')
v = w.spawn_actor(bp, carla.Transform(carla.Location(x=-60, y=60, z=0.4), carla.Rotation()))
ibp = w.get_blueprint_library().find('sensor.other.imu'); ibp.set_attribute('sensor_tick', '0.0')
imu = w.spawn_actor(ibp, carla.Transform(), attach_to=v); q = queue.Queue(); imu.listen(q.put)
for _ in range(200): w.tick(); q.get()
rows = []
for i in range(2400):
    v.apply_control(carla.VehicleControl(throttle=0.45, steer=0.45 if i > 400 else 0.0))
    f = w.tick(); d = q.get()
    while d.frame < f: d = q.get()
    tf = v.get_transform(); r, p, y = convert.rpy(tf.rotation)
    g = convert.rate(d.gyroscope)
    vel = v.get_velocity(); sp = math.hypot(vel.x, vel.y)
    rows.append((i * 0.005, r, p, y, g[0], g[1], g[2], sp))
a = np.array(rows); t = a[:, 0]
droll = np.gradient(np.unwrap(a[:, 1]), t); dpitch = np.gradient(a[:, 2], t); dyaw = np.gradient(np.unwrap(a[:, 3]), t)
st = t > 6
print('steady circle: speed %.2f m/s, yaw rate %.3f rad/s, ay ~ %.2f m/s^2' % (a[st, 7].mean(), dyaw[st].mean(), a[st, 7].mean() * dyaw[st].mean()))
print('roll (ROS) steady %.2f deg, pitch %.2f deg' % (math.degrees(a[st, 1].mean()), math.degrees(a[st, 2].mean())))
tr = (t > 1.9) & (t < 4)
print('transition: corr(d roll/dt, gyro x) %.3f, ratio %.3f' % (np.corrcoef(droll[tr], a[tr, 4])[0, 1], np.polyfit(droll[tr], a[tr, 4], 1)[0]))
print('yaw: corr(d yaw/dt, gyro z) %.3f ratio %.3f' % (np.corrcoef(dyaw[st], a[st, 6])[0, 1], np.median(a[st, 6] / dyaw[st])))
imu.destroy(); v.destroy(); s.synchronous_mode = False; s.fixed_delta_seconds = None; w.apply_settings(s)
