import math, sys, time
sys.path.insert(0, '/home/kirangunathilaka/falcon_dev/falcon_autonomy/falcon_ws/src/falcon_carla_bridge')
import carla
from falcon_carla_bridge import convert, track
c = carla.Client('localhost', 2000); c.set_timeout(60)
w = c.get_world()
print('map', w.get_map().name, 'actors before', len(w.get_actors()))
for a in w.get_actors().filter('vehicle.*'):
    a.destroy()
s = w.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = 0.005; s.substepping = True
s.max_substep_delta_time = 0.005; s.max_substeps = 10; w.apply_settings(s)
bp = w.get_blueprint_library().find(sys.argv[1] if len(sys.argv) > 1 else 'vehicle.micro.microlino')
z = track.ground_z(w, -38.28, -39.31, carla)
print('ground z', z)
v = w.spawn_actor(bp, carla.Transform(convert.to_carla_location(-38.28, -39.31, z + 0.3, carla), carla.Rotation()))
for _ in range(200): w.tick()
pc = v.get_physics_control()
print('mass', pc.mass, 'torque curve', [(p.x, p.y) for p in pc.torque_curve][:4], 'max_rpm', pc.max_rpm, 'gears', len(pc.forward_gears))
def run(n, ctrl, label):
    for i in range(n):
        if isinstance(ctrl, carla.VehicleControl): v.apply_control(ctrl)
        else: v.apply_ackermann_control(ctrl)
        w.tick()
    vel = v.get_velocity(); acc = v.get_acceleration(); tr = v.get_transform()
    print(f'{label}: speed {math.hypot(vel.x, vel.y):.2f} m/s, acc ({acc.x:.2f},{acc.y:.2f},{acc.z:.2f}), '
          f'pitch {tr.rotation.pitch:.1f} roll {tr.rotation.roll:.1f}, z {tr.location.z:.2f}, ctrl {v.get_control()}')
run(400, carla.VehicleControl(throttle=0.6), 'throttle 0.6, 2 s')
run(400, carla.VehicleControl(throttle=0.0, brake=1.0), 'brake, 2 s')
run(800, carla.VehicleAckermannControl(speed=3.0, acceleration=4.0), 'ackermann 3 m/s acc 4, 4 s')
run(800, carla.VehicleAckermannControl(speed=3.0, acceleration=0.0, jerk=0.0), 'ackermann 3 m/s acc 0, 4 s')
v.destroy()
s.synchronous_mode = False; s.fixed_delta_seconds = None; w.apply_settings(s)
