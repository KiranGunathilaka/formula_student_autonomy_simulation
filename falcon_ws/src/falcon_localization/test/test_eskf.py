"""ESKF core (run: python3 -m pytest test/).

Checks every measurement Jacobian against finite differences on the error state, the
lidar information split, and that the filter tracks a simulated drive."""
import math

import numpy as np
import pytest

from falcon_localization.eskf import engine, so3, updates
from falcon_localization.eskf.filter import N, Eskf

RNG = np.random.default_rng(0)


def random_filter():
    f = Eskf()
    f.initialized = True
    f.t = 0.0
    f.p = RNG.normal(0, 5, 3)
    f.v = np.array([6.0, 0.4, 0.05])
    f.R = so3.from_rpy(0.03, -0.02, 0.8)
    f.bg = RNG.normal(0, 0.01, 3)
    f.ba = RNG.normal(0, 0.05, 3)
    f.k = 1.01
    f.psi = 0.3
    f.tg = np.array([10.0, -4.0, 1.0])
    f.pc = f.p - np.array([0.5, 0.1, 0.0])
    f.Rc = so3.from_rpy(0.02, -0.01, 0.7)
    f.omega = np.array([0.01, -0.02, 0.4])
    f.acc = np.array([1.0, 2.0, 9.8])
    f.gyro_raw = f.omega + f.bg
    return f


def perturbed(f, dx):
    g = Eskf()
    g.__dict__.update({k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in f.__dict__.items()})
    g._inject(dx)
    return g


def check_jacobian(model, f, tol=2e-4):
    r0, H, _ = model(f)
    eps = 1e-6
    Hn = np.zeros_like(H)
    for i in range(N):
        dx = np.zeros(N)
        dx[i] = eps
        r1 = model(perturbed(f, dx))[0]
        Hn[:, i] = -(r1 - r0) / eps          # r = z - h, so dr = -H dx
    assert np.allclose(H, Hn, atol=tol), np.argwhere(~np.isclose(H, Hn, atol=tol))


GEO = updates.Geometry()
CFG = {**engine.DEFAULTS}


@pytest.mark.parametrize('name,angle', [('fl', 0.2), ('fr', 0.17), ('rl', 0.0), ('rr', 0.0)])
def test_wheel_jacobian(name, angle):
    f = random_filter()
    check_jacobian(lambda g: updates.wheel_model(g, GEO, name, 6.0, angle, CFG, 1.0), f)


def test_nhc_jacobian():
    check_jacobian(lambda g: updates.nhc_model(g, GEO, CFG), random_filter())


def test_gnss_jacobians():
    lever = GEO.lever([0.463, 0.068, 0.477])
    check_jacobian(lambda g: updates.gnss_velocity_model(g, lever, [1, 2, 0], 0.05), random_filter())
    check_jacobian(lambda g: updates.gnss_position_model(g, lever, [1, 2, 0], 1.0, 2.0),
                   random_filter(), tol=5e-4)


def test_lidar_jacobian():
    f = random_filter()
    dR = so3.exp(np.array([0.001, 0.002, 0.09]))

    def model(g):
        r6, H6 = updates.lidar_model(g, np.array([0.6, 0.05, 0.0]), dR)
        return r6, H6, None
    check_jacobian(model, f)


def test_information_split_drops_what_a_flat_ground_cannot_measure():
    # A flat ground measures height, roll and pitch only.
    info = np.diag([0.0, 0.0, 1e6, 1e6, 1e6, 0.0])
    V, sig, _ = updates.information_split(info, keep_sigma=0.05)
    assert V.shape[1] == 3
    kept = np.abs(V).argmax(axis=0)
    assert set(kept) == {2, 3, 4}
    # Everything measured: all six kept, floored spread.
    V, sig, _ = updates.information_split(np.eye(6) * 1e8, keep_sigma=0.05)
    assert V.shape[1] == 6 and np.all(sig >= 0.01 - 1e-12)


def test_static_start_learns_roll_pitch_and_gyro_bias():
    e = engine.Engine()
    roll, pitch = math.radians(1.0), math.radians(-0.5)
    g_body = so3.from_rpy(roll, pitch, 0.0).T @ np.array([0, 0, 9.80665])
    bias = np.array([0.001, -0.002, 0.003])
    for i in range(400):
        t = i * 0.005
        e.push(('imu', t, bias + RNG.normal(0, 1e-4, 3), g_body + RNG.normal(0, 1e-3, 3)))
        if i % 2 == 0:
            e.push(('wheels', t, [0.0] * 4, 0.0))
    e.process()
    r, p, _ = so3.rpy(e.f.R)
    assert abs(r - roll) < 2e-3 and abs(p - pitch) < 2e-3
    assert np.allclose(e.f.bg, bias, atol=3e-4)
    assert np.linalg.norm(e.f.v) < 0.01


def test_start_trusts_the_still_gyro_average_as_much_as_it_deserves():
    """The gyro-bias spread after the start is the standard error of the still average
    (sample spread / sqrt(n)), not the wide default, and never below the floor."""
    sigma = 7.4e-4                                # per sample, MTi-8 at 200 Hz
    e = engine.Engine()
    for i in range(100):
        e.push(('imu', i * 0.005, RNG.normal(0, sigma, 3), np.array([0, 0, 9.80665])))
    e.process()
    assert e.f.initialized
    s = np.sqrt(np.diag(e.f.P)[9:12])
    assert np.all(s < 2 * sigma / math.sqrt(100)) and np.all(s > 0.5 * sigma / math.sqrt(100))
    quiet = engine.Engine()
    for i in range(100):
        quiet.push(('imu', i * 0.005, np.zeros(3), np.array([0, 0, 9.80665])))
    quiet.process()
    assert np.allclose(np.sqrt(np.diag(quiet.f.P)[9:12]), quiet.f.cfg['init_bg_floor'])


def wheel_speeds_true(vx, vy, r, delta, L, tr, tr_rear=None):
    d_l, d_r = updates.ackermann(delta, L, tr)
    h, hr, lf = tr / 2, (tr if tr_rear is None else tr_rear) / 2, L / 2
    return np.array([(vx - r * h) * math.cos(d_l) + (vy + r * lf) * math.sin(d_l),
                     (vx + r * h) * math.cos(d_r) + (vy + r * lf) * math.sin(d_r),
                     vx - r * hr, vx + r * hr])


def simulate(T=60.0, speed=6.0, yaw_rate=0.35, k_true=1.01, lidar_info=None, seed=1,
             true_tracks=None, rpm_dither=0.0, lidar_noise=0.005, **cfg):
    """Planar car (no slip) driving a circle: IMU at 200 Hz, wheels at 100 Hz, and
    optionally lidar relative motion at 10 Hz with the given information matrix.
    `true_tracks` = (front, rear) of the simulated car, if not those of GEO.
    `rpm_dither` (rpm) is noise before the 1 rpm rounding: without it a steady circle
    gives the same rounded speeds at every sample, a fixed bias."""
    rng = np.random.default_rng(seed)
    e = engine.Engine(**cfg)
    dt = 0.005
    L, tr = GEO.L, GEO.t
    tr_rear = None
    if true_tracks is not None:
        tr, tr_rear = true_tracks
    x = y = psi = 0.0
    vx_prev = vy_prev = 0.0
    bg = np.array([0.0005, -0.0004, 0.0008])
    truth, scans = [], []
    radius = 0.2525
    for i in range(int(T / dt) + 1):
        t = i * dt
        vx = 0.0 if t < 1.0 else min(speed, (t - 1.0) * 3.0)
        r = 0.0 if t < 1.0 else yaw_rate * vx / speed
        vy = r * L / 2
        ax = (vx - vx_prev) / dt - r * vy if i else 0.0
        ay = (vy - vy_prev) / dt + r * vx if i else 0.0
        vx_prev, vy_prev = vx, vy
        e.push(('imu', t, np.array([0.0, 0.0, r]) + bg + rng.normal(0, 2e-4, 3),
                np.array([ax, ay, 9.80665]) + rng.normal(0, 0.01, 3)))
        if i % 2 == 0:
            delta = math.atan(L * r / vx) if vx > 0.1 else 0.0
            true = wheel_speeds_true(vx, vy, r, delta, L, tr, tr_rear)
            rpm = np.round(true / k_true / (2 * math.pi * radius) * 60.0
                           + rng.normal(0, rpm_dither, 4))
            e.push(('wheels', t, rpm * 2 * math.pi * radius / 60.0, delta))
        if lidar_info is not None and i % 20 == 0:
            scans.append((t, x, y, psi))
            if len(scans) > 1:
                (t0, x0, y0, p0), (t1, x1, y1, p1) = scans[-2], scans[-1]
                c, s_ = math.cos(p0), math.sin(p0)
                dp = np.array([c * (x1 - x0) + s_ * (y1 - y0), -s_ * (x1 - x0) + c * (y1 - y0), 0.0])
                dR = so3.rot_z(p1 - p0)
                e.push(('lidar', t1, t0, dp + rng.normal(0, lidar_noise, 3), dR, lidar_info))
            else:
                e.push(('lidar', t, -1.0, np.zeros(3), np.eye(3), np.eye(6)))
        truth.append((t, x, y, psi, vx))
        x += (vx * math.cos(psi) - vy * math.sin(psi)) * dt
        y += (vx * math.sin(psi) + vy * math.cos(psi)) * dt
        psi += r * dt
    e.process()
    return e, truth


def final_error(e, truth):
    t, x, y, psi, _ = truth[-1]
    pb, R = e.f.base_pose(GEO.imu)
    return math.hypot(pb[0] - x, pb[1] - y), abs(so3.wrap(so3.yaw(R) - psi))


def test_imu_and_wheels_track_a_circle():
    e, truth = simulate(T=60.0)
    dpos, dyaw = final_error(e, truth)
    dist = sum(abs(v) * 0.005 for *_, v in truth)
    assert dpos < 0.03 * dist, (dpos, dist)          # odometry drift under 3 % of distance
    assert dyaw < math.radians(3.0)
    assert e.stats['wheel'][0] > 20000 and e.stats['wheel'][1] < 0.02 * e.stats['wheel'][0]


def test_turns_learn_the_wheel_scale_only_with_the_right_tracks():
    # In a turn the gyro gives the yaw rate, so the left-right wheel speed difference
    # tells the filter the wheel scale k.  A car with a narrow rear track (as CARLA's
    # Microlino) and one mean track in the filter makes k wrong.
    front, rear = 1.192, 0.722
    right = updates.Geometry(GEO.L, front, GEO.radius, GEO.imu, track_rear=rear)
    mean = updates.Geometry(GEO.L, 0.5 * (front + rear), GEO.radius, GEO.imu)
    run = dict(T=40.0, speed=3.0, yaw_rate=0.6, true_tracks=(front, rear), rpm_dither=0.5)
    e_right, _ = simulate(geometry=right, **run)
    e_mean, _ = simulate(geometry=mean, **run)
    assert abs(e_right.f.k - 1.01) < 0.01, e_right.f.k
    assert abs(e_mean.f.k - 1.01) > 2 * abs(e_right.f.k - 1.01), (e_mean.f.k, e_right.f.k)


def test_lidar_motion_learns_the_wheel_scale_and_cuts_drift():
    info = np.diag([1 / 0.005 ** 2] * 3 + [1 / 0.0005 ** 2] * 3)
    e0, truth = simulate(T=60.0)
    e1, _ = simulate(T=60.0, lidar_info=info)
    d0, _ = final_error(e0, truth)
    d1, _ = final_error(e1, truth)
    assert abs(e1.f.k - 1.01) < 0.003, e1.f.k
    assert d1 < d0
    assert e1.stats['lidar'][0] > 500


def test_degenerate_lidar_changes_nothing_it_cannot_see():
    # Flat lot: the scan match measures height, roll and pitch only.  The forward,
    # sideways and yaw estimate must then be the same as with no lidar at all.
    info = np.diag([0.0, 0.0, 1e6, 1e6, 1e6, 0.0])
    e0, truth = simulate(T=30.0)
    e1, _ = simulate(T=30.0, lidar_info=info)
    p0, R0 = e0.f.base_pose(GEO.imu)
    p1, R1 = e1.f.base_pose(GEO.imu)
    assert np.linalg.norm(p1[:2] - p0[:2]) < 0.05
    assert abs(so3.wrap(so3.yaw(R1) - so3.yaw(R0))) < math.radians(0.2)
    assert abs(e1.f.k - e0.f.k) < 0.002
    assert e1.stats['lidar'][0] > 200


def test_moving_start_does_not_read_the_launch_as_gravity():
    # The car accelerates at 5 m/s^2 from the first sample: the filter must not start
    # with a 28 deg pitch, and must track the speed from the wheels.
    e = engine.Engine()
    v = 0.0
    for i in range(400):
        t = i * 0.005
        v += 5.0 * 0.005
        e.push(('imu', t, np.zeros(3), np.array([5.0, 0.0, 9.80665])))
        if i % 2 == 0:
            e.push(('wheels', t, [v] * 4, 0.0))
    e.process()
    assert e.moving_start
    r, p, _ = so3.rpy(e.f.R)
    assert abs(p) < math.radians(2.0)
    assert abs(e.f.body_velocity()[0] - v) < 0.2


def test_start_waits_while_the_imu_shows_a_launch_below_the_wheel_resolution():
    # Wheels still read 0 rpm (under 0.026 m/s), but the car already accelerates.
    e = engine.Engine()
    for i in range(300):
        t = i * 0.005
        e.push(('imu', t, np.zeros(3), np.array([2.3, 0.0, 9.80665])))
        if i % 2 == 0:
            e.push(('wheels', t, [0.0] * 4, 0.0))
    e.process()
    assert not e.f.initialized
