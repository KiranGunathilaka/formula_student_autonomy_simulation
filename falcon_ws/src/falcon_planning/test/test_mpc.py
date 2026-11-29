import math
import time

import numpy as np

from falcon_planning import mpc


def hairpin(step=0.5, radius=4.5, straight=15.0):
    """Straight, a 180 deg left hairpin of the given radius, straight back (world frame)."""
    pts = [(x, 0.0) for x in np.arange(0.0, straight, step)]
    for a in np.arange(0.0, math.pi, step / radius):
        pts.append((straight + radius * math.sin(a), radius * (1 - math.cos(a))))
    pts += [(x, 2 * radius) for x in np.arange(straight, -5.0, -step)]
    return np.array(pts)


def slalom(step=0.5, amp=1.5, wavelength=16.0, length=80.0):
    xs = np.arange(0.0, length, step)
    return np.stack([xs, amp * np.sin(2 * math.pi * xs / wavelength)], axis=1)


def drive(path_w, cfg, steps=600, dt=0.02, control_every=3, delay=0.1, v_cap=None):
    """Kinematic bicycle (mid-wheelbase point) driven by the MPC with an actuator delay.
    Returns the lateral distance to the path at every step and the solve times."""
    x, y, yaw, v = path_w[0, 0], path_w[0, 1], 0.0, 0.0
    # Error against the path densified to 2 cm (the 0.5 m vertices alone read up to 0.25 m).
    seg = np.hypot(*np.diff(path_w, axis=0).T)
    s_w = np.concatenate([[0.0], np.cumsum(seg)])
    s_f = np.arange(0.0, s_w[-1], 0.02)
    fine = np.stack([np.interp(s_f, s_w, path_w[:, 0]), np.interp(s_f, s_w, path_w[:, 1])], axis=1)
    queue = [(0.0, 0.0)] * max(1, int(round(delay / dt)))
    delta_cmd, speed_cmd = 0.0, 0.0
    errs, times = [], []
    for i in range(steps):
        if i % control_every == 0:
            c, s = math.cos(yaw), math.sin(yaw)
            rel = path_w - [x, y]
            base = np.stack([c * rel[:, 0] + s * rel[:, 1], -s * rel[:, 0] + c * rel[:, 1]], axis=1)
            ahead = base[int(np.argmin(np.hypot(*base.T))):]
            ahead = ahead[np.hypot(*ahead.T) < 30.0]
            t0 = time.perf_counter()
            r = mpc.solve(ahead, v, delta_cmd, cfg)
            times.append(time.perf_counter() - t0)
            delta_cmd = r.steering
            speed_cmd = min(r.speed, speed_cmd + cfg.a_max * dt * control_every)
            if v_cap is not None:
                speed_cmd = min(speed_cmd, v_cap)
        queue.append((delta_cmd, speed_cmd))
        delta, vset = queue.pop(0)
        v += max(-cfg.a_dec, min(cfg.a_max, (vset - v) / 0.3)) * dt
        beta = math.atan(0.5 * math.tan(delta))
        x += dt * v * math.cos(yaw + beta)
        y += dt * v * math.sin(yaw + beta)
        yaw += dt * v * math.cos(beta) * math.tan(delta) / cfg.wheelbase
        errs.append(float(np.min(np.hypot(fine[:, 0] - x, fine[:, 1] - y))))
        if np.hypot(x - path_w[-1, 0], y - path_w[-1, 1]) < 3.0:
            break
    return np.array(errs), np.array(times)


def test_straight_path_keeps_straight():
    path = np.stack([np.arange(0.0, 20.0, 0.5), np.zeros(40)], axis=1)
    r = mpc.solve(path, 3.0, 0.0, mpc.MpcConfig())
    assert r.ok
    assert abs(r.steering) < 1e-3
    assert abs(r.e_y) < 1e-6


def test_offset_steers_back_towards_the_path():
    path = np.stack([np.arange(0.0, 20.0, 0.5), np.full(40, 1.0)], axis=1)   # path 1 m to the left
    r = mpc.solve(path, 3.0, 0.0, mpc.MpcConfig())
    assert r.e_y < -0.9                      # the car is right of the path
    assert r.steering > 0.02                 # so it steers left


def test_corner_speed_and_steering_limit():
    cfg = mpc.MpcConfig(v_max=8.0, a_lat=4.0)
    path = hairpin()
    r = mpc.solve(path[30:] - path[30], 8.0, 0.0, cfg)   # the car at the start of the hairpin
    # The corner speed sqrt(a_lat R), plus the braking allowance over the ~1.5 m in which
    # the 2 m curvature window ramps up to the hairpin's curvature.
    assert r.speed < math.sqrt(4.0 * 4.5 + 2 * 4.0 * 1.5)
    assert r.speed < 8.0
    assert np.all(np.abs(r.deltas) <= cfg.delta_max + 1e-9)


def test_closed_loop_hairpin_at_the_steering_limit():
    cfg = mpc.MpcConfig(v_max=6.0, a_lat=4.0)
    errs, times = drive(hairpin(), cfg)
    assert errs.max() < 0.10, errs.max()
    assert np.percentile(times, 95) < 0.02


def test_closed_loop_slalom_at_speed():
    cfg = mpc.MpcConfig(v_max=8.0, a_lat=5.0)
    errs, _ = drive(slalom(), cfg, steps=1200)
    assert errs[100:].max() < 0.10, errs[100:].max()
    cfg = mpc.MpcConfig(v_max=10.0, a_lat=6.0)
    errs, _ = drive(slalom(amp=0.8, wavelength=20.0), cfg, steps=1200)
    assert errs[100:].max() < 0.10, errs[100:].max()


def test_accel_limit_follows_the_ads_dv_drive():
    cfg = mpc.MpcConfig()
    # 195 N m at the axle on a 0.254 m wheel, 300 kg, less 1.5 % rolling resistance.
    assert abs(mpc.accel_limit(0.0, cfg) - (195.0 / 0.254 - 0.015 * 300 * 9.81) / 300) < 1e-6
    # 5 kW is reached at 6.5 m/s; above it the limit falls with speed and reaches zero
    # near the 4000 rpm ceiling (30.4 m/s).
    assert mpc.accel_limit(6.0, cfg) > 2.3 and mpc.accel_limit(10.0, cfg) < 1.6
    assert mpc.accel_limit(29.0, cfg) > 0.0 and mpc.accel_limit(31.0, cfg) == 0.0
    assert mpc.accel_limit(10.0, mpc.MpcConfig(mass=0.0, a_max=3.0)) == 3.0


def test_end_speed_of_the_seen_path():
    assert mpc.end_speed(mpc.MpcConfig()) == 1.0                    # v_min
    assert mpc.end_speed(mpc.MpcConfig(v_end=2.0)) == 2.0
    # Full lock: R = 1.53 / tan(0.3665) = 3.99 m; at 4.5 m/s^2 that is 4.24 m/s.
    assert abs(mpc.end_speed(mpc.MpcConfig(v_end=-1.0, a_lat=5.0)) - math.sqrt(4.5 * 1.53 / math.tan(0.3665))) < 1e-9
