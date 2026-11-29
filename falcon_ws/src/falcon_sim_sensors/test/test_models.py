"""Sensor models (run: python3 -m pytest test/)."""
import math

import numpy as np

from falcon_sim_sensors import models

L, T = 1.53, 1.2


def test_straight_all_wheels_roll_at_body_speed():
    for s in models.wheel_speeds(4.0, 0.0, 0.0, 0.0, L, T, L / 2, L / 2):
        assert abs(s - 4.0) < 1e-12


def test_kinematic_turn_each_wheel_rolls_round_the_turn_centre():
    # No-slip turn: the turn centre lies on the rear axle line, R from its middle.
    delta, v_rear = math.radians(15.0), 3.0
    R = L / math.tan(delta)
    r = v_rear / R
    v_x = v_rear                          # body x speed is the same along the car
    v_y = r * L / 2                       # mid-wheelbase is L/2 ahead of the rear axle
    fl, fr, rl, rr = models.wheel_speeds(v_x, v_y, r, delta, L, T, L / 2, L / 2)
    assert abs(rl - r * (R - T / 2)) < 1e-9
    assert abs(rr - r * (R + T / 2)) < 1e-9
    assert abs(fl - r * math.hypot(R - T / 2, L)) < 1e-9
    assert abs(fr - r * math.hypot(R + T / 2, L)) < 1e-9


def test_rpm_quantization_is_one_rpm():
    v = 3.0
    rpm = models.to_rpm(v, 0.2525)
    assert abs(models.quantize(rpm, 1.0) - round(rpm)) < 1e-12
    assert abs(2 * math.pi * 0.2525 / 60 - 0.0264) < 1e-4      # 1 rpm in m/s


def test_imu_white_noise_matches_the_mti8_density():
    rate = 200.0
    imu = models.ImuModel(rate, np.random.default_rng(3), gyro_bias_stability=0.0,
                          accel_bias_stability=0.0)
    g = np.array([imu.sample((0, 0, 0), (0, 0, 0), 1 / rate)[0] for _ in range(20000)])
    expected = 0.003 * models.DEG * math.sqrt(rate)
    assert abs(g[:, 2].std() / expected - 1) < 0.03


def test_bias_stays_near_the_in_run_stability():
    sigma = 6.0 * models.DEG / 3600
    gm = models.GaussMarkov(sigma, 100.0, np.random.default_rng(0), size=2000)
    for _ in range(100):
        gm.step(1.0)
    assert abs(gm.value.std() / sigma - 1) < 0.1


# ------------------------------- slip, tilt, GNSS ------------------------------- #

def test_slip_rear_only_under_throttle_all_under_braking():
    m = models.SlipModel(np.random.default_rng(0), spin_rate=0.0, lock_rate=0.0)
    k = m.step(0.0, 0.01, 5.0)
    assert k[0] == 0.0 and k[1] == 0.0 and abs(k[2] - 0.05) < 1e-12 and abs(k[3] - 0.05) < 1e-12
    k = m.step(0.01, 0.01, -5.0)
    assert np.all(k < 0) and abs(k[0] + 0.04) < 1e-12


def test_slip_spin_event_is_bounded_and_ends():
    m = models.SlipModel(np.random.default_rng(1), spin_rate=1e6)
    peaks = [m.step(i * 0.01, 0.01, 4.0).max() for i in range(200)]
    assert max(peaks) <= 0.04 + 0.40 + 1e-9
    assert max(peaks) > 0.1


def test_tilt_level_car_reads_plain_gravity():
    omega, f = models.TiltModel.imu(0.0, 0.0, 0.0, 0.0, 0.3, 1.0, 0.5)
    assert omega == (0.0, 0.0, 0.3)
    assert f == (1.0, 0.5, models.G)


def test_tilt_braking_pitches_nose_down_and_leaks_gravity_forward():
    tm = models.TiltModel(pitch_per_g_deg=2.0, roll_per_g_deg=0.0, tau_s=1e-3)
    roll, pitch = tm.step(1.0, -models.G, 0.0, 0.0)          # 1 g braking, settled
    assert abs(pitch - math.radians(2.0)) < 1e-9 and abs(roll) < 1e-12
    _, f = models.TiltModel.imu(roll, pitch, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert abs(f[0] + models.G * math.sin(pitch)) < 1e-12     # reads as extra braking


def test_tilt_uphill_slope_raises_the_nose():
    tm = models.TiltModel(pitch_per_g_deg=0.0, roll_per_g_deg=0.0, grade=(0.02, 0.0))
    roll, pitch = tm.step(0.01, 0.0, 0.0, 0.0)               # heading east, uphill
    assert pitch < 0 and abs(pitch + math.atan(0.02)) < 1e-12 and abs(roll) < 1e-12
    roll, pitch = tm.step(0.01, 0.0, 0.0, math.pi / 2)        # heading north: slope across
    assert abs(roll - math.atan(-0.02)) < 1e-9


def test_enu_lla_round_trip():
    origin = (52.0786, -1.0169, 150.0)
    for e, n, u in [(0, 0, 0), (120.5, -80.25, 1.2), (-300, 250, -3)]:
        lat, lon, h = models.enu_to_lla(e, n, u, origin)
        e2, n2, u2 = models.lla_to_enu(lat, lon, h, origin)
        assert abs(e2 - e) < 1e-6 and abs(n2 - n) < 1e-6 and abs(u2 - u) < 1e-9
    lat, _, _ = models.enu_to_lla(0, 111_250, 0, origin)      # about 1 deg of latitude
    assert abs(lat - origin[0] - 1.0) < 0.01


def test_gnss_off_gives_nothing_and_outage_drops_epochs():
    assert models.GnssModel('off', np.random.default_rng(0)).sample(1.0, (0, 0, 0), (0, 0, 0)) is None
    g = models.GnssModel('single', np.random.default_rng(0), outages=[(5.0, 6.0)])
    assert g.sample(4.9, (0, 0, 0), (0, 0, 0)) is not None
    assert g.sample(5.5, (0, 0, 0), (0, 0, 0)) is None


def test_gnss_single_error_size_and_rtk_reaches_fixed():
    g = models.GnssModel('single', np.random.default_rng(4), multipath_rate=0.0)
    err = [np.linalg.norm(g.sample(i * 0.1, (0, 0, 0), (0, 0, 0))[0][:2]) for i in range(3000)]
    assert 0.1 < np.mean(err) < 4.0
    g = models.GnssModel('rtk', np.random.default_rng(5), correction_drop_rate=0.0)
    types = [g.sample(i * 0.1, (0, 0, 0), (0, 0, 0))[2] for i in range(6000)]
    assert types[0] == 'single' and 'fixed' in types
    fixed_err = [np.linalg.norm(g.sample(600 + i * 0.1, (0, 0, 0), (0, 0, 0))[0][:2])
                 for i in range(50) if g.fix == 'fixed']
    assert not fixed_err or max(fixed_err) < 0.2
