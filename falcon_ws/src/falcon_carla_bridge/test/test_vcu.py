import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from falcon_carla_bridge.vcu import SteeringActuator, stereo_depth  # noqa: E402

DT = 0.00625           # the ADS-DV CARLA tick


def run(act, request, t_end, t0=0.0):
    t, out = t0, []
    while t <= t_end + 1e-9:
        out.append((t, act.step(request(t), t)))
        t += DT
    return np.array(out)


def test_step_request_waits_then_moves_at_the_rate_limit():
    act = SteeringActuator(delay=0.05, rate_deg=40.0, backlash_deg=0.0)
    r = run(act, lambda t: math.radians(20.0), 1.0)
    before = r[r[:, 0] < 0.05 - 1e-9, 1]
    assert np.all(before == 0.0)
    # 20 deg at 40 deg/s takes 0.5 s after the 0.05 s delay.
    i = np.searchsorted(r[:, 0], 0.30)
    rate = np.degrees(np.diff(r[i - 5:i + 5, 1])) / DT
    assert np.allclose(rate, 40.0, atol=0.5)
    assert abs(np.degrees(r[np.searchsorted(r[:, 0], 0.56), 1]) - 20.0) < 0.3
    assert abs(np.degrees(r[-1, 1]) - 20.0) < 1e-9


def test_backlash_holds_the_wheels_when_the_request_reverses_a_little():
    act = SteeringActuator(delay=0.0, rate_deg=1000.0, backlash_deg=0.9)
    run(act, lambda t: math.radians(10.0), 0.2)
    held = act.angle
    assert abs(math.degrees(held) - 9.1) < 1e-6           # pushed up, 0.9 deg behind
    run(act, lambda t: math.radians(9.5), 0.4, t0=0.2 + DT)
    assert act.angle == held                              # 0.5 deg back: inside the play
    run(act, lambda t: math.radians(5.0), 0.6, t0=0.4 + DT)
    assert abs(math.degrees(act.angle) - 5.9) < 1e-6


def test_stereo_depth_error_grows_with_the_square_of_the_range():
    rng = np.random.default_rng(1)
    f, b, sd = 448.0, 0.12, 0.2
    sig = []
    for z0 in (5.0, 10.0):
        errs = [stereo_depth(np.full((64, 64), z0), f, b, sd, rng)[::16, ::16] - z0 for _ in range(400)]
        sig.append(np.std(np.concatenate([e.ravel() for e in errs])))
    expect = [z0 * z0 * sd / (f * b) for z0 in (5.0, 10.0)]
    assert np.allclose(sig, expect, rtol=0.1)
    assert abs(sig[1] / sig[0] - 4.0) < 0.5


def test_stereo_depth_errs_per_block_and_drops_out_of_range():
    rng = np.random.default_rng(2)
    z = np.full((32, 48), 8.0, np.float32)
    z[0, 0], z[0, 1] = 0.1, 500.0
    d = stereo_depth(z, 448.0, 0.12, 0.2, rng, block=16)
    assert np.isnan(d[0, 0]) and np.isnan(d[0, 1])
    blk = d[1:16, 2:16]
    assert np.allclose(blk, blk[0, 0])                    # one draw per block
    assert d[20, 20] != d[1, 2]
