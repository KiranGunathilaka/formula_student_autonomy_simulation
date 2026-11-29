"""
Model predictive path following (no ROS imports, so it can be tested offline).

The controller follows the planner's centreline with a kinematic bicycle model.  At
every control step it:

  1. resamples the path (in base_footprint, x forward, y left) at `ds` and finds its
     heading and signed curvature over a window of about 2 m, because the planner's
     0.5 m centreline is jittery;
  2. moves the car forward over the actuator delay with the last command, so the new
     command fits the moment it acts;
  3. finds the car's lateral error e_y (left of the path is positive) and heading
     error e_psi against the closest path point;
  4. predicts the speed over the horizon: the car accelerates as hard as its motor
     allows (accel_limit: 195 N m at the axle up to 5 kW, less rolling resistance and
     drag) and must be able to brake at `a_dec` for every corner ahead (lateral
     acceleration at most `a_lat`) and for the end of the seen path.  The speed it
     sends is the allowed speed `speed_lead` s ahead, so the car's speed loop starts
     braking early enough;
  5. linearises the error dynamics around the path's own steering, delta_ff =
     atan(L kappa), at each predicted point:

        e_y[k+1]   = e_y[k] + dt v_k (e_psi[k] + l_r / L (tan delta_ff + c_k (delta_k - delta_ff)))
        e_psi[k+1] = e_psi[k] + dt v_k / L c_k (delta_k - delta_ff,k),   c_k = 1 / cos^2 delta_ff

     (l_r / L tan delta is the slip angle of the mid-wheelbase point that the car
     tracks);
  6. solves for the N steering angles that minimise

        sum_k q_y e_y^2 + q_psi e_psi^2 + r_rate (delta_k - delta_{k-1})^2 + r_ff (delta_k - delta_ff,k)^2

     with |delta_k| <= delta_max.  The errors are linear in the steering angles, so
     this is a bounded linear least-squares problem (scipy's lsq_linear, BVLS).

Only the first steering angle is sent; the next step solves again from the new pose.
"""

import math
from dataclasses import dataclass

import numpy as np
from scipy.optimize import lsq_linear


@dataclass
class MpcConfig:
    wheelbase: float = 1.53         # m (ADS-DV)
    l_r: float = 0.765              # m, rear axle to base_footprint (mid-wheelbase)
    horizon: int = 25               # steps
    dt: float = 0.06                # s per step (horizon 1.5 s)
    delta_max: float = 0.3665       # rad, ADS-DV AI steering limit (21 deg)
    delay: float = 0.1              # s, actuator delay to predict over
    q_y: float = 10.0               # 1/m^2
    q_psi: float = 3.0              # 1/rad^2
    q_terminal: float = 5.0         # factor on the last step's error weights
    r_rate: float = 100.0           # 1/rad^2 per step change
    r_ff: float = 0.5               # 1/rad^2 off the path's own steering
    ds: float = 0.25                # m, path resampling
    smooth_m: float = 1.0           # m, half window for heading and curvature
    v_max: float = 6.0              # m/s
    v_min: float = 1.0              # m/s, floor of the corner limit
    a_lat: float = 4.0              # m/s^2, lateral acceleration limit
    a_max: float = 3.0              # m/s^2
    a_dec: float = 4.0              # m/s^2, braking planned for corners and the path end
    v_end: float = None             # m/s at the end of the seen path (None: v_min; < 0: the
                                    # speed of a full-lock corner, see end_speed)
    speed_lead: float = 0.4         # s: send the speed allowed this far ahead, because the
                                    # car's speed loop brakes later than the plan assumes
    a_lat_tight: float = 4.5        # m/s^2, lateral limit in corners near the steering limit
    tight_fraction: float = 0.6     # a corner is tight above this share of the full-lock curvature
    # The car's drive limits (FS-AI ADS-DV specification, section 2, and the 2026 HiL
    # vehicle file).  mass <= 0: a constant a_max instead (the controller before them).
    mass: float = 300.0             # kg
    wheel_radius: float = 0.254     # m, loaded 225/45 R13
    axle_torque_max: float = 195.0  # N m: 55.7 N m motor x 3.5 belt (the CAN request limit)
    power_max: float = 5000.0       # W, maximum electrical power, taken as power at the wheels
    rolling_coeff: float = 0.015
    drag_area: float = 0.229        # m^2, Cd A (HiL: 0.49 m^2 x 0.467)
    air_density: float = 1.2        # kg/m^3


def accel_limit(v, cfg):
    """Largest forward acceleration (m/s^2) at speed v (m/s): the motor's torque limit up
    to the speed where 5 kW is reached (6.5 m/s), then constant power, less rolling
    resistance and drag.  With cfg.mass <= 0 it is the constant cfg.a_max."""
    if cfg.mass <= 0.0:
        return cfg.a_max
    v = max(float(v), 0.0)
    drive = min(cfg.axle_torque_max / cfg.wheel_radius, cfg.power_max / max(v, 0.1))
    resist = cfg.rolling_coeff * cfg.mass * 9.81 + 0.5 * cfg.air_density * cfg.drag_area * v * v
    return max(0.0, (drive - resist) / cfg.mass)


@dataclass
class MpcResult:
    steering: float                 # rad, first steering angle
    speed: float                    # m/s, allowed speed at the car's point of the path
    e_y: float                      # m, lateral error after the delay
    e_psi: float                    # rad, heading error after the delay
    predicted: np.ndarray           # (N+1, 2) predicted path of the car, base frame
    deltas: np.ndarray              # (N,) planned steering angles
    ok: bool


def path_geometry(path, ds=0.25, smooth_m=1.0):
    """Resample `path` (M, 2) every `ds` m.  Returns s, xy (n, 2), heading, signed curvature."""
    path = np.asarray(path, dtype=float)
    seg = np.hypot(*np.diff(path, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-6])
    path = path[keep]
    if len(path) < 2:
        return None
    s_in = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(path, axis=0).T))])
    n = max(2, int(s_in[-1] / ds) + 1)
    s = np.linspace(0.0, s_in[-1], n)
    xy = np.stack([np.interp(s, s_in, path[:, 0]), np.interp(s, s_in, path[:, 1])], axis=1)
    w = max(1, int(round(smooth_m / max(s[1] - s[0], 1e-6))))
    i = np.arange(n)
    lo, hi = np.clip(i - w, 0, n - 1), np.clip(i + w, 0, n - 1)
    d = xy[hi] - xy[lo]
    heading = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    kappa = (heading[hi] - heading[lo]) / np.maximum(s[hi] - s[lo], 1e-6)
    return s, xy, heading, kappa


def speed_limits(kappa, s, v_max, v_min, a_lat, a_dec, v_end, kappa_tight=None, a_lat_tight=None):
    """Allowed speed at each path point: corner limits, braked back at a_dec.

    In corners tighter than kappa_tight the lateral limit is at most a_lat_tight: near
    full lock the tyres' slip angles leave no steering to spare (at 6.5 m/s^2 the
    ADS-DV ran a 4.75 m hairpin at full lock on a 6 m radius)."""
    vc = np.full(len(s), float(v_max))
    bend = np.abs(kappa) > 1e-6
    if a_lat > 0.0:
        a = np.full(len(s), float(a_lat))
        if kappa_tight is not None and a_lat_tight is not None:
            a[np.abs(kappa) > kappa_tight] = min(a_lat, a_lat_tight)
        vc[bend] = np.minimum(v_max, np.sqrt(a[bend] / np.abs(kappa[bend])))
    vc = np.maximum(vc, v_min)
    vc[-1] = min(vc[-1], v_end)
    out = vc.copy()
    for j in range(len(s) - 2, -1, -1):
        out[j] = min(out[j], math.sqrt(out[j + 1] ** 2 + 2.0 * a_dec * (s[j + 1] - s[j])))
    return out


def end_speed(cfg):
    """Speed (m/s) the car must be able to slow to at the end of the seen path.

    v_end < 0: the speed of a corner at full lock, sqrt(a_lat_tight * L / tan(delta_max)).
    The unseen track cannot hold a tighter corner than the car can steer, so slowing to
    that speed by the end of the path is enough; slowing to v_min held the straights
    below 10 m/s with the camera's 15 m colour range."""
    if cfg.v_end is None:
        return cfg.v_min
    if cfg.v_end < 0.0:
        return math.sqrt(min(cfg.a_lat, cfg.a_lat_tight) * cfg.wheelbase / math.tan(cfg.delta_max))
    return cfg.v_end


def _predict_delay(v, delta, cfg):
    """Pose (x, y, yaw) of base_footprint after `cfg.delay` s with speed v and steering delta."""
    x = y = yaw = 0.0
    steps = max(1, int(math.ceil(cfg.delay / 0.02))) if cfg.delay > 0 else 0
    if steps == 0:
        return x, y, yaw
    h = cfg.delay / steps
    beta = math.atan(cfg.l_r / cfg.wheelbase * math.tan(delta))
    for _ in range(steps):
        x += h * v * math.cos(yaw + beta)
        y += h * v * math.sin(yaw + beta)
        yaw += h * v * math.cos(beta) * math.tan(delta) / cfg.wheelbase
    return x, y, yaw


def solve(path, v_now, delta_prev, cfg: MpcConfig):
    """One MPC step.  path: (M, 2) in base_footprint; v_now: forward speed (m/s);
    delta_prev: steering angle sent last (rad).  Returns an MpcResult."""
    geo = path_geometry(path, cfg.ds, cfg.smooth_m)
    if geo is None:
        return MpcResult(0.0, 0.0, 0.0, 0.0, np.zeros((1, 2)), np.zeros(0), False)
    s, xy, heading, kappa = geo
    v_end = end_speed(cfg)
    v_allow = speed_limits(kappa, s, cfg.v_max, cfg.v_min, cfg.a_lat, cfg.a_dec, v_end,
                           cfg.tight_fraction * math.tan(cfg.delta_max) / cfg.wheelbase, cfg.a_lat_tight)

    # 2-3. Errors after the delay, against the closest path point.
    v0 = max(0.0, float(v_now))
    px, py, pyaw = _predict_delay(v0, delta_prev, cfg)
    i0 = int(np.argmin(np.hypot(xy[:, 0] - px, xy[:, 1] - py)))
    nx, ny = -math.sin(heading[i0]), math.cos(heading[i0])
    e_y0 = (px - xy[i0, 0]) * nx + (py - xy[i0, 1]) * ny
    e_psi0 = (pyaw - heading[i0] + math.pi) % (2 * math.pi) - math.pi
    s0 = s[i0]
    # The speed command leads the plan: the allowed speed where the car will be after
    # `speed_lead` s.  The car's speed loop does not reach the planned braking at once,
    # and without the lead it entered a hairpin 1.5 m/s too fast at 8 m/s.
    speed_cmd = float(min(v_allow[i0], np.interp(s0 + max(v0, 0.5) * cfg.speed_lead, s, v_allow)))

    # 4. Speed and path position over the horizon (beyond the path end: straight on).
    N, dt, L = cfg.horizon, cfg.dt, cfg.wheelbase
    v = np.empty(N)
    sk = np.empty(N)
    vk, sc = max(v0, 0.5), s0
    for k in range(N):
        sk[k], v[k] = sc, vk
        lim = float(np.interp(sc, s, v_allow, right=v_allow[-1]))
        vk = min(lim, vk + accel_limit(vk, cfg) * dt) if lim >= vk else max(lim, vk - cfg.a_dec * dt)
        vk = max(vk, 0.5)
        sc += v[k] * dt
    kap = np.interp(sk, s, kappa, right=0.0)
    d_ff = np.arctan(L * kap)
    c = 1.0 / np.cos(d_ff) ** 2
    lr = cfg.l_r / L

    # 5. Condensed error dynamics: x_k = S_k delta + s_k.
    S = np.zeros((2, N))
    sv = np.array([e_y0, e_psi0])
    Ss, ss = [], []
    for k in range(N):
        A = np.array([[1.0, dt * v[k]], [0.0, 1.0]])
        B = np.array([dt * v[k] * lr * c[k], dt * v[k] * c[k] / L])
        aff = np.array([dt * v[k] * lr * (math.tan(d_ff[k]) - c[k] * d_ff[k]), -dt * v[k] * c[k] / L * d_ff[k]])
        S = A @ S
        S[:, k] += B
        sv = A @ sv + aff
        Ss.append(S.copy())
        ss.append(sv.copy())

    # 6. Bounded least squares over the N steering angles.
    rows, rhs = [], []
    for k in range(N):
        wt = cfg.q_terminal if k == N - 1 else 1.0
        for j, q in ((0, cfg.q_y), (1, cfg.q_psi)):
            w = math.sqrt(q * wt)
            rows.append(w * Ss[k][j])
            rhs.append(-w * ss[k][j])
    wr = math.sqrt(cfg.r_rate)
    for k in range(N):
        r = np.zeros(N)
        r[k] = wr
        if k > 0:
            r[k - 1] = -wr
            rhs.append(0.0)
        else:
            rhs.append(wr * delta_prev)
        rows.append(r)
    wf = math.sqrt(cfg.r_ff)
    for k in range(N):
        r = np.zeros(N)
        r[k] = wf
        rows.append(r)
        rhs.append(wf * d_ff[k])
    M, b = np.array(rows), np.array(rhs)
    sol = lsq_linear(M, b, bounds=(-cfg.delta_max, cfg.delta_max), method='bvls')
    deltas = np.clip(sol.x, -cfg.delta_max, cfg.delta_max)

    # Predicted path of the car, for display.
    pred = [(px, py)]
    for k in range(N):
        x = Ss[k] @ deltas + ss[k]
        sn = sk[k] + v[k] * dt
        hx = float(np.interp(sn, s, heading, right=heading[-1]))
        bx = float(np.interp(sn, s, xy[:, 0], right=xy[-1, 0] + (sn - s[-1]) * math.cos(heading[-1])))
        by = float(np.interp(sn, s, xy[:, 1], right=xy[-1, 1] + (sn - s[-1]) * math.sin(heading[-1])))
        pred.append((bx - math.sin(hx) * x[0], by + math.cos(hx) * x[0]))
    return MpcResult(float(deltas[0]), speed_cmd, float(e_y0), float(e_psi0), np.array(pred), deltas,
                     bool(sol.success))
