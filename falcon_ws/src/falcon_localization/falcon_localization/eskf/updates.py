"""
Measurement updates of the ESKF.  Each function builds the innovation r = z - h(x), the
Jacobian H = dh/d(dx) and the noise R, then calls Eskf.update().

Lever arms are vectors from the IMU to the sensor in the body frame.  The car's
base_footprint is the ground under the wheelbase middle; `imu_in_base` is where the IMU
sits in it, so a point at b in base_footprint is at (b - imu_in_base) from the IMU.
"""

import math

import numpy as np

from falcon_localization.eskf import so3
from falcon_localization.eskf.filter import BG, K_, N, P_, PC, PSI, TG, TH, THC, V_

EZ = np.array([0.0, 0.0, 1.0])


def ackermann(delta, wheelbase, track):
    """Left and right road-wheel angles for a bicycle-model steer angle (left positive)."""
    if abs(delta) < 1e-6:
        return delta, delta
    r = wheelbase / math.tan(delta)
    return math.atan(wheelbase / (r - track / 2)), math.atan(wheelbase / (r + track / 2))


class Geometry:
    def __init__(self, wheelbase=1.53, track=1.20, wheel_radius=0.2525,
                 imu_in_base=(0.0, 0.0, 0.2525), track_rear=None):
        """`track` is the front track; `track_rear` defaults to it.  In a turn the gyro
        fixes the yaw rate, so the left-right wheel speed difference makes the wheel
        scale k observable, and a wrong track gives a wrong k (CARLA's Microlino: front
        1.19 m, rear 0.72 m; one average track moved k by 12 % in one corner)."""
        self.L, self.t, self.radius = float(wheelbase), float(track), float(wheel_radius)
        self.t_rear = self.t if track_rear is None or track_rear <= 0 else float(track_rear)
        self.imu = np.asarray(imu_in_base, float)
        lf = lr = self.L / 2
        h, hr = self.t / 2, self.t_rear / 2
        base = {'fl': (lf, h, 0.0), 'fr': (lf, -h, 0.0), 'rl': (-lr, hr, 0.0), 'rr': (-lr, -hr, 0.0)}
        self.wheel = {k: np.asarray(v) - self.imu for k, v in base.items()}
        self.rear_axle = np.array([-lr, 0.0, 0.0]) - self.imu

    def lever(self, point_in_base):
        return np.asarray(point_in_base, float) - self.imu


def _point_velocity(f, lever):
    """Velocity of a body point (body frame) and its Jacobian blocks."""
    vb = f.R.T @ f.v
    vp = vb + np.cross(f.omega, lever)
    # d vp / d dtheta = [vb]x ;  d vp / d dv = R^T ;  d vp / d dbg = [lever]x
    return vp, so3.skew(vb), f.R.T, so3.skew(lever)


# --------------------------------------------------------------------------- #
def wheel_model(f, geo, name, z, angle, cfg, ax):
    """(r, H, R) of one wheel speed z (m/s from the nominal radius) at road angle `angle`."""
    vp, d_th, d_v, d_bg = _point_velocity(f, geo.wheel[name])
    hdir = np.array([math.cos(angle), math.sin(angle), 0.0])
    s = float(hdir @ vp)
    H = np.zeros((1, N))
    H[0, TH] = hdir @ d_th / f.k
    H[0, V_] = hdir @ d_v / f.k
    H[0, BG] = hdir @ d_bg / f.k
    H[0, K_] = -s / (f.k * f.k)
    quant = (2 * math.pi * geo.radius / 60.0 * cfg.get('rpm_step', 1.0)) ** 2 / 12.0
    driven = name in ('rl', 'rr')                  # ADS-DV: rear-wheel drive
    slipping = (ax > 0.0 and driven) or ax < 0.0
    # A driven wheel always slips a little, even at constant speed, because it pushes
    # against drag and rolling resistance; the free-rolling fronts give the speed.
    rel = cfg['driven_wheel_sigma_rel'] if driven else cfg['wheel_sigma_rel']
    # Under hard acceleration even a free-rolling wheel lags the car a little (its own
    # inertia and tyre slip; 14 % at a 2.4 m/s^2 launch in CARLA), so it gets half the
    # slip noise of a wheel that can slip.
    k_slip = cfg['slip_sigma_per_accel'] * (1.0 if slipping else 0.5)
    sig2 = (cfg['wheel_sigma'] ** 2 + (rel * z) ** 2 + quant + (k_slip * abs(ax) * z) ** 2)
    return np.array([z - s / f.k]), H, np.array([[sig2]])


def wheels(f, geo, speeds, delta, cfg):
    """Four wheel speeds (m/s from the nominal radius, fl fr rl rr) and the steer angle.

    Each wheel is a scalar update with its own chi-square test, so a spinning or
    locked wheel is rejected on its own.  The car is rear-wheel drive: under throttle
    the rears get the slip noise and the fronts roll freely; under braking all four do.
    Returns a list of (wheel, accepted, nis).
    """
    d_l, d_r = ackermann(delta, geo.L, geo.t)
    angle = {'fl': d_l, 'fr': d_r, 'rl': 0.0, 'rr': 0.0}
    ax = float(f.acc[0] + f.R[2, 0] * 9.80665)       # forward acceleration, gravity removed
    out = []
    for name, z in zip(('fl', 'fr', 'rl', 'rr'), speeds):
        r, H, Rm = wheel_model(f, geo, name, float(z), angle[name], cfg, ax)
        # Under hard acceleration or braking the wheels may not change their own scale
        # k: there even free-rolling wheels lag the car, and k would soak that up (a
        # CARLA launch moved k by 4 % in 1.5 s).  In steady driving the wheels and the
        # IMU's centripetal acceleration do make k observable.
        hard = abs(ax) > cfg['scale_learn_max_accel']
        consider = ([K_] if hard else []) + _yaw_consider(cfg)
        ok, nis = f.update(r, H, Rm, gate=cfg.get('gate_wheels', True), consider=consider or None)
        out.append((name, ok, nis))
    return out


def nhc_model(f, geo, cfg):
    vp, d_th, d_v, d_bg = _point_velocity(f, geo.rear_axle)
    ay = abs(float(f.acc[1]))
    H = np.zeros((2, N))
    for i, row in enumerate((1, 2)):
        H[i, TH] = d_th[row]
        H[i, V_] = d_v[row]
        H[i, BG] = d_bg[row]
    sy = cfg['nhc_lateral_sigma'] + cfg['nhc_lateral_sigma_per_accel'] * ay
    return -vp[1:3], H, np.diag([sy ** 2, cfg['nhc_vertical_sigma'] ** 2])


def _yaw_consider(cfg):
    """Heading as a consider state of the vehicle-model updates (wheels, NHC).

    A body-velocity mismatch can be explained by a velocity error or by a heading error.
    When the IMU and the simple vehicle model disagree a little (CARLA's PhysX car: 7.7 %
    more lateral acceleration than r * v_x, real tyre slip), these updates turned the
    heading by 4 deg in one tight section.  The gyro measures heading change well, so
    these updates leave the heading alone; the lidar and the GNSS still correct it."""
    out = [8] if cfg.get('vehicle_model_keeps_yaw', False) else []
    return out + _position_consider(cfg)


POSE_ROWS = [0, 1, 2] + list(range(PC.start, THC.stop))


def _position_consider(cfg):
    """Position and the cloned pose as consider states of the velocity-level updates
    (wheels, NHC, ZUPT).

    These updates never measure a position.  They move it only through the correlation
    of position with velocity and wheel scale, which grows with the distance driven
    (p is the integral of k times the wheel speed).  On a CARLA lap every small change
    of k then moved the position by 1-2 cm per wheel update, so the odometry was no
    longer smooth.  With this rule the position changes only by integrating the
    corrected velocity, and by the lidar and GNSS updates, which do measure it."""
    return POSE_ROWS if cfg.get('vehicle_model_keeps_position', False) else []


def nhc(f, geo, cfg):
    """The rear axle does not slide sideways or move up and down (soft)."""
    r, H, Rm = nhc_model(f, geo, cfg)
    return f.update(r, H, Rm, gate=False, consider=_yaw_consider(cfg) or None)


def zupt(f, cfg):
    """At standstill: zero velocity, and the gyro reads its own bias."""
    H = np.zeros((6, N))
    H[0:3, V_] = np.eye(3)
    H[3:6, BG] = np.eye(3)
    r = np.concatenate([-f.v, f.gyro_raw - f.bg])
    gyro_var = cfg['gyro_noise_density'] ** 2 / max(f.imu_dt, 1e-3)
    Rm = np.diag([cfg['zupt_sigma'] ** 2] * 3 + [gyro_var] * 3)
    # Standstill says nothing about k.
    return f.update(r, H, Rm, gate=False, consider=[K_] + _position_consider(cfg))


# --------------------------------------------------------------------------- #
def gnss_velocity_model(f, lever, vel_enu, sigma):
    Rz = so3.rot_z(f.psi)
    v_ant = f.v + f.R @ np.cross(f.omega, lever)
    H = np.zeros((3, N))
    H[:, V_] = Rz
    H[:, TH] = -Rz @ f.R @ so3.skew(np.cross(f.omega, lever))
    H[:, BG] = Rz @ f.R @ so3.skew(lever)
    H[:, PSI] = Rz @ np.cross(EZ, v_ant)
    return np.asarray(vel_enu, float) - Rz @ v_ant, H, np.eye(3) * sigma ** 2


def gnss_velocity(f, lever, vel_enu, sigma):
    """GNSS Doppler velocity of the antenna in east/north/up."""
    return f.update(*gnss_velocity_model(f, lever, vel_enu, sigma))


def gnss_position_model(f, lever, pos_enu, sigma_h, sigma_v):
    Rz = so3.rot_z(f.psi)
    p_ant = f.p + f.R @ lever
    H = np.zeros((3, N))
    H[:, P_] = Rz
    H[:, TH] = -Rz @ f.R @ so3.skew(lever)
    H[:, PSI] = Rz @ np.cross(EZ, p_ant)
    H[:, TG] = np.eye(3)
    return (np.asarray(pos_enu, float) - (Rz @ p_ant + f.tg), H,
            np.diag([sigma_h ** 2, sigma_h ** 2, sigma_v ** 2]))


def gnss_position(f, lever, pos_enu, sigma_h, sigma_v):
    """GNSS antenna position in east/north/up (the global layer)."""
    return f.update(*gnss_position_model(f, lever, pos_enu, sigma_h, sigma_v))


def align_gnss(f, lever, pos_enu, vel_enu, sigma_h, min_speed=2.0):
    """Set psi and t_g from one fix once the car moves; returns True when aligned."""
    v_odom = f.v + f.R @ np.cross(f.omega, lever)
    if math.hypot(vel_enu[0], vel_enu[1]) < min_speed or math.hypot(v_odom[0], v_odom[1]) < min_speed:
        return False
    f.psi = so3.wrap(math.atan2(vel_enu[1], vel_enu[0]) - math.atan2(v_odom[1], v_odom[0]))
    p_ant = f.p + f.R @ lever
    f.tg = np.asarray(pos_enu, float) - so3.rot_z(f.psi) @ p_ant
    f.P[PSI, :] = 0.0
    f.P[:, PSI] = 0.0
    f.P[TG, :] = 0.0
    f.P[:, TG] = 0.0
    f.P[PSI, PSI] = math.radians(5.0) ** 2
    f.P[TG, TG] = np.eye(3) * (sigma_h ** 2 + 0.5 ** 2)
    return True


# --------------------------------------------------------------------------- #
def information_split(info, keep_sigma, rot_length=10.0, floor_sigma=0.01):
    """Directions of a 6x6 information matrix ([t; theta]) that are well measured.

    Rotation is scaled by `rot_length` (m per rad), so a rotation counts as the sideways
    error it causes at that distance and all six directions share one unit (m).  In
    those units the information is split into eigen-directions u_i with information
    lambda_i.  A direction is kept when its standard deviation 1/sqrt(lambda_i) is below
    `keep_sigma` (m).  Returns (V, sig, lam): the kept measurement rows are V.T @ x for
    x = [t; theta], with standard deviations sig (m, scaled units, floored at
    `floor_sigma` so the filter never trusts one scan match too much).
    """
    S = np.diag([1.0, 1.0, 1.0, rot_length, rot_length, rot_length])
    Sinv = np.linalg.inv(S)
    info_s = Sinv @ np.asarray(info, float) @ Sinv     # x' info x = u' info_s u, u = S x
    info_s = 0.5 * (info_s + info_s.T)
    lam, U = np.linalg.eigh(info_s)
    keep = lam > (1.0 / keep_sigma ** 2)
    V = S @ U[:, keep]                                # row i of V.T: u_i' S
    sig = np.maximum(1.0 / np.sqrt(lam[keep]), floor_sigma) if np.any(keep) else np.zeros(0)
    return V, sig, lam


def lidar_relative(f, dp, dR, info, cfg, dof_mask=None):
    """Motion between the cloned pose and now, from lidar odometry.

    dp: translation in the body frame at the clone (m); dR: rotation clone -> now;
    info: 6x6 information of the scan match in [t; theta] (t in the clone's frame,
    theta in the current frame), already scaled to m^-2 / rad^-2.  Only the
    well-measured directions are used (information_split), and the whole update passes
    a chi-square test against the IMU and wheel prediction.  dof_mask (6 bools) drops
    axes before the split, e.g. height, roll and pitch in Gazebo, where the lidar does
    not tilt with the simulated IMU.  Returns (accepted, nis, kept dims).
    """
    info = np.asarray(info, float)
    if dof_mask is not None:
        m = np.asarray(dof_mask, bool)
        # Marginalise the dropped axes out of the covariance (not the information).
        cov = np.linalg.pinv(info, rcond=1e-12)
        sub = np.linalg.pinv(cov[np.ix_(m, m)], rcond=1e-12)
        info = np.zeros((6, 6))
        info[np.ix_(m, m)] = sub
    V, sig, _ = information_split(info, cfg['lidar_keep_sigma'], cfg.get('lidar_rot_length', 10.0))
    if V.shape[1] == 0:
        return False, 0.0, 0
    r6, H6 = lidar_model(f, dp, dR)
    scale = cfg.get('lidar_sigma_scale', 1.0)
    ok, nis = f.update(V.T @ r6, V.T @ H6, np.diag((scale * sig) ** 2),
                       gate=cfg.get('gate_lidar', True))
    return ok, nis, V.shape[1]


def lidar_model(f, dp, dR):
    """Innovation [t; theta] (6,) and Jacobian (6 x N) of a clone -> now motion."""
    dRhat = f.Rc.T @ f.R
    hp = f.Rc.T @ (f.p - f.pc)
    rth = so3.log(dRhat.T @ np.asarray(dR, float))
    r6 = np.concatenate([np.asarray(dp, float) - hp, rth])
    # dR(x) = dRhat Exp(e) with e = dtheta - dRhat^T dtheta_c, and
    # Log(Exp(-e) Exp(rth)) ~ rth - Jl^-1(rth) e.
    J = so3.left_jacobian_inv(rth)
    H6 = np.zeros((6, N))
    H6[0:3, P_] = f.Rc.T
    H6[0:3, PC] = -f.Rc.T
    H6[0:3, THC] = so3.skew(hp)
    H6[3:6, TH] = J
    H6[3:6, THC] = -J @ dRhat.T
    return r6, H6
