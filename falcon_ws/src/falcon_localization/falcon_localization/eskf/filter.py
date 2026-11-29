"""
Error-state extended Kalman filter (ESKF) for the Falcon car.

The filter keeps a nominal state x and a Gaussian error dx ~ N(0, P) around it.  The
IMU moves the nominal state forward; measurements estimate dx, which is added to x and
then reset to zero (Sola, "Quaternion kinematics for the error-state Kalman filter",
2017, sections 5 and 6).  Attitude errors are local: R_true = R Exp(dtheta).

Body frame: the IMU, x forward, y left, z up.  World frame: `odom`, which starts at the
car's first pose with gravity along -z.

Nominal state                         Error state (index)
  p    position of the IMU (m)          dp      0:3
  v    velocity, world frame (m/s)      dv      3:6
  R    attitude, body -> world          dtheta  6:9
  b_g  gyro bias (rad/s)                dbg     9:12
  b_a  accelerometer bias (m/s^2)       dba    12:15
  k    wheel scale: true speed = k *    dk     15
       speed from the nominal radius
  psi  yaw of odom in the GNSS          dpsi   16
       east/north/up frame (rad)
  t_g  odom origin in east/north/up     dtg    17:20
  p_c  position at the last lidar scan  dpc    20:23   (stochastic clone)
  R_c  attitude at the last lidar scan  dthc   23:26

The clone lets the filter use "motion between two scans" as a measurement: the
measurement links the current pose and the cloned pose, and both are states.
"""

import math

import numpy as np

from falcon_localization.eskf import so3

P_, V_, TH, BG, BA = slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12), slice(12, 15)
K_, PSI, TG, PC, THC = 15, 16, slice(17, 20), slice(20, 23), slice(23, 26)
N = 26
CORE = 15                       # rows/columns the IMU prediction changes
GRAVITY = np.array([0.0, 0.0, -9.80665])

# chi-square 99 % points for 1..6 degrees of freedom
CHI2_99 = {1: 6.635, 2: 9.210, 3: 11.345, 4: 13.277, 5: 15.086, 6: 16.812}

DEFAULTS = {
    # IMU noise densities.  The MTi-8 leaflet gives 0.003 deg/s/sqrt(Hz) and
    # 70 ug/sqrt(Hz); the filter uses larger values to cover vibration and model error
    # (the old planar EKF also used 0.05 m/s^2/sqrt(Hz)).
    'gyro_noise': 0.003 * math.pi / 180 * 3.0,       # rad/s/sqrt(Hz)
    'accel_noise': 0.05,                             # m/s^2/sqrt(Hz)
    'gyro_bias_walk': 3e-6,                          # rad/s/sqrt(s)
    'accel_bias_walk': 5e-4,                         # m/s^2/sqrt(s): lets a gravity offset
                                                     # go to the bias, not the wheel scale
    'wheel_scale_walk': 1e-5,                        # 1/sqrt(s)
    'psi_walk': 1e-6,                                # rad/sqrt(s)
    'tg_walk': 0.0,                                  # m/sqrt(s)
    # Initial spread.
    'init_pos_sigma': 1e-3, 'init_vel_sigma': 0.01, 'init_rp_sigma': math.radians(1.0),
    'init_yaw_sigma': 1e-4, 'init_bg_sigma': 0.005, 'init_ba_sigma': 0.05,
    'init_k_sigma': 0.02,
    # Smallest spread the still-IMU average may give the gyro bias at the start: the
    # MTi-8's in-run bias stability, 6 deg/h.
    'init_bg_floor': 6.0 * math.pi / 180 / 3600,     # rad/s
}


class Eskf:
    def __init__(self, **cfg):
        self.cfg = {**DEFAULTS, **cfg}
        c = self.cfg
        self.p, self.v = np.zeros(3), np.zeros(3)
        self.R = np.eye(3)
        self.bg, self.ba = np.zeros(3), np.zeros(3)
        self.k, self.psi, self.tg = 1.0, 0.0, np.zeros(3)
        self.pc, self.Rc = np.zeros(3), np.eye(3)
        self.clone_t = None
        self.t = None
        self.omega = np.zeros(3)        # last bias-corrected angular rate (body)
        self.acc = np.zeros(3)          # last bias-corrected specific force (body)
        self.gyro_raw = np.zeros(3)
        self.imu_dt = 0.005
        self.P = np.zeros((N, N))
        d = np.zeros(N)
        d[P_] = c['init_pos_sigma'] ** 2
        d[V_] = c['init_vel_sigma'] ** 2
        d[6:8] = c['init_rp_sigma'] ** 2
        d[8] = c['init_yaw_sigma'] ** 2
        d[BG] = c['init_bg_sigma'] ** 2
        d[BA] = c['init_ba_sigma'] ** 2
        d[K_] = c['init_k_sigma'] ** 2
        d[PSI] = 1e-6                   # replaced when the GNSS is aligned
        d[TG] = 1e-6
        self.P[np.diag_indices(N)] = d
        self.initialized = False

    # ------------------------------------------------------------------ #
    def initialize(self, t, accel_mean, gyro_mean, yaw=0.0, gyro_mean_sigma=None):
        """Start at rest: roll and pitch from gravity, gyro bias from the mean rate.

        `gyro_mean_sigma` is the standard error of that mean (sample spread / sqrt(n)).
        Given, it becomes the bias spread, so the filter trusts the still average as
        much as it deserves.  Left at init_bg_sigma (5e-3 rad/s, 50 times too wide in
        Gazebo), the first corner's wheel yaw rate moved the bias to -6e-4 rad/s, and
        the heading drifted 1.7 deg in one lap on an empty lot."""
        a = np.asarray(accel_mean, float)
        roll = math.atan2(a[1], a[2])
        pitch = math.atan2(-a[0], math.hypot(a[1], a[2]))
        self.R = so3.from_rpy(roll, pitch, yaw)
        self.bg = np.asarray(gyro_mean, float).copy()
        if gyro_mean_sigma is not None:
            s = np.maximum(np.asarray(gyro_mean_sigma, float), self.cfg['init_bg_floor'])
            self.P[BG, :] = 0.0
            self.P[:, BG] = 0.0
            self.P[BG, BG] = np.diag(s ** 2)
        self.t = t
        self.initialized = True
        self.clone()

    # ------------------------------------------------------------------ #
    def predict(self, t, gyro, accel):
        """Move the nominal state and the covariance to time t with one IMU sample."""
        gyro, accel = np.asarray(gyro, float), np.asarray(accel, float)
        self.gyro_raw = gyro
        if self.t is None:
            self.t = t
            return
        dt = t - self.t
        if dt <= 0.0:
            return
        if dt > 0.1:                    # a gap in the IMU: do not integrate through it
            dt = 0.1
        self.t = t
        self.imu_dt = dt
        w = gyro - self.bg
        a = accel - self.ba
        self.omega, self.acc = w, a
        R = self.R
        acc_w = R @ a + GRAVITY
        self.p = self.p + self.v * dt + 0.5 * acc_w * dt * dt
        self.v = self.v + acc_w * dt
        dR = so3.exp(w * dt)
        self.R = R @ dR

        # Error-state transition, core 15 x 15 block (Sola eq. 312, local angles).
        F = np.eye(CORE)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 6:9] = -R @ so3.skew(a) * dt
        F[3:6, 12:15] = -R * dt
        F[6:9, 6:9] = dR.T
        F[6:9, 9:12] = -np.eye(3) * dt
        P = self.P
        Pcc = F @ P[:CORE, :CORE] @ F.T
        Pco = F @ P[:CORE, CORE:]
        P[:CORE, :CORE] = Pcc
        P[:CORE, CORE:] = Pco
        P[CORE:, :CORE] = Pco.T
        c = self.cfg
        q = np.zeros(N)
        q[V_] = c['accel_noise'] ** 2 * dt
        q[TH] = c['gyro_noise'] ** 2 * dt
        q[BG] = c['gyro_bias_walk'] ** 2 * dt
        q[BA] = c['accel_bias_walk'] ** 2 * dt
        q[K_] = c['wheel_scale_walk'] ** 2 * dt
        q[PSI] = c['psi_walk'] ** 2 * dt
        q[TG] = c['tg_walk'] ** 2 * dt
        P[np.diag_indices(N)] += q

    # ------------------------------------------------------------------ #
    def update(self, r, H, Rm, gate=True, chi2=None, consider=None):
        """EKF update with innovation r, Jacobian H (m x N) and noise Rm.

        Returns (accepted, nis).  With gate=True the update is skipped when the
        normalised innovation squared is above the 99 % chi-square point (or `chi2`).
        `consider` lists states that this update may not change (a Schmidt-Kalman
        "consider" update): their uncertainty still enters S, and the Joseph form keeps
        P consistent, but their gain rows are zero.
        """
        r = np.atleast_1d(np.asarray(r, float))
        H = np.atleast_2d(H)
        Rm = np.atleast_2d(Rm)
        PHt = self.P @ H.T
        S = H @ PHt + Rm
        try:
            Sinv_r = np.linalg.solve(S, r)
        except np.linalg.LinAlgError:
            return False, float('inf')
        nis = float(r @ Sinv_r)
        limit = chi2 if chi2 is not None else CHI2_99.get(len(r), 3.0 * len(r))
        if gate and nis > limit:
            return False, nis
        K = np.linalg.solve(S, PHt.T).T            # P H^T S^-1 (S symmetric)
        if consider is not None:
            K[consider, :] = 0.0
        dx = K @ r
        IKH = np.eye(N) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self._inject(dx)
        return True, nis

    def _inject(self, dx):
        self.p = self.p + dx[P_]
        self.v = self.v + dx[V_]
        self.R = self.R @ so3.exp(dx[TH])
        self.bg = self.bg + dx[BG]
        self.ba = self.ba + dx[BA]
        self.omega = self.omega - dx[BG]     # keep the corrected rate and force in step
        self.acc = self.acc - dx[BA]
        self.k = self.k + dx[K_]
        self.psi = so3.wrap(self.psi + dx[PSI])
        self.tg = self.tg + dx[TG]
        self.pc = self.pc + dx[PC]
        self.Rc = self.Rc @ so3.exp(dx[THC])
        # Reset: the error is zero again, and the angle blocks of P rotate a little
        # (Sola eq. 287, G = I - [dtheta/2]x).
        G = np.eye(N)
        G[TH, TH] -= so3.skew(0.5 * dx[TH])
        G[THC, THC] -= so3.skew(0.5 * dx[THC])
        self.P = G @ self.P @ G.T

    # ------------------------------------------------------------------ #
    def clone(self):
        """Copy the current pose into the clone states, with its correlations."""
        self.pc, self.Rc = self.p.copy(), self.R.copy()
        self.clone_t = self.t
        P = self.P
        idx_src = list(range(0, 3)) + list(range(6, 9))
        idx_dst = list(range(20, 23)) + list(range(23, 26))
        P[idx_dst, :] = P[idx_src, :]
        P[:, idx_dst] = P[:, idx_src]
        P[np.ix_(idx_dst, idx_dst)] = P[np.ix_(idx_src, idx_src)]

    def renormalize(self):
        self.R = so3.orthonormalize(self.R)
        self.Rc = so3.orthonormalize(self.Rc)

    # ------------------------------------------------------------------ #
    def body_velocity(self):
        return self.R.T @ self.v

    def base_pose(self, imu_in_base):
        """Pose of base_footprint (the ground under the wheelbase middle) in odom."""
        return self.p - self.R @ np.asarray(imu_in_base, float), self.R
