"""
Runs the ESKF on time-stamped events, in time order, for the ROS node and the bag replay.

Events (tuples, time first):
  ('imu', t, gyro (3,), accel (3,))
  ('wheels', t, speeds (4,) m/s from the nominal radius fl fr rl rr, steer angle (rad))
  ('gnss', t, pos_enu (3,), vel_enu (3,), sigma_h, sigma_v, sigma_vel)
  ('lidar', t, t_prev, dp (3,), dR (3, 3), info (6, 6))

Lidar odometry and GNSS arrive late (processing and receiver delay).  With lag > 0 the
engine holds every event for `lag` seconds and then runs them in stamp order, so a late
measurement still lands at its own time.  The published state is the lagged filter state
moved forward with the IMU samples that are already in (`output()`), so consumers see no
extra delay.  Before each measurement the filter is moved to the measurement's own time
by holding the last IMU sample (zero-order hold).

The engine also starts the filter: it averages `init_samples` IMU samples (the car must
stand still at the start, as it does on the grid) for roll, pitch and the gyro bias.
"""

import heapq
import itertools
import math

import numpy as np

from falcon_localization.eskf import so3, updates
from falcon_localization.eskf.filter import DEFAULTS as FILTER_DEFAULTS, Eskf

DEFAULTS = {
    'wheel_sigma': 0.02, 'wheel_sigma_rel': 0.01, 'driven_wheel_sigma_rel': 0.03,
    'slip_sigma_per_accel': 0.012,
    'rpm_step': 1.0, 'gate_wheels': True,
    'nhc_lateral_sigma': 0.10, 'nhc_lateral_sigma_per_accel': 0.05, 'nhc_vertical_sigma': 0.05,
    'zupt_sigma': 0.01, 'gyro_noise_density': 0.003 * math.pi / 180,
    'use_gnss_velocity': True, 'use_gnss_position': False,
    'gnss_lever_base': [0.463, 0.068, 0.477], 'gnss_vel_sigma_floor': 0.05,
    'use_lidar': True, 'lidar_mode': 'split', 'lidar_keep_sigma': 0.05,
    'lidar_rot_length': 10.0, 'lidar_sigma_scale': 1.0, 'gate_lidar': True,
    'lidar_dof_mask': None, 'lidar_fixed_sigma': [0.05, 0.05, 0.05, 0.005, 0.005, 0.005],
    'init_samples': 100,
    'moving_start_speed': 0.05,      # m/s: a wheel faster than this means the car is moving
    'wheel_reset_s': 0.3,            # s with every wheel rejected before a velocity reset
    'still_gyro': 0.02, 'still_accel': 0.15,   # rad/s, m/s^2: the IMU looks still
    'scale_learn_max_accel': 0.5,    # m/s^2: wheels update the scale k only below this
    # Wheels, NHC and ZUPT may not move the position or the cloned pose (they measure
    # velocity; see updates._position_consider).
    'vehicle_model_keeps_position': True,
    # Extra factor on the scan match's information, on top of the lidar odometry's own
    # info_scale (for what-if replays of a recalibrated scale; 1 = as recorded).
    'lidar_info_scale': 1.0,
    # Soft reset of the published pose: a correction that moves the pose (for example
    # when a corner makes the wheel scale observable and the filter corrects the
    # position error tied to it) reaches the published pose over this time constant (s),
    # so the odom frame stays smooth (REP 105).  The filter state itself is exact.  0 = off.
    'soft_reset_tau': 1.0,
}


class Engine:
    def __init__(self, geometry=None, lag=0.0, **cfg):
        self.geo = geometry or updates.Geometry()
        self.lag = float(lag)
        fkeys = set(FILTER_DEFAULTS)
        self.cfg = {**DEFAULTS, **{k: v for k, v in cfg.items() if k not in fkeys}}
        self.f = Eskf(**{k: v for k, v in cfg.items() if k in fkeys})
        self._heap = []
        self._seq = itertools.count()
        self._init = []
        self._last_imu = None
        self._pending_imu = []           # IMU samples pushed but not yet run (for output)
        self.gnss_aligned = False
        self.gnss_lever = self.geo.lever(self.cfg['gnss_lever_base'])
        self.stats = {k: [0, 0] for k in ('wheel', 'nhc', 'zupt', 'gnss_vel', 'gnss_pos', 'lidar')}
        self.last_nis = {}
        self.log = None                  # set to a list to keep per-measurement records
        self.moving_start = False
        self._still_est = None
        self.resets = 0
        self._wheel_reject_since = None
        self._init_still = False
        self.e_xy = np.zeros(2)          # published minus filter pose (soft reset)
        self.e_yaw = 0.0

    # ------------------------------------------------------------------ #
    def push(self, event):
        heapq.heappush(self._heap, (event[1], next(self._seq), event))
        if event[0] == 'imu':
            self._pending_imu.append(event)

    def process(self, now=None):
        """Run every held event older than now - lag (all of them when now is None)."""
        limit = math.inf if now is None else now - self.lag
        n = 0
        while self._heap and self._heap[0][0] <= limit:
            _, _, ev = heapq.heappop(self._heap)
            self._dispatch(ev)
            n += 1
        if self.f.t is not None:
            self._pending_imu = [e for e in self._pending_imu if e[1] > self.f.t]
        return n

    # ------------------------------------------------------------------ #
    def _record(self, kind, t, ok, nis, extra=None):
        s = self.stats[kind]
        s[0 if ok else 1] += 1
        self.last_nis[kind] = nis
        if self.log is not None:
            self.log.append((kind, t, bool(ok), float(nis), extra))

    def _propagate_to(self, t):
        if self._last_imu is not None and self.f.t is not None and t > self.f.t:
            self.f.predict(t, self._last_imu[0], self._last_imu[1])

    def _dispatch(self, ev):
        kind, t = ev[0], ev[1]
        f, c = self.f, self.cfg
        if kind == 'imu':
            gyro, accel = np.asarray(ev[2], float), np.asarray(ev[3], float)
            self._last_imu = (gyro, accel)
            if not f.initialized:
                self._init.append((gyro, accel))
                if len(self._init) >= c['init_samples']:
                    G_ = np.array([s[0] for s in self._init])
                    A_ = np.array([s[1] for s in self._init])
                    # Still only if the IMU itself looks still: a car that has started to
                    # roll reads 0 rpm below 0.026 m/s, but its accelerometer already
                    # shows the launch (2.3 m/s^2 in a CARLA run gave a 3.4 deg pitch).
                    still = (np.max(np.linalg.norm(G_, axis=1)) < c['still_gyro']
                             and abs(np.linalg.norm(A_.mean(axis=0)) - 9.80665) < c['still_accel']
                             and np.max(A_.std(axis=0)) < c['still_accel'])
                    if still:
                        f.initialize(t, A_.mean(axis=0), G_.mean(axis=0),
                                     gyro_mean_sigma=G_.std(axis=0) / math.sqrt(len(G_)))
                    else:
                        del self._init[:len(self._init) // 2]
                # Remember the last quarter-second in which the IMU looked still: a
                # moving start then takes roll, pitch and the gyro bias from it (a car on
                # the grid has a static rake; 0.35 deg reads as 0.06 m/s^2 of push).
                if len(self._init) >= 50 and len(self._init) % 10 == 0:
                    G_ = np.array([s[0] for s in self._init[-50:]])
                    A_ = np.array([s[1] for s in self._init[-50:]])
                    if (np.max(np.linalg.norm(G_, axis=1)) < c['still_gyro']
                            and abs(np.linalg.norm(A_.mean(axis=0)) - 9.80665) < c['still_accel']
                            and np.max(A_.std(axis=0)) < c['still_accel']):
                        self._still_est = (A_.mean(axis=0), G_.mean(axis=0),
                                           G_.std(axis=0) / math.sqrt(len(G_)))
                return
            t_prev = f.t
            f.predict(t, gyro, accel)
            tau = c['soft_reset_tau']
            if tau > 0 and t_prev is not None and t > t_prev:
                k = math.exp(-(t - t_prev) / tau)
                self.e_xy *= k
                self.e_yaw *= k
            return
        if not f.initialized:
            # The static start needs the car still.  If a wheel already turns, the IMU
            # average would read the acceleration as gravity (a 5 m/s^2 launch looks like
            # a 28 deg pitch), so start now: level, at the wheel speed, with wide spreads.
            if kind == 'wheels' and np.max(ev[2]) > c['moving_start_speed']:
                self._moving_start(t, float(np.mean(ev[2])))
            else:
                if kind == 'wheels':
                    self._init_still = True
                return
        self._propagate_to(t)
        pb0, yaw0 = self._base_xy_yaw()
        if kind == 'wheels':
            speeds, delta = np.asarray(ev[2], float), float(ev[3])
            if np.all(speeds == 0.0):
                ok, nis = updates.zupt(f, c)
                self._record('zupt', t, ok, nis)
            else:
                res = updates.wheels(f, self.geo, speeds, delta, c)
                for name, ok, nis in res:
                    self._record('wheel', t, ok, nis, name)
                # If no wheel passes its test for wheel_reset_s, the filter itself is off
                # (a real sensor glitch can do this too) and the test would lock the wheels
                # out for good.  Reset the velocity from the free-rolling front wheels.
                if any(ok for _, ok, _ in res):
                    self._wheel_reject_since = None
                elif self._wheel_reject_since is None:
                    self._wheel_reject_since = t
                elif t - self._wheel_reject_since > c['wheel_reset_s']:
                    self._velocity_reset(t, float(np.mean(speeds[:2])) * f.k)
                ok, nis = updates.nhc(f, self.geo, c)
                self._record('nhc', t, ok, nis)
        elif kind == 'gnss':
            pos, vel, sh, sv, svel = ev[2], ev[3], ev[4], ev[5], ev[6]
            if not self.gnss_aligned:
                self.gnss_aligned = updates.align_gnss(f, self.gnss_lever, pos, vel, sh)
                return
            if c['use_gnss_velocity']:
                ok, nis = updates.gnss_velocity(f, self.gnss_lever, vel,
                                                max(svel, c['gnss_vel_sigma_floor']))
                self._record('gnss_vel', t, ok, nis)
            if c['use_gnss_position']:
                ok, nis = updates.gnss_position(f, self.gnss_lever, pos, sh, sv)
                self._record('gnss_pos', t, ok, nis)
        elif kind == 'lidar':
            t_prev, dp, dR, info = ev[2], ev[3], ev[4], ev[5]
            if c['use_lidar'] and f.clone_t is not None and abs(f.clone_t - t_prev) < 2e-3:
                if c['lidar_mode'] == 'fixed':
                    info = np.diag(1.0 / np.asarray(c['lidar_fixed_sigma'], float) ** 2)
                    cfg = {**c, 'lidar_keep_sigma': 1e9}
                else:
                    cfg = c
                    info = np.asarray(info, float) * c['lidar_info_scale']
                ok, nis, dims = updates.lidar_relative(f, dp, dR, info, cfg, c['lidar_dof_mask'])
                self._record('lidar', t, ok, nis, dims)
            f.clone()
            f.renormalize()
        if c['soft_reset_tau'] > 0:
            pb1, yaw1 = self._base_xy_yaw()
            self.e_xy -= pb1 - pb0
            self.e_yaw = so3.wrap(self.e_yaw - so3.wrap(yaw1 - yaw0))

    def _velocity_reset(self, t, speed):
        f = self.f
        f.v = f.R @ np.array([speed, 0.0, 0.0])
        f.P[3:6, :] = 0.0
        f.P[:, 3:6] = 0.0
        f.P[3:6, 3:6] = np.eye(3) * 0.5 ** 2
        self._wheel_reject_since = None
        self.resets += 1
        if self.log is not None:
            self.log.append(('reset', t, True, 0.0, None))

    def _moving_start(self, t, speed):
        f, c = self.f, self.cfg
        if self._still_est is not None:
            a, g, gs = self._still_est
            f.initialize(t, a, g, gyro_mean_sigma=gs)
        else:
            f.initialize(t, [0.0, 0.0, 9.80665], np.zeros(3))
        f.v = f.R @ np.array([speed, 0.0, 0.0])
        f.P[3:6, 3:6] = np.eye(3) * 0.3 ** 2
        if self._still_est is None:
            f.P[6, 6] = f.P[7, 7] = np.radians(5.0) ** 2
            f.P[9:12, 9:12] = np.eye(3) * 0.01 ** 2
        f.clone()
        self.moving_start = True

    def _base_xy_yaw(self):
        pb, R = self.f.base_pose(self.geo.imu)
        return pb[:2].copy(), so3.yaw(R)

    # ------------------------------------------------------------------ #
    def output(self):
        """(t, p, v, R, omega) of the IMU, moved forward with the IMU samples already in."""
        f = self.f
        if not f.initialized:
            return None
        t, p, v, R = f.t, f.p.copy(), f.v.copy(), f.R.copy()
        w = f.omega
        for ev in sorted(self._pending_imu, key=lambda e: e[1]):
            dt = ev[1] - t
            if dt <= 0.0:
                continue
            w = np.asarray(ev[2], float) - f.bg
            a = np.asarray(ev[3], float) - f.ba
            acc_w = R @ a + np.array([0.0, 0.0, -9.80665])
            p = p + v * dt + 0.5 * acc_w * dt * dt
            v = v + acc_w * dt
            R = R @ so3.exp(w * dt)
            t = ev[1]
        return t, p, v, R, w

    def base_output(self):
        """(t, base position, R, body velocity at base_footprint, omega) for publishing."""
        out = self.output()
        if out is None:
            return None
        t, p, v, R, w = out
        pb = p - R @ self.geo.imu
        vb = R.T @ v + np.cross(w, -self.geo.imu)
        if self.cfg['soft_reset_tau'] > 0:
            pb = pb.copy()
            pb[:2] += self.e_xy
            R = so3.rot_z(self.e_yaw) @ R
        return t, pb, R, vb, w
