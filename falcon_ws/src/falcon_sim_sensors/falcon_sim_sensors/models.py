"""
What the ADS-DV's CAN bus and an Xsens MTi-8 would report, made from the true state.

ADS-DV CAN (ADS-DV Software Interface Specification v4.0, p. 9):
  VCU2AI_Speeds (0x525, every 10 ms): the four wheel speeds as unsigned whole rpm (the
  FS-AI API reads each one as a uint16, fs-ai_api.c), so no sign and steps of
  1 rpm = 0.026 m/s on the 0.505 m wheel.
  VCU2AI_Steer (0x523, every 10 ms): the actual steer angle of the bicycle model,
  +-21 deg, in 0.1 deg steps (the API scales the raw value by 0.1).

Xsens MTi-8 (product leaflet, Movella, Feb 2025): gyroscope noise density
0.003 deg/s/sqrt(Hz) and in-run bias stability 6 deg/h; accelerometer 70 ug/sqrt(Hz)
and 40 ug; output up to 1 kHz.  White noise per sample is density * sqrt(rate); the
bias wanders as a first-order Gauss-Markov process whose spread is the in-run bias
stability.
"""

import math

import numpy as np

G = 9.80665
DEG = math.pi / 180.0
UG = 1e-6 * G


def ackermann(delta, wheelbase, track):
    """Left and right road-wheel angles for a bicycle-model angle (left positive)."""
    if abs(delta) < 1e-6:
        return delta, delta
    r = wheelbase / math.tan(delta)              # signed turn radius at the rear axle
    return (math.atan(wheelbase / (r - track / 2)), math.atan(wheelbase / (r + track / 2)))


def wheel_speeds(v_x, v_y, r, delta, wheelbase, track, l_f, l_r):
    """Rolling speed of each wheel (fl, fr, rl, rr) in m/s along its own heading.

    Body frame at the middle of the wheelbase, x forward, y left; front axle at +l_f,
    rear at -l_r, wheels track/2 to each side; v_x, v_y, r the body velocities.  The
    velocity of a wheel's contact point is (v_x - r*y, v_y + r*x); a wheel only rolls
    along its heading (the sideways part is tyre slip, which no sensor here measures).
    """
    d_l, d_r = ackermann(delta, wheelbase, track)
    h = track / 2
    fl = (v_x - r * h) * math.cos(d_l) + (v_y + r * l_f) * math.sin(d_l)
    fr = (v_x + r * h) * math.cos(d_r) + (v_y + r * l_f) * math.sin(d_r)
    rl = v_x - r * h
    rr = v_x + r * h
    return fl, fr, rl, rr


def to_rpm(speed, radius):
    return speed / (2 * math.pi * radius) * 60.0


def quantize(value, step):
    return value if step <= 0 else round(value / step) * step


class GaussMarkov:
    """First-order Gauss-Markov process with steady-state spread `sigma`."""

    def __init__(self, sigma, tau_s, rng, size=3):
        self.sigma, self.tau = float(sigma), float(tau_s)
        self.rng = rng
        self.value = rng.normal(0.0, self.sigma, size) if self.sigma > 0 else np.zeros(size)

    def step(self, dt):
        if self.sigma <= 0 or dt <= 0:
            return self.value
        a = math.exp(-dt / self.tau)
        self.value = a * self.value + self.rng.normal(0.0, self.sigma * math.sqrt(1 - a * a),
                                                      self.value.shape)
        return self.value


class ImuModel:
    """Gyroscope (rad/s) and accelerometer (m/s^2) samples with noise and bias."""

    def __init__(self, rate_hz, rng, gyro_noise_density=0.003 * DEG,
                 gyro_bias_stability=6.0 * DEG / 3600.0, accel_noise_density=70 * UG,
                 accel_bias_stability=40 * UG, bias_tau_s=100.0):
        self.rate = float(rate_hz)
        self.rng = rng
        self.gyro_sigma = gyro_noise_density * math.sqrt(self.rate)
        self.accel_sigma = accel_noise_density * math.sqrt(self.rate)
        self.gyro_bias = GaussMarkov(gyro_bias_stability, bias_tau_s, rng)
        self.accel_bias = GaussMarkov(accel_bias_stability, bias_tau_s, rng)

    def sample(self, omega, specific_force, dt):
        gb = self.gyro_bias.step(dt)
        ab = self.accel_bias.step(dt)
        gyro = np.asarray(omega, float) + gb + self.rng.normal(0.0, self.gyro_sigma, 3)
        accel = np.asarray(specific_force, float) + ab + self.rng.normal(0.0, self.accel_sigma, 3)
        return gyro, accel


# --------------------------------------------------------------------------------- #
# Wheel slip
# --------------------------------------------------------------------------------- #
class SlipModel:
    """Longitudinal slip ratio of each wheel (fl, fr, rl, rr) from the car's acceleration.

    The EUFS vehicle model has no tyre slip in its wheel speeds, so a wheel always rolls
    at its contact-point speed.  On the real car a driven wheel turns faster than the
    ground under throttle and every braked wheel turns slower.  The ADS-DV is rear-wheel
    drive with an open differential, so only the rears slip under throttle.  The slip
    ratio is kappa = (wheel speed - ground speed) / ground speed:

      steady part   kappa = k_drive * a_x on the rears for a_x > 0 (5.2 m/s^2 gives
                    5.2 %), kappa = k_brake * a_x on all four for a_x < 0
      spin events   at hard throttle (a_x > spin_accel) one rear wheel spins up to
                    kappa 0.15-0.40 for 0.2-0.6 s, on average every 1/spin_rate s
      lock events   at hard braking (a_x < -lock_decel) one wheel slows to
                    kappa -0.3 to -0.9 for 0.15-0.4 s, on average every 1/lock_rate s

    The numbers are assumptions for a road tyre on dry tarmac; they are here to test that
    the estimator notices a wheel that lies, not to model one tyre exactly.
    """

    def __init__(self, rng, k_drive=0.010, k_brake=0.008, spin_accel=2.5, spin_rate=0.2,
                 lock_decel=3.0, lock_rate=0.1):
        self.rng = rng
        self.k_drive, self.k_brake = float(k_drive), float(k_brake)
        self.spin_accel, self.spin_rate = float(spin_accel), float(spin_rate)
        self.lock_decel, self.lock_rate = float(lock_decel), float(lock_rate)
        self._event = None            # (wheel index, peak kappa, start time, duration)

    def step(self, t, dt, a_x):
        kappa = np.zeros(4)
        if a_x >= 0.0:
            kappa[2:] = self.k_drive * a_x
        else:
            kappa[:] = self.k_brake * a_x
        if self._event is None and dt > 0:
            if a_x > self.spin_accel and self.rng.random() < self.spin_rate * dt:
                self._event = (int(self.rng.integers(2, 4)), self.rng.uniform(0.15, 0.40), t,
                               self.rng.uniform(0.2, 0.6))
            elif a_x < -self.lock_decel and self.rng.random() < self.lock_rate * dt:
                self._event = (int(self.rng.integers(0, 4)), -self.rng.uniform(0.3, 0.9), t,
                               self.rng.uniform(0.15, 0.4))
        if self._event is not None:
            i, peak, t0, dur = self._event
            u = (t - t0) / dur
            if u >= 1.0 or u < 0.0:
                self._event = None
            else:
                kappa[i] += peak * math.sin(math.pi * u)      # rises and falls smoothly
        return kappa


# --------------------------------------------------------------------------------- #
# Body tilt (for the IMU)
# --------------------------------------------------------------------------------- #
class TiltModel:
    """Roll and pitch of the body from the suspension and the ground slope.

    The EUFS car stays level, so gravity never shows in its accelerometer.  A real car
    pitches under braking and rolls in corners, and a car park is never flat.  Angles
    follow ROS axes (x forward, y left, z up): pitch > 0 is nose down, roll > 0 is left
    side up.

      suspension    pitch = -pitch_per_g * a_x / g, roll = roll_per_g * a_y / g,
                    through a first-order lag tau_s
      ground        a plane h = grade_x * X + grade_y * Y in the world frame (slopes in
                    m/m), seen along and across the car's heading
    """

    def __init__(self, pitch_per_g_deg=1.5, roll_per_g_deg=2.0, grade=(0.0, 0.0), tau_s=0.15):
        self.kp = math.radians(pitch_per_g_deg) / G
        self.kr = math.radians(roll_per_g_deg) / G
        self.grade = (float(grade[0]), float(grade[1]))
        self.tau = float(tau_s)
        self.dyn = np.zeros(2)        # (roll, pitch) from the suspension
        self.angles = None            # (roll, pitch) total
        self.rates = np.zeros(2)

    def step(self, dt, a_x, a_y, yaw_world):
        target = np.array([self.kr * a_y, -self.kp * a_x])
        if dt > 0:
            self.dyn += (target - self.dyn) * (1.0 - math.exp(-dt / self.tau))
        gx, gy = self.grade
        c, s = math.cos(yaw_world), math.sin(yaw_world)
        ground = np.array([math.atan(-gx * s + gy * c), -math.atan(gx * c + gy * s)])
        new = self.dyn + ground
        if self.angles is not None and dt > 0:
            self.rates = (new - self.angles) / dt
        self.angles = new
        return new

    @staticmethod
    def imu(roll, pitch, roll_rate, pitch_rate, yaw_rate, a_x, a_y):
        """Angular rate and specific force in the tilted body frame (small a_z)."""
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        omega = (roll_rate - yaw_rate * sp,
                 pitch_rate * cr + yaw_rate * sr * cp,
                 yaw_rate * cr * cp - pitch_rate * sr)
        f = (a_x - G * sp, a_y + G * sr * cp, G * cr * cp)
        return omega, f


# --------------------------------------------------------------------------------- #
# GNSS
# --------------------------------------------------------------------------------- #
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def _radii(lat0_deg):
    s = math.sin(math.radians(lat0_deg))
    rn = WGS84_A / math.sqrt(1.0 - WGS84_E2 * s * s)          # prime vertical
    rm = rn * (1.0 - WGS84_E2) / (1.0 - WGS84_E2 * s * s)     # meridian
    return rn, rm


def enu_to_lla(e, n, u, origin):
    """Local east/north/up (m) to latitude, longitude (deg) and height (m).

    A tangent-plane approximation about `origin` (lat, lon, h); the error is a few mm
    over the few hundred metres of a track.
    """
    lat0, lon0, h0 = origin
    rn, rm = _radii(lat0)
    return (lat0 + math.degrees(n / rm),
            lon0 + math.degrees(e / (rn * math.cos(math.radians(lat0)))), h0 + u)


def lla_to_enu(lat, lon, h, origin):
    lat0, lon0, h0 = origin
    rn, rm = _radii(lat0)
    return (math.radians(lon - lon0) * rn * math.cos(math.radians(lat0)),
            math.radians(lat - lat0) * rm, h - h0)


class GnssModel:
    """A u-blox ZED-F9P style receiver: position and velocity with fix-type errors.

    Modes:
      off      no output at all
      single   standalone GNSS: about 1-2 m error that wanders slowly
      rtk      RTK through network corrections: the fix moves between FIXED (cm),
               FLOAT (dm) and SINGLE.  Corrections drop out now and then (cellular
               link); without them for `correction_timeout_s` the fix falls to SINGLE,
               and when they return it converges again through FLOAT.

    Each fix type has white noise and its own Gauss-Markov bias, so a change of fix type
    moves the position the way a real receiver does.  Multipath jumps (an unreported
    offset of 1-4 m for 2-6 s) happen in SINGLE and FLOAT.  `outages` is a list of
    (start, end) times in seconds with no fix at all.  The reported covariance is what
    the receiver claims; it does not include multipath.
    """

    #                 white h, white v, bias h, bias v, bias tau, claimed h, claimed v, vel
    TYPES = {'fixed': (0.010, 0.020, 0.010, 0.015, 300.0, 0.020, 0.030, 0.03),
             'float': (0.050, 0.080, 0.300, 0.450, 30.0, 0.400, 0.600, 0.03),
             'single': (0.300, 0.500, 1.200, 2.000, 120.0, 1.500, 2.500, 0.05)}
    # Transitions per second while corrections arrive.
    RATES = {('fixed', 'float'): 1 / 90.0, ('float', 'fixed'): 1 / 15.0,
             ('float', 'single'): 1 / 120.0, ('single', 'float'): 1 / 10.0}

    def __init__(self, mode, rng, outages=(), correction_drop_rate=1 / 180.0,
                 correction_drop_s=(5.0, 30.0), correction_timeout_s=5.0,
                 multipath_rate=1 / 60.0):
        if mode not in ('off', 'single', 'rtk'):
            raise ValueError(f'gnss mode {mode!r}: use off, single or rtk')
        self.mode = mode
        self.rng = rng
        self.outages = [(float(a), float(b)) for a, b in outages]
        self.drop_rate = float(correction_drop_rate)
        self.drop_s = correction_drop_s
        self.timeout = float(correction_timeout_s)
        self.mp_rate = float(multipath_rate)
        self.fix = 'single'
        self._gm = {k: (GaussMarkov(v[2], v[4], rng, 2), GaussMarkov(v[3], v[4], rng, 1))
                    for k, v in self.TYPES.items()}
        self.bias = {k: np.concatenate([gh.value, gv.value]) for k, (gh, gv) in self._gm.items()}
        self._drop_until = -1.0
        self._last_corr = 0.0
        self._mp = None               # (offset (3,), end time)
        self._t = None

    def _advance(self, t, dt):
        for k, (gh, gv) in self._gm.items():
            self.bias[k] = np.concatenate([gh.step(dt), gv.step(dt)])
        if self.mode != 'rtk':
            self.fix = 'single'
            return
        if t >= self._drop_until and self.rng.random() < self.drop_rate * dt:
            self._drop_until = t + self.rng.uniform(*self.drop_s)
        corrections = t >= self._drop_until
        if corrections:
            self._last_corr = t
            for (a, b), rate in self.RATES.items():
                if self.fix == a and self.rng.random() < rate * dt:
                    self.fix = b
                    break
        elif t - self._last_corr > self.timeout:
            self.fix = 'single'

    def sample(self, t, pos_enu, vel_enu):
        """One epoch.  Returns None (no fix) or (pos (3,), vel (3,), fix type,
        claimed sigma h, claimed sigma v, claimed velocity sigma)."""
        dt = 0.0 if self._t is None else max(0.0, t - self._t)
        self._t = t
        if self.mode == 'off':
            return None
        self._advance(t, dt)
        if any(a <= t < b for a, b in self.outages):
            return None
        wh, wv, _, _, _, ch, cv, sv = self.TYPES[self.fix]
        noise = np.array([self.rng.normal(0, wh), self.rng.normal(0, wh), self.rng.normal(0, wv)])
        pos = np.asarray(pos_enu, float) + self.bias[self.fix] + noise
        if self.fix != 'fixed':
            if self._mp is None and self.rng.random() < self.mp_rate * dt:
                ang = self.rng.uniform(0, 2 * math.pi)
                mag = self.rng.uniform(1.0, 4.0)
                self._mp = (np.array([mag * math.cos(ang), mag * math.sin(ang),
                                      self.rng.normal(0, 1.0)]), t + self.rng.uniform(2.0, 6.0))
        if self._mp is not None:
            if t >= self._mp[1]:
                self._mp = None
            else:
                pos = pos + self._mp[0]
        vel = np.asarray(vel_enu, float) + self.rng.normal(0, sv, 3)
        return pos, vel, self.fix, ch, cv, sv
