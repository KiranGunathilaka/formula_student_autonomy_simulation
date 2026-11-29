"""
Models of what the real car puts between the stack and the road, used by the bridge.

SteeringActuator: the ADS-DV steering as the organisers' VCU model has it (FS-AI HiL,
src/ZF_src/Vehicle_Model/Source/FSAI_VehicleModel.c, on the ground): the request waits
5 steps of 10 ms, then moves at most 0.4 deg per step (40 deg/s), then passes 0.9 deg of
backlash.  The car reports the angle after all three (VCU2AI_Steer ANGLE).

stereo_depth: the depth image of a stereo camera such as the ZED2 from a perfect one.
Stereo depth comes from disparity d = f B / z (f focal length in px, B baseline), so a
disparity error sigma_d gives a depth error sigma_z = z^2 sigma_d / (f B), which grows
with the square of the range.
"""

import collections
import math

import numpy as np


class SteeringActuator:
    def __init__(self, delay=0.05, rate_deg=40.0, backlash_deg=0.9):
        self.delay = float(delay)
        self.rate = math.radians(float(rate_deg))
        self.backlash = math.radians(float(backlash_deg))
        self._queue = collections.deque()
        self._limited = 0.0          # rad, after the rate limit
        self.angle = 0.0             # rad, after the backlash: the road-wheel angle
        self._t = None

    def step(self, request, t):
        """Road-wheel angle (rad) at time t (s) for the request (rad) given at t."""
        dt = 0.0 if self._t is None else max(0.0, t - self._t)
        self._t = t
        q = self._queue
        q.append((t, float(request)))
        while len(q) > 1 and q[1][0] <= t - self.delay + 1e-9:
            q.popleft()
        target = q[0][1] if q[0][0] <= t - self.delay + 1e-9 else self._limited
        step = self.rate * dt
        self._limited += max(-step, min(step, target - self._limited))
        if self._limited > self.angle + self.backlash:
            self.angle = self._limited - self.backlash
        elif self._limited < self.angle - self.backlash:
            self.angle = self._limited + self.backlash
        return self.angle


def stereo_depth(z, f, baseline, sigma_d, rng, block=16, z_range=(0.3, 20.0)):
    """Depth image (m, float32) with stereo error: z plus z^2 sigma_d / (f baseline) times
    one normal draw per `block` x `block` pixels (stereo matching errs over patches, so
    a median over a few pixels does not remove it), NaN outside z_range."""
    z = np.asarray(z, np.float32)
    h, w = z.shape
    out = z.copy()
    if sigma_d > 0:
        n = rng.standard_normal(((h + block - 1) // block, (w + block - 1) // block)).astype(np.float32)
        n = np.repeat(np.repeat(n, block, axis=0), block, axis=1)[:h, :w]
        out += n * z * z * np.float32(sigma_d / (f * baseline))
    out[(z < z_range[0]) | (z > z_range[1])] = np.nan
    return out
