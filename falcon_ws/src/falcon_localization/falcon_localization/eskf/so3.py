"""Rotation helpers for the ESKF: skew matrices, the SO(3) exponential and logarithm."""

import math

import numpy as np


def skew(v):
    """[v]x, so that skew(a) @ b = a x b."""
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def exp(phi):
    """Rotation matrix of the rotation vector phi (Rodrigues' formula)."""
    a = math.sqrt(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2])
    K = skew(phi)
    if a < 1e-8:
        return np.eye(3) + K + 0.5 * K @ K
    return np.eye(3) + (math.sin(a) / a) * K + ((1.0 - math.cos(a)) / (a * a)) * K @ K


def log(R):
    """Rotation vector of the rotation matrix R."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    a = math.acos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if a < 1e-8:
        return 0.5 * w
    if math.pi - a < 1e-6:                       # near 180 deg: use the symmetric part
        B = (R + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(B)))
        v = B[:, k] / math.sqrt(max(B[k, k], 1e-12))
        return a * v / np.linalg.norm(v)
    return (a / (2.0 * math.sin(a))) * w


def rot_z(psi):
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def yaw(R):
    return math.atan2(R[1, 0], R[0, 0])


def rpy(R):
    """Roll, pitch, yaw (ZYX) of R."""
    return (math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0]))),
            math.atan2(R[1, 0], R[0, 0]))


def from_rpy(roll, pitch, yaw_):
    return rot_z(yaw_) @ exp(np.array([0.0, pitch, 0.0])) @ exp(np.array([roll, 0.0, 0.0]))


def orthonormalize(R):
    u, _, vt = np.linalg.svd(R)
    return u @ vt


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def left_jacobian_inv(phi):
    """Inverse of the left Jacobian of SO(3): Log(Exp(d) Exp(phi)) ~ phi + Jl^-1(phi) d."""
    a = math.sqrt(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2])
    K = skew(phi)
    if a < 1e-6:
        return np.eye(3) - 0.5 * K + (1.0 / 12.0) * K @ K
    return (np.eye(3) - 0.5 * K
            + (1.0 / (a * a) - (1.0 + math.cos(a)) / (2.0 * a * math.sin(a))) * K @ K)
