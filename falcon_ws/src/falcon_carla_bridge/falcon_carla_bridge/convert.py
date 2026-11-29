"""
CARLA (Unreal) to ROS frames.

CARLA is left-handed: x forward, y right, z up, angles in degrees, yaw positive to the
right.  ROS is right-handed: x forward, y left, z up (REP 103).  Mirroring y gives:

  point / velocity      (x, y, z)            -> (x, -y, z)
  roll, pitch, yaw      (r, p, y) degrees    -> (r, -p, -y) radians
  angular rate          (wx, wy, wz)         -> (-wx, wy, -wz)   (a pseudo-vector)

The same mapping is used by the CARLA ROS bridge for its IMU and lidar messages.
"""

import math

import numpy as np


def loc(v):
    return np.array([v.x, -v.y, v.z], float)


def vec(v):
    return np.array([v.x, -v.y, v.z], float)


def rate(v):
    return np.array([-v.x, v.y, -v.z], float)


def rpy(rot):
    return math.radians(rot.roll), -math.radians(rot.pitch), -math.radians(rot.yaw)


def rot_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def to_carla_location(x, y, z, carla):
    return carla.Location(x=float(x), y=float(-y), z=float(z))


def to_carla_rotation(roll, pitch, yaw, carla):
    return carla.Rotation(roll=math.degrees(roll), pitch=-math.degrees(pitch), yaw=-math.degrees(yaw))
