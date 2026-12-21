"""Small helpers for poses received from TF."""

import numpy as np


def rotation_matrix(q):
    """Rotation matrix of a unit quaternion message."""
    vector = np.array([q.x, q.y, q.z])
    if not np.isclose(np.linalg.norm([*vector, q.w]), 1., atol=1e-5):
        raise ValueError("invalid rotation")
    basis = np.eye(3)
    return (basis + 2*np.cross(vector, np.cross(vector, basis) + q.w*basis)).T


def scan_from_message(msg):
    from .core.obstacle import Scan
    return Scan(msg.ranges, msg.angle_min, msg.angle_max, msg.angle_increment,
                msg.range_min, msg.range_max, msg.scan_time, msg.time_increment, msg.intensities)
