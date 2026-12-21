"""Convert a surveyed camera body pose into the direct optical TF."""

from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def optical_pose(path):
    data = yaml.safe_load(Path(path).read_text())
    xyz = np.asarray(data["xyz_m"], dtype=float)
    rpy = np.asarray(data["rpy_deg"], dtype=float)
    if (xyz.shape != (3,) or rpy.shape != (3,) or not np.isfinite([xyz, rpy]).all()
            or xyz[2] <= 0):
        raise ValueError("Measure xyz_m (positive height) and rpy_deg in the mount YAML")
    body = Rotation.from_euler("xyz", rpy, degrees=True)
    optical = Rotation.from_matrix([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    return xyz.tolist() + (body * optical).as_quat().tolist()
