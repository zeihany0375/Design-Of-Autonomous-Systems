"""Cast rays against circles defined in base_link coordinates."""

import numpy as np

from .model import Rig


# Each circle is (center x, center y, radius), in metres.
SCENES = {
    "clear": (),
    "ahead": ((1.2, 0., 0.15),),
    "beside": ((1.2, 0.55, 0.12),),
    "multiple": ((0.8, 0., 0.09), (2.6, -0.10, 0.14)),
    "invalid": (),
    "spike": (),
}


def scan(scene, rig=Rig()):
    step = 2 * np.pi / rig.scan_size
    angles = -np.pi + step * np.arange(rig.scan_size)
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    ranges = np.full(rig.scan_size, np.inf)
    clearances = []
    half_width = rig.footprint_width / 2 + rig.margin
    for x, y, radius in SCENES[scene]:
        center = np.array([x, y]) - rig.lidar_xyz[:2]
        along = rays @ center
        discriminant = radius ** 2 - (center @ center - along ** 2)
        hits = discriminant >= 0
        root = np.sqrt(np.maximum(discriminant, 0))
        near = along - root
        distance = np.where(near >= 0, near, along + root)
        usable = hits & (distance >= rig.scan_min) & (distance <= rig.scan_max)
        ranges[usable] = np.minimum(ranges[usable], distance[usable])
        lateral_gap = max(abs(y) - half_width, 0)
        if lateral_gap <= radius:
            reach = np.sqrt(radius ** 2 - lateral_gap ** 2)
            if x + reach >= rig.front and x - reach <= rig.front + rig.horizon:
                clearances.append(max(0., x - reach - rig.front))
    if scene == "invalid":
        ranges[:3] = [np.nan, rig.scan_min / 2, rig.scan_max + 1]
    elif scene == "spike":
        ranges[np.argmin(abs(angles))] = 0.35
    return angles, ranges, dict(circles=SCENES[scene],
                                clearance_m=min(clearances, default=None))
