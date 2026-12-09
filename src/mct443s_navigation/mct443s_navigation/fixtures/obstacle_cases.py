"""Analytic ray casting with labeled shapes and first-pose evaluation truth."""

from dataclasses import dataclass

import numpy as np

from .model import Rig

RIG = Rig()
ORIGIN = np.asarray(RIG.lidar_xyz)
FRONT = .15
RIGHT = -.155
LEFT = .155
HORIZON = 4.


@dataclass(frozen=True)
class Shape:
    x: float
    y: float
    width: float
    depth: float = 0.
    yaw: float = 0.

    def boundary(self):
        if not self.depth:
            angle = np.linspace(0, 2*np.pi, 100)
            return np.column_stack((np.cos(angle), np.sin(angle)))*self.width/2+[self.x, self.y]
        local = np.array([[-1,-1], [1,-1], [1,1], [-1,1]])*[self.depth/2, self.width/2]
        return local@rotate(self.yaw).T+[self.x, self.y]


def rotate(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s], [s, c]])


def clearance(shapes, front=FRONT, right=RIGHT, left=LEFT, horizon=HORIZON):
    corridor = (front, front+horizon, right, left)
    footprint = (-.12, front, -.115, .115)
    values = [minimum_x(shape, box) for shape in shapes for box in (corridor, footprint)]
    return min((max(0., value-front) for value in values if value is not None), default=None)


def minimum_x(shape, box):
    xmin, xmax, right, left = box
    if not shape.depth:
        gap = max(right-shape.y, shape.y-left, 0.)
        radius = shape.width/2
        if gap <= radius + 1e-12:
            reach = np.sqrt(max(0., radius**2-gap**2))
            if shape.x+reach >= xmin and shape.x-reach <= xmax+1e-10:
                return max(xmin, shape.x-reach)
        return None
    polygon = list(shape.boundary())
    for axis, bound, direction in ((1,right,1), (1,left,-1), (0,xmin,1), (0,xmax,-1)):
        output = []
        for a, b in zip(polygon, polygon[1:]+polygon[:1]):
            aa, bb = direction*(a[axis]-bound), direction*(b[axis]-bound)
            if aa >= -1e-12:
                output.append(a)
            if (aa >= -1e-12) != (bb >= -1e-12):
                output.append(a+(b-a)*aa/(aa-bb))
        polygon = output
    return min((p[0] for p in polygon), default=None)


def raycast(shapes, angles, origin=ORIGIN, yaw=0., speed=0., yaw_rate=0., time_increment=0.):
    times = np.arange(len(angles))*time_increment
    heading = times*yaw_rate
    translation = (np.column_stack((np.sin(heading), 1-np.cos(heading)))*speed/yaw_rate
                   if yaw_rate else np.column_stack((times*speed, np.zeros_like(times))))
    cosine, sine = np.cos(heading), np.sin(heading)
    ox, oy = origin[:2]
    origins = translation + np.column_stack((cosine*ox-sine*oy, sine*ox+cosine*oy))
    directions = np.column_stack((np.cos(angles+yaw+heading), np.sin(angles+yaw+heading)))
    ranges, labels = np.full(len(angles), np.inf), np.full(len(angles), -1)
    for number, shape in enumerate(shapes):
        local = origins-[shape.x, shape.y]
        if shape.depth:
            rotation = rotate(shape.yaw)
            local, rays = local@rotation, directions@rotation
            limits = np.array([shape.depth/2, shape.width/2])
            parallel = abs(rays) < 1e-12
            safe = np.where(parallel, 1., rays)
            a, b = (-limits-local)/safe, (limits-local)/safe
            near = np.where(parallel, -np.inf, np.minimum(a,b)).max(axis=1)
            far = np.where(parallel, np.inf, np.maximum(a,b)).min(axis=1)
            intersects = (far >= np.maximum(near,0)) & ~np.any(parallel & (abs(local) > limits), axis=1)
        else:
            along = np.sum(local*directions, axis=1)
            discriminant = along**2 - np.sum(local**2,axis=1)+(shape.width/2)**2
            root = np.sqrt(np.maximum(0., discriminant))
            near, far = -along-root, -along+root
            intersects = discriminant >= 0
        distance = np.where(near >= 0, near, far)
        use = intersects & (distance >= RIG.scan_min) & (distance <= RIG.scan_max) & (distance < ranges)
        ranges[use], labels[use] = distance[use], number
    points = np.full((len(angles),2), np.nan)
    finite = labels >= 0
    points[finite] = origins[finite]+directions[finite]*ranges[finite,None]
    return ranges, labels, points


BASIC = {
    "clear": (),
    "ahead": (Shape(1.2,0,.30),),
    "displaced": (Shape(1.1,.07,.12),),
    "beside": (Shape(1.2,.55,.24),),
    "multiple": (Shape(.8,0,.18),Shape(2.6,-.10,.28)),
    "intrusion": (Shape(1.1,.23,.20),),
    "touch": (Shape(1.1,.255,.20),),
    "behind": (Shape(-.9,0,.24),),
    "overlap": (Shape(.145,0,.06,.02),),
    "horizon_near": (Shape(4.14,0,.25,.015),),
    "horizon_beyond": (Shape(4.30,0,.25,.04),),
    "occluded": (Shape(1.,0,.10),Shape(2.,0,.12)),
    "oblique": (Shape(2.,0,.55,.10,.75),),
}
DEV = {
    "close_objects": (Shape(.8,-.11,.12), Shape(.86,.06,.14)),
    "far_objects": (Shape(3.8,-.30,.30), Shape(4.,.17,.28)),
    "wall": (Shape(2.,.12,1.2,.08,.55),),
    "seam": (Shape(-1.15,0,.31),),
    "sparse": (Shape(3.7,.023,.065,.02),),
    "broken_wall": (Shape(2.,.12,1.3,.08,.40),),
    "partial": (Shape(1.8,.17,.3,.09,.67),),
}
HELD = {
    "held_close": (Shape(1.,-.14,.18),Shape(.97,.075,.15)),
    "held_far": (Shape(3.7,-.33,.31),Shape(3.9,.16,.25)),
    "held_oblique": (Shape(2.2,.09,.8,.06,-.72),),
    "held_rear": (Shape(-1.25,-.025,.35),),
    "held_empty": (),
    "held_partial": (Shape(2.44,.185,.19,.06,-.4),),
    "held_sparse": (Shape(3.6,.022,.06,.025),),
}


def sample(shapes, *, offset=0., origin=ORIGIN, yaw=0., count=450, partial=False,
           noise_mm=0., seed=443, missing=(), speed=0., yaw_rate=0.):
    step = 2*np.pi/count
    angles = -np.pi + offset + step*np.arange(count)
    if partial:
        angles = angles[count//4:3*count//4]
    dt = .1/count
    ranges, labels, points = raycast(shapes, angles, origin, yaw, speed, yaw_rate, dt)
    finite = np.isfinite(ranges)
    rng = np.random.default_rng(seed)
    ranges[finite] += rng.normal(0, noise_mm/1000, finite.sum())
    ranges[list(missing)] = np.nan
    return angles, ranges, labels, points, dt
