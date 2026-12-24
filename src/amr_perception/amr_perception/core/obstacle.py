"""ROS-independent planar LiDAR evidence and corridor state."""

from dataclasses import dataclass
from enum import IntEnum

import numpy as np


class State(IntEnum):
    UNKNOWN = 0
    CLEAR = 1
    BLOCKED = 2


@dataclass(frozen=True)
class Config:
    front: float = .15
    rear: float = -.12
    left: float = .115
    right: float = -.115
    left_margin: float = .04
    right_margin: float = .04
    horizon: float = 4.
    gap_mode: str = "range"
    fixed_gap: float = .06
    gap_base: float = .03
    gap_scale: float = 2.
    max_gap: float = .18
    strong_points: int = 3
    weak_scans: int = 2
    clear_scans: int = 3
    association_m: float = .12
    coverage_fraction: float = 1.
    unknown_gap_rad: float = 0.
    bands: int = 4
    max_clear_step_rad: float = .02618
    no_return: str = "unknown"
    # For no_return "nan" (LD06): a beam without echo shows free space, but only this far, because a
    # dark object further away may not reflect. Needs echoes on this fraction of the other beams.
    no_return_range: float = 3.
    min_echo_fraction: float = .3
    stale_s: float = .30

    def __post_init__(self):
        values = [v for v in vars(self).values() if isinstance(v, (int, float))]
        if (not np.isfinite(values).all() or not self.rear < self.front or
                not self.right < self.left or min(self.left_margin, self.right_margin) < 0 or
                min(self.horizon, self.fixed_gap, self.gap_base, self.gap_scale, self.max_gap,
                    self.association_m, self.max_clear_step_rad, self.stale_s, self.no_return_range) <= 0 or
                min(self.strong_points, self.weak_scans, self.clear_scans, self.bands) < 1 or
                self.bands > 64 or not 0 < self.coverage_fraction <= 1 or self.unknown_gap_rad < 0 or
                self.gap_mode not in ("fixed", "range") or
                self.no_return not in ("unknown", "nan", "inf", "max", "inf_or_max")):
            raise ValueError("invalid obstacle configuration")

    @property
    def corridor(self):
        return self.front, self.front+self.horizon, self.right-self.right_margin, self.left+self.left_margin

    @property
    def footprint(self):
        return self.rear, self.front, self.right, self.left


@dataclass(frozen=True)
class Scan:
    ranges: object
    angle_min: float
    angle_max: float
    angle_increment: float
    range_min: float
    range_max: float
    scan_time: float = 0.
    time_increment: float = 0.
    intensities: object = ()


@dataclass(frozen=True)
class Cluster:
    indices: tuple
    center: tuple
    bounds: tuple
    nearest_range: float
    surface: tuple | None
    overlap: bool
    strong: bool

    @property
    def count(self):
        return len(self.indices)

    @property
    def extent(self):
        return self.bounds[1]-self.bounds[0], self.bounds[3]-self.bounds[2]


@dataclass(frozen=True)
class Evidence:
    state: State = State.UNKNOWN
    reason: str = ""
    clusters: tuple = ()
    coverage: tuple = ()
    unknown_gap_rad: float = 0.
    points: object = None
    hit_indices: tuple = ()
    unknown_ends: object = None


@dataclass(frozen=True)
class Result:
    state: State = State.UNKNOWN
    clearance: float = float("nan")
    surface: tuple | None = None
    overlap: bool = False
    uncertain_clearance: float = float("nan")
    uncertain_surface: tuple | None = None

    @property
    def uncertain_distance_valid(self):
        return self.uncertain_surface is not None

    @property
    def distance_valid(self):
        return self.surface is not None


def validate(scan):
    ranges = np.asarray(scan.ranges, dtype=float)
    step = abs(scan.angle_increment)
    values = (scan.angle_min, scan.angle_max, step, scan.range_min, scan.range_max,
              scan.scan_time, scan.time_increment)
    if (ranges.ndim != 1 or not 2 <= len(ranges) <= 8192 or
            not np.isfinite(values).all() or step < 2*np.pi/8192 or
            not 0 <= scan.range_min < scan.range_max or min(scan.scan_time, scan.time_increment) < 0 or
            (len(ranges)-1)*step > 2*np.pi+step*.01 or
            abs(scan.angle_min+(len(ranges)-1)*scan.angle_increment-scan.angle_max) > step*.05+1e-6 or
            len(scan.intensities) not in (0, len(ranges))):
        raise ValueError("invalid scan metadata")
    return ranges


def rays_in_base(angles, rotation, origin):
    rotation, origin = np.asarray(rotation, float), np.asarray(origin, float)
    if (rotation.shape != (3, 3) or origin.shape != (3,) or not np.isfinite(origin).all() or
            not np.allclose(rotation.T@rotation, np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(rotation), 1.)):
        raise ValueError("invalid scan transform")
    return np.column_stack((np.cos(angles), np.sin(angles))) @ rotation[:, :2].T


def groups(indices, points, ranges, scan, config):
    if not len(indices):
        return []
    step = abs(scan.angle_increment)

    def connected(i, j):
        gap = (config.fixed_gap if config.gap_mode == "fixed" else np.minimum(
            config.max_gap, config.gap_base + config.gap_scale*2*np.minimum(
                ranges[indices[i]], ranges[indices[j]])*np.sin(step/2)))
        return np.linalg.norm(points[i]-points[j], axis=-1) <= gap

    i = np.arange(len(indices)-1)
    join = (np.diff(indices) == 1) & connected(i, i+1)
    parts = np.split(np.arange(len(indices)), np.flatnonzero(~join)+1)
    seam = abs(2*np.pi - len(ranges)*step) <= step*.05
    duplicate_endpoint = abs(2*np.pi - (len(ranges)-1)*step) <= step*.05
    if (len(parts) > 1 and (seam or duplicate_endpoint) and indices[0] == 0 and
            indices[-1] == len(ranges)-1 and connected(0, -1)):
        parts[0] = np.concatenate((parts[-1], parts[0]))
        parts.pop()
    return parts


def inside(points, box):
    x0, x1, y0, y1 = box
    x, y = points[:, :2].T
    eps = 1e-8
    return (x >= x0-eps) & (x <= x1+eps) & (y >= y0-eps) & (y <= y1+eps)


def ray_box(origin, rays, box):
    origin = np.asarray(origin)
    x0, x1, y0, y1 = box
    lo, hi = np.array([x0, y0])-origin[..., :2], np.array([x1, y1])-origin[..., :2]
    directions = rays[:, :2]
    parallel = abs(directions) < 1e-12
    safe = np.where(parallel, 1., directions)
    a, b = lo/safe, hi/safe
    entry = np.maximum(0., np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1))
    exit = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
    relevant = (exit >= entry) & ~np.any(parallel & ((lo > 0) | (hi < 0)), axis=1)
    return entry, exit, relevant


def coverage(scan, rays, origin, free, config):
    step = abs(scan.angle_increment)
    x0, x1, y0, y1 = config.corridor
    fractions = []
    unknown = np.zeros(len(rays), bool)
    stations = np.linspace(x0, x1, config.bands+1)
    for lo, hi in zip(stations, stations[1:]):
        entry, exit, relevant = ray_box(origin, rays, (lo, hi, y0, y1))
        observed = relevant & (entry >= scan.range_min-1e-8) & (free >= exit)
        unknown |= relevant & ~observed
        fractions.append(float(observed.sum()/relevant.sum()) if relevant.any() else 0.)
    changes = np.flatnonzero(np.diff(np.r_[False, unknown, False]))
    lengths = changes[1::2]-changes[::2]
    gap = int(lengths.max(initial=0))
    if len(lengths) > 1 and unknown[0] and unknown[-1]:
        gap = max(gap, int(lengths[0]+lengths[-1]))
    return tuple(fractions), gap*step, unknown


def inspect(scan, rotation, origin, config=Config()):
    try:
        ranges = validate(scan)
        step = abs(scan.angle_increment)
        # Extend partial scans with explicitly unknown rays on the same angular grid.
        n = max(len(ranges), round(2*np.pi/step))
        rays = rays_in_base(scan.angle_min+scan.angle_increment*np.arange(n), rotation, origin)
    except (ValueError, TypeError, OverflowError):
        return Evidence(reason="invalid scan metadata or transform")
    return inspect_geometry(scan, ranges, rays, origin,
                            abs(np.linalg.det(np.asarray(rotation)[:2, :2])) > 1e-3, config)


def inspect_geometry(scan, ranges, rays, origin, planar, config, *, grouping_points=None, timing=None):
    """Evaluate prepared ray geometry using the standard B3 evidence rules.

    Rays retain scan index and measured-range parameterization. The origin may
    be common or supplied per ray. Callers validate scan metadata and geometry.
    """
    step = abs(scan.angle_increment)
    n = len(rays)
    origin = np.broadcast_to(np.asarray(origin, float), rays.shape)
    hit = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max) & (ranges > 0)
    at_max = np.isclose(ranges, scan.range_max, rtol=0, atol=1e-6)
    no_return = np.zeros(len(ranges), bool)
    if config.no_return in ("inf", "inf_or_max"):
        no_return |= np.isposinf(ranges)
    if config.no_return in ("max", "inf_or_max"):
        no_return |= at_max
    hit &= ~at_max
    reach = scan.range_max
    if config.no_return == "nan" and hit.mean() >= config.min_echo_fraction:  # a covered LiDAR sees nothing
        no_return, reach = np.isnan(ranges), min(reach, config.no_return_range)
    indices = np.flatnonzero(hit)
    points = origin[indices] + rays[indices]*ranges[indices, None]
    free = np.full(n, -np.inf)
    free[:len(ranges)] = np.where(hit, np.nextafter(ranges, 0),
                                  np.where(no_return, reach, -np.inf))
    if timing is not None:
        timing("point_transform")
    overlap = inside(points, config.footprint)
    relevant = inside(points, config.corridor) | overlap
    clusters = []
    if timing is not None:
        timing("corridor_intersection")
    for part in groups(indices, points if grouping_points is None else grouping_points[indices], ranges, scan, config):
        xyz = points[part]
        candidates = part[relevant[part]]
        surface = None
        if len(candidates):
            surface = tuple(map(float, points[candidates[np.argmin(points[candidates, 0])]]))
        low, high = xyz.min(axis=0), xyz.max(axis=0)
        # An inclusive 360-degree endpoint can repeat the same angular sample.
        repeated = (0 in indices[part] and len(ranges)-1 in indices[part] and
                    abs((len(ranges)-1)*step-2*np.pi) < step*.05)
        clusters.append(Cluster(tuple(map(int, indices[part])), tuple(map(float, xyz.mean(axis=0))),
                                (float(low[0]), float(high[0]), float(low[1]), float(high[1])),
                                float(ranges[indices[part]].min()), surface, bool(overlap[part].any()),
                                len(part)-int(repeated) >= config.strong_points))
    if timing is not None:
        timing("clustering")
    fractions, gap, unknown = coverage(scan, rays, origin, free, config)
    entry, _, in_corridor = ray_box(origin, rays, config.corridor)
    masked = unknown & in_corridor
    ends = origin[masked] + rays[masked]*entry[masked, None]
    if timing is not None:
        timing("free_space_coverage")
    if any(c.surface is not None and c.strong for c in clusters):
        state, reason = State.BLOCKED, "strong return"
    elif any(c.surface is not None for c in clusters):
        state, reason = State.UNKNOWN, "weak return"
    elif (step <= config.max_clear_step_rad and planar
          and min(fractions) >= config.coverage_fraction and gap <= config.unknown_gap_rad):
        state, reason = State.CLEAR, "observed corridor"
    else:
        state, reason = State.UNKNOWN, "inadequate corridor coverage"
    return Evidence(state, reason, tuple(clusters), fractions, gap, points, tuple(map(int, indices)), ends)


class Confirmation:
    def __init__(self, config=Config()):
        self.config = config
        self.reset()

    def reset(self):
        self.stamp = None
        self.blocked = False
        self.clear_count = 0
        self.weak = []

    def update(self, evidence, stamp, now):
        cfg = self.config
        if not np.isfinite([stamp, now]).all() or stamp <= 0 or not 0 <= now-stamp <= cfg.stale_s:
            self.reset()
            return Result()
        if self.stamp is not None:
            if stamp <= self.stamp:
                return None  # Duplicate or reordered observations do not advance history.
            if stamp-self.stamp > cfg.stale_s:
                self.reset()
        self.stamp = stamp
        if evidence.reason == "invalid scan metadata or transform":
            self.reset()
            self.stamp = stamp
            return Result()
        candidates = [c for c in evidence.clusters if c.surface is not None]
        strong = [c for c in candidates if c.strong]
        weak = []
        uncertain_surface = None
        for cluster in candidates:
            if not cluster.strong:
                count = max((n for point, n in self.weak
                             if np.linalg.norm(np.subtract(point, cluster.surface)) <= cfg.association_m),
                            default=0)+1
                weak.append((cluster.surface, count))
                if count >= cfg.weak_scans:
                    strong.append(cluster)
                elif uncertain_surface is None or cluster.surface[0] < uncertain_surface[0]:
                    uncertain_surface = cluster.surface
        self.weak = weak
        uncertain = (max(0., uncertain_surface[0]-cfg.front), uncertain_surface
                     ) if uncertain_surface is not None else (float("nan"), None)
        if strong:
            self.blocked, self.clear_count = True, 0
            nearest = min(strong, key=lambda cluster: cluster.surface[0])
            return Result(State.BLOCKED, max(0., nearest.surface[0]-cfg.front),
                          nearest.surface, nearest.overlap, *uncertain)
        if evidence.state == State.CLEAR:
            self.clear_count += 1
            if self.clear_count >= cfg.clear_scans:
                self.blocked = False
                return Result(State.CLEAR)
            return Result(State.BLOCKED if self.blocked else State.UNKNOWN)
        self.clear_count = 0
        return Result(uncertain_clearance=uncertain[0], uncertain_surface=uncertain[1])
