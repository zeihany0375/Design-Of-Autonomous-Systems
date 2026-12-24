"""Calibrated straight tape boundaries and adjacent lane estimates."""

from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np

from .faint import MAX_TURN, TURN_STEP, find_faint_lanes


@dataclass(frozen=True)
class LaneConfig:
    threshold_mode: str = "fixed"  # "fixed" or "auto"
    threshold: int = 100           # fixed mode: darker than this is tape
    auto_ratio: float = 0.6        # auto mode: tape is darker than this fraction of the floor
    auto_min_floor: int = 40       # auto mode: rows darker than this have no usable floor
    thin_ratio: float = 0.8        # auto mode: far tape is thin and blurred, so it looks lighter
    thin_rows: int = 31            # auto mode: compare with the floor this many rows around it
    roi_top: float = 0.08
    roi_bottom: float = 1.0
    opening: int = 0
    closing: int = 0
    floor_z: float = -0.0155
    min_x: float = 0.18
    max_x: float = 1.8
    lookahead_m: float = 1.1
    lane_width: float = 0.40
    tape_width: float = 0.019
    width_convention: str = "center_to_center"
    width_tolerance: float = 0.055
    heading_tolerance: float = 0.12
    min_area: float = 12.
    min_bins: int = 4
    bin_width: float = 0.045
    min_span: float = 0.16
    max_residual: float = 0.015
    max_tape_width_ratio: float = 2.2
    min_tape_width_ratio: float = 0.  # above 0: reject lines that are too narrow, such as tile gaps
    max_extrapolation: float = 0.06
    faint_tape: bool = False          # first search for tape that may be hardly darker than the floor
    faint_tilt_deg: float = 0.4       # second try with the camera looking up by this much, 0 = off

    def __post_init__(self):
        if not 0 <= self.roi_top < self.roi_bottom <= 1:
            raise ValueError("invalid ROI")
        if (self.threshold_mode not in ("fixed", "auto") or not 0 < self.auto_ratio < 1 or
                not 0 < self.thin_ratio < 1 or self.thin_rows < 3 or
                not 0 <= self.threshold <= 255 or min(self.opening, self.closing) < 0):
            raise ValueError("invalid mask settings")
        if not 0 < self.min_x <= self.lookahead_m <= self.max_x or self.bin_width <= 0:
            raise ValueError("invalid forward interval or bin width")
        if self.width_convention not in ("center_to_center", "inner_edges"):
            raise ValueError("invalid width convention")


@dataclass(frozen=True)
class LaneEstimate:
    left_y_m: float
    right_y_m: float
    center_y_m: float
    heading_error_rad: float
    left_observed: bool = True
    right_observed: bool = True


@dataclass(frozen=True)
class LaneResult:
    lookahead_m: float
    lanes: tuple = ()
    reason: str = ""

    @property
    def valid(self):
        return bool(self.lanes)


@dataclass(frozen=True)
class Boundary:
    slope: float
    intercept: float
    low: float
    high: float
    residual: float
    count: int

    def y(self, x):
        return self.slope * x + self.intercept


def dark_mask(gray, config):
    """Mark tape pixels as 255.

    Auto mode compares each pixel with the median brightness of its own image row.
    The floor fills most of a row, so the median follows the room lighting and the
    fixed number no longer has to be tuned for every room. Thin lines are also marked when they
    are darker than the floor just before and behind them. Other thin lines, such as gaps between
    tiles, are marked too. Their width on the floor tells them apart later.
    """
    if config.threshold_mode == "fixed":
        return cv2.threshold(gray, config.threshold, 255, cv2.THRESH_BINARY_INV)[1]
    floor = np.median(gray[:, ::4], axis=1)
    limit = np.where(floor >= config.auto_min_floor, config.auto_ratio * floor, -1.)
    around = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, np.ones((config.thin_rows, 1), np.uint8))
    thin = (gray < config.thin_ratio*around) & (around >= config.auto_min_floor)
    return np.where((gray <= limit[:, None]) | thin, 255, 0).astype(np.uint8)


def grey(image):
    if not isinstance(image, np.ndarray) or image.dtype != np.uint8 or not image.size:
        raise ValueError("expected a nonempty uint8 image")
    if image.ndim == 2:
        gray = image
    elif image.ndim == 3 and image.shape[2] == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    else:
        raise ValueError("expected mono8 or BGR8 image")
    return gray


def preprocess(image, config):
    gray = grey(image)
    top, bottom = int(gray.shape[0] * config.roi_top), int(gray.shape[0] * config.roi_bottom)
    if top == bottom:
        raise ValueError("empty image ROI")
    mask = np.zeros_like(gray)
    mask[top:bottom] = dark_mask(gray[top:bottom], config)
    raw = mask.copy()
    for operation, size in ((cv2.MORPH_OPEN, config.opening), (cv2.MORPH_CLOSE, config.closing)):
        if size > 1:
            mask[top:bottom] = cv2.morphologyEx(mask[top:bottom], operation,
                                               np.ones((size, size), np.uint8))
    return gray, (top, bottom), raw, mask


class GroundCamera:
    """Camera calibration and rotation from optical coordinates to base.

    Lens distortion is corrected on the tape points, not on the image. Correcting the whole
    image leaves black edges that join with the tape.
    """

    def __init__(self, matrix, rotation, origin, distortion=()):
        self.distortion = np.asarray(distortion, dtype=float)
        self.k = np.asarray(matrix, dtype=float)
        self.rotation = np.asarray(rotation, dtype=float)
        self.origin = np.asarray(origin, dtype=float)
        if (self.k.shape != (3, 3) or not np.isfinite(self.k).all() or
                not np.allclose(self.k[2], [0, 0, 1]) or
                min(self.k[0, 0], self.k[1, 1]) <= 0 or abs(np.linalg.det(self.k)) < 1e-9):
            raise ValueError("invalid camera intrinsics")
        if (self.origin.shape != (3,) or not np.isfinite(self.origin).all() or
                self.rotation.shape != (3, 3) or not np.isfinite(self.rotation).all() or
                not np.allclose(self.rotation.T @ self.rotation, np.eye(3), atol=1e-5) or
                not np.isclose(np.linalg.det(self.rotation), 1)):
            raise ValueError("invalid optical transform")
        if not np.isfinite(self.distortion).all() or len(self.distortion) not in (0, 5, 8):
            raise ValueError("invalid camera distortion coefficients")
        if not np.any(self.distortion):
            self.distortion = np.zeros(0)
        self.inverse = np.linalg.inv(self.k)

    def rays(self, pixels):
        """Viewing directions of raw image pixels in the base frame."""
        if len(self.distortion) and len(pixels):
            points = np.asarray(pixels, dtype=float).reshape(-1, 1, 2)
            flat = cv2.undistortPoints(points, self.k, self.distortion).reshape(-1, 2)
            return np.column_stack((flat, np.ones(len(flat)))) @ self.rotation.T
        return np.column_stack((pixels, np.ones(len(pixels)))) @ self.inverse.T @ self.rotation.T

    def near_floor(self, shape, config, beyond=0.5):
        """True for pixels that see the floor up to a little beyond max_x (lens distortion ignored)."""
        turn = self.rotation @ self.inverse
        # Forward distance on the floor, written without a division.
        row = (self.origin[2]-config.floor_z)*turn[0]+(config.max_x+beyond-self.origin[0])*turn[2]
        rows, cols = np.ogrid[:shape[0], :shape[1]]
        return row[0]*cols+row[1]*rows+row[2] < 0

    def ground(self, pixels, config, *, keep_invalid=False):
        rays = self.rays(pixels)
        scale = np.full(len(rays), np.nan)
        np.divide(config.floor_z - self.origin[2], rays[:, 2], out=scale,
                  where=np.abs(rays[:, 2]) > 1e-8)
        points = self.origin + rays * scale[:, None]
        keep = (np.isfinite(points).all(axis=1) & (scale > 0) &
                (points[:, 0] >= config.min_x) & (points[:, 0] <= config.max_x))
        if keep_invalid:
            points[~keep] = np.nan
            return points[:, :2]
        return points[keep, :2]

    def pixels(self, xy, floor_z):
        optical = (np.column_stack((xy, np.full(len(xy), floor_z))) - self.origin) @ self.rotation
        if np.any(optical[:, 2] <= 1e-8):
            return None
        if len(self.distortion):
            flat = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), self.k, self.distortion)[0]
            return np.rint(flat.reshape(-1, 2)).astype(int)
        homogeneous = optical @ self.k.T
        return np.rint(homogeneous[:, :2] / homogeneous[:, 2:]).astype(int)


def stripe_pixels(contour, mask):
    x, y, w, h = cv2.boundingRect(contour)
    local = np.zeros((h, w), np.uint8)
    cv2.drawContours(local, [contour - np.array([x, y], dtype=np.int32)], -1, 255, cv2.FILLED)
    rows, cols = np.nonzero(local & mask[y:y+h, x:x+w])
    runs = []
    for indices in np.split(np.arange(len(rows)), np.flatnonzero(np.diff(rows)) + 1):
        if not len(indices):
            continue
        a, b = cols[indices[0]] + x, cols[indices[-1]] + x
        # A clipped or discontinuous row does not locate the tape center.
        if a > 0 and b < mask.shape[1] - 1 and len(indices) == b - a + 1:
            runs.append((a, b, rows[indices[0]] + y))
    return runs


def straight(x, y):
    slope, intercept = np.linalg.lstsq(np.column_stack((x, np.ones(len(x)))), y, rcond=None)[0]
    return slope, intercept, np.sqrt(np.mean((y - slope * x - intercept)**2))


def fit(points, config):
    if len(points) < config.min_bins:
        return None
    ordered = points[np.argsort(points[:, 0])]
    bins = np.floor(ordered[:, 0] / config.bin_width)
    groups = np.split(ordered, np.flatnonzero(np.diff(bins)) + 1)
    x, y = np.array([group.mean(axis=0) for group in groups]).T
    low, high = ordered[0, 0], ordered[-1, 0]
    if len(x) < config.min_bins or high - low < config.min_span:
        return None
    slope, intercept, residual = straight(x, y)
    if residual > config.max_residual:  # a floor joint or an object may touch one end of the tape
        i, j = np.triu_indices(len(x), 1)
        typical = np.median((y[j] - y[i]) / (x[j] - x[i]))
        off = y - typical * x
        keep = np.abs(off - np.median(off)) <= 2 * config.max_residual
        x, y = x[keep], y[keep]
        if len(x) < max(config.min_bins, .6 * len(keep)) or x[-1] - x[0] < config.min_span:
            return None
        low, high = x[0], x[-1]
        slope, intercept, residual = straight(x, y)
        if residual > config.max_residual:
            return None
    return Boundary(slope, intercept, low, high, residual, len(points))


def pair(boundaries, config):
    """Lanes between parallel lines at the right distance. Specks between two tapes are ignored."""
    x = config.lookahead_m
    ordered = sorted(boundaries, key=lambda line: line.y(x), reverse=True)
    width = config.lane_width + (config.tape_width if config.width_convention == "inner_edges" else 0)
    found = []
    for left, right in combinations(ordered, 2):
        low, high = max(left.low, right.low), min(left.high, right.high)
        if high - low < config.min_span / 2 or not low - config.max_extrapolation <= x <= high + config.max_extrapolation:
            continue
        slope = (left.slope + right.slope) / 2
        ly, ry = left.y(x), right.y(x)
        spacing = (ly - ry) / np.hypot(1, slope)
        angle = abs(np.arctan(left.slope) - np.arctan(right.slope))
        if abs(spacing - width) <= config.width_tolerance and angle <= config.heading_tolerance:
            doubt = (abs(spacing - width) / config.width_tolerance + angle / config.heading_tolerance +
                     config.min_span / (high - low))
            found.append((doubt, LaneEstimate(float(ly), float(ry), float((ly + ry) / 2),
                                              float(np.arctan(slope)))))
    lanes = []
    for _, lane in sorted(found, key=lambda one: one[0]):  # best first, one lane per place
        if all(abs(lane.center_y_m - other.center_y_m) > width / 2 for other in lanes):
            lanes.append(lane)
    return tuple(sorted(lanes, key=lambda lane: lane.center_y_m, reverse=True))


def estimate(left, right, config):
    left_y, right_y = (line[0]*config.lookahead_m+line[1] for line in (left, right))
    return LaneEstimate(left_y, right_y, (left_y+right_y)/2, float(np.arctan((left[0]+right[0])/2)))


def faint_result(lanes, config):
    return LaneResult(config.lookahead_m, tuple(sorted(lanes, key=lambda lane: lane.center_y_m, reverse=True)))


def faint_lanes(gray, camera, config, direction=0.):
    """Uneven floor tilts the robot by about 0.5 deg. If the lane is not found, it is searched as if tilted back."""
    found = find_faint_lanes(gray, camera, config, direction=direction)
    if not found and config.faint_tilt_deg:
        c, s = np.cos(np.radians(config.faint_tilt_deg)), np.sin(np.radians(config.faint_tilt_deg))
        turn = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
        found = find_faint_lanes(gray, GroundCamera(camera.k, turn @ camera.rotation, camera.origin,
                                                    camera.distortion), config, direction=direction)
    return tuple(estimate(*lines, config) for lines in found)


def prepare_directions(shape, camera, config):
    """Fill the tables for every direction. Each takes the Pi 0.2 s, too long during a lane change."""
    if config.faint_tape:
        for turn in range(-MAX_TURN, MAX_TURN+1, TURN_STEP):
            faint_lanes(np.zeros(shape[:2], np.uint8), camera, config, np.radians(turn))


def detect(image, camera, config=LaneConfig(), evidence=None, direction=0.):
    """``direction`` is where the lane should point, seen from the robot, in rad."""
    try:
        lanes = faint_lanes(grey(image), camera, config, direction) if config.faint_tape else ()
        if lanes and evidence is None:
            return faint_result(lanes, config)
        gray, roi, raw, mask = preprocess(image, config)
    except ValueError as error:
        return LaneResult(config.lookahead_m, reason=str(error))
    if config.threshold_mode == "auto":  # objects behind the track must not join with the tape
        mask = np.where(camera.near_floor(mask.shape, config), mask, 0).astype(np.uint8)
    samples = [] if evidence is not None else None
    result = detect_mask(mask, camera, config, samples)
    if lanes:
        result = faint_result(lanes, config)
    if evidence is not None:
        evidence.update(gray=gray, roi=roi, raw=raw, mask=mask, candidates=samples)
    return result


def detect_mask(mask, camera, config, candidates=None):
    """Fit lane geometry from a uint8 binary mask with the ROI already applied."""
    boundaries = []
    contours = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    for contour in contours:
        pixels, points, line = [], np.empty((0, 2)), None
        if cv2.contourArea(contour) >= config.min_area:
            runs = stripe_pixels(contour, mask)
            if runs:
                a, b, rows = np.array(runs).T
                pixels = list(zip((a + b) / 2, rows))
                points = camera.ground(pixels, config)
                line = fit(points, config)
                if line is not None:
                    left = camera.ground(np.column_stack((a, rows)), config, keep_invalid=True)
                    right = camera.ground(np.column_stack((b, rows)), config, keep_invalid=True)
                    delta = right - left
                    valid = delta[np.isfinite(delta).all(axis=1)]
                    if len(valid):
                        width = np.median(np.abs(valid[:, 1] - line.slope * valid[:, 0]))
                        width /= np.hypot(1, line.slope)
                        if not (config.min_tape_width_ratio <= width / config.tape_width
                                <= config.max_tape_width_ratio):
                            line = None
                    if line is not None:
                        boundaries.append(line)
        if candidates is not None:
            candidates.append((contour, pixels, points, line))
    lanes = pair(boundaries, config)
    return LaneResult(config.lookahead_m, lanes, "" if lanes else "no supported boundary pair")
