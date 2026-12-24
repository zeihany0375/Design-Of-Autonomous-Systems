"""Find a lane whose tape is hardly darker than the floor, such as tape on shiny speckled granite.

Glare makes that tape grey and the specks cut it into pieces, so lane.py finds no connected shape.
Here the floor is looked at from above. For every place on it, a dark stripe filter tells how much
darker a strip of tape width is than the floor on both sides. The filter is averaged along every
straight line, so specks cancel out and tape does not. A lane is two such lines, one lane width
apart and parallel. One line alone proves nothing: floors have joints and edges of reflections.
"""

from dataclasses import dataclass
from functools import lru_cache

import cv2
import numpy as np


@dataclass(frozen=True)
class FaintConfig:
    near: float = 0.26              # m, nearest and furthest distance from the lens that is used
    far: float = 1.29
    min_rows: int = 9               # a line must be visible at this many of the used distances
    clip: float = 0.12              # one very dark spot counts no more than this
    score: float = 0.010            # least mean contrast of the weaker tape. Bare granite reaches 0.004
    min_width: float = 0.72         # tape widths, mean of both tapes. Joints between tiles and other thin lines are narrower
    min_each: float = 0.66          # the same for each tape alone
    centre: float = 0.30            # m, furthest lane centre to the side
    # A small tilt of the robot makes the lane look wider and also spread apart, always in this ratio.
    spacing: float = 0.06           # m, largest spacing error
    spread: float = 1.6             # slope difference per metre of spacing error


CELL = .003                                        # m, across the lane
SIDE = np.arange(-.72, .7201, CELL)                # m, floor places to the left (+) and right
ANGLES = np.arange(-10., 10.1, .5)                 # deg, searched around the expected direction of the lane
MAX_TURN, TURN_STEP = 25, 5                        # deg, expected directions are rounded to these steps
SHIFT = .006                                       # m
OFFSETS = np.arange(-.54, .5401, SHIFT)            # m, line position at the look-ahead distance
STEP = np.tan(np.radians(.5))
WIDTH_ROWS = 7


class FloorView:
    """Where each floor place is in the picture, for one camera pose."""

    def __init__(self, camera, shape, config, faint, turn=0):
        self.slopes = np.tan(np.radians(ANGLES+turn))
        lens = camera.origin[0]
        # Equal ratios of distance: about the same number of image rows for each step.
        self.x = lens+np.exp(np.arange(np.log(faint.near), np.log(faint.far), .02))
        self.x = self.x[:len(self.x)//2*2]
        floor = np.stack(np.meshgrid(self.x, SIDE, indexing="ij"), -1).reshape(-1, 2)
        rays = (np.column_stack((floor, np.full(len(floor), config.floor_z)))-camera.origin) @ camera.rotation
        flat = rays[:, :2]/np.maximum(rays[:, 2:], 1e-6)
        distortion = camera.distortion if len(camera.distortion) else None
        pixels = cv2.projectPoints(np.column_stack((flat, np.ones(len(flat)))), np.zeros(3), np.zeros(3),
                                   camera.k, distortion)[0].reshape(-1, 2)
        size = np.array([shape[1], shape[0]])
        # Distortion is only calibrated inside the picture. Places far outside may fold back into it.
        ideal = flat*np.diag(camera.k)[:2]+camera.k[:2, 2]
        seen = ((rays[:, 2] > .02) & (pixels > 1).all(1) & (pixels < size-2).all(1) &
                (np.abs(ideal-size/2) < .65*size).all(1))
        grid = len(self.x), len(SIDE)
        self.pixels = np.where(seen[:, None], pixels, -10).astype(np.float32).reshape(*grid, 2)
        self.seen = seen.reshape(grid)
        # For the sums along the lines, two neighbouring distances are averaged into one.
        x = self.x.reshape(-1, 2).mean(1)
        column = np.rint((OFFSETS+self.slopes[:, None]*(x[:, None, None]-config.lookahead_m)-SIDE[0])/CELL).astype(np.int32)
        outside = len(x)*len(SIDE)       # one extra cell that is never visible
        self.cells = np.where((column >= 0) & (column < len(SIDE)),
                              column+np.arange(len(x), dtype=np.int32)[:, None, None]*len(SIDE), outside)


@lru_cache(maxsize=32)
def _view(k, rotation, origin, distortion, shape, config, faint, turn):
    from .lane import GroundCamera
    camera = GroundCamera(np.reshape(k, (3, 3)), np.reshape(rotation, (3, 3)), origin, distortion)
    return FloorView(camera, shape, config, faint, turn)


def floor_view(camera, shape, config, faint, turn=0):
    return _view(tuple(camera.k.ravel()), tuple(camera.rotation.ravel()), tuple(camera.origin),
                 tuple(camera.distortion), shape, config, faint, turn)


def stripe_filter(gray, view, tape_width):
    """The brightness of the floor, and how much darker each place is than the floor on both sides.

    The second is NaN where that is not visible.
    """
    floor = cv2.remap(cv2.GaussianBlur(gray, (3, 3), 0), view.pixels, None, cv2.INTER_LINEAR).astype(np.float32)
    plain, floor = floor, cv2.blur(floor, (1, 3))
    tape = max(3, int(tape_width/CELL)-1 | 1)      # a little narrower than the tape
    beside = tape-1
    away = tape//2+beside//2+3
    middle, sides = cv2.blur(floor, (tape, 1)), cv2.blur(floor, (beside, 1))
    left, right = np.roll(sides, -away, 1), np.roll(sides, away, 1)
    # Compared with the darker side, because the edge of a reflection is bright on one side only.
    value = (np.minimum(left, right)-middle)/np.maximum((left+right)/2, 20.)
    edge = away+beside//2
    seen = view.seen & np.roll(view.seen, edge, 1) & np.roll(view.seen, -edge, 1)
    seen[:, :edge] = seen[:, -edge:] = False
    return plain, np.where(seen, value, np.nan)


def line_scores(value, view, faint):
    """Mean contrast along each line [slope, offset]. -1 where too little of it is visible."""
    value = (value[::2]+value[1::2])/2
    known = np.append(np.isfinite(value), False)
    clipped = np.append(np.clip(np.nan_to_num(value), -faint.clip, faint.clip), 0.).astype(np.float32)
    rows = known.astype(np.float32)[view.cells].sum(0)
    return np.where(rows >= faint.min_rows, clipped[view.cells].sum(0)/np.maximum(rows, 1), -1.).astype(np.float32)


def shifted(array, rows, columns):
    """array[i+rows, j+columns], -1 outside."""
    out = np.full_like(array, -1.)
    n, m = array.shape
    out[max(0, -rows):n-max(0, rows), max(0, -columns):m-max(0, columns)] = (
        array[max(0, rows):n+min(0, rows), max(0, columns):m+min(0, columns)])
    return out


def lane_scores(score, width, faint):
    """Score of the weaker tape for each lane [slope, centre], and the best left and right line for it."""
    best = np.full(score.shape, -1., np.float32)
    left_step, right_step = np.zeros((2, *score.shape, 2), int)
    for error in np.arange(-faint.spacing, faint.spacing+1e-6, .01):
        half, turn = int(round((width+error)/2/SHIFT)), int(round(faint.spread*error/2/STEP))
        # Of two equally good lanes, take the one that needs less tilt.
        lane = np.minimum(shifted(score, turn, half), shifted(score, -turn, -half))-.02*abs(error)
        better = lane > best
        best[better] = lane[better]
        left_step[better], right_step[better] = (turn, half), (-turn, -half)
    return best, left_step, right_step


def refine(value, view, slope, offset, config):
    """Fit through the darkest place near the line at each distance, as (slope, intercept, first x, last x)."""
    x, rows = view.x, np.arange(len(view.x))
    for reach in (.012, .008):
        near = np.abs(SIDE-offset-slope*(x[:, None]-config.lookahead_m)) <= reach
        local = np.where(near & np.isfinite(value), value, -1.)
        column = local.argmax(1)
        contrast = local[rows, column]
        use = contrast > .03
        if use.sum() < 6:
            return None
        # Near rows are sharper on the floor.
        weight = np.minimum(contrast, .3)/(x-view.x[0]+.3)
        for _ in range(3):
            slope, offset = np.polyfit(x[use]-config.lookahead_m, SIDE[column[use]], 1, w=weight[use])
            closer = use & (np.abs(SIDE[column]-offset-slope*(x-config.lookahead_m)) < .007)
            if closer.sum() < 6:
                break
            use = closer
    return float(slope), float(offset-slope*config.lookahead_m), float(x[use].min()), float(x[use].max())


def stripe_width(plain, value, view, line):
    """Width in metres of the dark stripe along a line, at half its depth.

    Only the nearest visible rows are used. Further away, blur makes thin joints as wide as tape.
    """
    centre = (line[0]*view.x+line[1]-SIDE[0])/CELL
    reach = int(.036/CELL)
    rows = np.flatnonzero((view.x >= line[2]) & (view.x <= line[3]) &
                          (centre > reach+1) & (centre < len(SIDE)-reach-2))
    rows = rows[np.isfinite(value[rows, np.rint(centre[rows]).astype(int)])][:WIDTH_ROWS]
    if len(rows) < 4:
        return 0.
    across = np.arange(-reach, reach+.01, .25)
    profile = np.mean([row/max(row.mean(), 1.) for row in
                       (np.interp(centre[i]+across, np.arange(len(SIDE)), plain[i]) for i in rows)], axis=0)
    away = np.abs(across*CELL)
    depth = np.median(profile[away > .020])-profile
    deepest = int(np.argmax(np.where(away < .008, depth, -np.inf)))
    light = np.flatnonzero(depth <= depth[deepest]/2)
    left, right = light[light < deepest], light[light > deepest]
    if depth[deepest] <= 0 or not len(left) or not len(right):
        return 0.
    return .25*CELL*(right[0]-left[-1])


def find_faint_lanes(gray, camera, config, faint=FaintConfig(), direction=0.):
    """Lanes as pairs of lines (left, right), each (slope, intercept, first x, last x). Best lane first.

    ``direction`` is where the lane should point, seen from the robot (rad). During a lane change it is
    far from straight ahead.
    """
    turn = int(np.clip(round(np.degrees(direction)/TURN_STEP)*TURN_STEP, -MAX_TURN, MAX_TURN))
    view = floor_view(camera, gray.shape, config, faint, turn)
    plain, value = stripe_filter(gray, view, config.tape_width)
    width = config.lane_width+(config.tape_width if config.width_convention == "inner_edges" else 0)
    width /= np.cos(np.radians(turn))  # measured across the robot, not across the lane
    best, left_step, right_step = lane_scores(line_scores(value, view, faint), width, faint)
    best[:, np.abs(OFFSETS) > faint.centre] = -1.
    lanes = []
    while True:
        i, j = np.unravel_index(np.argmax(best), best.shape)
        if best[i, j] < faint.score:
            return lanes
        lines = [refine(value, view, view.slopes[i+step[i, j, 0]], OFFSETS[j+step[i, j, 1]], config)
                 for step in (left_step, right_step)]
        found = None not in lines
        if found:
            widths = np.array([stripe_width(plain, value, view, line) for line in lines])/config.tape_width
            found = widths.mean() >= faint.min_width and widths.min() >= faint.min_each
        if found:
            lanes.append(tuple(lines))
        best[:, np.abs(OFFSETS-OFFSETS[j]) < (.75*width if found else .02)] = -1.
