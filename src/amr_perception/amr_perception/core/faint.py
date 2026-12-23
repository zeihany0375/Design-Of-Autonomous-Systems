"""Find a lane whose tape is hardly darker than the floor, such as tape on shiny speckled granite.

Glare makes that tape grey and the specks cut it into pieces, so lane.py finds no connected shape.
Here every dark run of about tape width in every image row is one point on the floor. Points on
one straight line are joined, and two lines are a lane only if they also look like one:
one lane width apart, parallel, and darker than the floor beside them over their whole length.
"""

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass(frozen=True)
class FaintConfig:
    blur: int = 3                   # px, smooths out small specks
    ratio: float = 0.91             # tape is darker than this fraction of the floor just before and behind it
    rows: int = 31                  # image rows compared for that
    near: float = 0.45              # m, closer tape is outside the picture
    far: float = 1.15               # m, further tape is too thin
    width: tuple = (0.4, 2.2)       # dark runs of this many tape widths are used
    reach: float = 0.007            # m, a point this close to a line belongs to it
    cover: float = 0.36             # part of the distance from near to far where a line must have points
    contrast: float = 0.05          # how much darker than the average of both sides, middle value along the line
    side_contrast: float = 0.0      # and than the darker side. The edge of a reflection has only one bright side
    spacing: float = 0.05           # m, allowed spacing error
    # A small tilt of the robot makes the lanes look wider and also spread apart, always in this ratio.
    spread: float = 1.6             # change of slope difference per metre of spacing error
    parallel: float = 0.05          # allowed slope difference that such a tilt does not explain


SLOPES = np.tan(np.radians(np.arange(-14., 14.1, 1.)))
OFFSETS = np.arange(-.5, .501, .005)
BIN = .02                           # m
ACROSS = np.arange(-.032, .0321, .002)  # m, places across the tape where the brightness is read


def tape_points(gray, camera, config, faint):
    around = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, np.ones((faint.rows, 1), np.uint8))
    dark = (gray < faint.ratio*around) & (around >= config.auto_min_floor)
    dark[:int(len(gray)*config.roi_top)] = False
    change = np.diff(np.pad((dark & camera.near_floor(gray.shape, config)).astype(np.int8), ((0, 0), (1, 1))), axis=1)
    row, first = np.nonzero(change == 1)
    last = np.nonzero(change == -1)[1]-1
    keep = (first > 0) & (last < gray.shape[1]-1) & (last > first)
    row, first, last = row[keep], first[keep], last[keep]
    a = camera.ground(np.column_stack((first-.5, row)), config, keep_invalid=True)
    b = camera.ground(np.column_stack((last+.5, row)), config, keep_invalid=True)
    width = np.abs(a[:, 1]-b[:, 1])/config.tape_width
    points = (a+b)/2
    with np.errstate(invalid="ignore"):
        return points[(width > faint.width[0]) & (width < faint.width[1]) &
                      (points[:, 0] > faint.near) & (points[:, 0] < faint.far)]


def straight_lines(points, config, faint):
    """Lines [(slope, intercept, first x, last x)] with points along enough of their length."""
    bins = int(round((faint.far-faint.near)/BIN))
    if len(points) < 6:
        return []
    x, y = points.T
    place = np.minimum(((x-faint.near)/BIN).astype(int), bins-1)
    ahead = y-SLOPES[:, None]*(x-config.lookahead_m)
    seen = np.zeros((len(SLOPES), len(OFFSETS), bins), bool)
    steps = int(np.ceil(faint.reach/(OFFSETS[1]-OFFSETS[0])))
    nearest = np.rint((ahead-OFFSETS[0])/(OFFSETS[1]-OFFSETS[0])).astype(int)
    s = np.broadcast_to(np.arange(len(SLOPES))[:, None], ahead.shape)
    p = np.broadcast_to(place, ahead.shape)
    for step in range(-steps, steps+1):
        k = nearest+step
        good = (k >= 0) & (k < len(OFFSETS))
        good[good] = np.abs(ahead[good]-OFFSETS[k[good]]) <= faint.reach
        seen[s[good], k[good], p[good]] = True
    votes, found = seen.sum(2), []
    for _ in range(8):
        i, k = np.unravel_index(np.argmax(votes), votes.shape)
        if votes[i, k] < faint.cover*bins:
            break
        slope, intercept = SLOPES[i], OFFSETS[k]-SLOPES[i]*config.lookahead_m
        votes[:, np.abs(OFFSETS-OFFSETS[k]) < .03] = 0
        for _ in range(3):
            on = np.abs(y-slope*x-intercept) <= faint.reach
            if on.sum() < 6:
                break
            slope, intercept = np.polyfit(x[on], y[on], 1)
        on = np.abs(y-slope*x-intercept) <= faint.reach
        if on.sum() >= 6 and len(np.unique(place[on])) >= faint.cover*bins:
            found.append((slope, intercept, x[on].min(), x[on].max()))
    return found


def darker_than_floor(gray, camera, line, config, faint):
    """True if the line is darker than the floor on both sides, measured along its whole visible length."""
    x = np.arange(faint.near, faint.far, .01)
    floor = np.stack((np.broadcast_to(x[:, None], (len(x), len(ACROSS))), line[0]*x[:, None]+line[1]+ACROSS), -1)
    pixels = camera.pixels(floor.reshape(-1, 2), config.floor_z)
    if pixels is None:
        return False
    pixels = pixels.reshape(len(x), len(ACROSS), 2)
    inside = ((pixels >= 0) & (pixels < (gray.shape[1], gray.shape[0]))).all((1, 2))
    if inside.sum() < 15:
        return False
    value = gray[pixels[inside][..., 1], pixels[inside][..., 0]].astype(float)
    tape = value[:, np.abs(ACROSS) < .0075].mean(1)
    right, left = value[:, ACROSS < -.015].mean(1), value[:, ACROSS > .015].mean(1)
    both = np.maximum((left+right)/2, 1.)
    return (np.median((both-tape)/both) >= faint.contrast and
            np.median((np.minimum(left, right)-tape)/both) >= faint.side_contrast)


def find_faint_lanes(gray, camera, config, faint=FaintConfig()):
    """Pairs of lines (left, right), each as (slope, intercept, first x, last x)."""
    smooth = cv2.GaussianBlur(gray, (faint.blur, faint.blur), 0)
    lines = straight_lines(tape_points(smooth, camera, config, faint), config, faint)
    lines.sort(key=lambda line: line[0]*config.lookahead_m+line[1], reverse=True)
    width = config.lane_width+(config.tape_width if config.width_convention == "inner_edges" else 0)
    pairs = []
    for i, left in enumerate(lines):
        for right in lines[i+1:]:
            slope = (left[0]+right[0])/2
            gap = (left[0]-right[0])*config.lookahead_m+left[1]-right[1]
            error = gap/np.hypot(1, slope)-width
            if (abs(error) <= faint.spacing and
                    abs(left[0]-right[0]-faint.spread*error) <= faint.parallel):
                pairs.append((left, right))
    dark = {line: darker_than_floor(gray, camera, line, config, faint) for pair in pairs for line in pair}
    return [pair for pair in pairs if dark[pair[0]] and dark[pair[1]]]
