"""Camera tilt, sideways lean and height from pictures of one lane, taken from several robot positions.

In every picture the two tapes must be parallel and lane_width apart on the floor. That fixes the
tilt, the lean and the height without knowing where the robot stood. Only the yaw needs a robot
that stood straight in the lane.
"""

from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from amr_perception.core.lane import preprocess, stripe_pixels

OPTICAL = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)  # optical axes in the camera body
MIN_POSITIONS = 3


@dataclass(frozen=True)
class CameraPose:
    rpy_deg: tuple
    height_m: float
    error_px: float         # how well straight parallel tapes explain the pictures
    uncertainty_deg: float  # of tilt and lean


def rotation(rpy_deg):
    return Rotation.from_euler("xyz", rpy_deg, degrees=True).as_matrix() @ OPTICAL


def on_floor(points, rpy_deg, height):
    """Floor position (forward, left) of undistorted camera points, from the point under the lens."""
    rays = np.column_stack((points, np.ones(len(points)))) @ rotation(rpy_deg).T
    with np.errstate(divide="ignore", invalid="ignore"):
        return rays[:, :2]*np.where(rays[:, 2] < -1e-6, -height/rays[:, 2], np.nan)[:, None]


def find_tapes(image, k, d, config, rpy_deg, height):
    """The left and right tape as the two ends of each (undistorted), or None. The pose may be rough."""
    mask = preprocess(image, config)[3]
    tapes = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        runs = stripe_pixels(contour, mask) if cv2.contourArea(contour) >= config.min_area else []
        if len(runs) < 20:
            continue
        a, b, rows = np.array(runs, float).T
        points = cv2.undistortPoints(np.column_stack(((a+b)/2, rows)).reshape(-1, 1, 2), k, d).reshape(-1, 2)
        vx, vy, x, y = cv2.fitLine(points.astype(np.float32), cv2.DIST_HUBER, 0, .001, .001).ravel()
        along = (points-[x, y]) @ [vx, vy]
        across = (points-[x, y]) @ [-vy, vx]
        if np.sqrt(np.mean(across**2))*k[0, 0] > 2:  # not a straight tape
            continue
        ends = np.array([x, y])+np.outer(np.percentile(along, [3, 97]), [vx, vy])
        floor = on_floor(ends, rpy_deg, height)
        if np.isfinite(floor).all():
            tapes.append((np.interp(.5, *floor[np.argsort(floor[:, 0])].T), ends))
    pairs = [(abs(abs(p[0]-q[0])-config.lane_width), max(p, q, key=lambda t: t[0])[1], min(p, q, key=lambda t: t[0])[1])
             for p, q in combinations(tapes, 2)]
    best = min(pairs, key=lambda p: p[0], default=(np.inf,))
    return best[1:] if best[0] < .4*config.lane_width else None


def solve(pictures, k, rpy_deg, height, lane_width):
    """Best camera pose for [(left tape, right tape), ...]. rpy_deg and height are the present values."""
    if len(pictures) < MIN_POSITIONS:
        raise ValueError(f"Save at least {MIN_POSITIONS} positions")
    roll0, pitch0, yaw = rpy_deg

    def errors(v):
        turn, out = rotation((roll0+v[0], pitch0+v[1], yaw)), []
        for i, tapes in enumerate(pictures):
            centre, heading = v[3+2*i:5+2*i]
            direction = np.array([np.cos(heading), np.sin(heading), 0]) @ turn
            for side, ends in zip((1, -1), tapes):
                shift = centre+side*lane_width/2
                point = np.array([-np.sin(heading)*shift, np.cos(heading)*shift, -(height+v[2]/100)]) @ turn
                plane = np.cross(direction, point)
                out += list((np.column_stack((ends, [1, 1])) @ plane)/np.hypot(*plane[:2])*k[0, 0])
        return np.array(out)

    start = [0., 0., 0.]
    for left, right in pictures:
        lines = [np.polyfit(*on_floor(ends, rpy_deg, height).T, 1) for ends in (left, right)]
        start += [np.mean([line[1] for line in lines]), np.arctan(np.mean([line[0] for line in lines]))]
    fit = least_squares(errors, start, x_scale="jac", loss="soft_l1")
    rms = float(np.sqrt(np.mean(errors(fit.x)**2)))
    try:
        spread = np.sqrt(np.diag(np.linalg.inv(fit.jac.T @ fit.jac)))*max(rms, .5)
    except np.linalg.LinAlgError as error:
        raise ValueError("The positions are too similar") from error
    # A robot that stands straight sees the lane at angle 0. What is left is camera yaw.
    headings = np.degrees(fit.x[4::2])
    roll = (roll0+fit.x[0]+180) % 360-180
    return CameraPose((float(roll), float(pitch0+fit.x[1]), float(yaw-np.median(headings))),
                      float(height+fit.x[2]/100), rms, float(max(spread[:2])))
