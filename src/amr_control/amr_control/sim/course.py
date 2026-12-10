"""Course geometry and scoring, SIMULATION / ANALYSIS ONLY (ports of amrSim ``scenarioDef``,
``footprintChecks`` and ``metrics``).

Track frame: x [m] along the road from the start line, y [m] lateral (left +).
Task 1: y = 0 is the lane centre. Task 2: y = 0 is the road centre line; right lane -0.2 m, left +0.2 m.
Gazebo (team worlds): x_track = x_gazebo + 5 m, y_track = y_gazebo.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..path import lane_change_segments

GAZEBO_X_OFFSET = 5.0  # track x = Gazebo x + 5 m (the team tracks are centred at the origin)


@dataclass
class Course:
    """One task: lanes, tapes, obstacles, start pose and robot footprint (all in m / rad)."""

    task: int
    lanes: tuple[float, ...]  # lane centres seen by the camera [m]
    tapes: tuple[float, ...]  # all tape lines [m]
    outer_tapes: tuple[float, ...]  # tapes whose touch costs a point [m]
    obstacles: np.ndarray  # rows [x_centre, y_centre, length, width] [m]
    start: tuple[float, float, float]  # [x, y, psi] (m, m, rad)
    finish_x: float = 10.0  # finish line [m]
    stop_x: float = 10.8  # path end; the robot brakes to 0 before it [m]
    tape_width: float = 0.019  # electrical tape [m]
    track_width: float = 0.1885  # wheel contact distance b [m]
    wheel_width: float = 0.026  # tyre width [m] (estimate)
    body_front: float = 0.20  # body front ahead of the axle [m] (estimate)
    body_rear: float = 0.06  # body rear behind the axle [m] (estimate)
    body_width: float = 0.21  # body width [m] (estimate, limit 0.30 m)
    lidar: dict = field(default_factory=lambda: dict(
        period=0.1, x_offset=0.135, range=4.5, corridor=0.2, confirmations=2, lc_lead=0.1,
        lc_margin=0.4, lc_min=0.6, lc_max=3.0, obstacle_depth=0.2, clearance=0.15))

    def initial_segments(self) -> np.ndarray:
        """Straight path in the start lane up to stop_x."""
        return lane_change_segments(self.start[0], self.start[1], np.zeros((0, 3)), self.stop_x)


def course_for_task(task: int) -> Course:
    """Course geometry matching the team Gazebo worlds (scenarioDef)."""
    if task == 1:
        return Course(1, (0.0,), (-0.2, 0.2), (-0.2, 0.2), np.zeros((0, 4)), (0.0, 0.0, 0.0))
    obstacles = np.array([[4.0, -0.2, 0.2, 0.2], [8.0, 0.2, 0.2, 0.2]])
    return Course(2, (-0.2, 0.2), (-0.4, 0.0, 0.4), (-0.4, 0.4), obstacles, (0.0, -0.2, 0.0))


def footprint_checks(poses: np.ndarray, course: Course) -> tuple[int, int]:
    """Tape touches and obstacle collisions along true poses [x, y, psi] (footprintChecks).

    A wheel touches a tape when its contact patch overlaps the tape band; each new touch of one
    wheel is 1 point. Only outer borders count (crossing the Task 2 centre line is the lane change).
    """
    half = (course.wheel_width + course.tape_width) / 2
    tapes = np.array(course.outer_tapes)
    contacts = collisions = 0
    prev_touch = np.zeros((2, len(tapes)), dtype=bool)
    prev_hit = np.zeros(len(course.obstacles), dtype=bool)
    corners_body = np.array([[course.body_front, -course.body_rear, -course.body_rear, course.body_front],
                             np.array([1, 1, -1, -1]) * course.body_width / 2])
    for x, y, psi in poses:
        wheels = np.array([[y + course.track_width / 2 * math.cos(psi)], [y - course.track_width / 2 * math.cos(psi)]])
        touch = np.abs(wheels - tapes) < half
        contacts += int(np.count_nonzero(touch & ~prev_touch))
        prev_touch = touch
        rotation = np.array([[math.cos(psi), -math.sin(psi)], [math.sin(psi), math.cos(psi)]])
        corners = rotation @ corners_body + np.array([[x], [y]])
        hit = np.array([
            corners[0].max() > ox - lx / 2 and corners[0].min() < ox + lx / 2
            and corners[1].max() > oy - wy / 2 and corners[1].min() < oy + wy / 2
            for ox, oy, lx, wy in course.obstacles], dtype=bool)
        collisions += int(np.count_nonzero(hit & ~prev_hit))
        prev_hit = hit
    return contacts, collisions


def run_metrics(t: np.ndarray, poses: np.ndarray, e_y: np.ndarray, e_psi: np.ndarray, saturated: np.ndarray,
                currents: np.ndarray, T_finish: float, Ts: float, course: Course) -> dict:
    """Race metrics (metrics): start until the finish line; errors from the TRUE pose vs the path."""
    race = np.ones(len(t), dtype=bool) if math.isnan(T_finish) else t <= T_finish + 1e-9
    contacts, collisions = footprint_checks(poses[race], course)
    I = currents[race]
    return {
        "T_finish_s": T_finish,
        "ey_rms_mm": 1e3 * float(np.sqrt(np.mean(e_y[race] ** 2))),
        "ey_peak_mm": 1e3 * float(np.max(np.abs(e_y[race]))),
        "epsi_rms_deg": math.degrees(float(np.sqrt(np.mean(e_psi[race] ** 2)))),
        "epsi_peak_deg": math.degrees(float(np.max(np.abs(e_psi[race])))),
        "tape_contacts": contacts,
        "collisions": collisions,
        "sat_time_s": Ts * int(np.count_nonzero(saturated[race])),
        "I_peak_A": float(np.max(np.abs(I))),
        "I_rms_A": float(np.sqrt(np.mean(I**2))),
    }
