#!/usr/bin/env python3
"""Offline closed-loop simulation of controller C1 (Python twin of MATLAB wp04_sim.m, no ROS needed).

Runs the real ``ControllerCore`` (the code inside the ROS node) against the robot model:
plant ``robot()`` with RK4 at 1 ms; camera at 30 Hz (offset and heading to the nearest lane,
stamped at capture, delivered after cam_delay); encoder + IMU every 10 ms (delivered after
enc_delay); commands act after act_delay; Task 2 LiDAR rule every 100 ms with the robot's own
estimate. All timing runs on an integer millisecond clock, exactly like the MATLAB version.

Usage:
    python tools/offline_sim.py --task 2                 # one run, readable summary table
    python tools/offline_sim.py --task 1 --cam-delay 0.2 --csv run.csv
    python tools/offline_sim.py --sweep                  # latency sweep 50/100/150/200 ms, both tasks
Output columns of --csv: see LOG_COLUMNS (units in the names).
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_control.params import load_core  # noqa: E402
from amr_control.feedforward import robot  # noqa: E402
from amr_control.path import global_nearest, path_reference  # noqa: E402
from amr_control.sim.course import course_for_task, run_metrics  # noqa: E402
from amr_control.sim.task2_ref_stub import LaneChangeRule  # noqa: E402

LOG_COLUMNS = [
    "time_s", "x_m", "y_m", "psi_rad", "v_mps", "omega_radps",
    "xpred_m", "ypred_m", "psipred_rad", "vpred_mps", "omegapred_radps",
    "e_y_m", "e_psi_rad", "e_v_mps", "e_omega_radps",
    "v_ref_mps", "a_ref_mps2", "omega_ref_radps", "alpha_ref_radps2",
    "V_R_V", "V_L_V", "saturated", "I_R_A", "I_L_A", "camera_age_s", "index", "mode", "y_path_m",
    "V_R_applied_V", "V_L_applied_V",
]
MODE_CODES = {"WAIT": 0, "TRACK": 1, "DEAD_RECKON": 2, "STOPPING": 3, "DONE": 4, "STOPPED": 5, "FAULT": 6}


def lidar_detect(X: np.ndarray, estimate: np.ndarray, course, rule: LaneChangeRule):
    """Nearest obstacle front face in the target lane, seen from the TRUE LiDAR position and
    converted to the track frame with the ESTIMATED pose (MATLAB lidarDetect)."""
    L = course.lidar
    best, detection = math.inf, None
    c, s = math.cos(X[2]), math.sin(X[2])
    lidar_true = X[:2] + L["x_offset"] * np.array([c, s])
    ce, se = math.cos(estimate[2]), math.sin(estimate[2])
    lidar_est = estimate[:2] + L["x_offset"] * np.array([ce, se])
    for ox, oy, lx, _ in course.obstacles:
        d = np.array([ox - lx / 2, oy]) - lidar_true
        rel = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])  # robot frame
        if rel[0] <= 0 or np.linalg.norm(rel) > L["range"]:
            continue
        world = lidar_est + np.array([ce * rel[0] - se * rel[1], se * rel[0] + ce * rel[1]])
        if world[0] > rule.last_x + 0.3 and abs(world[1] - rule.target) < L["corridor"] and rel[0] < best:
            best, detection = rel[0], (float(world[0]), float(world[1]))
    return detection


def simulate(task: int, cam_delay: float = 0.05, cam_rate: float = 30.0, enc_delay: float = 0.01,
             act_delay: float = 0.01, y0: float = 0.0, psi0: float = 0.0, t_max: float = 30.0,
             config_dir: Path | None = None, return_path: bool = False):
    """One run. Returns the per-step log (rows as LOG_COLUMNS) and the metrics dict
    (and the final path the controller followed when return_path is True)."""
    course = course_for_task(task)
    core, P = load_core(config_dir, lane_centres=course.lanes, actuation_delay=act_delay)
    core.set_path(course.initial_segments())
    core.set_task_state("RUN", 0.0)
    rule = LaneChangeRule(course)
    ms_cam, ms_enc, ms_act = round(1000 * cam_delay), round(1000 * enc_delay), round(1000 * act_delay)
    X = np.array([course.start[0], course.start[1] + y0, course.start[2] + psi0, 0, 0, 0, 0], dtype=float)
    frames: list[tuple[int, int, float, float]] = []
    next_frame = [0]
    encoder_pending: list[tuple[float, float, float, int]] = []
    plant_commands: list[tuple[int, np.ndarray]] = []
    truth_index, truth_path, T_finish = 0, None, math.nan
    rows = []

    def capture(ms: int) -> None:
        if ms != round(1000 * next_frame[0] / cam_rate):
            return
        lane = course.lanes[int(np.argmin(np.abs(np.array(course.lanes) - X[1])))]
        frames.append((ms, ms + ms_cam, X[1] - lane, X[2]))
        next_frame[0] += 1

    def plant_command(ms: int) -> np.ndarray:
        for issued, U in reversed(plant_commands):
            if issued + ms_act <= ms:
                return U
        return np.zeros(2)

    capture(0)
    for k in range(round(t_max / P.Ts)):
        ms = 10 * k
        t = ms / 1000
        encoder_pending.append((t, X[3], X[4], ms + ms_enc))
        for sample in [p for p in encoder_pending if p[3] <= ms]:
            core.add_encoder(*sample[:3])
        encoder_pending = [p for p in encoder_pending if p[3] > ms]
        delivered = [f for f in frames if f[1] <= ms]
        if delivered:
            core.add_camera(delivered[-1][0] / 1000, delivered[-1][2], delivered[-1][3], 0.0)
        if task == 2 and ms % round(1000 * course.lidar["period"]) == 0:
            estimate = np.array(course.start) if core.X_pred_last is None else core.X_pred_last[:3]
            segments = rule.update(lidar_detect(X, estimate, course, rule), float(estimate[0]))
            if segments is not None:
                core.set_path(segments)
        result = core.step(t)
        plant_commands.append((ms, result.U.copy()))
        if truth_path is not core.path:
            truth_path, truth_index = core.path, global_nearest(core.path, X[0], X[1])
        truth_index, _, e_true = path_reference(core.path, core.v, core.dvds, truth_index, X[:5])
        U_applied = plant_command(ms)
        w = np.array([X[3] + P.b * X[4] / 2, X[3] - P.b * X[4] / 2]) / P.r
        current = (U_applied - P.k_e * w) / P.R_a
        rows.append([t, *X[:5], *result.X_pred, *e_true, *result.ref, *result.U, float(result.saturated),
                     *current, result.camera_age, result.index + 1, MODE_CODES[result.mode],
                     core.path.y[min(result.index, len(core.path.y) - 1)], *U_applied])
        if core.done and abs(X[3]) < 0.01:
            break
        for m in range(ms + 1, ms + 11):  # plant: 10 RK4 steps of 1 ms
            U, h = plant_command(m - 1), 1e-3
            k1 = robot(X, U, P)
            k2 = robot(X + h / 2 * k1, U, P)
            k3 = robot(X + h / 2 * k2, U, P)
            k4 = robot(X + h * k3, U, P)
            X = X + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            capture(m)
            if math.isnan(T_finish) and X[0] >= course.finish_x:
                T_finish = m / 1000
    log = np.array(rows)
    metrics = run_metrics(log[:, 0], log[:, 1:4], log[:, 11], log[:, 12], log[:, 21] > 0.5, log[:, 22:24],
                          T_finish, P.Ts, course)
    return (log, metrics, core.path) if return_path else (log, metrics)


METRIC_ROWS = [  # (key, label, unit, format)
    ("T_finish_s", "completion time", "s", "{:.2f}"), ("ey_rms_mm", "lateral error RMS", "mm", "{:.2f}"),
    ("ey_peak_mm", "lateral error peak", "mm", "{:.2f}"), ("epsi_peak_deg", "heading error peak", "deg", "{:.2f}"),
    ("tape_contacts", "tape contacts", "-", "{:d}"), ("collisions", "obstacle collisions", "-", "{:d}"),
    ("sat_time_s", "saturation time", "s", "{:.2f}"), ("I_peak_A", "peak current", "A", "{:.2f}"),
    ("I_rms_A", "RMS current", "A", "{:.2f}"),
]


def print_metrics(title: str, metrics: dict) -> None:
    """Readable aligned table of one run."""
    print(f"\n{title}\n{'quantity':<22}{'value':>10}  unit")
    for key, label, unit, fmt in METRIC_ROWS:
        print(f"{label:<22}{fmt.format(metrics[key]):>10}  {unit}")
    ok = metrics["tape_contacts"] == 0 and metrics["collisions"] == 0 and not math.isnan(metrics["T_finish_s"])
    print(f"{'result':<22}{'PASS' if ok else 'FAIL':>10}  (finished, 0 tape contacts, 0 collisions)")


def save_csv(path: Path, log: np.ndarray) -> None:
    """Write the log with a header row (units in the column names)."""
    np.savetxt(path, log, delimiter=",", header=",".join(LOG_COLUMNS), comments="", fmt="%.10g")


def main() -> None:
    parser = argparse.ArgumentParser(description="Offline closed-loop run of controller C1.")
    parser.add_argument("--task", type=int, choices=[1, 2], default=1)
    parser.add_argument("--cam-delay", type=float, default=0.05, help="camera capture-to-use delay [s]")
    parser.add_argument("--y0", type=float, default=0.0, help="start offset from the lane centre [m]")
    parser.add_argument("--csv", type=Path, help="write the per-step log to this CSV file")
    parser.add_argument("--sweep", action="store_true", help="latency sweep 50/100/150/200 ms, both tasks")
    args = parser.parse_args()
    if not args.sweep:
        log, metrics = simulate(args.task, cam_delay=args.cam_delay, y0=args.y0)
        print_metrics(f"Offline run: task {args.task}, camera delay {1000 * args.cam_delay:.0f} ms", metrics)
        if args.csv:
            save_csv(args.csv, log)
            print(f"log written to {args.csv}")
        return
    print(f"\n{'task':<6}{'delay [ms]':>11}{'T [s]':>8}{'ey peak [mm]':>14}{'epsi peak [deg]':>17}"
          f"{'contacts':>10}{'sat [s]':>9}  result")
    for task in (1, 2):
        for delay in (0.05, 0.10, 0.15, 0.20):
            _, m = simulate(task, cam_delay=delay)
            ok = m["tape_contacts"] == 0 and m["collisions"] == 0 and not math.isnan(m["T_finish_s"])
            print(f"{task:<6}{1000 * delay:>11.0f}{m['T_finish_s']:>8.2f}{m['ey_peak_mm']:>14.2f}"
                  f"{m['epsi_peak_deg']:>17.2f}{m['tape_contacts']:>10d}{m['sat_time_s']:>9.2f}  {'PASS' if ok else 'FAIL'}")


if __name__ == "__main__":
    main()
