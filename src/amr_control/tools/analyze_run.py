#!/usr/bin/env python3
"""Score a recorded Gazebo run (ros2 bag from sim_task.launch.py record:=true).

Computes, over the race (first non-zero motor command until the robot crosses x = 10 m):
completion time [s], RMS/peak lateral error [mm] and peak heading error [deg] of the TRUE pose
against the path being followed, tape contacts and collisions (port of footprintChecks),
saturation time [s], peak/RMS motor current [A]. Prints a readable table, appends one row to
WP4/results/logs/runs.csv and saves the run plot to WP4/results/plots/gazebo_<bag>.png.

Usage:  python3 tools/analyze_run.py ~/wp04_bags/t1_run1 --task 1
Needs a bag recorded with --use-sim-time (the launch file does this), so all times are sim time.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from amr_control.path import build_path, global_nearest, path_reference  # noqa: E402
from amr_control.sim.course import GAZEBO_X_OFFSET, course_for_task, run_metrics  # noqa: E402
from make_plots import RESULTS, plot_run  # noqa: E402
from offline_sim import METRIC_ROWS  # noqa: E402

TOPICS = ["/control/debug", "/sim/ground_truth", "/sim/motor_currents", "/planning/path_segments"]


def read_bag(bag: Path, topics: list[str] = TOPICS) -> dict[str, list]:
    """All messages of the given topics as (bag time [s], message); in Gazebo bags bag time = sim time."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data: dict[str, list] = {topic: [] for topic in topics}
    while reader.has_next():
        topic, raw, stamp = reader.read_next()
        if topic in data:
            data[topic].append((stamp * 1e-9, deserialize_message(raw, types[topic])))
    return data


def analyse(bag: Path, task: int) -> tuple[dict, dict]:
    """Metrics and plot data of one bag."""
    course = course_for_task(task)
    data = read_bag(bag)
    if not data["/control/debug"] or not data["/sim/ground_truth"]:
        raise SystemExit(f"{bag}: no /control/debug or /sim/ground_truth messages. Was record:=true set?")
    debug = np.array([m.data for _, m in data["/control/debug"]])
    moving = np.nonzero(np.abs(debug[:, 12]) + np.abs(debug[:, 13]) > 0)[0]
    if len(moving) == 0:
        raise SystemExit(f"{bag}: the controller never sent a non-zero voltage (check the RUN state).")
    t0 = debug[moving[0], 0]
    truth = []
    for _, m in data["/sim/ground_truth"]:
        q = m.pose.pose.orientation
        truth.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x + GAZEBO_X_OFFSET,
                      m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)),
                      m.twist.twist.linear.x])
    truth = np.array(truth)
    truth = truth[truth[:, 0] >= t0]
    plans = [(t, np.array(m.data)) for t, m in data["/planning/path_segments"]] or [(t0, course.initial_segments())]
    paths = [build_path(segments, 0.005) for _, segments in plans]
    e_y, e_psi, index, active = [], [], 0, -1
    for t, x, y, psi, v in truth:
        k = max(0, max((i for i, (tp, _) in enumerate(plans) if tp <= t), default=0))
        if k != active:
            active, index = k, global_nearest(paths[k], x, y)
        zeros = np.zeros(len(paths[k].x))
        index, _, e = path_reference(paths[k], zeros, zeros, index, np.array([x, y, psi, v, 0.0]))
        e_y.append(e[0])
        e_psi.append(e[1])
    crossed = np.nonzero(truth[:, 1] >= course.finish_x)[0]
    T_finish = truth[crossed[0], 0] - t0 if len(crossed) else math.nan
    t_rel = truth[:, 0] - t0
    currents = np.array([[t, *m.data] for t, m in data["/sim/motor_currents"]]) if data["/sim/motor_currents"] \
        else np.zeros((1, 3))
    I = np.column_stack([np.interp(truth[:, 0], currents[:, 0], currents[:, c]) for c in (1, 2)])
    saturated = np.interp(truth[:, 0], debug[:, 0], debug[:, 14]) > 0.5
    Ts = float(np.median(np.diff(truth[:, 0])))
    metrics = run_metrics(t_rel, truth[:, 1:4], np.array(e_y), np.array(e_psi), saturated, I, T_finish, Ts, course)
    race = t_rel <= (T_finish if not math.isnan(T_finish) else np.inf)
    v_est = np.interp(truth[race, 0], debug[:, 0], debug[:, 8])
    metrics["speed_ratio_est_true"] = float(np.mean(v_est[truth[race, 4] > 0.5] / truth[race, 4][truth[race, 4] > 0.5])) \
        if np.any(truth[race, 4] > 0.5) else math.nan
    run = {"t": t_rel, "x": truth[:, 1], "y": truth[:, 2], "x_ref": paths[-1].x, "y_ref": paths[-1].y,
           "e_y": e_y, "e_psi": e_psi, "v": truth[:, 4], "v_ref": np.interp(truth[:, 0], debug[:, 0], debug[:, 10]),
           "t_cmd": debug[:, 0] - t0, "V_R": debug[:, 12], "V_L": debug[:, 13],
           "t_I": currents[:, 0] - t0, "I_R": currents[:, 1], "I_L": currents[:, 2]}
    t_end = debug[moving[-1], 0] - t0 + 1.0  # plots end 1 s after the last non-zero command
    masks = {time_key: np.asarray(run[time_key]) <= t_end for time_key in ("t", "t_cmd", "t_I")}
    for keys, time_key in ((("x", "y", "e_y", "e_psi", "v", "v_ref"), "t"), (("V_R", "V_L"), "t_cmd"),
                           (("I_R", "I_L"), "t_I")):
        for key in keys:
            run[key] = np.asarray(run[key])[masks[time_key]]
    for time_key, mask in masks.items():
        run[time_key] = np.asarray(run[time_key])[mask]
    return metrics, run


def main() -> None:
    parser = argparse.ArgumentParser(description="Score a recorded Gazebo run.")
    parser.add_argument("bag", type=Path)
    parser.add_argument("--task", type=int, choices=[1, 2], required=True)
    parser.add_argument("--label", default="", help="free text for runs.csv, e.g. 'cam 50 ms'")
    args = parser.parse_args()
    metrics, run = analyse(args.bag, args.task)
    print(f"\nGazebo run {args.bag.name} (task {args.task})\n{'quantity':<22}{'value':>10}  unit")
    for key, label, unit, fmt in METRIC_ROWS:
        print(f"{label:<22}{fmt.format(metrics[key]):>10}  {unit}")
    print(f"{'est./true speed':<22}{metrics['speed_ratio_est_true']:>10.3f}  - (1.000 = encoder radius right)")
    ok = metrics["tape_contacts"] == 0 and metrics["collisions"] == 0 and not math.isnan(metrics["T_finish_s"])
    print(f"{'result':<22}{'PASS' if ok else 'FAIL':>10}  (finished, 0 tape contacts, 0 collisions)")
    log = RESULTS / "logs" / "runs.csv"
    new = not log.is_file()
    with log.open("a", newline="") as handle:
        writer = csv.writer(handle)
        if new:
            writer.writerow(["date", "bag", "task", "label", "measured_in", *[k for k, *_ in METRIC_ROWS],
                             "speed_ratio_est_true"])
        writer.writerow([datetime.now().strftime("%Y-%m-%d %H:%M"), args.bag.name, args.task, args.label, "Gazebo",
                         *[f"{metrics[k]:.4g}" for k, *_ in METRIC_ROWS], f"{metrics['speed_ratio_est_true']:.4f}"])
    plot = RESULTS / "plots" / f"gazebo_{args.bag.name}.png"
    plot_run(run, course_for_task(args.task), f"Gazebo, task {args.task} ({args.bag.name}): "
             f"T = {metrics['T_finish_s']:.2f} s, peak e_y = {metrics['ey_peak_mm']:.1f} mm", plot)
    print(f"appended to {log}\nplot saved to {plot}")


if __name__ == "__main__":
    main()
