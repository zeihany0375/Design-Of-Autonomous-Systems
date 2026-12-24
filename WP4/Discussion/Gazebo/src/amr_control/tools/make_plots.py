#!/usr/bin/env python3
"""Result plots for Discussion/Results (one style everywhere: reference dashed, robot solid, same colours).

* ``plot_run(...)``: 6-panel figure of one run (track with tapes and obstacles, e_y, e_psi, v vs v_ref,
  voltages, currents). Used by analyze_run.py (Gazebo) and by this script (offline Python).
* ``python tools/make_plots.py``: regenerates the offline plots: both tasks, the MATLAB-vs-Python
  overlay (needs test/data/ref_closed_loop_task*.csv from wp04_dumpReference.m), the latency sweep, and
  the ControllerTest.m and Simulink figures (CSV written by MATLAB, which cannot export figures in batch mode).
All PNGs are 150 dpi with titles, labelled axes with units, legends and grids.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from amr_control.sim.course import Course, course_for_task  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
RESULTS = REPO / "offline_results"                      # offline Python plots (this script run on its own)
GAZEBO_RESULTS = REPO.parent / "Results" / "Gazebo"    # scored Gazebo runs (analyze_run.py)
COLOURS = {"reference": "#1f77b4", "robot": "#d62728", "right": "#2ca02c", "left": "#9467bd",
           "matlab": "#1f77b4", "python": "#ff7f0e", "tape": "black", "obstacle": "#c49a6c", "limit": "grey"}
plt.rcParams.update({"font.size": 10, "axes.grid": True, "figure.dpi": 100, "legend.fontsize": 9})


def draw_course(ax, course: Course) -> None:
    """Tape lines (black bands) and obstacles (brown boxes) in the track frame."""
    for y in course.tapes:
        ax.axhspan(y - course.tape_width / 2, y + course.tape_width / 2, color=COLOURS["tape"], lw=0)
    for ox, oy, lx, wy in course.obstacles:
        ax.add_patch(plt.Rectangle((ox - lx / 2, oy - wy / 2), lx, wy, color=COLOURS["obstacle"], label="obstacle"))
    ax.axvline(course.finish_x, color=COLOURS["limit"], ls=":", label="finish line")


def plot_run(run: dict, course: Course, title: str, out: Path) -> None:
    """run keys: t, x, y, x_ref, y_ref, e_y, e_psi, v, v_ref, t_cmd, V_R, V_L, t_I, I_R, I_L (SI units)."""
    fig = plt.figure(figsize=(11, 8.5))
    grid = fig.add_gridspec(3, 2)
    ax = fig.add_subplot(grid[0, :])
    draw_course(ax, course)
    ax.plot(run["x_ref"], run["y_ref"], "--", color=COLOURS["reference"], label="reference path")
    ax.plot(run["x"], run["y"], "-", color=COLOURS["robot"], label="robot (true)")
    ax.set(xlim=(-0.2, 11), ylim=(-0.5, 0.5), xlabel="x [m]", ylabel="y [m]", title="Track (tapes black, obstacles brown)")
    handles, labels = ax.get_legend_handles_labels()
    unique = dict(zip(labels, handles))
    ax.legend(unique.values(), unique.keys(), loc="upper right", ncol=4)
    panels = [
        (grid[1, 0], [("e_y", 1e3, "-", "robot", "lateral error e_y")], "e_y [mm]", "Lateral error"),
        (grid[1, 1], [("e_psi", 180 / math.pi, "-", "robot", "heading error e_psi")], "e_psi [deg]", "Heading error"),
        (grid[2, 0], [("v_ref", 1, "--", "reference", "reference v_ref"), ("v", 1, "-", "robot", "robot v")],
         "v [m/s]", "Speed"),
    ]
    for cell, series, ylabel, name in panels:
        a = fig.add_subplot(cell)
        for key, scale, style, colour, label in series:
            a.plot(run["t"], np.asarray(run[key]) * scale, style, color=COLOURS[colour], label=label)
        a.set(xlabel="t [s]", ylabel=ylabel, title=name)
        a.legend(loc="best")
    a = fig.add_subplot(grid[2, 1])
    a.plot(run["t_cmd"], run["V_R"], color=COLOURS["right"], label="V_R (right)")
    a.plot(run["t_cmd"], run["V_L"], color=COLOURS["left"], label="V_L (left)")
    a2 = a.twinx()
    a2.plot(run["t_I"], run["I_R"], ":", color=COLOURS["right"], label="I_R")
    a2.plot(run["t_I"], run["I_L"], ":", color=COLOURS["left"], label="I_L")
    a2.set_ylabel("motor current [A] (dotted)")
    a2.grid(False)
    a.set(xlabel="t [s]", ylabel="motor voltage [V]", title="Motor voltages and currents")
    lines = a.get_legend_handles_labels()
    lines2 = a2.get_legend_handles_labels()
    a.legend(lines[0] + lines2[0], lines[1] + lines2[1], loc="lower right", ncol=2)
    fig.suptitle(title, fontsize=13, fontweight="bold")
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)
    plt.close(fig)


def run_from_offline_log(log: np.ndarray) -> dict:
    """Map an offline_sim / wp04_sim log (LOG_COLUMNS) to plot_run keys."""
    t = log[:, 0]
    return {"t": t, "x": log[:, 1], "y": log[:, 2], "x_ref": None, "y_ref": None, "e_y": log[:, 11],
            "e_psi": log[:, 12], "v": log[:, 4], "v_ref": log[:, 15], "t_cmd": t, "V_R": log[:, 19],
            "V_L": log[:, 20], "t_I": t, "I_R": log[:, 22], "I_L": log[:, 23]}


def offline_plots() -> None:
    """Offline task plots, MATLAB-vs-Python overlay and latency sweep."""
    from offline_sim import simulate

    data = Path(__file__).resolve().parents[1] / "test" / "data"
    for task in (1, 2):
        course = course_for_task(task)
        log, metrics, path = simulate(task, return_path=True)
        run = run_from_offline_log(log)
        run["x_ref"], run["y_ref"] = path.x, path.y
        plot_run(run, course, f"Offline Python, task {task}: T = {metrics['T_finish_s']:.2f} s, "
                 f"peak e_y = {metrics['ey_peak_mm']:.1f} mm", RESULTS / "plots" / f"offline_task{task}.png")
        ref_file = data / f"ref_closed_loop_task{task}.csv"
        if ref_file.is_file():
            overlay(task, log, np.loadtxt(ref_file, delimiter=",", skiprows=1))
    latency_sweep()
    controllertest_plots()
    simulink_plots()


def controllertest_plots() -> None:
    """Figures of the original ControllerTest.m runs (CSV from WP4/matlab/wp04_runControllerTest.m)."""
    for task in (1, 2):
        file = RESULTS / "logs" / f"controllertest_task{task}.csv"
        if not file.is_file():
            print(f"{file.name} missing: run wp04_runControllerTest in MATLAB first (plot skipped).")
            continue
        r = np.loadtxt(file, delimiter=",", skiprows=1)
        run = {"t": r[:, 0], "x": r[:, 1], "y": r[:, 2], "x_ref": r[:, 6], "y_ref": r[:, 7], "e_y": r[:, 10],
               "e_psi": r[:, 11], "v": r[:, 4], "v_ref": r[:, 8], "t_cmd": r[:, 0], "V_R": r[:, 14], "V_L": r[:, 15],
               "t_I": r[:, 0], "I_R": r[:, 20], "I_L": r[:, 21]}
        finish = r[np.nonzero(r[:, 1] >= 10.0)[0][0], 0] if np.any(r[:, 1] >= 10.0) else math.nan
        plot_run(run, course_for_task(task), f"Original ControllerTest.m, task {task}, gear 1:10.65 "
                 f"(own motor data, no added mass, no delays): T = {finish:.2f} s", RESULTS / "plots" /
                 f"controllertest_task{task}.png")


def simulink_plots() -> None:
    """Figures of the Simulink model AMR_C1 runs (CSV from WP4/matlab/wp04_runSimulink.m)."""
    for task in (1, 2):
        file = RESULTS / "logs" / f"simulink_task{task}.csv"
        if not file.is_file():
            print(f"{file.name} missing: run wp04_runSimulink in MATLAB first (plot skipped).")
            continue
        r = np.loadtxt(file, delimiter=",", skiprows=1)
        fig, axes = plt.subplots(3, 1, figsize=(10, 8))
        draw_course(axes[0], course_for_task(task))
        axes[0].plot(r[:, 1], r[:, 2], "-", color=COLOURS["robot"], label="robot (true)")
        axes[0].set(xlim=(-0.2, 11), ylim=(-0.5, 0.5), xlabel="x [m]", ylabel="y [m]", title="Track")
        axes[1].plot(r[:, 0], r[:, 8] * 1e3, "-", color=COLOURS["robot"], label="e_y seen by the controller")
        axes[1].set(xlabel="t [s]", ylabel="e_y [mm]", title="Lateral error (estimated pose)")
        axes[2].plot(r[:, 0], r[:, 6], color=COLOURS["right"], label="V_R (right)")
        axes[2].plot(r[:, 0], r[:, 7], color=COLOURS["left"], label="V_L (left)")
        axes[2].set(xlabel="t [s]", ylabel="motor voltage [V]", title="Motor voltages")
        for a in axes:
            handles, labels = a.get_legend_handles_labels()
            unique = dict(zip(labels, handles))
            a.legend(unique.values(), unique.keys(), loc="upper right", ncol=4)
        fig.suptitle(f"Simulink model AMR_C1, task {task} (identical to wp04_sim: max |dU| < 1e-4 V)", fontsize=12)
        fig.tight_layout()
        fig.savefig(RESULTS / "plots" / f"simulink_task{task}.png", dpi=150)
        plt.close(fig)


def overlay(task: int, python_log: np.ndarray, matlab_log: np.ndarray) -> None:
    """MATLAB (wp04_sim) vs Python (offline_sim): voltages and lateral error on the same axes."""
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    n = min(len(python_log), len(matlab_log))
    for ax, column, scale, label in ((axes[0], 19, 1, "V_R [V]"), (axes[1], 11, 1e3, "e_y [mm]")):
        ax.plot(matlab_log[:, 0], matlab_log[:, column] * scale, "-", lw=2.5, color=COLOURS["matlab"], label="MATLAB wp04_sim")
        ax.plot(python_log[:, 0], python_log[:, column] * scale, "--", color=COLOURS["python"], label="Python offline_sim")
        ax.set(ylabel=label)
        ax.legend(loc="best")
    diff = np.abs(python_log[:n, 19:21] - matlab_log[:n, 19:21]).max(axis=1)
    axes[2].semilogy(python_log[:n, 0], np.maximum(diff, 1e-16), color=COLOURS["robot"], label="max |dU| per step")
    axes[2].axhline(1e-3, color=COLOURS["limit"], ls=":", label="test limit 1e-3 V")
    axes[2].set(xlabel="t [s]", ylabel="|U_py - U_mat| [V]")
    axes[2].legend(loc="best")
    axes[0].set_title(f"Closed-loop equivalence, task {task}: MATLAB vs Python (max difference {diff.max():.1e} V)")
    fig.tight_layout()
    fig.savefig(RESULTS / "plots" / f"equivalence_task{task}.png", dpi=150)
    plt.close(fig)


def latency_sweep() -> None:
    """Camera latency 50-200 ms: completion time and peak lateral error, table CSV + plot."""
    from offline_sim import simulate

    delays = [0.05, 0.10, 0.15, 0.20]
    rows = []
    for task in (1, 2):
        for delay in delays:
            _, m = simulate(task, cam_delay=delay)
            rows.append({"task": task, "camera_delay_ms": round(1000 * delay), **m})
    with (RESULTS / "logs" / "latency_sweep.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for task, marker in ((1, "o"), (2, "s")):
        sel = [r for r in rows if r["task"] == task]
        ms = [r["camera_delay_ms"] for r in sel]
        axes[0].plot(ms, [r["T_finish_s"] for r in sel], marker + "-", label=f"task {task}")
        axes[1].plot(ms, [r["ey_peak_mm"] for r in sel], marker + "-", label=f"task {task}")
    axes[0].set(xlabel="camera delay [ms]", ylabel="completion time [s]", title="Completion time vs camera delay")
    axes[1].set(xlabel="camera delay [ms]", ylabel="peak lateral error [mm]", title="Peak e_y vs camera delay")
    for ax in axes:
        ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(RESULTS / "plots" / "latency_sweep.png", dpi=150)
    plt.close(fig)
    print(f"\n{'task':<6}{'delay [ms]':>11}{'T [s]':>8}{'ey peak [mm]':>14}{'contacts':>10}")
    for r in rows:
        print(f"{r['task']:<6}{r['camera_delay_ms']:>11}{r['T_finish_s']:>8.2f}{r['ey_peak_mm']:>14.2f}{r['tape_contacts']:>10}")


if __name__ == "__main__":
    argparse.ArgumentParser(description="Regenerate the offline result plots in Gazebo/offline_results.").parse_args()
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    for folder in ("plots", "logs"):
        (RESULTS / folder).mkdir(parents=True, exist_ok=True)
    offline_plots()
    print(f"Plots written to {RESULTS / 'plots'}")
