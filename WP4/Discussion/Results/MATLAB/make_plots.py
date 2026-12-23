#!/usr/bin/env python3
"""Draw every MATLAB result plot from the CSV files in the data folders (written by RunAllTests.m).

Run in WSL:  python3 make_plots.py
Each figure title says which test it is, which task, and the settings.
"""
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
BLUE, ORANGE, AQUA, YELLOW, INK, GREY = "#257de0", "#f47230", "#00b894", "#f2a600", "#191919", "#8a8a8a"
TASK = {1: "Task 1: straight 10 m lane", 2: "Task 2: lane changes around two obstacles"}
plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.color": "#e4e4e4", "axes.axisbelow": True, "lines.linewidth": 1.8,
                     "axes.spines.top": False, "axes.spines.right": False, "axes.titleweight": "bold", "axes.titlesize": 10.5})


def read(path):
    return np.genfromtxt(HERE / path, delimiter=",", names=True)


def save(fig, title, subtitle, path):
    inch = 1 / fig.get_figheight()
    lines = subtitle.count("\n") + 1
    fig.text(0.5, 1 - 0.12 * inch, title, ha="center", va="top", fontsize=14, fontweight="bold")
    fig.text(0.5, 1 - 0.42 * inch, subtitle, ha="center", va="top", fontsize=10, color="#555555")
    fig.tight_layout(rect=(0, 0, 1, 1 - (0.5 + 0.18 * lines) * inch))
    fig.savefig(HERE / path, dpi=150)
    plt.close(fig)
    print("saved", path)


def track(ax, task, obstacles):
    for y in ((-0.2, 0.2) if task == 1 else (-0.4, 0, 0.4)):
        ax.axhspan(y - 0.0095, y + 0.0095, color=INK, lw=0)
    if task == 2:
        for i, (x, y, l, w) in enumerate(obstacles):
            ax.add_patch(plt.Rectangle((x, y), l, w, color="#c49a6c", label="obstacle" if i == 0 else None))
    ax.axvline(10, color=GREY, ls=":", label="finish line")
    ax.set(xlim=(-0.2, 11.2), ylim=(-0.5, 0.5), xlabel="distance along the road x [m]", ylabel="sideways y [m]")


def run_figure(d, task, title, note, path, obstacles, t, e_y, planned=None):
    k = int(np.argmax(d["x_m"] >= 10))
    x0, x1 = d["x_m"][k - 1], d["x_m"][k]
    finish = d[t][k - 1] + (10 - x0) / (x1 - x0) * (d[t][k] - d[t][k - 1])
    peak = 1e3 * np.abs(d[e_y][:k]).max()
    fig = plt.figure(figsize=(11, 8.5))
    g = fig.add_gridspec(3, 2)
    a = fig.add_subplot(g[0, :])
    track(a, task, obstacles)
    if planned:
        a.plot(d[planned[0]], d[planned[1]], "--", color=ORANGE, label="planned path", zorder=3)
    a.plot(d["x_m"], d["y_m"], color=BLUE, label="robot")
    a.set_title("Path of the robot (tape lines in black)")
    a.legend(loc="upper center", ncol=4, fontsize=9)
    a = fig.add_subplot(g[1, 0])
    a.plot(d[t], 1e3 * d[e_y], color=BLUE)
    lim = max(1.0, 1.15e3 * np.abs(d[e_y]).max())
    a.set(title="Lateral error (true position)", xlabel="time [s]", ylabel="e_y [mm]", ylim=(-lim, lim))
    a = fig.add_subplot(g[1, 1])
    a.plot(d[t], np.degrees(d["e_psi_rad"]), color=BLUE)
    lim = max(0.5, 1.15 * np.abs(np.degrees(d["e_psi_rad"])).max())
    a.set(title="Heading error", xlabel="time [s]", ylabel="e_psi [deg]", ylim=(-lim, lim))
    a = fig.add_subplot(g[2, 0])
    a.plot(d[t], d["v_ref_mps"], "--", color=ORANGE, label="planned speed")
    a.plot(d[t], d["v_mps"], color=BLUE, label="robot speed")
    a.set(title="Speed", xlabel="time [s]", ylabel="v [m/s]")
    a.legend(fontsize=9)
    a = fig.add_subplot(g[2, 1])
    a.plot(d[t], d["V_R_V"], color=BLUE, label="right motor")
    a.plot(d[t], d["V_L_V"], color=ORANGE, label="left motor", lw=1.2)
    a.set(title="Motor voltages (limit 10.6 V)", xlabel="time [s]", ylabel="voltage [V]")
    a.legend(fontsize=9)
    save(fig, f"{title} - {TASK[task]}", f"{note}\nfinish time {finish:.2f} s, peak lateral error {peak:.2f} mm", path)


def simscape():
    for n in (1, 2):
        run_figure(read(f"1_Simscape_Robot_Model/data/simscape_task{n}.csv"), n, "SIMSCAPE ROBOT MODEL",
                   "AMR_RobotModel.slx: feed-forward + scheduled LQR + latency compensator, camera delay 50 ms",
                   f"1_Simscape_Robot_Model/Simscape_Task{n}.png", [(3.9, -0.3, 0.2, 0.2), (7.9, 0.1, 0.2, 0.2)], "t_s", "e_y_true_m")


def controller_test():
    for n in (1, 2):
        run_figure(read(f"2_Controller_Test/data/controllertest_task{n}.csv"), n, "CONTROLLER TEST",
                   "ControllerTest.m: feed-forward + scheduled LQR, no delays, gear 1:10.65, 1.4 m/s",
                   f"2_Controller_Test/ControllerTest_Task{n}.png", [(4, -0.35, 0.25, 0.3), (8, 0.05, 0.25, 0.3)], "time_s", "e_y_m", ("x_ref_m", "y_ref_m"))


NAMES = ["LQR only", "FF + fixed LQR", "FF + scheduled LQR", "FF + scheduled LQR\n+ latency compensator"]


def comparison():
    f = "3_Controller_Comparison"
    s = read(f"{f}/data/comparison_summary.csv")
    for n in (1, 2):
        rows = s[s["task"] == n]
        logs = [read(f"{f}/data/task{n}_controller{c}.csv") for c in (1, 2, 3, 4)]
        fig = plt.figure(figsize=(11, 9))
        g = fig.add_gridspec(3, 2, height_ratios=[1, 1, 0.95])
        colours = [YELLOW, ORANGE, AQUA, BLUE]
        for i, (key, scale, ylabel, name) in enumerate((("e_y_m", 1e3, "e_y [mm]", "Lateral error (true position)"),
                                                        ("v_mps", 1, "v [m/s]", "Speed"))):
            a = fig.add_subplot(g[i, :])
            for d, c, name_c in zip(logs, colours, NAMES):
                a.plot(d["t_s"], scale * d[key], color=c, label=name_c.replace("\n", " "))
            if i == 0 and n == 1:
                a.set_ylim(-1, 1)
            a.set(title=name, xlabel="time [s]", ylabel=ylabel)
            if i == 1:
                a.legend(fontsize=9, loc="center", bbox_to_anchor=(0.42, 0.32), ncol=2)
        for j, (key, label, fmt) in enumerate((("T_finish_s", "Time to 10 m [s]", "{:.2f} s"), ("ey_peak_mm", "Peak lateral error [mm]", "{:.2f} mm"))):
            a = fig.add_subplot(g[2, j])
            a.barh(range(4), rows[key], color=colours, height=0.6)
            for y, v in enumerate(rows[key]):
                a.text(v, y, " " + fmt.format(v), va="center", fontsize=9)
            a.set_yticks(range(4), NAMES)
            a.invert_yaxis()
            a.grid(axis="y", visible=False)
            a.set(title=label, xlim=(0, max(1.0, rows[key].max() * 1.2)))
        extra = "\nstraight line without disturbance: no lateral error for any controller" if n == 1 else ""
        save(fig, f"CONTROLLER COMPARISON - {TASK[n]}", "CompareControllers.m: same robot and delays for all four, camera delay 50 ms" + extra,
             f"{f}/ControllerComparison_Task{n}.png")
    d = read(f"{f}/data/camera_delay_test.csv")
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.2))
    d = d[d["task"] == 2]
    for a, key, label in ((axes[0], "ey_peak_mm", "Peak lateral error [mm]"), (axes[1], "T_finish_s", "Time to 10 m [s]")):
        for c, colour, mark, name in ((3, ORANGE, "s", "without latency compensator"), (4, BLUE, "o", "with latency compensator")):
            r = d[d["controller"] == c]
            a.plot(r["camera_delay_ms"], r[key], color=colour, marker=mark, ms=7, label=name)
            for x, v, hit, touch in zip(r["camera_delay_ms"], r[key], r["collisions"], r["tape_contacts"]):
                note = "\nhits obstacle" if hit and key == "ey_peak_mm" else ""
                a.annotate(f"{v:.1f}{note}", (x, v), xytext=(0, 8 if c == 3 else -16), textcoords="offset points", ha="center", fontsize=9)
        a.set(title=label, xlabel="camera delay [ms]", ylabel=label, xticks=[50, 100, 150, 200], xlim=(35, 215))
        a.margins(y=0.2)
    axes[0].legend(fontsize=9, loc="upper left")
    save(fig, f"CAMERA DELAY TEST - {TASK[2]}", "CompareControllers.m: feed-forward + scheduled LQR, latency compensator on and off",
         f"{f}/CameraDelayTest_Task2.png")


def gear():
    d = read("4_Gear_Ratio_Test/data/gear_ratio_sweep.csv")
    N = d["total_gear_ratio"]
    best = N[d["recommended"] == 1][0]
    fig, axes = plt.subplots(2, 2, figsize=(11, 8.2))
    a = axes[0, 0]
    a.plot(N, d["T_task1_s"], "o-", color=BLUE, label="Task 1")
    a.plot(N, d["T_task2_s"], "s-", color=ORANGE, label="Task 2")
    a.set(title="Time to 10 m", ylabel="time [s]", ylim=(0, 18.5))
    a.legend(fontsize=9)
    a = axes[0, 1]
    a.plot(N, d["top_speed_mps"], "o-", color=BLUE)
    a.axhline(1.5, color=GREY, ls="--", lw=1.2)
    a.text(30, 1.51, "camera limit 1.5 m/s", ha="right", va="bottom", fontsize=9)
    a.set(title="Top speed", ylabel="top speed [m/s]", ylim=(0.4, 1.7))
    a = axes[1, 0]
    a.plot(N, d["peak_torque_kgcm"], "o-", color=BLUE)
    a.set(title="Peak motor torque, braking included", ylabel="torque [kgf cm]", ylim=(0, 3))
    a = axes[1, 1]
    a.plot(N, d["rms_current_A"], "o-", color=BLUE)
    a.axhline(0.35, color=GREY, ls="--", lw=1.2)
    a.text(30, 0.355, "datasheet loaded current 0.35 A", ha="right", va="bottom", fontsize=9)
    a.set(title="RMS motor current (heating)", ylabel="current [A]", ylim=(0, 0.65))
    for a in axes.flat:
        a.set_xlabel("total gear ratio 1:N")
        a.axvline(best, color=AQUA, lw=1.5)
        a.axvline(21.3, color=GREY, ls=":", lw=1.5)
        lo, hi = a.get_ylim()
        a.text(best + 0.3, lo + 0.04 * (hi - lo), f"best 1:{best:.0f}", fontsize=9)
        a.text(21.6, lo + 0.04 * (hi - lo), "motor gearbox\nalone 1:21.3", fontsize=9)
    save(fig, "GEAR RATIO TEST - which total gear ratio is fastest?",
         f"GearSweep.m: 15 ratios, both tasks, speed cap 1.5 m/s\nbest 1:{best:.0f}, the robot is built with 1:10.65",
         "4_Gear_Ratio_Test/GearRatioTest_BothTasks.png")


if __name__ == "__main__":
    simscape(), controller_test(), comparison(), gear()
