"""Render compact figures from synthetic validation runs."""

import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse
import numpy as np

from run import METHODS, evaluate, recording, replay


def read(out, name):
    with (out / f"{name}.csv").open() as stream:
        return list(csv.DictReader(stream))


def finish(fig, out, name, title=None):
    fig.suptitle(title or f"B4 synthetic validation · {name.replace('_', ' ')}")
    fig.tight_layout()
    fig.savefig(out / f"{name}.png", dpi=120)
    plt.close(fig)


def motion_noise_figures(out, controlled, slip, known_fit, slip_fit, representative):
    from motion_noise import POSITION_95

    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for axis, rows, fit, title in zip(axes, (controlled, slip), (known_fit, slip_fit),
                                      ("Independent synthetic errors", "Systematic slip fixture")):
        for wheel, marker in (("left", "o"), ("right", "s")):
            group = [r for r in rows if r["wheel"] == wheel]
            axis.scatter([r["disturbed_travel_m"] for r in group],
                         [1e6 * r["excess_variance_m2"] for r in group],
                         marker=marker, label=wheel.capitalize())
        limit = max(r["disturbed_travel_m"] for r in rows)
        axis.plot([0, limit], [0, 1e6 * limit * fit["coefficient_m"]], "--", color=".3",
                  label="Constrained fit")
        axis.axhline(0, color=".6", linewidth=.8, zorder=-1)
        axis.set(xlabel="Mean measured wheel travel (m)", title=title)
        axis.grid(alpha=.2)
        axis.legend(fontsize=8)
    axes[0].set_ylabel("Disturbed − reference residual variance (mm²)")
    finish(fig, out, "wheel_variance", "Batch 3 · Wheel residual variance and travel")

    fig, axes = plt.subplots(1, 3, figsize=(13.2, 4.4))
    time, truth, _, _, _ = representative["M6", "extended"]
    axes[0].plot(*truth[:, :2].T, color=".15", linewidth=2.6, label="Ground truth", zorder=1)
    for method, color in zip(("M1", "M2", "M6"), ("tab:blue", "tab:orange", "tab:green")):
        for model, style in (("original", "--"), ("extended", "-")):
            time, _, pose, error, covariance = representative[method, model]
            axes[0].plot(*pose[:, :2].T, style, color=color, alpha=.85,
                         label=method if model == "extended" else None)
            axes[1].plot(time, np.linalg.norm(error[:, :2], axis=1)*1000, style, color=color, alpha=.85)
            axes[2].plot(time, np.rad2deg(error[:, 2]), style, color=color, alpha=.85)
            if method == "M6" and model == "extended":
                for index in np.linspace(len(pose)//3, len(pose)-1, 3, dtype=int):
                    eig, directions = np.linalg.eigh(covariance[index, :2, :2])
                    size = 2 * np.sqrt(POSITION_95 * eig)
                    angle = np.rad2deg(np.arctan2(*directions[::-1, 1]))
                    axes[0].add_patch(Ellipse(pose[index, :2], size[1], size[0], angle=angle,
                                              facecolor="none", edgecolor=color, alpha=.7, zorder=2))
    axes[0].set(xlabel="x (m)", ylabel="y (m)", aspect="equal", title="Path and M6 95% ellipses")
    axes[0].legend(fontsize=8)
    axes[1].set(xlabel="Time (s)", ylabel="Position error (mm)", title="Horizontal error")
    axes[2].set(xlabel="Time (s)", ylabel="Signed heading error (deg)", title="Heading error")
    axes[2].plot([], [], "--", color=".3", label="Original")
    axes[2].plot([], [], "-", color=".3", label="Extended")
    axes[2].legend(fontsize=8)
    for axis in axes:
        axis.grid(alpha=.2)
    finish(fig, out, "held_out_motion", "Batch 3 · Synthetic systematic slip, held-out seed 901")


def render(out, configs, selected):
    data = recording("two_changes", 901, bias=-.018, jitter=.001, delivery=.005)
    fig, ax = plt.subplots(2, 3, figsize=(12, 6.5))
    ax[0, 0].plot(*data.targets[:, :2].T, "k:", label="Truth")
    for method in METHODS:
        _, rows, poses, stamps, truth = evaluate(data, configs[method], keep=True)
        motions = [rows[t][0] for t in stamps]
        time = stamps - 1
        ax[0, 0].plot(*poses[:, :2].T, label=method)
        ax[0, 1].plot(time, np.linalg.norm(poses[:, :2]-truth[:, :2], axis=1)*1000)
        ax[0, 2].plot(time, np.rad2deg(np.angle(np.exp(1j*(poses[:, 2]-truth[:, 2])))))
        ax[1, 0].plot(time, [m.twist[0] for m in motions])
        ax[1, 1].plot(time, [m.twist[2] for m in motions])
        ax[1, 2].plot(time, [np.rad2deg(np.sqrt(m.pose_cov[2, 2])) for m in motions])
    for axis, label in zip(ax.flat, ("y (m)", "Position error (mm)", "Heading error (deg)",
                                   "Forward speed (m/s)", "Yaw rate (rad/s)", "Yaw standard deviation (deg)")):
        axis.set(xlabel="Time (s)", ylabel=label)
        axis.grid(alpha=.25)
    ax[0, 0].set_xlabel("x (m)")
    ax[0, 0].legend(ncols=2)
    finish(fig, out, "held_out_trajectory")

    fig, ax = plt.subplots(2, 3, figsize=(12, 6.5))
    sensitivity = read(out, "geometry_sensitivity")
    stress = read(out, "sensor_stress")
    for axis, rows, factor, ylabel, column in (
        (ax[0, 0], sensitivity, "opposite_radius", "Heading RMSE (deg)", "heading_rmse_deg"),
        (ax[0, 1], sensitivity, "track", "Heading RMSE (deg)", "heading_rmse_deg"),
        (ax[0, 2], stress, "slip_left", "Position RMSE (mm)", "position_rmse_mm"),
        (ax[1, 0], stress, "slip_equal", "Position RMSE (mm)", "position_rmse_mm"),
    ):
        for method in METHODS:
            pairs = [(float(r["value"]), float(r[column])) for r in rows
                     if r["factor"] == factor and r["method"] == method]
            if pairs:
                axis.plot(*np.asarray(pairs).T, ".-", label=method)
        axis.set(title=factor.replace("_", " "), xlabel="Fraction" if rows is stress else "Perturbation (%)",
                 ylabel=ylabel)
    ax[0, 2].legend(ncols=2)
    consistency = read(out, "consistency")
    methods = (selected, "M5", "M6")
    ax[1, 1].boxplot([[float(r["terminal_nees_3"]) for r in consistency
                     if r["method"] == m] for m in methods])
    ax[1, 1].set(xticks=range(1, 4), xticklabels=methods, ylabel="Terminal NEES (3 DoF)")
    timings = read(out, "core_timing")
    for method in METHODS:
        ax[1, 2].hist([float(r["core_p95_ms"]) for r in timings
                      if r["method"] == method and r["file"] == "held_out.csv"], alpha=.4)
    ax[1, 2].set(xlabel="Per-trial P95 core time (ms)", ylabel="Trials")
    finish(fig, out, "sensitivity_and_consistency")

    fig, ax = plt.subplots(2, 3, figsize=(12, 6.5))
    geometry_data = recording("rotations", ticks=0, gyro_noise=0., bias=0.)
    yaw = geometry_data.targets[:, 2]
    base = geometry_data.targets[:, :2]
    axle = base - .057226 * np.column_stack((np.cos(yaw), np.sin(yaw)))
    ax[0, 0].plot(*base.T, label="base_link")
    ax[0, 0].plot(*axle.T, ".", label="Axle center")
    ax[0, 0].quiver(*axle[0], .045, 0., angles="xy", scale_units="xy", scale=1)
    ax[0, 0].set(xlabel="x (m)", ylabel="y (m)", aspect="equal")
    ax[0, 0].legend()
    for ticks in (100, 600, 0):
        slow = recording("slow", ticks=ticks)
        wheel = [(stamp, value[0]) for _, kind, stamp, value, _ in slow.events
                 if kind == "wheel" and stamp < 5.]
        ax[0, 1].plot(*np.asarray(wheel).T, label=str(ticks) if ticks else "Continuous")
    ax[0, 1].set(xlabel="Source time (s)", ylabel="Left encoder (rad)")
    ax[0, 1].legend()
    disturbed = recording("curve", 722, bias=.023, drift=.001, outage=(("wheel",), 4., 4.5))
    _, _, rows, _, _ = replay(disturbed, configs[selected])
    times = sorted(rows)
    ax[0, 2].plot(times, [rows[t][3] if rows[t][3] is not None else np.nan for t in times], label="Estimate")
    ax[0, 2].plot(disturbed.wheels, disturbed.bias, label="Injected bias")
    imu = [(stamp, value[0]) for _, kind, stamp, value, _ in disturbed.events if kind == "imu" and stamp < 3.]
    ax[0, 2].plot(*np.asarray(imu).T, alpha=.3, label="Stationary gyro")
    ax[0, 2].set(xlabel="Source time (s)", ylabel="Yaw rate (rad/s)")
    ax[0, 2].legend()
    ax[1, 0].scatter(times, [rows[t][0].valid for t in times], s=3)
    ax[1, 0].set(xlabel="Source time (s)", ylabel="Continuous pose valid", yticks=(0, 1))
    for stream in ("wheel", "imu", "both"):
        subset = [r for r in read(out, "alignment") if r["stream"] == stream and float(r["wait_s"]) == .02]
        ax[1, 1].plot([float(r["delivery_s"])*1000 for r in subset],
                     [float(r["sync_p95_ms"]) for r in subset], ".-", label=stream)
    ax[1, 1].set(xlabel="Injected delivery delay (ms)", ylabel="P95 alignment wait (ms)")
    ax[1, 1].legend()
    tuned = [r for r in read(out, "tuning") if r["method"] == "M3"]
    ax[1, 2].plot([float(r["alpha"]) for r in tuned], [float(r["score"]) for r in tuned], ".-")
    ax[1, 2].set(xlabel="Gyro weight", ylabel="Development score")
    finish(fig, out, "geometry_calibration_and_alignment")


def render_ros(out):
    rows = read(out, "ros_windows")
    labels = list(dict.fromkeys((r["method"], r["diagnostics"], r["repeat"]) for r in rows))
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
    runs = read(out, "ros_runs")
    names = [f'{r["method"]} / {r["diagnostics"]}' for r in runs]
    ax[0].bar(names, [float(r["odom_hz"]) for r in runs])
    ax[0].axhline(50, color="black", linestyle=":")
    ax[0].set(ylabel="Odometry (Hz)")
    ax[1].bar(names, [float(r["ros_latency_p95_ms"]) for r in runs])
    ax[1].axhline(30, color="black", linestyle=":")
    ax[1].set(ylabel="P95 source latency (ms)", xlabel=f"{len(labels)} independent ROS runs")
    finish(fig, out, "ros_throughput_and_latency")


def render_diagnostics(out, configs, selected):
    data = recording("s_curve", 1002, gyro_fault=.35, bias_step=.025)
    fig, ax = plt.subplots(2, 3, figsize=(12, 6.5))
    for method in ("M4", "M5", "M6", selected):
        _, _, rows, _, _ = replay(data, configs[method])
        times = sorted(rows)
        if method in ("M5", "M6"):
            used = [t for t in times if "gain" in rows[t][2]]
            ax[0, 0].plot(used, [rows[t][2]["gain"][-1] for t in used], label=method)
            ax[0, 1].plot(used, [rows[t][2]["nis"] for t in used], label=method)
        if method in ("M4", selected):
            ax[0, 2].plot(times, [rows[t][2].get("gyro_weight", np.nan) for t in times], label=method)
        bias = [rows[t][2].get("bias", rows[t][3]) for t in times]
        ax[1, 0].plot(times, [b if b is not None else np.nan for b in bias], label=method)
    ax[1, 0].plot(data.wheels, data.bias, "k:", label="Injected")
    for axis, label in zip(ax.flat, ("Yaw-rate gain on gyro", "Pre-adjustment NIS",
                                    "Gyro increment weight", "Bias (rad/s)")):
        axis.set(xlabel="Source time (s)", ylabel=label)
        axis.legend()
    for method in ("M5", "M6"):
        subset = [r for r in read(out, "tuning") if r["method"] == method]
        ax[1, 1].plot([r["candidate"] for r in subset], [float(r["score"]) for r in subset],
                     ".-", label=method)
    ax[1, 1].set(xlabel="Q/R candidate (tuning.csv)", ylabel="Development score")
    ax[1, 1].legend()
    for split, style in (("nominal", "o-"), ("disturbed", "x--")):
        cases = read(out, "held_out")
        ax[1, 2].plot(METHODS, [max(float(r["r100_heading_max_deg"]) for r in cases
                              if r["split"] == split and r["method"] == method) for method in METHODS],
                     style, label=split)
    ax[1, 2].axhline(.5, color="black", linestyle=":")
    ax[1, 2].set(ylabel="Worst 100 ms relative yaw error (deg)")
    ax[1, 2].legend()
    finish(fig, out, "filter_diagnostics_and_relative_motion")
