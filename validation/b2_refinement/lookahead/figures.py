"""Generate compact plots from the experiment case records."""

from dataclasses import replace

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from geometry import stripe_visibility, stripes, transition
from run import CONFIG, HEADINGS, LOOKAHEADS, POSITIONS, calibration
from mct443s_navigation.core.lane import detect
from mct443s_navigation.lane_debug import overlay


def save(destination, name, fig):
    fig.tight_layout()
    fig.savefig(destination / name, dpi=115)
    plt.close(fig)


def render(destination, nominal, sensitivity, summaries, final, rigs, selected):
    transitions = [row for row in nominal if row["lateral_m"] is not None]
    fig, axes = plt.subplots(2, 2, figsize=(10, 6))
    by_x = [[row for row in nominal if row["lookahead_m"] == x] for x in LOOKAHEADS]
    for key, label in (("expected", "Physical lanes"), ("observable", "Visible at lookahead"),
                       ("correct", "Within targets")):
        axes[0, 0].plot(LOOKAHEADS, [sum(row[key] for row in rows) for rows in by_x],
                        marker=".", label=label)
    axes[0, 0].set_ylabel("Lanes across all cases")
    axes[0, 0].legend(fontsize=8)
    axes[0, 1].plot(LOOKAHEADS, [sum(row["correct"] == 2 and row["lateral_m"] is not None
                                   for row in rows) for rows in by_x], "o-")
    axes[0, 1].set_ylabel("Transition poses with both lanes / 63")
    for keys, title, ax in ((("left_error_m", "right_error_m", "center_error_m"),
                              "Maximum absolute error (cm)", axes[1, 0]),
                            (("heading_error_deg",), "Maximum heading error (°)", axes[1, 1])):
        for key in keys:
            scale = 100 if key.endswith("_m") else 1
            ax.plot(LOOKAHEADS, [scale * max((row[key] for row in rows if row[key] != ""),
                                            default=np.nan) for rows in by_x],
                    marker=".", label=key.replace("_error", ""))
        ax.axhline(3, linestyle="--", color="0.5")
        ax.set_ylabel(title)
        ax.legend(fontsize=8)
    for ax in axes.flat:
        ax.set_xlabel("Lookahead (m)")
        ax.grid(alpha=.2)
    save(destination, "nominal_sweep.png", fig)

    fig, axes = plt.subplots(2, 3, figsize=(11, 6), layout="constrained")
    x_best = selected[1][2]
    for row_axes, x in zip(axes, (1.1, x_best)):
        rows = {(row["lateral_m"], round(row["heading_deg"])): row
                for row in transitions if row["lookahead_m"] == x}
        for ax, key in zip(row_axes, ("observable", "reported", "correct")):
            counts = [[rows[(p, h)][key] for p in POSITIONS] for h in sorted(HEADINGS)]
            im = ax.imshow(counts, origin="lower", vmin=0, vmax=2, cmap="viridis", aspect="auto")
            ax.set(xticks=(0, 2, 4, 6, 8), xticklabels=(-.2, -.1, 0, .1, .2),
                   yticks=range(7), yticklabels=sorted(HEADINGS), xlabel="Robot lateral offset (m)",
                   ylabel="Lane heading in base (°)", title=f"{key.capitalize()} at {x:.2f} m")
    fig.colorbar(im, ax=axes.ravel().tolist(), ticks=(0, 1, 2), label="Lanes")
    fig.savefig(destination / "availability.png", dpi=115)
    plt.close(fig)

    fig, axes = plt.subplots(2, 3, figsize=(11, 6))
    sensitivity = [row for row in sensitivity if row["experiment"] == "E02"]
    distances = sorted({row["lookahead_m"] for row in sensitivity})
    clean = ("centered", "displaced", "heading", "offset_right", "heading_right", "two_lanes")
    for col, (factor, unit) in enumerate((("height_mm", "Height error (mm)"),
                                        ("pitch_deg", "Pitch error (°)"),
                                        ("focal_pct", "Focal length error (%)"))):
        deltas = sorted({row["delta"] for row in sensitivity if row["factor"] in ("", factor)})
        for x in distances:
            yy = []
            accuracy = []
            for delta in deltas:
                rows = [row for row in sensitivity if row["lookahead_m"] == x and
                        row["factor"] == (factor if delta else "") and row["delta"] == delta]
                yy.append(sum(row["correct"] for row in rows))
                errors = [max(row["left_error_m"], row["right_error_m"], row["center_error_m"])
                          for row in rows if row["case"] in clean and row["left_error_m"] != ""]
                accuracy.append(100 * max(errors, default=np.nan))
            axes[0, col].plot(deltas, yy, "o-", label=f"{x:.2f} m")
            axes[1, col].plot(deltas, accuracy, "o-")
        axes[0, col].set(xlabel=unit, ylabel="Correct lanes / 133")
        axes[0, col].legend(fontsize=7)
        axes[1, col].axhline(3, linestyle="--", color="0.5")
        axes[1, col].set(xlabel=unit, ylabel="Peak clean position error (cm)")
    save(destination, "calibration.png", fig)

    fig, axes = plt.subplots(2, 2, figsize=(11, 6))
    configs = {row["camera"]: row for row in summaries if row["group"] == "transition"}
    for ax, prefix, label in zip(axes.flat, ("height", "fov", "pitch"),
                                 ("Optical height (m)", "Horizontal FOV (°)", "Pitch (°)")):
        family = [(name, rig) for name, rig in rigs.items() if name == "nominal" or name.startswith(prefix)]
        value = {"height": lambda rig: rig.camera_xyz[2] + rig.base_height,
                 "fov": lambda rig: rig.hfov_deg,
                 "pitch": lambda rig: np.rad2deg(rig.camera_pitch)}[prefix]
        family.sort(key=lambda item: value(item[1]))
        xs = [value(rig) for _, rig in family]
        for key, text in (("correct", "Correct lanes"), ("observable", "Visible at lookahead")):
            ax.plot(xs, [configs[name][key] for name, _ in family], "o-", label=text)
        ax.set(xlabel=label, ylabel="Transition lanes / 126")
        ax.legend(fontsize=7)
    for index, (label, _, x) in enumerate(selected):
        rows = [row for row in final if row["camera"] == label]
        axes[1, 1].bar(index-.17, sum(row["correct"] for row in rows), width=.34,
                       label="Correct" if index == 0 else None)
        axes[1, 1].bar(index+.17, sum(row["missed"] for row in rows), width=.34,
                       label="Missed" if index == 0 else None)
    axes[1, 1].set(xticks=range(3), xticklabels=["Nominal\n1.10 m", f"Nominal\n{x_best:.2f} m",
                                                f"Alternative\n{selected[2][2]:.2f} m"],
                   ylabel="Lanes across transition and fixed cases")
    axes[1, 1].legend(fontsize=7)
    save(destination, "camera_comparison.png", fig)

    fig, axes = plt.subplots(2, 3, figsize=(12, 6))
    for col, (label, name, x) in enumerate(selected):
        rig = rigs[name]
        scene = transition(rig, .20, 0)
        model = calibration(rig)
        config = replace(CONFIG, lookahead_m=x)
        evidence = {}
        result = detect(scene.image, model, config, evidence)
        axes[0, col].imshow(cv2.cvtColor(overlay(scene.image, result, evidence, model, config),
                                        cv2.COLOR_BGR2RGB))
        axes[0, col].set_title(f"{label.replace('_', ' ')} at {x:.2f} m")
        axes[0, col].axis("off")
        ax = axes[1, col]
        for offset in stripes(scene.centers, rig.lane_width):
            full = stripe_visibility(scene, offset, rig, config, useful=False)
            useful = stripe_visibility(scene, offset, rig, config)
            ax.axhline(offset, color="0.85", linewidth=1)
            if full:
                ax.hlines(offset, *full, colors="tab:blue", linewidth=2)
            if useful:
                ax.hlines(offset, *useful, colors="tab:green", linewidth=3)
        for _, _, _, line in evidence["candidates"]:
            if line is not None:
                ax.plot([line.low, line.high], line.y(np.array([line.low, line.high])),
                        "--", color="tab:orange")
        ax.axvline(x, linestyle=":", color="k")
        ax.set(xlim=(0, 1.85), ylim=(-.67, .27), xlabel="Base x (m)", ylabel="Base y (m)")
    save(destination, "visible_support.jpg", fig)
