"""Reproduce B2 fixture metrics, timing and selected figures from repository root."""

from dataclasses import replace
import csv
from pathlib import Path
import platform
from time import perf_counter

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from mct443s_navigation.core.lane import GroundCamera, LaneConfig, detect
from mct443s_navigation.fixtures import camera
from mct443s_navigation.fixtures.lane_cases import expected_geometry, make_cases
from mct443s_navigation.fixtures.model import Rig
from mct443s_navigation.lane_debug import overlay


DEST = Path(__file__).parent
LOOKAHEADS = (0.3, 0.5, 0.7, 0.9, 1.1)
CLEAN = ("centered", "displaced", "heading", "offset_right", "heading_right", "two_lanes")


def write_csv(name, rows):
    with (DEST / name).open("w", newline="") as sheet:
        writer = csv.DictWriter(sheet, fieldnames=tuple(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def model_for(rig):
    return GroundCamera(camera.intrinsics(rig), camera.optical_rotation(rig), rig.camera_xyz)


def measure(name, case, model, config, variant):
    image, centers, yaw = case
    evidence = {}
    result = detect(image, model, config, evidence)
    truth = expected_geometry(centers, yaw, config.lookahead_m)
    actual = np.asarray([[lane.left_y_m, lane.right_y_m, lane.center_y_m, lane.heading_error_rad]
                         for lane in result.lanes]).reshape(-1, 4)
    # Associate each reported lane with its closest independent center and count
    # duplicate associations and estimates outside the engineering targets.
    errors = []
    matched = set()
    for observed in actual:
        if not len(truth):
            continue
        index = int(np.argmin(abs(truth[:, 2] - observed[2])))
        error = abs(observed - truth[index])
        error[3] = np.rad2deg(error[3])
        errors.append(error)
        if index not in matched and max(error[:3]) <= 0.03 and error[3] <= 3:
            matched.add(index)
    lines = [line for _, _, _, line in evidence["candidates"] if line]
    return dict(variant=variant, case=name, lookahead_m=config.lookahead_m,
                expected=len(truth), reported=len(actual), correct=len(matched),
                false_positive=len(actual)-len(matched), missed=len(truth)-len(matched),
                invalid=int(not result.valid), correct_invalid=int(not result.valid and not len(truth)),
                inferred=sum(not lane.left_observed or not lane.right_observed for lane in result.lanes),
                supporting_stripes=len(lines),
                stripes_at_lookahead=sum(line.low <= config.lookahead_m <= line.high for line in lines),
                support_intervals_m="; ".join(f"{line.low:.3f}–{line.high:.3f}" for line in lines),
                max_boundary_error_m=round(float(np.max(np.asarray(errors)[:, :2])), 6) if errors else "",
                max_center_error_m=round(float(np.max(np.asarray(errors)[:, 2])), 6) if errors else "",
                max_heading_error_deg=round(float(np.max(np.asarray(errors)[:, 3])), 6) if errors else "")


def figures(cases, model, config, sweep):
    fig, axes = plt.subplots(2, 4, figsize=(11, 4.8))
    image = cases["two_lanes"][0]
    evidence, opened = {}, {}
    result = detect(image, model, config, evidence)
    detect(image, model, replace(config, opening=3, closing=3), opened)
    top, bottom = evidence["roi"]
    roi = np.zeros_like(image)
    roi[top:bottom] = image[top:bottom]
    panels = (("Original", image), ("Grayscale", evidence["gray"]), ("Floor ROI", roi),
              ("Threshold mask", evidence["raw"]), ("Morphology off", evidence["mask"]),
              ("Opening and closing 3 px", opened["mask"]),
              ("Accepted stripes and centers", overlay(image, result, evidence, model, config)))
    for ax, (label, data) in zip(axes.flat, panels):
        ax.imshow(data if data.ndim == 2 else cv2.cvtColor(data, cv2.COLOR_BGR2RGB),
                  cmap="gray", vmin=0, vmax=255)
        ax.set_title(label, fontsize=9)
    for ax in axes.flat:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(DEST / "preprocessing.jpg", dpi=130)
    plt.close(fig)

    selected = ("centered", "two_lanes", "inside_left", "between_lanes",
                "clutter_with_lane", "shadow", "broken_tape", "missing_boundary")
    fig, axes = plt.subplots(2, 4, figsize=(12, 5))
    for ax, name in zip(axes.flat, selected):
        image = cases[name][0]
        evidence = {}
        result = detect(image, model, config, evidence)
        ax.imshow(cv2.cvtColor(overlay(image, result, evidence, model, config), cv2.COLOR_BGR2RGB))
        ax.set_title(name.replace("_", " "))
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(DEST / "overlays.jpg", dpi=130)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(12, 4))
    for ax, name in zip(axes[:2], ("two_lanes", "inside_left")):
        image, centers, yaw = cases[name]
        evidence = {}
        result = detect(image, model, config, evidence)
        for _, _, points, line in evidence["candidates"]:
            if len(points):
                ax.scatter(points[:, 0], points[:, 1], s=3, color="tab:blue")
            if line:
                xs = np.array([line.low, line.high])
                ax.plot(xs, line.y(xs), color="tab:orange")
        truth = expected_geometry(centers, yaw, config.lookahead_m)
        for left, right, _, _ in truth:
            for y in (left, right):
                ax.axhline(y, linestyle=":", color="k")
        for lane in result.lanes:
            ax.scatter(result.lookahead_m, lane.center_y_m, color="tab:green")
        ax.axvline(config.lookahead_m, linestyle="--", color="0.6")
        ax.set(title=name.replace("_", " "), xlabel="Base x (m)", ylabel="Base y (m)")
    for variant in ("baseline", "floor_plus_5mm", "pitch_plus_1deg", "focal_plus_5pct"):
        counts = [sum(row["correct"] for row in sweep if row["variant"] == variant and
                      row["lookahead_m"] == x) for x in LOOKAHEADS]
        axes[2].plot(LOOKAHEADS, counts, marker="o", label=variant)
    axes[2].set(xlabel="Lookahead (m)", ylabel="Correct clean lanes", ylim=(0, 8))
    axes[2].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(DEST / "geometry_and_lookahead.png", dpi=130)
    plt.close(fig)


def main():
    rig, config = Rig(), LaneConfig()
    model = model_for(rig)
    cases = make_cases(rig)
    rows = [measure(name, case, model, profile, variant)
            for variant, profile in (("baseline", config),
                                     ("morphology_3px", replace(config, opening=3, closing=3)))
            for name, case in cases.items()]
    for name, case in cases.items():
        gray = cv2.cvtColor(case[0], cv2.COLOR_BGR2GRAY)
        rows_roi = gray[int(config.roi_top * len(gray)):int(config.roi_bottom * len(gray))]
        threshold, _ = cv2.threshold(rows_roi, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
        rows.append(measure(name, case, model, replace(config, threshold=int(threshold)), "otsu_trial"))
    write_csv("robustness.csv", rows)
    write_csv("geometry.csv", [
        dict(case=name, source=source, lane_index=index,
             left_y_m=values[0], right_y_m=values[1], center_y_m=values[2], heading_rad=values[3])
        for name, (image, centers, yaw) in cases.items()
        for result in [detect(image, model, config)]
        for source, lanes in (
            ("truth", expected_geometry(centers, yaw, config.lookahead_m)),
            ("detected", [(lane.left_y_m, lane.right_y_m, lane.center_y_m, lane.heading_error_rad)
                          for lane in result.lanes]))
        for index, values in enumerate(lanes)])
    k = camera.intrinsics(rig)
    k[0, 0] *= 1.05
    k[1, 1] *= 1.05
    profiles = (("baseline", model, config),
                ("floor_plus_5mm", model, replace(config, floor_z=config.floor_z + 0.005)),
                ("pitch_plus_1deg", model_for(replace(rig, camera_pitch=rig.camera_pitch + np.deg2rad(1))), config),
                ("focal_plus_5pct", GroundCamera(k, model.rotation, model.origin), config))
    sweep = [measure(name, cases[name], calibration, replace(profile, lookahead_m=x), variant)
             for variant, calibration, profile in profiles for x in LOOKAHEADS for name in CLEAN]
    write_csv("lookahead.csv", sweep)
    write_csv("transition_lookahead.csv", [
        measure(name, cases[name], model, replace(config, lookahead_m=x), "baseline")
        for x in LOOKAHEADS for name in ("inside_left", "inside_right", "between_lanes")])
    figures(cases, model, config, sweep)
    fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    baseline = [row for row in rows if row["variant"] == "baseline"]
    xx = np.arange(len(baseline))
    for key, label in (("max_boundary_error_m", "Boundary"), ("max_center_error_m", "Center")):
        axes[0].plot(xx, [100 * row[key] if row[key] != "" else np.nan for row in baseline],
                     "o", label=label)
    axes[0].legend()
    axes[0].set_ylabel("Peak absolute error (cm)")
    axes[1].bar(xx - 0.17, [row["correct"] for row in baseline], 0.34, label="Correct")
    axes[1].bar(xx + 0.17, [row["missed"] for row in baseline], 0.34, label="Missed")
    axes[1].set(ylabel="Lanes", xticks=xx, xticklabels=[row["case"] for row in baseline])
    axes[1].tick_params(axis="x", labelrotation=65)
    axes[1].legend()
    fig.tight_layout()
    fig.savefig(DEST / "errors.png", dpi=130)
    plt.close(fig)

    images = [case[0] for case in cases.values()]
    for image in images + images:
        detect(image, model, config)
    times = []
    for _ in range(15):
        for image in images:
            start = perf_counter()
            detect(image, model, config)
            times.append((perf_counter() - start) * 1000)
    debug_times = []
    for _ in range(5):
        for image in images:
            evidence = {}
            result = detect(image, model, config, evidence)
            start = perf_counter()
            overlay(image, result, evidence, model, config)
            debug_times.append((perf_counter() - start) * 1000)
    summary = (f"Platform: {platform.platform()}\nPython: {platform.python_version()}\n"
               f"OpenCV: {cv2.__version__}\nNumPy: {np.__version__}\n"
               f"Warm-up frames: {len(images)*2}\nMeasured frames: {len(times)}\n"
               f"Mean ms: {np.mean(times):.3f}\nMedian ms: {np.median(times):.3f}\n"
               f"P95 ms: {np.percentile(times, 95):.3f}\nMaximum ms: {np.max(times):.3f}\n"
               f"Throughput from mean (Hz): {1000 / np.mean(times):.1f}\n"
               f"Overlay only mean ms: {np.mean(debug_times):.3f}\n"
               f"Overlay only median ms: {np.median(debug_times):.3f}\n"
               f"Overlay only P95 ms: {np.percentile(debug_times, 95):.3f}\n"
               f"Overlay only maximum ms: {np.max(debug_times):.3f}\n")
    (DEST / "timing.txt").write_text(summary)
    print(summary)


if __name__ == "__main__":
    main()
