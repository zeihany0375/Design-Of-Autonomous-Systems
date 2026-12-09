"""Evaluate nominal, perturbed and hypothetical cameras with the unchanged B2 detector."""

from dataclasses import asdict, replace
import csv
import gzip
import io
import json
from pathlib import Path
import platform
from time import perf_counter_ns

import cv2
import numpy as np

from geometry import cases, intersect, stripe_visibility, stripes, tape_pixels, transition
from mct443s_navigation.core.lane import GroundCamera, LaneConfig, detect
from mct443s_navigation.fixtures import camera
from mct443s_navigation.fixtures.lane_cases import expected_geometry
from mct443s_navigation.fixtures.model import Rig


HERE = Path(__file__).resolve().parent
BASELINE = "06f5149c7daeeb9c7c9b076449da6d586dd314ee"
LOOKAHEADS = tuple(n / 100 for n in range(90, 161, 5))
LIMITS = np.array([0.03, 0.03, 0.03, 3.])
CONFIG = LaneConfig()
RIG = Rig()
HEADINGS = (0, -5, 5, -10, 10, -15, 15)
POSITIONS = tuple(n / 100 for n in range(-20, 21, 5))


def write_csv(path, rows):
    if path.suffix == ".gz":
        stream = io.TextIOWrapper(gzip.GzipFile(filename="", mode="wb", fileobj=path.open("wb"),
                                               compresslevel=9, mtime=0), newline="")
    else:
        stream = path.open("w", newline="")
    with stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def interval_distance(x, interval):
    return max(interval[0] - x, x - interval[1], 0.) if interval else None


def calibration(rig, factor="", amount=0.):
    tx, ty, tz = rig.camera_xyz
    k = camera.intrinsics(rig)
    if factor == "height_mm":
        tz += amount / 1000
    elif factor == "pitch_deg":
        rig = replace(rig, camera_pitch=rig.camera_pitch + np.deg2rad(amount))
    elif factor == "focal_pct":
        k[0, 0] *= 1 + amount / 100
        k[1, 1] *= 1 + amount / 100
    return GroundCamera(k, camera.optical_rotation(rig), (tx, ty, tz))


def compare(scene, rig, model, config, experiment, profile, visibility, factor="", amount=0.):
    evidence = {}
    result = detect(scene.image, model, config, evidence)
    x = config.lookahead_m
    expected = expected_geometry(scene.centers, scene.yaw, x)
    measured = [[lane.left_y_m, lane.right_y_m, lane.center_y_m, lane.heading_error_rad]
                for lane in result.lanes]
    matched = set()
    measurements = []
    for lane in measured:
        index = int(np.argmin(np.abs(expected[:, 2] - lane[2]))) if len(expected) else None
        error = None if index is None else np.abs(np.asarray(lane) - expected[index])
        if error is not None:
            error[3] = np.rad2deg(error[3])
        if index is not None and np.all(error <= LIMITS):
            matched.add(index)
        measurements.append({"truth_index": index, "estimate": lane,
                             "abs_error_m_m_m_deg": None if error is None else error.tolist()})
    errors = [measurement["abs_error_m_m_m_deg"] for measurement in measurements
              if measurement["abs_error_m_m_m_deg"] is not None]
    peak = np.max(errors, axis=0) if errors else [""] * 4
    fits = sorted((line for _, _, _, line in evidence["candidates"] if line is not None),
                  key=lambda line: line.y(x), reverse=True)
    pairs = []
    for left, right in zip(fits, fits[1:]):
        common = intersect((left.low, left.high), (right.low, right.high))
        width = (left.y(x) - right.y(x)) / np.hypot(1, (left.slope + right.slope) / 2)
        heading_delta = abs(np.arctan(left.slope) - np.arctan(right.slope))
        distance = interval_distance(x, common)
        reasons = []
        if common is None or common[1] - common[0] < config.min_span / 2:
            reasons.append("common_support_short")
        if distance is not None and distance > config.max_extrapolation:
            reasons.append("extrapolation_limit")
        if abs(width - config.lane_width) > config.width_tolerance:
            reasons.append("width")
        if heading_delta > config.heading_tolerance:
            reasons.append("heading")
        pairs.append(dict(common_m=common, extrapolation_m=distance, width_m=width,
                          heading_delta_rad=heading_delta, rejected_by=reasons))
    observable = 0
    diagnostics = []
    for index, center in enumerate(sorted(scene.centers, reverse=True)):
        offsets = [round(center + side * rig.lane_width / 2, 9) for side in (1, -1)]
        common = intersect(*(visibility[offset][1] for offset in offsets))
        distance = interval_distance(x, common)
        visible = distance == 0.
        observable += visible
        if index in matched:
            reason = "correct"
        elif any(m["truth_index"] == index for m in measurements):
            reason = "geometry_error"
        elif distance is None or distance > config.max_extrapolation:
            image_distance = interval_distance(x, intersect(*(visibility[offset][0] for offset in offsets)))
            reason = ("field_of_view_or_tape_extent" if image_distance is None or image_distance > config.max_extrapolation
                      else "outside_roi_or_forward_interval")
        elif common[1] - common[0] < config.min_span / 2:
            reason = "insufficient_geometric_support"
        else:
            top, bottom = evidence["roi"]
            mask = evidence["mask"][top:bottom]
            expected_edges = expected[index, :2]
            near_fit = [any(abs(line.y(x) - edge) <= config.width_tolerance for line in fits)
                        for edge in expected_edges]
            if not mask.any() or mask.all():
                reason = "segmentation_no_contrast"
            elif all(near_fit):
                reason = "boundary_pairing"
            elif not any(len(points) for _, _, points, _ in evidence["candidates"]):
                reason = "segmentation_or_projected_support"
            else:
                reason = "contour_or_line_fit_support"
        diagnostics.append(dict(truth_index=index, common_m=common,
                                extrapolation_m=distance, diagnosis=reason))
    def pack(value):
        return json.dumps(value, separators=(",", ":"), allow_nan=False)

    def rounded(value):
        if isinstance(value, dict):
            return {key: rounded(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [rounded(item) for item in value]
        return round(float(value), 6) if isinstance(value, (float, np.floating)) else value
    return dict(experiment=experiment, camera=profile, case=scene.name, lateral_m=scene.lateral,
                heading_deg=round(float(np.rad2deg(scene.yaw)), 6), lookahead_m=x, factor=factor, delta=amount,
                expected=len(expected), observable=observable, reported=len(measured), correct=len(matched),
                missed=len(expected)-len(matched), false_positive=len(measured)-len(matched),
                invalid=int(not result.valid), left_error_m=peak[0], right_error_m=peak[1],
                center_error_m=peak[2], heading_error_deg=peak[3], truth=pack(rounded(expected.tolist())),
                estimates=pack(rounded(measurements)), visibility=pack(rounded(visibility)),
                fit_support=pack(rounded([asdict(line) for line in fits])), pair_support=pack(rounded(pairs)),
                diagnosis=pack(rounded(diagnostics)), rejected_contours=len(evidence["candidates"])-len(fits))


def visibility_for(scene, rig):
    return {offset: (stripe_visibility(scene, offset, rig, CONFIG, useful=False),
                     stripe_visibility(scene, offset, rig, CONFIG))
            for offset in stripes(scene.centers, rig.lane_width)}


def evaluate(scenes, rig, model, distances, experiment, profile, factor="", amount=0.):
    return [compare(scene, rig, model, replace(CONFIG, lookahead_m=x), experiment, profile,
                    visibility, factor, amount)
            for scene in scenes for visibility in [visibility_for(scene, rig)] for x in distances]


def score(rows, x):
    subset = [row for row in rows if row["lookahead_m"] == x]
    return (sum(row["correct"] for row in subset), -sum(row["false_positive"] for row in subset), -x)


def best(rows):
    return max(LOOKAHEADS, key=lambda x: score(rows, x))


def scene_groups(rig):
    fixed, clean_names = cases(rig)
    clean = [scene for scene in fixed if scene.name in clean_names]
    sweep = [transition(rig, lateral, heading) for lateral in POSITIONS for heading in HEADINGS]
    return fixed, clean, sweep


def profiles():
    rigs = {"nominal": RIG}
    for height in (0.08, 0.10, 0.12, 0.15):
        rigs[f"height_{height:.2f}"] = replace(RIG, camera_xyz=(
            *RIG.camera_xyz[:2], height - RIG.base_height))
    for fov in (70, 80, 90):
        rigs[f"fov_{fov}"] = replace(RIG, hfov_deg=fov)
    for pitch in (10, 15, 25, 30):
        rigs[f"pitch_{pitch}"] = replace(RIG, camera_pitch=np.deg2rad(pitch))
    for height in (0.10, 0.12):
        rigs[f"fov70_height{height:.2f}"] = replace(rigs[f"height_{height:.2f}"], hfov_deg=70)
    return rigs


def summarize(rows, profile, x, label):
    pick = [row for row in rows if row["lookahead_m"] == x]
    return dict(camera=profile, group=label, lookahead_m=x, frames=len(pick),
                expected=sum(row["expected"] for row in pick), observable=sum(row["observable"] for row in pick),
                correct=sum(row["correct"] for row in pick), both=sum(row["correct"] == 2 for row in pick),
                false_positive=sum(row["false_positive"] for row in pick),
                invalid=sum(row["invalid"] for row in pick),
                max_boundary_m=max((max(row["left_error_m"], row["right_error_m"])
                                    for row in pick if row["left_error_m"] != ""), default=""),
                max_center_m=max((row["center_error_m"] for row in pick if row["center_error_m"] != ""), default=""),
                max_heading_deg=max((row["heading_error_deg"] for row in pick
                                     if row["heading_error_deg"] != ""), default=""))


def run(destination):
    destination.mkdir(parents=True, exist_ok=True)
    rigs = profiles()
    fixed, clean, sweep = scene_groups(RIG)
    nominal = evaluate(clean + sweep, RIG, calibration(RIG), LOOKAHEADS, "E01", "nominal")
    names = {scene.name for scene in clean}
    baseline = [row for row in nominal if row["case"] in names]
    transition_rows = [row for row in nominal if row["case"] not in names]
    optimum = best(nominal)
    contenders = sorted(LOOKAHEADS, key=lambda x: score(nominal, x), reverse=True)
    distances = sorted(set([1.1] + [x for x in contenders if x != 1.1][:2]))
    perturbations = {"height_mm": (1, 2, 5), "pitch_deg": (0.1, 0.25, 0.5, 1), "focal_pct": (1, 2, 5)}
    factors = [(factor, sign * amount) for factor, values in perturbations.items()
               for amount in values for sign in (-1, 1)]
    sensitivity = evaluate(clean + sweep, RIG, calibration(RIG), distances, "E02", "nominal")
    for factor, amount in factors:
        sensitivity.extend(evaluate(clean + sweep, RIG, calibration(RIG, factor, amount),
                                    distances, "E02", "nominal", factor, amount))
    lower_probes = {"height_mm": 0.5, "pitch_deg": 0.025, "focal_pct": 0.25}
    for factor, amount in lower_probes.items():
        for sign in (-1, 1):
            sensitivity.extend(evaluate(clean + sweep, RIG, calibration(RIG, factor, sign * amount),
                                        [1.1, optimum], "E02_probe", "nominal", factor, sign * amount))
    designs = []
    summaries = []
    camera_metrics = []
    for name, rig in rigs.items():
        _, c, t = scene_groups(rig)
        data = nominal if name == "nominal" else evaluate(
            c + t, rig, calibration(rig), LOOKAHEADS, "E03", name)
        designs.extend(data if name != "nominal" else [])
        x = best(data)
        for group, label in ((names, "clean"), (set(s.name for s in t), "transition")):
            summaries.append(summarize([row for row in data if row["case"] in group], name, x, label))
        sample = t[len(t)//2]
        full = visibility_for(sample, rig)
        camera_metrics.append(dict(camera=name, lookahead_m=x,
            near_ground_m=stripe_visibility(sample, 0., rig, CONFIG, useful=False)[0],
            min_stripe_width_px_at_1_6m=min(tape_pixels(sample, offset, 1.6, rig) for offset in full),
            outer_visible_from_m=min((interval[0] for offset, (interval, _) in full.items()
                                      if offset != 0 and interval), default=None)))
        for factor, amount in (("height_mm", -2), ("height_mm", 2), ("pitch_deg", -0.25),
                                ("pitch_deg", 0.25), ("focal_pct", -2), ("focal_pct", 2)):
            designs.extend(evaluate(c + t, rig, calibration(rig, factor, amount), [x],
                                    "E03", name, factor, amount))

    ranking = []
    for name, rig in rigs.items():
        x = next(row["lookahead_m"] for row in summaries if row["camera"] == name)
        rows = [row for row in designs if row["camera"] == name and row["factor"]]
        clean_summary, transition_summary = [row for row in summaries if row["camera"] == name]
        ranking.append((transition_summary["correct"], clean_summary["correct"],
                        -transition_summary["false_positive"] - clean_summary["false_positive"],
                        sum(row["correct"] for row in rows), -x, name))
    winner = max(row for row in ranking if row[-1] != "nominal")[-1]
    selected = [("production_baseline", "nominal", 1.1), ("nominal_optimized", "nominal", optimum),
                ("hypothetical_best", winner, next(row["lookahead_m"] for row in summaries
                                                  if row["camera"] == winner))]
    final = []
    for label, name, x in selected:
        rig = rigs[name]
        scenes, _, t = scene_groups(rig)
        final.extend(evaluate(scenes + t, rig, calibration(rig), [x], "comparison", label))
    for name, rows in (("E01.csv.gz", nominal), ("E02.csv.gz", sensitivity),
                       ("E03.csv.gz", designs), ("comparison.csv.gz", final),
                       ("camera_summary.csv", summaries), ("camera_metrics.csv", camera_metrics),
                       ("nominal_summary.csv", [
                           summarize(group, "nominal", x, label) for x in LOOKAHEADS
                           for group, label in ((baseline, "clean"), (transition_rows, "transition"))])):
        write_csv(destination / name, rows)
    metadata = dict(baseline_commit=BASELINE, config=asdict(CONFIG), rigs={k: asdict(v) for k, v in rigs.items()},
                    lookaheads_m=LOOKAHEADS, lateral_positions_m=POSITIONS, headings_deg=HEADINGS,
                    e02_distances_m=distances, e02_perturbations=perturbations, e02_lower_probes=lower_probes, selected=selected,
                    acceptance_m_m_deg=[0.03, 0.03, 3], seed=443,
                    e03_ranking=sorted(ranking, reverse=True))
    (destination / "configuration.json").write_text(json.dumps(metadata, indent=2) + "\n")
    time_experiments(destination, clean + sweep, rigs, selected)
    from figures import render
    render(destination, nominal, sensitivity, summaries, final, rigs, selected)
    return metadata


def time_experiments(destination, scenes, rigs, selected):
    def measure(label, images, rig, distances, repeats):
        model = calibration(rig)
        for scene in images[:12]:
            detect(scene.image, model, CONFIG)
        return [timed_case(scene, model, replace(CONFIG, lookahead_m=x), label)
                for x in distances for _ in range(repeats) for scene in images]

    rows = measure("E01_sweep", scenes, RIG, LOOKAHEADS, 1)
    for label, name, x in selected:
        _, clean, sweep = scene_groups(rigs[name])
        rows.extend(measure(label, clean + sweep, rigs[name], [x], 3))
    write_csv(destination / "timing.csv", rows)
    summary = [f"{platform.platform()} | Python {platform.python_version()} | OpenCV {cv2.__version__} | "
               f"NumPy {np.__version__}",
               "12 warm-up frames per group. Core calls exclude diagnostic evidence and rendering."]
    for label in ("E01_sweep", *(item[0] for item in selected)):
        samples = [row["core_ms"] for row in rows if row["series"] == label]
        summary.append(f"{label}: {len(samples)} calls, mean {np.mean(samples):.3f} ms, "
                       f"median {np.median(samples):.3f} ms, P95 {np.percentile(samples, 95):.3f} ms, "
                       f"max {max(samples):.3f} ms")
    (destination / "timing.txt").write_text("\n".join(summary) + "\n")


def timed_case(scene, model, config, label):
    start = perf_counter_ns()
    detect(scene.image, model, config)
    elapsed = (perf_counter_ns() - start) / 1e6
    return dict(series=label, case=scene.name, lookahead_m=config.lookahead_m,
                core_ms=round(elapsed, 4))


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "results")
    print(run(parser.parse_args().out)["selected"])
