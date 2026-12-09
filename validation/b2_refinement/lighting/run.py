"""Run the development search and independent held-out evaluation."""

from dataclasses import asdict
import argparse
import csv
import json
from pathlib import Path
import platform

import cv2
import numpy as np

from lighting_cases import dataset
from methods import CONFIG, Method, evaluate
from validation.b2_refinement.lookahead.geometry import Scene, stripe_visibility, stripes
from mct443s_navigation.core.lane import GroundCamera, stripe_pixels
from mct443s_navigation.fixtures import camera
from mct443s_navigation.fixtures.lane_cases import expected_geometry
from mct443s_navigation.fixtures.model import Rig

RIG = Rig()
LIMITS = [0.03, 0.03, 0.03, 3.]
CLEAN = {"centered", "displaced", "heading", "offset_right", "heading_right", "two_lanes"}
BLOCKS = (15, 31, 51, 71)
CONSTANTS = (3, 5, 10, 15)
FIXED = (40, 60, 80, 100, 120, 140)


def write(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def camera_model():
    return GroundCamera(camera.intrinsics(RIG), camera.optical_rotation(RIG), RIG.camera_xyz)


def physical(case):
    scene = Scene(case.name, case.image, case.centers, case.yaw,
                  near=.14 if case.source in camera.SCENES else .23,
                  far=1.18 if case.source == "track_end" else 5.)
    offsets = stripes(case.centers, RIG.lane_width)
    intervals = {offset: stripe_visibility(scene, offset, RIG, CONFIG) for offset in offsets}
    observable = 0
    for center in case.centers:
        supports = [intervals[round(center+side*RIG.lane_width/2, 9)] for side in (-1, 1)]
        observable += all(s is not None and s[0] <= CONFIG.lookahead_m <= s[1] for s in supports)
    return observable, intervals


def tape_support(case, intervals, mask):
    ratios = []
    for offset, interval in intervals.items():
        if interval is None:
            continue
        x = np.linspace(*interval, num=80)
        y = x*np.tan(case.yaw) + offset/np.cos(case.yaw)
        pixels = np.rint(camera.project(np.column_stack((x, y, np.full_like(x, -RIG.base_height))),
                                        RIG)).astype(int)
        u = np.clip(pixels[:, 0], 0, mask.shape[1]-1)
        v = np.clip(pixels[:, 1], 0, mask.shape[0]-1)
        ratios.append(float(np.mean(mask[v, u] != 0)))
    return ratios


def score_case(case, model, method, geom):
    result, info = evaluate(case.image, model, method, diagnostics=True)
    truth = expected_geometry(case.centers, case.yaw, CONFIG.lookahead_m)
    correct = {}
    mistakes = []
    for lane in result.lanes:
        observed = [lane.left_y_m, lane.right_y_m, lane.center_y_m, lane.heading_error_rad]
        error, index = None, None
        if len(truth):
            index = int(np.argmin(np.abs(truth[:, 2] - lane.center_y_m)))
            error = abs(truth[index] - observed)
            error[3] = np.rad2deg(error[3])
            if index not in correct and np.all(error <= LIMITS):
                correct[index] = error
                continue
        mistakes.append(dict(lane=observed, nearest_truth=index,
                             error=None if error is None else error.tolist()))
    errors = np.max(list(correct.values()), axis=0).tolist() if correct else [None]*4
    visible, intervals = geom
    support = tape_support(case, intervals, info["mask"])
    fitted = sum(line is not None for _, _, _, line in info["candidates"])
    diagnoses = []
    if len(truth) > visible:
        diagnoses.append("limited_geometric_visibility")
    if mistakes:
        diagnoses.append("incorrect_accepted_geometry")
    if len(correct) < visible:
        if info["foreground"] > .65 or any(ratio < .50 for ratio in support):
            diagnoses.append("threshold_support_or_occlusion")
        elif fitted < 2:
            diagnoses.append("contour_or_fit_rejection")
        else:
            diagnoses.append("pairing_or_partial_support")
    return dict(split=case.split, case=case.name, category=case.category, source=case.source,
                variation=case.value, method=method.key, expected=len(truth), observable=visible,
                reported=len(result.lanes), correct=len(correct), false_positive=len(mistakes),
                missed=len(truth)-len(correct), invalid=int(not result.valid),
                left_error_m=errors[0], right_error_m=errors[1],
                center_error_m=errors[2], heading_error_deg=errors[3],
                false_estimates=json.dumps(mistakes, separators=(",", ":")), mode=info["mode"],
                threshold=info["threshold"], block=method.block or None,
                subtraction=method.subtraction if method.block else None,
                foreground=round(info["foreground"], 6), fixed_foreground=info["fixed_ratio"],
                p01=info["p01"], p90=info["p90"], fallback=int(bool(info["fallback_ns"])),
                selection_reason=info["reason"], contours=len(info["candidates"]), fitted_stripes=fitted,
                tape_center_mask_support=json.dumps([round(v, 3) for v in support]),
                diagnostic="|".join(diagnoses))


def summarize(rows):
    correct = sum(row["correct"] for row in rows)
    expected = sum(row["expected"] for row in rows)
    return dict(frames=len(rows), expected=expected, observable=sum(row["observable"] for row in rows),
                reported=sum(row["reported"] for row in rows), correct=correct,
                correct_rate=correct/expected if expected else None,
                false_positive=sum(row["false_positive"] for row in rows),
                negative_false_positive=sum(row["false_positive"] for row in rows if not row["expected"]),
                missed=expected-correct, invalid=sum(row["invalid"] for row in rows),
                fallback=sum(row["fallback"] for row in rows),
                normal_correct=sum(row["correct"] for row in rows if row["category"]=="brightness"
                                   and row["variation"] in (1., 1.25)),
                boundary_max_m=max((max(row["left_error_m"], row["right_error_m"])
                                    for row in rows if row["left_error_m"] is not None), default=None),
                center_max_m=max((row["center_error_m"] for row in rows
                                  if row["center_error_m"] is not None), default=None),
                heading_max_deg=max((row["heading_error_deg"] for row in rows
                                     if row["heading_error_deg"] is not None), default=None))


def rank(summary):
    return (-summary["negative_false_positive"], -summary["false_positive"],
            summary["normal_correct"], summary["correct"], -(summary["center_max_m"] or 0))


def benchmark(output, model, methods, cases):
    rows = []
    for method in methods:
        for case in cases:
            evaluate(case.image, model, method)
        for _ in range(4):
            for case in cases:
                _, info = evaluate(case.image, model, method)
                rows.append(dict(method=method.key, split=case.split, case=case.name,
                                 threshold_ms=info["threshold_ns"]/1e6, core_ms=info["total_ns"]/1e6,
                                 fallback_ms=info["fallback_ns"]/1e6))
    measurements = []
    for method in methods:
        selected = [row for row in rows if row["method"] == method.key]
        for key in ("threshold_ms", "core_ms", "fallback_ms"):
            values = [row[key] for row in selected if key != "fallback_ms" or row[key]]
            if values:
                measurements.append(dict(method=method.key, metric=key, samples=len(values),
                                         mean=np.mean(values), median=np.median(values),
                                         p95=np.percentile(values, 95), maximum=max(values),
                                         fallback_rate=sum(bool(row["fallback_ms"]) for row in selected)/len(selected)))
    write(output / "timing.csv", measurements)
    (output / "environment.txt").write_text(
        f"{platform.platform()} | Python {platform.python_version()} | OpenCV {cv2.__version__} | NumPy {np.__version__}\n"
        f"OpenCV threads: {cv2.getNumThreads()}; each method warmed on {len(cases)} frames, then four timed passes.\n")
    return measurements


def shape_diagnostics(model, methods, cases):
    names = {"two_lanes", "uneven_light", "noise_40", "negative_tile", "shadow_1"}
    rows = []
    for case in cases:
        if case.split == "development" or case.name not in names:
            continue
        for method in methods:
            _, info = evaluate(case.image, model, method, diagnostics=True)
            widths = []
            for contour, _, _, line in info["candidates"]:
                if line is None:
                    continue
                a, b, v = np.array(stripe_pixels(contour, info["mask"])).T
                left = model.ground(np.column_stack((a, v)), CONFIG, keep_invalid=True)
                right = model.ground(np.column_stack((b, v)), CONFIG, keep_invalid=True)
                delta = right-left
                width = abs(delta[:, 1]-line.slope*delta[:, 0])/np.hypot(1, line.slope)
                if np.isfinite(width).any():
                    widths.append(round(float(np.nanmedian(width))*1000, 2))
            rows.append(dict(split=case.split, case=case.name, method=method.key,
                             contours=len(info["candidates"]), fitted_widths_mm=json.dumps(widths)))
    return rows


def run(output):
    output.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    model = camera_model()
    cases = dataset()
    geometry = {(case.split, case.name): physical(case) for case in cases}
    dev = [case for case in cases if case.split == "development"]

    def trial(method, inputs):
        return [score_case(case, model, method, geometry[case.split, case.name]) for case in inputs]

    development = []
    metrics = {}

    def tune(methods):
        for method in methods:
            rows = trial(method, dev)
            development.extend(rows)
            metrics[method.key] = summarize(rows)
        return max(methods, key=lambda method: rank(metrics[method.key]))

    baseline = Method("fixed")
    fixed = tune([Method("fixed", threshold=value) for value in FIXED])
    otsu = tune([Method("otsu")])
    mean, gaussian = [tune([Method(mode, block=block, subtraction=value)
                            for block in BLOCKS for value in CONSTANTS])
                      for mode in ("mean", "gaussian")]
    conditional = tune([Method("conditional", threshold=alternative.threshold,
                               block=alternative.block, subtraction=alternative.subtraction,
                               alternative=alternative.mode)
                        for alternative in (fixed, otsu, mean, gaussian)])
    selected = list({method.key: method for method in (baseline, fixed, otsu, mean, gaussian, conditional)}.values())
    selected_rows = [row for row in development if row["method"] in {m.key for m in selected}]
    for method in selected:
        selected_rows.extend(trial(method, [case for case in cases if case.split != "development"]))
    write(output / "development_grid.csv", development)
    write(output / "per_case.csv", selected_rows)
    write(output / "parameter_summary.csv", [dict(method=key, **summary) for key, summary in metrics.items()])
    summary = [dict(method=method.key, split=split,
                    **summarize([row for row in selected_rows if row["method"] == method.key and row["split"] == split]))
               for method in selected for split in ("development", "held_out", "archive")]
    write(output / "summary.csv", summary)
    (output / "configuration.json").write_text(json.dumps(dict(
        baseline="06f5149c7daeeb9c7c9b076449da6d586dd314ee", preceding="0104b0c987126b2d6521486a45e4fcfccbf71a65",
        rig=asdict(RIG), detector=asdict(CONFIG), limits=LIMITS,
        fixed_thresholds=FIXED, blocks=BLOCKS, subtraction_constants=CONSTANTS,
        conditional_gate=dict(foreground_min=.65, floor_p90_max=100, percentile_gap_min=12),
        selected=[dict(key=method.key, **asdict(method)) for method in selected]), indent=2)+"\n")
    write(output / "shape_diagnostics.csv", shape_diagnostics(model, selected, cases))
    timing = benchmark(output, model, selected, cases)
    from figures import render
    render(output, model, selected, cases, selected_rows, summary, timing, metrics)
    print(*(method.key for method in selected))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "results")
    run(parser.parse_args().out)
