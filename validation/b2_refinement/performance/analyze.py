"""Join benchmark process logs by source stamp and summarize the measured interval."""

import argparse
from collections import defaultdict
import csv
import json
from pathlib import Path
import platform

import cv2
import numpy as np

from mct443s_navigation.core.lane import GroundCamera, LaneConfig, detect
from mct443s_navigation.fixtures.camera import intrinsics, optical_rotation
from mct443s_navigation.fixtures.lane_cases import expected_geometry, make_cases
from mct443s_navigation.fixtures.model import Rig


NS_PER_MS = 1e6
LIMITS = np.array([.03, .03, .03, 3.])
STALE_WATCHDOG = "stale camera input"


def read(path):
    return json.loads(path.read_text())


def csv_table(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def statistics(values):
    if not len(values):
        return dict(mean_ms=None, median_ms=None, p95_ms=None, max_ms=None, min_ms=None, samples=0)
    return dict(mean_ms=round(float(np.mean(values)), 4), median_ms=round(float(np.median(values)), 4),
                p95_ms=round(float(np.percentile(values, 95)), 4),
                max_ms=round(float(np.max(values)), 4), min_ms=round(float(np.min(values)), 4), samples=len(values))


def source_id(header):
    stamp = header["stamp"]
    return stamp["sec"] * 10**9 + stamp["nanosec"]


def joined(camera_rows, detector_rows, geometry_rows, debug_rows):
    published = {stamp: dict(phase=phase, scene=scene,
                             image_pub=begin, image_sent=image_end, info_sent=info_end)
                 for stamp, phase, scene, begin, image_end, info_end in camera_rows}
    for stamp, stage, mono in detector_rows:
        if stamp in published:
            published[stamp][stage] = mono
    watchdog = []
    for arrival_ros, arrival_mono, result in geometry_rows:
        stamp = source_id(result["header"])
        if stamp not in published:
            raise ValueError(f"Geometry source stamp {stamp} was not published")
        if result["header"]["frame_id"] != "b1_mock/base_link" or result["lookahead_m"] != 1.1:
            raise ValueError("Unexpected geometry frame or lookahead")
        if result["valid"] != bool(result["lanes"]):
            raise ValueError("Geometry validity and lane content disagree")
        if result["reason"] == STALE_WATCHDOG:
            if result["valid"]:
                raise ValueError("Stale watchdog result is valid")
            watchdog.append((stamp, arrival_ros, arrival_mono))
        else:
            if "result" in published[stamp]:
                raise ValueError(f"Duplicate geometry source stamp {stamp}")
            published[stamp].update(result=result, received=arrival_mono,
                                    latency=(arrival_ros-stamp)/NS_PER_MS)
    for stamp, arrival, frame in debug_rows:
        if stamp not in published or frame != "b1_mock/camera_optical":
            raise ValueError("Debug image has unexpected source stamp or frame")
        if "debug_received" in published[stamp]:
            raise ValueError("Duplicate debug source stamp")
        published[stamp]["debug_received"] = arrival
    return published, watchdog


def pending_bound(frames):
    """Peak waiting pairs seen by the Python subscribers and published upper bound."""
    def peak(start_key, ready):
        events = []
        for frame in frames:
            available = ready(frame)
            if available is not None:
                events.append((available, 1))
            if available is not None and start_key in frame:
                events.append((frame[start_key], -1))
        count = high = 0
        # Completion wins ties, so an immediate start has no pending depth.
        for _, delta in sorted(events):
            count += delta
            high = max(high, count)
        return high
    complete = lambda row: max(row["image"], row["info"]) if "image" in row and "info" in row else None
    return peak("start", complete), peak("start", lambda row: row["image_pub"])


def measurements(frames):
    stages = {
        "image_publish": ("image_pub", "image_sent"),
        "info_publish": ("image_sent", "info_sent"),
        "image_to_callback": ("image_pub", "image"),
        "info_to_callback": ("image_sent", "info"),
        "pair_dispatch": ("arrivals", "start"),
        "pair_wait": ("first_arrival", "start"),
        "conversion_validation": ("start", "converted"),
        "tf_lookup": ("converted", "tf_done"),
        "calibration_preparation": ("tf_done", "prepared"),
        "core": ("prepared", "core_done"),
        "geometry_publish": ("geometry_start", "geometry_done"),
        "geometry_to_subscriber": ("geometry_start", "received"),
        "overlay": ("geometry_done", "overlay_done"),
        "debug_conversion": ("overlay_done", "debug_converted"),
        "debug_publish": ("debug_converted", "end"),
        "callback_total": ("start", "end"),
        "start_age_estimate": ("image_pub", "start"),
        "debug_source_proxy": ("image_pub", "debug_received"),
        "monotonic_geometry_proxy": ("image_pub", "received"),
    }
    metrics = defaultdict(list)
    for original in frames:
        row = original.copy()
        if "image" in row and "info" in row:
            row["first_arrival"], row["arrivals"] = sorted((row["image"], row["info"]))
        for label, (start, end) in stages.items():
            if start in row and end in row:
                metrics[label].append((row[end]-row[start])/NS_PER_MS)
        if "latency" in row:
            metrics["source_to_geometry"].append(row["latency"])
            proxy = (row["received"]-row["image_pub"])/NS_PER_MS
            if abs(row["latency"]-proxy) <= 2:
                metrics["ros_clock_consistent"].append(row["latency"])
    return metrics


def signature(result):
    return dict(valid=result["valid"], reason=result["reason"], lanes=result["lanes"])


def equivalent(result, reference):
    if (result["valid"], result["reason"], len(result["lanes"])) != (
            reference["valid"], reference["reason"], len(reference["lanes"])):
        return False
    for observed, expected in zip(result["lanes"], reference["lanes"]):
        if observed.keys() != expected.keys():
            return False
        for field, value in observed.items():
            target = expected[field]
            if isinstance(value, bool):
                if value != target:
                    return False
            elif abs(value-target) > 1e-12:
                return False
    return True


def score(result, truth):
    matched = set()
    max_error = np.zeros(4)
    for lane in result["lanes"]:
        observed = [lane["left_y_m"], lane["right_y_m"], lane["center_y_m"], lane["heading_error_rad"]]
        index = int(np.argmin(abs(truth[:, 2]-lane["center_y_m"]))) if len(truth) else None
        if index is None or index in matched or not (lane["left_observed"] and lane["right_observed"]):
            continue
        errors = abs(truth[index]-observed)
        errors[3] = np.rad2deg(errors[3])
        if np.all(errors <= LIMITS):
            matched.add(index)
            max_error = np.maximum(max_error, errors)
    return len(matched), len(result["lanes"])-len(matched), max_error


def group_stats(folder, scenes, signatures):
    meta = read(folder / "run.json")
    files = {name: read(folder / f"{name}.json") for name in ("camera", "geometry", "detector")}
    debug = read(folder / "debug.json") if meta["subscriber"] else dict(records=[], cpu_seconds=0)
    records, watchdog = joined(*(files[name]["records"] for name in ("camera", "detector", "geometry")),
                               debug["records"])
    frames = [row for row in records.values() if row["phase"] == "measured"]
    if not frames:
        raise ValueError(f"No measured inputs in {folder}")
    output = [row for row in frames if "result" in row]
    timings = measurements(frames)
    pending, published_upper = pending_bound(frames)
    start, stop = frames[0]["image_pub"], frames[-1]["image_pub"]
    elapsed = (stop-start)/1e9
    valid = sum(row["result"]["valid"] for row in output)
    peak_age = max(timings["start_age_estimate"], default=None)
    last_measured = [stamp for stamp, row in records.items() if row["phase"] == "measured"][-1]
    first_resume_stamp, first_resume = next((stamp, row) for stamp, row in records.items()
                                           if row["phase"] == "recovery")
    pause = [(stamp, wall, mono) for stamp, wall, mono in watchdog
             if frames[-1]["image_pub"] < mono < first_resume["image_pub"]]
    resume = next((row for row in records.values() if row["phase"] == "recovery" and
                   row.get("result", {}).get("valid")), None)
    measure_clock_gaps = [(b[0]-a[0]-(b[3]-a[3]))/NS_PER_MS
                          for a, b in zip(files["camera"]["records"], files["camera"]["records"][1:])
                          if a[1] == b[1] == "measured"]
    pause_ok = len(pause) == 1 and pause[0][0] == last_measured and pause[0][1]-pause[0][0] >= 250e6
    latency = statistics(timings["source_to_geometry"])
    geometry_ok = admitted_geometry_ok = True
    rejected_stamps = []
    accuracy = defaultdict(list)
    for row in output:
        result = row["result"]
        actual = signature(result)
        accuracy[row["scene"]].append(actual)
        target = signatures[meta["threshold"], row["scene"]]
        same = equivalent(actual, target)
        geometry_ok &= same
        if result["reason"] == "invalid or stale camera timestamp":
            rejected_stamps.append(row["latency"])
        else:
            admitted_geometry_ok &= same
    rows = dict(**meta, published=len(frames), synchronized=None if meta["untraced"] else sum(
                    "start" in row for row in frames),
                processed=None if meta["untraced"] else sum("core_done" in row for row in frames),
                missing_image=None if meta["untraced"] else sum("image" not in row for row in frames),
                missing_info=None if meta["untraced"] else sum("info" not in row for row in frames),
                image_only=None if meta["untraced"] else sum("image" in row and "info" not in row for row in frames),
                info_only=None if meta["untraced"] else sum("info" in row and "image" not in row for row in frames),
                arrived_but_unsynced=None if meta["untraced"] else sum(
                    "start" not in row and "image" in row and "info" in row for row in frames),
                timestamp_rejected=len(rejected_stamps),
                rejected_with_future_ros_stamp=sum(age < 0 for age in rejected_stamps),
                rejected_with_stale_ros_stamp=sum(age > 250 for age in rejected_stamps),
                output=len(output), valid=valid, invalid=len(output)-valid,
                missing_output=len(frames)-len(output), retention=len(output)/len(frames),
                processed_retention=None if meta["untraced"] else sum(
                    "core_done" in row for row in frames)/len(frames),
                input_hz=(len(frames)-1)/elapsed,
                output_hz=(len(output)-1)/((output[-1]["received"]-output[0]["received"])/1e9)
                if len(output) > 1 else 0,
                debug_outputs=sum("debug_received" in row for row in frames),
                debug_hz=sum("debug_received" in row for row in frames)/meta["duration_s"],
                detector_cpu_pct=100*files["detector"]["cpu_seconds"]/meta["total_wall_s"],
                debug_cpu_pct=100*debug["cpu_seconds"]/meta["total_wall_s"],
                max_pending_pairs=None if meta["untraced"] else pending,
                max_published_pending_upper=None if meta["untraced"] else published_upper,
                max_start_age_ms=peak_age,
                max_abs_ros_step_diff_ms=max(map(abs, measure_clock_gaps), default=None),
                ros_step_gaps_over_2ms=sum(abs(gap) > 2 for gap in measure_clock_gaps),
                latency_clock_disagreement_over_2ms=sum(
                    abs(row["latency"]-(row["received"]-row["image_pub"])/NS_PER_MS) > 2
                    for row in output),
                pause_monotonic_gap_ms=(first_resume["image_pub"]-frames[-1]["image_pub"])/NS_PER_MS,
                pause_ros_gap_ms=(first_resume_stamp-last_measured)/NS_PER_MS,
                pause_watchdog_pass=pause_ok,
                pause_watchdog_age_ms=(pause[0][1]-pause[0][0])/NS_PER_MS if pause else None,
                recovery_first_valid_ms=(resume["received"]-first_resume["image_pub"])/NS_PER_MS if resume else None,
                geometry_equivalent=geometry_ok,
                geometry_equivalent_admitted=admitted_geometry_ok, **latency)
    windows = []
    for second in range(int(meta["duration_s"])+1):
        subset = [row for row in frames if second <= (row["image_pub"]-start)/1e9 < second+1]
        if subset:
            values = measurements(subset)
            windows.append(dict(profile=meta["profile"], repetition=meta["repetition"], second=second,
                                input=len(subset), output=len(values["source_to_geometry"]),
                                max_start_age_ms=max(values["start_age_estimate"], default=None),
                                **statistics(values["source_to_geometry"])))
    per_scene = []
    scene_timing = []
    for name, results in sorted(accuracy.items()):
        _, centers, yaw = scenes[name]
        truth = expected_geometry(centers, yaw, 1.1)
        good, false, errors = zip(*(score(result, truth) for result in results))
        worst = np.max(errors, axis=0) if sum(good) else [None]*4
        per_scene.append(dict(profile=meta["profile"], repetition=meta["repetition"], scene=name,
                              frames=len(results), expected=len(truth)*len(results), correct=sum(good),
                              false_positive=sum(false), invalid=sum(not r["valid"] for r in results),
                              max_left_m=worst[0], max_right_m=worst[1], max_center_m=worst[2],
                              max_heading_deg=worst[3]))
        scene_stages = measurements([row for row in frames if row["scene"] == name])
        for stage in ("core", "callback_total", "source_to_geometry"):
            if scene_stages[stage]:
                scene_timing.append(dict(profile=meta["profile"], repetition=meta["repetition"],
                                         scene=name, stage=stage, **statistics(scene_stages[stage])))
    return rows, timings, windows, per_scene, scene_timing


def baseline(scenes):
    rig = Rig()
    camera = GroundCamera(intrinsics(rig), optical_rotation(rig), rig.camera_xyz)
    workload, signatures = [], {}
    from dataclasses import asdict, replace
    for threshold in (100, 40):
        for name, (image, centers, yaw) in scenes.items():
            evidence = {}
            result = detect(image, camera, replace(LaneConfig(), threshold=threshold), evidence)
            signatures[threshold, name] = dict(valid=result.valid, reason=result.reason,
                                               lanes=[asdict(lane) for lane in result.lanes])
            workload.append(dict(threshold=threshold, scene=name,
                                 foreground_fraction=np.count_nonzero(evidence["mask"])/(
                                     (evidence["roi"][1]-evidence["roi"][0])*image.shape[1]),
                                 contours=len(evidence["candidates"]),
                                 accepted_stripes=sum(line is not None for _, _, _, line in evidence["candidates"]),
                                 lanes=len(result.lanes)))
    return signatures, workload


def analyze(raw, output):
    output.mkdir(parents=True, exist_ok=True)
    scenes = make_cases()
    signatures, workload = baseline(scenes)
    runs, stage_stats, windows, geometry, by_scene = [], [], [], [], []
    combined = defaultdict(list)
    for folder in sorted(raw.iterdir()):
        if not (folder / "run.json").exists():
            continue
        run, stages, buckets, accuracy, scene_times = group_stats(folder, scenes, signatures)
        runs.append(run)
        windows.extend(buckets)
        geometry.extend(accuracy)
        by_scene.extend(scene_times)
        for key, values in stages.items():
            if values:
                combined[run["profile"], key].extend(values)
                stage_stats.append(dict(profile=run["profile"], repetition=run["repetition"], stage=key,
                                        **statistics(values)))
    if not runs:
        raise ValueError("No completed sessions")
    per_profile = [dict(profile=profile, stage=stage, **statistics(values))
                   for (profile, stage), values in sorted(combined.items())]
    actual_scene_names = {row["scene"] for row in geometry}
    for name, data in (("runs.csv", runs), ("stages_by_run.csv", stage_stats),
                       ("stages.csv", per_profile), ("time_windows.csv", windows),
                       ("scene_timing.csv", by_scene),
                       ("geometry.csv", geometry),
                       ("workload.csv", [row for row in workload if row["scene"] in actual_scene_names])):
        csv_table(output / name, data)
    (output / "environment.txt").write_text(
        f"{platform.platform()} | Python {platform.python_version()} | OpenCV {cv2.__version__} | "
        f"NumPy {np.__version__} | OpenCV threads {cv2.getNumThreads()}\nLaunch plan: Cyclone DDS, domain 91, SUBNET, OPENBLAS_NUM_THREADS=1.\n")
    (output / "configuration.json").write_text(json.dumps(dict(
        baseline="508f3f6370749ec07bbc8991a86fc77b55555999",
        acquired_stamp="Host ROS system time immediately before camera publish",
        stale_policy_s=.25, measured_scene_slots=6, pause_target_s=.65,
        recovery_window_s=1., geometry_acceptance_m_m_deg=LIMITS[[0, 2, 3]].tolist(),
        profiles=sorted({run["profile"] for run in runs})), indent=2)+"\n")
    if len(runs) > 1:
        from figures import render
        render(output, runs, combined, windows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, required=True)
    parser.add_argument("--out", type=Path, default=Path(__file__).parent / "results")
    args = parser.parse_args()
    analyze(args.raw, args.out)
