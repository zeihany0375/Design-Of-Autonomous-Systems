"""Export B5-R1 evidence while retaining full event traces outside the repository."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "b5"))
from suite import compare, numeric_tree
from timing import GUARD_NS, JUMP_NS, NS, PAUSE_NS, RESET_AT, age_components, retention, window_complete
from world import KINDS, RATES, source_ns

SOURCE = {"lane_info": "camera/image_raw", "obstacle_info": "scan", "odom": "joint_states"}
WORKER = {"lane_info": "lane", "obstacle_info": "obstacle", "odom": "state"}
KEYS = {topic: kind for kind, names in KINDS.items() for topic in names}


def read(path):
    return json.loads(path.read_text())


def write(path, rows):
    rows = list(rows)
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, list(dict.fromkeys(key for row in rows for key in row)), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def stats(label, values, scale=1_000_000):
    data = np.asarray(list(values), dtype=float) / scale
    if not len(data):
        return {}
    return {f"{label}_{key}": round(float(value), 6) for key, value in
            (("mean", data.mean()), ("median", np.median(data)), ("p95", np.percentile(data, 95)),
             ("min", data.min()), ("max", data.max()))}


def add_stats(row, *groups):
    for group in groups:
        row.update(group)


def clock_summary(name, source_name, pairs):
    if len(pairs) < 2:
        return {}
    mono, system, width = np.asarray(pairs, dtype=np.int64).T
    offset = system - mono
    divergence = offset - offset[0]
    steps = np.diff(offset)
    row = dict(run=name, clock=source_name, samples=len(pairs), initial_offset_ns=int(offset[0]),
               elapsed_s=round((mono[-1] - mono[0])/NS, 6), end_ms=float(divergence[-1]/1e6),
               forward_steps_gt20ms=int(sum(steps > 20_000_000)),
               backward_steps_gt20ms=int(sum(steps < -20_000_000)),
               max_forward_step_ms=float(max(0, steps.max())/1e6),
               max_backward_step_ms=float(min(0, steps.min())/1e6))
    add_stats(row, stats("divergence_ms", divergence), stats("abs_divergence_ms", abs(divergence)),
               stats("sample_gap_ms", np.diff(mono)), stats("pairing_width_ms", width))
    return row


def host_clock(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    names = [name for name in rows[0] if name.endswith("_ns")
             and name not in ("monotonic_ns", "pairing_width_ns", "sampling_delay_ns")]
    for name in names:
        pairs = [(int(row["monotonic_ns"]), int(row[name]), int(row["pairing_width_ns"])) for row in rows]
        yield clock_summary(path.parent.name, name, pairs) | stats("sampling_delay_ms",
                                                                     (int(row["sampling_delay_ns"]) for row in rows))


def qualified_system_clock(path):
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if len(rows) < 600 or int(rows[-1]["monotonic_ns"])-int(rows[0]["monotonic_ns"]) < 59*NS:
        return False
    first = rows[0]
    pair = int(first["system_ns"])-int(first["monotonic_ns"])
    initial_width = int(first["pairing_width_ns"])
    return all(abs(int(row["system_ns"])-int(row["monotonic_ns"])-pair)
               <= 2_000_000 + (initial_width+int(row["pairing_width_ns"]))//2 for row in rows)


def audit_archive(root, label):
    for path in sorted(root.iterdir()):
        if not (path/"monitor.json").is_file() or not (path/"metadata.json").is_file():
            continue
        name = f"{label}/{path.name}"
        observed = [row for row in read(path/"monitor.json")["rows"] if row[2] and row[3]]
        if not observed:
            continue
        result = clock_summary(name, "observer_system", [(r[3],r[2],0) for r in observed])
        # The archive lacks pairing widths and the monotonic anchor. The first wheel
        # publish-return is a proxy for its nominal schedule, not an exact anchor.
        result = {key: value for key, value in result.items() if not key.startswith("pairing_width")}
        wheel = next((row for row in read(path/"feed_motion.json")["rows"] if row[0] == "joint_states"), None)
        sends = {stamp: mono for topic, stamp, mono in read(path/"feed_optical.json")["rows"]
                 if topic == "camera/image_raw"}
        epoch = read(path/"metadata.json")["epoch"]
        lane = [r for r in observed if r[0] == "lane_info" and r[1] in sends and r[1] >= epoch + 4*NS]
        result.update(stats("lane_source_age_ms", (clock - stamp for _,stamp,clock,_,_ in lane)))
        result.update(stats("lane_delivery_ms", (mono-sends[stamp] for _,stamp,_,mono,_ in lane)))
        if wheel:
            result.update(stats("camera_replay_publish_proxy_ms",
                                (sent-wheel[2]-(stamp-wheel[1]) for stamp,sent in sends.items())))
        yield result


def trial_data(path):
    meta = read(path / "run.json")
    workers = {role: read(path / (role + ".json")) for role in meta.get("roles", [])
               if (path / (role + ".json")).is_file()}
    return meta, workers


def steady_window(meta):
    start = meta["start"]
    warmup = 4 if meta["scenario"] == "S07" else 0
    return start + warmup * NS, start + round(meta["length"] * NS), meta["length"] - warmup


def summarize(path):
    meta, workers = trial_data(path)
    if "start" not in meta:
        return [], [], [], [], [], []
    start, end, duration = steady_window(meta)
    monitor = workers.get("monitor", {})
    incoming = monitor.get("rows", []) + workers.get("optical_monitor", {}).get("rows", [])
    events = [row for role in ("feed_motion", "feed_optical") for row in workers.get(role, {}).get("trace", [])
              if start <= row.get("scheduled", 0) < end]
    report, samples, windows, pair_rows = [], [], [], []
    received = {}
    for topic in (*KEYS, *SOURCE):
        candidates = [row for row in incoming if row[0] == topic and row[3] >= start]
        received[topic] = {}
        for row in candidates:
            received[topic].setdefault(row[1], row)
    scheduled = {}
    for kind in meta["streams"]:
        planned = sum(start <= meta["start"] + source_ns(i, kind) < end
                      for i in range(int(meta["length"] * RATES[kind]) + 1))
        scheduled.update(dict.fromkeys(KINDS[kind], planned))
    published = {topic: {event["source"]: event for event in events
                         if event.get("topic") == topic and event["event"] == "publish"}
                 for topic in scheduled}
    tf = {source: p for topic, source, _, _, p in incoming if topic == "tf"}
    clock_rows = monitor.get("clocks", [])
    wall = [(mono, system, width) for mono, system, _, width in clock_rows]
    ros = [(mono, ros_now, width) for mono, _, ros_now, width in clock_rows if ros_now]
    clocks = [item for item in (clock_summary(path.name, "host_system", wall),
                                clock_summary(path.name, f"ros_{meta['mode']}", ros)) if item]

    for topic, count in scheduled.items():
        sent = published[topic]
        match = sent.keys() & received[topic].keys()
        drops = Counter(e["event"] for e in events if e.get("kind") == KEYS[topic] and "topic" not in e)
        accounted = len(sent) + sum(drops.values())
        row = dict(run=path.name, topic=topic, seconds=duration, scheduled=count, published=len(sent),
                   received=len(match), missing_after_publish=len(sent)-len(match),
                   missing_from_schedule=count-len(match), unaccounted=count-accounted,
                   deadline_miss=drops["deadline_miss"], epoch_skip=drops["epoch_skip"],
                   duplicates=sum(r[0] == topic and r[1] in match for r in incoming)-len(match),
                   publish_hz=len(sent)/duration, receive_hz=len(match)/duration,
                   retention=retention(len(match), len(sent)), scheduled_retention=retention(len(match), count),
                   max_due=max((e["due"] for e in events if e.get("kind") == KEYS[topic]), default=None),
                   first_received_from_start_ms=(min(received[topic][k][3] for k in match)-start)/1e6 if match else None)
        add_stats(row, stats("schedule_late_ms", (e["started"]-e["ready"] for e in sent.values())),
                   stats("generation_ms", (e["generated"]-e["started"] for e in sent.values())),
                   stats("publish_ms", (e["returned"]-e["enter"] for e in sent.values())),
                   stats("spacing_ms", np.diff(sorted(e["enter"] for e in sent.values()))))
        add_stats(row, stats("input_delivery_ms", (received[topic][k][3]-sent[k]["returned"] for k in match)))
        report.append(row)
        if topic == "camera/image_raw":
            ordered = sorted(sent.values(), key=lambda e: e["index"])
            for index in range(0, len(ordered), 4):
                event = ordered[index]
                samples.append(dict(run=path.name, topic=topic, scheduled_s=(event["scheduled"]-start)/NS,
                                    publish_s=(event["enter"]-start)/NS,
                                    late_ms=(event["started"]-event["ready"])/1e6,
                                    generation_ms=(event["generated"]-event["started"])/1e6, due=event["due"],
                                    spacing_ms=(event["enter"]-ordered[index-1]["enter"])/1e6 if index else None))

    for topic, input_topic in SOURCE.items():
        role = WORKER[topic]
        if role not in meta["adapters"]:
            continue
        sent = published.get(input_topic, {})
        matched = sorted(sent.keys() & received[topic].keys())
        statuses = {stamp: status for stamp, status, *_ in workers.get(role, {}).get("rows", [])} if role == "state" else {}
        result = {}
        for stamp, enter, returned in workers.get(role, {}).get("result_publish", []):
            result.setdefault(stamp, (enter, returned))
        valid, usable = (None if topic == "odom" and role not in workers else 0), 0
        ages, mono_ages, drift, deliveries, per_second = [], [], [], [], Counter()
        for stamp in matched:
            _, _, observed, arrival, payload = received[topic][stamp]
            event = sent[stamp]
            if topic == "lane_info":
                valid += payload["valid"]
                usable += payload["valid"]
            elif topic == "obstacle_info":
                valid += payload["corridor_state"] != 0
                usable += "scan_time" in payload
            else:
                if valid is not None:
                    valid += statuses.get(stamp) == "VALID"
                usable += 1
                payload["operating_state"] = statuses.get(stamp)
            actual, source, residual = age_components(event["scheduled"], stamp, arrival, observed)
            mono_ages.append(actual)
            ages.append(source)
            drift.append(residual)
            deliveries.append(arrival - event["returned"])
            per_second[(event["scheduled"]-start)//NS] += 1
            if topic == "lane_info" and event["index"] % 4 == 0:
                samples.append(dict(run=path.name, topic=topic, scheduled_s=(event["scheduled"]-start)/NS,
                                    source_age_ms=source/1e6, monotonic_age_ms=actual/1e6,
                                    anchor_residual_ms=residual/1e6))
            pair_rows.append([topic, event["index"], payload])
        rows = workers.get(role, {}).get("rows", [])
        processing, callback, sync = [], [], []
        if topic == "lane_info":
            phases = {}
            for phase, stamp, tick in rows:
                if stamp in sent:
                    phases.setdefault(stamp, {})[phase] = tick
            processing = [(r["core_done"] - r["prepared"])/1e6 for r in phases.values() if "core_done" in r]
            callback = [(r["end"] - r["start"])/1e6 for r in phases.values() if "start" in r and "end" in r]
        elif topic == "obstacle_info":
            processing = [received[topic][s][-1]["core_ms"] for s in matched
                          if received[topic][s][-1].get("core_ms") is not None]
            callback = [value for stamp, value in rows if stamp in sent]
        else:
            processing = [core for stamp, _, core, _, _ in rows if stamp in sent]
            callback = [call for stamp, _, _, call, _ in rows if stamp in sent]
            sync = [delay for stamp, _, _, _, delay in rows if stamp in sent]
        common_tf = set(matched) & tf.keys() if topic == "odom" else set()
        timeline = sorted([(e["returned"], 1) for e in sent.values()] +
                          [(received[topic][s][3], -1) for s in matched])
        row = dict(run=path.name, topic=topic, seconds=duration, scheduled=scheduled.get(input_topic),
                   published=len(sent), result_published=len(sent.keys() & result.keys()) if role in workers else None,
                   received=len(matched), valid=valid, usable=usable,
                   invalid=len(matched)-valid if valid is not None else None, missing_after_publish=len(sent)-len(matched),
                   retention=retention(len(matched), len(sent)), receive_hz=len(matched)/duration,
                   valid_retention=retention(valid, len(sent)) if valid is not None else None,
                   valid_from_schedule=retention(valid, scheduled.get(input_topic)) if valid is not None else None,
                   max_unresolved=max(np.cumsum([change for _, change in timeline]), default=0),
                   tf_pairs=len(common_tf), tf_disagreement=sum(not np.allclose(
                       [received[topic][s][-1][key] for key in ("x", "y", "yaw")], tf[s], atol=1e-12)
                       for s in common_tf),
                   watchdog=sum(r[0] == topic and "stale" in r[-1].get("reason", "")
                                and start <= r[3] < end for r in incoming),
                   clock_residual_gt2ms=sum(abs(value) > 2_000_000 for value in drift))
        add_stats(row, stats("source_age_ms", ages), stats("mono_age_ms", mono_ages), stats("anchor_residual_ms", drift),
                   stats("from_input_publish_ms", deliveries),
                   stats("output_delivery_ms", (received[topic][k][3]-result[k][1] for k in matched if k in result)),
                   stats("output_publish_ms", (result[k][1]-result[k][0] for k in matched if k in result)),
                   stats("core_ms", processing, 1), stats("callback_ms", callback, 1), stats("sync_ms", sync, 1))
        report.append(row)
        windows.extend(dict(run=path.name, topic=topic, second=i, count=per_second[i])
                       for i in range(int(duration)))
    return report, samples, windows, clocks, pair_rows, events


def passes_nominal(path, minimum_s=60):
    meta, _ = trial_data(path)
    if not meta.get("complete") or steady_window(meta)[2] < minimum_s:
        return False
    rows = {row["topic"]: row for row in summarize(path)[0]}
    lane, obstacle, odom = (rows.get(topic, {}) for topic in SOURCE)
    values = (lane.get("retention", 0) or 0, lane.get("core_ms_p95", float("inf")),
              lane.get("source_age_ms_p95", float("inf")), obstacle.get("core_ms_p95", float("inf")),
              odom.get("core_ms_p95", float("inf")), odom.get("callback_ms_p95", float("inf")),
              odom.get("source_age_ms_p95", float("inf")), odom.get("valid_retention", 0) or 0,
              odom.get("receive_hz", 0))
    counts = [rows.get(topic, {}) for topic in KEYS]
    inputs_complete = all(row.get("scheduled_retention", 0) >= .99 and
                          window_complete(row["scheduled"]-row["unaccounted"], row["scheduled"], meta["exit_codes"])
                          for row in counts)
    timely_clock = meta["mode"] == "sim" or all(row.get("clock_residual_gt2ms", 0) == 0
                                               for row in (lane, obstacle, odom))
    return (timely_clock and inputs_complete
            and values[0] >= .95 and values[1] <= 33.3 and values[2] <= 33.3 and values[3] <= 10.
            and values[4] <= 2. and values[5] <= 5. and values[6] <= 30. and values[7] >= .99
            and values[8] >= 49.5)


def reset_control_healthy(path):
    meta, workers = trial_data(path)
    if not meta.get("complete"):
        return False
    rows = workers["monitor"]["rows"]
    start = meta["start"] + 3*NS
    end = start + NS
    valid_stamps = {stamp for stamp, status, *_ in workers["state"]["rows"] if status == "VALID"}
    valid = Counter(topic for topic, stamp, _, arrival, payload in rows if start <= arrival < end and
                    ((topic == "lane_info" and payload["valid"]) or
                     (topic == "obstacle_info" and "scan_time" in payload) or
                     (topic == "odom" and stamp in valid_stamps)))
    return valid["lane_info"] >= 29 and valid["obstacle_info"] >= 9 and valid["odom"] >= 49


def reset_events(path, meta, workers):
    if path.parent.name != "reset":
        return []
    rows = workers.get("monitor", {}).get("rows", [])
    start = meta["start"]
    action = meta["reset"]
    when = start + RESET_AT if action != "none" else start
    guard_end = when + GUARD_NS + (PAUSE_NS if action == "pause" else 0) if action != "none" else start
    sent = [e for r in ("feed_motion", "feed_optical") for e in workers.get(r, {}).get("trace", [])
            if e.get("event") == "publish"]
    old = {e["source"] for e in sent if e["returned"] < when}
    new = {e["source"] for e in sent if e["enter"] >= guard_end}
    summary = []

    def add(event, at=None, stamp=None, clock_step_ms=None):
        summary.append(dict(run=path.name, action=action, event=event,
                            elapsed_s=round((at-start)/NS, 6) if at is not None else None, stamp=stamp,
                            clock_step_ms=clock_step_ms))

    add("action", when)
    if action != "none":
        ticks = workers.get("clock", {}).get("trace", [])
        if action == "pause":
            for event, boundary in (("clock_pause", when), ("clock_resume", when+PAUSE_NS)):
                actual = next(((mono, stamp) for mono, stamp in ticks if mono >= boundary), (None, None))
                add(event, *actual)
        else:
            actual = next(((mono, stamp, ((stamp-last_stamp)-(mono-last_mono))/1e6)
                           for (last_mono,last_stamp),(mono,stamp) in zip(ticks,ticks[1:])
                           if abs((stamp-last_stamp)-(mono-last_mono)) > JUMP_NS//2),
                          (None, None, None))
            add("clock_jump", *actual)
    if sent:
        continued = [e for e in sent if e["enter"] >= guard_end]
        previous = [e for e in sent if e["returned"] < when]
        if previous:
            last = max(previous, key=lambda e: e["returned"])
            add("last_old_publish", last["returned"], last["source"])
        if continued:
            first = min(continued, key=lambda e: e["enter"])
            add("first_new_publish", first["enter"], first["source"])
    if (path / "reset-ack").exists():
        add("estimator_reset_ack", int((path / "reset-ack").read_text()))
    for role in ("feed_motion", "feed_optical"):
        for e in workers.get(role, {}).get("trace", []):
            if e.get("event") == "static_restored":
                add("static_tf_republished", e["mono"])
    valid_states = {s for s, state, *_ in workers.get("state", {}).get("rows", []) if state == "VALID"}
    criteria = {
        "history_cleared": lambda t,s,p: t == "diagnostics" and p.get("history_valid") is False,
        "calibration_restart": lambda t,s,p: t == "diagnostics" and p.get("bias_valid") is False,
        "first_invalid": lambda t,s,p: (t == "diagnostics" and p.get("status") != "VALID")
                       or (t == "obstacle_info" and p.get("reason") == "clock reset")
                       or (t == "lane_info" and not p.get("valid")),
        "first_valid_lane": lambda t,s,p: t == "lane_info" and s in new and p.get("valid"),
        "first_usable_obstacle": lambda t,s,p: t == "obstacle_info" and s in new and "scan_time" in p,
        "first_valid_odometry": lambda t,s,p: t == "odom" and s in new and s in valid_states,
        "old_epoch_motion": lambda t,s,p: t == "odom" and s in old,
        "old_epoch_lane": lambda t,s,p: t == "lane_info" and s in old and p.get("valid"),
        "old_epoch_obstacle": lambda t,s,p: t == "obstacle_info" and s in old and "scan_time" in p,
    }
    for label, predicate in criteria.items():
        lower = guard_end if label.startswith("old_epoch_") else when
        hit = next(((arrival, stamp) for topic, stamp, _, arrival, p in rows
                    if arrival >= lower and predicate(topic, stamp, p)), (None, None))
        add(label, *hit)
    return summary


def compare_runs(data):
    result = []
    for scenario in ("S01", "S02"):
        joint = data.get(f"{scenario}-W6", [])
        for role, topic in (("lane", "lane_info"), ("obstacle", "obstacle_info"), ("W2", "odom")):
            independent = data.get(f"{scenario}-{role}", [])
            if not joint or not independent:
                continue
            rate = RATES[KEYS[SOURCE[topic]]]
            a, b = ({str(source_ns(i, KEYS[SOURCE[topic]])): p for t,i,p in group if t == topic}
                    for group in (independent, joint))
            row = compare(a,b,topic)
            extra = {"obstacle_info": ("instantaneous_state",), "odom": ("operating_state", "twist_covariance")}
            common = a.keys() & b.keys()
            reviewed = [key for key in common if int(key) >= row["compare_start_s"]*NS]
            row.update(scenario=scenario, independent_only=len(a.keys()-b.keys()),
                       concurrent_only=len(b.keys()-a.keys()), expected_hz=rate,
                       additional_field_diffs=sum(not all(numeric_tree(a[key].get(field), b[key].get(field))
                                                          for field in extra.get(topic, ())) for key in reviewed))
            if topic == "odom":
                row["operating_state_diffs"] = sum(a[key]["operating_state"] != b[key]["operating_state"]
                                                   for key in reviewed)
                row["max_twist_covariance_delta"] = max(
                    (abs(x-y) for key in reviewed for x,y in zip(a[key]["twist_covariance"],
                                                               b[key]["twist_covariance"])), default=None)
            result.append(row)
    return result


def export(root, out, archives=()):
    measurements, resources, clocks, timings, windows, runs, reset, hosts = ([] for _ in range(8))
    equivalence = {}
    for path in sorted(root.glob("*/host.json")):
        clock_path = path.with_name("clocks.csv")
        if clock_path.is_file() and clock_path.stat().st_size:
            clocks.extend(host_clock(clock_path))
        report = read(path)
        hosts.append(dict(probe=path.parent.name, **{k: report[k] for k in
                          ("os", "kernel", "python", "affinity_cpus", "filesystem_free_bytes", "network_ok")},
                          memory=report["memory"], load=report["load"], blocked_before=len(report["blocked_before"]),
                          blocked_after=len(report["blocked_after"]), middleware=report["versions"].get("output"),
                          ros_distribution=report["environment"]["ROS_DISTRO"],
                          interfaces=" ".join(line.split()[0] for line in
                                              report["network"].get("interfaces",{}).get("output","").splitlines()),
                          default_ipv4_route=any(line.startswith("default ") for line in
                                                 report["network"].get("routes",{}).get("output","").splitlines())))
    for marker in sorted(root.rglob("run.json")):
        path = marker.parent
        meta, workers = trial_data(path)
        name = str(path.relative_to(root))
        reports, sam, win, measurements_clock, pairs, events = summarize(path)
        for aggregate, values in ((measurements, reports), (timings, sam), (windows, win), (clocks, measurements_clock)):
            aggregate.extend(row | dict(run=name) for row in values)
        warnings = sum("ddsi_udp_conn_write" in line or "[WARN]" in line or "[ERROR]" in line
                       for log in path.glob("*.log") for line in log.read_text(errors="replace").splitlines())
        graph = workers.get("monitor", {}).get("graph", {}).get("topics", {})
        ready_at = workers.get("monitor", {}).get("graph_ready")
        monitor_marker = path/"monitor.started"
        monitor_start = monitor_marker.read_text().strip() if monitor_marker.is_file() else ""
        clock_trace = workers.get("clock", {}).get("trace", [])
        clock_points = [(mono, stamp) for mono,stamp in clock_trace
                        if meta.get("start",0) <= mono < meta.get("start",0)+meta.get("length",0)*NS]
        actual_s = (clock_points[-1][0]-clock_points[0][0])/NS if len(clock_points)>1 else None
        simulated_s = (clock_points[-1][1]-clock_points[0][1])/NS if len(clock_points)>1 else None
        diagnostics = [row[-1] for row in workers.get("monitor", {}).get("rows", []) if row[0] == "diagnostics"]
        statuses = Counter(row.get("status") for row in diagnostics)
        runs.append(dict(run=name, **{key: meta.get(key) for key in
                                     ("complete","problem","profile","scenario","mode","scheduler","transport","length","split_observer",
                                      "exit_codes","blocked_after","viewer_exit")},
                         warnings=warnings, clock_observed_publishers=graph.get("/b5_demo/clock",[None])[0],
                         graph_ready_before_replay_ms=(meta["start"]-ready_at)/1e6 if ready_at else None,
                         graph_ready_from_monitor_start_ms=(ready_at-int(monitor_start))/1e6
                         if ready_at and monitor_start else None,
                         estimator_valid_heartbeats=statuses["VALID"] if diagnostics else None,
                         estimator_degraded_heartbeats=statuses["DEGRADED"] if diagnostics else None,
                         estimator_continuity_loss_heartbeats=sum("continuity lost" in p.get("reason", "")
                                                                  for p in diagnostics) if diagnostics else None,
                         clock_actual_elapsed_s=actual_s, clock_sim_elapsed_s=simulated_s,
                         clock_real_time_factor=simulated_s/actual_s if actual_s else None,
                         **stats("clock_tick_ms", np.diff([point[0] for point in clock_points])),
                         graph_inputs=sum(bool(graph.get("/b5_demo/"+topic, [0])[0]) for topic in KEYS)))
        for role, worker in workers.items():
            wall = worker.get("wall_s")
            resources.append(dict(run=name, role=role, cpu_s=worker["cpu_s"], rss_kib=worker["rss_kib"],
                                  wall_s=wall, cpu_pct_one_core=100*worker["cpu_s"]/wall if wall else None))
        reset.extend(reset_events(path, meta, workers))
        if path.parent.name == "equivalence":
            equivalence[path.name] = pairs
    for name, rows in (("runs", runs), ("measurements",measurements), ("resources",resources), ("clocks",clocks),
                       ("timing_samples",timings), ("output_windows",windows), ("reset",reset),
                       ("equivalence",compare_runs(equivalence)), ("host",hosts)):
        write(out / (name + ".csv"), rows)
    write(out/"b5_archive_reanalysis.csv", (row for label, directory in archives for row in audit_archive(directory, label)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--archive", nargs=2, metavar=("LABEL", "PATH"), action="append", default=[])
    args = parser.parse_args()
    export(args.raw, args.output, [(label, Path(path)) for label, path in args.archive])
