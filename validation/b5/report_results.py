"""Export lightweight evidence from temporary B5 worker records."""
import argparse
import csv
import json
from pathlib import Path
from shutil import copy2

import numpy as np

from run_validation import INPUTS, OUTPUTS, write
from suite import compare, expiry
from world import World


def aggregate(out,bench,suite,recovery=None):
    out.mkdir(parents=True,exist_ok=True)
    debug_run = "on_retry" if (bench/"on_retry"/"metadata.json").exists() else "on"
    runs=[(name,bench/name) for name in ("off1",debug_run,"off2","rviz") if (bench/name/"metadata.json").exists()]
    conditions=[(n,suite/n) for n in ("joint","S02","S03","S04","S05","S06")]
    if recovery is not None:
        conditions += [(name,recovery/name) for name in ("stress","s05-instant","s04-rviz")
                       if (recovery/name/"metadata.json").is_file()]
    all_runs=runs+conditions
    measurements,resources,activity,validity,windows=[],[],[],[],[]
    for title,path in all_runs:
        meta=json.loads((path/"metadata.json").read_text())
        with (path/"summary.csv").open() as stream:
            measurements.extend(dict(trial=title,**r) for r in csv.DictReader(stream))
        with (path/"windows.csv").open() as stream:
            windows.extend(dict(trial=title,**r) for r in csv.DictReader(stream))
        for process,values in meta["resources"].items():
            resources.append(dict(trial=title,process=process,**values))
        status_path = path/"rviz_status.json"
        if status_path.is_file():
            viewer = json.loads(status_path.read_text()).get("resources",{})
            if viewer:
                resources.append(dict(trial=title,process="rviz",**viewer))
        for topic,counts in meta["graph"]["topics"].items():
            if title in ("off1",debug_run,"rviz"):
                activity.append(dict(trial=title,topic=topic,publishers=counts[0],subscribers=counts[1]))
        if title in ("S02","S03","S04","S05","S06"):
            data=json.loads((path/"pairs.json").read_text())
            o=data["odom"]
            lane=data["lane_info"]
            obs=data["obstacle_info"]
            elapsed=float(next(reversed(o)))/1e9 if o else 0.
            truth=World(meta["scenario"],meta["seconds"]).at([elapsed])[0]
            lane_candidates = [candidate for payload in lane.values() for candidate in payload["lanes"]]
            validity.append(dict(scenario=title,lane_valid=sum(x["valid"] for x in lane.values()),
                                 lane_invalid=sum(not x["valid"] for x in lane.values()),
                                 two_lanes=sum(len(x["lanes"])>1 for x in lane.values()),
                                 blocked=sum(x["corridor_state"]==2 for x in obs.values()),
                                 clear=sum(x["corridor_state"]==1 for x in obs.values()),
                                 unknown=sum(x["corridor_state"]==0 for x in obs.values()),
                                 uncertain=sum(x.get("uncertain_clearance_valid",False) for x in obs.values()),
                                 odom_count=len(o),last_odom_s=elapsed,
                                 last_x=list(o.values())[-1]["x"] if o else None,reference_x=truth[0],
                                 median_lane_center_m=np.median([x["center_y_m"] for x in lane_candidates])
                                 if lane_candidates else None,
                                 median_lane_heading_rad=np.median([x["heading_error_rad"] for x in lane_candidates])
                                 if lane_candidates else None))
    for name,rows in (("measurements",measurements),("resources",resources),("topic_graph",activity),
                      ("output_windows",windows),
                      ("scenario_results",validity)):
        write(out/(name+".csv"),rows)
    for n in ("equivalence","interruptions"):
        copy2(suite/(n+".csv"),out/(n+".csv"))
    write(out/"interruption_events.csv", expiry(suite/"S06", include_details=True))
    sensor_timing=[]
    for label,path in runs:
        for worker in ("feed_motion","feed_optical"):
            events=json.loads((path/(worker+".json")).read_text())["rows"]
            meta=json.loads((path/"metadata.json").read_text())
            for topic in INPUTS:
                stamps=[r[2] for r in events if r[0]==topic and r[1]-meta["epoch"]>=4e9]
                if len(stamps)<2:
                    continue
                spacing=np.diff(stamps)/1e6
                sensor_timing.append(dict(trial=label,topic=topic,source_count=len(stamps),
                                          elapsed_hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),
                                          median_spacing_ms=np.median(spacing),p95_spacing_ms=np.percentile(spacing,95),
                                          max_spacing_ms=max(spacing)))
    write(out/"publication_spacing.csv",sensor_timing)
    on=json.loads((bench/debug_run/"pairs.json").read_text())
    off=json.loads((bench/"off1"/"pairs.json").read_text())
    write(out/"debug_equivalence.csv",[compare(off[k],on[k],k) for k in OUTPUTS])
    if (bench/"rviz"/"metadata.json").exists():
        rviz = json.loads((bench/"rviz"/"pairs.json").read_text())
        write(out/"rviz_equivalence.csv", [compare(on[k], rviz[k], k) for k in OUTPUTS])
    for label,path in runs:
        if (path/"rviz_status.json").exists():
            copy2(path/"rviz_status.json",out/"rviz_status.json")
    if recovery is not None and (recovery/"clock-reset"/"clock_reset.csv").is_file():
        copy2(recovery/"clock-reset"/"clock_reset.csv",out/"clock_reset.csv")
    for title,path in conditions:
        if title == "s05-instant":
            write(out/"instantaneous_obstacle.csv", obstacle_timeline(path))
        if title == "stress":
            write(out/"stress_intervals.csv", list(stress_intervals(path)))
        if title == "s04-rviz" and (path/"rviz_status.json").is_file():
            copy2(path/"rviz_status.json",out/"s04_rviz_status.json")
    # Plot inputs are exported separately and decimated to keep the archive small.
    for case in ("S04","S06"):
        data=json.loads((suite/case/"pairs.json").read_text())
        examples=[]
        meta=json.loads((suite/case/"metadata.json").read_text())
        diagnostic=json.loads((suite/case/"monitor.json").read_text())["rows"]
        data["diagnostics"]={str(r[1]-meta["epoch"]):r[4] for r in diagnostic
                             if r[0]=="diagnostics" and r[1]>=meta["epoch"]}
        for topic in ("lane_info","obstacle_info","odom","diagnostics"):
            for i,(stamp,payload) in enumerate(data[topic].items()):
                if i%4:
                    continue
                examples.append(dict(topic=topic,source_s=int(stamp)/1e9,
                                     status=payload.get("status"),lane_count=len(payload.get("lanes",[])) if topic=="lane_info" else None,
                                     corridor=payload.get("corridor_state"),x=payload.get("x"),y=payload.get("y"),
                                     yaw=payload.get("yaw"),velocity=payload.get("v")))
        write(out/(case.lower()+"_sampled.csv"),examples)


def obstacle_timeline(path):
    rows=json.loads((path/"pairs.json").read_text())["obstacle_info"]
    return [dict(source_s=int(stamp)/1e9, state=payload["corridor_state"],
                 observed=payload["instantaneous_state"], reason=payload["reason"],
                 uncertain_clearance_m=payload["nearest_uncertain_clearance_m"],
                 clearance_m=payload["nearest_clearance_m"]) for stamp,payload in rows.items()]


def stress_intervals(path):
    rows=json.loads((path/"pairs.json").read_text())
    cases = (("dim",3.5,4.2),("occlusion",5.,5.7),("missing_boundary",6.5,7.2),
             ("no_camera_info",8.,8.65),("unmatched_camera_info",9.,9.65),
             ("gyro_bias",10.,11.),("differential_slip",12.,13.),("common_slip",14.,15.),
             ("wheel_jump",17.,17.25),("after_wheel_jump",18.,19.))
    meta=json.loads((path/"metadata.json").read_text())
    world=World(meta["scenario"],meta["seconds"])
    for fault,start,end in cases:
        lane = [p for s,p in rows["lane_info"].items() if start <= int(s)/1e9 < end]
        odom = [(int(s)/1e9,p) for s,p in rows["odom"].items() if start <= int(s)/1e9 < end]
        elapsed,last = odom[-1] if odom else (None,{})
        truth = world.at([elapsed])[0] if elapsed is not None else None
        yield dict(fault=fault,start_s=start,end_s=end,lane_output=len(lane),
                   lane_valid=sum(p["valid"] for p in lane),odom_output=len(odom),
                   last_x_error_m=last["x"]-truth[0] if truth is not None else None,
                   last_yaw_error_rad=last["yaw"]-truth[2] if truth is not None else None)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("results",type=Path)
    p.add_argument("bench",type=Path)
    p.add_argument("suite",type=Path)
    p.add_argument("--recovery",type=Path)
    args=p.parse_args()
    aggregate(args.results,args.bench,args.suite,args.recovery)
