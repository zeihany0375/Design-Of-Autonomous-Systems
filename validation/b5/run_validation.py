"""Launch isolated B5 processes and export compact synchronized results."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

import numpy as np

from world import SCENARIOS, World

HERE=Path(__file__).parent
ROLES=("lane","obstacle","state")
INPUTS=("camera/image_raw","camera/camera_info","scan","joint_states","imu/data")
OUTPUTS=("lane_info","obstacle_info","odom")
MATCH={"lane_info":"camera/image_raw","obstacle_info":"scan","odom":"joint_states"}


def write(path,rows):
    with path.open("w",newline="") as f:
        writer=csv.DictWriter(f,list(dict.fromkeys(k for r in rows for k in r)),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def percent(samples):
    return dict(mean=float(np.mean(samples)),median=float(np.median(samples)),
                p95=float(np.percentile(samples,95)),maximum=float(np.max(samples))) if len(samples) else {}


def shut_down(processes):
    live = [proc for proc in processes if proc.poll() is None]
    for proc in live:
        proc.send_signal(signal.SIGINT)
    deadline = time.monotonic() + 5
    for proc in live:
        try:
            proc.wait(timeout=max(0, deadline - time.monotonic()))
        except subprocess.TimeoutExpired:
            proc.kill()
    deadline = time.monotonic() + 2
    for proc in live:
        proc.wait(timeout=max(0, deadline - time.monotonic()))


def process_resources(pid):
    proc = Path("/proc") / str(pid)
    try:
        times = (proc/"stat").read_text().rsplit(")", 1)[1].split()
        rss = next(line.split()[1] for line in (proc/"status").read_text().splitlines()
                   if line.startswith("VmHWM:"))
    except (OSError, StopIteration):
        return {}
    return dict(cpu_s=(int(times[11])+int(times[12]))/os.sysconf("SC_CLK_TCK"),
                peak_rss_kib=int(rss))


def trial(out,scenario,seconds,debug=False,roles=ROLES,seed=443,truth=False,known_free=False,rviz=False,
          clock_reset=False,stress=False,instantaneous_scan=False):
    warmup = 4 if scenario == "S07" else 0
    if not np.isfinite(seconds) or seconds <= warmup:
        raise ValueError("Duration must be finite and extend beyond warm-up.")
    out.mkdir(parents=True,exist_ok=True)
    if any(out.iterdir()):
        raise FileExistsError(f"Use an empty trial directory to preserve evidence: {out}")
    count=7_000_000_000
    mono,ros=time.monotonic_ns()+count,time.time_ns()+count
    deadline=time.monotonic()+seconds+20
    processes=[]
    viewer=None
    try:
        for role in (*roles,"monitor","feed_motion","feed_optical"):
            path=out/(role+".json")
            args=[sys.executable,"-B",str(HERE/"runtime.py"),role,str(path),
                  "--scenario",scenario,"--length",str(seconds),"--mono",str(mono),
                  "--ros",str(ros),"--seed",str(seed)]
            if debug:
                args.append("--debug")
            if truth:
                args.append("--truth")
            if known_free:
                args.append("--known-free")
            if clock_reset:
                args.append("--clock-reset")
            if stress:
                args.append("--stress")
            if instantaneous_scan:
                args.append("--instantaneous-scan")
            with (out/(role+".log")).open("w") as log:
                processes.append(subprocess.Popen(args,stdout=log,stderr=log))
        if rviz:
            executable=shutil.which("rviz2")
            if not executable:
                raise RuntimeError("RViz executable unavailable")
            viewer_env=os.environ.copy()
            for key in ("QT_QPA_PLATFORM_PLUGIN_PATH","QT_QPA_FONTDIR"):
                viewer_env.pop(key,None)
            with (out/"rviz.log").open("w") as log:
                viewer=subprocess.Popen([executable,"-d",str(HERE/"rviz/perception_demo.rviz")],
                                        stdout=log,stderr=log,env=viewer_env)
        while any(proc.poll() is None for proc in processes):
            if any(proc.returncode not in (None, 0) for proc in processes):
                break
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Trial exceeded its deadline. See logs in {out}")
            time.sleep(.1)
        if any(proc.returncode != 0 for proc in processes):
            raise RuntimeError(f"Worker failed. See logs in {out}")
    finally:
        rviz_exit = viewer.poll() if viewer is not None else None
        viewer_resources = process_resources(viewer.pid) if viewer is not None and rviz_exit is None else {}
        shut_down(processes + ([viewer] if viewer is not None else []))
        if viewer is not None:
            (out/"rviz_status.json").write_text(json.dumps(dict(active_until_shutdown=rviz_exit is None,
                                                                 exit_before_shutdown=rviz_exit,
                                                                 shutdown_exit=viewer.returncode,
                                                                 resources=viewer_resources)))
    if clock_reset:
        return summarize_reset(out, mono)
    return analyze(out,scenario,seconds,debug,ros,mono,roles)


def summarize_reset(out, mono):
    monitor = json.loads((out/"monitor.json").read_text())
    rows = []
    for topic,stamp,now,arrival,value in monitor["rows"]:
        if topic not in (*OUTPUTS, "diagnostics"):
            continue
        seconds = (arrival-mono)/1e9
        if 0 <= seconds:
            rows.append(dict(topic=topic,elapsed_s=seconds,source_ns=stamp,ros_now_ns=now,
                             state=value.get("status", value.get("corridor_state", value.get("valid"))),
                             reason=value.get("reason"),history_valid=value.get("history_valid")))
    write(out/"clock_reset.csv", rows)
    return [], {}, monitor["graph"]


def analyze(out,scenario,seconds,debug,epoch,mono,roles):
    def read(role):
        return json.loads((out/(role+".json")).read_text())
    monitor=read("monitor")
    all_rows=monitor["rows"]
    feed=dict(rows=read("feed_motion")["rows"]+read("feed_optical")["rows"])
    published={topic:{stamp:sent for name,stamp,sent in feed["rows"] if topic==name} for topic in INPUTS}
    start=epoch+(4_000_000_000 if scenario=="S07" else 0)
    end=epoch+int(seconds*1e9)
    duration=(end-start)/1e9
    rows={x:{} for x in (*INPUTS,*OUTPUTS,"tf")}
    for name,stamp,rx,arrival,payload in all_rows:
        if name in rows and start<=stamp<end:
            rows[name].setdefault(stamp,(rx,arrival,payload))
    status=({stamp:values[0] for stamp,*values in read("state")["rows"]} if "state" in roles else {})
    lane_events={}
    if "lane" in roles:
        for phase,stamp,when in read("lane")["rows"]:
            lane_events.setdefault(stamp,{})[phase]=when
    counts=[]
    windows=[]
    pairs={}
    distributions={}
    for name in (*INPUTS,*OUTPUTS):
        received=rows[name]
        src=published.get(MATCH.get(name,name),{})
        eligible={k:v for k,v in src.items() if start<=k<end}
        matches={k:r for k,r in received.items() if k in eligible}
        p=dict(scenario=scenario,debug=debug,stream=name,measured_s=duration,received=len(received),
               received_hz=len(received)/duration,published=len(eligible) if src else None,
               published_hz=len(eligible)/duration if src else None,retention=len(matches)/len(eligible) if eligible else None)
        if name in OUTPUTS:
            delays=[(v[0]-k)/1e6 for k,v in matches.items()]
            p.update({"source_ms_"+k:v for k,v in percent(delays).items()})
            p.update({"publish_ms_"+k:v for k,v in percent(
                [(v[1]-eligible[k])/1e6 for k,v in matches.items()]).items()})
            clock_drift=[abs((v[0]-v[1])-(epoch-mono)) for v in matches.values()]
            p["clock_divergences_gt2ms"]=sum(x>2e6 for x in clock_drift)
            p["max_observed_backlog"]=max(np.cumsum([v for _,v in sorted(
                [(t,1) for t in eligible.values()]+[(v[1],-1) for v in matches.values()])]),default=0)
            for second in range(int(duration)):
                bounds=(start+second*10**9,start+(second+1)*10**9)
                windows.append(dict(stream=name,second=second,unique=sum(bounds[0]<=t<bounds[1] for t in matches)))
            distributions[name]=delays[::max(1,len(delays)//200)]
        if name=="lane_info":
            p["valid"]=sum(r[2]["valid"] for r in received.values())
            p["invalid"]=len(received)-p["valid"]
            p["node_image_received"]=sum("image" in e for t,e in lane_events.items() if start<=t<end)
            p["node_info_received"]=sum("info" in e for t,e in lane_events.items() if start<=t<end)
            valid_events=[e for k,e in lane_events.items() if start<=k<end]
            samples=[("core",[(e["core_done"]-e["prepared"])/1e6 for e in valid_events if "core_done" in e]),
                     ("callback",[(e["end"]-e["start"])/1e6 for e in valid_events if "end" in e])]
        elif name=="obstacle_info":
            p["valid"]=sum(r[2]["corridor_state"]!=0 for r in received.values())
            p["invalid"]=len(received)-p["valid"]
            traces=dict(read("obstacle")["rows"]) if "obstacle" in roles else {}
            samples=[("core",[r[2]["core_ms"] for r in received.values() if r[2].get("core_ms") is not None]),
                     ("callback",[traces[k] for k in matches if k in traces])]
        elif name=="odom":
            p["valid"]=sum(status.get(k)=="VALID" for k in received)
            p["invalid"]=len(received)-p["valid"]
            p["valid_retention"]=p["valid"]/len(eligible) if eligible else None
            if "state" in roles:
                state=[v for k,*v in read("state")["rows"] if start<=k<end]
                samples=[(label,[v[i] for v in state]) for i,label in ((1,"core"),(2,"callback"),(3,"sync"))]
            else:
                samples=[]
            common=received.keys()&rows["tf"].keys()
            p["tf_pairs"]=len(common)
            p["tf_mismatch"]=sum(not np.allclose([received[k][2][a] for a in ("x","y","yaw")],
                                                 rows["tf"][k][2],atol=1e-12) for k in common)
        else:
            samples=[]
        for label,measurements in samples:
            p.update({label+"_ms_"+k:v for k,v in percent(measurements).items()})
            distributions[name+"_"+label]=measurements[::max(1,len(measurements)//200)]
        counts.append(p)
        if name in OUTPUTS:
            pairs[name]={str(k-epoch):v[2] for k,v in received.items()}
    resources={r:{k:read(r)[k] for k in ("cpu_s","peak_rss_kib")} for r in (*roles,"feed_motion","feed_optical","monitor")}
    meta=dict(scenario=scenario,debug=debug,roles=roles,epoch=epoch,seconds=seconds,
              resources=resources,graph=monitor["graph"],static_frames=[r[-1] for r in all_rows if r[0]=="tf_static"])
    write(out/"summary.csv",counts)
    write(out/"windows.csv",windows)
    (out/"pairs.json").write_text(json.dumps(pairs))
    (out/"distributions.json").write_text(json.dumps(distributions))
    (out/"metadata.json").write_text(json.dumps(meta,indent=2)+"\n")
    return counts,pairs,meta


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--scenario",choices=SCENARIOS,default="S07")
    parser.add_argument("--seconds",type=float)
    parser.add_argument("--debug",action="store_true")
    parser.add_argument("--truth",action="store_true")
    parser.add_argument("--rviz",action="store_true")
    parser.add_argument("--known-free",action="store_true",help="S05 fixture only")
    parser.add_argument("--clock-reset",action="store_true",
                        help="isolate a backward ROS clock jump in stationary S01")
    parser.add_argument("--stress",action="store_true",help="S06 measurement disturbances in place of gaps")
    parser.add_argument("--instantaneous-scan",action="store_true",help="sample LiDAR rays at one acquisition time")
    parser.add_argument("--role",choices=ROLES)
    parser.add_argument("--seed",type=int,default=443)
    args=parser.parse_args()
    for name,value in dict(RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",ROS_DOMAIN_ID="91",
                           ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET").items():
        if os.environ.get(name)!=value:
            raise SystemExit(f"Set {name}={value} for the isolated benchmark.")
    seconds=args.seconds if args.seconds is not None else (
        12. if args.clock_reset else 20. if args.stress else SCENARIOS[args.scenario])
    if args.known_free and args.scenario!="S05":
        parser.error("--known-free applies only to the S05 fixture")
    if args.clock_reset and (args.scenario != "S01" or seconds < 10 or args.rviz or args.role):
        parser.error("--clock-reset requires concurrent S01 for at least 10 seconds, without RViz")
    if args.stress and (args.scenario != "S06" or seconds < 18):
        parser.error("--stress requires S06 for at least 18 seconds")
    counts,_,_=trial(args.output,args.scenario,seconds,args.debug or args.rviz,(args.role,) if args.role else ROLES,
                     args.seed,args.truth,args.known_free,args.rviz,args.clock_reset,args.stress,
                     args.instantaneous_scan)
    for row in counts:
        if row["stream"] in OUTPUTS:
            print(row,flush=True)
    if args.rviz:
        completion = json.loads((args.output/"rviz_status.json").read_text())
        if not completion["active_until_shutdown"] or completion["shutdown_exit"] != 0:
            raise SystemExit(f"RViz did not shut down cleanly. See {args.output/'rviz_status.json'}")


if __name__=="__main__":
    main()
