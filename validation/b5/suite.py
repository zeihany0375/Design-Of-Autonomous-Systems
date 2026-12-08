"""Execute matched ROS trials and consolidate regression evidence."""
import argparse
import csv
import json
from pathlib import Path

from run_validation import OUTPUTS, ROLES, trial, write


def numeric_tree(a,b,atol=1e-9):
    if isinstance(a,bool) or isinstance(b,bool):
        return a is b
    if isinstance(a,(float,int)) and isinstance(b,(float,int)):
        return abs(a-b)<=atol
    if isinstance(a,list) and isinstance(b,list):
        return len(a)==len(b) and all(numeric_tree(x,y,atol) for x,y in zip(a,b))
    if isinstance(a,dict) and isinstance(b,dict):
        return a.keys()==b.keys() and all(numeric_tree(a[k],b[k],atol) for k in a)
    return a==b


def compare(a,b,topic):
    keys={
        "lane_info":("valid","lookahead_m","lanes"),
        "obstacle_info":("corridor_state","distance_valid","nearest_clearance_m",
                         "uncertain_clearance_valid","nearest_uncertain_clearance_m","coverage"),
        "odom":("x","y","yaw","v","w","covariance"),
    }[topic]
    overlap=a.keys()&b.keys()
    report=dict(topic=topic,independent=len(a),concurrent=len(b),matched=len(overlap),
                compare_start_s=2.5 if topic=="odom" else 0.,
                matched_compared=0,equivalent=0,differing=0,peak_numeric_delta=0.)
    for epoch in overlap:
        if topic=="odom" and int(epoch)<2_500_000_000:
            continue
        x,y=a[epoch],b[epoch]
        equal=all(numeric_tree(x.get(k),y.get(k),1e-6 if topic=="odom" and k!="covariance" else 1e-9)
                  for k in keys)
        report["matched_compared"]+=1
        report["equivalent" if equal else "differing"]+=1
        if topic=="odom":
            report["peak_numeric_delta"]=max(report["peak_numeric_delta"],
                *(abs(x[k]-y[k]) for k in ("x","y","yaw","v","w")))
    return report


def expiry(out, include_details=False):
    data=json.loads((out/"monitor.json").read_text())["rows"]
    meta=json.loads((out/"metadata.json").read_text())
    epoch=meta["epoch"]
    rows=[]
    intervals=(("camera","lane_info",3.5,4.2),("scan","obstacle_info",5.,5.7),
               ("imu","diagnostics",6.5,7.2),("wheel","diagnostics",8.,8.65),
               ("camera_tf","lane_info",11.4,12.1))
    if include_details:
        intervals += (("combined","lane_info",10.,10.7),("combined","obstacle_info",10.,10.7))
    for sensor,topic,start,end in intervals:
        for phase,lo,hi in (("before",start-.32,start),("interruption",start,end),("recovery",end,end+.5)):
            a=[r for r in data if r[0]==topic and lo<=(r[2]-epoch)/1e9<hi]
            groups = {}
            for _,source,arrival,_,payload in a:
                state = (str(payload["corridor_state"]) if topic == "obstacle_info" else
                         payload["status"] if topic == "diagnostics" else
                         "VALID" if payload["valid"] else "INVALID")
                reason = payload.get("reason","") if include_details else ""
                groups.setdefault((state,reason),[]).append((source,arrival))
            for (state,reason),events in sorted(groups.items()):
                row = dict(sensor=sensor,phase=phase,output=topic,state=state,count=len(events))
                if include_details:
                    source,arrival = events[0]
                    row.update(reason=reason,first_arrival_s=(arrival-epoch)/1e9,
                               first_source_age_ms=(arrival-source)/1e6)
                rows.append(row)
            if not a:
                rows.append(dict(sensor=sensor,phase=phase,output=topic,state="NO_MESSAGE",count=0))
    return rows


def run(root,measurement_root,interactive,scenarios_only=False):
    root.mkdir(parents=True,exist_ok=True)
    def existing(path,*args,**kwargs):
        report=path/"pairs.json"
        if report.exists() and (path/"metadata.json").exists():
            return None,json.loads(report.read_text()),None
        return trial(path,*args,**kwargs)
    _,joint,_=existing(root/"joint","S01",6.)
    equivalence=[]
    for role,topic in zip(ROLES,OUTPUTS):
        _,only,_=existing(root/role,"S01",6.,roles=(role,))
        equivalence.append(compare(only[topic],joint[topic],topic))
    write(root/"equivalence.csv",equivalence)
    for scenario,length in (("S02",26.),("S03",8.),("S04",28.),("S05",10.),("S06",14.)):
        path=root/scenario
        existing(path,scenario,length,debug=scenario=="S04",truth=scenario=="S04",
              known_free=scenario=="S05",rviz=interactive and scenario=="S04")
    write(root/"interruptions.csv",expiry(root/"S06"))
    if scenarios_only:
        return
    for phase in ("off1","on","off2"):
        if phase=="on" and (measurement_root/"on_retry"/"metadata.json").exists():
            continue
        existing(measurement_root/phase,"S07",65.,debug=phase=="on",truth=phase=="on")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("bench",type=Path)
    p.add_argument("--rviz",action="store_true")
    p.add_argument("--scenarios-only",action="store_true",help="run S01–S06 without the sustained bench")
    args=p.parse_args()
    run(args.output,args.bench,args.rviz,args.scenarios_only)
