"""Reproducible offline moving-scan experiments using B3 evidence and M2."""
import argparse
import csv
from collections import Counter
from dataclasses import replace
from itertools import product
import json
from pathlib import Path
import platform
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.obstacle import Config, Confirmation, Evidence, Result, State, inspect, inside
from mct443s_navigation.fixtures.obstacle_cases import BASIC, ORIGIN, Shape, sample
from validation.b3.run import input_scan, metrics as archived_metrics, transform
from study import GEOMETRY, pair, replay
from faults import Fault, fixture
from deskew import timestamps, evaluate_geometry, causal_query
from scan_fixtures import constant, scan_record, sensors, reference_truth, place

IDENTITY = np.eye(3)
PRIMARY = Config(no_return="inf")
DEFAULT = Config()
REFS = {"start":0.,"mid":.5,"end":1.}
WAITS = (0.,.01,.02,.03,.05)
ROOT = Path(__file__).parent


def write(out,name,rows):
    with (out/f"{name}.csv").open("w",newline="") as stream:
        writer = csv.DictWriter(stream,list(dict.fromkeys(k for r in rows for k in r)),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def stable(evidence,cfg):
    detector = Confirmation(cfg)
    return [detector.update(evidence,1.+i/10,1.+i/10) for i in range(5)][-1]


def measure(evidence, physical, hits, cfg, result=None):
    result = stable(evidence,cfg) if result is None else result
    ids = np.asarray(evidence.hit_indices,dtype=int)
    pts = evidence.points
    err = pts[:,:2]-hits[ids] if len(ids) else np.empty((0,2))
    norms = np.linalg.norm(err,axis=1)
    if len(norms) and not np.isfinite(norms).all():
        finite = np.isfinite(norms)
        err,norms = err[finite],norms[finite]
    valid = np.isfinite(hits).all(axis=1)
    eligible = (inside(hits,cfg.corridor)|inside(hits,cfg.footprint))&valid
    sampled = max(0.,hits[eligible,0].min()-cfg.front) if eligible.any() else None
    dist = result.clearance if result.distance_valid else None
    return dict(truth="BLOCKED" if physical is not None else "CLEAR",output=result.state.name,
                reason=evidence.reason,coverage=min(evidence.coverage,default=None),
                coverage_bands=" ".join(f"{x:.6f}" for x in evidence.coverage),unknown_gap=evidence.unknown_gap_rad,
                observable=int(eligible.sum()),returns=len(ids),clusters=len(evidence.clusters),
                physical_m=physical,sampled_m=sampled,confirmed_m=dist,
                uncertain_m=result.uncertain_clearance if result.uncertain_distance_valid else None,
                physical_error_mm=1000*abs(dist-physical) if dist is not None and physical is not None else None,
                sampled_error_mm=1000*abs(dist-sampled) if dist is not None and sampled is not None else None,
                surface_rmse_mm=1000*np.sqrt(np.mean(norms**2)) if len(norms) else None,
                surface_median_mm=1000*np.median(norms) if len(norms) else None,
                surface_p95_mm=1000*np.percentile(norms,95) if len(norms) else None,
                surface_max_mm=1000*max(norms) if len(norms) else None,
                x_rmse_mm=1000*np.sqrt(np.mean(err[:,0]**2)) if len(norms) else None,
                y_rmse_mm=1000*np.sqrt(np.mean(err[:,1]**2)) if len(norms) else None)


def archive(out):
    base = Path(__file__).resolve().parents[2]/"b3/results/motion.csv"
    with base.open() as stream:
        previous = list(csv.DictReader(stream))
    rates=[(v,0.) for v in (0,.25,.5,.65,1.)]+[(0.,w) for w in (-1.,-.5,-.25,.25,.5,1.)]+[
        (.65,-.5),(.65,.5),(1.,1.)]
    assert len(previous)==42
    rows = []
    for index,((name,(v,w)),old) in enumerate(zip(product(("ahead","intrusion","oblique"),rates),previous)):
        shapes = BASIC[name]
        raw = sample(shapes,speed=v,yaw_rate=w)
        result = archived_metrics(name,shapes,raw)
        assert all(("" if value is None else str(value))==old[k] for k,value in result.items())
        scan = input_scan(raw)
        times = timestamps(scan,4.)
        historic_truth = constant(v,w,offset=0.)
        modeled_truth = constant(v,w)
        timeline,_ = replay(sensors(modeled_truth,5100+index))
        actual = historic_truth(times-1)[0][:,:3]
        exact = pair(actual[0],actual)
        raw_ev = inspect(scan,IDENTITY,ORIGIN,PRIMARY)
        oracle = evaluate_geometry(scan,exact,IDENTITY,ORIGIN,PRIMARY)
        est,_,why,_,_ = causal_query(timeline,times,times[0],times[-1]+.002,.05)
        if est is not None:
            # Historical ray casting integrates about the named scan body
            # origin. Express M2 motion at its axle to match that convention.
            est[:,:2] += GEOMETRY.offset*np.column_stack((1-np.cos(est[:,2]),-np.sin(est[:,2])))
        physical,hits = reference_truth(shapes,raw[3],np.zeros(3))
        for method,e in (("S1",raw_ev),("S2",oracle),
                         ("S3",evaluate_geometry(scan,est,IDENTITY,ORIGIN,PRIMARY) if est is not None else None)):
            rows.append(dict(case=name,index=index,speed_mps=v,yaw_radps=w,method=method,
                             reference_body="archive_axle_convention",original_output=result["final"],support=e is not None,
                             **measure(e,physical,hits,PRIMARY)) if e is not None else
                        dict(case=name,index=index,method=method,support=False,reason=why))
    write(out,"archived",rows)


def scene_cases():
    for i,(v,w) in enumerate(((0.,0.),(.1,0.),(.25,.25),(.50,-.50),(.65,1.),(1.,-1.),(0.,-.25),(0.,.5))):
        truth = constant(v,w)
        data = sensors(truth,5200+i,bias=.018 if i%2 else -.018)
        yield f"constant_{i}", "development" if i in (0,2) else "held",truth,data,v,w
    for i,name in enumerate(("two_changes","smooth_s","smooth_pair","smooth_stop","figure8")):
        data,ref = fixture(name,5250+i,smooth=name.startswith("smooth_"))
        yield name, "development" if name=="smooth_s" else "held",ref,data,None,None
    disturbances = {
        "gyro_bias_step": (Fault("gyro_step",3.3,8.,.15),),
        "gyro_freeze": (Fault("gyro_freeze",3.05,6.,0.),),
        "gyro_gap": (Fault("gyro_missing",3.6,4.,0.),),
        "one_wheel_slip": (Fault("wheel_left",3.2,7.,.3),),
        "common_slip": (Fault("wheel_common",3.2,7.,.25),),
        "wheel_gap": (Fault("wheel_missing",3.7,4.3,0.),),
        "combined": (Fault("wheel_right",3.2,7.,.45),Fault("gyro_step",3.3,7.,.28)),
        "bias_drift": (Fault("gyro_drift",0.,8.,.003),),
        "gyro_delay": (Fault("gyro_delay",3.2,4.2,.034),),
        "coarse_encoder": (Fault("wheel_quantize",3.2,7.,.04),),
    }
    for i,(tag,faults) in enumerate(disturbances.items()):
        name = "figure8" if tag=="gyro_freeze" else "s_curve"
        data,ref = fixture(name,5300+i,faults,bias=(-1)**i*.021,jitter=.001)
        yield tag,"disturbed",ref,data,None,None
    truth = constant(.65,.5)
    yield "radius_error","disturbed",truth,sensors(truth,5360,geometry=(.0357,.0323)),.65,.5


def scan_cases():
    for tag,split,ref,data,v,w in scene_cases():
        timeline,_ = replay(data)
        for scene_id,d,width,y in (
            ("near",.10,.20,0.),("boundary",.25,.05,.176),("centre",.50,.10,0.),
            ("outside",1.,.05,.183),("inside_edge",2.,.20,.21),("narrow",3.,.02,-.11),
            ("horizon",4.,.30,0.),("open",None,None,None),("occlusion",1.,.20,.15),
        ):
            for phase in (.001,.008+np.pi/2):
                if tag=="gyro_freeze":
                    start = 8.35+phase
                else:
                    start = 4.36 if scene_id in ("inside_edge","horizon") else 4.7
                    start += phase
                p = ref(np.array([start+.05-1]))[0][0,:3]
                shape = () if d is None else (place(Shape(.15+d+(width/2 if scene_id!="horizon" else 0.),
                                                            y,width,.07 if scene_id=="inside_edge" else 0.),p),)
                if scene_id=="occlusion":
                    shape += (place(Shape(.38,.09,.10),p),)
                scan,time,_,world = scan_record(shape,ref,start,phase=phase)
                yield dict(case=tag,split=split,scene=scene_id,phase=phase,speed=v,yaw_rate=w,range_m=d,width_m=width),ref,timeline,shape,scan,time,world


def evaluate(out):
    records, availability, policy, examples, group = [],[],[],[],[]
    for config in (PRIMARY,DEFAULT):
        for case,ref,timeline,shapes,scan,time,world in scan_cases():
            base = inspect(scan,IDENTITY,ORIGIN,config)
            for ref_name,f in REFS.items():
                anchor = time[0]+f*(time[-1]-time[0])
                truth = ref(np.r_[anchor,time]-1)[0][:,:3]
                physical,hits = reference_truth(shapes,world,truth[0])
                exact = pair(truth[0],truth[1:])
                oracle = evaluate_geometry(scan,exact,IDENTITY,ORIGIN,config)
                base_row = dict(case,reference=ref_name,no_return=config.no_return)
                primary = config is PRIMARY
                for k,e in (("S1",base),("S2",oracle)):
                    records.append(dict(base_row,method=k,status="uncorrected" if k=="S1" else "oracle",
                                        **measure(e,physical,hits,config)))
                if primary and ref_name=="mid":
                    alt = evaluate_geometry(scan,exact,IDENTITY,ORIGIN,config,grouping="before")
                    group.append(dict(base_row,**measure(alt,physical,hits,config)))
                for wait in (WAITS if primary else (.03,)):
                    delivery = time[-1]+.002
                    motion,now,reason,flags,h = causal_query(timeline,time,anchor,delivery,wait)
                    accepted = motion is not None
                    q = flags.get("D",False)
                    deltas = None
                    if accepted:
                        delta = pair(exact,motion)
                        trans, yaw = np.linalg.norm(delta[:,:2],axis=1)*1000,np.abs(np.rad2deg(delta[:,2]))
                        deltas = dict(relative_rmse_mm=np.sqrt(np.mean(trans**2)),relative_max_mm=max(trans),
                                      relative_rmse_deg=np.sqrt(np.mean(yaw**2)),relative_max_deg=max(yaw),
                                      motion_exceeded=bool(max(trans)>10 or max(yaw)>.5 or
                                                           np.sqrt(np.mean(trans**2))>5 or np.sqrt(np.mean(yaw**2))>.25))
                    availability.append(dict(base_row,wait_ms=wait*1000,reason=reason,complete=accepted,
                                             scan_start_s=time[0],scan_end_s=time[-1],reference_s=anchor,delivery_s=delivery,
                                             query_s=now,wait_used_ms=(now-delivery)*1000,reference_age_ms=(now-anchor)*1000,
                                             acquisition_latency_ms=(now-time[0])*1000,
                                             last_state_source=h.time[-1] if len(h.time) else None,
                                             last_state_release=h.states[-1].arrival if h.states else None,**flags,**(deltas or {})))
                    if wait not in (.02,.03):
                        continue
                    corrected = evaluate_geometry(scan,motion,IDENTITY,ORIGIN,config) if accepted else None
                    for method, usable in (("S3",accepted),("S4",q)):
                        if usable:
                            records.append(dict(base_row,method=method,status="corrected",wait_ms=1000*wait,
                                                **measure(corrected,physical,hits,config)))
                        else:
                            records.append(dict(base_row,method=method,status="unsupported",wait_ms=1000*wait,
                                                truth="BLOCKED" if physical is not None else "CLEAR",output="WITHHELD"))
                    if primary:
                        for fid,ev in (("F1",base),("F2",None),("F3",Evidence(reason="correction unavailable"))):
                            actual = corrected if q else ev
                            # F1 retains the original first-ray reference and its own physical truth.
                            fb_physical,fb_hits = ((reference_truth(shapes,world,truth[1]) if fid=="F1" and not q else
                                                    (physical,hits)))
                            row = measure(actual,fb_physical,fb_hits,config) if actual is not None else dict(
                                truth="BLOCKED" if physical is not None else "CLEAR",output="WITHHELD")
                            policy.append(dict(base_row,policy=fid,wait_ms=1000*wait,
                                               mode="corrected" if q else "fallback" if fid=="F1" else
                                               "withheld" if fid=="F2" else "unknown",
                                               geometry_reference_s=time[0] if fid=="F1" and not q else anchor,**row))
                    if (case["case"] in ("constant_4","gyro_bias_step") and case["scene"]=="inside_edge"
                            and ref_name=="mid" and wait==.03 and primary):
                        for label,ev in (("S1",base),("S2",oracle),("S3",corrected)):
                            if ev is not None:
                                examples.extend(dict(case=case["case"],method=label,index=i,x=p[0],y=p[1],
                                                     truth_x=hits[i,0],truth_y=hits[i,1])
                                                for i,p in zip(ev.hit_indices,ev.points))
    write(out,"classification",records)
    write(out,"availability",availability)
    write(out,"policies",policy)
    write(out,"grouping",group)
    write(out,"surfaces",examples)
    counts = Counter((r["split"],r["method"],r["reference"],r["no_return"],r.get("wait_ms",0),r["truth"],r["output"])
                     for r in records)
    write(out,"confusion",[dict(zip(("split","method","reference","no_return","wait_ms","truth","output","count"),
                                   (*key,value))) for key,value in sorted(counts.items())])


def main(out):
    from additional import static, temporal, sensitivity, benchmark, delivery_study, counterexamples
    from plots import render
    out.mkdir(parents=True,exist_ok=True)
    archive(out)
    static(out)
    evaluate(out)
    temporal(out)
    sensitivity(out)
    delivery_study(out)
    counterexamples(out)
    benchmark(out)
    (out/"configuration.json").write_text(json.dumps(dict(
        starting_commit="26fb77c7a693ca8a2e522da09a62dba48eb6134f",
        python=platform.python_version(),numpy=np.__version__,host=platform.platform(),
        refs=REFS,wait_budgets_s=WAITS,synthetic_delivery_s=.002,
        archived_no_return="inf",operational_no_return="unknown",
        selection="offline midpoint batch comparisons only; retain operational single-pose B3"),
        indent=2)+"\n")
    render(out)
    import gzip
    import shutil
    for name in ("classification","availability","policies"):
        path = out/(name+".csv")
        with path.open("rb") as source, (out/(name+".csv.gz")).open("wb") as raw:
            with gzip.GzipFile(fileobj=raw,mode="wb",mtime=0,filename="") as packed:
                shutil.copyfileobj(source,packed)
        path.unlink()


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=ROOT/"results")
    main(parser.parse_args().out)
