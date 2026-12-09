"""Reproduce the B4-R3 synthetic experiments and figures."""
import argparse
import csv
import gzip
import shutil
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.fixtures.estimation_cases import recording
from scenes import phased, reference
from study import (errors, endpoint_cov, increment_cov, interpolate_cov, pair,
                   production_history, qualifies, rays, reference_states, replay, snapshot,
                   Snapshot)

ROOT = Path(__file__).parent


def save(out,name,rows):
    with (out/(name+".csv")).open("w",newline="") as f:
        writer = csv.DictWriter(f,list(dict.fromkeys(k for r in rows for k in r)),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def summary(values):
    x,y = values
    row = dict(valid=len(x))
    for name,v in (("translation_mm",x),("yaw_deg",y)):
        for metric,value in (("rmse",np.sqrt(np.mean(v*v)) if len(v) else None),
                             ("median",np.median(v) if len(v) else None),
                             ("p95",np.percentile(v,95) if len(v) else None),
                             ("max",max(v,default=None))):
            row[f"{name}_{metric}"] = value
    return row


def scenarios():
    for i,n in enumerate(("stationary","straight","reverse","curve","near_zero","rotations",
                          "figure8","two_changes","smooth_s","smooth_pair","smooth_stop","smooth_straight")):
        ref = reference(n,heading=.42 if i%2==0 else 0.)
        if n.startswith("smooth"):
            data,ref = phased(n,4100+i,heading=.42,phase=.3)
        elif n in ("two_changes","figure8"):
            data = recording(n,901 if n=="two_changes" else 903,bias=-.018,jitter=.001,delivery=.005)
            ref = reference(n)
        else:
            data = recording(n,4100+i,jitter=.001,delivery=.005,heading=.42 if i%2==0 else 0.)
        yield n,"archive" if n in ("two_changes","figure8") else "held",data,ref
    for index,(name,tag,options) in enumerate((
        ("curve","imu_interruption",dict(outage=(("imu",),4.,4.55))),
        ("curve","short_imu_gap",dict(outage=(("imu",),4.,4.045))),
        ("curve","isolated_wheel_loss",dict(outage=(("wheel",),4.,4.015))),
        ("lane_change","stationary_recalibration",dict(drift=.001)),
        ("curve","wheel_interruption",dict(outage=(("wheel",),4.,4.5))),
        ("s_curve","gyro_fault",dict(gyro_fault=.35,bias_step=.025)),
        ("s_curve","one_wheel_slip",dict(slip=(.30,0.),slip_span=(3.,7.))),
        ("curve","common_slip",dict(slip=(.20,.20),slip_span=(3.,6.))),
        ("two_changes","delay",dict(imu_delay=.028)),
        ("s_curve","opposing_faults",dict(gyro_fault=.2,slip=(.2,0.))),
    )):
        yield tag,"disturbed",recording(name,4200+index,**options),reference(name)


def interpolation(out,cases):
    point_rows, relative_rows, timelines = [],[],[]
    rng = np.random.default_rng(440)
    for name,split,data,ref,timeline in cases:
        history = Snapshot([s for s in timeline if s.motion.valid])
        for rate in (25,50,100):
            stamps = np.arange(1.,1.+data.duration+1e-8,1/rate)
            truth = Snapshot(reference_states(ref,stamps))
            for fraction in (0.,.05,.1,.25,.5,.75,.9,.95,1.,"seeded"):
                times = stamps[:-1]+(rng.uniform(0.,1.,len(stamps)-1) if fraction=="seeded" else fraction)/rate
                for model,source in (("truth",truth),("M2",history)) if rate==50 else (("truth",truth),):
                    for linear in (False,True):
                        p = source.query(times,linear)
                        valid = np.isfinite(p[:,0])
                        metrics = summary(errors(p[valid],ref(times[valid]-1)[0][:,:3]))
                        point_rows.append(dict(case=name,split=split,history=model,rate_hz=rate,fraction=fraction,
                                               method="linear" if linear else "SE2",requested=len(times),**metrics))
        for ms in (10,20,50,100,200):
            times = np.arange(1.022,1.+data.duration-ms/1000,.04)+rng.uniform(0.,.009,len(
                np.arange(1.022,1.+data.duration-ms/1000,.04)))
            ends = times+ms/1000
            for source,label in ((history,"M2"),(Snapshot(reference_states(ref,data.wheels)),"truth")):
                valid = np.array([source.support(a,b) is not None for a,b in zip(times,ends)])
                a,b = times[valid],ends[valid]
                error = errors(pair(source.query(a),source.query(b)),pair(ref(a-1)[0][:,:3],ref(b-1)[0][:,:3]))
                relative_rows.append(dict(case=name,split=split,source=label,duration_ms=ms,requested=len(times),
                                          invalid=len(times)-len(a),**summary(error)))
        if split=="disturbed":
            timelines.extend(dict(case=name,source_s=s.motion.stamp,availability_s=s.arrival,
                                  status=s.motion.status,continuous=s.motion.valid,rotation=s.flags.get("rotation"))
                             for s in timeline[::5])
    save(out,"points",point_rows)
    save(out,"relative",relative_rows)
    save(out,"interruptions",timelines)


def scan_study(out,cases):
    scans,grades,points,costs = [],[],[],[]
    for name,split,data,ref,timeline in cases:
        for width in (.05,.08,.1,.12,.15):
            for start in np.arange(1.12,1.+data.duration-width-.08,.37):
                scan = rays(start,width)
                end = scan[-1]
                # Device delivery follows acquisition by a synthetic 2 ms.
                delivery = end+.002
                # Retrospective lookup retains the epoch that supplies the first possible end bracket.
                qualified = next((s.arrival for s in timeline if s.motion.stamp>=end),end+.15)
                retrospective = snapshot(timeline,max(end,qualified))
                for wait in (0.,.01,.02,.03,.05):
                    now = min(delivery+wait,max(delivery,qualified))
                    live = snapshot(timeline,now)
                    support = live.support(start,end)
                    if support is None:
                        missing = ("start" if not len(live.time) or live.time[0]>start else
                                   "end" if live.time[-1]<end else "interior")
                    else:
                        missing = ""
                    scans.append(dict(case=name,split=split,start=start,duration_ms=1000*width,
                                      time_increment_s=width/449,delivery_s=delivery,query_s=now,wait_budget_ms=1000*wait,
                                      actual_wait_ms=1000*(now-delivery),source_age_ms=1000*(now-live.time[-1]) if len(live.time) else None,
                                      history_latency_ms=1000*(now-end),missing=missing,complete=support is not None,
                                      retrospective_complete=retrospective.support(start,end) is not None))
                    if wait not in (0.,.02,.05):
                        continue
                    started = perf_counter_ns()
                    samples = live.query(scan)
                    costs.append(dict(case=name,duration_ms=1000*width,wait_budget_ms=1000*wait,
                                      complete=support is not None,lookup_ms=(perf_counter_ns()-started)/1e6))
                    oracle = ref(scan-1)[0][:,:3]
                    for index,label in ((0,"start"),(224.5,"mid"),(449,"end")):
                        anchor = start+width*index/449
                        p = live.query([anchor])[0]
                        # Report partial ray coverage separately from entire interval support.
                        good = np.isfinite(samples[:,0])&np.isfinite(p[0])
                        if support is None and good.any():
                            boundaries = np.flatnonzero(np.diff(live.time)>.040000001)
                            before = boundaries[live.time[boundaries+1]<=anchor]
                            after = boundaries[live.time[boundaries]>=anchor]
                            if len(before):
                                good &= scan>=live.time[before[-1]+1]
                            if len(after):
                                good &= scan<=live.time[after[0]]
                        truth = ref(np.array([anchor])-1)[0][0,:3]
                        est_rel,true_rel = pair(p,samples[good]),pair(truth,oracle[good])
                        metrics = summary(errors(est_rel,true_rel))
                        actual_ok = bool(metrics["translation_mm_max"]<=10. and metrics["yaw_deg_max"]<=.5) if support else None
                        record = dict(case=name,split=split,start=start,reference=label,duration_ms=width*1000,
                                      wait_ms=wait*1000,requested=450,complete=support is not None,within=actual_ok,**metrics)
                        pre,post = live.support(start-.08,end),retrospective.support(start,end)
                        for rule in "ABCD":
                            record["rule_"+rule] = qualifies(support,rule)
                        record["D_pre"] = qualifies(pre,"D")
                        record["D_retro"] = qualifies(post,"D")
                        if post and label=="mid" and width==.1:
                            pp = retrospective.query([anchor])[0]
                            ex,ey = errors(pair(pp,retrospective.query(scan)),pair(truth,oracle))
                            record["retro_within"] = bool(max(ex)<=10. and max(ey)<=.5)
                        grades.append(record)
                        if support and width==.1 and wait==.02 and label=="mid":
                            points.extend(point_errors(name,start,est_rel,true_rel))
    save(out,"causal_scans",scans)
    save(out,"ray_lookup_timing",costs)
    save(out,"ray_queries",grades)
    save(out,"point_displacement",points)
    grouped = []
    for wait in (0.,20.,50.):
        for split in ("held","archive","disturbed"):
            subset = [r for r in grades if r["wait_ms"]==wait and r["split"]==split
                      and r["duration_ms"]==100. and r["reference"]=="mid"]
            for rule in ("rule_A","rule_B","rule_C","rule_D","D_pre","D_retro"):
                accuracy = "retro_within" if rule=="D_retro" else "within"
                grouped.append(dict(wait_ms=wait,split=split,rule=rule,total=len(subset),
                          supported=sum(r["complete"] for r in subset),accepted=sum(r[rule] for r in subset),
                          accepted_good=sum(r[rule] and r.get(accuracy) is True for r in subset),
                          accepted_bad=sum(r[rule] and r.get(accuracy) is False for r in subset),
                          rejected_good=sum(not r[rule] and r.get(accuracy) is True for r in subset),
                          rejected_bad=sum(not r[rule] and r.get(accuracy) is False for r in subset),
                          accepted_accuracy_unavailable=sum(r[rule] and r.get(accuracy) is None for r in subset)))
    save(out,"suitability",grouped)


def point_errors(name,start,estimate,truth):
    rows = []
    for distance in (.25,.5,1.,2.,3.,4.):
        # Unit vectors sweep a full synthetic revolution. No surface reconstruction.
        angle = np.linspace(0,2*np.pi,len(estimate),endpoint=False)
        local = np.column_stack((.07822+distance*np.cos(angle),distance*np.sin(angle)))
        def transform(p):
            c,s = np.cos(p[:,2]),np.sin(p[:,2])
            return p[:,:2]+np.column_stack((c*local[:,0]-s*local[:,1],s*local[:,0]+c*local[:,1]))
        error = 1000*(transform(estimate)-transform(truth))
        e = np.linalg.norm(error,axis=1)
        e_xy,e_yaw = errors(estimate,truth)
        bound = e_xy+2000*np.linalg.norm(local,axis=1)*np.sin(np.deg2rad(e_yaw)/2)
        rows.append(dict(case=name,start=start,range_m=distance,point_rmse_mm=np.sqrt(np.mean(e**2)),
                         point_max_mm=max(e),longitudinal_rmse_mm=np.sqrt(np.mean(error[:,0]**2)),
                         lateral_rmse_mm=np.sqrt(np.mean(error[:,1]**2)),bound_max_mm=max(bound)))
    return rows


def statistics(out):
    rows = []
    for index,(name,fault) in enumerate((
        ("smooth_pair","nominal_smooth"),("two_changes","nominal_abrupt"),("curve","bias"),
        ("curve","step"),("curve","differential_slip"),("curve","common_slip"),("s_curve","delivery"),
    )):
        for i in range(30):
            seed = 4500+index*30+i
            options = {"bias":dict(bias=(-1)**i*.045,drift=.001),
                       "step":dict(bias_step=.12),"differential_slip":dict(slip=(.25,0.)),
                       "common_slip":dict(slip=(.25,.25)),"delivery":dict(imu_delay=.03,jitter=.002)}.get(fault,{})
            if name.startswith("smooth"):
                data,ref = phased(name,seed,phase=(i+.5)/30)
            else:
                data = recording(name,seed,**options)
                ref = reference(name)
            time,_ = replay(data)
            start = 3.355+(i%7)*.003 if fault=="nominal_abrupt" else 5.345+(i%7)*.003
            end = start+.1
            history = snapshot(time,end+.08)
            a,b = history.query([start,end])
            if history.support(start,end) is None:
                rows.append(dict(case=fault,seed=seed,model="all",available=False))
                continue
            truth = ref(np.array([start,end])-1)[0][:,:3]
            estimate = pair(a,b)
            error = estimate-pair(*truth)
            from mct443s_navigation.core.kinematics import wrap
            error[2] = wrap(error[2])
            for model,cov in (("independent_endpoints",endpoint_cov(a,b,interpolate_cov(history,start),
                                                                  interpolate_cov(history,end))),
                              ("increments",increment_cov(history,start,end,False)),
                              ("correlated",increment_cov(history,start,end,True))):
                eig = np.linalg.eigvalsh(cov)
                nees = error@np.linalg.solve(cov,error) if eig.min()>1e-14 else None
                rows.append(dict(case=fault,seed=seed,model=model,available=True,nees=nees,min_eigen=eig.min(),
                                 symmetry=np.max(np.abs(cov-cov.T)),error_mm=1000*np.linalg.norm(error[:2]),
                                 error_deg=np.rad2deg(abs(error[2])),sigma_yaw_deg=np.rad2deg(np.sqrt(cov[2,2])),
                                 translation_covered=(error[:2]@np.linalg.pinv(cov[:2,:2])@error[:2])<=5.991,
                                 yaw_covered=abs(error[2])<=1.96*np.sqrt(cov[2,2])))
    save(out,"covariance",rows)


def timing_sensitivity(out):
    records,points = [],[]
    rng = np.random.default_rng(123)
    for speed,w in ((.1,0.),(.25,.25),(.5,-.5),(.65,1.),(1.,-1.)):
        def constant(t,v=speed,omega=w):
            angle = omega*t
            x,y = (v*np.sin(angle)/omega,v*(1-np.cos(angle))/omega) if omega else (v*t,t*0)
            return np.column_stack((x,y,angle))
        records.append((f"{speed}/{w}",constant,1.))
    for name,t in (("two_changes",3.38),("smooth_s",4.38)):
        ref = reference(name)
        records.append((name,lambda q,r=ref:r(q)[0][:,:3],t))
    rows = []
    for name,ref,start in records:
        times = rays(start,.1)
        anchor = start+.05
        truth = pair(ref(np.array([anchor]))[0],ref(times))
        for offset_ms in (-20,-10,-5,-2,-1,1,2,5,10,20):
            d = offset_ms/1000
            for mode in ("common_clock","start_only","increment_scale","duration_midpoint_error","jitter"):
                r,t = {
                    "common_clock":(anchor+d,times+d),
                    "start_only":(anchor,times+d),
                    "increment_scale":(anchor,times+np.linspace(0.,d,450)),
                    "duration_midpoint_error":(anchor+d/2,times+np.linspace(0.,d,450)),
                    "jitter":(anchor,times+rng.uniform(-abs(d),abs(d),len(times))),
                }[mode]
                estimate = pair(ref(np.array([r]))[0],ref(t))
                rows.append(dict(case=name,offset_ms=offset_ms,model=mode,**summary(errors(estimate,truth))))
                if abs(offset_ms) in (5,20):
                    points.extend(dict(offset_ms=offset_ms,model=mode,**row)
                                  for row in point_errors(name,start,estimate,truth))
    save(out,"timing_sensitivity",rows)
    save(out,"timing_points",points)


def benchmark(out):
    rows = []
    ref = reference("straight")
    for duration_s in (.5,1.,2.,5.):
        # Shift steady motion into the measured trailing history window.
        states = reference_states(ref,np.arange(4.,4.+duration_s+.00001,.02))
        h = production_history(states,duration_s)
        batch = Snapshot(list(states)[-len(h.entries):])
        end = h.entries[-1].stamp
        query = rays(end-.11,.1)
        anchor = end-.005
        def individual():
            return np.array([h.between(t,anchor) for t in query])
        def vectorized():
            return pair(batch.query(query),batch.query([anchor])[0])
        np.testing.assert_allclose(individual(),vectorized(),atol=1e-10)
        for name,fn,count in (("point",lambda:h.query(query[20]),1),
                              ("relative",lambda:h.between(query[20],anchor),1),
                              ("450_individual",individual,450),("450_batch",vectorized,450),
                              ("relative_cov",lambda:increment_cov(batch,query[20],anchor,True),1)):
            fn()
            runs = []
            for _ in range(16 if count==450 else 60):
                start = perf_counter_ns()
                fn()
                runs.append((perf_counter_ns()-start)/1e6)
            rows.append(dict(method=name,history_s=duration_s,states=len(h.entries),queries=count,
                             numpy_payload_bytes=sum(m.pose.nbytes+m.twist.nbytes+m.pose_cov.nbytes+
                                                     m.twist_cov.nbytes for m in h.entries),
                             mean_ms=np.mean(runs),median_ms=np.median(runs),p95_ms=np.percentile(runs,95),
                             max_ms=max(runs)))
    save(out,"performance",rows)


def main(out):
    out.mkdir(parents=True,exist_ok=True)
    from audits import baseline, continuity, input_rate
    baseline(out)
    continuity(out)
    input_rate(out)
    (out/"configuration.json").write_text(json.dumps(dict(starting_commit="fc5415b0da9abbd625a1388d3f47a83d2a444ae8",
          wheel_hz=50,imu_hz=100,delivery_ms=2,scan_rays=450,reliability_threshold=6.,relative_limit_mm=10.,
          relative_limit_deg=.5,rule_E="BLOCKED"),indent=2)+"\n")
    cases, costs = [], []
    for name,split,data,ref in scenarios():
        state,timing = replay(data)
        cases.append((name,split,data,ref,state))
        costs.append(dict(case=name,split=split,frames=len(data.wheels)-1,
                          continuous=sum(s.motion.valid for s in state),fused=sum(s.motion.status=="VALID" for s in state),
                          mean_ms=np.mean(timing),p95_ms=np.percentile(timing,95)))
    save(out,"core_cost",costs)
    interpolation(out,cases)
    scan_study(out,cases)
    statistics(out)
    timing_sensitivity(out)
    benchmark(out)
    from plots import render
    render(out)
    for name in ("causal_scans","ray_queries"):
        path = out/(name+".csv")
        with path.open("rb") as source, (out/(name+".csv.gz")).open("wb") as packed:
            with gzip.GzipFile(fileobj=packed,mode="wb",mtime=0,filename="") as target:
                shutil.copyfileobj(source,target)
        path.unlink()


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out",type=Path,default=ROOT/"results")
    main(p.parse_args().out)
