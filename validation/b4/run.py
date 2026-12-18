"""Matched synthetic comparisons for six encoder and IMU estimators."""

import argparse
from dataclasses import asdict, replace
import csv
import json
from pathlib import Path
import platform
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.estimation import Estimator, Settings
from mct443s_navigation.core.inertial import Imu
from mct443s_navigation.core.kinematics import Geometry, relative, wrap
from mct443s_navigation.core.sensor_alignment import Alignment
from mct443s_navigation.fixtures.estimation_cases import analytic, recording

HERE=Path(__file__).parent
METHODS=tuple(f"M{i}" for i in range(1,7))
GEOMETRY=Geometry(ticks=600)


def write(path,rows):
    with path.open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)),lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def replay(data,settings,geometry=GEOMETRY,wait=.02,*,initial_yaw=None,wheel_stale=.10,imu_stale=.05):
    estimator=Estimator(geometry,settings)
    # The benchmark may declare a known initial local frame heading.
    yaw=data.targets[0,2] if initial_yaw is None else initial_yaw
    align=Alignment(estimator,wait,wheel_stale,imu_stale)
    estimator.pose[:]=[-geometry.offset*np.cos(yaw),-geometry.offset*np.sin(yaw),yaw]
    rows={}
    cpu=[]
    query_results=[]

    def flush(now):
        start=perf_counter_ns()
        outputs=align.drain(now)
        elapsed=(perf_counter_ns()-start)/1e6
        if outputs:
            cpu.append(elapsed/len(outputs))
        for motion,delay in outputs:
            rows[motion.stamp]=(motion,delay,estimator.evidence.copy(),estimator.cal.bias if
                                estimator.cal.valid else None,estimator.cal.stationary)
            if motion.stamp>1.2:
                start=perf_counter_ns()
                earlier=estimator.history.query(motion.stamp-.105)
                query_results.append((motion.stamp,earlier,(perf_counter_ns()-start)/1e6))

    last=1.
    for now,kind,stamp,value,variance in data.events:
        while align.pending and align.pending[0][2]+wait<now-1e-8:
            deadline=max(last,align.pending[0][2]+wait+1e-8)
            flush(deadline)
            last=deadline
        if kind=="wheel":
            align.wheel(stamp,value,now)
        else:
            align.imu(Imu(stamp,float(value[0]),value[1],variance),now)
        flush(now)
        last=now
    flush(last+wait+1e-8)
    return estimator,align,rows,cpu,query_results


def rms(x):
    return float(np.sqrt(np.mean(np.square(x)))) if len(x) else None


def evaluate(data,settings,geometry=GEOMETRY,wait=.02, keep=False):
    estimator,align,rows,cpu,history=replay(data,settings,geometry,wait)
    valid=[i for i,t in enumerate(data.wheels) if t in rows and rows[t][0].valid]
    trace=[rows[data.wheels[i]][0] for i in valid]
    selected=data.targets[valid]
    poses=np.asarray([x.pose for x in trace]).reshape(-1,3)
    delta=poses-selected[:,:3]
    delta[:,2]=wrap(delta[:,2])
    position=np.linalg.norm(delta[:,:2],axis=1)
    degrees=np.rad2deg(delta[:,2])
    # Compare interval-average twist to independently integrated wheel travel and true yaw.
    from mct443s_navigation.fixtures.estimation_cases import analytic
    _,travel=analytic(data.trajectory,data.wheels-1.,data.targets[0,2])
    speed=np.diff(travel.mean(axis=1))/np.diff(data.wheels)
    omega=np.diff(data.targets[:,2])/np.diff(data.wheels)
    rates=np.array([x.twist[[0,2]] for x in trace]).reshape(-1,2)
    rate_truth=np.column_stack((speed,omega))[np.asarray(valid,dtype=int)-1]
    twist_error=rates-rate_truth
    biases=[]
    for i in valid:
        row=rows[data.wheels[i]]
        bias=row[2].get("bias",row[3])
        if bias is not None:
            biases.append(bias-data.bias[i])
    relative_stats={}
    stamps=data.wheels[valid]
    for gap in (.1,.5,1.):
        translation=[]; heading=[]
        for k,t in enumerate(stamps):
            i = int(np.searchsorted(stamps, t-gap))
            j = min((max(0, i-1), min(k, i)), key=lambda index: abs(stamps[index]-(t-gap)))
            if j>=k or abs((t-stamps[j])-gap)>.011 or max(np.diff(stamps[j:k+1]),default=0)>.04000001:
                continue
            a=relative(poses[j],poses[k])
            b=relative(selected[j,:3],selected[k,:3])
            translation.append(np.linalg.norm(a[:2]-b[:2])*1000)
            heading.append(abs(np.rad2deg(wrap(a[2]-b[2]))))
        key=str(round(gap*1000))
        relative_stats.update({f"r{key}_translation_rmse_mm":rms(translation),
            f"r{key}_translation_max_mm":max(translation,default=None),f"r{key}_heading_rmse_deg":rms(heading),
            f"r{key}_heading_max_deg":max(heading,default=None),f"r{key}_count":len(translation),
            f"r{key}_rejected":max(0,len(data.wheels)-1-round(gap/.02)-len(translation))})
    nis=[row[2]["nis"] for row in rows.values() if "nis" in row[2]]
    # One terminal NEES per independent trial avoids treating time samples as independent.
    nees=float(delta[-1]@np.linalg.solve(trace[-1].pose_cov,delta[-1])) if trace else None
    eligible=[(t,p,q) for t,p,q in history if p is not None]
    history_err=[]
    if eligible:
        expected,_=analytic(data.trajectory,[t-1.105 for t,p,q in eligible],data.targets[0,2])
        history_err=np.linalg.norm(np.array([p for t,p,q in eligible])[:,:2]-expected[:,:2],axis=1)*1000
    step_indices=np.flatnonzero(np.abs(np.diff(omega))>.2)+2
    delays=[]
    for i in step_indices:
        target=omega[i-1]
        initial=omega[i-2]
        if abs(target-initial)<.2:
            continue
        for j in range(i,min(i+12,len(data.wheels))):
            row=rows.get(data.wheels[j])
            if row and (row[0].twist[2]-initial)/(target-initial)>=.9:
                delays.append(1000*(data.wheels[j]-data.wheels[i]))
                break
    valid_twists=sum(1 for row in rows.values() if np.isfinite(row[0].twist).all())
    metrics=dict(trajectory=data.trajectory,seed=data.seed,method=settings.method,
        frames=len(data.wheels)-1,pose_valid=len(valid),velocity_valid=valid_twists,
        degraded=sum(row[0].status=="DEGRADED" for row in rows.values()),
        initializing=sum(row[0].status=="INITIALIZING" for row in rows.values()),
        invalid_updates=sum(not row[0].valid for row in rows.values()),
        missing_updates=len(data.wheels)-1-len(rows),
        invalid_or_missing=len(data.wheels)-1-len(valid),discontinuities=estimator.discontinuities,
        rejected_wheels=align.rejected_wheels,rejected_imu=align.rejected_imu,
        calibration_s=estimator.cal.completed-1 if estimator.cal.completed is not None else None,
        position_rmse_mm=rms(position*1000),position_mae_mm=float(position.mean()*1000) if len(position) else None,
        max_position_mm=float(position.max()*1000) if len(position) else None,final_mm=float(position[-1]*1000) if len(position) else None,
        heading_rmse_deg=rms(degrees),heading_max_deg=float(abs(degrees).max()) if len(degrees) else None,
        final_heading_deg=float(degrees[-1]) if len(degrees) else None,
        forward_rmse_mps=rms(twist_error[:,0]),angular_rmse_radps=rms(twist_error[:,1]),
        bias_rmse_radps=rms(biases),terminal_nees_3=nees,
        heading_drift_deg_per_m=float(degrees[-1]/np.sum(abs(np.diff(travel.mean(axis=1))))) if len(degrees)
            and np.any(np.diff(travel.mean(axis=1))) else None,
        travel_error_m=float(np.sum(rates[:,0]*np.diff(data.wheels)[np.asarray(valid,dtype=int)-1])-
                             travel[valid[-1]].mean()) if valid else None,
        nis_mean=float(np.mean(nis)) if nis else None,nis_count=len(nis),
        nis_above95=sum(n> (7.815 if settings.method=="M6" else 5.991) for n in nis),
        covariance_min_eigen=min((float(np.linalg.eigvalsh(x.pose_cov)[0]) for x in trace),default=None),
        history_available=len(eligible),history_queries=len(history),history_rmse_mm=rms(history_err),
        history_query_p95_ms=float(np.percentile([q for t,p,q in history],95)) if history else None,
        response_steps=len(step_indices),response_measured=len(delays),response90_max_ms=max(delays,default=None),
        sync_p95_ms=float(np.percentile([d*1000 for m,d,e,b,s in rows.values()],95)) if rows else None,
        core_p95_ms=float(np.percentile(cpu,95)) if cpu else None,**relative_stats)
    return (metrics,rows,poses,stamps,selected) if keep else metrics


def rank(rows,settings):
    # Comparable nominal operating metrics, with a modest simplicity tie-break.
    return np.mean([r["position_rmse_mm"]/50+r["heading_rmse_deg"]+
                    r["forward_rmse_mps"]/.03+r["angular_rmse_radps"]/.05+
                    (r["response90_max_ms"] or 0)/40+r["invalid_or_missing"]/r["frames"] for r in rows])


def parameters(out):
    dev=[recording("curve",101,bias=.018,jitter=.001,delivery=.006),
         recording("s_curve",102,bias=-.014,gyro_noise=.012),
         recording("lane_change",103,bias=.022,slip=(.06,0.)),
         recording("straight",104,bias=-.017,gyro_fault=.03)]
    candidates={m:[Settings(m)] for m in METHODS}
    candidates["M3"]=[Settings("M3",alpha=a) for a in (0.,.1,.25,.5,.7,.9,1.)]
    candidates["M4"]=[Settings("M4",alpha=a,adapt_limit=l) for a,l in ((.5,.85),(.7,.95),(.9,.98))]
    for m in ("M5","M6"):
        candidates[m]=[Settings(m,q_rate=q,q_bias=b,wheel_weight_variance=r,q_speed=v)
                       for q,b,r,v in ((.1,1e-7,1.,.1),(1.,1e-6,1.,.3),(5.,1e-6,1.,1.),
                                       (15.,1e-5,2.,3.),(5.,1e-7,.5,1.))]
    chosen={}; ranked=[]; trials=[]
    for method,options in candidates.items():
        scores=[]
        for i,s in enumerate(options):
            rows=[evaluate(data,s) for data in dev]
            score=rank(rows,s)
            trials.extend(dict(candidate=i,**r) for r in rows)
            ranked.append(dict(candidate=i,score=score,**asdict(s)))
            scores.append(score)
        chosen[method]=options[int(np.argmin(scores))]
    # Select the simplest method whose development score is within 20% of the
    # lowest score.
    scores={m:min(r["score"] for r in ranked if r["method"]==m) for m in METHODS}
    optimum=min(scores.values())
    selected=next(m for m in METHODS if scores[m]<=1.20*optimum)
    write(out/"development.csv",trials)
    write(out/"tuning.csv",ranked)
    return chosen,selected


def run(out):
    out.mkdir(parents=True,exist_ok=True)
    configs,selected=parameters(out)
    settings=configs[selected]
    (out/"configuration.json").write_text(json.dumps(dict(selected=selected,
        configurations={k:asdict(v) for k,v in configs.items()},geometry=asdict(GEOMETRY),
        starting_commit="a52c700313dc2feb0b986cd8ccb1e7333b3ba1b0",
        python=platform.python_version(),numpy=np.__version__,host=platform.platform()),indent=2)+"\n")
    rows=[]
    nominal=[recording(name,900+i,bias=(-1)**i*.018,jitter=.001,delivery=.005)
             for i,name in enumerate(("straight","two_changes","slow","figure8","lane_change"))]
    disturbed=[recording("straight",1000,slip=(.2,.2)),
               recording("two_changes",1001,slip=(.3,0.),slip_span=(5,11),drift=.0005),
               recording("s_curve",1002,gyro_fault=.35,bias_step=.025),
               recording("lane_change",1003,outage=(("imu",),4.,5.)),
               recording("curve",1004,outage=(("wheel",),4.,4.5))]
    for split,sets in (("nominal",nominal),("disturbed",disturbed)):
        for i,data in enumerate(sets):
            for method in METHODS:
                rows.append(dict(split=split,case=i,**evaluate(data,configs[method])))
    write(out/"held_out.csv",rows)
    write(out/"summary.csv",[dict(method=m,split=split,
        avg_position_rmse_mm=np.mean([r["position_rmse_mm"] for r in rows if r["method"]==m and r["split"]==split]),
        avg_heading_rmse_deg=np.mean([r["heading_rmse_deg"] for r in rows if r["method"]==m and r["split"]==split]),
        pose_availability=sum(r["pose_valid"] for r in rows if r["method"]==m and r["split"]==split)/
                          sum(r["frames"] for r in rows if r["method"]==m and r["split"]==split))
        for m in METHODS for split in ("nominal","disturbed")])
    ideal=[]
    for name in ("stationary","straight","reverse","left","right","rotations","curve","near_zero",
                 "figure8","s_curve","square"):
        data=recording(name,ticks=0,gyro_noise=0.,bias=0.)
        for m in METHODS:
            ideal.append(evaluate(data,configs[m],replace(GEOMETRY,ticks=0)))
    for name in ("straight","curve"):
        data=recording(name,ticks=0,gyro_noise=0.,bias=0.,jitter=.001,heading=.65)
        ideal.append(dict(case="variable_time_and_heading",**evaluate(data,configs["M1"],replace(GEOMETRY,ticks=0))))
    write(out/"ideal.csv",ideal)
    sensitivity=[]
    base=recording("lane_change",707)
    for key,levels in (("equal_radius",(-5,-2,-1,-.5,.5,1,2,5)),
                       ("opposite_radius",(-5,-2,-1,-.5,.5,1,2,5)),
                       ("left_radius",(-5,-2,-1,-.5,.5,1,2,5)),("track",(-5,-2,-1,1,2,5)),
                       ("offset_mm",(-20,-10,10,20)),("combined",(-2,2))):
        for value in levels:
            fraction=value/100
            options={"equal_radius":dict(radius_left=.034*(1+fraction),radius_right=.034*(1+fraction)),
                     "opposite_radius":dict(radius_left=.034*(1+fraction),radius_right=.034*(1-fraction)),
                     "left_radius":dict(radius_left=.034*(1+fraction)),"track":dict(track=.1885*(1+fraction)),
                     "offset_mm":dict(offset=.057226+value/1000),
                     "combined":dict(radius_left=.034*(1+fraction),track=.1885*(1+fraction))}[key]
            for method in dict.fromkeys(("M1",selected,"M5")):
                sensitivity.append(dict(factor=key,value=value,**evaluate(base,configs[method],replace(GEOMETRY,**options))))
    write(out/"geometry_sensitivity.csv",sensitivity)

    stress=[]
    for ticks in (0,100,300,600,1200):
        for wrapped in (False,True):
            data=recording("slow",713,ticks=ticks,wrapped=wrapped,jitter=.001)
            stress.append(dict(factor="ticks",value=ticks,wrapped=wrapped,
                               **evaluate(data,settings,replace(GEOMETRY,ticks=ticks,wrapped=wrapped))))
    for noise in (.005,.01,.02,.05):
        for bias in (-.05,-.02,-.01,-.005,.005,.01,.02,.05):
            stress.append(dict(factor="noise_bias",value=noise,bias=bias,
                               **evaluate(recording("curve",715,gyro_noise=noise,bias=bias),settings)))
    for amount in (.05,.10,.20,.30):
        for direction in ("left","right","equal"):
            slip={"left":(amount,0.),"right":(0.,amount),"equal":(amount,amount)}[direction]
            data=recording("s_curve",718,slip=slip,slip_span=(3.,8.))
            for method in METHODS:
                stress.append(dict(factor="slip_"+direction,value=amount,**evaluate(data,configs[method])))
    write(out/"sensor_stress.csv",stress)

    bias_rows=[]
    for name in ("stationary","moving_start","lane_change"):
        for duration in (1.,2.,5.):
            for mode in ("fixed","stationary","online"):
                s=replace(configs["M5"] if mode=="online" else settings,calibration_s=duration,
                          bias_policy="fixed" if mode=="fixed" else "stationary")
                data=recording(name,722,bias=.023,drift=.001,
                               bias_step=0. if name=="stationary" else .02)
                bias_rows.append(dict(calibration_window_s=duration,policy=mode,**evaluate(data,s)))
    for level in (.05,.20,.50):
        bias_rows.append(dict(policy="start_vibration",vibration=level,
                              **evaluate(recording("stationary",723,vibration=level),settings)))
    write(out/"bias.csv",bias_rows)

    timing=[]
    for wait in (0.,.01,.02,.03):
        for delay in (0.,.005,.01,.02,.05):
            for stream in ("imu","wheel","both"):
                data=recording("curve",730,jitter=.001,imu_delay=delay if stream!="wheel" else 0.,
                               wheel_delay=delay if stream!="imu" else 0.)
                timing.append(dict(wait_s=wait,delivery_s=delay,stream=stream,**evaluate(data,settings,wait=wait)))
    write(out/"alignment.csv",timing)
    consistency=[]
    for seed in range(1200,1230):
        for method in dict.fromkeys((selected,"M5","M6")):
            consistency.append(evaluate(recording("curve",seed),configs[method]))
    write(out/"consistency.csv",consistency)
    # Keep benchmark times out of the deterministic comparison artifacts.
    duration_rows=[]
    for file in sorted(out.glob("*.csv")):
        if file.name=="core_timing.csv":
            continue
        with file.open() as stream:
            data=list(csv.DictReader(stream))
        if not data or "core_p95_ms" not in data[0]:
            continue
        for i,row in enumerate(data):
            duration_rows.append(dict(file=file.name,row=i,method=row["method"],
                                      core_p95_ms=row.pop("core_p95_ms"),
                                      history_query_p95_ms=row.pop("history_query_p95_ms")))
        write(file,data)
    write(out/"core_timing.csv",duration_rows)
    from figures import render, render_diagnostics
    render(out,configs,selected)
    render_diagnostics(out,configs,selected)
    print("Selected",selected,asdict(settings),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=HERE/"results")
    run(parser.parse_args().out)
