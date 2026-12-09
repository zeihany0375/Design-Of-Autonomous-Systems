"""Temporal, timing, extrinsic, static and cost comparisons."""
from dataclasses import replace
from itertools import product
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.obstacle import Confirmation, Evidence, Result, inspect, validate
from mct443s_navigation.fixtures.obstacle_cases import BASIC, DEV, HELD, ORIGIN, Shape, sample
from study import production_history, replay
from scenes import reference
from faults import Fault, fixture
from deskew import causal_query, evaluate_geometry, timestamps
from scan_fixtures import constant, place, reference_truth, scan_record, sensors
from run_deskew import PRIMARY, DEFAULT, IDENTITY, input_scan, transform, pair, measure, write


def static(out):
    rows=[]
    for name,shapes in {**BASIC,**DEV,**HELD}.items():
        for partial,sign,cfg in product((False,True),(1.,-1.),(PRIMARY,DEFAULT)):
            scan,time,_,world = scan_record(shapes,constant(0.,0.),4.,partial=partial,sign=sign,
                                             missing=() if name!="clear" else (108 if partial else 225,))
            physical,hits = reference_truth(shapes,world,np.zeros(3))
            original = inspect(scan,IDENTITY,ORIGIN,cfg)
            adapted = evaluate_geometry(scan,np.zeros((len(time),3)),IDENTITY,ORIGIN,cfg)
            a,b = measure(original,physical,hits,cfg),measure(adapted,physical,hits,cfg)
            assert original.hit_indices==adapted.hit_indices
            np.testing.assert_array_equal(original.points,adapted.points)
            assert a==b
            rows.append(dict(scene=name,partial=partial,direction=sign,no_return=cfg.no_return,equivalent=True,**a))
    write(out,"stationary",rows)


def temporal(out):
    rows=[]
    data,truth = fixture("s_curve",5451,(Fault("gyro_missing",3.4,3.66,0.),))
    history,_ = replay(data)
    methods = ("S1","S2","S3","S4","F1","F2","F3")
    for subject in ("strong","weak","intermittent"):
        machines = {m:Confirmation(PRIMARY) for m in methods}
        scheduled = []
        for index,start in enumerate(4.+.1*np.arange(12)):
            present = 2<=index<=6
            width = .22 if subject=="strong" else .020
            pose = truth(np.array([start+.05-1]))[0][0,:3]
            shapes = (place(Shape(.79,0.,width),pose),) if present else ()
            scan,times,_,world = scan_record(shapes,truth,start,phase=.003 if subject=="weak" else .0)
            ref = times[0]+.05
            exact_pose = truth(np.r_[ref,times]-1)[0][:,:3]
            delivery = times[-1]+.002+( .18 if subject=="intermittent" and index==4 else 0.)
            motion,now,reason,flags,_ = causal_query(history,times,ref,delivery,.02)
            raw = inspect(scan,IDENTITY,ORIGIN,PRIMARY)
            exact = evaluate_geometry(scan,pair(exact_pose[0],exact_pose[1:]),IDENTITY,ORIGIN,PRIMARY)
            corrected = evaluate_geometry(scan,motion,IDENTITY,ORIGIN,PRIMARY) if motion is not None else None
            qualified = corrected if flags.get("D") else None
            for method,e,when,origin,mode in (
                ("S1",raw,delivery,start,"uncorrected"),("S2",exact,delivery,ref,"oracle"),
                ("S3",corrected,now,ref,"corrected"),("S4",qualified,now,ref,"corrected"),
                ("F1",qualified or raw,now,ref if qualified else start,"corrected" if qualified else "fallback"),
                ("F2",qualified,now,ref,"corrected"),("F3",qualified or Evidence(reason="correction unavailable"),now,ref,
                 "corrected" if qualified else "unknown"),
            ):
                scheduled.append((when,origin,method,index,present,e,mode,start))
        for when,stamp,method,index,present,e,mode,start in sorted(scheduled,key=lambda item:item[0]):
            controller = machines[method]
            result = controller.update(e,stamp,when) if e is not None else None
            rows.append(dict(scene=subject,scan=index,method=method,present=present,reference_s=stamp,source_s=start,
                             output_s=when,age_ms=(when-stamp)*1000,
                             mode=mode if e is not None else "withheld",
                             state=result.state.name if result is not None else "REORDERED" if e is not None else "WITHHELD",
                             confirmed_m=result.clearance if result is not None and result.distance_valid else None,
                             uncertain_m=result.uncertain_clearance if result is not None and result.uncertain_distance_valid else None))
        for method,machine in machines.items():
            stale = machine.update(Evidence(),5.8,6.2)
            rows.append(dict(scene=subject,scan="stale",method=method,state=stale.state.name,mode="stale"))
    write(out,"temporal",rows)


def sensitivity(out):
    rows=[]
    rng=np.random.default_rng(5551)
    cases = (("constant",constant(.65,1.),4.4),("abrupt",reference("two_changes"),4.36),
             ("smooth",reference("smooth_pair"),5.9))
    for name,truth,start in cases:
        data = sensors(truth,5550)
        history,_ = replay(data)
        for length in (.05,.08,.10,.12,.15):
            anchor = start+length/2
            physical_pose = truth(np.array([anchor-1]))[0][0,:3]
            shapes = (place(Shape(1.5,.16,.25,.05,.4),physical_pose),)
            scan,times,_,world = scan_record(shapes,truth,start,length,phase=.006)
            physical,hits = reference_truth(shapes,world,physical_pose)
            est,_,_,_,_ = causal_query(history,times,anchor,times[-1]+.002,.05)
            if est is not None:
                e = evaluate_geometry(scan,est,IDENTITY,ORIGIN,PRIMARY)
                rows.append(dict(case=name,duration_ms=length*1000,mode="estimator",amount=0.,**measure(e,physical,hits,PRIMARY)))
            for mode,values in (
                ("shared",(-20,-10,-5,-2,-1,0,1,2,5,10,20)),("start",(-20,-10,-5,-2,-1,1,2,5,10,20)),
                ("increment",(-20,-10,-5,-2,-1,1,2,5,10,20)),("duration",(-20,-10,-5,-2,-1,1,2,5,10,20)),
                ("jitter",(1,2,5,10,20)),("mount_x",(-20,-10,-5,5,10,20)),
                ("mount_y",(-20,-10,-5,5,10,20)),("mount_yaw",(-2,-1,-.5,.5,1,2)),("combined",(10,)),
                ("reverse_times",(0,)),
            ):
                for val in values:
                    delay=val/1000
                    ref = anchor+(delay if mode=="shared" else delay/2 if mode=="duration" else 0.)
                    table = times.copy()
                    if mode in ("shared","start","combined"):
                        table+=delay
                    if mode in ("increment","duration"):
                        table+=np.linspace(0.,delay,len(times))
                    if mode=="jitter":
                        table+=rng.uniform(-delay,delay,len(times))
                    if mode=="reverse_times":
                        table=table[::-1]
                    if np.any(np.diff(table)<=0):
                        rows.append(dict(case=name,duration_ms=length*1000,mode=mode,amount=val,output="INVALID_ORDER"))
                        continue
                    p=truth(np.r_[ref,table]-1)[0][:,:3]
                    mount=ORIGIN+np.array([delay if mode in ("mount_x","combined") else 0.,
                                            delay if mode=="mount_y" else 0.,0.])
                    rotation=transform(yaw=np.deg2rad(val if mode=="mount_yaw" else 1. if mode=="combined" else 0.))
                    e=evaluate_geometry(scan,pair(p[0],p[1:]),rotation,mount,PRIMARY)
                    rows.append(dict(case=name,duration_ms=length*1000,mode=mode,amount=val,**measure(e,physical,hits,PRIMARY)))
    write(out,"sensitivity",rows)


def benchmark(out):
    truth = constant(.65,.5)
    history,_ = replay(sensors(truth,5600))
    scan,times,_,_ = scan_record((Shape(1.,0.,.30),Shape(2.,.3,.28)),truth,4.7)
    ref = times[len(times)//2]
    delivery = times[-1]+.002
    rel,_,_,_,snap = causal_query(history,times,ref,delivery,.05)
    assert rel is not None
    single = production_history(snap.states)
    np.testing.assert_allclose(rel,pair(single.query(ref),np.array([single.query(t) for t in times])),atol=1e-11)
    timings = {}
    for i in range(65):
        last = perf_counter_ns()
        def tick(name):
            nonlocal last
            now = perf_counter_ns()
            if i>=5:
                timings.setdefault(name,[]).append((now-last)/1e6)
            last = now
        raw_started = perf_counter_ns()
        ev = inspect(scan,IDENTITY,ORIGIN,PRIMARY)
        Confirmation(PRIMARY).update(ev,4.7,delivery)
        if i>=5:
            timings.setdefault("full_uncorrected",[]).append((perf_counter_ns()-raw_started)/1e6)
        start = last = perf_counter_ns()
        t = timestamps(scan,4.7)
        tick("acquisition_timestamps")
        r,now,_,_,_ = causal_query(history,t,ref,delivery,.05,tick)
        ev = evaluate_geometry(scan,r,IDENTITY,ORIGIN,PRIMARY,timing=tick)
        Confirmation(PRIMARY).update(ev,ref,now)
        tick("confirmation")
        if i>=5:
            timings.setdefault("full_corrected",[]).append((perf_counter_ns()-start)/1e6)
        started = perf_counter_ns()
        pair(snap.query([ref])[0],snap.query(times))
        if i>=5:
            timings.setdefault("prepared_batch",[]).append((perf_counter_ns()-started)/1e6)
        if i<16:
            started=perf_counter_ns()
            individual=[]
            for t in times:
                p = single.between(min(ref,t),max(ref,t))
                individual.append(p if t>=ref else pair(p,np.zeros(3)))
            np.testing.assert_allclose(individual,rel,atol=1e-11)
            if i>=5:
                timings.setdefault("individual_450_relative",[]).append((perf_counter_ns()-started)/1e6)
    write(out,"performance",[dict(component=k,iterations=len(a),rays=len(times),valid_returns=len(ev.hit_indices),
                                 history_size=len(snap.states),mean_ms=np.mean(a),median_ms=np.median(a),
                                 p95_ms=np.percentile(a,95),max_ms=max(a)) for k,a in timings.items()])


def delivery_study(out):
    rows=[]
    for label,faults in (("nominal",()),("imu_late",(Fault("gyro_delay",3.3,5.5,.035),)),
                         ("wheel_loss",(Fault("wheel_missing",3.9,4.4,0.),))):
        data,truth=fixture("s_curve",5650,faults)
        history,_=replay(data)
        for duration in (.05,.08,.10,.12,.15):
            for start in (4.8,4.95,5.1,5.25,5.4):
                scan,times,_,_=scan_record((),truth,start,duration)
                ref = (times[0]+times[-1])/2
                for gap,budget in product((.002,.010,.025,.050),(.0,.020,.030)):
                    delivery=times[-1]+gap
                    _,retro,_,_,_=causal_query(history,times,ref,delivery,.10)
                    motion,now,missing,quality,h=causal_query(history,times,ref,delivery,budget)
                    rows.append(dict(case=label,duration_ms=duration*1000,start=start,delivery_delay_ms=gap*1000,
                                     budget_ms=budget*1000,additional_wait_ms=(now-delivery)*1000,
                                     ref_age_ms=(now-ref)*1000,first_bracket_query_s=retro,
                                     latest_source_s=h.time[-1] if h.states else None,
                                     complete=motion is not None,missing=missing,**quality))
    write(out,"delivery_sensitivity",rows)


def counterexamples(out):
    rows,rays = [],[]
    for case in ("stationary_bias","constant_arc"):
        if case=="stationary_bias":
            data,truth=fixture("stationary",5666,(Fault("gyro_step",2.7,5.4,.28),))
        else:
            truth=constant(.65,1.)
            data=sensors(truth,5667)
        timeline,_=replay(data)
        for start in (4.18,4.23,4.31):
            anchor=start+.05
            anchor_pose=truth(np.array([anchor-1]))[0][0,:3]
            shapes=(place(Shape(.9,.145,.05,.07),anchor_pose),)
            scan,time,_,world=scan_record(shapes,truth,start,phase=np.pi/2)
            physical,hits=reference_truth(shapes,world,anchor_pose)
            means=truth(time-1)[0][:,:3]
            oracle=pair(anchor_pose,means)
            estimate,_,_,flags,_=causal_query(timeline,time,anchor,time[-1]+.002,.05)
            for tag,motion in (("S1",np.zeros_like(oracle)),("S2",oracle),("S3",estimate)):
                if motion is None:
                    continue
                ev=evaluate_geometry(scan,motion,IDENTITY,ORIGIN,PRIMARY)
                rows.append(dict(case=case,start=start,method=tag,qualified=flags.get("D",False),
                                 **measure(ev,physical,hits,PRIMARY)))
                if start==4.18:
                    for i in range(0,len(time),15):
                        x,y,w=motion[i]
                        origin=np.array([x+.07822*np.cos(w),y+.07822*np.sin(w)])
                        angle=scan.angle_min+i*scan.angle_increment+w
                        end=origin+.30*np.array([np.cos(angle),np.sin(angle)])
                        rays.append(dict(case=case,method=tag,index=i,origin_x=origin[0],origin_y=origin[1],
                                         end_x=end[0],end_y=end[1]))
    write(out,"counterexamples",rows)
    write(out,"ray_origins",rays)
