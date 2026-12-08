"""Reproduce deterministic B3 geometry experiments and separate core timings."""

import argparse
from collections import Counter
import csv
from dataclasses import asdict, replace
from itertools import product
import json
from pathlib import Path
import platform
from time import perf_counter_ns

import numpy as np

from mct443s_navigation.core.obstacle import Config, Confirmation, Evidence, Scan, State, inspect
from mct443s_navigation.fixtures import lidar as b1_lidar
from mct443s_navigation.fixtures.obstacle_cases import BASIC, DEV, HELD, ORIGIN, Shape, clearance, sample

CFG = Config(no_return="inf")
IDENTITY = np.eye(3)
LENGTHS = (.02, .05, .10, .15, .20, .30)
DISTANCES = (.10, .25, .50, 1., 1.5, 2., 3., 4.)


def write(out, name, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (out / (name+".csv")).open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def transform(yaw=0., roll=0., pitch=0.):
    ca, sa = np.cos(yaw), np.sin(yaw)
    cb, sb = np.cos(pitch), np.sin(pitch)
    cc, sc = np.cos(roll), np.sin(roll)
    return (np.array([[ca,-sa,0], [sa,ca,0], [0,0,1]]) @
            np.array([[cb,0,sb], [0,1,0], [-sb,0,cb]]) @
            np.array([[1,0,0], [0,cc,-sc], [0,sc,cc]]))


def input_scan(sampled, **changes):
    a, ranges, _, _, dt = sampled
    return replace(Scan(ranges,a[0],a[-1],a[1]-a[0],.02,12.,.1,dt), **changes)


def relevant(points, config):
    # Evaluator uses independent analytic truth points, never detector flags.
    return (((points[:,0] >= config.front-1e-8) &
             (points[:,0] <= config.front+config.horizon+1e-8) &
             (points[:,1] >= config.right-config.right_margin-1e-8) &
             (points[:,1] <= config.left+config.left_margin+1e-8)) |
            ((points[:,0] >= config.rear-1e-8) & (points[:,0] <= config.front+1e-8) &
             (points[:,1] >= config.right-1e-8) & (points[:,1] <= config.left+1e-8)))


def repeated(evidence, config, count=5):
    machine = Confirmation(config)
    return [machine.update(evidence, 1+.1*i, 1+.1*i) for i in range(count)]


def metrics(name, shapes, sampled, cfg=CFG, *, group="", rotation=IDENTITY, origin=ORIGIN, input_changes=None,
            expected_unknown=False):
    scan = input_scan(sampled, **(input_changes or {}))
    ev = inspect(scan, rotation, origin, cfg)
    results = repeated(ev, cfg)
    stable = results[-1]
    physical = clearance(shapes, cfg.front, cfg.right-cfg.right_margin, cfg.left+cfg.left_margin, cfg.horizon)
    truth = "BLOCKED" if physical is not None else ("UNKNOWN" if expected_unknown else "CLEAR")
    _, ranges, labels, points, _ = sampled
    eligible = relevant(points, cfg) & np.isfinite(ranges)
    observed = points[eligible]
    sampled_clearance = max(0., float(observed[:,0].min())-cfg.front) if len(observed) else None
    # Compare actual ray positions with the same indices in the independent world cast.
    ray_errors = []
    if ev.points is not None:
        for idx, point in zip(ev.hit_indices, ev.points):
            if idx < len(points) and np.isfinite(points[idx]).all():
                ray_errors.append(float(np.linalg.norm(points[idx]-point[:2])))
    fragments = Counter()
    merged = 0
    centroid_errors = []
    for cluster in ev.clusters:
        ids = np.asarray(cluster.indices)
        unique = set(labels[ids]) - {-1}
        fragments.update(unique)
        merged += len(unique)>1
        if len(unique)==1 and np.isfinite(points[ids]).all():
            centroid_errors.append(float(np.linalg.norm(points[ids].mean(axis=0)-cluster.center[:2])))
    x0,x1,y0,y1 = cfg.corridor
    return dict(case=name, group=group, truth=truth, instantaneous=ev.state.name, final=stable.state.name,
                reason=ev.reason, physical_clearance_m=physical, sampled_clearance_m=sampled_clearance,
                clearance_m=stable.clearance if stable.distance_valid else None,
                physical_error_m=abs(stable.clearance-physical) if stable.distance_valid and physical is not None else None,
                sampled_error_m=abs(stable.clearance-sampled_clearance)
                if stable.distance_valid and sampled_clearance is not None else None,
                max_ray_position_error_m=max(ray_errors,default=None),
                max_centroid_error_m=max(centroid_errors,default=None),
                support_rays=int(eligible.sum()), strong_relevant=sum(c.strong and c.surface is not None for c in ev.clusters),
                weak_relevant=sum(not c.strong and c.surface is not None for c in ev.clusters),
                clusters=len(ev.clusters), fragment_excess=sum(max(0,n-1) for n in fragments.values()),
                merged_clusters=merged, unsampled_shapes=len(shapes)-len(set(labels)-{-1}),
                min_coverage=min(ev.coverage,default=0.),
                unknown_gap_deg=np.rad2deg(ev.unknown_gap_rad), overlap=stable.overlap,
                centroid_relevant=any(x0<=c.center[0]<=x1 and y0<=c.center[1]<=y1 for c in ev.clusters),
                bbox_relevant=any(c.bounds[1]>=x0 and c.bounds[0]<=x1 and c.bounds[3]>=y0 and
                                  c.bounds[2]<=y1 for c in ev.clusters),
                first_blocked_scan=next((i+1 for i,r in enumerate(results) if r.state==State.BLOCKED),None))


def cluster_candidates():
    yield from ((f"fixed_{gap:.2f}", replace(CFG,gap_mode="fixed",fixed_gap=gap))
                for gap in (.02,.04,.06,.08,.10))
    yield from ((f"range_{base:.2f}_{scale:.1f}",replace(CFG,gap_base=base,gap_scale=scale))
                for base,scale in product((.01,.02,.03),(1.,1.5,2.)))


def cluster_summary(rows):
    return [dict(method=key, blocked=sum(r["truth"]=="BLOCKED" and r["final"]=="BLOCKED" for r in group),
                 false_clear=sum(r["truth"]=="BLOCKED" and r["final"]=="CLEAR" for r in group),
                 false_blocked=sum(r["truth"]!="BLOCKED" and r["final"]=="BLOCKED" for r in group),
                 fragments=sum(r["fragment_excess"] for r in group),
                 merges=sum(r["merged_clusters"] for r in group))
            for key,_ in cluster_candidates() for group in [[r for r in rows if r["method"]==key]]]


def clusters_experiment():
    rows = []
    candidates = dict(cluster_candidates())
    for name,shapes in DEV.items():
        sampled = sample(shapes, offset=.001, noise_mm=5, seed=443, partial=name=="partial",
                         missing=(225,226) if name=="broken_wall" else ())
        rows.extend(dict(method=key,**metrics(name,shapes,sampled,cfg,group="development"))
                    for key,cfg in candidates.items())
    scores = cluster_summary(rows)
    best = min(scores, key=lambda row: (row["false_clear"], -row["blocked"], row["false_blocked"],
                                       row["merges"], row["fragments"]))
    if candidates[best["method"]] != CFG:
        raise ValueError("Frozen runtime settings differ from the development-grid selection")
    for name,shapes in HELD.items():
        sampled = sample(shapes, offset=-.001, noise_mm=5, seed=721,
                         missing=(233,) if name=="held_oblique" else ())
        rows.append(dict(method="selected",**metrics(name,shapes,sampled,CFG,group="held_out")))
    return rows, scores


def temporal():
    cases = {
        "clear_start": ["clear"]*5,
        "strong_appearance": ["clear"]*3+["ahead"]*2,
        "weak_persistent": ["clear"]*3+["weak"]*4,
        "single_spike": ["clear"]*3+["weak"]+["clear"]*3,
        "intermittent": ["weak","invalid","weak","clear","weak"],
        "release": ["ahead"]*2+["clear"]*6,
        "interruption": ["ahead","invalid","clear","clear","clear"],
        "temporary_gap": ["weak","gap","weak","weak"],
        "duplicates": ["weak","duplicate","reordered","weak"],
        "future_stamp": ["ahead","future","clear","clear","clear"],
        "stale": ["ahead","stale","clear","clear","clear"],
        "reset": ["ahead","reset","clear","clear","clear"],
        "moving_weak": ["weak","shifted","weak"],
    }
    scenes={}
    for name in ("clear","ahead","weak","shifted","invalid"):
        a=sample(BASIC.get(name,()))
        if name in ("weak","shifted"):
            a[1][225] = .8 if name=="weak" else 1.1
        if name=="invalid":
            a[1][220:230] = np.nan
        scenes[name]=inspect(input_scan(a),IDENTITY,ORIGIN,CFG)
    rows=[]
    for weak,clear in product((1,2,3),(1,2,3,5)):
        cfg=replace(CFG,weak_scans=weak,clear_scans=clear)
        for name,sequence in cases.items():
            state=Confirmation(cfg)
            stamp=1.
            rows.append(dict(case=name, weak_scans=weak, clear_scans=clear, index=-1,
                             time_s=stamp, input="startup", published="UNKNOWN", distance_valid=False))
            for index,item in enumerate(sequence):
                stamp+=.1 if item!="gap" else .35
                if item=="reset":
                    state.reset()
                    stamp=.2
                    value=None
                elif item in ("duplicate","reordered"):
                    d=0. if item=="duplicate" else .05
                    value=state.update(scenes["weak"],state.stamp-d,stamp)
                elif item in ("stale","future"):
                    now=stamp+.5 if item=="stale" else stamp-.1
                    value=state.update(scenes["ahead"],stamp,now)
                elif item=="gap":
                    value=state.update(scenes["weak"],stamp-.32,stamp)
                else:
                    value=state.update(scenes[item],stamp,stamp)
                rows.append(dict(case=name,weak_scans=weak,clear_scans=clear,index=index,time_s=round(stamp,3),
                                 input=item,published="ignored" if value is None else value.state.name,
                                 distance_valid=False if value is None else value.distance_valid))
    return rows


def run(out):
    out.mkdir(parents=True,exist_ok=True)
    basic=[metrics(name,shapes,sample(shapes),group="basic") for name,shapes in BASIC.items()]
    shifted=ORIGIN+np.array([0.,.04,0.])
    shapes=BASIC["ahead"]
    basic.append(metrics("yaw_and_lateral_mount",shapes,sample(shapes,origin=shifted,yaw=.35),
                         rotation=transform(.35),origin=shifted,group="basic"))
    for name in ("clear","ahead","beside","multiple","invalid","spike"):
        angles, ranges, truth = b1_lidar.scan(name)
        shapes=tuple(Shape(x,y,2*r) for x,y,r in truth["circles"])
        shell=sample(shapes)
        packet=(angles,ranges,*shell[2:])
        basic.append(metrics("b1_"+name,shapes,packet,group="b1_fixture"))
    corner=(Shape(4.18,.19,.025,.46,-np.pi/4),)
    basic.append(metrics("bbox_corner",corner,sample(corner),group="basic"))
    write(out,"basic",basic)
    optical_truth=[]
    for name in ("occluded","touch","intrusion"):
        shapes=BASIC[name]
        packet=sample(shapes)
        for index,shape in enumerate(shapes):
            alone=sample((shape,))
            visible=packet[2]==index
            optical_truth.append(dict(case=name,shape_index=index,physical_clearance_m=clearance((shape,)),
                isolated_surface_rays=int((alone[2]==0).sum()), visible_surface_rays=int(visible.sum()),
                visible_corridor_rays=int((relevant(packet[3],CFG)&visible).sum()),
                fully_occluded=bool(not visible.any() and (alone[2]==0).any())))
    write(out,"visibility_truth",optical_truth)

    envelope=[]
    for width,distance,alignment in product(LENGTHS,DISTANCES,(-.42,-.21,0.,.21,.42)):
        shape=Shape(.15+distance+.03,0.,width,.06)
        row=metrics("rectangle",(shape,),sample((shape,),offset=alignment*2*np.pi/450))
        row.update(width_m=width,distance_m=distance,subray_alignment=alignment,
                   angular_width_rad=2*np.arctan(width/(2*(distance+.15-ORIGIN[0]))))
        envelope.append(row)
    write(out,"envelope",envelope)

    bounds=[]
    for margin,side,delta,kind in product((0.,.02,.04,.06),(-1,1),
                                         (-.03,-.02,-.01,-.005,0,.005,.01,.02,.03),("circle","rectangle")):
        cfg=replace(CFG,left_margin=margin,right_margin=margin)
        edge=.115+margin
        rotation=.48
        half=.075 if kind=="circle" else (.075*np.cos(rotation)+.05*np.sin(rotation))
        shape=Shape(1.2,side*(edge+half+delta),.15,0. if kind=="circle" else .1,side*rotation)
        bounds.append(dict(margin_m=margin,side=side,offset_m=delta,shape=kind,
                           **metrics("boundary",(shape,),sample((shape,)),cfg)))
    write(out,"boundary",bounds)

    clustering, scores=clusters_experiment()
    write(out,"clustering",clustering)

    noise=[]
    for name,sd,seed in product(("clear","ahead","beside","intrusion"),(0,5,10,20,30),(443,701,773)):
        shapes=BASIC[name]
        noise.append(dict(noise_mm=sd,seed=seed,**metrics(name,shapes,sample(shapes,noise_mm=sd,seed=seed))))
    for kind in ("nan","negative_inf","too_far","negative","zero","max_range","missing_sector","rear_only",
                 "spike","multiple_spikes","occluding_weak","empty","bad_metadata","mixed"):
        a=sample(())
        r=a[1].copy()
        changes={}
        if kind in ("nan","negative_inf","too_far","negative","zero","max_range"):
            invalid={"nan":np.nan,"negative_inf":-np.inf,"too_far":15.,"negative":-1.,"zero":0.,"max_range":12.}
            r[225]=invalid[kind]
        elif kind=="missing_sector":
            r[216:235]=np.nan
        elif kind=="rear_only":
            a=(a[0][:100],r[:100],a[2][:100],a[3][:100],a[4])
            r=a[1]
        elif kind in ("spike","multiple_spikes","occluding_weak"):
            r[225]=.65
            if kind=="multiple_spikes":
                r[[210,245]]=[.45,.4]
        elif kind=="empty":
            changes={"ranges":[]}
        elif kind=="bad_metadata":
            changes={"angle_max":4.3}
        else:
            r[220:226]=[np.nan,-np.inf,0.,99.,.3,np.nan]
        a=(a[0],r,*a[2:])
        for mode in ("inf","unknown","inf_or_max"):
            noise.append(dict(no_return=mode,**metrics(kind,(),a,replace(CFG,no_return=mode),
                              input_changes=changes,expected_unknown=(kind not in ("spike","multiple_spikes") and
                                                     not (kind=="max_range" and mode=="inf_or_max")))))
    for fraction,gap in product((.80,.95,1.),(0.,np.deg2rad(.81),np.deg2rad(2.))):
        for name,missing in (("clear",()),("one_missing",(225,)),("sector_missing",tuple(range(215,236)))):
            cfg=replace(CFG,coverage_fraction=fraction,unknown_gap_rad=gap)
            noise.append(dict(coverage_fraction=fraction,gap_limit_deg=np.rad2deg(gap),
                              **metrics(name,(),sample((),missing=missing),cfg,
                                        expected_unknown=bool(missing))))
    side=(Shape(.14,.128,.012),)
    noise.append(metrics("external_occluder",side,sample(side),expected_unknown=True))
    write(out,"noise_coverage",noise)

    support=[]
    for threshold in range(1,6):
        cfg=replace(CFG,strong_points=threshold)
        for width,distance in product(LENGTHS,DISTANCES):
            shapes=(Shape(.18+distance,0.,width,.06),)
            support.append(dict(strong_points=threshold,width_m=width,distance_m=distance,
                                **metrics("support",shapes,sample(shapes,offset=.003),cfg)))
        a=sample(())
        a[1][225]=.45
        support.append(dict(strong_points=threshold,**metrics("isolated_spike",(),a,cfg)))
        a[1][226]=.45
        support.append(dict(strong_points=threshold,**metrics("adjacent_pair_noise",(),a,cfg)))
    write(out,"support",support)
    write(out,"temporal",temporal())

    calibration=[]
    poses=[("x_mm",v) for v in (-20,-10,-5,0,5,10,20)]
    poses += [("y_mm",v) for v in (-20,-10,-5,5,10,20)]
    poses += [(axis,v) for axis,values in (("yaw_deg",(-2,-1,-.5,.5,1,2)),
                                          ("roll_deg",(-2,2)),("pitch_deg",(-2,2))) for v in values]
    for name,(axis,value) in product(("ahead","intrusion","touch","horizon_near"),poses):
        delta=np.array([value/1000 if axis=="x_mm" else 0.,
                        value/1000 if axis=="y_mm" else 0.,0.])
        orientation=transform(**{k:np.deg2rad(value) if axis==k+"_deg" else 0.
                                 for k in ("yaw","roll","pitch")})
        shapes=BASIC[name]
        calibration.append(dict(factor=axis,delta=value,**metrics(name,shapes,sample(shapes),
                                rotation=orientation,origin=ORIGIN+delta)))
    write(out,"calibration",calibration)
    motion=[]
    rates=[(v,0.) for v in (0,.25,.5,.65,1.)]+[(0.,w) for w in (-1.,-.5,-.25,.25,.5,1.)]+[
        (.65,-.5),(.65,.5),(1.,1.)]
    for name,(v,w) in product(("ahead","intrusion","oblique"),rates):
        shapes=BASIC[name]
        motion.append(dict(speed_mps=v,yaw_radps=w,**metrics(name,shapes,sample(shapes,speed=v,yaw_rate=w))))
    write(out,"motion",motion)

    clean=basic+envelope+bounds+[r for r in clustering if r["group"]=="held_out"]
    unknown_checks = [r for r in noise if r.get("no_return")=="inf" and r["case"] in
                      ("nan","negative_inf","too_far","negative","zero","max_range","missing_sector",
                       "rear_only","empty","bad_metadata")]
    unknown_checks.extend(r for r in noise if r["case"]=="external_occluder")
    clean += unknown_checks
    confusion=[dict(truth=x,output=y,count=sum(r["truth"]==x and r["final"]==y for r in clean))
               for x,y in product(("CLEAR","BLOCKED","UNKNOWN"),repeat=2)]
    write(out,"confusion",confusion)
    write(out,"development_summary",scores)
    timing(out)
    (out/"configuration.json").write_text(json.dumps(dict(core=asdict(Config()), synthetic_override="inf",
        rig="B1 nominal LD06", baseline="714a785da84868aa21f55e61ef798c1ee582781b", repetitions=40,
        environment=platform.platform(),python=platform.python_version(),numpy=np.__version__),indent=2)+"\n")
    from figures import render
    render(out,basic,envelope,bounds,clustering,noise,calibration,motion)


def timing(out):
    scans=[input_scan(sample(shapes)) for shapes in BASIC.values()]
    for _ in range(2):
        for scan in scans:
            inspect(scan,IDENTITY,ORIGIN,CFG)
    rows=[]
    for _ in range(40):
        for name,scan in zip(BASIC,scans):
            t=perf_counter_ns()
            inspect(scan,IDENTITY,ORIGIN,CFG)
            rows.append(dict(case=name,core_ms=(perf_counter_ns()-t)/1e6))
    write(out,"timing",rows)
    inputs = [input_scan(sample(shapes, noise_mm=5, seed=443)) for shapes in DEV.values()]
    comparisons = []
    for name, config in cluster_candidates():
        for scan in inputs:
            inspect(scan, IDENTITY, ORIGIN, config)
        elapsed = []
        for _ in range(20):
            for scan in inputs:
                start = perf_counter_ns()
                inspect(scan, IDENTITY, ORIGIN, config)
                elapsed.append((perf_counter_ns()-start)/1e6)
        comparisons.append(dict(method=name, samples=len(elapsed), mean_ms=np.mean(elapsed),
                                median_ms=np.median(elapsed), p95_ms=np.percentile(elapsed,95),
                                maximum_ms=max(elapsed)))
    write(out,"clustering_timing",comparisons)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=Path(__file__).parent/"results")
    run(parser.parse_args().out)
