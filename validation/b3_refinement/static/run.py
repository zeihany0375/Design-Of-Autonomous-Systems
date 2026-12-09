"""Reproduce the archived matrix and compare static uncertainty treatments."""

import argparse
from collections import Counter
import csv
from dataclasses import asdict, dataclass, replace
import json
from itertools import product
from pathlib import Path
import platform
from time import perf_counter_ns

import numpy as np

from validation.b3 import run as b3
from validation.b3_refinement.static.models import ErrorBound, Segment, examine, point_bounds, resolution
from mct443s_navigation.core.obstacle import Confirmation, State
from mct443s_navigation.fixtures import lidar
from mct443s_navigation.fixtures.obstacle_cases import BASIC, HELD, ORIGIN, Shape, clearance, sample

CFG=b3.CFG
IDENTITY=np.eye(3)
HERE=Path(__file__).parent
WIDTHS=(.01,.02,.03,.04,.05,.075,.10,.20)
DISTANCES=b3.DISTANCES
STEPS=(.4,.6,.8,1.,1.2)


@dataclass
class Case:
    name: str
    shapes: tuple
    sampled: tuple
    config: object = CFG
    unknown: bool = False
    scan_patch: dict | None = None


def archived_cases():
    for name,shapes in BASIC.items():
        yield Case("basic/"+name,shapes,sample(shapes))
    shifted=ORIGIN+[0.,.04,0.]
    yield Case("basic/yaw_and_lateral_mount",BASIC["ahead"],sample(BASIC["ahead"],origin=shifted,yaw=.35))
    for name in ("clear","ahead","beside","multiple","invalid","spike"):
        a,r,t=lidar.scan(name)
        shapes=tuple(Shape(x,y,2*rad) for x,y,rad in t["circles"])
        yield Case("B1/"+name,shapes,(a,r,*sample(shapes)[2:]))
    shapes=(Shape(4.18,.19,.025,.46,-np.pi/4),)
    yield Case("basic/bbox_corner",shapes,sample(shapes))
    for w,d,align in product(b3.LENGTHS,DISTANCES,(-.42,-.21,0.,.21,.42)):
        shapes=(Shape(.18+d,0.,w,.06),)
        yield Case(f"envelope/{w}/{d}/{align}",shapes,sample(shapes,offset=align*2*np.pi/450))
    for m,side,delta,kind in product((0.,.02,.04,.06),(-1,1),
                                     (-.03,-.02,-.01,-.005,0,.005,.01,.02,.03),("circle","rectangle")):
        cfg=replace(CFG,left_margin=m,right_margin=m)
        a=.48
        half=.075 if kind=="circle" else (.075*np.cos(a)+.05*np.sin(a))
        shape=Shape(1.2,side*(.115+m+half+delta),.15,0. if kind=="circle" else .1,side*a)
        yield Case(f"boundary/{kind}/{m}/{side}/{delta}",(shape,),sample((shape,)),cfg)
    for name,shapes in HELD.items():
        yield Case("holdout/"+name,shapes,sample(shapes,offset=-.001,noise_mm=5,seed=721,
                                                missing=(233,) if name=="held_oblique" else ()))
    for name,value in (("nan",np.nan),("negative_inf",-np.inf),("too_far",15.),("negative",-1.),
                       ("zero",0.),("max_range",12.),("missing_sector",None),("rear_only",None),
                       ("empty",None),("bad_metadata",None)):
        a,r,labels,points,dt=sample(())
        patch={}
        if name=="missing_sector":
            r[216:235]=np.nan
        elif name=="rear_only":
            a,r,labels,points=(v[:100] for v in (a,r,labels,points))
        elif name=="empty":
            patch=dict(ranges=[])
        elif name=="bad_metadata":
            patch=dict(angle_max=4.3)
        else:
            r[225]=value
        yield Case("invalid/"+name,(),(a,r,labels,points,dt), unknown=True,scan_patch=patch)
    side=(Shape(.14,.128,.012),)
    yield Case("invalid/external_occluder",side,sample(side),unknown=True)


def model(case):
    if case.name=="basic/yaw_and_lateral_mount":
        return b3.transform(.35),ORIGIN+[0.,.04,0.]
    return IDENTITY,ORIGIN


def evaluate(case, name, segment=None, errors=None, perturb=None):
    cfg=case.config
    scan=b3.input_scan(case.sampled,**(case.scan_patch or {}))
    rotation,origin=model(case)
    if perturb:
        range_m,translation_m,yaw_rad=perturb
        ranges=np.asarray(scan.ranges,dtype=float).copy()
        ranges[np.isfinite(ranges)]+=range_m
        scan=replace(scan,ranges=ranges)
        origin=origin+[0.,translation_m,0.]
        rotation=b3.transform(yaw_rad)@rotation
    evidence,inferred,lower,possible=examine(scan,rotation,origin,cfg,segment,errors)
    result=b3.repeated(evidence,cfg)
    last=result[-1]
    actual=clearance(case.shapes,cfg.front,cfg.right-cfg.right_margin,cfg.left+cfg.left_margin,cfg.horizon)
    _,ranges,labels,points,_=case.sampled
    mask=b3.relevant(points,cfg) & np.isfinite(ranges)
    # A completely unsampled blocker can share a scan with an unrelated visible object.
    blocking=[i for i,s in enumerate(case.shapes)
              if clearance((s,),cfg.front,cfg.right-cfg.right_margin,cfg.left+cfg.left_margin,cfg.horizon) is not None]
    blocking_sampled=int(np.sum(mask & np.isin(labels,blocking)))
    any_blocker_hits=int(np.isin(labels,blocking).sum())
    inferred_distance=(last.surface is not None and any(last.surface==s[0] for s in inferred))
    observed=last.clearance if last.distance_valid else None
    first=next((i for i,r in enumerate(result) if r.state==State.BLOCKED),None)
    return dict(case=case.name,method=name,truth="BLOCKED" if actual is not None else
                ("UNKNOWN" if case.unknown else "CLEAR"),instantaneous=evidence.state.name,
                final=last.state.name,blocking_sampled=blocking_sampled,blocking_hits=any_blocker_hits,
                physical_clearance_m=actual, clearance_m=observed,
                error_m=abs(observed-actual) if actual is not None and observed is not None else None,
                source=("supported_segment" if inferred_distance else "measured_point") if observed is not None else "",
                lower_bound_m=lower,possible=possible is not None,inferred_count=len(inferred),
                support_delay_s=first*.1 if first is not None else None,
                ray_spacing_far_m=resolution(scan,origin,cfg)[-1] if evidence.coverage else None)


def matrix(rows):
    states=("CLEAR","BLOCKED","UNKNOWN")
    return [dict(truth=a,output=b,count=sum(x["truth"]==a and x["final"]==b for x in rows))
            for a,b in product(states,repeat=2)]


def counts(rows):
    n=lambda truth,result:sum(r["truth"]==truth and r["final"]==result for r in rows)
    block=sum(r["truth"]=="BLOCKED" for r in rows)
    clear=sum(r["truth"]=="CLEAR" for r in rows)
    accuracy=[r["error_m"] for r in rows if r["error_m"] is not None]
    delays=[r["support_delay_s"] for r in rows if r["truth"]=="BLOCKED" and r["support_delay_s"] is not None]
    return dict(physical_blocking=block,sampled_blocking=sum(r["blocking_sampled"]>0 for r in rows),
                true_blocked=n("BLOCKED","BLOCKED"), false_clear=n("BLOCKED","CLEAR"),
                false_blocked=n("CLEAR","BLOCKED")+n("UNKNOWN","BLOCKED"),unknown=sum(r["final"]=="UNKNOWN" for r in rows),
                correct_clear=n("CLEAR","CLEAR"),clear_denominator=clear,
                blocking_recall=n("BLOCKED","BLOCKED")/block if block else None,
                clear_availability=n("CLEAR","CLEAR")/clear if clear else None,
                max_error_m=max(accuracy,default=None),rms_error_m=float(np.sqrt(np.mean(np.square(accuracy)))) if accuracy else None,
                max_confirmation_s=max(delays,default=None))


def development(split):
    if split=="development":
        specs=((.8,.232,.16,0.), (1.18,-.209,.13,0.), (2.2,.20,.12,.43),
               (3.8,.190,.08,-.6), (1.1,.5,.24,0.), (4.18,.19,.025,-np.pi/4),
               (.15,.12,.06,.25), (2.7,0,.035,0.))
        seed,offset=331,.002
    else:
        specs=((.93,-.218,.16,0.),(1.27,.216,.12,0.),(2.44,-.197,.11,-.51),
               (3.92,.201,.102,.67),(.88,-.39,.17,0.),(4.19,.185,.03,-.7),
               (.153,-.113,.05,.32),(3.16,.012,.027,0.))
        seed,offset=981,-.003
    cases=[]
    for i,(x,y,w,angle) in enumerate(specs):
        shapes=(Shape(x,y,w,.46 if i==5 else (.09 if angle else 0.),angle),)
        if i==3:
            shapes+=(Shape(x+.11,y-.22,.045,.04),)
        cases.append(Case(f"{split}/{i}",shapes,sample(shapes,offset=offset,noise_mm=3,seed=seed+i)))
    cases.append(Case(split+"/empty",(),sample((),offset=offset)))
    return cases


def envelope():
    rows=[]
    for step,w,d,phase,shape in product(STEPS,WIDTHS,DISTANCES,(-.4,-.2,0.,.2,.4),
                                       ("rectangle","circle","oblique","intrusion")):
        n=round(360/step)
        angle=.54 if shape=="oblique" else 0.
        depth=0. if shape in ("circle","intrusion") else .06
        x=.15+d+ (w/2 if not depth else (depth*np.cos(angle)+w*np.sin(angle))/2)
        y=.155+w/2-.008 if shape=="intrusion" else 0.
        shapes=(Shape(x,y,w,depth,angle),)
        case=Case("sampling",shapes,sample(shapes,count=n,offset=phase*2*np.pi/n))
        row=evaluate(case,"baseline")
        r=.15+d-ORIGIN[0]
        row.update(step_deg=step,width_m=w,requested_clearance_m=d,phase=phase,shape=shape,
                   completely_unsampled=row["truth"]=="BLOCKED" and not row["blocking_hits"],
                   outside_only=row["blocking_hits"]>0 and not row["blocking_sampled"],
                   theoretical_support=2*np.arctan(w/(2*r))/(2*np.pi/n),
                   theoretical_spacing_m=2*r*np.sin(np.pi/n))
        rows.append(row)
    return rows


def perturbations():
    zero=(0.,0.,0.)
    terms=[("range",i/1000,0.,0.) for i in (0,5,10,20,30)]
    terms += [("translation",0.,i/1000,0.) for i in (5,10,20)]
    terms += [("yaw",0.,0.,np.deg2rad(i)) for i in (.25,.5,1.,2.)]
    terms += [("combined",.010,.005,np.deg2rad(.5)),("beam_only",*zero)]
    rows=[]
    for case,(factor,r,t,y),sign in product(development("held_out"),terms,(-1,1)):
        for mode in ("baseline","isotropic","directional"):
            errors=ErrorBound(mode,r,t,y,np.deg2rad(.1) if factor=="beam_only" else 0.) if mode!="baseline" else None
            perturb=tuple(sign*v for v in (r,t,y))
            row=evaluate(case,mode,errors=errors,perturb=perturb)
            scan=b3.input_scan(case.sampled)
            if errors:
                # The perturbation leaves ray identities fixed. Verify that the returned
                # sample coordinates at their true unperturbed pose lie inside the bound.
                _,rr,_,truth,_=case.sampled
                idx=np.flatnonzero(np.isfinite(rr))
                angles=scan.angle_min+idx*scan.angle_increment+perturb[2]
                origin=ORIGIN+[0.,perturb[1],0.]
                measured=origin[:2]+np.column_stack((np.cos(angles),np.sin(angles)))*(rr[idx]+perturb[0])[:,None]
                half=point_bounds(measured,origin,errors)
                outside=int((np.abs(truth[idx]-measured)>half+1e-8).any(axis=1).sum())
                nominal_angle=angles-perturb[2]
                nominal=ORIGIN[:2]+np.column_stack((np.cos(nominal_angle),np.sin(nominal_angle)))*rr[idx,None]
                nominal_outside=int((np.abs(nominal-measured)>half+1e-8).any(axis=1).sum())
            else:
                outside=nominal_outside=None
            rows.append(dict(factor=factor,range_mm=sign*r*1000,translation_mm=sign*t*1000,
                             yaw_deg=sign*np.rad2deg(y),beam_bound_deg=.1 if factor=="beam_only" else 0.,
                             true_sample_outside_bound=outside,nominal_sample_outside_bound=nominal_outside,**row))
    return rows


def run(out):
    out.mkdir(parents=True,exist_ok=True)
    archive=list(archived_cases())
    baseline=[evaluate(c,"baseline") for c in archive]
    expected=Path(b3.__file__).parent/"results/confusion.csv"
    with expected.open() as file:
        target=[dict(row,count=int(row["count"])) for row in csv.DictReader(file)]
    assert matrix(baseline)==target, "Archived B3 confusion matrix did not reproduce"
    b3.write(out,"baseline_confusion",target)
    dev=development("development")
    tuning=[]
    candidate_options={}
    for length,jump in product((.05,.09,.14),(.025,.055)):
        name=f"segment_{length}_{jump}"
        options=Segment(length,jump)
        candidate_options[name]=options
        tuning.append(dict(method=name,**counts([evaluate(c,name,options) for c in dev])))
    for mode,r,t,y in product(("isotropic","directional"),(.005,.010),(.005,),(.25,.5)):
        name=f"{mode}_{r}_{t}_{y}"
        options=ErrorBound(mode,r,t,np.deg2rad(y),np.deg2rad(.1))
        candidate_options[name]=options
        tuning.append(dict(method=name,**counts([evaluate(c,name,errors=options) for c in dev])))
    def rank(r):
        return r["false_blocked"],r["false_clear"],-r["true_blocked"],-r["correct_clear"],r["unknown"]
    best_segment=min((r for r in tuning if r["method"].startswith("segment")),key=rank)
    best_error=min((r for r in tuning if not r["method"].startswith("segment")),key=rank)
    segment=candidate_options[best_segment["method"]]
    errors=candidate_options[best_error["method"]]
    configs=(("baseline",None,None),("segments",segment,None),("uncertainty",None,errors),
             ("combined",segment,errors))
    b3.write(out,"tuning",tuning)
    comparison=[]
    summaries=[]
    matrices=[]
    failures=[]
    for split, cases in (("archive",archive),("development",dev),("held_out",development("held_out"))):
        for label,s,e in configs:
            rows=[dict(split=split,**evaluate(c,label,s,e)) for c in cases]
            comparison.extend(rows)
            summaries.append(dict(split=split,method=label,**counts(rows)))
            matrices.extend(dict(split=split,method=label,**row) for row in matrix(rows))
            if split=="archive":
                for original,row in zip(baseline,rows):
                    if original["truth"]=="BLOCKED" and original["final"]=="CLEAR":
                        failures.append(dict(case=row["case"],method=label,output=row["final"],
                                             category=("outside_only" if row["blocking_hits"]
                                                       else "completely_unsampled"),
                                             inferred_count=row["inferred_count"],possible=row["possible"]))
    b3.write(out,"comparison",comparison)
    b3.write(out,"summary",summaries)
    b3.write(out,"confusion",matrices)
    b3.write(out,"archived_false_clear",failures)
    missed = [case for case,row in zip(archive,baseline)
              if row["truth"]=="BLOCKED" and row["final"]=="CLEAR"]
    b3.write(out,"segment_archive_grid",[
        dict(max_length_m=length,max_range_jump_m=jump,**evaluate(case,"segments",Segment(length,jump)))
        for length,jump in product((.05,.09,.14),(.025,.055)) for case in missed])
    segment_scenes = {
        "curved_tangency": BASIC["touch"],
        "concave_corner": (Shape(4.12,.18,.02,.14), Shape(4.19,.14,.10,.02),
                           Shape(4.185,.17,.02,.03)),
        "separated_corner_faces": (Shape(4.12,.171,.015,.035), Shape(4.17,.135,.022,.014)),
        "occluded": BASIC["occluded"],
    }
    b3.write(out,"segment_diagnostics",[
        dict(max_length_m=length,max_range_jump_m=jump,**evaluate(
            Case(name,shapes,sample(shapes)), "segments", Segment(length,jump)))
        for length,jump in product((.05,.09,.14),(.025,.055))
        for name,shapes in segment_scenes.items()])
    rows=envelope()
    b3.write(out,"sampling",rows)
    b3.write(out,"envelope_summary",[
        dict(step_deg=step,distance_m=d,shape=shape,
             min_persistent_width_m=min((w for w in WIDTHS if all(r["final"]=="BLOCKED" for r in selected
                                          if r["width_m"]==w)),default=None),
             min_immediate_width_m=min((w for w in WIDTHS if all(r["instantaneous"]=="BLOCKED" for r in selected
                                         if r["width_m"]==w)),default=None))
        for step,d,shape in product(STEPS,DISTANCES,("rectangle","circle","oblique","intrusion"))
        for selected in [[r for r in rows if r["step_deg"]==step and r["requested_clearance_m"]==d and r["shape"]==shape]]])
    domains=[]
    for width in (.025,.05,.075,.10,.20):
        for label,s,e in configs:
            clr=[r for r in comparison if r["split"]=="archive" and r["method"]==label
                 and r["truth"]=="CLEAR"]
            domains.append(dict(width_m=width,method=label,archive_clear=len(clr),
                                adequate_clear=sum(r["final"]=="CLEAR" and r["ray_spacing_far_m"] is not None
                                                  and r["ray_spacing_far_m"]<=width for r in clr)))
    b3.write(out,"resolution_adequacy",domains)
    perturbed=perturbations()
    b3.write(out,"perturbations",perturbed)
    timing(out,archive,configs)
    (out/"configuration.json").write_text(json.dumps(dict(reviewed_commit="b85fab4e42d81c0a14eaf936474d92a1d9d0613b",
          baseline=asdict(CFG),selected_segment=asdict(segment),selected_uncertainty=asdict(errors),
          steps_deg=STEPS,widths_m=WIDTHS,distances_m=DISTANCES,platform=platform.platform(),
          python=platform.python_version(),numpy=np.__version__),indent=2)+"\n")
    from validation.b3_refinement.static.figures import render
    render(out,rows,failures,summaries,comparison,perturbed,errors,segment)


def timing(out,archive,configs):
    sample_cases=[c for c in archive if c.name.startswith(("basic/","holdout/"))]
    inputs=[(b3.input_scan(c.sampled),*model(c),c.config) for c in sample_cases]
    rows=[]
    for label,s,e in configs:
        for scan,rotation,origin,config in inputs:
            examine(scan,rotation,origin,config,s,e)
        times=[]
        for _ in range(15):
            for scan,rotation,origin,config in inputs:
                start=perf_counter_ns()
                examine(scan,rotation,origin,config,s,e)
                times.append((perf_counter_ns()-start)/1e6)
        rows.append(dict(method=label,calls=len(times),mean_ms=np.mean(times),median_ms=np.median(times),
                         p95_ms=np.percentile(times,95),max_ms=max(times)))
    for row in rows:
        row["p95_increment_vs_baseline_ms"]=row["p95_ms"]-rows[0]["p95_ms"]
    b3.write(out,"timing",rows)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=HERE/"results")
    run(parser.parse_args().out)
