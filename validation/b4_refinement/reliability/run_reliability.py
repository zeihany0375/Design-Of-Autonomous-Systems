"""Run B4-R2 diagnostics, covariance and held-out comparisons."""

import argparse
import csv
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from mct443s_navigation.core.kinematics import Geometry
from mct443s_navigation.fixtures.estimation_cases import analytic, recording

from evaluate import replay
from experiment import Tuning
from faults import Fault, external_rotation, fixture

DEFAULT = Path(__file__).parent/"results"
F = Fault
CANDIDATES = ("M2","diagnostic","M4","weighted","fallback","M5","guarded_m5")
INDICATORS = {
    "availability": lambda r: r["gyro"]=="UNAVAILABLE" or r["status"] in ("MISSING","INVALID"),
    "disagreement": lambda r: r["ambiguous"],
    "gyro_temporal": lambda r: r["jump"] or r["frozen"],
    "wheel_temporal": lambda r: r["wheel_freeze"],
    "vibration": lambda r: r["vibration"],
    "combined": lambda r: r["rotation"] in ("SUSPECT","AMBIGUOUS","UNAVAILABLE"),
}


def save(out,name,rows):
    with (out/f"{name}.csv").open("w",newline="") as stream:
        fields = list(dict.fromkeys(key for row in rows for key in row))
        writer = csv.DictWriter(stream,fields,lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def detect(rows,faults):
    # Exclude startup from the diagnostic confusion matrix. Retain it in
    # estimation availability and separately examine stationary qualification.
    eligible = [r for r in rows if r["t_s"]>=2.45]
    output = []
    for name,indicator in INDICATORS.items():
        predictions = [bool(indicator(r)) for r in eligible]
        labels = [r["truth_indicator"] for r in eligible]
        tp = sum(a and b for a,b in zip(predictions,labels))
        fn = sum(not a and b for a,b in zip(predictions,labels))
        fp = sum(a and not b for a,b in zip(predictions,labels))
        tn = len(labels)-tp-fn-fp
        events = []
        for fault in faults:
            detected = next((r["t_s"] for r in eligible if fault.active(r["t_s"]) and indicator(r)),None)
            recovered = next((r["t_s"] for r in eligible if r["t_s"]>=fault.end and not indicator(r)),None)
            events.append(dict(fault=fault.kind,onset_s=fault.start,end_s=fault.end,
                               detection_s=detected-fault.start if detected is not None else None,
                               recovery_s=recovered-fault.end if recovered is not None and detected is not None else None))
        output.append((dict(indicator=name,tp=tp,fp=fp,tn=tn,fn=fn,precision=tp/(tp+fp) if tp+fp else None,
                            recall=tp/(tp+fn) if tp+fn else None, false_alarm=fp/(fp+tn) if fp+tn else None,
                            missed=fn/(tp+fn) if tp+fn else None,
                            gyro_specific_correct=sum(r["gyro"]=="SUSPECT" and r["truth_gyro"] for r in eligible)
                                if name=="gyro_temporal" else None,
                            gyro_specific_wrong=sum(r["gyro"]=="SUSPECT" and not r["truth_gyro"] for r in eligible)
                                if name=="gyro_temporal" else None),events))
    return output


def archived(out):
    results = []
    for tag,name,seed,options in (
        ("original_gyro_fault","s_curve",1002,dict(gyro_fault=.35,bias_step=.025)),
        ("original_left_slip","s_curve",718,dict(slip=(.3,0.),slip_span=(3.,8.))),
        ("original_nominal_pair","two_changes",901,dict(bias=-.018,jitter=.001,delivery=.005)),
        ("original_nominal_figure8","figure8",903,dict(bias=-.018,jitter=.001,delivery=.005)),
        ("original_nominal_10m","straight",900,dict(bias=.018,jitter=.001,delivery=.005)),
    ):
        data = recording(name,seed,**options)
        for candidate in ("M1",*CANDIDATES,"M6"):
            metrics,_,_ = replay(data,lambda t: analytic(name,t),candidate)
            # Canonical metrics must retain the unmodified B4 headline values.
            targets = {("original_gyro_fault","M2"):28.3874757181,
                       ("original_left_slip","M2"):.19352910264,
                       ("original_left_slip","M1"):84.3963357078,
                       ("original_nominal_pair","M2"):1.10090948958}
            if (tag,candidate) in targets:
                assert abs(metrics["heading_rmse_deg"]-targets[tag,candidate])<1e-8
            results.append(dict(case=tag,**metrics))
    save(out,"archived",results)


def run(out):
    out.mkdir(parents=True,exist_ok=True)
    archived(out)
    dev = [
        ("curve",3001,(F("gyro_spike",3.2,3.26,4.),)),
        ("s_curve",3002,(F("wheel_left",3.,6.,.20),)),
        ("figure8",3003,(F("gyro_freeze",5.,9.,0.),)),
        ("square",3004,()),
        ("smooth_pair",3005,(F("gyro_step",5.,9.,.10),)),
    ]
    held = [
        ("smooth_s",3100,()),
        ("s_curve",3101,()),
        ("two_changes",3102,()),
        ("smooth_pair",3103,(F("gyro_step",4.2,10.,.20),)),
        ("figure8",3104,(F("gyro_freeze",4.8,9.6,0.),)),
        ("s_curve",3105,(F("gyro_spike",4.,4.05,4.5),F("gyro_spike",5.3,5.34,-4.2))),
        ("smooth_single",3106,(F("wheel_right",4.1,7.2,.30),)),
        ("curve",3107,(F("wheel_common",3.,6.6,.20),)),
        ("two_changes",3108,(F("wheel_left",8.7,12.1,.20),F("gyro_scale",8.1,13.,.10))),
        ("smooth_s",3109,(F("wheel_right",4.,7.8,.20),F("gyro_step",4.,8.,.30))),
        ("smooth_turn",3110,(F("gyro_invalid",5.,5.4,0.),)),
        ("lane_change",3111,(F("gyro_missing",4.,4.7,0.),)),
        ("curve",3112,(F("wheel_missing",4.,4.5,0.),)),
        ("smooth_pair",3113,(F("wheel_freeze",4.1,4.6,0.),)),
        ("curve",3114,(F("gyro_clip",3.2,5.1,.30),)),
        ("figure8",3115,(F("gyro_scale",3.,9.,-2.),)),
        ("smooth_stop",3116,(F("accel_vibration",7.5,10.8,.8),)),
        ("s_curve",3117,(F("gyro_delay",3.,4.2,.060),F("wheel_delay",5.,5.08,.035))),
        ("curve",3118,(F("wheel_spike",4.,4.03,1.2),)),
        ("smooth_straight",3119,()),
        ("s_curve",3120,(F("gyro_noise",4.,6.5,.30),)),
        ("curve",3121,(F("wheel_quantize",3.,6.5,.03),)),
        ("smooth_s",3122,(F("wheel_left",3.2,3.9,.05),F("wheel_left",6.,7.7,.10))),
        ("smooth_single",3123,(F("accel_offset",2.7,6.,.35),F("accel_spike",7.,7.05,4.))),
        ("s_curve",3124,(F("wheel_jump",4.3,5.4,2.),)),
    ]
    configurations = (Tuning(6.,.08,.16),Tuning(),Tuning(12.,.20,.20))
    ranking = []
    development = []
    for i,config in enumerate(configurations):
        scores = []
        for name,seed,faults in dev:
            data,ref = fixture(name,seed,faults,smooth=name.startswith("smooth_"))
            metrics,rows,_ = replay(data,ref,"diagnostic",faults,config)
            confusion = next(c for c,_ in detect(rows,faults) if c["indicator"]=="combined")
            scores.append((confusion["false_alarm"] or 0.)+(.35*(confusion["missed"] or 0.)))
            development.append(dict(config=i,scene=name,seed=seed,**confusion,**metrics))
        ranking.append(float(np.mean(scores)))
    index = int(np.argmin(ranking))
    config = configurations[index]
    (out/"selection.json").write_text(json.dumps(dict(index=index,score=ranking,
        options=[asdict(v) for v in configurations],operational="unchanged M2",
        truth=dict(fault_active="scheduled injection window; severity scored separately",
                   severe_rate_error_radps=.10,stationary_speed_mps=.002,stationary_rate_radps=.005),
        starting_commit="e02ee59b76a911a4a231d83d52dc2c9d2fe67f24"),indent=2)+"\n")
    save(out,"development",development)
    results, indicators, timings, timelines, definitions, delays = [],[],[],[],[],[]
    for name,seed,faults in held:
        data,ref = fixture(name,seed,faults,smooth=name.startswith("smooth_"),bias=-.015 if seed%2 else .022)
        geometry = (Geometry(track=.198,ticks=600) if seed==3122 else Geometry(ticks=600))
        definitions.extend(dict(scene=name,seed=seed,**asdict(f)) for f in faults)
        for candidate in CANDIDATES:
            m,rows,t = replay(data,ref,candidate,faults,config,geometry)
            results.append(dict(scene=name,seed=seed,fault_count=len(faults),**m))
            if seed in (3104,3106,3107,3108,3109,3110,3112,3101) and (
                    candidate=="diagnostic" or seed in (3104,3106,3109) and candidate!="M5"):
                timelines.extend(dict(scene=name,seed=seed,candidate=candidate,**r)
                                 for i,r in enumerate(rows) if i%10==0)
            if candidate=="diagnostic":
                for confusion,events in detect(rows,faults):
                    indicators.append(dict(scene=name,seed=seed,**confusion))
                    delays.extend(dict(seed=seed,indicator=confusion["indicator"],**e) for e in events)
            if seed in (3101,3104):
                _,_,t = replay(data,ref,candidate,faults,config,geometry)
                timings.append(dict(scene=name,seed=seed,candidate=candidate,**t))
    for name,rows in (("held_out",results),("indicators",indicators),("delays",delays),
                      ("timings",timings),("timelines",timelines),("faults",definitions)):
        save(out,name,rows)
    bias_studies(out,config)
    from figures import render
    render(out)


def bias_studies(out,config):
    results, detail, monte = [],[],[]
    policies = ("fixed","diagnostic","qualified","gradual","gradual_fast","gradual_cov","M5","guarded_m5")
    for name,case,faults,rate in (
        ("stationary","constant",(),None),
        ("stationary","slow_drift",(F("gyro_drift",0.,8.,.001),),None),
        ("stationary","small_step",(F("gyro_step",2.6,8.,.025),),None),
        ("stationary","large_step",(F("gyro_step",2.6,8.,.10),),None),
        ("stationary","medium_vibration",(F("accel_vibration",2.5,5.,.20),),None),
        ("stationary","tilt",(F("accel_tilt",2.5,5.,.07),),None),
        ("stationary","external_slow",(),.025),
        ("stationary","external_mid",(),.06),
        ("stationary","external_fast",(),.12),
        ("slow","slow_translation",(),None),
        ("moving_start","wheels_rotate_gyro_restricted",(F("gyro_scale",0.,3.,-1.),),None),
        ("smooth_stop","stop_resume",(),None),
        ("lane_change","stationary_after_motion",(F("gyro_drift",2.5,16.,.001),),None),
        ("stationary","fallback_then_recovery",(F("gyro_missing",3.,3.3,0.),),None),
        ("stationary","noise_before_startup",(F("accel_vibration",0.,4.5,1.),),None),
        ("stationary","bias_update_covariance_floor",(F("gyro_step",2.5,6.,.01),),None),
    ):
        data,ref = (external_rotation(3260,rate) if rate is not None else
                    fixture(name,3260,faults,smooth=name.startswith("smooth_")))
        for policy in policies:
            stats,rows,_ = replay(data,ref,policy,faults,config,
                                  q_bias=1e-10 if case=="bias_update_covariance_floor" else 1e-6)
            results.append(dict(case=case,**stats))
            if case in ("external_slow","external_mid","small_step","fallback_then_recovery",
                        "bias_update_covariance_floor"):
                detail.extend(dict(case=case,candidate=policy,**r) for i,r in enumerate(rows) if i%10==0)
    save(out,"bias",results)
    save(out,"bias_trace",detail)
    for seed in range(3300,3330):
        for case,trajectory,fault in (("nominal","curve",()),("after_step","stationary",(F("gyro_step",2.5,6.1,.025),))):
            data,ref = fixture(trajectory,seed,fault)
            for policy in ("diagnostic","gradual","gradual_cov","M5","guarded_m5"):
                stats,_,_ = replay(data,ref,policy,fault,config)
                monte.append(dict(case=case,seed=seed,**stats))
    save(out,"consistency",monte)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=DEFAULT)
    run(parser.parse_args().out)
