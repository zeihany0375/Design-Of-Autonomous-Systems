"""Replays for repeated stationary opportunities and incremental covariance cost."""

import argparse
from pathlib import Path

from evaluate import replay
from faults import Fault, fixture
from run_reliability import save


def run(out):
    results, trace = [], []
    scenes = (
        ("two_stops","bench",(Fault("gyro_step",12.,72.,.025),)),
        ("drift_then_stop","lane_change",(Fault("gyro_drift",2.4,16.,.0005),)),
        ("step_then_stop","lane_change",(Fault("gyro_step",4.,16.,.025),)),
    )
    for label,name,faults in scenes:
        data,ref = fixture(name,3370,faults)
        for candidate in ("diagnostic","gradual","gradual_cov"):
            metrics,rows,_ = replay(data,ref,candidate,faults)
            results.append(dict(case=label,**metrics))
            if label=="two_stops":
                trace.extend(dict(case=label,candidate=candidate,**{
                    key:r[key] for key in ("t_s","bias","bias_truth","bias_variance","cross_yaw_bias",
                                           "heading_variance","stationary","stationary_truth","status")})
                    for i,r in enumerate(rows) if i%25==0)
    save(out,"repeated_recalibration",results)
    save(out,"repeated_recalibration_trace",trace)
    fault = (Fault("gyro_step",2.5,6.1,.025),)
    data,ref = fixture("stationary",3371,fault)
    timings = []
    for candidate in ("M2","diagnostic","gradual","gradual_cov"):
        replay(data,ref,candidate,fault)
        for rep in range(1,4):
            _,_,timing = replay(data,ref,candidate,fault)
            timings.append(dict(candidate=candidate,repeat=rep,**timing))
    save(out,"covariance_timing",timings)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    run(parser.parse_args().out)
