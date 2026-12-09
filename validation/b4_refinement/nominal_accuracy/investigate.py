"""Reproduce B4 failures and run the isolated B4-R1 comparison."""

import argparse
import csv
from pathlib import Path

import numpy as np

from mct443s_navigation.core.motion_history import History, Motion
from mct443s_navigation.fixtures.estimation_cases import TRAJECTORIES, analytic, recording

from replay import replay

BASE = Path(__file__).resolve().parents[2]/"b4"/"results"
METHODS = ("left", "right", "trap")


def save(out, name, rows):
    with (out/f"{name}.csv").open("w", newline="") as f:
        cols = list(dict.fromkeys(k for row in rows for k in row))
        writer = csv.DictWriter(f, cols, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def archive(name, seed):
    return recording(name,seed,bias=(-1)**(seed-900)*.018,jitter=.001,delivery=.005)


def transition_times(name):
    rows = TRAJECTORIES[name]
    return np.cumsum([r[0] for r in rows])[:-1][np.diff([r[2] for r in rows])!=0]+1


def diagnose(out):
    with (BASE/"held_out.csv").open() as f:
        existing = [r for r in csv.DictReader(f) if r["method"]=="M2" and r["split"]=="nominal"]
    baseline, intervals, failures, traces, decomposition, exact_checks = [], [], [], [], [], []
    for old in existing:
        name, seed = old["trajectory"], int(old["seed"])
        data = archive(name,seed)
        ref = lambda t: analytic(name,t)
        stats, _, saved, trace, near = replay(data,ref)
        for a,b in (("position_mm","position_rmse_mm"),("heading_deg","heading_rmse_deg"),
                    ("endpoint_mm","final_mm"),("near_max_deg","r100_heading_max_deg")):
            assert np.isclose(stats[a], float(old[b]), atol=1e-10)
        baseline.append(stats)
        if name not in ("two_changes","figure8"):
            continue
        trans = transition_times(name)
        rows = []
        for i,(a,b) in enumerate(zip(data.wheels[:-1],data.wheels[1:]),1):
            wheel, aligned, bias = trace[b]
            truth = data.targets[i,2]-data.targets[i-1,2]
            imu = [s.stamp for s in aligned[2]] if aligned else []
            raw = aligned[0] if aligned else None
            truth_bias = data.bias[i]
            correction = (truth_bias-bias)*(b-a) if raw is not None and bias is not None else 0.
            err = raw-truth_bias*(b-a)-truth if bias is not None and raw is not None else wheel-truth
            estimated = saved[b][0].twist[2]*(b-a)
            rows.append(dict(trajectory=name,start_s=a,end_s=b,truth_increment_rad=truth,gyro_integral_rad=raw,
                             estimated_increment_rad=estimated,wheel_increment_rad=wheel,bias_estimate=bias,
                             injected_bias=truth_bias,increment_error_rad=estimated-truth,
                             bias_contribution_rad=correction,sampling_noise_or_fallback_rad=err,
                             cumulative_error_deg=np.rad2deg(saved[b][0].pose[2]-data.targets[i,2]),
                             position_error_mm=1000*np.linalg.norm(saved[b][0].pose[:2]-data.targets[i,:2]),
                             imu_stamps=" ".join(f"{t:.9f}" for t in imu),
                             rate_transitions=" ".join(f"{t:.4f}" for t in trans if imu and imu[0]<=t<=imu[-1])))
        intervals.extend(rows)
        truth_history = History()
        exact_differences = []
        for stamp, target in zip(data.wheels, data.targets):
            truth_history.add(Motion(stamp,target[:3],np.zeros(3),np.eye(3),np.eye(3),"VALID","truth",True))
            earlier = truth_history.query(stamp-.1)
            if earlier is not None:
                exact_reference = ref(np.array([stamp-1.1]))[0][0,:3]
                exact_differences.append(np.rad2deg(earlier[2]-exact_reference[2]))
        exact_checks.append(dict(trajectory=name,epochs=len(exact_differences),
                                 estimator_exact_rmse_deg=stats["exact_rmse_deg"],
                                 estimator_exact_max_deg=stats["exact_max_deg"],
                                 truth_interpolation_max_deg=max(map(abs,exact_differences)),
                                 truth_interpolation_rmse_deg=np.sqrt(np.mean(np.square(exact_differences)))))
        failing = [r for r in near if abs(r[4])>.5]
        for a,b,truth,estimate,err,_ in failing:
            sub = [r for r in rows if a<r["end_s"]<=b]
            imu = sorted({float(t) for r in sub for t in r["imu_stamps"].split()})
            nearby = [t for t in trans if imu[0] <= t <= imu[-1]]
            phases = [f"{1000*(t-max(q for q in imu if q<=t)):.3f}" for t in nearby]
            failures.append(dict(trajectory=name,start_s=a,end_s=b,duration_ms=1000*(b-a),truth_deg=truth,
                                 estimate_deg=estimate,error_deg=err,
                                 bias_deg=np.rad2deg(sum(r["bias_contribution_rad"] for r in sub)),
                                 sampling_noise_or_fallback_deg=np.rad2deg(sum(r["sampling_noise_or_fallback_rad"] for r in sub)),
                                 transitions_s=" ".join(map(str,nearby)), phase_after_prior_imu_ms=" ".join(phases)))
    name, seed = "two_changes",901
    ref = lambda t: analytic(name,t)
    for factor, jitter, delay, noise, ticks, known, exact in (
        ("exact_heading_oracle",0,0,0,0,True,True),
        ("sampled_noise_free",0,0,0,0,True,False),
        ("jitter_only",.001,0,0,0,True,False),
        ("noise_only",0,0,.01,0,True,False),
        ("residual_bias_only",0,0,.01,0,False,False),
        ("quantization_only",0,0,0,600,True,False),
        ("delivery_only",0,.005,0,0,True,False),
        ("cumulative_jitter_noise",.001,0,.01,0,True,False),
        ("cumulative_estimated_bias",.001,0,.01,0,False,False),
        ("cumulative_quantized",.001,0,.01,600,False,False),
        ("full_oracle_bias",.001,.005,.01,600,True,False),
        ("original",.001,.005,.01,600,False,False),
    ):
        data = recording(name,seed,ticks=ticks,gyro_noise=noise,bias=-.018,jitter=jitter,delivery=delay)
        stats, _, saved, _, _ = replay(data,ref,ticks=ticks,oracle_bias=-.018 if known else None,exact=exact)
        decomposition.append(dict(factor=factor,bias_oracle=known,heading_oracle=exact,**stats))
        for i,t in enumerate(data.wheels):
            if t in saved and (i%4 == 0 or i==len(data.wheels)-1):
                pose = saved[t][0].pose
                traces.append(dict(factor=factor,stamp=t,heading_error_deg=np.rad2deg(pose[2]-data.targets[i,2]),
                                   x=pose[0],y=pose[1],truth_x=data.targets[i,0],truth_y=data.targets[i,1]))
    for name,rows in (("baseline",baseline),("intervals",intervals),("relative_failures",failures),
                      ("decomposition",decomposition),("decomposition_trace",traces),("exact_history",exact_checks)):
        save(out,name,rows)


def numerical(out):
    rows = []
    cases = {
        "constant": (lambda t: .4+0*t, lambda t: .4*t),
        "linear": (lambda t: .3+.4*t, lambda t: .3*t+.2*t*t),
        "smooth_acceleration": (lambda t: .5*np.sin(3*t),lambda t: -np.cos(3*t)/6),
        "reversal": (lambda t: .6*np.tanh(25*(.51-t)),lambda t: -.6/25*np.log(np.cosh(25*(.51-t)))),
        "step": (lambda t: np.where(t>=.513,.6,-.3),lambda t: -.3*t+.9*np.maximum(t-.513,0)),
        "near_zero": (lambda t: 1e-10+0*t,lambda t: 1e-10*t),
        "repeated_turns": (lambda t: .4*np.sin(20*t),lambda t: -.02*np.cos(20*t)),
    }
    from replay import CandidateBuffer
    from mct443s_navigation.core.inertial import Imu
    for name,(rate,integral) in cases.items():
        for hz in (50,100,200,400):
            k = np.arange(-1,hz+2)
            t = (k+.18*np.sin(k*1.7))/hz
            for method in METHODS:
                values, availability = [], []
                for a,b in zip(np.arange(.007, .947, .02),np.arange(.027, .967, .02)):
                    buf = CandidateBuffer(method)
                    end = np.searchsorted(t,b)
                    for stamp in t[max(0,np.searchsorted(t,a)-1):end+1]:
                        buf.add(Imu(stamp,float(rate(stamp)),np.array([0.,0.,9.81]),.01**2))
                    aligned = buf.interval(a,b)
                    if aligned is None:
                        continue
                    values.append(aligned[0]-(integral(b)-integral(a)))
                    availability.append(t[end]-b)
                rows.append(dict(case=name,hz=hz,integration=method,intervals=len(values),
                                 attempted=len(np.arange(.007,.947,.02)),
                                 rmse_deg=np.rad2deg(np.sqrt(np.mean(np.square(values)))),
                                 max_deg=np.rad2deg(max(map(abs,values))),
                                 max_bracket_wait_ms=1000*max(availability)))
    save(out,"numerical",rows)


def main(out):
    out.mkdir(parents=True,exist_ok=True)
    diagnose(out)
    numerical(out)
    from sweeps import run
    run(out)
    from figures import render
    render(out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,default=Path(__file__).parent/"results")
    main(parser.parse_args().out)
