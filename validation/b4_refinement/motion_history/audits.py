"""Archived replay and focused history-boundary experiments."""
import csv
from pathlib import Path

import numpy as np

from mct443s_navigation.core.estimation import Estimator, Settings
from mct443s_navigation.core.sensor_alignment import Alignment
from mct443s_navigation.fixtures.estimation_cases import recording
from validation.b4.run import evaluate
from scenes import reference, phased
from study import errors, production_history, reference_states, replay, Snapshot
from run_study import save


def baseline(out):
    archive = Path(__file__).resolve().parents[2]/"b4/results/held_out.csv"
    with archive.open() as f:
        expected = [r for r in csv.DictReader(f) if r["split"]=="nominal" and r["method"]=="M2"]
    rows = []
    for r in expected:
        n,seed = r["trajectory"],int(r["seed"])
        stat = evaluate(recording(n,seed,bias=(-1)**(seed-900)*.018,jitter=.001,delivery=.005),Settings("M2"))
        keys = [k for k in r if k.startswith("r100_")]
        assert all(np.isclose(stat[k],float(r[k]),atol=1e-10) for k in keys)
        rows.append(dict(case=n,seed=seed,**{k:stat[k] for k in keys}))
    save(out,"nearest_epoch_archive",rows)


def continuity(out):
    ref = reference("curve")
    states = reference_states(ref,np.array([4.,4.02,4.08,4.10]))
    h = production_history(states)
    results = []
    def check(case,actual,expected):
        assert actual==expected,case
        results.append(dict(case=case,actual=actual,expected=expected,passed=True))
    check("stored point before gap",h.query(4.02) is not None,True)
    check("stored point after gap",h.query(4.08) is not None,True)
    check("full support rejects internal gap",h.between(4.,4.10) is not None,False)
    check("out of range lower",h.query(3.9) is not None,False)
    check("out of range upper",h.query(4.11) is not None,False)
    h.add(states[-1].motion)
    check("duplicate begins new epoch",len(h.entries),1)
    h.add(states[1].motion)
    check("out of order begins new epoch",len(h.entries),1)
    states = reference_states(ref,np.arange(3.,6.01,.02))
    h = production_history(states)
    check("two second eviction",h.query(3.) is not None,False)
    for label,stamp in (("explicit reset",8.),("backward clock callback",1.1),("forward clock callback",12.)):
        est = Estimator(settings=Settings("M1"))
        align = Alignment(est)
        align.wheel(5.,[0.,0.],5.)
        align.drain(5.)
        align.wheel(5.02,[-.1,.1],5.02)
        align.drain(5.02)
        check(label+" precondition",est.history.query(5.02) is not None,True)
        align.reset()
        align.wheel(stamp,[0.,0.],stamp)
        align.drain(stamp)
        align.wheel(stamp+.02,[-.1,.1],stamp+.02)
        align.drain(stamp+.02)
        check(label,est.history.query(5.02) is not None,False)
    for label in ("encoder_discontinuity","encoder_reset"):
        est = Estimator(settings=Settings("M1"))
        est.step(2.,[-10.,10.])
        est.step(2.02,[-10.1,10.1])
        positions = [0.,0.] if label=="encoder_reset" else [-50.,50.]
        est.step(2.04,positions)
        m = est.step(2.06,np.array(positions)+[-.1,.1])
        check(label+" invalid even after fresh increment",m.valid,False)
        check(label+" clears history",len(est.history.entries),0)
    save(out,"continuity_checks",results)


def input_rate(out):
    rows = []
    for rate in (25,50,100):
        for jitter in (0.,.001):
            data = recording("curve",4301,wheel_hz=rate,jitter=jitter,heading=.47)
            ref = reference("curve",heading=.47)
            state,_ = replay(data)
            h = Snapshot([s for s in state if s.motion.valid])
            times = np.linspace(2.,7.,151)
            values = h.query(times)
            valid = np.isfinite(values[:,0])
            x,y = errors(values[valid],ref(times[valid]-1)[0][:,:3])
            rows.append(dict(wheel_hz=rate,jitter_ms=1000*jitter,requested=len(times),valid=valid.sum(),
                             translation_rmse_mm=np.sqrt(np.mean(x*x)),yaw_rmse_deg=np.sqrt(np.mean(y*y))))
    # A separate development record exercises support and covariance plumbing.
    data,ref = phased("smooth_single",4099,phase=.43,heading=.31)
    entries,_ = replay(data)
    h = Snapshot([s for s in entries if s.motion.valid])
    times = np.arange(2.11,8.,.037)
    for linear in (False,True):
        q = h.query(times,linear)
        x,y = errors(q,ref(times-1)[0][:,:3])
        rows.append(dict(split="development",wheel_hz=50,jitter_ms=0.,requested=len(times),valid=len(times),
                         method="linear" if linear else "SE2",translation_rmse_mm=np.sqrt(np.mean(x*x)),
                         yaw_rmse_deg=np.sqrt(np.mean(y*y))))
    save(out,"input_rates",rows)
