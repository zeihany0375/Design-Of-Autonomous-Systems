"""Calibration, sampling, model selection and disturbance sweeps."""

import json
import platform

import numpy as np

from mct443s_navigation.core.kinematics import Geometry
from mct443s_navigation.fixtures.estimation_cases import recording

from investigate import METHODS, archive, save
from replay import replay
from scenes import SMOOTH, duration, phased, reference


def run(out):
    calibration = []
    for seed in range(2000,2030):
        for startup, rest in (("original",2.4),("long",5.6)):
            if startup == "original":
                data, ref = recording("two_changes",seed,bias=.018,jitter=.001,delivery=.005), reference("two_changes")
            else:
                data, ref = phased("two_changes",seed,rest=rest)
            for win in (1.,2.,3.,5.):
                stats, *_ = replay(data,ref,window=win)
                calibration.append(dict(startup=startup,condition="constant_white",**stats))
    for condition, options in (
        ("no_noise",dict(noise=0.)), ("varying_bias",dict(drift=.001)),
        ("vibration_contamination",dict(contamination=.6)),
        ("insufficient_preamble",dict(rest=.5)),
    ):
        for win in (1.,2.,3.,5.):
            data, ref = phased("two_changes",2033,**options)
            stats, *_ = replay(data,ref,window=win)
            calibration.append(dict(startup="stress",condition=condition,**stats))
    save(out,"calibration",calibration)

    sampling, timing = [], []
    for hz in (50,100,200,400):
        for phase in (.08,.33,.63,.88):
            for model, sigma in (("noiseless",0.),("fixed_sample",.01),("fixed_intensity",.01*np.sqrt(hz/100))):
                data, ref = phased("two_changes",2080,hz=hz,phase=phase,noise=sigma)
                for method in METHODS:
                    controls = dict(integration=method)
                    if model=="noiseless":
                        controls["oracle_bias"] = .018
                    stats, perf, *_ = replay(data,ref,**controls)
                    sampling.append(dict(hz=hz,phase=phase,noise_model=model,sigma=sigma,**stats))
                    if phase==.33 and model=="fixed_sample":
                        # The preceding, identical replay is the warm-up.
                        stats,perf,*_ = replay(data,ref,**controls)
                        timing.append(dict(hz=hz,phase=phase,integration=method,imu_count=stats["imu_count"],
                                           sample_uses=stats["sample_uses"],sync_p95_ms=stats["sync_p95_ms"],**perf))
    save(out,"sampling",sampling)
    save(out,"timings",timing)

    smooth = []
    for i,name in enumerate(SMOOTH):
        data, ref = phased(name,2100+i,phase=.31,heading=.2)
        coarse = reference(name,heading=.2,step=.0005)
        t = np.linspace(0.,duration(name),1201)
        expected, _ = ref(t)
        discrepancy = np.max(np.linalg.norm((coarse(t)[0]-expected)[:,:3],axis=1))
        for method,window,integration in (("M1",2.,"trap"),("M2",2.,"trap"),
                                          ("M2",1.,"trap"),("M2",2.,"left"),("M2",2.,"right")):
            stats,*_ = replay(data,ref,method=method,window=window,integration=integration)
            smooth.append(dict(reference_grid_delta=discrepancy,**stats))
    save(out,"smooth",smooth)

    configs = ((2.,"trap"),(1.,"trap"),(3.,"trap"),(2.,"left"),(2.,"right"))
    scored = []
    development = [("two_changes",2150,.19,2.4,.018,0.,1.),
                   ("smooth_single",2151,.62,3.6,-.019,.25,.9),
                   ("smooth_pair",2152,.41,3.6,.024,-.25,1.18),
                   ("figure8",2153,.78,2.4,-.014,0.,1.)]
    held = [("two_changes",2200,.86,2.4,-.023,.3,1.),
            ("smooth_pair",2201,.11,3.6,-.016,-.45,1.08),
            ("smooth_s",2202,.31,3.6,.012,.31,.77),
            ("figure8",2203,.54,2.4,.025,-.14,1.),
            ("smooth_straight",2204,.23,3.6,.019,.04,1.)]
    for row in development:
        name,seed,phase,rest,bias,heading,scale = row
        data,ref = phased(name,seed,phase=phase,rest=rest,bias=bias,heading=heading,scale=scale)
        for window,integration in configs:
            stats,*_ = replay(data,ref,window=window,integration=integration)
            score = (stats["position_mm"]/50+stats["heading_deg"]+stats["near_max_deg"]/.5+
                     stats["rate_rmse"]/.05+stats["sync_p95_ms"]/20+1-stats["valid_retention"])
            scored.append(dict(split="development",phase=phase,rest=rest,bias=bias,heading=heading,
                               scale=scale,score=score,**stats))

    def mean_score(cfg):
        return np.mean([r["score"] for r in scored if (r["window_s"],r["integration"])==cfg])

    ranked = sorted(configs,key=mean_score)
    winner = ranked[0]
    alternate = next(cfg for cfg in ranked if cfg!=(2.,"trap"))
    alternative_rule = next(cfg for cfg in ranked if cfg[1]!="trap")
    (out/"selection.json").write_text(json.dumps(dict(
        reviewed_baseline="a189ba3540c239f16ee4634c8ea05828c043b328",
        python=platform.python_version(), numpy=np.__version__,
        selected=dict(window_s=winner[0],integration=winner[1]),
        alternate=alternate, alternative_rule=alternative_rule, configs=configs,
        development_mean_scores=[float(mean_score(cfg)) for cfg in configs]),indent=2)+"\n")
    comparisons = list(dict.fromkeys(((2.,"trap"),winner,alternate,alternative_rule)))
    for name,seed,phase,rest,bias,heading,scale in held:
        data,ref = phased(name,seed,phase=phase,rest=rest,bias=bias,heading=heading,scale=scale)
        for window,integration in comparisons:
            stats,*_ = replay(data,ref,window=window,integration=integration)
            scored.append(dict(split="held_out",phase=phase,rest=rest,bias=bias,heading=heading,scale=scale,**stats))
    save(out,"selection",scored)

    disturbances = []
    for label, name, seed, options, geometry in (
        ("radius_opposite_5pct","lane_change",707,{},Geometry(radius_left=.0357,radius_right=.0323,ticks=600)),
        ("one_wheel_slip_and_drift","two_changes",1001,dict(slip=(.3,0.),slip_span=(5,11),drift=.0005),None),
        ("common_slip","straight",1000,dict(slip=(.2,.2)),None),
        ("gyro_fault","s_curve",1002,dict(gyro_fault=.35,bias_step=.025),None),
        ("imu_interruption","lane_change",1003,dict(outage=(("imu",),4.,5.)),None),
        ("wheel_interruption","curve",1004,dict(outage=(("wheel",),4.,4.5)),None),
    ):
        data = recording(name,seed,**options)
        for window,integration in comparisons:
            stats,*_ = replay(data,reference(name),window=window,integration=integration,geometry=geometry)
            disturbances.append(dict(case=label,**stats))
    for name,seed in (("two_changes",901),("figure8",903)):
        for window,integration in dict.fromkeys((*configs,winner)):
            stats,*_ = replay(archive(name,seed),reference(name),window=window,integration=integration)
            disturbances.append(dict(case="original_failure_regression",**stats))
    save(out,"disturbances",disturbances)
