"""Compact plots from the B4-R2 synthetic tables."""

import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(out):
    def read(name):
        with (out/f"{name}.csv").open() as stream:
            return list(csv.DictReader(stream))

    def numeric(rows, key):
        return [float(r[key]) if r[key] else np.nan for r in rows]

    def finish(fig, name):
        fig.suptitle("B4-R2 synthetic validation · "+name.replace("_"," "))
        fig.tight_layout()
        fig.savefig(out/f"{name}.png",dpi=115)
        plt.close(fig)

    timeline = read("timelines")
    fig,ax = plt.subplots(2,3,figsize=(13,6.8))
    for axis,seed,title in ((ax[0,0],3104,"Frozen gyro through reversal"),
                            (ax[0,1],3106,"One-wheel slip"),
                            (ax[0,2],3109,"Combined yaw faults")):
        cases = [r for r in timeline if int(r["seed"])==seed]
        for method in ("M2","weighted","fallback","M4","guarded_m5"):
            rows = [r for r in cases if r["candidate"]==method]
            axis.plot(numeric(rows,"t_s"),np.asarray(numeric(rows,"estimate_yaw_deg"))-numeric(rows,"truth_yaw_deg"),
                      label=method)
        axis.set(title=title,xlabel="Time (s)",ylabel="Heading error (deg)")
    ax[0,0].legend(fontsize=7,ncol=2)
    for seed,label in ((3104,"Frozen gyro"),(3106,"One-wheel slip"),(3107,"Common slip"),(3101,"Rapid motion")):
        rows = [r for r in timeline if int(r["seed"])==seed and r["candidate"]=="diagnostic"]
        ax[1,0].plot(numeric(rows,"t_s"),numeric(rows,"residual"),label=label)
    ax[1,0].set(xlabel="Time (s)",ylabel="Wheel minus gyro (rad/s)")
    ax[1,0].legend(fontsize=7)
    for method in ("weighted","fallback"):
        rows = [r for r in timeline if r["seed"]=="3104" and r["candidate"]==method]
        ax[1,1].plot(numeric(rows,"t_s"),numeric(rows,"gyro_weight"),label=method)
    ax[1,1].set(xlabel="Time (s)",ylabel="Gyro weight",title="Frozen gyro")
    ax[1,1].legend()
    for seed,label in (("3110","Invalid gyro"),("3112","Lost wheels")):
        rows = [r for r in timeline if r["seed"]==seed and r["candidate"]=="diagnostic"]
        levels = dict(UNAVAILABLE=0,SUSPECT=1,AMBIGUOUS=2,NOMINAL=3)
        ax[1,2].step(numeric(rows,"t_s"),[levels[r["rotation"]] for r in rows],label=label,where="post")
    ax[1,2].set(xlabel="Time (s)",yticks=range(4),yticklabels=list(levels),title="Interval quality")
    ax[1,2].legend(fontsize=7)
    finish(fig,"faults_and_fusion")

    fig,ax = plt.subplots(2,3,figsize=(13,6.8))
    metrics = read("indicators")
    names = list(dict.fromkeys(r["indicator"] for r in metrics))
    totals = [{k:sum(int(r[k]) for r in metrics if r["indicator"]==m) for k in ("tp","fp","tn","fn")} for m in names]
    ax[0,0].barh(names,[m["tp"]/(m["tp"]+m["fn"]) for m in totals],label="Recall")
    ax[0,0].barh(names,[m["fp"]/(m["fp"]+m["tn"]) for m in totals],height=.35,label="False alarm")
    ax[0,0].set(xlabel="Fraction of eligible intervals")
    ax[0,0].legend(fontsize=7)
    delays = read("delays")
    detection = [float(r["detection_s"]) for r in delays if r["indicator"]=="combined" and r["detection_s"]]
    recovery = [float(r["recovery_s"]) for r in delays if r["indicator"]=="combined" and r["recovery_s"]]
    ax[0,1].hist(detection,alpha=.65,label="Detection")
    ax[0,1].hist(recovery,alpha=.5,label="Recovery")
    ax[0,1].set(xlabel="Delay (s)",ylabel="Scored events")
    ax[0,1].legend()
    results = read("held_out")
    for method in ("diagnostic","weighted","fallback","guarded_m5"):
        rows = [r for r in results if r["candidate"]==method]
        ax[0,2].scatter([int(r["rotation_nominal_frames"])/int(r["frames"]) for r in rows],
                        numeric(rows,"near_yaw_max_deg"),label=method,s=11)
    ax[0,2].set(xlabel="Fraction of intervals rotation nominal",ylabel="Maximum near-100 ms yaw (deg)")
    ax[0,2].legend(fontsize=7)
    traces = read("bias_trace")
    for axis,case,column,title in ((ax[1,0],"external_mid","bias","External rotation"),
                                   (ax[1,1],"bias_update_covariance_floor","bias_variance","Low process noise"),
                                   (ax[1,2],"small_step","cross_yaw_bias","Pose–bias covariance")):
        for method in ("fixed","diagnostic","gradual","gradual_cov","guarded_m5"):
            subset = [r for r in traces if r["case"]==case and r["candidate"]==method]
            axis.plot(numeric(subset,"t_s"),numeric(subset,column),label=method)
        axis.set(title=title,xlabel="Time (s)",ylabel=column.replace("_"," "))
    ax[1,0].legend(fontsize=7)
    finish(fig,"detection_and_bias_covariance")

    fig, axes = plt.subplots(1,3,figsize=(13,4))
    for axis,seed,title in zip(axes,("3104","3106","3107"),
                              ("Frozen gyro","Right-wheel slip","Common wheel slip")):
        rows = [r for r in timeline if r["seed"]==seed and r["candidate"]=="diagnostic"]
        axis.plot(numeric(rows,"truth_x"),numeric(rows,"truth_y"),"k:",label="Truth")
        for method in ("diagnostic","weighted","fallback"):
            rows = [r for r in timeline if r["seed"]==seed and r["candidate"]==method]
            if rows:
                axis.plot(numeric(rows,"x"),numeric(rows,"y"),label=method)
        axis.set(xlabel="x (m)",ylabel="y (m)",title=title,aspect="equal")
        axis.legend(fontsize=7)
    finish(fig,"trajectory_failures")
