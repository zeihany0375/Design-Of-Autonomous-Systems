"""Figures for B3-R2 synthetic comparisons."""
import csv
import gzip
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(out):
    def read(name):
        path = out/f"{name}.csv"
        with (path.open() if path.exists() else gzip.open(out/f"{name}.csv.gz","rt")) as f:
            return list(csv.DictReader(f))

    def save(fig,name):
        fig.suptitle("B3-R2 synthetic validation · "+name.replace("_"," "))
        fig.tight_layout()
        fig.savefig(out/f"{name}.png",dpi=115)
        plt.close(fig)

    fig,ax=plt.subplots(2,3,figsize=(13,7.5))
    surfaces=read("surfaces")
    for axis,scene in ((ax[0,0],"constant_4"),(ax[0,1],"gyro_bias_step")):
        rows=[r for r in surfaces if r["case"]==scene]
        initial=[r for r in rows if r["method"]=="S1"]
        axis.scatter([float(r["truth_x"]) for r in initial],[float(r["truth_y"]) for r in initial],
                     label="Measured truth",marker="x",s=18)
        for method in ("S1","S2","S3"):
            group=[r for r in rows if r["method"]==method]
            axis.scatter([float(r["x"]) for r in group],[float(r["y"]) for r in group],s=9,label=method)
        axis.set(xlabel="Reference x (m)",ylabel="Reference y (m)",title=scene.replace("_"," "))
        axis.legend(fontsize=7)
    archived=read("archived")
    for m in ("S1","S2","S3"):
        sel=[float(r["surface_max_mm"]) for r in archived if r["method"]==m and r["surface_max_mm"]]
        ax[0,2].hist(sel,alpha=.5,label=m)
    ax[0,2].set(xlabel="Maximum displacement (mm)",ylabel="Archived cases")
    ax[0,2].legend()
    avail=read("availability")
    for split in ("held","disturbed"):
        bins=[]
        for wait in (0,10,20,30,50):
            a=[r for r in avail if r["split"]==split and r["reference"]=="mid"
               and r["no_return"]=="inf" and float(r["wait_ms"])==wait]
            bins.append(sum(r["complete"]=="True" for r in a)/len(a))
        ax[1,0].plot((0,10,20,30,50),bins,".-",label=split)
    ax[1,0].set(xlabel="Additional wait budget (ms)",ylabel="Complete history fraction")
    ax[1,0].legend()
    data = read("classification")
    for method in ("S1","S2","S3","S4"):
        for split in ("held","disturbed"):
            a=[r for r in data if r["reference"]=="mid" and r["method"]==method and r["no_return"]=="inf"
               and r["split"]==split and r["wait_ms"] in ("","30.0")]
            ax[1,1].scatter(sum(r["output"]!="WITHHELD" for r in a)/len(a),
                            sum(r["truth"]=="BLOCKED" and r["output"]=="CLEAR" for r in a),
                            marker="x" if split=="disturbed" else "o")
    ax[1,1].set(xlabel="Output availability",ylabel="False CLEAR count",title="Held (circles), disturbed (crosses)")
    p=[r for r in read("performance") if r["component"] in ("full_uncorrected","full_corrected","prepared_batch","individual_450_relative")]
    ax[1,2].bar([r["component"].replace("_","\n") for r in p],[float(r["p95_ms"]) for r in p])
    ax[1,2].set(ylabel="P95 time (ms)",yscale="log")
    save(fig,"geometry_availability_and_performance")

    fig,ax=plt.subplots(1,3,figsize=(13,4))
    data=read("sensitivity")
    for axis,modes,label in ((ax[0],("shared","increment","duration"),"Timing error (ms)"),
                              (ax[1],("mount_x","mount_y"),"Mount translation error (mm)"),
                              (ax[2],("mount_yaw",),"Mount yaw error (deg)")):
        for case in ("constant","abrupt","smooth"):
            for mode in modes:
                a=[r for r in data if r["case"]==case and r["mode"]==mode and float(r["duration_ms"])==100
                   and r["surface_max_mm"]]
                axis.plot([float(r["amount"]) for r in a],[float(r["surface_max_mm"]) for r in a],
                          ".-",label=f"{case} {mode}")
        axis.set(xlabel=label,ylabel="Maximum point displacement (mm)")
        axis.legend(fontsize=6)
    save(fig,"timing_and_mount_sensitivity")

    fig,axes=plt.subplots(1,2,figsize=(9,4))
    rows=read("ray_origins")
    for axis,case in zip(axes,("constant_arc","stationary_bias")):
        source=[r for r in rows if r["case"]==case]
        for model,color in (("S1","gray"),("S2","tab:blue"),("S3","tab:orange")):
            for r in (x for x in source if x["method"]==model):
                x,y=float(r["origin_x"]),float(r["origin_y"])
                axis.plot([x,float(r["end_x"])],[y,float(r["end_y"])],color=color,alpha=.3)
            axis.plot([],[],color=color,label=model)
        axis.set(xlabel="Reference x (m)",ylabel="Reference y (m)",aspect="equal",title=case.replace("_"," "))
        axis.legend()
    save(fig,"moving_ray_origins")
