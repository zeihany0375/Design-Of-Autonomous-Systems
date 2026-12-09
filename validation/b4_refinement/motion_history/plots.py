"""Render selected B4-R3 results."""
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def render(out):
    def load(name):
        with (out/f"{name}.csv").open() as stream:
            return list(csv.DictReader(stream))
    def complete(fig,name):
        fig.suptitle("B4-R3 synthetic validation · "+name.replace("_"," "))
        fig.tight_layout()
        fig.savefig(out/f"{name}.png",dpi=115)
        plt.close(fig)
    fig,ax = plt.subplots(2,2,figsize=(11,7))
    for method in ("linear","SE2"):
        p = [r for r in load("points") if r["case"]=="rotations" and r["history"]=="truth"
             and r["rate_hz"]=="50" and r["method"]==method and r["fraction"] not in ("seeded",)]
        ax[0,0].plot([float(r["fraction"]) for r in p],[float(r["translation_mm_max"]) for r in p],".-",label=method)
    ax[0,0].set(xlabel="Bracket fraction",ylabel="Maximum interpolation error (mm)")
    ax[0,0].legend()
    rel = load("relative")
    for case in ("two_changes","figure8","smooth_pair","gyro_fault","one_wheel_slip"):
        p = [r for r in rel if r["case"]==case and r["source"]=="M2"]
        ax[0,1].plot([float(r["duration_ms"]) for r in p],[float(r["yaw_deg_max"]) for r in p],".-",label=case)
    ax[0,1].axhline(.5,color="gray",linestyle=":")
    ax[0,1].set(xlabel="Exact interval (ms)",ylabel="Maximum yaw error (deg)")
    ax[0,1].legend(fontsize=7)
    scans = load("causal_scans")
    for split in ("archive","held","disturbed"):
        values = [[r for r in scans if r["wait_budget_ms"]==w and r["split"]==split and r["duration_ms"]=="100.0"]
                  for w in ("0.0","10.0","20.0","30.0","50.0")]
        ax[1,0].plot([0,10,20,30,50],[sum(r["complete"]=="True" for r in p)/len(p) for p in values],".-",label=split)
    ax[1,0].set(xlabel="Query wait budget (ms)",ylabel="Fraction complete")
    ax[1,0].legend()
    cov = load("covariance")
    cases = ("nominal_smooth","nominal_abrupt","step","common_slip")
    for i,model in enumerate(("independent_endpoints","increments","correlated")):
        hits = [[r for r in cov if r["case"]==case and r["model"]==model] for case in cases]
        ax[1,1].bar(np.arange(4)+(i-1)*.22,[sum(r["yaw_covered"]=="True" for r in p)/len(p)
                                             for p in hits],width=.22,label=model)
    ax[1,1].set(xticks=range(4),xticklabels=["Smooth","Abrupt","Bias step","Common slip"],ylabel="Yaw coverage")
    ax[1,1].legend(fontsize=7)
    complete(fig,"interpolation_availability_and_covariance")

    fig,ax = plt.subplots(2,2,figsize=(11,7))
    for case in ("two_changes","smooth_s","0.65/1.0","1.0/-1.0"):
        p = [r for r in load("timing_sensitivity") if r["case"]==case and r["model"]=="common_clock"]
        ax[0,0].plot([float(r["offset_ms"]) for r in p],[float(r["yaw_deg_max"]) for r in p],".-",label=case)
    ax[0,0].legend(fontsize=7)
    ax[0,0].set(xlabel="Shared clock offset (ms)",ylabel="Max yaw error (deg)")
    for case in ("two_changes","figure8","gyro_fault","common_slip"):
        rows = [r for r in load("point_displacement") if r["case"]==case]
        ranges = [.25,.5,1.,2.,3.,4.]
        heights = [max(float(r["point_max_mm"]) for r in rows if float(r["range_m"])==x) for x in ranges]
        ax[0,1].plot(ranges,heights,".-",label=case)
    ax[0,1].set(xlabel="Range (m)",ylabel="Worst point displacement (mm)")
    ax[0,1].legend(fontsize=7)
    table = load("suitability")
    for name in ("rule_A","rule_C","rule_D","D_pre","D_retro"):
        for split in ("held","disturbed"):
            r = next(r for r in table if r["rule"]==name and r["split"]==split and r["wait_ms"]=="20.0")
            ax[1,0].scatter(int(r["accepted"])/int(r["total"]),int(r["accepted_bad"])/max(int(r["accepted"]),1),
                            marker="o" if split=="held" else "x")
            ax[1,0].annotate(name,(int(r["accepted"])/int(r["total"]),int(r["accepted_bad"])/max(int(r["accepted"]),1)),fontsize=7)
    ax[1,0].set(xlabel="Accepted fraction",ylabel="Accepted tolerance exceedance",title="Held (circles), disturbed (crosses)")
    for name in ("relative","450_individual","450_batch","relative_cov"):
        p = [r for r in load("performance") if r["method"]==name]
        ax[1,1].plot([float(r["history_s"]) for r in p],[float(r["p95_ms"]) for r in p],".-",label=name)
    ax[1,1].set(xlabel="History retention (s)",ylabel="P95 time (ms)",yscale="log")
    ax[1,1].legend(fontsize=7)
    complete(fig,"timing_displacement_and_performance")
