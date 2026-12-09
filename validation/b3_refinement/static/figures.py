"""Plots for the static sampling and uncertainty studies."""

from collections import Counter
import csv

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from mct443s_navigation.core.obstacle import inspect, Confirmation
from mct443s_navigation.fixtures.obstacle_cases import BASIC, ORIGIN, Shape, sample
from validation.b3.run import input_scan
from validation.b3_refinement.static.models import point_bounds, segment_surface
from validation.b3_refinement.static.run import CFG, DISTANCES, STEPS, WIDTHS


def save(out,name,fig):
    fig.tight_layout()
    fig.savefig(out/(name+".png"),dpi=115)
    plt.close(fig)


def render(out,sampling,failures,summaries,comparison,perturbed,errors,segment):
    fig,axes=plt.subplots(2,2,figsize=(11,7))
    x=np.linspace(.1,4.,100)
    for step in STEPS:
        axes[0,0].plot(x, 1000*2*(x+.15-ORIGIN[0])*np.sin(np.deg2rad(step)/2),label=f"{step}°")
    axes[0,0].set(xlabel="Requested clearance (m)",ylabel="Equal-range ray spacing (mm)")
    axes[0,0].legend(fontsize=7)
    for ax,shape in zip(axes.flat[1:3],("rectangle","intrusion")):
        data=[]
        for w in WIDTHS:
            row=[]
            for d in DISTANCES:
                cases=[r for r in sampling if r["step_deg"]==.8 and r["shape"]==shape and
                       r["width_m"]==w and r["requested_clearance_m"]==d and r["truth"]=="BLOCKED"]
                row.append(sum(r["final"]=="BLOCKED" for r in cases)/len(cases) if cases else np.nan)
            data.append(row)
        bars=ax.imshow(data,origin="lower",aspect="auto",vmin=0,vmax=1,cmap="viridis")
        ax.set(xticks=range(len(DISTANCES)),xticklabels=DISTANCES,yticks=range(len(WIDTHS)),
               yticklabels=[round(w*1000) for w in WIDTHS], xlabel="Requested clearance (m)",
               ylabel="Width (mm)",title=f"{shape.capitalize()}, 0.8° sampling")
        fig.colorbar(bars,ax=ax,fraction=.045,label="Correct per physical blocker")
    methods=("baseline","segments","uncertainty","combined")
    for state in ("CLEAR","UNKNOWN","BLOCKED"):
        values=[sum(r["method"]==method and r["output"]==state for r in failures) for method in methods]
        axes[1,1].plot(range(4),values,"o-",label=state)
    axes[1,1].set(xticks=range(4),xticklabels=methods,ylabel="Original 37 false CLEAR cases")
    axes[1,1].legend(fontsize=8)
    save(out,"sampling_and_failures",fig)

    fig,axes=plt.subplots(2,3,figsize=(13,7))
    archive=[r for r in comparison if r["split"]=="archive"]
    labels=("CLEAR","BLOCKED","UNKNOWN")
    for ax,method in zip(axes.flat[:4],methods):
        pairs=Counter((r["truth"],r["final"]) for r in archive if r["method"]==method)
        z=np.array([[pairs[(a,b)] for b in labels] for a in labels])
        ax.imshow(z,cmap="Blues",vmin=0,vmax=300)
        for i,j in np.ndindex(z.shape):
            ax.text(j,i,str(z[i,j]),ha="center",color="white" if z[i,j]>150 else "black")
        ax.set(title=method,xticks=range(3),xticklabels=labels,
               yticks=range(3),yticklabels=labels,xlabel="Output",ylabel="Truth")
    for method in methods:
        row=next(r for r in summaries if r["split"]=="archive" and r["method"]==method)
        axes[1,1].scatter(row["clear_availability"]*100,row["false_clear"],label=method)
    axes[1,1].set(xlabel="Clear availability (%)",ylabel="False CLEAR count")
    axes[1,1].legend(fontsize=7)
    trial=[r for r in perturbed if r["factor"]=="yaw"]
    for mode in ("baseline","isotropic","directional"):
        values=sorted({r["yaw_deg"] for r in trial})
        axes[1,2].plot(values,[sum(r["final"]=="CLEAR" and r["truth"]=="BLOCKED"
                                         for r in trial if r["method"]==mode and r["yaw_deg"]==v)
                               for v in values],"o-",label=mode)
    axes[1,2].set(xlabel="Supplied yaw error (°)",ylabel="False CLEAR count")
    axes[1,2].legend(fontsize=7)
    save(out,"classification_and_calibration",fig)

    fig,axes=plt.subplots(1,3,figsize=(13,4))
    case=sample(BASIC["touch"])
    evidence=inspect(input_scan(case),np.eye(3),ORIGIN,CFG)
    half=point_bounds(evidence.points,ORIGIN,errors)
    ax=axes[0]
    ax.plot(*BASIC["touch"][0].boundary().T,"k:",label="Physical surface")
    ax.scatter(*evidence.points[:,:2].T,s=10,label="Measured points")
    for pt,delta in zip(evidence.points,half):
        ax.add_patch(Rectangle(pt[:2]-delta,* (2*delta),alpha=.25,color="tab:orange"))
    ax.axhline(.155,ls="--",color="green",label="Corridor edge")
    ax.set(xlim=(.96,1.23),ylim=(.13,.31),title="Tangent return uncertainty",xlabel="Base x (m)",
           ylabel="Base y (m)",aspect="equal")
    ax.legend(fontsize=7)

    ax=axes[1]
    a=np.array([4.108,.161,0.])
    b=np.array([4.158,.148,0.])
    crossing=segment_surface(a,b,CFG.corridor)
    ax.add_patch(Rectangle((4.08,.125),.07,.03,color="tab:green",alpha=.2))
    ax.plot([a[0],b[0]],[a[1],b[1]],"--",color="tab:orange",label="Hypothetical chord")
    ax.scatter([a[0],b[0]],[a[1],b[1]],c="k",label="Two measured points")
    ax.scatter(*crossing[:2],marker="x",c="red",label="Interpolated crossing")
    ax.plot([a[0],4.16,b[0]],[a[1],.163,b[1]],":",c="0.4",label="Possible concave path")
    ax.set(xlim=(4.08,4.17),ylim=(.125,.172),xlabel="Base x (m)",ylabel="Base y (m)",
           title="Unsupported corner reconstruction",aspect="equal")
    ax.legend(fontsize=7)

    ax=axes[2]
    case=sample((Shape(1.8,0.,.4),))
    case[1][225]=.45
    e=inspect(input_scan(case),np.eye(3),ORIGIN,CFG)
    result=Confirmation(CFG).update(e,1.,1.)
    ax.scatter(*e.points[:,:2].T,s=8,label="Measured points")
    ax.scatter(*result.surface[:2],marker="x",c="tab:red",s=65,label="Confirmed surface")
    ax.scatter(*result.uncertain_surface[:2],marker="x",c="tab:orange",s=65,label="Nearer weak surface")
    ax.axvline(CFG.front,ls="--",color="green",label="Footprint front")
    ax.set(xlim=(.1,1.9),ylim=(-.29,.29),title="Separate confirmed and uncertain evidence",
           xlabel="Base x (m)",ylabel="Base y (m)")
    ax.legend(fontsize=7)
    save(out,"measured_evidence",fig)

    fig,axes=plt.subplots(1,2,figsize=(10,4))
    for mode in ("baseline","isotropic","directional"):
        rows=[r for r in perturbed if r["factor"]=="translation" and r["method"]==mode]
        offsets=sorted({r["translation_mm"] for r in rows})
        axes[0].plot(offsets,[sum(r["final"]=="UNKNOWN" for r in rows if r["translation_mm"]==x)
                              for x in offsets],"o-",label=mode)
    axes[0].set(xlabel="Supplied lateral mount offset (mm)",ylabel="UNKNOWN frames")
    axes[0].legend(fontsize=7)
    for mode in ("uncertainty","combined"):
        rows=[r for r in archive if r["method"]==mode and r["clearance_m"] is not None
              and r["lower_bound_m"] is not None and r["truth"]=="BLOCKED"]
        axes[1].scatter([r["clearance_m"] for r in rows],
                        [r["lower_bound_m"] for r in rows],s=7,label=mode,alpha=.45)
    axes[1].plot([0,4],[0,4],color="0.5",lw=1)
    axes[1].set(xlabel="Nominal confirmed clearance (m)",ylabel="Sample bound (m)")
    axes[1].legend(fontsize=7)
    save(out,"uncertainty_and_clearance",fig)

    fig,axes=plt.subplots(1,3,figsize=(12,3.7))
    state={"CLEAR":0,"UNKNOWN":1,"BLOCKED":2}
    for ax,shape in zip(axes[:2],("circle","rectangle")):
        for method in ("baseline","segments","uncertainty"):
            rows=sorted((r for r in archive if r["case"].startswith(f"boundary/{shape}/0.04/1/")
                         and r["method"]==method),key=lambda r:float(r["case"].split("/")[-1]))
            x=[1000*float(r["case"].split("/")[-1]) for r in rows]
            ax.plot(x,[state[r["final"]] for r in rows],"o-",label=method)
        ax.axvline(0,ls="--",color="0.5")
        ax.set(xlabel="Offset from left corridor edge (mm)",yticks=range(3),
               yticklabels=list(state),title=shape.capitalize())
    axes[1].legend(fontsize=7)
    with (out/"timing.csv").open() as stream:
        timings=list(csv.DictReader(stream))
    axes[2].barh([r["method"] for r in timings],[float(r["p95_ms"]) for r in timings])
    axes[2].set(xlabel="Core P95 (ms)")
    save(out,"boundary_and_timing",fig)
