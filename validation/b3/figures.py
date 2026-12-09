"""Compact figures for the deterministic geometry and ROS bench evidence."""

from collections import defaultdict
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from mct443s_navigation.core.obstacle import Config, inspect
from mct443s_navigation.fixtures.obstacle_cases import BASIC, ORIGIN, sample
from run import DISTANCES, LENGTHS, input_scan


def save(out, name, fig):
    fig.tight_layout()
    fig.savefig(out/(name+".png"), dpi=115)
    plt.close(fig)


def read(out, name):
    with (out/(name+".csv")).open() as file:
        return list(csv.DictReader(file))


def boxes(axis, cfg):
    for box, color in ((cfg.footprint,"tab:blue"), (cfg.corridor,"tab:green")):
        x0,x1,y0,y1=box
        axis.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,color=color))
    axis.plot(*ORIGIN[:2],"k+",label="Laser origin")


def geometry(out):
    fig=plt.figure(figsize=(12,7))
    for col,name in enumerate(("intrusion","multiple","touch")):
        a,r,_,_,_=packet=sample(BASIC[name])
        ax=fig.add_subplot(2,3,col+1,projection="polar")
        finite=np.isfinite(r)
        ax.scatter(a[finite],r[finite],s=7)
        ax.set_title(name+" raw scan (m)")
        ax=fig.add_subplot(2,3,col+4)
        cfg=Config(no_return="inf")
        e=inspect(input_scan(packet),np.eye(3),ORIGIN,cfg)
        lookup=dict(zip(e.hit_indices,e.points))
        for c in e.clusters:
            points=np.array([lookup[i] for i in c.indices])
            ax.scatter(*points[:,:2].T,s=10)
        for shape in BASIC[name]:
            ax.plot(*np.vstack([shape.boundary(),shape.boundary()[0]]).T,"k:",lw=.8)
        for end in e.unknown_ends[::4]:
            ax.plot([ORIGIN[0],end[0]],[ORIGIN[1],end[1]],color="purple",alpha=.25,lw=.8)
        boxes(ax,cfg)
        ax.annotate("Sensor offset",xy=ORIGIN[:2],xytext=(.24,-.40),
                    arrowprops=dict(arrowstyle="->"),fontsize=8)
        ax.set(xlim=(-.16,2.95),ylim=(-.63,.64),aspect="equal",xlabel="Base x (m)",
               ylabel="Base y (m)",title=e.state.name+" • sampled points")
    save(out,"scan_geometry",fig)


def envelope_plots(out, envelope, bounds):
    fig,axes=plt.subplots(2,2,figsize=(12,8))
    for ax,key,title in ((axes[0,0],"final","BLOCKED fraction across five alignments"),
                         (axes[0,1],"support_rays","Minimum intersecting rays across alignments")):
        image=[]
        for w in LENGTHS:
            group=[]
            for d in DISTANCES:
                values=[r[key] for r in envelope if r["width_m"]==w and r["distance_m"]==d]
                group.append(sum(x=="BLOCKED" for x in values)/len(values) if key=="final" else min(values))
            image.append(group)
        bars=ax.imshow(image,origin="lower",aspect="auto",cmap="viridis")
        for i,row in enumerate(image):
            for j,value in enumerate(row):
                ax.text(j,i,f"{value:g}",ha="center",va="center",color="white",fontsize=8)
        ax.set(xticks=range(len(DISTANCES)),xticklabels=DISTANCES,yticks=range(len(LENGTHS)),
               yticklabels=LENGTHS,xlabel="Physical clearance (m)",ylabel="Rectangle width (m)",title=title)
        fig.colorbar(bars,ax=ax,fraction=.045)
    for shape in ("circle","rectangle"):
        rows=[r for r in bounds if r["shape"]==shape and r["margin_m"]==.04 and r["side"]==1]
        xs=[1000*r["offset_m"] for r in rows]
        axes[1,0].plot(xs,[int(r["final"]=="BLOCKED") for r in rows],"o-",label=shape+" measured")
        axes[1,0].plot(xs,[int(r["centroid_relevant"]) for r in rows],"--",label=shape+" centroid")
        axes[1,0].plot(xs,[int(r["bbox_relevant"]) for r in rows],":",label=shape+" bounds")
    axes[1,0].set(xlabel="Offset outside nominal edge (mm)",ylabel="Intersection flag")
    axes[1,0].legend(fontsize=7,ncol=2)
    for name,rows in (("size and distance",envelope),("boundary",bounds)):
        usable=[r for r in rows if r["physical_error_m"] is not None]
        axes[1,1].scatter([r["physical_clearance_m"] for r in usable],
                           [1000*r["physical_error_m"] for r in usable],s=9, label=name,alpha=.6)
    axes[1,1].axhline(30,ls="--",color="k")
    axes[1,1].set(xlabel="Continuous ground-truth clearance (m)",ylabel="Absolute error (mm)")
    axes[1,1].legend(fontsize=8)
    save(out,"envelope_and_edges",fig)


def robustness(out, noise):
    fig,axes=plt.subplots(2,2,figsize=(12,8))
    rows=read(out,"development_summary")
    idx=np.arange(len(rows))
    for key,label in (("fragments","Extra fragments"),("merges","Merged clusters")):
        axes[0,0].plot(idx,[int(r[key]) for r in rows],"o-",label=label)
    axes[0,0].set(xticks=idx,xticklabels=[r["method"] for r in rows],yscale="symlog",ylabel="Development count")
    axes[0,0].tick_params(axis="x",rotation=65,labelsize=7)
    axes[0,0].legend(fontsize=8)
    for name in ("ahead","beside","intrusion","clear"):
        sds=(0,5,10,20,30)
        rows=[r for r in noise if r["case"]==name and "noise_mm" in r]
        counts=[sum(r["truth"]==r["final"] for r in rows if r["noise_mm"]==sd)/3 for sd in sds]
        axes[0,1].plot(sds,counts,"o-",label=name)
    axes[0,1].set(xlabel="Noise standard deviation (mm)",ylabel="Correct state fraction")
    axes[0,1].legend(fontsize=8)
    matrix=read(out,"confusion")
    z=np.array([int(r["count"]) for r in matrix]).reshape(3,3)
    axes[1,0].imshow(z,cmap="Blues")
    states=("CLEAR","BLOCKED","UNKNOWN")
    axes[1,0].set(xticks=range(3),yticks=range(3),xticklabels=states,yticklabels=states,
                  xlabel="Output",ylabel="Truth")
    for i in range(3):
        for j in range(3):
            axes[1,0].text(j,i,z[i,j],ha="center",color="white" if z[i,j] > z.max()/2 else "k")
    picked=[r for r in noise if r.get("no_return")=="inf" and r["case"] in
            ("nan","missing_sector","rear_only","occluding_weak","mixed")]
    axes[1,1].bar(range(len(picked)),[r["min_coverage"] for r in picked],color="purple")
    axes[1,1].set(xticks=range(len(picked)),xticklabels=[r["case"] for r in picked],
                  ylabel="Minimum observed band fraction")
    axes[1,1].tick_params(axis="x",rotation=35)
    save(out,"robustness",fig)


def dynamics(out, calibration, motion):
    fig,axes=plt.subplots(2,2,figsize=(12,7))
    temporal=read(out,"temporal")
    states={"UNKNOWN":0,"CLEAR":1,"BLOCKED":2}
    for name in ("weak_persistent","single_spike","release","interruption"):
        rows=[r for r in temporal if r["case"]==name and r["weak_scans"]=="2" and r["clear_scans"]=="3"]
        axes[0,0].step([int(r["index"]) for r in rows],[states[r["published"]] for r in rows],
                       where="post",label=name)
    axes[0,0].set(xlabel="Scan index",yticks=range(3),yticklabels=list(states))
    axes[0,0].legend(fontsize=7)
    for name,key,opts,target in (("weak_persistent","weak_scans",(1,2,3),"BLOCKED"),
                                ("release","clear_scans",(1,2,3,5),"CLEAR")):
        reference=3 if name=="weak_persistent" else 2
        delays=[]
        for value in opts:
            indices=[int(r["index"]) for r in temporal if r["case"]==name and r[key]==str(value)
                     and int(r["index"])>=reference and r["published"]==target]
            delays.append(.1*(min(indices)-reference))
        axes[0,1].plot(opts,delays,"o-",label=name)
    axes[0,1].set(xlabel="Configured confirmation scans",ylabel="Delay after first observation (s)")
    axes[0,1].legend(fontsize=8)
    for name in ("ahead","intrusion","horizon_near"):
        rows=[r for r in calibration if r["case"]==name and r["factor"]=="yaw_deg"]
        axes[1,0].plot([r["delta"] for r in rows],[1000*r["max_ray_position_error_m"] for r in rows],
                       "o-",label=name)
    axes[1,0].set(xlabel="Supplied yaw error (°)",ylabel="Peak surface displacement (mm)")
    axes[1,0].legend(fontsize=8)
    for name in ("ahead","intrusion","oblique"):
        rows=[r for r in motion if r["case"]==name and r["yaw_radps"]==0.]
        axes[1,1].plot([r["speed_mps"] for r in rows],[1000*r["max_ray_position_error_m"] for r in rows],
                       "o-",label=name)
    axes[1,1].set(xlabel="Motion during scan (m/s)",ylabel="Peak single-pose distortion (mm)")
    axes[1,1].legend(fontsize=8)
    save(out,"timing_and_distortion",fig)


def ros_plots(out):
    fig,axes=plt.subplots(1,3,figsize=(13,4))
    timings=[1000*float(r["core_ms"]) for r in read(out,"timing")]
    axes[0].hist(timings,bins=35)
    axes[0].set(xlabel="Offline core (µs)",ylabel="Scans")
    for r in read(out,"ros_runs"):
        color="tab:orange" if r["debug"]=="True" else "tab:blue"
        axes[1].plot(float(r["input_hz"]), float(r["output_hz"]),"o",color=color)
    axes[1].set(xlabel="Actual input (Hz)",ylabel="Geometry output (Hz)")
    groups=defaultdict(list)
    for r in read(out,"ros_windows"):
        groups[r["debug"],r["repeat"]].append(r)
    for (debug,_), rows in groups.items():
        axes[2].plot([int(r["second"]) for r in rows],[float(r["p95"]) for r in rows],
                     color="tab:orange" if debug=="True" else "tab:blue",alpha=.65)
    axes[2].set(xlabel="Second in measured window",ylabel="ROS latency P95 (ms)",
                title="Blue debug off • orange debug on")
    save(out,"ros_performance",fig)


def render(out,basic,envelope,bounds,clustering,noise,calibration,motion):
    geometry(out)
    envelope_plots(out,envelope,bounds)
    robustness(out,noise)
    dynamics(out,calibration,motion)
    if (out/"ros_runs.csv").exists():
        ros_plots(out)


if __name__=="__main__":
    ros_plots(Path(__file__).parent/"results")
