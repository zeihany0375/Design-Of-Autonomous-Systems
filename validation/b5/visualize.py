"""Generate headless figures from the shared fixtures and actual node outputs."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np

from mct443s_navigation.core.lane import GroundCamera, LaneConfig, detect
from mct443s_navigation.core.obstacle import Config, Scan, inspect
from mct443s_navigation.lane_debug import overlay
from world import CALIBRATION, RIG, ROTATION, World


def save(fig,out,name):
    fig.tight_layout()
    fig.savefig(out/f"{name}.png",dpi=120)
    plt.close(fig)


def world_figure(out):
    world=World("S04",28.)
    fig,ax=plt.subplots(2,3,figsize=(13,7))
    t=np.linspace(0.,28.,1200)
    pose=world.at(t)
    for y in world.tape:
        ax[0,0].axhline(y,color="black",lw=1.3)
    ax[0,0].plot(pose[:,0],pose[:,1],label="Prescribed base trajectory")
    for obstacle in world.fixed_obstacles:
        ax[0,0].add_patch(plt.Circle((obstacle.x,obstacle.y),obstacle.width/2,color="tab:red"))
    ax[0,0].set(xlabel="World x (m)",ylabel="World y (m)",ylim=(-.4,.8),title="Two-lane synthetic course")
    ax[0,0].legend(fontsize=7)
    for i,(rate,label) in enumerate(((30,"Camera"),(10,"LiDAR"),(50,"Wheels"),(100,"IMU"))):
        starts=np.arange(0,.22,1/rate)
        ax[0,1].scatter(starts,np.full(len(starts),i),s=15,label=label)
    ax[0,1].set(xlabel="Common source time (s)",yticks=range(4),yticklabels=("Camera","LiDAR","Wheels","IMU"),
                title="Independent acquisition schedules")
    camera=GroundCamera(CALIBRATION,ROTATION,RIG.camera_xyz)
    for axis,seconds in ((ax[0,2],2.8),(ax[1,0],6.2)):
        image=world.image(seconds)
        evidence={}
        config=LaneConfig()
        lane=detect(image,camera,config,evidence)
        axis.imshow(overlay(image,lane,evidence,camera,config)[:,:,::-1])
        axis.set_title(f"Frozen lane node geometry · {seconds:g} s")
        axis.axis("off")
    cfg=Config()
    evidence_world=World("S05",10.)
    for axis,seconds in ((ax[1,1],2.),(ax[1,2],4.)):
        angles=evidence_world.angles
        scan=Scan(evidence_world.scan(seconds),angles[0],angles[-1],angles[1]-angles[0],.02,12.,.1,.1/450)
        ev=inspect(scan,np.eye(3),RIG.lidar_xyz,cfg)
        for (a,b,c,d),color in ((cfg.corridor,"tab:blue"),(cfg.footprint,"black")):
            axis.add_patch(Rectangle((a,c),b-a,d-c,fill=False,color=color))
        axis.scatter(ev.points[:,0],ev.points[:,1],s=10)
        for cluster in ev.clusters:
            if cluster.surface:
                axis.scatter(*cluster.surface[:2],s=45,marker="x",color="tab:red" if cluster.strong else "tab:orange")
        axis.set(xlim=(-.25,2),ylim=(-.35,.35),xlabel="Body x (m)",ylabel="Body y (m)",
                 title="Strong surface" if seconds==2 else "Strong and weak evidence")
    fig.suptitle("B5 shared synthetic acquisition and actual core outputs")
    save(fig,out,"shared_world")


def replay_figure(out,run):
    data=json.loads((run/"pairs.json").read_text())
    meta=json.loads((run/"metadata.json").read_text())
    scenario=meta["scenario"]
    time=np.array(list(map(int,data["odom"])))/1e9
    estimated=[data["odom"][str(round(t*1e9))] for t in time]
    truth=World(scenario,meta["seconds"]).at(time)
    fig,ax=plt.subplots(2,2,figsize=(11,7))
    ax[0,0].plot(truth[:,0],truth[:,1],label="Reference")
    ax[0,0].plot([r["x"] for r in estimated],[r["y"] for r in estimated],"--",label="M2")
    ax[0,0].set(xlabel="X (m)",ylabel="Y (m)",title="Motion path")
    ax[0,0].legend()
    ax[0,1].plot(time,truth[:,3],label="Reference")
    ax[0,1].plot(time,[r["v"] for r in estimated],alpha=.65,label="M2")
    ax[0,1].set(xlabel="Source time (s)",ylabel="Forward velocity (m/s)")
    ax[0,1].legend()
    diag={str(r[1]-meta["epoch"]):r[4] for r in json.loads((run/"monitor.json").read_text())["rows"]
          if r[0]=="diagnostics" and r[1]>=meta["epoch"]}
    levels={"INVALID":0,"INITIALIZING":1,"DEGRADED":2,"VALID":3}
    ax[1,0].step(np.asarray(list(map(int,diag)))/1e9,[levels.get(v.get("status"),0) for v in diag.values()],where="post")
    ax[1,0].set(yticks=range(4),yticklabels=list(levels),xlabel="Heartbeat time (s)",title="Estimator state")
    lane=data["lane_info"]
    ax[1,1].plot(np.asarray(list(map(int,lane)))/1e9,[len(v.get("lanes",[])) for v in lane.values()],label="Lane count")
    obstacle=data["obstacle_info"]
    ax[1,1].plot(np.asarray(list(map(int,obstacle)))/1e9,[v["corridor_state"] for v in obstacle.values()],label="Corridor state")
    ax[1,1].set(xlabel="Source time (s)",title="Observed geometry and corridor output")
    ax[1,1].legend()
    fig.suptitle(f"B5 {scenario} concurrent ROS replay")
    save(fig,out,f"replay_{scenario}")


def performance(out,bench):
    fig,ax=plt.subplots(2,2,figsize=(11,7))
    debug_run = "on_retry" if (bench/"on_retry"/"summary.csv").exists() else "on"
    labels = [name for name in ("off1", debug_run, "off2", "rviz")
              if (bench/name/"summary.csv").exists()]
    for label in labels:
        path=bench/label
        with (path/"summary.csv").open() as f:
            vals={r["stream"]:r for r in csv.DictReader(f)}
        streams=("lane_info","obstacle_info","odom")
        ax[0,0].plot(("Lane","Obstacle","Odometry"),[float(vals[k]["received_hz"]) for k in streams],".-",label=label)
        callback_p95 = [float(vals[k].get("callback_ms_p95") or np.nan) for k in streams]
        ax[0,1].plot(("Lane","Obstacle","Odometry"),callback_p95,".-",label=label)
        dist=json.loads((path/"distributions.json").read_text())
        ax[1,0].hist(dist["lane_info"],bins=16,alpha=.35,label=label)
        ax[1,1].hist(dist.get("odom_core", []),bins=16,alpha=.35,label=label)
    for axis,y in zip(ax.flat,("Received (Hz)","Callback P95 (ms)","Camera sample count","Odometry sample count")):
        axis.set_ylabel(y)
        axis.legend()
    ax[1,0].set_xlabel("Camera source-to-subscriber latency (ms)")
    ax[1,1].set_xlabel("M2 core time (ms)")
    fig.suptitle("B5 sustained concurrent communication and timing")
    save(fig,out,"concurrent_performance")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("--run",type=Path,action="append",default=[])
    p.add_argument("--bench",type=Path)
    o=p.parse_args()
    o.out.mkdir(parents=True,exist_ok=True)
    world_figure(o.out)
    for run in o.run:
        replay_figure(o.out,run)
    if o.bench:
        performance(o.out,o.bench)
