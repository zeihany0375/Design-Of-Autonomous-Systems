"""Separate-process encoder, IMU, estimator, odometry, TF and diagnostics bench."""

import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from mct443s_navigation.fixtures.estimation_cases import recording
from mct443s_navigation.fixtures.motion import JOINTS
from mct443s_navigation.state_estimation import StateEstimation


def stamp_ns(msg):
    return msg.sec*10**9+msg.nanosec


def options_for(method,diagnostics):
    values=dict(method=method,publish_tf="true",publish_diagnostics=str(diagnostics).lower(),
                enable_history_queries="true",ticks=600)
    return ["--ros-args"]+[part for name,value in values.items() for part in ("-p",f"{name}:={value}")]


class Feed(Node):
    def __init__(self,opt,rows):
        super().__init__("b4_fixture_"+opt.role)
        self.opt,self.rows=opt,rows
        self.rate=50 if opt.role=="wheel" else 100
        topic,kind=("/joint_states",JointState) if opt.role=="wheel" else ("/imu/data",Imu)
        self.publisher=self.create_publisher(kind,topic,qos_profile_sensor_data)
        data=recording("bench",930,gyro_noise=.008,bias=.02)
        self.samples=[row[3] for row in data.events if row[1]==opt.role]
        self.create_timer(1/self.rate,self.publish)

    def publish(self):
        mono=time.monotonic_ns()
        elapsed=(mono-self.opt.epoch)/1e9
        if elapsed<0:
            return
        duration=self.opt.duration+4.
        if elapsed>duration+1.:
            return
        phase="warmup" if elapsed<4 else "measured" if elapsed<duration else "recovery"
        if phase=="recovery" and elapsed<duration+.35:
            return
        index=min(round(elapsed*self.rate),len(self.samples)-1)
        if self.opt.role=="wheel":
            msg=JointState(name=list(JOINTS),position=self.samples[index].tolist())
        else:
            msg=Imu()
            gyro,accel=self.samples[index]
            msg.header.frame_id="b4_dev/base_link"
            msg.orientation_covariance[0]=-1.
            msg.angular_velocity.z=float(gyro)
            msg.angular_velocity_covariance=[.008**2,0.,0.,0.,.008**2,0.,0.,0.,.008**2]
            msg.linear_acceleration.x,msg.linear_acceleration.y,msg.linear_acceleration.z=map(float,accel)
        msg.header.stamp=self.get_clock().now().to_msg()
        self.publisher.publish(msg)
        self.rows.append([stamp_ns(msg.header.stamp),mono,phase])


def worker(opt):
    rows=[]
    stopped=False

    def stop(*_):
        nonlocal stopped
        stopped=True

    rclpy.init(args=options_for(opt.method,opt.diagnostics) if opt.role=="estimator" else [],
               signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT,stop)
    if opt.role in ("wheel","imu"):
        node=Feed(opt,rows)
    elif opt.role=="estimator":
        node=StateEstimation(trace=lambda stamp,*data: rows.append([stamp_ns(stamp),*data]))
    else:
        node=Node("b4_observer_"+opt.role)
        if opt.role=="odom":
            requests=node.create_publisher(String,"/b4_dev/history_query",5)
            history=[]
            def odom(msg):
                mono=time.monotonic_ns()
                now=node.get_clock().now().nanoseconds
                ns=stamp_ns(msg.header.stamp)
                p,q=msg.pose.pose.position,msg.pose.pose.orientation
                v,w=msg.twist.twist.linear,msg.twist.twist.angular
                rows.append([ns,mono,now,msg.header.frame_id,msg.child_frame_id,
                             [p.x,p.y,p.z,q.x,q.y,q.z,q.w],v.x,v.y,w.z,
                             bool(np.isfinite(msg.pose.covariance).all() and np.isfinite(msg.twist.covariance).all())])
                if len(rows)%50==0:
                    requests.publish(String(data=json.dumps(dict(start_s=ns/1e9-.101,end_s=ns/1e9-.001))))
            node.create_subscription(Odometry,"/b4_dev/odom",odom,5)
            node.create_subscription(String,"/b4_dev/history_result",
                                     lambda msg:history.append(json.loads(msg.data)),5)
        elif opt.role=="tf":
            def transforms(msg):
                for t in msg.transforms:
                    x,q=t.transform.translation,t.transform.rotation
                    rows.append([stamp_ns(t.header.stamp),t.header.frame_id,t.child_frame_id,
                                 [x.x,x.y,x.z,q.x,q.y,q.z,q.w]])
            node.create_subscription(TFMessage,"/tf",transforms,20)
        else:
            def diagnostic(msg):
                row={v.key:json.loads(v.value) for v in msg.status[0].values}
                rows.append(dict(mono_ns=time.monotonic_ns(),**row))
            node.create_subscription(DiagnosticArray,"/b4_dev/diagnostics",diagnostic,5)
    started=time.process_time()
    try:
        deadline=opt.epoch+int((opt.duration+7)*1e9)
        while not stopped and time.monotonic_ns()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
    finally:
        cpu=time.process_time()-started
        node.destroy_node()
        rclpy.try_shutdown()
        output=dict(rows=rows,cpu_s=cpu)
        if opt.role=="odom":
            output["history"]=history
        opt.output.write_text(json.dumps(output))


def percentile(rows):
    return dict(mean=float(np.mean(rows)),median=float(np.median(rows)),
                p95=float(np.percentile(rows,95)),max=float(np.max(rows))) if rows else {}


def analyze(folder,method,diagnostics,duration,repeat):
    def read(role):
        return json.loads((folder/(role+".json")).read_text())

    enc=[r for r in read("wheel")["rows"] if r[2]=="measured"]
    gyro=[r for r in read("imu")["rows"] if r[2]=="measured"]
    source={r[0]:r[1] for r in enc}
    odom=read("odom")
    msgs=[r for r in odom["rows"] if r[0] in source]
    if not msgs:
        raise RuntimeError(f"No matched estimator odometry in {folder}")
    frames_ok=all(r[3:5]==["b4_dev/odom","b4_dev/base_link"] and r[-1] and
                  abs(r[7]-.057226*r[8])<1e-9 for r in msgs)
    tf={r[0]:r for r in read("tf")["rows"]}
    common=[r for r in msgs if r[0] in tf]
    tf_ok=all(tf[r[0]][1:]==r[3:6] for r in common)
    trace=[r for r in read("estimator")["rows"] if r[0] in source]
    states={s:sum(r[1]==s for r in trace) for s in ("VALID","INITIALIZING","DEGRADED","INVALID")}
    lat=[(r[2]-r[0])/1e6 for r in msgs]
    proxy=[(r[1]-source[r[0]])/1e6 for r in msgs]
    diagnostics_rows=read("diagnostics")["rows"] if diagnostics else []
    duration_s=(enc[-1][1]-enc[0][1])/1e9
    events=sorted([(r[1],1) for r in enc]+[(r[1],-1) for r in msgs])
    windows={}
    for r,value in zip(msgs,lat):
        second=int((source[r[0]]-enc[0][1])/1e9)
        windows.setdefault(second,[]).append(value)
    result=dict(method=method,diagnostics=diagnostics,repeat=repeat,duration_s=duration,
                wheels=len(enc),imu=len(gyro),unique_odometry=len({r[0] for r in msgs}),
                wheel_hz=(len(enc)-1)/duration_s,imu_hz=(len(gyro)-1)/((gyro[-1][1]-gyro[0][1])/1e9),
                odom_hz=(len(msgs)-1)/((msgs[-1][1]-msgs[0][1])/1e9),
                retention=len(msgs)/len(enc),valid_retention=states["VALID"]/len(enc),**states,
                frames_ok=frames_ok,tf_matches=len(common),tf_equal=tf_ok,
                clock_disagreement=sum(abs(a-b)>2 for a,b in zip(lat,proxy)),
                stale_invalid_observed=any(r["status"]=="INVALID" and not r["full_pose_valid"] for r in diagnostics_rows),
                history_valid=sum(r["valid"] for r in odom["history"]),history_queries=len(odom["history"]),
                peak_in_flight_upper=int(max(np.cumsum([e[1] for e in events]),default=0)),
                estimator_cpu_s=read("estimator")["cpu_s"],
                rejected_wheels=max((r["rejected_wheels"] for r in diagnostics_rows),default=None),
                rejected_imu=max((r["rejected_imu"] for r in diagnostics_rows),default=None))
    for name,values in (("ros_latency",lat),("monotonic_proxy",proxy),("core",[r[2] for r in trace]),
                        ("callback",[r[3] for r in trace]),("sync",[r[4] for r in trace])):
        result.update({name+"_"+key+"_ms":value for key,value in percentile(values).items()})
    return result,[dict(method=method,diagnostics=diagnostics,repeat=repeat,second=s,
                        outputs=len(v),latency_p95_ms=np.percentile(v,95)) for s,v in sorted(windows.items())]


def session(folder,method,diagnostics,duration,repeat):
    folder.mkdir(parents=True,exist_ok=True)
    epoch=time.monotonic_ns()+3_000_000_000
    processes=[]
    try:
        roles=["odom","tf","estimator","wheel","imu"]+(["diagnostics"] if diagnostics else [])
        for role in roles:
            with (folder/(role+".log")).open("w") as log:
                proc=subprocess.Popen([sys.executable,"-B",__file__,str(folder/(role+".json")),
                    "--role",role,"--epoch",str(epoch),"--duration",str(duration),"--method",method,
                    *(["--diagnostics"] if diagnostics else [])],stdout=log,stderr=log)
            processes.append(proc)
        for proc in processes:
            if proc.wait(timeout=duration+14):
                raise RuntimeError(f"worker failed in {folder}")
    finally:
        for proc in processes:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
    result,windows=analyze(folder,method,diagnostics,duration,repeat)
    print(json.dumps(result),flush=True)
    return result,windows


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--role",choices=("wheel","imu","estimator","odom","tf","diagnostics"))
    parser.add_argument("--epoch",type=int)
    parser.add_argument("--duration",type=float,default=61.)
    parser.add_argument("--method",default="M2")
    parser.add_argument("--diagnostics",action="store_true")
    parser.add_argument("--smoke",action="store_true")
    options=parser.parse_args()
    if options.role:
        worker(options)
        return
    env=dict(RMW_IMPLEMENTATION="rmw_cyclonedds_cpp",ROS_DOMAIN_ID="91",
             ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET")
    if any(os.environ.get(k)!=v for k,v in env.items()):
        raise SystemExit(f"Use isolated bench settings {env}")
    plan=[(options.method,True)] if options.smoke else [(options.method,True),(options.method,False),("M1",True)]
    summaries=[]; windows=[]
    for i,(method,diag) in enumerate(plan,1):
        result,series=session(options.output/str(i),method,diag,5. if options.smoke else options.duration,i)
        summaries.append(result)
        windows.extend(series)
    for name,rows in (("ros_runs",summaries),("ros_windows",windows)):
        with (options.output/(name+".csv")).open("w",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)),lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    if options.smoke:
        r=summaries[0]
        assert r["frames_ok"] and r["tf_equal"] and r["tf_matches"]>0
        assert r["history_valid"] and r["stale_invalid_observed"]
        print("PASS: odometry, matching TF, history query, stale invalidation")


if __name__=="__main__":
    main()
