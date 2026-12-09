"""B5 process workers using the reviewed subsystem ROS adapters."""
import argparse
import json
from pathlib import Path
import resource
import signal
import time

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import MarkerArray

from mct443s_navigation.fixtures.mock import camera_messages, imu_message, scan_message
from mct443s_navigation.lane_detection import LaneDetection
from mct443s_navigation.obstacle_detection import ObstacleDetection
from mct443s_navigation.state_estimation import StateEstimation
from world import FRAMES, KINDS, JOINTS, RATES, RIG, World, paused, source_ns

PREFIX = "/b5_demo/"
SENSORS = {"camera/image_raw":Image,"camera/camera_info":CameraInfo,"scan":LaserScan,
           "joint_states":JointState,"imu/data":Imu}
OUTPUTS = {"lane_info":String,"obstacle_info":String,"odom":Odometry,"diagnostics":DiagnosticArray,
           "lane_debug/image":Image,"obstacle_debug":MarkerArray}


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def node_args(role,debug,known_free=False,clock_reset=False):
    p = {"lane":dict(base_frame=FRAMES["base_link"],image_topic=PREFIX+"camera/image_raw",
                    info_topic=PREFIX+"camera/camera_info",debug_topic=PREFIX+"lane_debug/image",
                    publish_development_geometry=True,publish_debug=debug),
         "obstacle":dict(base_frame=FRAMES["base_link"],scan_topic=PREFIX+"scan",
                         publish_development=True,publish_debug=debug,include_timing=True),
         "state":dict(production=True,base_frame=FRAMES["base_link"],odom_frame=FRAMES["odom"],odom_topic=PREFIX+"odom",
                      imu_target_frame=FRAMES["base_link"],joint_topic=PREFIX+"joint_states",
                      imu_topic=PREFIX+"imu/data",publish_tf=True,ticks=RIG.ticks_per_turn)}
    if known_free:
        p["obstacle"]["no_return"]='"inf"'
    remaps = {"lane":{"/b2_dev/lane_info":"lane_info"},
              "obstacle":{"/b3_dev/obstacle_info":"obstacle_info","/b3_dev/debug_markers":"obstacle_debug"},
              "state":{"/b4_dev/odom":"odom","/b4_dev/diagnostics":"diagnostics"}}
    args = ["--ros-args","-r","__ns:=/b5_demo"]
    if clock_reset:
        args += ["-r", "/clock:=/b5_demo/clock", "-p", "use_sim_time:=true"]
    for name,value in p.get(role,{}).items():
        args += ["-p",f"{name}:={str(value).lower() if isinstance(value,bool) else value}"]
    for old,new in remaps.get(role,{}).items():
        args += ["-r",f"{old}:={PREFIX}{new}"]
    return args


class Feed(Node):
    def __init__(self,opt,rows):
        super().__init__(opt.role,namespace="/b5_demo")
        self.opt,self.rows=opt,rows
        self.world=World(opt.scenario,opt.length,opt.seed)
        self.streams = ("imu","wheel") if opt.role=="feed_motion" else ("scan","camera")
        topics = [topic for stream in self.streams for topic in KINDS[stream]]
        self.output={topic:self.create_publisher(SENSORS[topic],PREFIX+topic,qos_profile_sensor_data) for topic in topics}
        self.index=dict.fromkeys(self.streams,0)
        self.static=StaticTransformBroadcaster(self)
        self.dynamic=TransformBroadcaster(self) if opt.scenario=="S06" and not opt.stress else None
        self.static_frames = ("lidar","imu") if self.dynamic else ("camera_optical","lidar","imu")
        if opt.role=="feed_optical":
            self.send_static_transforms()
        self.replay_clock = None
        self.refresh_transforms = opt.clock_reset and opt.role == "feed_optical"
        if opt.clock_reset and opt.role == "feed_motion":
            self.replay_clock = self.create_publisher(Clock, PREFIX+"clock", 10)
        self.create_timer(.002, self.emit, clock=RclClock(clock_type=ClockType.STEADY_TIME)
                          if opt.clock_reset else None)

    def send_static_transforms(self):
        stamp = self.get_clock().now().to_msg()
        self.static.sendTransform([self.transform(name, stamp) for name in self.static_frames])

    def source_stamp(self, offset):
        if self.opt.clock_reset and offset >= 6_000_000_000:
            offset -= 4_000_000_000
        return self.opt.ros + offset

    def transform(self,name,stamp):
        c,s=np.cos(RIG.camera_pitch/2),np.sin(RIG.camera_pitch/2)
        rotation=[-(c+s)/2,(c+s)/2,-(c-s)/2,(c-s)/2] if name=="camera_optical" else [0.,0.,0.,1.]
        p={"camera_optical":RIG.camera_xyz,"lidar":RIG.lidar_xyz,"imu":RIG.imu_xyz}[name]
        msg=TransformStamped()
        msg.header.stamp,msg.header.frame_id,msg.child_frame_id=stamp,FRAMES["base_link"],FRAMES[name]
        msg.transform.translation.x,msg.transform.translation.y,msg.transform.translation.z=map(float,p)
        msg.transform.rotation.x,msg.transform.rotation.y,msg.transform.rotation.z,msg.transform.rotation.w=map(float,rotation)
        return msg

    def emit(self):
        current=time.monotonic_ns()-self.opt.mono
        if self.replay_clock is not None:
            # The small lead keeps same-host callbacks from seeing future stamps.
            clock_ns = self.source_stamp(current) + 10_000_000
            self.replay_clock.publish(Clock(clock=Time(nanoseconds=clock_ns).to_msg()))
        if self.refresh_transforms and current >= 6_150_000_000:
            self.send_static_transforms()
            self.refresh_transforms = False
        for kind in self.streams:
            i=self.index[kind]
            offset=source_ns(i,kind)
            delay=100_000_000 if kind=="scan" and not self.opt.instantaneous_scan else 0
            if offset+delay>current or offset>=self.opt.length*1e9:
                continue
            self.index[kind]+=1
            t=offset/1e9
            if not self.opt.stress and paused(self.opt.scenario,kind,t):
                continue
            if self.opt.clock_reset and offset < 6_000_000_000 <= current:
                # A rolling scan acquired before the reset belongs to the old epoch.
                continue
            source=self.source_stamp(offset)
            msg_stamp=Time(nanoseconds=source).to_msg()
            if kind=="camera":
                if self.dynamic and not 11.4<=t<12.1:
                    self.dynamic.sendTransform(self.transform("camera_optical",msg_stamp))
                a,b=camera_messages(self.world.image(t, stress=self.opt.stress),RIG)
                messages,frame=(a,b),"camera_optical"
            elif kind=="scan":
                scan = scan_message(self.world.angles,
                                    self.world.scan(t, rolling=not self.opt.instantaneous_scan), RIG)
                if self.opt.instantaneous_scan:
                    scan.time_increment = 0.
                messages,frame=(scan,),"lidar"
            elif kind=="wheel":
                positions = self.world.wheel(t, stress=self.opt.stress)
                messages,frame=(JointState(name=list(JOINTS),position=positions.tolist()),),"base_link"
            else:
                messages,frame=(imu_message(*self.world.imu(t,i,stress=self.opt.stress),RIG),),"imu"
            for topic,msg in zip(KINDS[kind],messages):
                topic_stamp = source
                if self.opt.stress and topic == "camera/camera_info":
                    if 8. <= t < 8.65:
                        continue
                    if 9. <= t < 9.65:
                        topic_stamp += 1_000_000
                msg.header.stamp = msg_stamp if topic_stamp == source else Time(nanoseconds=topic_stamp).to_msg()
                msg.header.frame_id=FRAMES[frame]
                self.output[topic].publish(msg)
                self.rows.append([topic,topic_stamp,time.monotonic_ns()])


def fields(topic,message):
    if topic in ("lane_info","obstacle_info"):
        obj=json.loads(message.data)
        stamp=obj["header"]["stamp"]
        return stamp["sec"]*1_000_000_000+stamp["nanosec"],obj
    if topic=="odom":
        p,q=message.pose.pose.position,message.pose.pose.orientation
        v,w=message.twist.twist.linear,message.twist.twist.angular
        return stamp_ns(message.header.stamp),dict(x=p.x,y=p.y,yaw=2*np.arctan2(q.z,q.w),v=v.x,w=w.z,
                                                    covariance=list(message.pose.covariance),
                                                    frame=message.header.frame_id)
    if topic=="diagnostics":
        values={v.key:json.loads(v.value) for v in message.status[0].values}
        return stamp_ns(message.header.stamp),values
    if topic=="obstacle_debug":
        return stamp_ns(message.markers[0].header.stamp) if message.markers else 0,{}
    return stamp_ns(message.header.stamp),{}


class Monitor(Node):
    def __init__(self,opt,rows):
        super().__init__("output_monitor",namespace="/b5_demo")
        self.rows=rows
        self.graph={}
        self.opt=opt
        for topic,kind in SENSORS.items():
            self.create_subscription(kind,PREFIX+topic,lambda msg,n=topic:self.input(n,msg),qos_profile_sensor_data)
        for topic,kind in OUTPUTS.items():
            self.create_subscription(kind,PREFIX+topic,lambda msg,n=topic:self.output(n,msg),
                                     qos_profile_sensor_data if kind is Image else 5)
        self.create_subscription(TFMessage,"/tf_static",self.transform,
                                 rclpy.qos.QoSProfile(depth=10,durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL))
        if opt.debug:
            self.path=self.create_publisher(RosPath,PREFIX+"estimated_path",5)
            self.estimated=[]
            if opt.truth:
                self.truth_path=self.create_publisher(RosPath,PREFIX+"reference_path",5)
                self.reference=World(opt.scenario,opt.length,opt.seed)
                self.reference_points=[]
        self.create_subscription(TFMessage,"/tf",self.dynamic_transform,20)
        self.create_timer(1.,self.graph_capture)

    def graph_capture(self):
        self.graph=dict(nodes=self.get_node_names_and_namespaces(),
                        topics={t:[self.count_publishers(t),self.count_subscribers(t)]
                                for t,_ in self.get_topic_names_and_types() if t.startswith(PREFIX)})

    def transform(self,message):
        for t in message.transforms:
            if t.child_frame_id.startswith("b5_demo/"):
                self.rows.append(["tf_static",stamp_ns(t.header.stamp),0,0,[t.header.frame_id,t.child_frame_id]])

    def dynamic_transform(self,message):
        for t in message.transforms:
            if t.header.frame_id==FRAMES["odom"] and t.child_frame_id==FRAMES["base_link"]:
                p,q=t.transform.translation,t.transform.rotation
                self.rows.append(["tf",stamp_ns(t.header.stamp),0,0,[p.x,p.y,2*np.arctan2(q.z,q.w)]])

    def input(self,topic,msg):
        self.rows.append([topic,stamp_ns(msg.header.stamp),self.get_clock().now().nanoseconds,time.monotonic_ns(),{}])

    def output(self,topic,msg):
        stamp,obj=fields(topic,msg)
        self.rows.append([topic,stamp,self.get_clock().now().nanoseconds,time.monotonic_ns(),obj])
        if topic=="odom" and self.opt.debug:
            self.display(msg,stamp)

    def display(self,msg,stamp):
        if len(self.estimated) and stamp<=stamp_ns(self.estimated[-1].header.stamp):
            self.estimated.clear()
            if self.opt.truth:
                self.reference_points.clear()
        if round((stamp-self.opt.ros)/1e6)%100>2:
            return
        pose=PoseStamped()
        pose.header=msg.header
        pose.header.frame_id=FRAMES["odom"]
        pose.pose=msg.pose.pose
        self.estimated=(self.estimated+[pose])[-400:]
        self.path.publish(RosPath(header=pose.header,poses=self.estimated))
        if self.opt.truth:
            x,y,heading=self.reference.at([(stamp-self.opt.ros)/1e9])[0,:3]
            truth=PoseStamped(header=pose.header)
            truth.pose.position.x,truth.pose.position.y=x,y
            truth.pose.orientation.z,truth.pose.orientation.w=np.sin(heading/2),np.cos(heading/2)
            self.reference_points=(self.reference_points+[truth])[-400:]
            self.truth_path.publish(RosPath(header=pose.header,poses=self.reference_points))


def worker(opt):
    cv2.setNumThreads(1)
    rows=[]
    halted=False
    def stop(*_):
        nonlocal halted
        halted=True
    signal.signal(signal.SIGINT,stop)
    rclpy.init(args=node_args(opt.role,opt.debug,opt.known_free,opt.clock_reset),
               signal_handler_options=SignalHandlerOptions.NO)
    def trace(*args):
        if opt.role=="lane":
            phase,stamp=args
            rows.append([phase,stamp_ns(stamp),time.monotonic_ns()])
        elif opt.role=="state":
            stamp,*values=args
            rows.append([stamp_ns(stamp),*values])
        else:
            rows.append(list(args))
    classes=dict(lane=LaneDetection,obstacle=ObstacleDetection,state=StateEstimation)
    node=Feed(opt,rows) if opt.role.startswith("feed_") else Monitor(opt,rows) if opt.role=="monitor" else classes[opt.role](trace=trace)
    start=time.process_time()
    try:
        while not halted and time.monotonic_ns()<opt.mono+int((opt.length+2.)*1e9):
            rclpy.spin_once(node,timeout_sec=.04)
    finally:
        cpu=time.process_time()-start
        graph=getattr(node,"graph",{})
        node.destroy_node()
        rclpy.try_shutdown()
        opt.output.write_text(json.dumps(dict(rows=rows,cpu_s=cpu,peak_rss_kib=resource.getrusage(
            resource.RUSAGE_SELF).ru_maxrss,graph=graph)))


def options():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role",choices=("feed_motion","feed_optical","monitor","lane","obstacle","state"))
    parser.add_argument("output",type=Path)
    parser.add_argument("--scenario",required=True)
    parser.add_argument("--length",type=float,required=True)
    parser.add_argument("--mono",type=int,required=True)
    parser.add_argument("--ros",type=int,required=True)
    parser.add_argument("--seed",type=int,default=443)
    parser.add_argument("--debug",action="store_true")
    parser.add_argument("--truth",action="store_true")
    parser.add_argument("--known-free",action="store_true")
    parser.add_argument("--clock-reset",action="store_true")
    parser.add_argument("--stress",action="store_true")
    parser.add_argument("--instantaneous-scan",action="store_true")
    return parser.parse_args()


if __name__=="__main__":
    worker(options())
