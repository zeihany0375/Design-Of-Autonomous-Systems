"""Cross-process check of confirmed and uncertain measurements at 10 Hz."""

import argparse
import json
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray

from mct443s_navigation.fixtures.mock import FixturePublisher, scan_message
from mct443s_navigation.fixtures.model import Rig
from mct443s_navigation.fixtures.obstacle_cases import Shape, sample


def run(debug):
    node=rclpy.create_node("b3_r1_smoke")
    rig=Rig()
    results={}
    stale={}
    markers=set()
    topic="/b3_dev/obstacle_info"
    output=node.create_publisher(LaserScan,"/b1_mock/scan",qos_profile_sensor_data)
    tf=StaticTransformBroadcaster(node)
    tf.sendTransform(FixturePublisher.transform(node,"lidar",rig.lidar_xyz,[0.,0.,0.,1.]))

    def receive(msg):
        def reject(token):
            raise ValueError(f"Nonstandard JSON number {token}")
        data=json.loads(msg.data,parse_constant=reject)
        header=data["header"]
        assert header["frame_id"]=="b1_mock/base_link"
        stamp=(header["stamp"]["sec"],header["stamp"]["nanosec"])
        (stale if data["reason"]=="stale scan" else results)[stamp]=data

    node.create_subscription(String,topic,receive,5)
    if debug:
        node.create_subscription(MarkerArray,"/b3_dev/debug_markers",
            lambda array: markers.add((array.markers[0].header.stamp.sec,
                                       array.markers[0].header.stamp.nanosec)),1)
    exe=Path(get_package_prefix("mct443s_navigation"))/"lib/mct443s_navigation/obstacle_detection"
    process=subprocess.Popen([str(exe),"--ros-args","-p","scan_topic:=/b1_mock/scan",
                              "-p","base_frame:=b1_mock/base_link","-p","publish_development:=true",
                              "-p","no_return:='inf'","-p",f"publish_debug:={str(debug).lower()}"])
    published=[]
    scene_stamps=[]

    def wait(predicate,timeout):
        deadline=time.monotonic()+timeout
        while not predicate() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.015)
        return predicate()

    def publish(shapes=(),spike=None,frame="b1_mock/lidar"):
        angles,ranges,*_=sample(shapes)
        if spike is not None:
            ranges[225]=spike
        msg=scan_message(angles,ranges,rig)
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.header.frame_id=frame
        key=(msg.header.stamp.sec,msg.header.stamp.nanosec)
        published.append(time.monotonic())
        output.publish(msg)
        return key

    try:
        assert wait(lambda: output.get_subscription_count()>0,8.)
        # Give DDS a short discovery interval after matching the scan subscription.
        wait(lambda: False,.25)
        far=(Shape(1.8,0.,.4),)
        scenes=[((),None)]*4+[(far,.45),(far,.45),(far,None),((),.055),
                               ((),None),((),None),((),None)]
        epoch=time.monotonic()
        for i,(shapes,spike) in enumerate(scenes):
            due=epoch+i*.1
            wait(lambda: time.monotonic()>=due,.12)
            scene_stamps.append(publish(shapes,spike))
        assert wait(lambda: all(key in results for key in scene_stamps),.3), results
        assert results[scene_stamps[3]]["corridor_state"]==1
        first=results[scene_stamps[4]]
        assert first["corridor_state"]==2
        assert first["distance_valid"] and first["uncertain_clearance_valid"]
        assert first["nearest_uncertain_clearance_m"]<first["nearest_clearance_m"]
        assert first["uncertain_evidence_source"]=="measured_point"
        confirmed=results[scene_stamps[5]]
        assert confirmed["distance_valid"] and confirmed["nearest_clearance_m"]<first["nearest_clearance_m"]
        assert not confirmed["uncertain_obstacle_present"]
        assert confirmed["nearest_uncertain_clearance_m"] is None
        overlap=results[scene_stamps[7]]
        assert overlap["uncertain_clearance_valid"] and overlap["nearest_uncertain_clearance_m"]==0.
        assert wait(lambda: scene_stamps[-1] in stale,.8)
        expired=stale[scene_stamps[-1]]
        assert expired["corridor_state"]==0 and expired["nearest_clearance_m"] is None
        assert expired["nearest_uncertain_clearance_m"] is None
        missing=publish(frame="missing_scan_frame")
        assert wait(lambda: missing in results,1.)
        assert results[missing]["corridor_state"]==0 and results[missing]["uncertain_surface"] is None
        if debug:
            assert wait(lambda: scene_stamps[-1] in markers,1.) and len(markers)>0
        summary=dict(debug=debug,scans=len(scene_stamps),matched=len(scene_stamps),
                     input_hz=(len(scene_stamps)-1)/(published[len(scene_stamps)-1]-published[0]),
                     confirmed_m=first["nearest_clearance_m"],uncertain_m=first["nearest_uncertain_clearance_m"],
                     after_confirmation_m=confirmed["nearest_clearance_m"],stale_check=True,
                     missing_tf_check=True,markers_matched=len(markers.intersection(scene_stamps)))
        geometry=[{key:value for key,value in results[s].items() if key!="header"} for s in scene_stamps]
        return summary,geometry
    finally:
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=6)
        node.destroy_node()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--out",type=Path)
    args=parser.parse_args()
    rclpy.init(args=[])
    try:
        off,without=run(False)
        on,with_debug=run(True)
        assert without==with_debug
        payload=dict(debug_off=off,debug_on=on,debug_geometry_equivalence=True)
        if args.out:
            args.out.write_text(json.dumps(payload,indent=2)+"\n")
        print(json.dumps(payload))
    finally:
        rclpy.try_shutdown()


if __name__=="__main__":
    main()
