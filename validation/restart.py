"""Isolated empty-world RGB and time-only reset probe. Never resets an active course."""
from collections import defaultdict
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, CameraInfo, JointState, Imu


def ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def main():
    partition = f'reset_probe_{os.getpid()}'
    os.environ['GZ_PARTITION'] = partition
    rclpy.init()
    node = rclpy.create_node('restart_probe')
    seen = defaultdict(list)
    encoding = set()

    def receive(topic, msg):
        seen[topic].append(ns(msg.clock if topic=='/clock' else msg.header.stamp))
        if topic == '/camera/image_raw':
            encoding.add((msg.encoding, len(msg.data)))
    def callback(topic):
        return lambda msg: receive(topic,msg)

    for key, kind in {'/clock':Clock, '/imu/data':Imu, '/joint_states':JointState,
                      '/sim/imu/raw':Imu,'/sim/joint_states/raw':JointState,
                      '/camera/image_raw':Image, '/camera/camera_info':CameraInfo}.items():
        node.create_subscription(kind,key,callback(key),qos_profile_sensor_data)

    def wait(condition, timeout=50):
        end = time.monotonic()+timeout
        while not condition():
            if time.monotonic()>end:
                raise TimeoutError('simulation clock stalled')
            rclpy.spin_once(node, timeout_sec=.1)

    def window(seconds):
        start = seen['/clock'][-1]
        seen.clear()
        wall = time.monotonic()
        wait(lambda: seen['/clock'] and seen['/clock'][-1] >= start + seconds*1e9)
        elapsed = time.monotonic()-wall
        return dict(start_ns=start,wall_s=elapsed,encoding=list(encoding),
                    counts={k:len(v) for k,v in seen.items()},
                    pairs=len(set(seen['/camera/image_raw']) & set(seen['/camera/camera_info'])))
    wait(lambda: not node.count_publishers('/clock') and not node.count_publishers('/cmd_vel'))
    time.sleep(.9)
    if any(node.count_publishers(t) for t in ('/clock','/cmd_vel','/odom')):
        raise RuntimeError('Use an empty ROS domain')
    child = subprocess.Popen(['ros2','launch','mct443s_simulation','simulation.launch.py','headless:=true'],
                             start_new_session=True)
    try:
        wait(lambda: seen['/clock'] and seen['/clock'][-1] >= 2e9)
        result = {'before':window(4)}
        subprocess.run(['gz','service','-s','/world/empty/control','--reqtype','gz.msgs.WorldControl',
                        '--reptype','gz.msgs.Boolean','--timeout','3000','--req',
                        'reset: {all: false, time_only: true, model_only: false}'],check=True)
        wait(lambda: seen['/clock'][-1] < 2e9, 15)
        result['after'] = window(3)
        result['later'] = window(6)
        Path('evidence/reset.json').write_text(json.dumps(result,indent=2))
    finally:
        child.send_signal(signal.SIGINT)
        child.wait(timeout=15)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
