"""Export an active course via rqt_graph and check TF edges and publisher sets."""
import json
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rqt_graph.dotcode import RosGraphDotcodeGenerator, NODE_TOPIC_GRAPH
from rqt_graph.rosgraph2_impl import Graph
from qt_dotgraph.pydotfactory import PydotFactory
from tf2_msgs.msg import TFMessage


def main():
    course = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node('graph_export')
    edges = set()

    def watch(msg, info):
        for tf in msg.transforms:
            edges.add((tf.header.frame_id, tf.child_frame_id))

    node.create_subscription(TFMessage, '/tf', watch, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf_static', watch,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end = time.monotonic() + 4
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    graph = Graph(node)
    graph.update()
    dot = RosGraphDotcodeGenerator(node).generate_dotcode(
        graph, '/,-/graph_export', '/,-/rosout,-/parameter_events', NODE_TOPIC_GRAPH, PydotFactory(),
        rankdir='LR', ranksep=.55, quiet=False)
    if course+'_lane_test' not in dot:
        raise RuntimeError('Wait until the controller is running')
    dst = Path('evidence')
    for suffix, code in [('rqt', dot)]:
        subprocess.run(['dot','-Tsvg','-o',dst/f'{course}-{suffix}.svg'], input=code, text=True, check=True)
    topics = {}
    for topic, types in node.get_topic_names_and_types():
        if topic in ('/rosout', '/parameter_events'):
            continue
        endpoints = node.get_publishers_info_by_topic(topic)
        topics[topic] = dict(types=types, publishers=[e.node_name for e in endpoints])
    assert sorted(topics['/tf']['publishers']) == ['robot_state_publisher', 'state_estimation']
    assert topics['/tf_static']['publishers'] == ['robot_state_publisher']
    lines = ['digraph TF {rankdir=LR; node [shape=box];']
    children = set()
    for parent, child in sorted(edges):
        assert child not in children, child
        children.add(child)
        expected = 'state_estimation' if child == 'base_footprint' else 'robot_state_publisher'
        name = expected
        lines.append(f'"{parent}" -> "{child}" [label="{name}"];')
    assert 'base_footprint' in children and 'camera_optical_frame' in children
    subprocess.run(['dot','-Tsvg','-o',dst/f'{course}-tf.svg'], input='\n'.join(lines+['}']), text=True, check=True)
    (dst/f'{course}-topics.json').write_text(json.dumps(topics,indent=2))
    print(len(edges), 'TF edges', len(topics), 'topics')
    for name in ('/clock','/odom','/cmd_vel','/scan','/imu/data','/joint_states','/camera/image_raw','/camera/camera_info'):
        assert len(topics[name]['publishers']) == 1, name
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
