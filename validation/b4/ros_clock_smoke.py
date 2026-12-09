"""Exercise ROS time activation, resets and stale/invalid outputs on a private clock."""

import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from mct443s_navigation.state_estimation import StateEstimation


def run():
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true", "-p", "method:=M1",
                     "-r", "/clock:=/b4_dev/test_clock"])
    est = StateEstimation()
    probe = Node("b4_clock_probe", use_global_arguments=False)
    clock = probe.create_publisher(Clock, "/b4_dev/test_clock", 10)
    wheel = probe.create_publisher(JointState, "/joint_states", 10)
    received = []
    probe.create_subscription(Odometry, "/b4_dev/odom", received.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(est)
    executor.add_node(probe)

    def wait(predicate):
        deadline = time.monotonic()+3
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        assert predicate()

    def stamp(ns):
        msg = Clock()
        msg.clock.sec, msg.clock.nanosec = divmod(ns, 10**9)
        clock.publish(msg)
        wait(lambda: est.get_clock().now().nanoseconds == ns)
        return msg.clock

    def position(ns, displacement):
        header = stamp(ns)
        msg = JointState(name=["Left_Wheel_Joint", "Right_Wheel_Joint"],
                         position=[-displacement, displacement])
        msg.header.stamp = header
        wheel.publish(msg)

    try:
        wait(lambda: clock.get_subscription_count() and wheel.get_subscription_count()
             and est.publisher.get_subscription_count())
        position(5_000_000_000, 0.)
        wait(lambda: est.estimator.previous is not None)
        position(5_020_000_000, .1)
        wait(lambda: len(received) == 1)
        assert est.estimator.history.query(5.02) is not None
        stamp(5_140_000_000)
        wait(lambda: est.estimator.status == "INVALID")
        assert len(received) == 1 and not est.estimator.history.entries
        stamp(4_000_000_000)
        wait(lambda: est.estimator.previous is None and est.estimator.status == "INITIALIZING")
        position(4_020_000_000, 0.)
        wait(lambda: est.estimator.previous is not None)
        position(4_040_000_000, .1)
        wait(lambda: len(received) == 2)
        assert received[-1].header.stamp.sec == 4
        stamp(6_000_000_000)
        assert not est.estimator.history.entries and est.estimator.previous is None
        print("PASS: isolated ROS clock, stale invalidation, backward and forward jumps")
    finally:
        executor.shutdown()
        est.destroy_node()
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    run()
