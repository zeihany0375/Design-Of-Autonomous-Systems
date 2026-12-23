"""ROS node: how free is every lane ahead of the robot?

Needs the LiDAR scan and the robot position on the track. The result is what the
task manager uses to choose when to change lane and to which side.
"""

from collections import deque
from dataclasses import asdict

from amr_msgs.msg import LaneOccupancy, LaneStatus, TrackState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .core.obstacle import Config
from .core.occupancy import (LaneOccupancyFilter, OccupancyConfig, lane_corridor, remove_own_body, view_lane)
from .transforms import rotation_matrix, scan_from_message


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


class LaneOccupancyNode(Node):
    def __init__(self):
        super().__init__("lane_occupancy")
        body = {key: self.param(key, value) for key, value in asdict(Config(bands=20)).items()}
        self.body = Config(**body)
        self.corridor = lane_corridor(self.body, body)
        self.config = OccupancyConfig(**{key: self.param(key, value)
                                         for key, value in asdict(OccupancyConfig()).items()})
        self.lane_count = self.param("lane_count", 2)
        self.lane_spacing = self.param("lane_spacing", 0.40)
        self.base = self.param("base_frame", "base_footprint")
        self.max_track_gap = self.param("max_track_gap_s", 0.15)
        self.filter = LaneOccupancyFilter(self.lane_count, self.config)
        self.track = deque(maxlen=100)
        self.last_scan = 0.
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(LaneOccupancy, "lane_occupancy", 5)
        self.create_subscription(TrackState, "track_state", self.read_track, 10)
        self.create_subscription(LaserScan, self.param("scan_topic", "/scan"), self.process,
                                 qos_profile_sensor_data)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def read_track(self, msg):
        if self.track and seconds(msg.header.stamp) < seconds(self.track[-1].header.stamp):
            self.track.clear()
            self.filter.reset()
            self.last_scan = 0.
        self.track.append(msg)

    def pose_at(self, stamp):
        """Lateral position and heading at the scan time, or None."""
        if not self.track:
            return None
        state = min(self.track, key=lambda item: abs(seconds(item.header.stamp)-stamp))
        dt = stamp-seconds(state.header.stamp)
        if not state.valid or abs(dt) > self.max_track_gap:
            return None
        return (state.y_m + state.speed_mps*state.heading_rad*dt, state.heading_rad + state.yaw_rate_radps*dt)

    def process(self, msg):
        stamp = seconds(msg.header.stamp)
        age = self.get_clock().now().nanoseconds*1e-9-stamp
        if stamp <= self.last_scan or not 0 <= age <= self.body.stale_s:
            return
        self.last_scan = stamp
        pose = self.pose_at(stamp)
        if pose is None:
            return self.publish(msg, reason="robot position on the track is not available")
        try:
            tf = self.buffer.lookup_transform(self.base, msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
            rotation = rotation_matrix(tf.rotation)
        except (TransformException, ValueError):
            return self.publish(msg, reason="LiDAR mounting transform is not available")
        origin = [tf.translation.x, tf.translation.y, tf.translation.z]
        scan = remove_own_body(scan_from_message(msg), rotation, origin, self.body)
        views = [view_lane(scan, rotation, origin, *pose, lane*self.lane_spacing, self.corridor, self.config)
                 for lane in range(self.lane_count)]
        if None in views:
            return self.publish(msg, reason="invalid scan")
        self.publish(msg, self.filter.update(views))

    def publish(self, scan, results=(), reason=""):
        message = LaneOccupancy(valid=bool(results), reason=reason)
        message.header.stamp = scan.header.stamp
        message.header.frame_id = "map"
        message.lanes = [LaneStatus(
            lane=lane, state=int(r.state), occupied_probability=r.probability,
            clearance_valid=r.clearance == r.clearance, clearance_m=float(r.clearance),
            clear_distance_m=float(r.clear_distance)) for lane, r in enumerate(results)]
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = LaneOccupancyNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
