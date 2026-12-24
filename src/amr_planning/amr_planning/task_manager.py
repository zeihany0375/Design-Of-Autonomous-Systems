"""ROS node: runs the task logic. Call the /start service to begin and /stop to pause."""

from dataclasses import asdict
import math

from amr_msgs.msg import LaneOccupancy, PathReference, TaskState, TrackState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_srvs.srv import Trigger

from .core.planner import LaneView, Planner, PlannerConfig, Position


def seconds(stamp):
    return stamp.sec + stamp.nanosec*1e-9


class TaskManager(Node):
    def __init__(self):
        super().__init__("task_manager")
        self.planner = Planner(PlannerConfig(**{k: self.param(k, v) for k, v in asdict(PlannerConfig()).items()}))
        self.max_track_age = self.param("max_track_age_s", 0.20)
        self.max_lidar_age = self.param("max_lidar_age_s", 0.35)
        self.track = self.occupancy = None
        self.said = None
        self.path = self.create_publisher(PathReference, "path_reference", 10)
        self.state = self.create_publisher(TaskState, "task_state", 10)
        self.create_subscription(TrackState, "track_state", self.read_track, 10)
        self.create_subscription(LaneOccupancy, "lane_occupancy", self.read_occupancy, 5)
        self.create_service(Trigger, "/start", self.start)
        self.create_service(Trigger, "/stop", self.stop)
        self.create_timer(1/self.param("rate_hz", 30.), self.step)

    def param(self, name, default):
        return self.declare_parameter(name, default).value

    def read_track(self, msg):
        self.track = msg

    def read_occupancy(self, msg):
        self.occupancy = msg

    def fresh(self, msg, limit):
        age = self.get_clock().now().nanoseconds*1e-9-seconds(msg.header.stamp) if msg else math.inf
        return 0 <= age <= limit

    def inputs(self):
        t = self.track
        if not self.fresh(t, self.max_track_age):
            position = Position(False, reason="no fresh odometry")
        else:
            position = Position(t.valid, t.x_m, t.y_m, t.heading_rad, tuple(t.lane_probability),
                                t.distance_since_camera_m, t.reason)
        lanes = None
        if self.fresh(self.occupancy, self.max_lidar_age) and self.occupancy.valid:
            driven = max(t.speed_mps*(seconds(t.header.stamp)-seconds(self.occupancy.header.stamp)), 0.) if t else 0.
            lanes = [LaneView(lane.state, lane.clearance_m if lane.clearance_valid else math.inf,
                              lane.clear_distance_m).after(driven)
                     for lane in self.occupancy.lanes]
        return position, lanes

    def start(self, _request, response):
        problem = self.planner.start(*self.inputs())
        response.success, response.message = not problem, problem or "started"
        return response

    def stop(self, _request, response):
        self.planner.stop()
        response.success, response.message = True, "stopped"
        return response

    def step(self):
        position, lanes = self.inputs()
        plan = self.planner.step(position, lanes)
        stamp = self.get_clock().now().to_msg()
        path = PathReference(x_start_m=plan.x_start, length_m=plan.length, y_from_m=plan.y_from, y_to_m=plan.y_to,
                             speed_mps=plan.speed, x_stop_m=plan.x_stop)
        state = TaskState(state=int(plan.state), lane=plan.lane, target_lane=plan.target_lane,
                          lane_changes=self.planner.changes, distance_m=position.x, reason=plan.reason)
        path.header.stamp = state.header.stamp = stamp
        path.header.frame_id = state.header.frame_id = "map"
        self.path.publish(path)
        self.state.publish(state)
        if (plan.state, plan.lane, plan.target_lane) != self.said:
            self.said = plan.state, plan.lane, plan.target_lane
            self.get_logger().info(f"{plan.state.name} at {position.x:.2f} m, lane {plan.lane}. {plan.reason}")


def main():
    rclpy.init()
    node = TaskManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
