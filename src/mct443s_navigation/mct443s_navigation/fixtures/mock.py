"""Namespaced ROS adapter for the independent fixtures."""

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from tf2_ros import StaticTransformBroadcaster

from . import camera, lidar, motion
from .model import Rig


def camera_messages(image, rig):
    msg = CvBridge().cv2_to_imgmsg(image, encoding="bgr8")
    info = CameraInfo(width=rig.width, height=rig.height, distortion_model="plumb_bob")
    matrix = camera.intrinsics(rig)
    info.k = matrix.ravel().tolist()
    info.p = np.column_stack((matrix, np.zeros(3))).ravel().tolist()
    info.r = np.eye(3).ravel().tolist()
    info.d = [0.] * 5
    return msg, info


def scan_message(angles, ranges, rig):
    period = 1 / rig.scan_hz
    return LaserScan(angle_min=float(angles[0]), angle_max=float(angles[-1]),
                     angle_increment=float(2 * np.pi / rig.scan_size),
                     scan_time=period, time_increment=period / rig.scan_size,
                     range_min=float(rig.scan_min), range_max=float(rig.scan_max),
                     ranges=ranges.tolist())


def imu_message(gyro, accel, rig):
    msg = Imu()
    msg.orientation_covariance[0] = -1.
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = gyro.tolist()
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = accel.tolist()
    for axis in (0, 4, 8):
        msg.angular_velocity_covariance[axis] = rig.gyro_noise ** 2
        msg.linear_acceleration_covariance[axis] = rig.accel_noise ** 2
    return msg


class FixturePublisher(Node):
    def __init__(self):
        super().__init__("sensor_fixtures", namespace="/b1_mock")
        if self.get_namespace() != "/b1_mock":
            raise ValueError("Mock requires the /b1_mock namespace")
        self.rig = Rig()
        self.scenarios = {
            name: self.declare_parameter(name + "_scene", default).value
            for name, default in (("camera", "centered"), ("lidar", "ahead"),
                                  ("motion", "straight"))
        }
        rig = self.rig
        image, _ = camera.render(self.scenarios["camera"], rig)
        self.image, self.info = camera_messages(image, rig)
        angles, ranges, _ = lidar.scan(self.scenarios["lidar"], rig)
        self.scan = scan_message(angles, ranges, rig)
        self.motion = motion.measurements(self.scenarios["motion"], rig)
        self.index = {"wheel": 0, "imu": 0}
        self.sensor_publishers = {
            name: self.create_publisher(kind, "/b1_mock/" + name, qos_profile_sensor_data)
            for name, kind in (("camera/image_raw", Image), ("camera/camera_info", CameraInfo),
                               ("scan", LaserScan), ("joint_states", JointState), ("imu/data", Imu))
        }
        self.static = StaticTransformBroadcaster(self)
        # Camera optical rotation = pitch about +Y times optical basis rotation.
        c, s = np.cos(rig.camera_pitch / 2), np.sin(rig.camera_pitch / 2)
        self.static.sendTransform([
            self.transform("camera_optical", rig.camera_xyz,
                           [-float(c+s)/2, float(c+s)/2, -float(c-s)/2, float(c-s)/2]),
            self.transform("lidar", rig.lidar_xyz, [0., 0., 0., 1.]),
            self.transform("imu", rig.imu_xyz, [0., 0., 0., 1.]),
        ])
        self.epoch = self.get_clock().now()
        self.create_timer(1 / rig.camera_hz, self.publish_camera)
        self.create_timer(1 / rig.scan_hz, self.publish_scan)
        self.create_timer(1 / rig.wheel_hz, self.publish_wheels)
        self.create_timer(1 / rig.imu_hz, self.publish_imu)

    def transform(self, name, xyz, quaternion):
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "b1_mock/base_link"
        msg.child_frame_id = "b1_mock/" + name
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = map(float, xyz)
        rotation = msg.transform.rotation
        rotation.x, rotation.y, rotation.z, rotation.w = quaternion
        return msg

    def publish(self, topic, msg, frame, stamp):
        msg.header.frame_id = "b1_mock/" + frame
        msg.header.stamp = stamp.to_msg()
        self.sensor_publishers[topic].publish(msg)

    def publish_camera(self):
        stamp = self.get_clock().now()
        self.publish("camera/image_raw", self.image, "camera_optical", stamp)
        self.publish("camera/camera_info", self.info, "camera_optical", stamp)

    def publish_scan(self):
        from rclpy.duration import Duration

        stamp = self.get_clock().now() - Duration(seconds=self.scan.scan_time)
        if stamp.nanoseconds >= 0:
            self.publish("scan", self.scan, "lidar", stamp)

    def next_sample(self, stream, fields):
        times = self.motion[stream + "_time_s"]
        index = self.index[stream]
        if index >= len(times):
            return None
        from rclpy.duration import Duration

        stamp = self.epoch + Duration(seconds=float(times[index]))
        if stamp > self.get_clock().now():
            return None
        self.index[stream] += 1
        return stamp, [self.motion[field][index] for field in fields]

    def publish_wheels(self):
        sample = self.next_sample("wheel", ("joint_rad",))
        if sample:
            stamp, (positions,) = sample
            self.publish("joint_states", JointState(name=list(motion.JOINTS),
                                                   position=positions.tolist()), "base_link", stamp)

    def publish_imu(self):
        sample = self.next_sample("imu", ("gyro_radps", "accel_mps2"))
        if sample:
            stamp, values = sample
            self.publish("imu/data", imu_message(*values, self.rig), "imu", stamp)


def main():
    rclpy.init()
    node = None
    try:
        node = FixturePublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
