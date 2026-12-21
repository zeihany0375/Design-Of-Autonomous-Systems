"""Collect a single isolated live trial in B4 format. Run from the workspace root."""
import argparse
import csv
from dataclasses import asdict
from functools import partial
from concurrent.futures import ThreadPoolExecutor
import json
import math
import numpy as np
import os
from pathlib import Path
import shutil
import signal
import sys
import subprocess
import time
from xml.etree import ElementTree
from tempfile import TemporaryDirectory

import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rclpy.signals import SignalHandlerOptions
import rosbag2_py as rb
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu, LaserScan, CameraInfo, Image
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from gz.transport13 import Node as Transport
from gz.msgs10.pose_v_pb2 import Pose_V

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/mct443s_simulation/scripts'))
from run_course import CourseLaunch, COURSE_SPEEDS, interrupt

NS = 10**9
STREAMS = {'/clock': Clock, '/imu/data': Imu, '/joint_states': JointState,
           '/cmd_vel': Twist, '/odom': Odometry, '/perception/diagnostics': DiagnosticArray,
           '/perception/dev/lane_info': String, '/perception/dev/obstacle_info': String,
           '/scan': LaserScan, '/camera/camera_info': CameraInfo, '/camera/image_raw': Image}
# Constant twists are for identification in the empty world only.
MOTIONS = {'straight': (.25, 0.), 'rotation': (0., 1.), 'curve': (.20, .5), 'stationary': (0., 0.)}


def nanos(stamp):
    return stamp.sec*NS + stamp.nanosec


class Trial(CourseLaunch):
    def __init__(self, workspace, args):
        super().__init__(workspace, args.course)
        self.args = args
        self.events, self.truth, self.frames = [], [], []
        self.last_image = -NS
        self.slip_patches = []
        os.environ['GZ_PARTITION'] = self.partition
        self.transport = Transport()
        self.topic = f'/world/{self.course}/dynamic_pose/info'
        self.transport.subscribe(Pose_V, self.topic, self.pose)
        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, kind in STREAMS.items():
            if name != '/clock':
                self.create_subscription(kind, name, partial(self.record, name),
                                         qos_profile_sensor_data if kind is Image else qos)

    def world_file(self, scene_broadcaster):
        source = super().world_file(scene_broadcaster)
        if not self.args.motion_only:
            return source
        tree = ElementTree.parse(source)
        world = tree.find('world')
        # No rendered sensors in empty-world characterization. Keep 1 ms integration.
        world.remove(world.find("plugin[@filename='gz-sim-sensors-system']"))
        world.find('physics/real_time_factor').text = '0.5'
        path = self.workspace/'motion.sdf'
        tree.write(path)
        return path

    def pose(self, msg):
        stamp = msg.header.stamp
        t = stamp.sec*NS + stamp.nsec
        for pose in msg.pose:
            if pose.name == 'auto_car' and (not self.truth or t > self.truth[-1][0]):
                p, q = pose.position, pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                self.truth.append((t, pose.name, p.x, p.y, yaw, p.z, q.x, q.y, q.z, q.w))

    def on_clock(self, msg):
        super().on_clock(msg)
        self.record('/clock', msg)

    def record(self, name, msg):
        clock = round(self.clock*NS)
        t = nanos(msg.header.stamp) if hasattr(msg, 'header') else clock
        if name == '/camera/image_raw':
            self.frames.append((t, time.monotonic_ns(), msg.encoding))
            if t-self.last_image < NS and not self.args.full_camera:
                return
            self.last_image = t
        self.events.append((clock, t, time.monotonic_ns(), name, serialize_message(msg)))

    def spin_until(self, ready, timeout):
        deadline = time.monotonic() + timeout
        while not ready():
            if time.monotonic() > deadline:
                raise TimeoutError(f'Trial timed out at {self.clock:.3f} s. {self.estimator_status}')
            self.check_children()
            rclpy.spin_once(self, timeout_sec=.1)

    def delay(self, seconds):
        end = self.clock + seconds
        self.spin_until(lambda: self.clock >= end, 45 + seconds*12)

    def set_slip_patch(self, rng, index):
        # Random patches affect both drive wheel contacts like local changes in flooring.
        compliance = self.args.slip_compliance if rng.random() < .25 else 0.0
        request = (f'entity: {{name: "auto_car", type: MODEL}} '
                   f'slip_compliance_lateral: {compliance} slip_compliance_longitudinal: {compliance}')
        result = subprocess.run(
            ["gz", "service", "-s", f"/world/{self.course}/wheel_slip/blocking",
             "--reqtype", "gz.msgs.WheelSlipParametersCmd", "--reptype", "gz.msgs.Boolean",
             "--timeout", "1500", "--req", request],
            env=self.environment, capture_output=True, text=True, timeout=3)
        if result.returncode or "data: true" not in result.stdout:
            raise RuntimeError(f"Gazebo rejected slip patch: {result.stdout} {result.stderr}")
        self.slip_patches.append(dict(index=index, compliance=compliance,
                                      truth_stamp_ns=self.truth[-1][0]))
        print("Slip patch", self.slip_patches[-1], flush=True)

    def conduct(self):
        args = self.args
        if args.random_slip:
            compliance = args.slip_compliance
            args.slip_compliance = 1e-9
            try:
                self.bringup(args)
            finally:
                args.slip_compliance = compliance
        else:
            self.bringup(args)
        self.spin_until(lambda: len(self.truth) > 5, 30)
        if args.trajectory == 'stationary':
            self.delay(10.)
        else:
            self.calibrate()
            self.delay(.4)
            if args.trajectory in COURSE_SPEEDS:
                controller = self.start_controller(args)
                self.spin_until(lambda: controller.poll() is not None, 480)
                if controller.returncode:
                    raise RuntimeError('Course failed')
                del self.children['controller']
            else:
                publisher = self.create_publisher(Twist, '/cmd_vel', 10)
                self.spin_until(lambda: publisher.get_subscription_count() > 0, 10)
                command = Twist()
                v, w = MOTIONS[args.trajectory]
                command.linear.x, command.angular.z = v, w
                duration = args.distance / (v or .09425*abs(w))
                start = self.clock
                end = start + duration
                rng = np.random.default_rng(np.random.SeedSequence(args.sensor_noise_seed, spawn_key=(173,)))
                print('Characterization', v, w, duration, flush=True)
                with ThreadPoolExecutor(max_workers=1) as patch_worker:
                    self.drive_motion(publisher, command, end, start, rng, patch_worker)
            self.delay(1.5)
        self.save()

    def drive_motion(self, publisher, command, end, start, rng, patch_worker):
        patch_index = -1
        v = command.linear.x
        try:
            while self.clock < end:
                if self.args.random_slip:
                    index = int((self.clock-start) * v / .25 + 1e-9)
                    if index != patch_index:
                        future = patch_worker.submit(self.set_slip_patch, rng, index)
                        self.spin_until(future.done, 4)
                        future.result()
                        patch_index = index
                publisher.publish(command)
                self.delay(min(.05, end-self.clock))
        finally:
            for _ in range(3):
                publisher.publish(Twist())
                self.delay(.05)

    def save(self):
        dst = self.args.output
        self.transport.unsubscribe(self.topic)
        if len(self.truth) < 2:
            raise RuntimeError('No independent model poses')
        def table(name, columns, rows):
            with (dst/name).open('w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(columns.split())
                writer.writerows(rows)
        table('truth.csv', 'stamp_ns entity x_m y_m yaw_rad z_m qx qy qz qw', self.truth)
        table('images.csv', 'stamp_ns wall_ns encoding', self.frames)
        shutil.copy(self.workspace/'perception.yaml', dst/'gazebo_perception.yaml')
        args = self.args
        meta = dict(disturbance_model='gz::sim::systems::WheelSlip', motion_only=args.motion_only,
                    trajectory=args.trajectory, distance_m=args.distance, condition=args.condition,
                    seed=args.sensor_noise_seed, encoder_counts=self.noise.encoder.counts_per_revolution,
                    sensor_noise=asdict(self.noise), truth_point='base_footprint', profile=args.sensor_noise_profile,
                    slip_compliance=args.slip_compliance if args.condition == 'disturbed' else None,
                    twist=MOTIONS.get(args.trajectory), speed=args.speed, full_camera=args.full_camera,
                    random_slip=args.random_slip, slip_patches=self.slip_patches)
        (dst/'metadata.json').write_text(json.dumps(meta, indent=2))
        bag = rb.SequentialWriter()
        bag.open(rb.StorageOptions(uri=str(dst/'bag'), storage_id='mcap'), rb.ConverterOptions('cdr','cdr'))
        for i, (topic, kind) in enumerate(STREAMS.items()):
            name = f"{kind.__module__.split('.')[0]}/msg/{kind.__name__}"
            bag.create_topic(rb.TopicMetadata(i, topic, name, 'cdr'))
        timing = []
        arrival = 0
        # Retain actual observer clock and wall arrivals. Never replay a sample before
        # its acquisition when DDS dispatches the sensor ahead of /clock.
        for clock, t, wall, name, payload in self.events:
            if self.truth[0][0] <= t <= self.truth[-1][0]:
                arrival = max(arrival, clock, t)
                bag.write(name, payload, arrival)
                timing.append((name, t, clock, arrival, wall))
        bag.close()
        table('delivery.csv', 'topic stamp_ns clock_ns bag_ns wall_ns', timing)
        print('Saved', dst, len(timing), 'messages and', len(self.truth), 'truth samples', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory', choices=[*MOTIONS, *COURSE_SPEEDS])
    parser.add_argument('output', type=Path)
    parser.add_argument('--condition', choices=['reference','disturbed'], default='reference')
    parser.add_argument('--slip-compliance', type=float, default=2.0)
    parser.add_argument('--random-slip', action='store_true',
                        help='Sample random 0.25 m low-traction patches during disturbed straight trials')
    parser.add_argument('--motion-noise-per-m', type=float,
                        help='Override the simulation motion variance coefficient k in metres')
    parser.add_argument('--distance', type=float, default=1., help='Mean absolute wheel travel target, m')
    parser.add_argument('--profile', choices=['baseline','nominal','stress'], default='baseline', dest='sensor_noise_profile')
    parser.add_argument('--seed', type=int, default=443, dest='sensor_noise_seed')
    parser.add_argument('--overrides', default='', dest='sensor_noise_overrides')
    parser.add_argument('--gui', action='store_false', dest='headless')
    parser.add_argument('--full-camera', action='store_true', help='Store all frames in memory before writing')
    args = parser.parse_args()
    if not 0 < args.distance <= 5:
        parser.error('Choose a distance in (0, 5] m')
    if not math.isfinite(args.slip_compliance) or args.slip_compliance <= 0:
        parser.error("--slip-compliance must be finite and positive")
    if args.random_slip and (args.trajectory != "straight" or args.condition != "disturbed"):
        parser.error("--random-slip requires a disturbed straight trial")
    args.course = args.trajectory if args.trajectory in COURSE_SPEEDS else 'empty'
    if args.full_camera and args.trajectory in ("straight", "rotation", "curve"):
        parser.error("Rendered sensors are disabled during controlled motion")
    args.motion_only = args.trajectory in ("straight", "rotation", "curve")
    args.speed = COURSE_SPEEDS.get(args.course)
    if args.speed:
        args.distance = 10.
    scene = os.environ.get('MCT443S_SCENE_BROADCASTER')
    args.scene_broadcaster = Path(scene) if scene else None
    args.output.mkdir(parents=True)
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        with TemporaryDirectory() as tmp:
            session = Trial(Path(tmp), args)
            try:
                session.conduct()
            finally:
                session.close()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
