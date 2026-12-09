"""Run B5 adapters with instrumented replay and observation."""
import argparse
import json
from pathlib import Path
import resource
import signal
import sys
import time

import cv2
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMessage
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "b5"))
import runtime as b5
from timing import Anchor, GUARD_NS, NS, RESET_AT, due_count, guarded


def now_ns():
    return time.monotonic_ns()


class Replay(b5.Feed):
    def __init__(self, opt):
        # Bind B5's fixture transforms to the instrumented development node.
        Node.__init__(self, opt.role, namespace="/b5_demo")
        self.opt = opt
        self.world = b5.World(opt.scenario, opt.length, opt.seed)
        self.streams = opt.streams
        self.index = dict.fromkeys(self.streams, 0)
        self.trace = []
        self.anchor = Anchor(opt.mono, opt.ros)
        self.end = round(opt.length * NS)
        self.output = {topic: self.create_publisher(b5.SENSORS[topic], b5.PREFIX + topic,
                                                   b5.qos_profile_sensor_data)
                       for kind in self.streams for topic in b5.KINDS[kind]}
        owns_static = opt.static_owner is not False
        self.refresh = owns_static and opt.reset in ("backward", "forward", "explicit")
        if owns_static:
            self.static = b5.StaticTransformBroadcaster(self)
            self.static_frames = ("lidar", "imu", "camera_optical")
            self.send_static_transforms()
        self.cache = {kind: self.messages(kind, 0, 0.) for kind in opt.streams} if opt.payload else {}
        clock = Clock(clock_type=ClockType.STEADY_TIME) if opt.scheduler == "bounded" else None
        self.create_timer(.002, self.emit, clock=clock)

    def messages(self, kind, index, t):
        if kind == "camera":
            return b5.camera_messages(self.world.image(t), b5.RIG), "camera_optical"
        if kind == "scan":
            return (b5.scan_message(self.world.angles, self.world.scan(t), b5.RIG),), "lidar"
        if kind == "wheel":
            return (b5.JointState(name=list(b5.JOINTS), position=self.world.wheel(t).tolist()),), "base_link"
        return (b5.imu_message(*self.world.imu(t, index), b5.RIG),), "imu"

    def emit(self):
        elapsed = now_ns() - self.opt.mono
        if self.opt.mode == "sim" and not self.get_clock().now().nanoseconds:
            return
        if self.refresh and elapsed >= RESET_AT + GUARD_NS // 2:
            self.send_static_transforms()
            self.trace.append(dict(event="static_restored", mono=now_ns()))
            self.refresh = False
        for kind in self.streams:
            nominal_delivery = 100_000_000 if kind == "scan" else 0
            # Give the independently published simulation clock one tick to reach adapters.
            delay = nominal_delivery + (10_000_000 if self.opt.mode == "sim" else 0)
            current = now_ns() - self.opt.mono
            index = self.index[kind]
            due = due_count(index, b5.RATES[kind], current, delay, self.end)
            while due:
                offset = b5.source_ns(index, kind)
                waiting_for_reset = (self.opt.reset == "explicit" and offset >= RESET_AT
                                     and not (self.opt.output.parent / "reset-ack").exists())
                drop = waiting_for_reset or guarded(offset, current, self.opt.reset)
                late = self.opt.scheduler == "bounded" and current - offset - delay > 80_000_000
                self.index[kind] += 1
                if drop or late:
                    self.trace.append(dict(event="epoch_skip" if drop else "deadline_miss",
                                           kind=kind, index=index, scheduled=self.opt.mono + offset,
                                           due=due, mono=now_ns()))
                    if self.opt.scheduler == "r0":
                        break
                    index += 1
                    due -= 1
                    continue
                started = now_ns()
                messages, frame = self.cache[kind] if self.opt.payload else self.messages(kind, index, offset / NS)
                generated = now_ns()
                source = self.anchor.stamp(offset, self.opt.reset)
                header = Time(nanoseconds=source).to_msg()
                for topic, msg in zip(b5.KINDS[kind], messages):
                    msg.header.stamp, msg.header.frame_id = header, b5.FRAMES[frame]
                    enter = now_ns()
                    self.output[topic].publish(msg)
                    self.trace.append(dict(event="publish", topic=topic, kind=kind, index=index, source=source,
                                           scheduled=self.opt.mono + offset, ready=self.opt.mono + offset + delay,
                                           started=started, generated=generated, enter=enter,
                                           returned=now_ns(), due=due))
                break


class ClockFeed(Node):
    def __init__(self, opt):
        super().__init__("runtime_clock", namespace="/b5_demo")
        self.opt = opt
        self.anchor = Anchor(opt.mono, opt.ros)
        self.publisher = self.create_publisher(ClockMessage, b5.PREFIX + "clock", 10)
        self.trace = []
        self.reset_pending = opt.reset == "explicit"
        if self.reset_pending:
            self.reset_client = self.create_client(Trigger, b5.PREFIX + "state_estimation/reset")
        self.create_timer(.005, self.emit, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def emit(self):
        at = now_ns()
        stamp = self.anchor.stamp(at - self.opt.mono, self.opt.reset)
        self.publisher.publish(ClockMessage(clock=Time(nanoseconds=stamp).to_msg()))
        self.trace.append([at, stamp])
        if self.reset_pending and at >= self.opt.mono + RESET_AT + GUARD_NS // 2:
            if self.reset_client.service_is_ready():
                self.reset_pending = False
                self.reset_client.call_async(Trigger.Request()).add_done_callback(self.acknowledge)

    def acknowledge(self, future):
        response = future.result()
        if response.success:
            (self.opt.output.parent / "reset-ack").write_text(str(now_ns()))


class Observer(b5.Monitor):
    def __init__(self, opt, rows):
        super().__init__(opt, rows)
        if opt.split_observer:
            for subscription in list(self.subscriptions):
                if subscription.topic_name in {b5.PREFIX + name for name in b5.KINDS["camera"]}:
                    self.destroy_subscription(subscription)
        self.clock_samples = []
        self.graph_ready = None
        self.create_timer(.1, self.sample_clocks, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def sample_clocks(self):
        before = now_ns()
        wall = time.time_ns()
        ros = self.get_clock().now().nanoseconds
        after = now_ns()
        self.clock_samples.append([(before + after) // 2, wall, ros, after - before])
        if self.graph_ready is None and ros:
            ready = all(self.count_publishers(b5.PREFIX+topic) == 1 and
                        self.count_subscribers(b5.PREFIX+topic) >= int(count)
                        for topic, count in (entry.split("=", 1) for entry in self.opt.expect))
            if ready:
                self.graph_ready = now_ns()

    def output(self, topic, message):
        arrival = now_ns()
        clock = self.get_clock().now().nanoseconds
        stamp, payload = b5.fields(topic, message)
        if topic == "odom":
            payload["twist_covariance"] = list(message.twist.covariance)
        self.rows.append([topic, stamp, clock, arrival, payload])
        if topic == "odom" and self.opt.debug:
            self.display(message, stamp)


class OpticalObserver(Node):
    def __init__(self, rows):
        super().__init__("optical_input_observer", namespace="/b5_demo")
        self.rows = rows
        for topic in b5.KINDS["camera"]:
            self.create_subscription(b5.SENSORS[topic], b5.PREFIX + topic,
                                     lambda message, name=topic: self.observe(name, message),
                                     b5.qos_profile_sensor_data)

    def observe(self, topic, message):
        arrival = now_ns()
        self.rows.append([topic, b5.stamp_ns(message.header.stamp),
                          self.get_clock().now().nanoseconds, arrival, {}])


class TimestampedPublisher:
    """Trace only the primary result publisher of an unchanged adapter."""
    def __init__(self, publisher, topic, records):
        self.publisher, self.topic, self.records = publisher, topic, records

    def publish(self, message):
        stamp = b5.fields(self.topic, message)[0] if self.topic != "odom" else b5.stamp_ns(message.header.stamp)
        enter = now_ns()
        self.publisher.publish(message)
        self.records.append([stamp, enter, now_ns()])


def worker(opt):
    cv2.setNumThreads(1)
    rows, result_publish = [], []
    halt = False

    def stop(*_):
        nonlocal halt
        halt = True

    signal.signal(signal.SIGINT, stop)
    rclpy.init(args=b5.node_args(opt.role, opt.debug, clock_reset=opt.mode == "sim" and opt.role != "clock"),
               signal_handler_options=SignalHandlerOptions.NO)

    def trace(*args):
        if opt.role == "lane":
            phase, stamp = args
            rows.append([phase, b5.stamp_ns(stamp), now_ns()])
        elif opt.role == "state":
            stamp, *values = args
            rows.append([b5.stamp_ns(stamp), *values])
        else:
            rows.append(list(args))

    if opt.role.startswith("feed_"):
        node = Replay(opt)
    elif opt.role == "monitor":
        node = Observer(opt, rows)
    elif opt.role == "optical_monitor":
        node = OpticalObserver(rows)
    elif opt.role == "clock":
        node = ClockFeed(opt)
    else:
        cls, attr, topic = {"lane": (b5.LaneDetection, "dev", "lane_info"),
                            "obstacle": (b5.ObstacleDetection, "output", "obstacle_info"),
                            "state": (b5.StateEstimation, "publisher", "odom")}[opt.role]
        node = cls(trace=trace)
        setattr(node, attr, TimestampedPublisher(getattr(node, attr), topic, result_publish))

    start = time.process_time()
    wall_start = now_ns()
    deadline = opt.mono + round((opt.length + 1.) * NS)
    opt.output.with_suffix(".started").write_text(str(now_ns()))
    try:
        while not halt and now_ns() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
    finally:
        outcome = dict(rows=rows, trace=node.trace if isinstance(node, (Replay, ClockFeed)) else [],
                       result_publish=result_publish,
                       graph=getattr(node, "graph", {}), clocks=getattr(node, "clock_samples", []),
                       graph_ready=getattr(node, "graph_ready", None),
                       visited_end=now_ns() >= deadline, cpu_s=time.process_time() - start,
                       wall_s=(now_ns() - wall_start)/NS,
                       rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
        node.destroy_node()
        rclpy.try_shutdown()
        partial = opt.output.with_suffix(".part")
        partial.write_text(json.dumps(outcome))
        partial.replace(opt.output)


def options():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("role")
    parser.add_argument("output", type=Path)
    parser.add_argument("--streams", nargs="*", default=[])
    parser.add_argument("--expect", nargs="*", default=[])
    parser.add_argument("--split-observer", action="store_true")
    parser.add_argument("--static-owner", action=argparse.BooleanOptionalAction)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--length", type=float, required=True)
    parser.add_argument("--mono", type=int, required=True)
    parser.add_argument("--ros", type=int, required=True)
    parser.add_argument("--seed", type=int, default=443)
    parser.add_argument("--mode", required=True)
    parser.add_argument("--scheduler", required=True)
    parser.add_argument("--reset", default="none")
    parser.add_argument("--payload", action="store_true")
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("--truth", action="store_true")
    return parser.parse_args()


if __name__ == "__main__":
    worker(options())
