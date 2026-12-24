"""Localization, lane occupancy, planning and control together, without Gazebo.

A simple robot model with the real robot's size drives past boxes at random places. The
nodes' algorithms only receive noisy lane measurements, LiDAR scans and odometry. If any
obstacle position or order of lane changes were assumed, these drives would fail.
"""

from collections import deque
from pathlib import Path as File

import numpy as np
import pytest
import yaml

from amr_bringup.robot_parameters import parameters
from amr_control.core.lqr import PathLqr
from amr_control.core.motion import Limits, MotionController, Track
from amr_control.core.pure_pursuit import PurePursuit
from amr_control.core.reference import Path
from amr_localization.core.track_filter import FilterConfig, TrackFilter, expected_lane
from amr_perception.core.obstacle import Config, Scan
from amr_perception.core.occupancy import LaneOccupancyFilter, OccupancyConfig, lane_corridor, view_lane
from amr_planning.core.planner import LaneView, Planner, PlannerConfig, Position, State

SOURCE = File(__file__).resolve().parents[2]
GEOMETRY = yaml.safe_load((SOURCE/"amr_hardware/config/robot_geometry.yaml").read_text())
SIZE = {key.split("/")[-1]: value["ros__parameters"] for key, value in parameters(GEOMETRY).items()}
TASKS = {n: yaml.safe_load((SOURCE/f"amr_bringup/config/tasks/task{n}.yaml").read_text())["/**"]["ros__parameters"]
         for n in (1, 2)}
LANE, BOX, DT = .40, .20, .02
LOOKAHEAD = yaml.safe_load((SOURCE/"amr_hardware/config/lane_detection.yaml").read_text())[
    "/**/lane_detection"]["ros__parameters"]["lookahead_m"]
LIDAR = np.array([*GEOMETRY["lidar"]["xyz_from_axle_m"][:2], .1])


def scan_from(pose, boxes, rng, size=450):
    c, s = np.cos(pose[2]), np.sin(pose[2])
    origin = pose[:2]+[c*LIDAR[0], s*LIDAR[0]]
    angles = -np.pi+2*np.pi/size*np.arange(size)
    rays = np.column_stack((np.cos(angles+pose[2]), np.sin(angles+pose[2])))+1e-12
    ranges = np.full(size, 6.)  # walls of the room
    for box in boxes:
        a, b = (np.array(box)-BOX/2-origin)/rays, (np.array(box)+BOX/2-origin)/rays
        near, far = np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)
        hit = (far >= near) & (near > 0)
        ranges[hit] = np.minimum(ranges[hit], near[hit])
    ranges = ranges+rng.normal(0, .01, size)
    ranges[rng.random(size) < .02] = np.nan  # lost beams
    return Scan(ranges, angles[0], angles[-1], 2*np.pi/size, .02, 12.)


def distance_to(pose, box):
    """Distance from the robot body to a box, 0 if they touch."""
    size = SIZE["lane_occupancy"]
    e, k = np.linspace(-BOX/2, BOX/2, 15), np.full(15, BOX/2)
    points = np.concatenate([np.column_stack(p) for p in ((e, k), (e, -k), (k, e), (-k, e))])+box-pose[:2]
    c, s = np.cos(pose[2]), np.sin(pose[2])
    x, y = c*points[:, 0]+s*points[:, 1], -s*points[:, 0]+c*points[:, 1]
    return np.hypot(np.maximum(np.maximum(size["rear"]-x, x-size["front"]), 0),
                    np.maximum(np.abs(y)-size["left"], 0)).min()


def run(task, boxes, steering, seed=0, limit=90.):
    rng = np.random.default_rng(seed)
    settings = TASKS[task]
    count = settings["lane_count"]
    planner = Planner(PlannerConfig(**{k: v for k, v in settings.items() if k in PlannerConfig.__dataclass_fields__},
                                    **SIZE["task_manager"]))
    tracker = TrackFilter(FilterConfig(lane_count=count))
    occupancy = LaneOccupancyFilter(count)
    settings_lidar = OccupancyConfig()
    body = Config(**SIZE["lane_occupancy"], bands=20)
    corridor = lane_corridor(body, vars(body))
    controller = MotionController(steering, Limits(**SIZE["motion_controller"]))
    pose = np.array([0., rng.normal(0, .02), rng.normal(0, .03)])
    bias, slip = rng.normal(0, .003), rng.normal(0, .01)
    commands, images, scans, lanes, trace = deque([(0., 0.)]*3), deque(), deque(), None, []
    v = w = 0.
    tracker.start(0.)
    for i in range(1, int(limit/DT)):
        now = i*DT
        command_v, command_w = commands.popleft()
        v, w = v+.4*(command_v-v), w+.4*(command_w-w)  # wheel loops need time
        middle = pose[2]+w*DT/2
        pose = pose+[v*DT*np.cos(middle), v*DT*np.sin(middle), w*DT]
        tracker.add_odometry(now, [v*DT*(1+slip), 0., (w+bias)*DT+rng.normal(0, 1e-4)])
        if i % 2 == 0 and pose[0]+LOOKAHEAD < 10.05:  # the tape ends at 10 m
            seen = [expected_lane(np.array([*pose, 0.]), k*LANE, LOOKAHEAD)[0]+rng.normal(0, (.008, .01))
                    for k in reversed(range(count))]
            images.append((now+.08, now, [tuple(z) for z in seen]))
        while images and images[0][0] <= now:
            _, stamp, seen = images.popleft()
            tracker.add_lanes(stamp, LOOKAHEAD, seen)
        x, y, heading = tracker.mean[:3]
        if i % 5 == 0:
            scan = scan_from(pose, boxes, rng)
            views = [view_lane(scan, np.eye(3), LIDAR, y, heading, k*LANE, corridor, settings_lidar) for k in range(count)]
            seen = [LaneView(int(r.state), r.clearance if r.clearance == r.clearance else np.inf, r.clear_distance)
                    for r in occupancy.update(views)]
            scans.append((now+.04, x, seen))
        while scans and scans[0][0] <= now:
            _, scanned_at, lanes = scans.popleft()
        position = Position(tracker.accepted > 5 and tracker.distance_since_camera < 1.5, x, y, heading,
                            tuple(tracker.belief.p), tracker.distance_since_camera)
        if now > 1.:
            planner.start(position, lanes)
        plan = planner.step(position, lanes and [lane.after(max(x-scanned_at, 0.)) for lane in lanes])
        command = controller.step(now, Track(now, position.valid, x, y, heading, v, w),
                                  Path(plan.x_start, plan.length, plan.y_from, plan.y_to, plan.speed, plan.x_stop))
        commands.append((command.speed, command.turn_rate))
        trace.append((*pose, plan.state, plan.lane, min([distance_to(pose, b) for b in boxes], default=9.)))
        if plan.state == State.FINISHED and v < .005:
            break
    return np.array(trace), planner


CONTROLLERS = {"pure_pursuit": PurePursuit(), "lqr": PathLqr(DT)}


@pytest.mark.parametrize("steering", CONTROLLERS.values(), ids=CONTROLLERS)
def test_task1(steering):
    trace, planner = run(1, [], steering, seed=3)
    assert planner.finished and trace[-1, 0] > 9.95
    assert np.abs(trace[100:, 1]).max() < .03


@pytest.mark.parametrize("steering", CONTROLLERS.values(), ids=CONTROLLERS)
@pytest.mark.parametrize("seed", range(4))
def test_task2_with_boxes_at_random_places(steering, seed):
    rng = np.random.default_rng(100+seed)
    first = rng.uniform(2.2, 5.2)
    boxes = [(first, 0.), (first+rng.uniform(2.9, 4.2), LANE)]
    trace, planner = run(2, boxes, steering, seed)
    assert planner.finished, planner.step(Position(True), None)
    assert planner.changes == 2 and trace[:, 5].min() > .03
    following = trace[:, 3] == State.FOLLOW
    settled = following & (trace[:, 0] > .5)
    assert np.abs(trace[settled, 1]-trace[settled, 4]*LANE).max() < .06


def test_task2_in_a_long_hallway(monkeypatch):
    """The course of the project description. The LD06 sends nan where nothing reflects."""
    original = scan_from

    def hallway(*args):
        scan = original(*args)
        return Scan(np.where(scan.ranges > 5.5, np.nan, scan.ranges), *list(vars(scan).values())[1:])

    robot = yaml.safe_load((SOURCE/"amr_bringup/config/robot/robot.yaml").read_text())["/**/lane_occupancy"]["ros__parameters"]
    lidar = {k: v for k, v in robot.items() if k in ("no_return", "no_return_range")}
    monkeypatch.setitem(globals(), "scan_from", hallway)
    monkeypatch.setitem(SIZE, "lane_occupancy", {**SIZE["lane_occupancy"], **lidar, "min_echo_fraction": .01})
    trace, planner = run(2, [(4., 0.), (8., LANE)], CONTROLLERS["lqr"])
    assert planner.finished and planner.changes == 2 and trace[:, 5].min() > .03


@pytest.mark.parametrize("speed,seen", [(1.2, 1.), (1.4, 1.), (1.4, 9.), (2., 9.)])
def test_task2_fast_with_a_box_that_is_seen_late(monkeypatch, speed, seen):
    """The low box of 2026-12-24 gave no echo before the robot was about 1 m away."""
    original = scan_from

    def late(pose, boxes, rng):
        return original(pose, [b for i, b in enumerate(boxes) if i or b[0]-BOX/2-pose[0]-.158 < seen], rng)

    monkeypatch.setitem(globals(), "scan_from", late)
    monkeypatch.setitem(TASKS[2], "speed", speed)
    monkeypatch.setitem(SIZE, "motion_controller", {**SIZE["motion_controller"], "max_wheel_speed": 70.,
                                                    "max_acceleration": 1., "max_braking": 2., "max_turn_rate": 2.})
    trace, planner = run(2, [(4., 0.), (8., LANE)], CONTROLLERS["lqr"])
    assert planner.finished and planner.changes == 2 and trace[:, 5].min() > .03


def test_task2_without_boxes_stays_in_its_lane():
    trace, planner = run(2, [], CONTROLLERS["pure_pursuit"])
    assert planner.finished and planner.changes == 0


def test_three_boxes_need_three_changes():
    trace, planner = run(2, [(2.5, 0.), (5.4, LANE), (8.4, 0.)], CONTROLLERS["lqr"])
    assert planner.finished and planner.changes == 3 and trace[:, 5].min() > .03


def test_both_lanes_blocked_means_stop_before_the_boxes():
    trace, planner = run(2, [(3., 0.), (3., LANE)], CONTROLLERS["pure_pursuit"], limit=30.)
    assert not planner.finished and planner.changes == 0
    assert trace[:, 5].min() > .5 and abs(trace[-1, 0]-trace[-50, 0]) < .005


def test_no_configuration_file_contains_an_obstacle_position():
    for path in SOURCE.glob("amr_*/config/**/*.yaml"):
        for line in path.read_text(encoding="utf-8").splitlines():
            key = line.split("#")[0].split(":")[0].strip()
            assert not any(word in key for word in ("obstacle_x", "obstacle_pos", "box", "switches")), (path, line)
