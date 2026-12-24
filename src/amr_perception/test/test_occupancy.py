from dataclasses import replace

import numpy as np
import pytest

from amr_perception.core.obstacle import Config, Scan, State
from amr_perception.core.occupancy import (LaneOccupancyFilter, LaneView, OccupancyConfig, lane_corridor,
                                           remove_own_body, view_lane)

SPACING = 0.40
BODY = Config(front=.207, rear=-.063, left=.115, right=-.115, bands=20, no_return="inf")
CORRIDOR = lane_corridor(BODY, vars(BODY))
LIDAR = np.array([.135, 0., .1])
SETTINGS = OccupancyConfig()


def cast(pose, boxes, size=450):
    """Ideal scan. Pose is (x, y, heading) on the track, boxes are (x, y, side)."""
    x, y, heading = pose
    c, s = np.cos(heading), np.sin(heading)
    origin = np.array([x+c*LIDAR[0], y+s*LIDAR[0]])
    step = 2*np.pi/size
    angles = -np.pi+step*np.arange(size)
    rays = np.column_stack((np.cos(angles+heading), np.sin(angles+heading)))+1e-12
    ranges = np.full(size, np.inf)
    for bx, by, side in boxes:
        a = (np.array([bx, by])-side/2-origin)/rays
        b = (np.array([bx, by])+side/2-origin)/rays
        near, far = np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)
        hit = (far >= near) & (near > 0)
        ranges[hit] = np.minimum(ranges[hit], near[hit])
    return Scan(ranges, -np.pi, -np.pi+step*(size-1), step, .02, 12.)


def look(pose, boxes, scans=5):
    lanes = LaneOccupancyFilter(2, SETTINGS)
    scan = cast(pose, boxes)
    for _ in range(scans):
        results = lanes.update([view_lane(scan, np.eye(3), LIDAR, pose[1], pose[2], i*SPACING, CORRIDOR, SETTINGS)
                                for i in range(2)])
    return results


@pytest.mark.parametrize("box_x", [1.7, 2.6, 3.9])
@pytest.mark.parametrize("lane", [0, 1])
def test_blocked_lane_and_clearance_follow_the_box(box_x, lane):
    results = look((0., 0., 0.), [(box_x, lane*SPACING, .2)])
    assert results[lane].state == State.BLOCKED
    assert results[lane].clearance == pytest.approx(box_x-.1-BODY.front, abs=.01)
    assert results[1-lane].state == State.CLEAR


@pytest.mark.parametrize("offset,heading", [(.08, .15), (-.08, -.15), (.2, .4)])
def test_robot_offset_and_heading_do_not_move_the_box_to_another_lane(offset, heading):
    results = look((0., offset, heading), [(1.8, 0., .2)])
    assert results[0].state == State.BLOCKED and results[1].state == State.CLEAR


def test_space_hidden_behind_a_box_is_not_called_free():
    # Box in the target lane at 2.6 m, hidden by a wide box close ahead.
    results = look((0., 0., 0.), [(.9, .1, .5), (2.6, SPACING, .2)])
    assert results[1].clear_distance < 1.


def test_solid_object_is_enough_in_one_scan_but_not_beside_the_robot():
    good = LaneView(False, False, float("nan"), 3.)
    for clearance, sure in ((.9, True), (.05, False)):
        lanes = LaneOccupancyFilter(1, SETTINGS)
        for _ in range(5):
            lanes.update([good])
        view = view_lane(cast((0., 0., 0.), [(clearance+BODY.front+.1, 0., .2)]), np.eye(3), LIDAR, 0., 0., 0., CORRIDOR, SETTINGS)
        result = lanes.update([view])[0]
        assert (result.state == State.BLOCKED) == sure and np.isnan(result.clearance) != sure


def test_single_scan_is_not_enough_and_passed_obstacle_is_forgotten():
    lanes = LaneOccupancyFilter(1, SETTINGS)
    def views(boxes):  # few echoes, as from a thin or dark object
        view = view_lane(cast((0., 0., 0.), boxes), np.eye(3), LIDAR, 0., 0., 0., CORRIDOR, SETTINGS)
        return [replace(view, sure=False)]
    for _ in range(5):
        assert lanes.update(views([]))[0].probability < .5
    first, second = (lanes.update(views([(1.5, 0., .2)]))[0] for _ in range(2))
    assert first.state != State.BLOCKED and np.isnan(first.clearance)
    assert second.state == State.BLOCKED and second.clearance > 1.  # at full speed every scan costs 0.1 m
    for _ in range(8):
        last = lanes.update(views([(-1., 0., .2)]))
    assert last[0].state == State.CLEAR


def test_obstacle_beside_the_robot_blocks_the_neighbour_lane():
    results = look((0., 0., 0.), [(.1, SPACING, .2)])
    assert results[1].state == State.BLOCKED and results[1].clearance == 0.


def test_missing_returns_are_unknown_not_free():
    corridor = replace(CORRIDOR, no_return="unknown")
    scan = cast((0., 0., 0.), [])
    view = view_lane(scan, np.eye(3), LIDAR, 0., 0., 0., corridor, SETTINGS)
    assert view.clear_distance == 0. and not view.weak
    assert LaneOccupancyFilter(1, SETTINGS).update([view])[0].state == State.UNKNOWN


def hallway(boxes=(), covered=False):
    """The LD06 reports nan where the hallway is too long for an echo."""
    scan = cast((0., 0., 0.), list(boxes))
    angles = scan.angle_min+scan.angle_increment*np.arange(len(scan.ranges))
    ranges = np.where(np.isfinite(scan.ranges), scan.ranges, np.where(np.abs(np.sin(angles)) > .3, 2., np.nan))
    return replace(scan, ranges=np.full(len(ranges), np.nan) if covered else ranges)


def look_down(scan):
    return view_lane(scan, np.eye(3), LIDAR, 0., 0., 0., replace(CORRIDOR, no_return="nan"), SETTINGS)


def test_long_hallway_without_echo_is_free_up_to_the_trusted_range():
    view = look_down(hallway())
    assert 2.4 < view.clear_distance <= 3. and not view.weak


def test_box_in_a_long_hallway_is_seen():
    view = look_down(hallway([(1.5, 0., .2)]))
    assert view.strong and view.clear_distance <= view.clearance < 1.3


def test_covered_lidar_and_own_body_are_not_free_space():
    assert look_down(hallway(covered=True)).clear_distance == 0.
    scan = hallway()
    angles = scan.angle_min+scan.angle_increment*np.arange(len(scan.ranges))
    scan.ranges[np.abs(angles) < .5] = .02  # a part of the robot in front of the LiDAR
    assert look_down(remove_own_body(scan, np.eye(3), LIDAR, BODY)).clear_distance == 0.


def test_part_behind_the_robot_is_no_obstacle_when_it_turns():
    """As on the robot: echoes 1 cm behind the rear right corner stopped it again and again."""
    body = replace(BODY, front=.158, rear=-.036, left=.1435, right=-.1435)
    scan = cast((0., 0., 0.), [])
    angles = scan.angle_min+scan.angle_increment*np.arange(len(scan.ranges))
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    part = np.array([-.043, -.115])-LIDAR[:2]
    scan.ranges[rays @ (part/np.linalg.norm(part)) > .9995] = np.linalg.norm(part)
    cleaned = remove_own_body(scan, np.eye(3), LIDAR, body)
    for heading in (-.15, 0., .15):
        assert not view_lane(cleaned, np.eye(3), LIDAR, 0., heading, 0., lane_corridor(body, vars(body)), SETTINGS).weak


def test_one_bad_scan_does_not_hide_the_free_lane():
    lanes = LaneOccupancyFilter(1, SETTINGS)
    good, bad = LaneView(False, False, float("nan"), 3.), LaneView(True, True, 0., 0.)
    for view in (good, good, good, good, bad):
        result = lanes.update([view])[0]
    assert result.state != State.BLOCKED and np.isnan(result.clearance) and result.clear_distance == 3.
    for _ in range(3):
        result = lanes.update([bad])[0]
    assert result.clear_distance == 0. and result.state != State.CLEAR


def test_own_body_returns_are_ignored():
    scan = cast((0., 0., 0.), [])
    scan.ranges[200:210] = .05
    cleaned = remove_own_body(scan, np.eye(3), LIDAR, BODY)
    assert (cleaned.ranges[200:210] == 0.).all() and np.isinf(cleaned.ranges[220])
