import math

import pytest

from amr_planning.core.planner import BLOCKED, CLEAR, LaneView, Planner, PlannerConfig, Position, State

FREE = LaneView(CLEAR, math.inf, 4.)


def at(x, lane=0, y=None, heading=0., since=0.):
    return Position(True, x, .4*lane if y is None else y, heading, (.98, .02) if lane == 0 else (.02, .98), since)


def box(clearance):
    return LaneView(BLOCKED, clearance, clearance)


def ready(**settings):
    planner = Planner(PlannerConfig(**settings))
    assert planner.start(at(0.), [FREE, FREE]) == ""
    return planner


def finish_change(planner, x, lane):
    return planner.step(at(x+planner.config.change_length+.01, lane), [FREE, FREE])


def test_waits_for_start_and_for_sensors():
    planner = Planner()
    assert planner.step(at(0.), [FREE, FREE]).state == State.WAITING
    assert planner.start(Position(False, reason="calibrating"), [FREE, FREE]) == "calibrating"
    assert planner.start(at(0.), None) != ""
    assert planner.start(at(0.), [FREE, FREE]) == ""
    assert planner.step(at(0.), [FREE, FREE]).speed > 0


@pytest.mark.parametrize("x", [.5, 2.3, 6.1])
def test_change_happens_where_the_obstacle_is_seen(x):
    planner = ready()
    assert planner.step(at(x), [box(2.), FREE]).state == State.FOLLOW
    plan = planner.step(at(x), [box(1.2), FREE])
    assert plan.state == State.CHANGE and plan.target_lane == 1 and plan.x_start == x


def test_any_number_of_changes_in_the_direction_that_is_free():
    planner, x = ready(), 1.
    for i in range(4):
        lane = i % 2
        views = [FREE, FREE]
        views[lane] = box(1.1)
        assert planner.step(at(x, lane), views).target_lane == 1-lane
        assert finish_change(planner, x, 1-lane).state == State.FOLLOW
        x += 2.
    assert planner.changes == 4


@pytest.mark.parametrize("lane", [0, 2])
def test_middle_lane_picks_the_free_side(lane):
    planner = Planner(PlannerConfig(lane_count=3, start_lane=1))
    planner.start(Position(True, 0., .4, 0., (.01, .98, .01)), [FREE]*3)
    views = [box(1.), box(1.1), box(1.)]
    views[lane] = FREE
    assert planner.step(Position(True, 2., .4, 0., (.01, .98, .01)), views).target_lane == lane


@pytest.mark.parametrize("other", [box(.9), LaneView(0, math.inf, .3), LaneView(CLEAR, math.inf, 1.)])
def test_does_not_enter_a_lane_that_is_blocked_or_not_visible(other):
    planner = ready()
    plan = planner.step(at(2.), [box(1.1), other])
    assert plan.state == State.HOLD and plan.target_lane == 0
    assert 2. < plan.x_stop < 2.+1.1-.8+1e-9
    assert planner.step(at(2.1), [box(1.), FREE]).state == State.CHANGE  # continues when it becomes free


def test_too_close_to_change_means_stop():
    plan = ready().step(at(2.), [box(.5), FREE])
    assert plan.state == State.HOLD and plan.x_stop == 2.


def test_change_needs_the_camera_to_confirm_it():
    planner = ready()
    planner.step(at(2.), [box(1.1), FREE])
    assert planner.step(at(3.2, 1, since=.6), [FREE, FREE]).state == State.CHANGE
    assert planner.step(at(3.7, 1, since=1.1), [FREE, FREE]).state == State.HOLD
    assert planner.step(at(3.7, 1), [FREE, FREE]).state == State.FOLLOW


def test_wall_behind_the_finish_is_not_an_obstacle():
    assert ready().step(at(9.2), [box(.9), box(.9)]).state == State.FOLLOW


def test_lost_sensors_stop_the_robot_and_it_continues_afterwards():
    planner = ready()
    assert planner.step(at(3.), None).speed == 0.
    assert planner.step(Position(False, reason="no lane"), [FREE, FREE]).speed == 0.
    assert planner.step(at(3.), [LaneView(0, math.inf, .1), FREE]).speed == 0.
    assert planner.step(at(3.), [FREE, FREE]).state == State.FOLLOW


def test_position_lost_behind_the_line_is_a_finish():
    lost = Position(False, reason="no lane")
    planner = ready(finish_overrun=.6)
    assert planner.step(at(9.9), [FREE, FREE]).state == State.FOLLOW
    assert planner.step(lost, [FREE, FREE]).state == State.HOLD  # before the line it only waits
    assert planner.step(at(10.1), [FREE, FREE]).state == State.FOLLOW
    assert planner.step(lost, [FREE, FREE]).state == State.FINISHED
    assert planner.step(at(10.2), [FREE, FREE]).speed == 0.


def test_finish_is_final():
    planner = ready()
    assert planner.step(at(10.14), [FREE, FREE]).state == State.FINISHED
    assert planner.step(at(9.9), [FREE, FREE]).speed == 0.


def test_one_lane_task_runs_without_lidar():
    planner = Planner(PlannerConfig(lane_count=1, needs_obstacle_sensing=False))
    assert planner.start(Position(True), None) == ""
    assert planner.step(Position(True, 5.), None).state == State.FOLLOW
