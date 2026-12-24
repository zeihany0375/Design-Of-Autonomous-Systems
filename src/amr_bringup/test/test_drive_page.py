"""The control page with a pretended robot: prepare, start, result, stop, and wrong input."""

from http.server import ThreadingHTTPServer
import json
from pathlib import Path
import signal
import sys
import threading
import time
from types import SimpleNamespace as Message
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from amr_bringup.drive_page import Link, Robot, Trials, handler, launch_arguments
from amr_bringup.drive_report import summary

FAKE = [sys.executable, str(Path(__file__).with_name("fake_robot.py"))]


def test_settings_become_launch_arguments():
    assert launch_arguments(dict(task="task1", control="hybrid", speed=1.2, distance="", tune={"allowed_e_y": .01},
                                 full_power=True)) == [
        "task:=task1", "control:=hybrid", "speed:=1.2", "tune:=allowed_e_y=0.01", "full_power:=true"]
    assert "distance:=5" in launch_arguments(dict(speed="0.8", distance="5"))


@pytest.mark.parametrize("wrong", [dict(speed=""), dict(speed="nan"), dict(speed=-1), dict(speed=1, distance="x"),
                                   dict(speed=1, task="task3"), dict(speed=1, control="; ls"),
                                   dict(speed=1, tune={"a:=b": 1}), dict(speed=1, tune={"max_braking": "x"})])
def test_wrong_settings_are_refused(wrong):
    with pytest.raises(ValueError):
        launch_arguments(wrong)


@pytest.fixture
def page(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "93")
    import rclpy
    rclpy.init()
    robot = Robot(Trials(tmp_path/"trials.json"), FAKE, tmp_path)
    link = Link(robot)
    threading.Thread(target=rclpy.spin, args=(link.node,), daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", 0), handler(robot, link, lambda: b"page", dict))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def post(path, body=None, headers=None):
        request = Request(f"http://127.0.0.1:{server.server_port}{path}", json.dumps(body or {}).encode(),
                          {"X-Robot": "1"} if headers is None else headers)
        try:
            return json.loads(urlopen(request, timeout=5).read())
        except HTTPError as error:
            return error.code

    def until(what, limit=10.):
        end = time.monotonic()+limit
        while time.monotonic() < end:
            state = json.loads(urlopen(f"http://127.0.0.1:{server.server_port}/state", timeout=5).read())
            if what(state):
                return state
            time.sleep(.05)
        raise AssertionError(state)
    yield Message(post=post, until=until, robot=robot, folder=tmp_path)
    robot.close()
    until(lambda s: s["phase"] == "off")
    server.shutdown()
    rclpy.shutdown()


def test_a_drive_closes_itself_and_is_listed(page):
    assert page.post("/launch", dict(speed=2, distance=1), headers={}) == 403  # another web page cannot do this
    assert page.post("/start") == {"message": "Prepare the robot first."}
    page.post("/launch", dict(speed=2, distance=1))
    assert page.post("/launch", dict(speed=2, distance=1)) == 400  # only once
    page.until(lambda s: s["ready"])
    assert page.post("/start") == {"message": "Driving."}
    state = page.until(lambda s: s["phase"] == "off")
    assert state["trials"][0]["number"] == 1 and state["trials"][0]["settings"]["speed"] == 2
    page.post("/note", dict(number=1, note="touched left"))
    assert Trials(page.folder/"trials.json").rows[0]["note"] == "touched left"


@pytest.mark.parametrize("how", [signal.SIG_DFL, signal.SIG_IGN], ids=["terminal", "background"])
def test_stop_is_quick(page, how):
    before = signal.signal(signal.SIGINT, how)  # the page may have been started in the background
    page.post("/launch", dict(speed=.5, distance=10))
    page.until(lambda s: s["ready"])
    page.post("/start")
    page.until(lambda s: s.get("x", 0) > .2)
    begin = time.monotonic()
    page.post("/stop")
    page.robot.process.wait(3)
    signal.signal(signal.SIGINT, before)
    assert time.monotonic()-begin < 1.5
    page.until(lambda s: s["phase"] == "off")


def test_a_robot_that_lost_its_position_is_closed(page):
    page.post("/launch", dict(speed=1, distance=10, tune={"max_braking": 9}))
    page.until(lambda s: s["ready"])
    page.post("/start")
    state = page.until(lambda s: s["phase"] == "closing" or s["phase"] == "off")
    assert "no odometry" in state["message"] or state["phase"] == "off"


def test_result_of_a_recording():
    track = [(i*.02, Message(valid=True, x_m=i*.02, y_m=.01 if i > 45 else .04, speed_mps=1., lane=0,
                             distance_since_camera_m=.1)) for i in range(200)]
    messages = {"/track_state": track, "/wheel_command": [(t, Message(left_radps=30., right_radps=30.)) for t, _ in track],
                "/task_state": [(3.98, Message(state=4, reason=""))], "/lane_info": [(1., Message(valid=True)), (2., Message(valid=False))],
                "/motor_voltage": [(1., Message(data=[7., 8.]))], "/rosout": []}
    result = summary(messages)
    assert result["finished"] and result["speed_mps"] == 1. and result["off_centre_cm"] == 1.
    assert result["lane_percent"] == 50 and result["volts"] == [7., 8.]
    messages["/task_state"] = [(3.98, Message(state=3, reason="no odometry"))]
    messages["/rosout"] = [(3.97, Message(level=30, name="state_estimation", msg="No position: implausible wheel increment"))]
    assert "implausible" in summary(messages)["why"] and not summary(messages)["finished"]
    assert "line_seconds" not in result  # it ended at 4 m
    for t, m in track:
        m.x_m *= 3
    assert summary(messages)["line_seconds"] == pytest.approx(10/3, abs=.01)
    messages["/wheel_command"] = []
    assert summary(messages) is None


def test_camera_picture_shows_the_lane():
    cv2 = pytest.importorskip("cv2")
    from amr_bringup.drive_page import draw
    from cv_bridge import CvBridge
    file = Path(__file__).parents[2]/"amr_hardware/test/granite_1.png"
    picture = cv2.imread(str(file))
    height, width = picture.shape[:2]
    info = Message(k=[520., 0., width/2, 0., 520., height/2, 0., 0., 1.], d=[0.]*5)
    jpeg = draw(CvBridge().cv2_to_imgmsg(picture, "bgr8"), info)
    assert jpeg[:2] == b"\xff\xd8" and len(jpeg) > 5000
