"""Control page of the robot. Run it on the Pi and open http://<address of the Pi>:8090 on a laptop or phone.

  ros2 run amr_bringup drive_page

It starts and closes robot.launch.py, sends /start and /stop, shows the camera while the robot stands, and
lists the result of every drive. The results are kept in ~/.ros/mct443s/trials.json.
"""

from collections import deque
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory
import yaml

from amr_bringup.drive_report import report

PORT = 8090
HOME = Path("~/.ros/mct443s").expanduser()
# A program started in the background ignores the interrupt signal, and so would everything it starts.
HEAR_INTERRUPT = ["env", "--default-signal=INT"]
LAUNCH = ["ros2", "launch", "amr_bringup", "robot.launch.py"]
CONTROLLERS = ("speed_loop", "hybrid")
WAITING, FOLLOW, CHANGE, HOLD, FINISHED = range(5)


def number(value, low, high, name):
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"{name} must be a number") from None
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{name} must be from {low:g} to {high:g}")
    return value


def launch_arguments(wanted):
    """Settings from the page as arguments of robot.launch.py."""
    task, control = wanted.get("task", "task1"), wanted.get("control", "hybrid")
    if task not in ("task1", "task2") or control not in CONTROLLERS:
        raise ValueError("unknown task or controller")
    arguments = [f"task:={task}", f"control:={control}", f"speed:={number(wanted.get('speed'), .05, 3., 'Speed'):g}"]
    if wanted.get("distance") not in (None, ""):
        arguments.append(f"distance:={number(wanted['distance'], .3, 50., 'Distance'):g}")
    tune = []
    for name, value in (wanted.get("tune") or {}).items():
        if not re.fullmatch(r"[a-z_]{1,40}", name):
            raise ValueError("unknown setting")
        low = {"trigger_clearance": .9, "change_length": .5}.get(name, 0.)  # smaller cannot work
        tune.append(f"{name}={number(value, low, 1000., name):g}")
    if tune:
        arguments.append("tune:="+",".join(tune))
    if wanted.get("full_power"):
        arguments.append("full_power:=true")
    return arguments


def defaults():
    """Present values of the controller settings, for the page."""
    from amr_control.core.motion import Limits
    from amr_control.core.pure_pursuit import PurePursuit
    folder = Path(get_package_share_directory("amr_bringup"))/"config"
    limits = {k: v for k, v in asdict(Limits(wheel_radius=1., track_width=1.)).items()}
    result = {}
    for control in CONTROLLERS:
        file = yaml.safe_load((folder/f"control_{control}.yaml").read_text())
        result[control] = {**limits, **asdict(PurePursuit()), **file["/**/motion_controller"]["ros__parameters"]}
    result["task2"] = yaml.safe_load((folder/"tasks/task2.yaml").read_text())["/**"]["ros__parameters"]
    return result


class Trials:
    def __init__(self, file=HOME/"trials.json"):
        self.file, self.lock = Path(file), threading.Lock()
        try:
            self.rows = json.loads(self.file.read_text())
        except (OSError, ValueError):
            self.rows = []

    def save(self):
        self.file.parent.mkdir(parents=True, exist_ok=True)
        part = self.file.with_suffix(".part")
        part.write_text(json.dumps(self.rows, indent=1))
        part.replace(self.file)

    def add(self, row):
        with self.lock:
            self.rows.append(dict(row, number=len(self.rows)+1, note=""))
            self.save()

    def note(self, which, text):
        with self.lock:
            for row in self.rows:
                if row["number"] == which:
                    row["note"] = str(text)[:200]
            self.save()


class Robot:
    """The launch process and what is known about the robot."""

    def __init__(self, trials, command=LAUNCH, drives=HOME/"drives"):
        self.trials, self.command, self.drives = trials, list(command), Path(drives)
        self.lock = threading.RLock()
        self.process = None
        self.phase = "off"  # off, starting, driving, closing
        self.message = "The robot is off."
        self.log = deque(maxlen=300)
        self.forget()

    def forget(self):
        self.track = self.task = self.occupancy = None
        self.lanes = deque(maxlen=45)
        self.ended = None

    def launch(self, wanted):
        arguments = launch_arguments(wanted)
        with self.lock:
            if self.phase != "off":
                raise ValueError("The robot is already running. Close it first.")
            self.forget()
            self.log.clear()
            self.settings, self.arguments, self.began, self.drove = wanted, arguments, time.time(), False
            self.process = subprocess.Popen([*HEAR_INTERRUPT, *self.command, *arguments], stdin=subprocess.DEVNULL, text=True,
                                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, errors="replace",
                                            start_new_session=True)
            self.phase, self.message = "starting", "Starting. Do not touch the robot."
            threading.Thread(target=self.follow, args=(self.process,), daemon=True).start()

    def follow(self, process):
        for line in process.stdout:
            self.log.append(line.rstrip()[:400])
        process.wait()
        with self.lock:
            drove, self.phase = self.drove, "closing"
            text = next((line.split("(see debug for traceback): ")[-1] for line in self.log
                         if "Caught exception in launch" in line), "")
        if drove:
            self.message = "Reading the recording."
            self.record_result()
        with self.lock:
            self.phase, self.process = "off", None
            self.message = text or ("Ready for the next drive." if drove else "The robot is off.")

    def record_result(self):
        row = dict(time=time.strftime("%d %b %H:%M", time.localtime(self.began)), settings=self.settings)
        folders = [f for f in self.drives.glob("*") if f.is_dir() and f.stat().st_ctime >= self.began-1]
        try:
            if not folders:
                raise FileNotFoundError("none was made")
            folder = max(folders, key=lambda f: f.stat().st_ctime)
            row.update(recording=folder.name, result=report(folder))
        except Exception as error:  # the drive counts even if its recording cannot be read
            row.update(result=None, problem=f"Recording not readable: {error}"[:200])
        self.trials.add(row)

    def close(self, message="Closing."):
        with self.lock:
            process = self.process
            if process is None or self.phase == "closing":
                return
            self.phase, self.message = "closing", message
        process.send_signal(signal.SIGINT)
        threading.Thread(target=self.insist, args=(process,), daemon=True).start()

    @staticmethod
    def insist(process):
        """robot.launch.py ends its nodes by itself. If it hangs, end everything it started."""
        for wait, name in ((8, signal.SIGTERM), (4, signal.SIGKILL)):
            try:
                process.wait(wait)
                return
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, name)
                except ProcessLookupError:
                    return

    def started(self):
        with self.lock:
            self.phase, self.drove, self.message = "driving", True, "Driving."

    def watch(self):
        """Called 10 times per second. Closes the launch after a drive, so the Pi stays cool."""
        with self.lock:
            if self.phase != "driving" or self.task is None:
                return
            lost = self.track is not None and not self.track.valid
            over = "Finished." if self.task.state == FINISHED else f"Stopped: {self.track.reason}" if lost else ""
            if not over:
                self.ended = None
            elif self.ended is None:
                self.ended = time.monotonic()
            elif time.monotonic()-self.ended > (1. if self.task.state == FINISHED else 3.):
                self.close(over)

    def state(self):
        with self.lock:
            track, task, lanes = self.track, self.task, list(self.lanes)
            status = dict(phase=self.phase, message=self.message, ready=False, celsius=celsius())
            if self.phase in ("starting", "driving") and track is not None:
                status.update(valid=track.valid, reason=track.reason, x=track.x_m, y=track.y_m, speed=track.speed_mps,
                              ready=self.phase == "starting" and track.valid)
            if lanes:
                status["lane_percent"] = round(100*sum(lanes)/len(lanes))
            if task is not None:
                status.update(state=task.state, lane=task.lane, why=task.reason)
            if self.occupancy is not None:
                status["lanes"] = [dict(state=int(lane.state), clear=round(float(lane.clear_distance_m), 2))
                                   for lane in self.occupancy.lanes]
            status["log"] = [line for line in self.log if re.search(r"WARN|ERROR|Traceback|Error:", line)][-6:]
        status["trials"] = self.trials.rows[-60:]
        return status


def celsius():
    try:
        return round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text())/1000)
    except (OSError, ValueError):
        return None


class Link:
    """ROS side. Pictures are only read while the robot stands, because they cost the Pi much time."""

    def __init__(self, robot):
        import rclpy
        from amr_msgs.msg import LaneInfo, LaneOccupancy, TaskState, TrackState
        from rclpy.qos import qos_profile_sensor_data
        from std_srvs.srv import Trigger
        self.robot, self.Trigger = robot, Trigger
        self.node = rclpy.create_node("drive_page")
        self.picture, self.asked, self.subscriptions, self.looked, self.camera_info = None, 0., [], 0., None
        for kind, topic, use in ((TrackState, "/track_state", lambda m: setattr(robot, "track", m)),
                                 (TaskState, "/task_state", lambda m: setattr(robot, "task", m)),
                                 (LaneOccupancy, "/lane_occupancy", lambda m: setattr(robot, "occupancy", m)),
                                 (LaneInfo, "/lane_info", lambda m: robot.lanes.append(m.valid))):
            self.node.create_subscription(kind, topic, use, qos_profile_sensor_data)
        self.start_service = self.node.create_client(Trigger, "/start")
        self.stop_service = self.node.create_client(Trigger, "/stop")
        self.node.create_timer(.1, self.tick)

    def tick(self):
        self.robot.watch()
        wanted = self.robot.phase == "starting" and time.monotonic()-self.asked < 3.
        if wanted and not self.subscriptions:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import CameraInfo, Image
            self.subscriptions = [
                self.node.create_subscription(CameraInfo, "/camera/camera_info", self.read_info, qos_profile_sensor_data),
                self.node.create_subscription(Image, "/camera/image_raw", self.read_image, qos_profile_sensor_data)]
        elif not wanted and self.subscriptions:
            for subscription in self.subscriptions:
                self.node.destroy_subscription(subscription)
            self.subscriptions, self.picture = [], None

    def read_info(self, msg):
        self.camera_info = msg

    def read_image(self, msg):
        if time.monotonic()-self.looked < .5 or self.camera_info is None:
            return
        self.looked = time.monotonic()
        self.picture = draw(msg, self.camera_info)

    def call(self, client, wait):
        if not client.service_is_ready():
            return False, "The robot is not ready yet."
        done = threading.Event()
        future = client.call_async(self.Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        if not done.wait(wait):
            return False, "The robot did not answer."
        return future.result().success, future.result().message

    def start(self):
        if self.robot.phase != "starting":
            return "Prepare the robot first."
        success, text = self.call(self.start_service, 3.)
        if not success:
            return f"Not started: {text}"
        self.robot.started()
        return "Driving."

    def stop(self):
        """Two ways at once: closing the launch makes the ESP32 brake hard, and /stop slows down if that fails."""
        if self.stop_service.service_is_ready():
            self.stop_service.call_async(self.Trigger.Request())
        self.robot.close("Stopped by you.")
        return "Stopped by you."


def draw(image, info):
    import cv2
    from cv_bridge import CvBridge
    import numpy as np
    from amr_hardware.camera_pose import rotation
    from amr_hardware.geometry import default_file, load_geometry
    from amr_perception.core.lane import GroundCamera, LaneConfig, detect
    from amr_perception.lane_debug import overlay
    file = default_file()
    geometry = load_geometry(file, ["camera"])
    settings = yaml.safe_load((file.parent/"lane_detection.yaml").read_text())["/**/lane_detection"]["ros__parameters"]
    config = LaneConfig(**{k: v for k, v in settings.items() if k in LaneConfig.__dataclass_fields__})
    frame = CvBridge().imgmsg_to_cv2(image, "bgr8")
    x, y, z = geometry["camera"]["xyz_from_axle_m"]
    rpy = geometry["camera"]["rpy_deg"]
    camera = GroundCamera(np.reshape(info.k, (3, 3)), rotation(rpy), [x, y, z+geometry["robot"]["wheel_radius_m"]],
                          np.array(info.d))
    picture = overlay(frame, detect(frame, camera, config), {}, camera, config, text=False)
    if abs((rpy[0]+180) % 360-180) > 90:
        picture = cv2.rotate(picture, cv2.ROTATE_180)
    return cv2.imencode(".jpg", picture, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()


def handler(robot, link, page, first):
    """`page` and `first` are read for every request, so a refresh shows an installed update."""
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, body, kind="application/json", code=200):
            body = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                self.send(page(), "text/html; charset=utf-8")
            elif path == "/state":
                self.send(robot.state())
            elif path == "/defaults":
                self.send(first())
            elif path == "/camera.jpg":
                link.asked = time.monotonic()
                self.send(link.picture or b"", "image/jpeg", 200 if link.picture else 404)
            else:
                self.send_error(404)

        def do_POST(self):
            # Another web page cannot add this header, so it cannot drive the robot.
            if self.headers.get("X-Robot") != "1":
                self.send_error(403)
                return
            try:
                length = min(int(self.headers.get("Content-Length") or 0), 10000)
                wanted = json.loads(self.rfile.read(length) or b"{}")
                if self.path == "/launch":
                    robot.launch(wanted)
                    text = "Starting."
                elif self.path == "/start":
                    text = link.start()
                elif self.path == "/stop":
                    text = link.stop()
                elif self.path == "/note":
                    robot.trials.note(int(wanted["number"]), wanted.get("note", ""))
                    text = "Saved."
                else:
                    self.send_error(404)
                    return
            except (ValueError, KeyError, TypeError, AttributeError) as error:
                self.send(dict(error=str(error)), code=400)
                return
            self.send(dict(message=text))
    return Handler


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    robot = Robot(Trials())
    link = Link(robot)
    threading.Thread(target=rclpy.spin, args=(link.node,), daemon=True).start()
    page = Path(__file__).with_name("drive_page.html").read_bytes
    server = ThreadingHTTPServer(("0.0.0.0", PORT), handler(robot, link, page, defaults))
    server.daemon_threads = True

    def leave(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, leave)
    print(f"Open http://<address of the Pi>:{PORT} in a browser. Ctrl+C closes the page and the robot.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        process = robot.process
        robot.close()
        if process:
            print("Closing the robot.", flush=True)
            for _ in range(200):
                if robot.phase == "off":
                    break
                time.sleep(.1)
        os._exit(0)  # the ROS thread would complain when Python ends normally


if __name__ == "__main__":
    main()
