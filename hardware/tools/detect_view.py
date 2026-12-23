"""Live view of the robot's own lane detection, and measurement of the camera pose.

Start `ros2 launch amr_hardware vision_bench.launch.py`, then run this and open http://<pi>:8085.
The page saves the view from several robot positions and calculates the camera tilt, sideways lean,
yaw and height from them. It does not change the robot settings. Saved positions stay in
~/.ros/mct443s/camera_positions.json until "Start again", with the pictures next to it. Exits 20 minutes after the page is closed.
"""
import json
import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import message_filters
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
import yaml

from amr_hardware.camera_pose import find_tapes, rotation, solve
from amr_hardware.geometry import default_file, load_geometry
from amr_perception.core.lane import GroundCamera, LaneConfig, detect
from amr_perception.lane_debug import overlay

PORT, SECONDS = 8085, 1200
FILE = default_file()
GEOMETRY = load_geometry(FILE, ['camera'])
RPY = GEOMETRY['camera']['rpy_deg']
RADIUS = GEOMETRY['robot']['wheel_radius_m']
X, Y, Z = GEOMETRY['camera']['xyz_from_axle_m']
SETTINGS = yaml.safe_load((FILE.parent / 'lane_detection.yaml').read_text())['/**/lane_detection']['ros__parameters']
CONFIG = LaneConfig(**{k: v for k, v in SETTINGS.items() if k in LaneConfig.__dataclass_fields__})
UPSIDE_DOWN = abs((RPY[0] + 180) % 360 - 180) > 90

changed = threading.Condition()
state = dict(frame=None, k=None, jpeg=None, seq=0, tapes=None, text='Waiting for the camera', ok=False)
STORE = Path.home() / '.ros/mct443s/camera_positions.json'
saved = [np.array(p) for p in json.loads(STORE.read_text())] if STORE.is_file() else []
used = [time.monotonic()]


def store():
    STORE.parent.mkdir(parents=True, exist_ok=True)
    STORE.write_text(json.dumps([np.array(p).tolist() for p in saved]))


def on_image(image, info):
    with changed:
        state['frame'] = CvBridge().imgmsg_to_cv2(image, 'bgr8')
        state['k'], state['d'] = np.reshape(info.k, (3, 3)), np.array(info.d)


def look():
    last = None
    while True:
        time.sleep(0.2)  # 5 pictures per second: the Pi has no fan
        with changed:
            frame, k, d = state['frame'], state['k'], state.get('d')
        if frame is None or frame is last or k[0, 0] <= 0:
            continue
        last, evidence = frame, {}
        camera = GroundCamera(k, rotation(RPY), [X, Y, Z + RADIUS], d)
        result = detect(frame, camera, CONFIG, evidence)
        tapes = find_tapes(frame, k, d, CONFIG, RPY, Z + RADIUS)
        picture = overlay(frame, result, evidence, camera, CONFIG, text=False)
        if UPSIDE_DOWN:
            picture = cv2.rotate(picture, cv2.ROTATE_180)
        text = f'LANE LOST: {result.reason}'
        if result.valid:
            lane = min(result.lanes, key=lambda one: abs(one.center_y_m))
            side = 'left' if lane.center_y_m > 0 else 'right'
            text = (f'LANE FOUND. Its centre is {abs(lane.center_y_m) * 100:.1f} cm to the {side} of the robot, '
                    f'angle {np.degrees(lane.heading_error_rad):+.1f} deg, '
                    f'measured lane width {(lane.left_y_m - lane.right_y_m) * 100:.1f} cm')
        if not tapes:
            text += '. Two clear tapes are not visible, this position cannot be saved.'
        elif not result.valid:
            text = ('LANE LOST, but both tapes are visible, so this position can be saved. '
                    'The camera angle in the robot settings is probably wrong. Measure it with this page.')
        jpeg = cv2.imencode('.jpg', picture, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
        with changed:
            state.update(jpeg=jpeg, seq=state['seq'] + 1, tapes=tapes, text=text, ok=result.valid)
            changed.notify_all()


def save():
    with changed:
        if state['tapes'] is None:
            return 'Not saved: two clear tapes must be visible.'
        saved.append(state['tapes'])
        store()
        cv2.imwrite(str(STORE.with_name(f'position_{len(saved)}.png')), state['frame'])
        return f'Position {len(saved)} saved.'


def calculate():
    with changed:
        pictures, k = list(saved), state['k']
    try:
        pose = solve(pictures, k, RPY, Z + RADIUS, CONFIG.lane_width)
    except ValueError as error:
        return f'{error}.'
    if pose.error_px > 1.5 or pose.uncertainty_deg > 0.4:
        return (f'Not reliable yet (error {pose.error_px:.2f} px, uncertainty {pose.uncertainty_deg:.2f} deg). '
                'Save more positions further left and right, and check that the tapes are straight and 40 cm apart.')
    roll, pitch, yaw = pose.rpy_deg
    return (f'rpy_deg: [{roll:.1f}, {pitch:.1f}, {yaw:.1f}], lens height {pose.height_m * 1000:.1f} mm '
            f'(now rpy_deg: {RPY}, {(Z + RADIUS) * 1000:.1f} mm). {len(pictures)} positions, '
            f'error {pose.error_px:.2f} px, uncertainty {pose.uncertainty_deg:.2f} deg')


def clear():
    with changed:
        saved.clear()
        store()
    return 'Saved positions removed.'


PAGE = b'''<html><body style="margin:0;background:#111;color:#ddd;font-family:sans-serif">
<div id=t style="padding:10px;font-size:19px"></div><img src="/stream" style="max-width:100%">
<div style="padding:10px"><button onclick="go('save')">Save this position</button>
<button onclick="go('calculate')">Calculate camera pose</button> <button onclick="go('clear')">Start again</button>
<span id=n></span><p id=m style="font-size:18px"></p></div>
<script>
async function go(a){m.textContent=await (await fetch('/'+a,{method:'POST'})).text()}
async function tick(){try{const s=await (await fetch('/state')).json();t.textContent=s.text;n.textContent=s.saved+' saved';
t.style.color=s.ok?'#7f7':'#f77'}catch(e){t.textContent='No connection. Is detect_view.py still running on the Pi?'}setTimeout(tick,300)}tick()
</script></body></html>'''


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, kind='text/plain'):
        self.send_response(200)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        action = {'/save': save, '/calculate': calculate, '/clear': clear}.get(self.path)
        if action is None:
            self.send_error(404)
            return
        answer = action()
        print(answer, flush=True)
        self.send(answer.encode())

    def do_GET(self):
        if self.path == '/state':
            with changed:
                used[0] = time.monotonic()
                body = json.dumps(dict(text=state['text'], ok=bool(state['ok']), saved=len(saved)))
            self.send(body.encode(), 'application/json')
        elif self.path == '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            last = -1
            try:
                while True:
                    with changed:
                        changed.wait_for(lambda: state['seq'] != last, timeout=5)
                        jpeg, last = state['jpeg'], state['seq']
                    if jpeg:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif self.path == '/':
            self.send(PAGE, 'text/html')
        else:
            self.send_error(404)


rclpy.init()
node = rclpy.create_node('detect_view')
streams = [message_filters.Subscriber(node, kind, topic, qos_profile=qos_profile_sensor_data)
           for kind, topic in ((Image, '/camera/image_raw'), (CameraInfo, '/camera/camera_info'))]
sync = message_filters.TimeSynchronizer(streams, 5)
sync.registerCallback(on_image)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
threading.Thread(target=look, daemon=True).start()
for name in (signal.SIGTERM, signal.SIGINT):
    signal.signal(name, lambda *a: os._exit(0))  # rclpy would swallow it


def stop_when_unused():
    while time.monotonic() - used[0] < SECONDS:
        time.sleep(5)
    print('Stopped: the page was not open for 20 minutes. Saved positions are kept.', flush=True)
    os._exit(0)


threading.Thread(target=stop_when_unused, daemon=True).start()
print(f'Open http://<address of the Pi>:{PORT} in a browser. Ctrl+C to stop. '
      f'{len(saved)} positions saved earlier.', flush=True)
ThreadingHTTPServer(('0.0.0.0', PORT), Handler).serve_forever()
