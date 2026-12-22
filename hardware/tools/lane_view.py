"""Camera view with a projected floor grid, for checking what the camera sees of a lane.

Open http://<pi>:8084. Needs vision_camera running with the calibration file.
The grid assumes a flat floor, the camera at height h (m) pitched down by tilt (deg)
and the robot centred and straight in a 0.40 m lane: if the tape lines sit on the
green lane-edge lines at every distance, h and tilt are right. Both can be changed
live in the page. Distances are measured along the floor from the point under the
camera lens. The display is rotated 180 deg (the sensor is mounted upside down);
/snapshot.png returns the raw, unrotated frame.

Usage: python3 lane_view.py <calibration.yaml> [--h 0.055] [--tilt 10]
Exits by itself after 20 minutes.
"""
import argparse
import json
import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import yaml

PORT, SECONDS, LANE = 8084, 1200, 0.40

parser = argparse.ArgumentParser()
parser.add_argument('calibration')
parser.add_argument('--h', type=float, default=0.055)
parser.add_argument('--tilt', type=float, default=10.0)
parser.add_argument('--yaw', type=float, default=0.0)
args = parser.parse_args()
cal = yaml.safe_load(open(args.calibration))
K = np.array(cal['camera_matrix']['data'], float).reshape(3, 3)
D = np.array(cal['distortion_coefficients']['data'], float)
W, H = cal['image_width'], cal['image_height']
# Field of view as tangent limits, from the image border, with a small margin.
_border = np.array([[[u, v]] for u in (0, W / 2, W - 1) for v in (0, H / 2, H - 1)], float)
_norm = np.abs(cv2.undistortPoints(_border, K, D).reshape(-1, 2))
FOV_X, FOV_Y = 1.05 * _norm[:, 0].max(), 1.05 * _norm[:, 1].max()

params = dict(h=args.h, tilt=args.tilt, yaw=args.yaw)
lock = threading.Lock()
cond = threading.Condition()
state = dict(raw=None, jpeg=None, seq=0, info={})
bridge = CvBridge()


def to_raw_cam(X, Y, h, tilt, yaw=0.0):
    """Floor point (X along the lane, Y left, m from the point under the lens) -> raw camera
    frame. yaw (deg, + = camera points left of the lane direction)."""
    c, s = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    X, Y = X * c + Y * s, -X * s + Y * c
    t = np.radians(tilt)
    zu = X * np.cos(t) + h * np.sin(t)
    yu = -X * np.sin(t) + h * np.cos(t)
    xu = -Y
    return np.stack([-xu, -yu, zu], -1)  # sensor upside down: raw = upright rotated 180 about z


def project(points):
    p = points.reshape(-1, 3)
    # Only points inside the field of view: the fitted distortion polynomial is valid
    # there and folds far-off-axis points back into the image.
    with np.errstate(divide='ignore', invalid='ignore'):
        ok = ((p[:, 2] > 0.02) & (np.abs(p[:, 0] / p[:, 2]) < FOV_X)
              & (np.abs(p[:, 1] / p[:, 2]) < FOV_Y))
    uv = np.full((len(p), 2), np.nan)
    if ok.any():
        uv[ok] = cv2.projectPoints(p[ok], np.zeros(3), np.zeros(3), K, D)[0].reshape(-1, 2)
    return uv


def pixel_to_floor(u, v, h, tilt, yaw=0.0):
    """Raw pixel -> floor (X, Y), or None if the ray does not hit the floor."""
    x, y = cv2.undistortPoints(np.array([[[u, v]]], float), K, D).reshape(2)
    xu, yu = -x, -y
    t = np.radians(tilt)
    # ray direction in robot axes: forward, left, up
    fwd = np.cos(t) - yu * np.sin(t)
    up = -np.sin(t) - yu * np.cos(t)
    if up >= -1e-6:
        return None
    s = h / -up
    return s * fwd, s * -xu


def coverage(h, tilt, yaw=0.0):
    info = {}
    near = pixel_to_floor(W / 2, 0, h, tilt)  # raw top row = bottom of the upright picture
    far = pixel_to_floor(W / 2, H - 1, h, tilt)
    info['nearest_floor_m'] = round(near[0], 3) if near else None
    info['farthest_floor_m'] = round(far[0], 3) if far else 'above horizon'
    for X in (0.3, 0.5, 0.8, 1.1):
        # visible width at distance X: find floor Y at the left/right image edges on that row
        uv = project(to_raw_cam(np.array([X]), np.array([0.0]), h, tilt))[0]
        if np.isnan(uv).any() or not 0 <= uv[1] < H:
            info[f'width_at_{X}m'] = 'not visible'
            continue
        left = pixel_to_floor(W - 1, uv[1], h, tilt)  # raw right edge = upright left edge
        right = pixel_to_floor(0, uv[1], h, tilt)
        info[f'width_at_{X}m'] = round(left[1] - right[1], 3) if left and right else None
    return info


def draw(raw):
    with lock:
        h, tilt, yaw = params['h'], params['tilt'], params['yaw']
    img = raw.copy()
    labels = []
    xs = np.linspace(0.05, 3.0, 300)
    for Y, colour in ((LANE / 2, (0, 255, 0)), (-LANE / 2, (0, 255, 0)), (0.0, (0, 200, 255))):
        uv = project(to_raw_cam(xs, np.full_like(xs, Y), h, tilt, yaw))
        pts = uv[~np.isnan(uv).any(1)].astype(np.int32)
        if len(pts) > 1:
            cv2.polylines(img, [pts], False, colour, 2 if Y else 1)
    ys = np.linspace(-0.6, 0.6, 61)
    for X in np.arange(0.1, 2.01, 0.1):
        uv = project(to_raw_cam(np.full_like(ys, X), ys, h, tilt, yaw))
        pts = uv[~np.isnan(uv).any(1)].astype(np.int32)
        major = abs(X * 10 - round(X * 10)) < 1e-6 and round(X * 10) % 5 == 0
        if len(pts) > 1:
            cv2.polylines(img, [pts], False, (255, 255, 255) if major else (150, 150, 150), 1)
            if major or X < 0.65:
                mid = project(to_raw_cam(np.array([X]), np.array([0.0]), h, tilt, yaw))[0]
                if not np.isnan(mid).any():
                    labels.append((f'{X:.1f} m', mid))
    img = cv2.rotate(img, cv2.ROTATE_180)
    for text, (u, v) in labels:
        p = (int(W - 1 - u) + 4, int(H - 1 - v) - 3)
        if 0 <= p[1] < H:
            cv2.putText(img, text, p, cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return img


def on_image(msg):
    with lock:
        state['raw'] = bridge.imgmsg_to_cv2(msg, 'bgr8')


def renderer():
    last = None
    while True:
        with lock:
            raw = state['raw']
        if raw is None or raw is last:
            time.sleep(0.02)
            continue
        last = raw
        ok, jpg = cv2.imencode('.jpg', draw(raw), [cv2.IMWRITE_JPEG_QUALITY, 85])
        with cond:
            state.update(jpeg=jpg.tobytes(), seq=state['seq'] + 1)
            cond.notify_all()
        time.sleep(0.2)  # ~5 Hz: the fanless Pi overheats otherwise


PAGE = '''<html><body style="margin:0;background:#111;color:#ddd;font-family:sans-serif">
<div style="padding:8px">height h <input id=h size=6> m &nbsp; tilt <input id=t size=5> deg &nbsp; yaw <input id=y size=5> deg
<button onclick="apply()">Apply</button> <span id=i style="margin-left:10px"></span></div>
<img src="/stream" style="max-width:100%">
<div style="padding:8px;font-size:13px">Green: lane edges 0.20 m left/right of the robot centre line
(orange). White/grey: floor distance from the point under the lens, every 0.1 m.</div>
<script>
async function load(){const j=await (await fetch('/params')).json();
 h.value=j.h;t.value=j.tilt;y.value=j.yaw;i.textContent=JSON.stringify(j.coverage);}
async function apply(){await fetch('/params?h='+h.value+'&tilt='+t.value+'&yaw='+y.value);load();}
load();
</script></body></html>'''.encode()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, ctype):
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == '/params':
            q = parse_qs(url.query)
            with lock:
                for key, name in (('h', 'h'), ('tilt', 'tilt'), ('yaw', 'yaw')):
                    if key in q:
                        params[name] = float(q[key][0])
                h, tilt, yaw = params['h'], params['tilt'], params['yaw']
            body = dict(h=h, tilt=tilt, yaw=yaw, coverage=coverage(h, tilt))
            self.send(json.dumps(body).encode(), 'application/json')
        elif url.path == '/snapshot.png':
            with lock:
                raw = state['raw']
            if raw is not None:
                self.send(cv2.imencode('.png', raw)[1].tobytes(), 'image/png')
        elif url.path == '/overlay.jpg':
            with cond:
                frame = state['jpeg']
            if frame:
                self.send(frame, 'image/jpeg')
        elif url.path == '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            last = -1
            try:
                while True:
                    with cond:
                        cond.wait_for(lambda: state['seq'] != last, timeout=5)
                        frame, last = state['jpeg'], state['seq']
                    if frame:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(frame)).encode() + b'\r\n\r\n' + frame + b'\r\n')
            except (BrokenPipeError, ConnectionResetError):
                pass
        else:
            self.send(PAGE, 'text/html')


rclpy.init()
node = rclpy.create_node('lane_view')
node.create_subscription(Image, '/camera/image_raw', on_image, qos_profile_sensor_data)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
threading.Thread(target=renderer, daemon=True).start()
signal.signal(signal.SIGTERM, lambda *a: os._exit(0))  # rclpy would swallow it
signal.signal(signal.SIGINT, lambda *a: os._exit(0))
timer = threading.Timer(SECONDS, lambda: os._exit(0))
timer.daemon = True
timer.start()
print(f'ready on port {PORT}; {params}; {coverage(params["h"], params["tilt"])}', flush=True)
ThreadingHTTPServer(('0.0.0.0', PORT), Handler).serve_forever()
