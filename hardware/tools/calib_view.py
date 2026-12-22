"""Chessboard capture helper for camera calibration: open http://<pi>:8083.

Needs vision_camera running (collect_calibration:=true). Shows /camera/image_raw
with the detected board drawn on it, outlines of the poses saved so far, and a
Save button. Save stores the raw, unrotated frame as PNG, but only when the same
detector calibrate_vision fit uses finds the full board in that frame. The
display is rotated 180 deg so it looks upright; saved images are not rotated.

Usage: python3 calib_view.py <folder> [--corners 9 6]
Then: ros2 run mct443s_hardware calibrate_vision fit <folder> --corners 9 6 ...
Exits by itself after 20 minutes.
"""
import argparse
import json
import os
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

PORT, SECONDS = 8083, 1200

parser = argparse.ArgumentParser()
parser.add_argument('folder', type=Path)
parser.add_argument('--corners', type=int, nargs=2, default=(9, 6))
args = parser.parse_args()
PATTERN = tuple(args.corners)
args.folder.mkdir(parents=True, exist_ok=True)

cond = threading.Condition()
state = dict(raw=None, raw_stamp=None, jpeg=None, seq=0, found=False, sharp=0.0,
             saved=[], message='waiting for camera...')
lock = threading.Lock()
bridge = CvBridge()

# Reload outlines of poses already in the folder, so a restart keeps coverage.
for p in sorted(args.folder.glob('*.png')):
    g = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
    ok, c = cv2.findChessboardCornersSB(g, PATTERN) if g is not None else (False, None)
    if ok:
        state['saved'].append((p.name, c.reshape(-1, 2)))


def outline(c):
    c = c.reshape(PATTERN[1], PATTERN[0], 2)
    return np.array([c[0, 0], c[0, -1], c[-1, -1], c[-1, 0]], np.int32)


def on_image(msg):
    with lock:
        state['raw'] = bridge.imgmsg_to_cv2(msg, 'bgr8')
        state['raw_stamp'] = msg.header.stamp


def detector():
    last = None
    while True:
        with lock:
            raw = state['raw']
        if raw is None or raw is last:
            time.sleep(0.01)
            continue
        last = raw
        time.sleep(0.2)  # ~5 Hz preview: a fanless Pi 5 overheats at 30 Hz
        gray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(
            gray, PATTERN, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK
            | cv2.CALIB_CB_NORMALIZE_IMAGE)
        sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        view = raw.copy()
        for _, c in state['saved']:
            cv2.polylines(view, [outline(c)], True, (255, 160, 0), 1)
        cv2.drawChessboardCorners(view, PATTERN, corners, found)
        view = cv2.rotate(view, cv2.ROTATE_180)
        ok, jpg = cv2.imencode('.jpg', view, [cv2.IMWRITE_JPEG_QUALITY, 80])
        with cond:
            state.update(jpeg=jpg.tobytes(), found=bool(found), sharp=sharp,
                         seq=state['seq'] + 1)
            cond.notify_all()


def save():
    with lock:
        raw, stamp = state['raw'], state['raw_stamp']
    if raw is None:
        return 'no image yet'
    gray = cv2.cvtColor(raw, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(gray, PATTERN)
    if not ok:
        return 'NOT saved: full board not detected in this frame (hold still, whole board visible)'
    name = f'{stamp.sec}-{stamp.nanosec:09d}.png'
    if not cv2.imwrite(str(args.folder / name), raw):
        return 'NOT saved: write failed'
    state['saved'].append((name, corners.reshape(-1, 2)))
    print('saved', name, flush=True)
    return f'saved #{len(state["saved"])}: {name}'


PAGE = '''<html><body style="margin:0;background:#111;color:#ddd;font-family:sans-serif">
<div style="padding:8px"><button id=b style="font-size:20px;padding:6px 20px">Save pose</button>
<span id=s style="margin-left:12px;font-size:18px"></span><div id=m style="margin-top:6px"></div></div>
<img src="/stream" style="max-width:100%">
<script>
const s=document.getElementById('s'),m=document.getElementById('m');
document.getElementById('b').onclick=async()=>{m.textContent='saving...';
 m.textContent=(await (await fetch('/save',{method:'POST'})).json()).message};
setInterval(async()=>{try{const j=await (await fetch('/state')).json();
 s.innerHTML=(j.found?'<b style="color:#4c4">BOARD FOUND</b>':'<b style="color:#c44">no full board</b>')
 +` &nbsp; saved: ${j.saved} &nbsp; sharpness: ${j.sharp.toFixed(0)}`;}catch(e){}},300);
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

    def do_POST(self):
        if self.path == '/save':
            self.send(json.dumps(dict(message=save())).encode(), 'application/json')

    def do_GET(self):
        if self.path == '/state':
            self.send(json.dumps(dict(found=state['found'], sharp=state['sharp'],
                                      saved=len(state['saved']))).encode(), 'application/json')
            return
        if self.path != '/stream':
            self.send(PAGE, 'text/html')
            return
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


rclpy.init()
node = rclpy.create_node('calib_view')
node.create_subscription(Image, '/camera/image_raw', on_image, qos_profile_sensor_data)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
threading.Thread(target=detector, daemon=True).start()
signal.signal(signal.SIGTERM, lambda *a: os._exit(0))  # rclpy would swallow it
signal.signal(signal.SIGINT, lambda *a: os._exit(0))
timer = threading.Timer(SECONDS, lambda: os._exit(0))
timer.daemon = True
timer.start()
print(f'ready on port {PORT}, saving to {args.folder}, {len(state["saved"])} poses already there',
      flush=True)
ThreadingHTTPServer(('0.0.0.0', PORT), Handler).serve_forever()
