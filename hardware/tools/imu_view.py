"""Throwaway live IMU viewer (port 8082): heading dial + yaw rate in the robot frame.

Subscribes /imu/data, rotates into base_link with TF, removes the gyro bias measured
during the first 3 s (robot must be still), integrates yaw. Exits after 600 s.
"""
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener

STATE = dict(status="waiting for data", rate=0.0, heading=0.0, roll=0.0, pitch=0.0,
             bias=0.0, hz=0.0, t=0.0)
LOCK = threading.Lock()


class Viewer(Node):
    def __init__(self):
        super().__init__("imu_view")
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.rot = None
        self.calib = []
        self.bias = None
        self.last = None
        self.heading = 0.0
        self.count = 0
        self.t_count = time.time()
        self.create_subscription(Imu, "/imu/data", self.cb, qos_profile_sensor_data)

    def reset(self):
        self.heading = 0.0

    def cb(self, m):
        if self.rot is None:
            try:
                q = self.buf.lookup_transform("base_link", m.header.frame_id, rclpy.time.Time()).transform.rotation
                self.rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            except Exception:
                return
        g = self.rot @ [m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]
        a = self.rot @ [m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z]
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.count += 1
        now = time.time()
        with LOCK:
            if now - self.t_count >= 1.0:
                STATE["hz"] = self.count / (now - self.t_count)
                self.count, self.t_count = 0, now
            if self.bias is None:
                self.calib.append(g[2])
                STATE["status"] = f"calibrating - keep the robot STILL ({len(self.calib) / 200:.1f} / 3 s)"
                if len(self.calib) >= 600:
                    self.bias = float(np.mean(self.calib))
                    STATE["bias"] = math.degrees(self.bias)
                    STATE["status"] = "READY - rotate the robot"
                self.last = t
                return
            rate = g[2] - self.bias
            if self.last is not None:
                self.heading += rate * (t - self.last)
            self.last = t
            STATE.update(rate=math.degrees(rate), heading=math.degrees(self.heading),
                         roll=math.degrees(math.atan2(a[1], a[2])),
                         pitch=math.degrees(math.atan2(-a[0], math.hypot(a[1], a[2]))), t=now)


PAGE = """<!doctype html><html><head><title>IMU live</title><style>
body{font-family:sans-serif;background:#111;color:#eee;text-align:center}
#s{font-size:22px;margin:10px}.n{font-size:40px;font-weight:bold}
button{font-size:18px;padding:8px 18px;margin:8px}</style></head><body>
<div id=s>...</div><canvas id=c width=420 height=420></canvas>
<div>Heading <span class=n id=h>0</span>&deg; &nbsp; Turn rate <span class=n id=r>0</span>&deg;/s</div>
<div id=x></div><button onclick="fetch('/reset')">Reset heading to 0</button>
<p>Turning LEFT (counter-clockwise seen from above) should make the heading go POSITIVE.</p>
<script>
const c=document.getElementById('c').getContext('2d');
function draw(d){const W=420,R=180;c.clearRect(0,0,W,W);c.save();c.translate(W/2,W/2);
c.strokeStyle='#555';c.lineWidth=2;c.beginPath();c.arc(0,0,R,0,7);c.stroke();
c.fillStyle='#aaa';c.font='16px sans-serif';c.textAlign='center';
for(let a=-135;a<=180;a+=45){const t=a*Math.PI/180;c.fillText((a>0?'+':'')+a,-Math.sin(t)*(R+22),-Math.cos(t)*(R+22)+5);}
const t=-d.heading*Math.PI/180;c.rotate(t);c.fillStyle='#3a8';c.beginPath();
c.moveTo(0,-R+10);c.lineTo(22,30);c.lineTo(-22,30);c.closePath();c.fill();
c.fillStyle='#fff';c.fillText('FRONT',0,-R+40);c.restore();}
async function tick(){try{const d=await (await fetch('/imu.json')).json();
document.getElementById('s').textContent=d.status+'  ('+d.hz.toFixed(0)+' Hz)';
document.getElementById('h').textContent=(d.heading>0?'+':'')+d.heading.toFixed(1);
document.getElementById('r').textContent=(d.rate>0?'+':'')+d.rate.toFixed(1);
document.getElementById('x').textContent='tilt: roll '+d.roll.toFixed(1)+'\\u00b0, pitch '+d.pitch.toFixed(1)+'\\u00b0 | gyro bias removed '+d.bias.toFixed(2)+'\\u00b0/s';
draw(d);}catch(e){}setTimeout(tick,100);}tick();
</script></body></html>"""


def serve(node):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/imu.json":
                with LOCK:
                    body = json.dumps(STATE).encode()
                ctype = "application/json"
            elif self.path == "/reset":
                with LOCK:
                    node.reset()
                body, ctype = b"ok", "text/plain"
            else:
                body, ctype = PAGE.encode(), "text/html"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

    srv = ThreadingHTTPServer(("0.0.0.0", 8082), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    rclpy.init()
    node = Viewer()
    srv = serve(node)
    end = time.time() + 600
    while time.time() < end and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)
    srv.shutdown()


main()
