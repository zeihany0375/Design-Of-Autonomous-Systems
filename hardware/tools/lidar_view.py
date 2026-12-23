"""Throwaway live LiDAR viewer for the Pi: open http://<pi>:8081 in a browser.

Subscribes to /scan and draws it in the ROBOT frame (base_link) using the TF
base_link -> scan frame, exactly like the obstacle detector. Robot front is UP,
robot left is LEFT. Stops after SECONDS.
"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import tf2_ros
from rclpy.time import Time

PORT, SECONDS = 8081, 600
latest = {"json": b"{}"}


tf = {}


def on_scan(msg):
    try:
        t = buffer.lookup_transform("base_link", msg.header.frame_id, Time()).transform
        q = t.rotation
        tf.update(x=t.translation.x, y=t.translation.y,
                  yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    except tf2_ros.TransformException:
        tf.clear()
    ranges = [round(r, 3) if math.isfinite(r) and msg.range_min <= r <= msg.range_max else None
              for r in msg.ranges]
    latest["json"] = json.dumps({"a0": msg.angle_min, "da": msg.angle_increment,
                                 "r": ranges, "t": time.time(), "tf": tf or None}).encode()


PAGE = b"""<!doctype html><html><body style="margin:0;background:#111;color:#ccc;font-family:sans-serif">
<div style="padding:8px">LD06 live scan (top view). <b>Robot frame (base_link): up = robot FRONT, left = robot LEFT</b>.
Range: <select id="s"><option>1</option><option selected>2</option><option>4</option><option>8</option></select> m
&nbsp; <span id="info"></span></div>
<canvas id="c" width="640" height="640"></canvas>
<script>
const c = document.getElementById('c'), g = c.getContext('2d'), info = document.getElementById('info');
async function tick() {
  try {
    const d = await (await fetch('/scan.json', {cache: 'no-store'})).json();
    const R = +document.getElementById('s').value, k = 300 / R, cx = 320, cy = 320;
    g.fillStyle = '#111'; g.fillRect(0, 0, 640, 640);
    g.strokeStyle = '#333'; g.fillStyle = '#666'; g.font = '12px sans-serif';
    for (let m = R / 4; m <= R + 1e-9; m += R / 4) {
      g.beginPath(); g.arc(cx, cy, m * k, 0, 2 * Math.PI); g.stroke(); g.fillText(m + ' m', cx + 3, cy - m * k + 12);
    }
    g.beginPath(); g.moveTo(cx, cy); g.lineTo(cx, 10); g.strokeStyle = '#2a6'; g.stroke();
    g.fillStyle = '#2a6'; g.fillText('FRONT', cx + 4, 20); g.fillText('LEFT', 8, cy - 4); g.fillText('RIGHT', 600, cy - 4);
    let best = null;
    g.fillStyle = '#f44';
    (d.r || []).forEach((r, i) => {
      if (r === null) return;
      const T = d.tf || {x: 0, y: 0, yaw: 0}, a = d.a0 + i * d.da + T.yaw;
      const x = T.x + r * Math.cos(a), y = T.y + r * Math.sin(a);
      g.fillRect(cx - y * k - 2, cy - x * k - 2, 4, 4);
      const rr = Math.hypot(x, y); if (!best || rr < best.r) best = {r: rr, a: Math.atan2(y, x)};
    });
    g.fillStyle = '#4af'; g.beginPath(); g.arc(cx, cy, 5, 0, 2 * Math.PI); g.fill();
    if (!d.tf) { info.textContent = 'NO TF base_link->LiDAR_Link'; setTimeout(tick, 300); return; }
    if (best) {
      let deg = best.a * 180 / Math.PI; deg = ((deg + 180) % 360 + 360) % 360 - 180;
      info.textContent = 'nearest (from robot centre): ' + best.r.toFixed(2) + ' m at ' + deg.toFixed(0) + '\\u00b0 | age ' +
        Math.max(0, (Date.now() / 1000 - d.t)).toFixed(2) + ' s';
    }
  } catch (e) { info.textContent = 'waiting for data...'; }
  setTimeout(tick, 100);
}
tick();
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        body, kind = (latest["json"], "application/json") if self.path.startswith("/scan.json") \
            else (PAGE, "text/html")
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


rclpy.init()
node = rclpy.create_node("lidar_view")
buffer = tf2_ros.Buffer()
listener = tf2_ros.TransformListener(buffer, node)
node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
threading.Timer(SECONDS, lambda: os._exit(0)).start()
print(f"ready on port {PORT}", flush=True)
ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
