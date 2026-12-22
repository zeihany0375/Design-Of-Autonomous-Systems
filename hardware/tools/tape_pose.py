"""Measure the camera's height, pitch, yaw and lateral offset from two parallel tape lines.

Put the robot in a straight taped lane, run lane_view.py (it serves the raw frame), then:
    python3 tape_pose.py --lane 0.40
--lane is the distance between the tape CENTRES in metres.

Method: the dark tape lines are found in the upright image (black-hat + Hough), their pixels
are undistorted with the calibration, and a straight line is fitted to each. Where the two
lines meet (vanishing point) gives the pitch and yaw. Projecting the tape pixels onto the
floor for a unit camera height, the known lane width then fixes the height and the
lateral offset. Assumes a flat floor, straight parallel tape and no camera roll.
Writes tape_fit.png showing which pixels were used: check it.
"""
import argparse
import urllib.request

import cv2
import numpy as np
import yaml

parser = argparse.ArgumentParser()
parser.add_argument('--lane', type=float, default=0.40, help='tape centre to centre (m)')
parser.add_argument('--calibration', default='/home/mohamed/.ros/mct443s/imx219.yaml')
parser.add_argument('--url', default='http://127.0.0.1:8084/snapshot.png')
parser.add_argument('--rows', type=int, nargs=2, default=(95, 320),
                    help='upright image rows to search (skip wall/cables above, near floor below)')
parser.add_argument('--out', default='tape_fit.png')
args = parser.parse_args()

cal = yaml.safe_load(open(args.calibration))
K = np.array(cal['camera_matrix']['data']).reshape(3, 3)
D = np.array(cal['distortion_coefficients']['data'])
W, H = cal['image_width'], cal['image_height']
raw = cv2.imdecode(np.frombuffer(urllib.request.urlopen(args.url).read(), np.uint8), 1)
up = cv2.rotate(raw, cv2.ROTATE_180)  # the sensor is mounted upside down
g = cv2.cvtColor(up, cv2.COLOR_BGR2GRAY)
bh = cv2.morphologyEx(g, cv2.MORPH_BLACKHAT, cv2.getStructuringElement(cv2.MORPH_RECT, (21, 21)))
top, bottom = args.rows
mask = (bh > np.percentile(bh[top:bottom], 97)).astype(np.uint8) * 255
mask[:top] = 0
mask[bottom:] = 0

segs = cv2.HoughLinesP(mask, 1, np.pi / 360, 40, minLineLength=60, maxLineGap=15)
best = {}
for x1, y1, x2, y2 in (segs.reshape(-1, 4) if segs is not None else []):
    if x2 == x1:
        continue
    slope = (y2 - y1) / (x2 - x1)
    if not 0.1 < abs(slope) < 1.5:
        continue
    side = 'left' if slope < 0 else 'right'
    length = np.hypot(x2 - x1, y2 - y1)
    if length > best.get(side, (0,))[0]:
        best[side] = (length, (x1, y1, x2, y2))
if set(best) != {'left', 'right'}:
    raise SystemExit(f'Found tape lines: {sorted(best)}. Need both; check {args.out} / lighting.')

ys, xs = np.nonzero(mask)
res = {}
dbg = up.copy()
for side, (_, (x1, y1, x2, y2)) in best.items():
    n = np.array([y2 - y1, -(x2 - x1)], float)
    n /= np.linalg.norm(n)
    near = np.abs((xs - x1) * n[0] + (ys - y1) * n[1]) < 6
    px = np.column_stack([xs[near], ys[near]]).astype(float)
    rawpx = np.column_stack([W - 1 - px[:, 0], H - 1 - px[:, 1]]).reshape(-1, 1, 2)
    nr = -cv2.undistortPoints(rawpx, K, D).reshape(-1, 2)  # upright normalized coordinates
    line = cv2.fitLine(nr.astype(np.float32), cv2.DIST_HUBER, 0, 0.001, 0.001).ravel()
    res[side] = (nr, line)
    for p in px.astype(int):
        dbg[p[1], p[0]] = (0, 0, 255) if side == 'left' else (255, 0, 0)

(vxl, vyl, xl, yl), (vxr, vyr, xr, yr) = res['left'][1], res['right'][1]
t = np.linalg.solve(np.array([[vxl, -vxr], [vyl, -vyr]]), [xr - xl, yr - yl])
xv, yv = xl + t[0] * vxl, yl + t[0] * vyl
pitch = np.arctan(-yv)
yaw = np.arctan(xv * np.cos(pitch))


def floor(nr):
    """Lateral (lane-left) and forward floor position per unit camera height."""
    x, y = nr[:, 0], nr[:, 1]
    fwd = np.cos(pitch) - y * np.sin(pitch)
    up_ = -np.sin(pitch) - y * np.cos(pitch)
    left = -x
    return (fwd * np.sin(yaw) + left * np.cos(yaw)) / -up_, fwd / -up_


aL, fL = floor(res['left'][0])
aR, fR = floor(res['right'][0])
h = args.lane / (np.median(aL) - np.median(aR))
offset = h * (np.median(aL) + np.median(aR)) / 2
iqr = lambda a: np.subtract(*np.percentile(a, [75, 25])) * h * 1000  # noqa: E731
print(f'pitch down {np.degrees(pitch):.2f} deg, yaw {np.degrees(yaw):+.2f} deg '
      '(+ = camera points left of the lane direction)')
print(f'height {h * 1000:.1f} mm (for {args.lane * 100:.1f} cm between tape centres)')
print(f'camera is {offset * 1000:+.1f} mm from the lane centre (+ = lane centre is to its left)')
print(f'tape spread (IQR): left {iqr(aL):.1f} mm, right {iqr(aR):.1f} mm; seen from '
      f'{min(np.percentile(fL, 2), np.percentile(fR, 2)) * h:.2f} to '
      f'{max(np.percentile(fL, 98), np.percentile(fR, 98)) * h:.2f} m')
vp = (int(xv * K[0, 0] + (W - 1 - K[0, 2])), int(yv * K[1, 1] + (H - 1 - K[1, 2])))
cv2.circle(dbg, vp, 6, (0, 255, 255), 2)
cv2.imwrite(args.out, dbg)
