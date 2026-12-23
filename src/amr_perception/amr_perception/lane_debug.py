"""Optional image overlay, independent of ROS transport."""

import cv2
import numpy as np


def overlay(image, result, evidence, camera, config, text=True):
    output = (cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy())
    if "roi" in evidence:
        top, bottom = evidence["roi"]
        cv2.rectangle(output, (0, top), (output.shape[1]-1, bottom-1), (160, 160, 0), 1)
    for contour, pixels, _, line in evidence.get("candidates", ()):
        cv2.drawContours(output, [contour], -1, (0, 170, 0) if line else (0, 0, 200), 1)
        for u, v in pixels[::4]:
            cv2.circle(output, (round(u), v), 1, (240, 200, 0), -1)
        if line:
            xs = np.array([line.low, line.high])
            projected = camera.pixels(np.column_stack((xs, line.y(xs))), config.floor_z)
            if projected is not None:
                cv2.line(output, *map(tuple, projected), (255, 120, 0), 2)

    x = result.lookahead_m
    for lane in result.lanes:
        span = np.array([[x, lane.right_y_m], [x, lane.left_y_m]])
        heading = np.tan(lane.heading_error_rad)
        xs = np.array([x - 0.06, x + 0.06])
        center = np.column_stack((xs, lane.center_y_m + (xs - x) * heading))
        pixels = camera.pixels(np.vstack((span, center, [x, lane.center_y_m])), config.floor_z)
        if pixels is not None:
            a, b, c, d, marker = map(tuple, pixels)
            cv2.line(output, a, b, (0, 210, 255), 1)
            cv2.line(output, c, d, (255, 0, 255), 2)
            cv2.circle(output, marker, 4, (255, 0, 255), -1)
    if not text:
        return output
    status = (f"{len(result.lanes)} lane(s), observed" if result.valid else result.reason)
    cv2.putText(output, status, (8, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
    return output
