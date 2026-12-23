"""Result of a recorded drive in a few numbers.

  python3 -m amr_bringup.drive_report ~/.ros/mct443s/drives/<name>
"""

from pathlib import Path
import sys

import numpy as np

TOPICS = ("/track_state", "/task_state", "/lane_info", "/wheel_command", "/motor_voltage", "/rosout")
FINISHED = 4
LINE = 10.  # m, the finish line of the course


def read(folder):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(folder), storage_id="mcap"), ConverterOptions("", ""))
    kinds = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    reader.set_filter(StorageFilter(topics=[name for name in TOPICS if name in kinds]))
    messages = {name: [] for name in TOPICS}
    while reader.has_next():
        name, data, stamp = reader.read_next()
        messages[name].append((stamp*1e-9, deserialize_message(data, kinds[name])))
    return messages


def summary(messages):
    """None if the robot did not drive."""
    driving = [t for t, m in messages["/wheel_command"] if m.left_radps+m.right_radps > .3]
    if not driving:
        return None
    begin, end = driving[0], driving[-1]
    track = [(t, m) for t, m in messages["/track_state"] if begin <= t <= end+1. and m.valid]
    states = [m for t, m in messages["/task_state"] if begin <= t <= end+3.]
    lanes = [m.valid for t, m in messages["/lane_info"] if begin <= t <= end]
    finished = any(m.state == FINISHED for m in states)
    result = dict(finished=finished, seconds=round(end-begin, 1), lane_percent=None, why="")
    if lanes:
        result["lane_percent"] = round(100*float(np.mean(lanes)))
    if track:
        rows = np.array([(m.x_m, m.y_m, m.speed_mps, m.distance_since_camera_m, m.lane) for _, m in track])
        settled = rows[rows[:, 0] > 1.] if (rows[:, 0] > 1.).any() else rows
        # In a two-lane task only the parts near a lane centre say something about the lane keeping.
        off = settled[:, 1]-.4*np.round(settled[:, 1]/.4)
        cruise = rows[rows[:, 2] > .9*np.percentile(rows[:, 2], 95), 2]
        result.update(distance_m=round(float(rows[-1, 0]), 2), speed_mps=round(float(np.median(cruise)), 2),
                      off_centre_cm=round(100*float(np.abs(off).max()), 1),
                      without_camera_m=round(float(rows[:, 3].max()), 2))
        if rows[-1, 0] >= LINE:
            times = [t for t, _ in track]
            result["line_seconds"] = round(float(np.interp(LINE, rows[:, 0], times))-begin, 2)
    volts = [m.data for t, m in messages["/motor_voltage"] if begin <= t <= end and len(m.data) == 2]
    if volts:
        result["volts"] = [round(float(v), 1) for v in np.percentile(np.abs(volts), 75, axis=0)]
    if not finished:
        said = [m.msg for t, m in messages["/rosout"] if m.level >= 30 and end-2. <= t <= end+3.
                and m.name in ("state_estimation", "esp32_bridge", "track_localization")]
        reasons = [m.reason for m in states if m.reason]
        result["why"] = (said or reasons or ["stopped by hand"])[0]
    return result


def report(folder):
    return summary(read(folder))


if __name__ == "__main__":
    print(report(Path(sys.argv[1])))
