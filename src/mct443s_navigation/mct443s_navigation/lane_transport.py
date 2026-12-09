"""Opt-in development geometry transport pending shared message approval."""

from dataclasses import asdict
import json

from std_msgs.msg import String


def development_message(stamp, frame, result):
    return String(data=json.dumps({
        "header": {"stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec},
                   "frame_id": frame},
        "valid": result.valid, "lookahead_m": result.lookahead_m,
        "lanes": [asdict(lane) for lane in result.lanes], "reason": result.reason,
    }, allow_nan=False))
