"""Inspect the target and isolate the optional Picamera2 dependency."""

from collections import deque
from contextlib import contextmanager
import math
from pathlib import Path
import platform
import shutil
import subprocess
import time


def discover():
    print(platform.platform(), platform.freedesktop_os_release()["PRETTY_NAME"], flush=True)
    try:
        from picamera2 import Picamera2
    except (ImportError, OSError) as error:
        raise RuntimeError("Picamera2/libcamera unavailable in this interpreter") from error
    cameras = Picamera2.global_camera_info()
    print("Picamera2 cameras", cameras, flush=True)
    return Picamera2, cameras


def is_imx219(camera):
    return str(camera.get("Model", "")).lower() == "imx219"


def probe():
    print("Devices", sorted(str(p) for p in Path("/dev").glob("video*")), flush=True)
    for tool, arg in (("rpicam-hello", "--list-cameras"), ("libcamera-hello", "--list-cameras"),
                      ("v4l2-ctl", "--list-devices")):
        if shutil.which(tool):
            subprocess.run([tool, arg], check=False)
    try:
        driver, cameras = discover()
        for index, device in enumerate(cameras):
            if is_imx219(device):
                with driver(index) as camera:
                    print("IMX219 index", index, "modes", camera.sensor_modes)
                    print("Controls", camera.camera_controls)
                return 0
    except (OSError, RuntimeError) as error:
        print(error)
    print("BLOCKED - no accessible IMX219 via Picamera2")
    return 2


def controls(fps, auto_exposure, exposure_us, analogue_gain):
    if not math.isfinite(fps) or fps <= 0 or round(1e6 / fps) < 1:
        raise ValueError("Invalid fps")
    period = round(1e6 / fps)
    result = dict(FrameDurationLimits=(period, period), AeEnable=auto_exposure)
    if not auto_exposure:
        if not 0 < exposure_us <= period or not math.isfinite(analogue_gain) or analogue_gain <= 0:
            raise ValueError("Set positive gain and manual exposure within the frame period")
        result.update(ExposureTime=exposure_us, AnalogueGain=analogue_gain)
    return result


def acquisition_ns(metadata):
    # libcamera SensorTimestamp is in CLOCK_BOOTTIME ns. Sample the offset
    # locally to retain acquisition age, even when a frame waited in a queue.
    sensor = metadata.get("SensorTimestamp", 0)
    boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    wall = time.time_ns()
    if not 0 < sensor <= boot:
        raise ValueError("Missing or invalid libcamera SensorTimestamp")
    return wall - (boot - sensor)


@contextmanager
def capture(index, size, settings, sensor_size=None):
    """sensor_size picks the sensor readout mode, e.g. (1640, 1232) for the full IMX219 field
    of view binned 2x2. None lets libcamera choose: for 640x480 it picks a central crop
    (about 27 deg wide instead of about 62 deg)."""
    driver, cameras = discover()
    if not 0 <= index < len(cameras) or not is_imx219(cameras[index]):
        raise RuntimeError(f"Expected IMX219 at index {index}. Run camera_probe.")
    # Never block ROS shutdown waiting for a failed camera. Copy before
    # libcamera recycles the request and bound the backlog to one frame.
    frames = deque(maxlen=1)

    def receive(request):
        frames.append((request.make_array("main").copy(), request.get_metadata()))

    with driver(index) as camera:
        # libcamera RGB888 has B,G,R byte order in the Picamera2 array.
        extra = {"sensor": {"output_size": tuple(sensor_size)}} if sensor_size else {}
        config = camera.create_video_configuration(
            main={"size": size, "format": "RGB888"}, controls=settings, **extra)
        camera.configure(config)
        actual = camera.camera_configuration()
        print("Negotiated configuration", actual, flush=True)
        if tuple(actual["main"]["size"]) != size or actual["main"]["format"] != "RGB888":
            raise RuntimeError("Negotiated camera output differs from requested mode")
        if sensor_size and tuple(actual["sensor"]["output_size"]) != tuple(sensor_size):
            raise RuntimeError("Negotiated sensor mode differs from requested sensor_size")
        camera.post_callback = receive
        camera.start()
        try:
            yield frames
        finally:
            camera.stop()
