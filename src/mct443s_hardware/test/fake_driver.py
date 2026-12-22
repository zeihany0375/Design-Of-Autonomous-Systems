"""Test-only Picamera2 stand-in for the isolated launch smoke test."""

from pathlib import Path
from threading import Event, Thread
import time

from mct443s_navigation.fixtures.camera import render


class Picamera2:
    @staticmethod
    def global_camera_info():
        return [{"Model": "imx219"}]

    def __init__(self, index):
        assert index == 0
        self.frame = render("centered")[0]
        self.done = Event()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.stop()

    def create_video_configuration(self, main, controls, sensor=None):
        assert main == {"size": (640, 480), "format": "RGB888"}
        assert controls["AeEnable"]
        assert sensor in (None, {"output_size": (1640, 1232)})
        self.period = controls["FrameDurationLimits"][0] / 1e6
        return {"main": main, "sensor": sensor or {}}

    def configure(self, config):
        self.config = config

    def camera_configuration(self):
        return self.config

    def start(self):
        self.worker = Thread(target=self.run, daemon=True)
        self.worker.start()

    def run(self):
        folder = Path(__file__).parent
        while not self.done.wait(self.period):
            if not (folder / "pause").exists():
                self.stamp = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
                if (folder / "delay").exists():
                    self.stamp -= 350_000_000
                self.post_callback(self)
                (folder / "ready").touch()

    def make_array(self, name):
        return self.frame

    def get_metadata(self):
        return {"SensorTimestamp": self.stamp}

    def stop(self):
        self.done.set()
        self.worker.join()
