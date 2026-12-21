"""Run the installed bench with a temporary test driver on an isolated domain."""

import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import yaml

from amr_test_fixtures.camera import intrinsics
from amr_test_fixtures.model import Rig


def main():
    rig = Rig()
    with tempfile.TemporaryDirectory() as temp:
        folder = Path(temp)
        shutil.copy(Path(__file__).with_name("fake_driver.py"), folder / "picamera2.py")
        mount = dict(xyz_m=[*rig.camera_xyz[:2], rig.camera_xyz[2]+rig.base_height],
                     rpy_deg=[0, math.degrees(rig.camera_pitch), 0])
        calibration = dict(image_width=rig.width, image_height=rig.height,
                           camera_matrix=dict(data=intrinsics(rig).ravel().tolist()),
                           distortion_model="plumb_bob", distortion_coefficients=dict(data=[0.]*5))
        for name, data in (("mount", mount), ("calibration", calibration)):
            (folder / name).write_text(yaml.safe_dump(data))

        env = dict(os.environ, PYTHONPATH=temp + os.pathsep + os.environ["PYTHONPATH"],
                   ROS_AUTOMATIC_DISCOVERY_RANGE="SYSTEM_DEFAULT", ROS_DOMAIN_ID="92",
                   RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                   FASTRTPS_DEFAULT_PROFILES_FILE=str(Path(__file__).resolve().parents[1] /
                                                      "config/bench_shm.xml"))
        process = subprocess.Popen([
            "ros2", "launch", "amr_hardware", "vision_bench.launch.py",
            f"mount:={folder / 'mount'}", f"calibration:={folder / 'calibration'}"],
            env=env, start_new_session=True)
        try:
            deadline = time.monotonic()+20.
            while not (folder / "ready").exists():
                assert process.poll() is None and time.monotonic() < deadline, "camera failed to start"
                time.sleep(.1)
            command = [str(Path(get_package_prefix("amr_hardware")) / "lib/amr_hardware/check_vision"),
                       "--seconds", "3", "--reference", "0", "0"]
            result = subprocess.run(command, env=env, text=True, capture_output=True, timeout=20)
            print(result.stdout, result.stderr, flush=True)
            assert result.returncode == 0
            report = json.loads(result.stdout)
            assert report["lane"]["valid"] >= 60 and report["accuracy"]["status"] == "PASS"

            with subprocess.Popen(command, env=env, text=True, stdout=subprocess.PIPE) as checker:
                time.sleep(3.)
                (folder / "pause").touch()
                output, _ = checker.communicate(timeout=15)
                stale = json.loads(output)
                print("Paused", stale["lane"], stale["issues"])
                assert checker.returncode == 1 and stale["lane"]["watchdogs"] == 1
                assert "camera silent at window edge" in stale["issues"]

            # Resume with genuinely old (but still increasing) sensor timestamps.
            (folder / "delay").touch()
            (folder / "pause").unlink()
            result = subprocess.run(command, env=env, text=True, capture_output=True, timeout=20)
            late = json.loads(result.stdout)
            print("Delayed", late["lane"], late["issues"])
            assert result.returncode == 1 and late["lane"]["valid"] == 0
            assert late["lane"]["reasons"]["invalid or stale camera timestamp"] > 0
            assert "Stale or future input" in late["image"]["issues"]
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
    print("PASS - installed stationary launch, exact pairs, TF, B2, overlay, accuracy and dropout")


if __name__ == "__main__":
    main()
