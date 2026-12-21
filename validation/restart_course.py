"""Exercise time rollback in a private Task 1 partition, then verify a clean relaunch."""
import os
from pathlib import Path
import signal
import subprocess
import time


def exercise(reset):
    launcher = Path("install/mct443s_simulation/lib/mct443s_simulation/run_course").resolve()
    log = Path("evidence") / ("rollback.log" if reset else "relaunch.log")
    with log.open("w") as output:
        process = subprocess.Popen([launcher, "task1", "--headless"], stdout=output,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 110
            while "Following the detected lane." not in log.read_text():
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"Failed to begin driving. See {log}")
                time.sleep(.25)
            partition = f"mct443s_course_{process.pid}"
            if f"Transport partition is {partition}." not in log.read_text():
                raise RuntimeError("Unrecognized Gazebo partition")
            if reset:
                subprocess.run(["gz", "service", "-s", "/world/task1/control",
                                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                                "--timeout", "3000", "--req",
                                "reset: {all: false, time_only: true, model_only: false}"],
                               env=dict(os.environ, GZ_PARTITION=partition), check=True, timeout=10)
                if process.wait(timeout=45) != 1 or "Gazebo time reset" not in log.read_text():
                    raise RuntimeError(f"Expected a time rollback failure. See {log}")
                print("Detected time reset and shut down", flush=True)
            else:
                time.sleep(3)
                process.send_signal(signal.SIGINT)
                if process.wait(timeout=45) != 0 or "Traceback" in log.read_text():
                    raise RuntimeError(f"Unexpected launch or shutdown error. See {log}")
                print("Restored M2 and lane following on fresh startup, exited cleanly", flush=True)
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=45)


if __name__ == "__main__":
    exercise(True)
    exercise(False)
