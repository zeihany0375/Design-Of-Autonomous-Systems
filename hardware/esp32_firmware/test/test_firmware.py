"""Runs the ESP32 firmware on the computer and talks to it as the Pi does. Needs g++ and Linux."""

import os
from pathlib import Path
import shutil
import subprocess
import time

import pytest

from amr_hardware.esp32_bridge import Wheels, frame_line, parse_line

HERE = Path(__file__).resolve().parent
pytestmark = pytest.mark.skipif(shutil.which("g++") is None or os.name != "posix", reason="needs g++ on Linux")


def build(source, folder, *flags):
    program = folder/"program"
    subprocess.run(["g++", "-std=c++17", "-O1", "-Wall", "-Wextra", "-x", "c++", str(source), "-o", str(program),
                    "-pthread", *flags], check=True)
    return program


def test_wheel_logic(tmp_path):
    result = subprocess.run([build(HERE/"wheel_logic.cpp", tmp_path)], capture_output=True, text=True)
    assert result.returncode == 0, result.stdout


@pytest.fixture(scope="module")
def firmware(tmp_path_factory):
    return build(HERE/"host/firmware.cpp", tmp_path_factory.mktemp("firmware"), "-I", str(HERE/"host"))


class Board:
    def __init__(self, program, *options):
        self.process = subprocess.Popen([program, *options], stdout=subprocess.PIPE, text=True)
        self.port = os.open(self.process.stdout.readline().strip(), os.O_RDWR | os.O_NOCTTY)
        self.rest, self.lines = b"", []

    def close(self):
        os.close(self.port)
        self.process.kill()
        self.process.wait()

    def run(self, seconds, command=None):
        """Send the command at 50 Hz and return the encoder lines received meanwhile."""
        end, seen = time.monotonic()+seconds, []
        os.set_blocking(self.port, False)
        while time.monotonic() < end:
            if command:
                os.write(self.port, frame_line("CMD,1,"+",".join(map(str, command))))
            time.sleep(.02)
            try:
                self.rest += os.read(self.port, 65536)
            except BlockingIOError:
                continue
            *whole, self.rest = self.rest.split(b"\n")
            for raw in whole:
                parsed = parse_line(raw.decode())
                assert parsed, raw
                self.lines.append(parsed)
                if parsed[0] == "ENC":
                    seen.append([float(v) for v in parsed[1]])
        return seen


@pytest.fixture
def board(firmware, request):
    board = Board(firmware, *getattr(request, "param", ()))
    yield board
    board.close()


def test_drives_measures_and_stops(board):
    wheels = Wheels("M2", 1, -1, 224)
    idle = board.run(.8)
    assert {row[8] for row in idle} == {0} and idle[-1][2:4] == [0, 0]
    assert sum(kind == "IMU" for kind, _ in board.lines) > 100  # the IMU keeps its 200 Hz
    command = wheels.command((8., 6.), (0., 0.))  # rad/s left, right
    rows = board.run(2.5, command)
    settled = rows[len(rows)//2:]
    speeds = [wheels.to_wheels(row[4:6]) for row in settled]
    assert sum(s[0] for s in speeds)/len(speeds) == pytest.approx(8., rel=.03)
    assert sum(s[1] for s in speeds)/len(speeds) == pytest.approx(6., rel=.03)
    # Distance from the counters agrees with the time stamps of the ESP32.
    a, b = (wheels.to_wheels(row[2:4]) for row in (settled[0], settled[-1]))
    seconds = (settled[-1][1]-settled[0][1])*1e-6
    assert (b[0]-a[0])/seconds == pytest.approx(8., rel=.04)
    silent = board.run(1.8)  # the Pi goes quiet
    assert silent[-1][8] == 0 and max(map(abs, silent[-1][4:6])) == 0
    driving = [row for row in silent if row[8] == 1]
    assert len(driving) <= 14  # 0.2 s at 50 Hz, plus what was already on its way


@pytest.mark.parametrize("board,state", [(("11.5", "stall"), 3), (("11.5", "swapped"), 4)], indirect=["board"])
def test_faults_switch_the_motors_off(board, state):
    rows = board.run(1.8, (275, 275, 0, 0))
    assert rows[-1][8] == state and rows[-1][6:8] == [0, 0]
    assert board.run(.2, (0, 0, 0, 0))[-1][8] in (0, 2)
