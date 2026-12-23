"""The motor comparison of check_wheels, with a pretended ESP32."""

from amr_hardware.check_wheels import spin
from amr_hardware.esp32_bridge import frame_line, parse_line


class Esp32:
    def __init__(self):
        self.speed, self.counts, self.quiet = [0., 0.], [0, 0], 0

    def write(self, line):
        self.speed = [float(v) for v in parse_line(line.decode())[1][1:3]]
        self.quiet = 0

    def readline(self):
        self.quiet += 1
        if self.quiet > 5:
            self.speed = [0., 0.]
        self.counts = [c+int(s*.02) for c, s in zip(self.counts, self.speed)]
        state = 1 if any(self.speed) else 0
        volts = [7800*bool(self.speed[0]), 6000*bool(self.speed[1])]
        return frame_line(f"ENC,1,0,{self.counts[0]},{self.counts[1]},{self.speed[0]},{self.speed[1]},"
                          f"{volts[0]},{volts[1]},{state}")


def test_the_motor_that_needs_more_voltage_is_named(capsys):
    assert spin(Esp32(), ("M1", "M2"), 1120., .1) == 0
    out = capsys.readouterr().out
    assert "needed 7.8 V" in out and "needed 6.0 V" in out
    assert "M1 needs 30% more voltage" in out


def test_one_motor_alone_is_not_compared(capsys):
    assert spin(Esp32(), ("M2",), 1120., .1) == 0
    assert "more voltage" not in capsys.readouterr().out
