"""Offline checks of the ESP32 line protocol and clock mapping."""

import math

import pytest

from amr_hardware.esp32_bridge import (ClockMap, HostClock, WRAP_US, Watchdog, Wheels, frame_line, parse_info,
                                       parse_line, reset_esp32)


def frame(body):
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    return f"${body}*{checksum:02X}\r\n"


def test_valid_and_corrupted_lines():
    line = frame("IMU,7,123456,10,-20,-8100,3,-4,5")
    assert parse_line(line) == ("IMU", ["7", "123456", "10", "-20", "-8100", "3", "-4", "5"])
    assert parse_line(line.replace("-20", "-21")) is None  # checksum catches a flipped digit
    assert parse_line("IMU,1,2*00") is None                # missing '$'
    assert parse_line("$IMU,1,2*G0") is None               # bad hex
    assert parse_line("") is None


def test_info_fields():
    kind, fields = parse_line(frame("INFO,fw=0.1.0-imu,acc_lsb_per_g=8192,gyr_lsb_per_dps=65.6"))
    assert kind == "INFO"
    assert parse_info(fields)["gyr_lsb_per_dps"] == "65.6"


def test_clock_map_removes_jitter_and_stays_monotonic():
    clock = ClockMap()
    stamps = []
    for i in range(400):  # 200 Hz, USB delay alternating 1-9 ms
        device_us = 1_000_000 + i * 5000
        host = 100.0 + i * 0.005 + (0.001 if i % 3 else 0.009)
        stamp = clock.stamp(device_us, host)
        if stamp is None:  # allowed only right after start, when the offset first drops
            assert i < 3
            continue
        stamps.append(stamp)
        assert stamp <= host + 1e-9  # never in the future
    steps = [b - a for a, b in zip(stamps, stamps[1:])]
    assert all(s > 0 for s in steps)
    assert max(abs(s - 0.005) for s in steps[10:]) < 1e-5  # jitter removed (drift allowance creeps ~1 us)


def test_stamps_stay_fresh_while_time_sync_moves_the_clock():
    """Seen on the robot: time sync moved the Pi clock by 0.27 s and all wheel data became too old."""
    now = {"raw": 50., "ros": 1000.}
    host, clock, stamps = HostClock(lambda: now["ros"], lambda: now["raw"]), ClockMap(), []
    for i in range(200*300):  # 5 minutes at 200 Hz, first forwards and then backwards
        now["raw"] += .005
        now["ros"] += .005*(1.002 if i < 30000 else .998)
        stamp = clock.stamp(int((now["raw"]-49)*1e6)-2000, host.raw_now())  # 2 ms on the way
        stamps.append(host.to_ros(stamp))
        assert -1e-6 <= now["ros"]-stamps[-1] < .01
    assert all(b > a for a, b in zip(stamps, stamps[1:]))


def test_clock_map_wraparound_and_reboot():
    clock = ClockMap()
    a = clock.stamp(WRAP_US - 2500, 10.0)
    b = clock.stamp(2500, 10.005)  # micros() wrapped, 5 ms later
    assert abs((b - a) - 0.005) < 1e-6
    clock.stamp(3_000_000_000, 20.0)
    after = clock.stamp(200_000, 20.5)  # ESP32 rebooted: map restarts, still monotonic
    assert after > 20.0 and after <= 20.5


def test_wheels_map_motors_to_left_and_right():
    wheels = Wheels("M2", 1, -1, 224)  # left = M2, right = M1 and mounted the other way round
    assert wheels.command((2*math.pi, math.pi), (3., 2.)) == pytest.approx([-112, 224, -2, 3])
    assert wheels.positions((0, 0)) == [0, 0]
    assert wheels.positions((-112, 224)) == pytest.approx([2*math.pi, math.pi])
    wheels.restart()  # the ESP32 rebooted and counts from zero: angles must not jump
    assert wheels.positions((0, 0)) == pytest.approx([2*math.pi, math.pi])
    assert wheels.positions((0, 224)) == pytest.approx([4*math.pi, math.pi])


def test_a_burst_of_false_encoder_pulses_does_not_move_the_robot():
    """Real counts of the drive of 24 December: 80 instead of about 22 in 20 ms on the left wheel."""
    wheels = Wheels("M2", 1, 1, 224)
    left = right = 0
    wheels.positions((right, left), None)
    for change in (21, 19, 22, 20, 80, 23, 19):
        left, right = left+change, right+21
        before = wheels.total[1]
        wheels.positions((right, left), .02)
        assert wheels.noisy == ([1] if change == 80 else [])
        if change == 80:
            assert wheels.total[1]-before == pytest.approx(20)
            assert wheels.believable([1050., 19970.]) == pytest.approx([1050., 1000.])
            assert wheels.side(1) == "left"
    assert wheels.total == pytest.approx([147, 144])


def test_a_broken_encoder_is_not_hidden():
    wheels = Wheels("M1", 1, 1, 224)
    counts = 0
    wheels.positions((0, 0), None)
    jumps = []
    for _ in range(8):
        counts += 200
        before = wheels.total[0]
        wheels.positions((counts, 0), .02)
        jumps.append(wheels.total[0]-before)
    assert jumps == [0]*5+[200]*3  # the state estimation then stops the robot


def test_an_esp32_that_sends_only_unreadable_data_is_reset():
    dog = Watchdog(0.)
    assert [t for t in range(20) if dog.reset_due(float(t), False)] == [3, 6, 9]  # then it gives up
    dog = Watchdog(0.)
    dog.reset_due(1., True)
    assert not any(dog.reset_due(float(t), False) for t in range(2, 60))  # never during a drive


def test_reset_does_not_choose_upload_mode():
    class Port:
        def __init__(self):
            object.__setattr__(self, "seen", [])

        def __setattr__(self, name, value):
            self.seen.append((name, value))

        def reset_input_buffer(self):
            pass
    port = Port()
    reset_esp32(port)
    assert port.seen == [("dtr", False), ("rts", True), ("rts", False)]


def test_wheels_refuse_bad_settings_and_commands():
    for bad in (("", 1, 1, 224), ("M1", 0, 1, 224), ("M1", 1, 1, 0)):
        with pytest.raises(ValueError):
            Wheels(*bad)
    with pytest.raises(ValueError, match="finite"):
        Wheels("M1", 1, 1, 224).command((math.nan, 0.), (0., 0.))


def test_sent_lines_can_be_parsed():
    assert parse_line(frame_line("CMD,1,2.0,3.0,0,0").decode()) == ("CMD", ["1", "2.0", "3.0", "0", "0"])


def test_motor_voltage_is_reported_as_left_and_right():
    assert Wheels("M2", 1, -1, 224).to_volts([-3000., 6000.]) == [6., 3.]
