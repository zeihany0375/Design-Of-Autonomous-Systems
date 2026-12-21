"""Offline checks of the ESP32 line protocol and clock mapping."""

from mct443s_hardware.esp32_bridge import ClockMap, WRAP_US, parse_info, parse_line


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


def test_clock_map_wraparound_and_reboot():
    clock = ClockMap()
    a = clock.stamp(WRAP_US - 2500, 10.0)
    b = clock.stamp(2500, 10.005)  # micros() wrapped, 5 ms later
    assert abs((b - a) - 0.005) < 1e-6
    clock.stamp(3_000_000_000, 20.0)
    after = clock.stamp(200_000, 20.5)  # ESP32 rebooted: map restarts, still monotonic
    assert after > 20.0 and after <= 20.5
