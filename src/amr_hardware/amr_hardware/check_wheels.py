"""Check motors, encoders and the automatic stop, directly over the ESP32 USB port.

Stop the robot software first. LIFT THE WHEELS OFF THE GROUND before using --spin.

  ros2 run amr_hardware check_wheels                       turn wheels by hand and watch the counts
  ros2 run amr_hardware check_wheels --spin M1             drive one motor forward and measure its speed
  ros2 run amr_hardware check_wheels --spin both --turns 0.5
  ros2 run amr_hardware check_wheels --spin both --turns 5 --seconds 10     compare the motors at driving speed

After --spin the tool stops sending commands on purpose, to check that the ESP32 stops by itself.
"""

import argparse
import sys
import time

from amr_hardware.esp32_bridge import DRIVE_STATES, frame_line, parse_line
from amr_hardware.geometry import default_file, load_geometry

PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def read_wheels(port):
    """(counts, speeds, state, volts) of the next encoder line, or None after a timeout."""
    end = time.monotonic()+1.
    while time.monotonic() < end:
        parsed = parse_line(port.readline().decode("ascii", errors="replace"))
        if parsed and parsed[0] == "ENC" and len(parsed[1]) == 9:
            f = parsed[1]
            return (int(f[2]), int(f[3])), (float(f[4]), float(f[5])), int(f[8]), (float(f[6])/1000, float(f[7])/1000)
        if parsed and parsed[0] == "ERR":
            print("ESP32 error:", ",".join(parsed[1]))
    return None


def watch(port, per_turn):
    first = None
    print("Turn the wheels by hand. Rolling forward should count up on both. Ctrl+C to end.")
    while True:
        sample = read_wheels(port)
        if sample is None:
            print("No encoder data. Is firmware 0.2.0 on the ESP32?")
            return 1
        first = first or sample[0]
        c = [a-b for a, b in zip(sample[0], first)]
        print(f"\rM1 {c[0]:7d} counts {c[0]/per_turn:8.2f} turns    M2 {c[1]:7d} counts {c[1]/per_turn:8.2f} turns ",
              end="", flush=True)


def spin(port, motors, target, seconds):
    command = [target if m in motors else 0. for m in ("M1", "M2")]
    samples, end, seq = [], time.monotonic()+seconds, 0
    start = read_wheels(port)
    if start is None:
        print("No encoder data. Is firmware 0.2.0 on the ESP32?")
        return 1
    while time.monotonic() < end:
        seq += 1
        port.write(frame_line(f"CMD,{seq},{command[0]:.1f},{command[1]:.1f},0,0"))
        sample = read_wheels(port)
        if sample is None:
            print("FAIL: encoder data stopped")
            return 1
        samples.append(sample)
        if sample[2] >= 3:
            print(f"FAIL: the ESP32 stopped the motors, wheel {DRIVE_STATES[sample[2]]}.")
            port.write(frame_line("CMD,0,0,0,0,0"))
            return 1
    silent = time.monotonic()
    ok, needed = True, {}
    for i, name in enumerate(("M1", "M2")):
        if name not in motors:
            continue
        settled = [s[1][i] for s in samples[len(samples)//2:]]
        mean = sum(settled)/len(settled)
        volts = [abs(s[3][i]) for s in samples[len(samples)//2:]]
        needed[name] = sum(volts)/len(volts)
        good = abs(mean-target) < .05*abs(target)
        ok &= good
        print(f"{'PASS' if good else 'FAIL'}: {name} wanted {target:.0f}, reached {mean:.0f} counts/s "
              f"(from {min(settled):.0f} to {max(settled):.0f}), moved {samples[-1][0][i]-start[0][i]} counts, needed {needed[name]:.1f} V")
    if len(needed) == 2:
        weak = max(needed, key=needed.get)
        more = 100*(needed[weak]/max(min(needed.values()), .1)-1)
        print(f"{weak} needs {more:.0f}% more voltage than the other motor at the same speed.")
    stopped = None
    while time.monotonic()-silent < 1.5 and stopped is None:
        sample = read_wheels(port)
        if sample and sample[2] != 1 and max(map(abs, sample[1])) < 20:
            stopped = time.monotonic()-silent
    ok &= stopped is not None
    print(f"PASS: stopped by itself {stopped:.2f} s after the last command" if stopped is not None else
          "FAIL: the motors did not stop when commands ended. Switch the motor supply off")
    print("Now enter in robot_geometry.yaml which motor is the left wheel, and -1 for a wheel that turned backwards.")
    return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--spin", choices=["M1", "M2", "both"], help="wheels must be off the ground")
    parser.add_argument("--turns", type=float, default=1., help="wheel turns per second, at most 6")
    parser.add_argument("--seconds", type=float, default=3.)
    args = parser.parse_args()
    if not 0 < abs(args.turns) <= 6 or not .5 <= args.seconds <= 20:
        parser.error("use up to 6 turns per second, for 0.5 to 20 seconds")
    import serial
    per_turn = load_geometry(default_file(), [])["robot"]["encoder_counts_per_wheel_turn"]
    try:
        with serial.Serial(args.port, 460800, timeout=.2, write_timeout=.05) as port:
            time.sleep(1.)  # opening the port restarts the ESP32
            port.reset_input_buffer()
            if args.spin:
                motors = ("M1", "M2") if args.spin == "both" else (args.spin,)
                return spin(port, motors, args.turns*per_turn, args.seconds)
            return watch(port, per_turn)
    except KeyboardInterrupt:
        print()
        return 0
    except (OSError, serial.SerialException) as error:
        print(f"Serial port problem: {error}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
