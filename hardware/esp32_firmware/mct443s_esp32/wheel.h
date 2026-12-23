// Wheel speed measurement, speed loop and stop logic. No Arduino code in here, so
// hardware/esp32_firmware/test can run it on a computer.
#pragma once
#include <math.h>
#include <stdint.h>
#include "config.h"

static inline float limit(float v, float most) { return v > most ? most : (v < -most ? -most : v); }

// Remembers when the last encoder edges came. At 0.25 m/s there are only 2 or 3 counts per loop,
// so timing the edges is much more accurate than counting them.
struct Edges {
  static const int N = 32;
  static const uint32_t TURN = 22;  // edges per turn of the motor shaft
  int32_t count = 0;
  uint32_t time[N] = {};
  int32_t at[N] = {};
  uint32_t total = 0;  // edges seen
  int8_t level = -1;   // channel A after the last edge

  // a and b are the pin levels read after the interrupt. If A is as before, it was an electrical spike:
  // the motors make them, and each one used to count as movement.
  void edge(bool a, bool b, uint32_t now_us) {
    if (a == level) return;
    level = a;
    add(a == b ? 1 : -1, now_us);
  }

  void add(int direction, uint32_t now_us) {
    count += direction;
    time[total % N] = now_us;
    at[total % N] = count;
    ++total;
  }

  // Counts per second. Uses an even number of edges, because the high and low parts of the
  // encoder signal are not equally long. Averages up to one motor turn, because the encoder magnet is
  // not perfectly centred and the speed would seem to swing with every turn.
  float speed(uint32_t now_us) const {
    if (total < 3) return 0;
    const uint32_t last = total - 1;
    const uint32_t oldest = total > (uint32_t)N ? total - N : 0;
    float result = 0;
    for (uint32_t i = last; i >= oldest + 2;) {
      if (time[(i - 1) % N] - time[(i - 2) % N] > 100000u || time[i % N] - time[(i - 1) % N] > 100000u) break;
      i -= 2;
      const uint32_t span = time[last % N] - time[i % N];
      if (span > 0) result = (at[last % N] - at[i % N]) * 1e6f / span;
      if (last - i >= TURN || span >= 20000u) break;
    }
    const uint32_t quiet = now_us - time[last % N];
    if ((int32_t)quiet <= 0) return result;
    if (quiet > 100000u) return 0;
    return limit(result, 2e6f / quiet);  // no edge for a while: it must be slower than this
  }
};

// Feedforward + PI. Input counts per second, output volts.
struct SpeedLoop {
  float integral = 0;

  void reset() { integral = 0; }

  float step(float target, float measured, float feedforward) {
    if (feedforward == 0 && target != 0) feedforward = copysignf(FRICTION_V, target) + VOLT_PER_CPS * target;
    const float error = target - measured;
    const float wanted = feedforward + KP * error + integral;
    const float back_emf = VOLT_PER_CPS * measured;
    // Stay inside the supply voltage and the driver current.
    float volts = limit(back_emf + limit(wanted - back_emf, MAX_CURRENT_V), SUPPLY_V);
    if (volts == wanted || (wanted - volts) * error < 0) integral += KI * error * LOOP_S;  // no wind-up
    return volts;
  }
};

enum DriveState { RELEASED = 0, DRIVING = 1, BRAKING = 2, STALLED = 3, WRONG_WAY = 4 };

// Decides whether the motors may run. Call step() every LOOP_S.
struct Drive {
  float target[2] = {}, feedforward[2] = {}, volts[2] = {};
  float since_command = 1e3f, since_drive = 1e3f;
  float stalled[2] = {}, wrong[2] = {};
  SpeedLoop loop[2];
  DriveState state = RELEASED;

  // Returns false if the command is not usable. It then does not count as a sign of life.
  bool command(float t1, float t2, float v1, float v2) {
    if (!isfinite(t1) || !isfinite(t2) || !isfinite(v1) || !isfinite(v2)) return false;
    target[0] = limit(t1, MAX_CPS);
    target[1] = limit(t2, MAX_CPS);
    feedforward[0] = limit(v1, SUPPLY_V);
    feedforward[1] = limit(v2, SUPPLY_V);
    since_command = 0;
    // A fault stays until the Pi asks for standstill, so the robot never starts again by itself.
    if (state >= STALLED && target[0] == 0 && target[1] == 0) state = BRAKING;
    return true;
  }

  void step(const float speed[2]) {
    since_command += LOOP_S;
    const bool alive = since_command <= COMMAND_TIMEOUT_S;
    const bool wanted = alive && (target[0] != 0 || target[1] != 0);
    if (state >= STALLED || !wanted) {
      since_drive += LOOP_S;
      if (state < STALLED) state = since_drive < BRAKE_S ? BRAKING : RELEASED;
      for (int i = 0; i < 2; ++i) {
        volts[i] = stalled[i] = wrong[i] = 0;
        loop[i].reset();
      }
      return;
    }
    state = DRIVING;
    since_drive = 0;
    for (int i = 0; i < 2; ++i) {
      if (target[i] == 0 && fabsf(speed[i]) < STALL_CPS) {
        volts[i] = 0;
        loop[i].reset();
      } else {
        volts[i] = loop[i].step(target[i], speed[i], feedforward[i]);
      }
      const bool stuck = fabsf(volts[i]) > STALL_V && fabsf(speed[i]) < STALL_CPS;
      stalled[i] = stuck ? stalled[i] + LOOP_S : 0;
      // Turning against both the command and the voltage: encoder or motor wires are swapped.
      const bool against = volts[i] * target[i] > 0 && fabsf(volts[i]) > WRONG_V &&
                           speed[i] * target[i] < 0 && fabsf(speed[i]) > WRONG_CPS;
      wrong[i] = against ? wrong[i] + LOOP_S : 0;
    }
    if (stalled[0] > STALL_S || stalled[1] > STALL_S) state = STALLED;
    if (wrong[0] > WRONG_S || wrong[1] > WRONG_S) state = WRONG_WAY;
    if (state >= STALLED) volts[0] = volts[1] = 0;
  }
};
