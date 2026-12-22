// Runs the real firmware file with simulated motors.
//   firmware [supply volts] [fault]      fault: none, stall (M1 blocked), swapped (M1 wires swapped)
#include "../../mct443s_esp32/mct443s_esp32.ino"

static void motors(float supply, const char *fault) {
  float speed[2] = {}, phase[2] = {.1f, .1f};
  uint32_t last = micros();
  for (;;) {
    usleep(100);
    const uint32_t now = micros();
    const float dt = (now - last) * 1e-6f;
    last = now;
    for (int i = 0; i < 2; ++i) {
      const int a = pinLevel[PIN_IN1[i]], b = pinLevel[PIN_IN2[i]];
      float volts = pinLevel[PIN_STBY] ? (a - b) * pinDuty[PIN_PWM[i]] / 1023.f * supply : 0;
      if (i == 0 && !strcmp(fault, "swapped")) volts = -volts;
      const float friction = .7f * tanhf(speed[i] / 15);
      const float drag = pinLevel[PIN_STBY] ? speed[i] : speed[i] * .2f;  // released wheels roll on
      speed[i] += dt / .1f * ((volts - friction) / VOLT_PER_CPS * (i ? 1.f : .9f) - drag);  // unequal motors
      if (i == 0 && !strcmp(fault, "stall")) speed[i] = 0;
      phase[i] += speed[i] * dt / 2;  // two counts per encoder period
      const float p = phase[i] - floorf(phase[i]);
      pinLevel[PIN_ENC_B[i]] = p >= .75f || p < .25f;
      const int level = p < .45f || p > .97f;  // unequal high and low times, like a real encoder
      if (level != pinLevel[PIN_ENC_A[i]]) {
        pinLevel[PIN_ENC_A[i]] = level;
        if (isr[PIN_ENC_A[i]]) isr[PIN_ENC_A[i]]();
      }
    }
  }
}

int main(int argc, char **argv) {
  for (int i = 0; i < 2; ++i) pinLevel[PIN_ENC_A[i]] = pinLevel[PIN_ENC_B[i]] = 1;
  std::thread(motors, argc > 1 ? atof(argv[1]) : 11.5f, argc > 2 ? argv[2] : "none").detach();
  setup();
  for (;;) {
    loop();
    usleep(200);
  }
}
