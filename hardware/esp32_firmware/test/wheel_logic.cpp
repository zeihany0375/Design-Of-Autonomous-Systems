// Checks of wheel.h and protocol.h without real time.
#include <stdio.h>
#include <initializer_list>
#include "../mct443s_esp32/protocol.h"
#include "../mct443s_esp32/wheel.h"

static int failures = 0;
#define CHECK(ok) do { if (!(ok)) { printf("line %d: %s\n", __LINE__, #ok); ++failures; } } while (0)

struct Motor {  // 0.1 ms steps, encoder with unequal high and low times
  float supply_factor, tau, friction, speed = 0, phase = .1f;
  bool level = true;
  Edges edges;
  void run(float volts, uint32_t &t, bool blocked = false) {
    for (int k = 0; k < 100; ++k, t += 100) {
      speed += 1e-4f / tau * ((volts * supply_factor - friction * tanhf(speed / 15)) / VOLT_PER_CPS - speed);
      if (blocked) speed = 0;
      phase += speed * 1e-4f / 2;
      const float p = phase - floorf(phase);
      const bool now = p < .4f;
      if (now != level) edges.add(speed > 0 ? 1 : -1, t), level = now;
    }
  }
};

static void speedLoop(float factor, float tau, float friction, float target) {
  Motor m[2] = {{factor, tau, friction}, {factor * .9f, tau, friction}};
  Drive d;
  uint32_t t = 4294000000u;  // the microsecond counter overflows during the test
  float peak = 0, sum = 0, worst = 0;
  int settled = 0;
  for (int i = 0; i < 300; ++i) {
    const float goal = target * fminf(1, i / 50.f);  // the Pi ramps the speed up
    d.command(goal, goal, 0, 0);
    const float speed[2] = {m[0].edges.speed(t), m[1].edges.speed(t)};
    d.step(speed);
    for (int k = 0; k < 2; ++k) CHECK(fabsf(d.volts[k]) <= SUPPLY_V);
    m[0].run(d.volts[0], t);
    t -= 10000;
    m[1].run(d.volts[1], t);
    peak = fmaxf(peak, m[1].speed / target);
    if (i >= 150) sum += m[1].speed, ++settled, worst = fmaxf(worst, fabsf(m[1].speed / target - 1));
  }
  const float mean = sum / settled / target;
  const bool good = d.state == DRIVING && fabsf(mean - 1) < .02f && worst < .10f && peak < 1.25f;
  if (!good) printf("supply x%.2f tau %.2f friction %.1f target %.0f: mean %.3f worst %.3f peak %.2f state %d\n",
                    factor, tau, friction, target, mean, worst, peak, d.state);
  CHECK(good);
}

int main() {
  for (float factor : {.8f, 1.f, 1.2f}) for (float tau : {.05f, .1f, .25f}) for (float friction : {.3f, 1.2f})
    for (float target : {110.f, 275.f, 440.f, 1100.f, -275.f}) speedLoop(factor, tau, friction, target);

  {  // spikes on the encoder wire do not count, real edges in both directions do
    Edges e;
    uint32_t t = 0;
    const bool a[4] = {1, 1, 0, 0}, b[4] = {1, 0, 0, 1};
    e.edge(0, 1, t);
    const int32_t start = e.count;
    for (int k = 0; k < 400; ++k) {
      if (k % 2 == 0) e.edge(a[k % 4], b[k % 4], t += 900);
      for (int s = 0; s < 3; ++s) e.edge(a[k % 4], b[k % 4], t += 5);  // the spike is over when the pin is read
    }
    CHECK(e.count - start == 200);
    CHECK(fabsf(e.speed(t) - 2e6f / (900 * 2 + 60)) < 40);
    for (int k = 398; k >= 0; k -= 2) e.edge(a[(k + 2) % 4] ? 0 : 1, b[(k + 2) % 4], t += 900);
    CHECK(e.count < start + 200);
  }
  {  // a magnet that is off centre must not look like a changing speed
    Edges e;
    float low = 1e9, high = 0;
    double turns = 0;
    uint32_t t = 0;
    int edges = 0;
    for (; t < 400000u; t += 20) {
      turns += 1100. / 22 * 20e-6;  // about 1 m/s
      const double seen = turns + .015 * sin(2 * M_PI * turns);
      while (edges < (int)floor(seen * 22)) e.add(1, t), ++edges;
      if (t > 100000u && t % 10000u == 0) low = fminf(low, e.speed(t)), high = fmaxf(high, e.speed(t));
    }
    if (high - low > 40) printf("speed seems to swing by %.0f of 1100\n", high - low);
    CHECK(high - low <= 40);
  }
  {  // commands stop: brake within the timeout, then release
    Drive d;
    const float moving[2] = {200, 200};
    d.command(200, 200, 0, 0);
    int driving = 0, braking = 0;
    for (int i = 0; i < 200; ++i) { d.step(moving); driving += d.state == DRIVING; braking += d.state == BRAKING; }
    CHECK(driving >= 19 && driving <= 21);
    CHECK(braking >= 98 && braking <= 101);
    CHECK(d.state == RELEASED && d.volts[0] == 0 && d.volts[1] == 0);
  }
  {  // power-up: nothing moves before a command, and a bad command changes nothing
    Drive d;
    const float still[2] = {};
    d.step(still);
    CHECK(d.state == RELEASED);
    CHECK(!d.command(NAN, 100, 0, 0) && !d.command(100, INFINITY, 0, 0));
    d.step(still);
    CHECK(d.state == RELEASED && d.volts[0] == 0);
  }
  for (float speed : {0.f, -200.f}) {  // blocked wheel, swapped wires: off, and off until a zero command
    Drive d;
    const float seen[2] = {speed, 200};
    int steps = 0;
    while (d.state < STALLED && ++steps < 300) d.command(200, 200, 6, 0), d.step(seen);
    CHECK(d.state == (speed == 0 ? STALLED : WRONG_WAY) && steps < 100);
    for (int i = 0; i < 300; ++i) d.command(200, 200, 0, 0), d.step(seen);
    CHECK(d.state >= STALLED && d.volts[0] == 0 && d.volts[1] == 0);
    d.command(0, 0, 0, 0);
    d.step(seen);
    CHECK(d.state == RELEASED || d.state == BRAKING);
  }
  {  // serial lines
    auto parse = [](const char *body, int spoil, float *c) {
      char line[120];
      snprintf(line, sizeof(line), "$%s*%02X", body, checksum(body, strlen(body)) ^ spoil);
      return parseCommand(line, c);
    };
    float c[4];
    CHECK(parse("CMD,7,100.5,-20,1.25,-0.5", 0, c) && c[0] == 100.5f && c[1] == -20 && c[2] == 1.25f && c[3] == -.5f);
    CHECK(!parse("CMD,7,100.5,-20,1.25,-0.5", 1, c));
    CHECK(!parse("CMD,7,1,2,3", 0, c) && !parse("CMD,7,1,2,3,4,5", 0, c) && !parse("CMD,,1,2,3,4", 0, c));
    CHECK(!parse("CMD,7,1,,3,4", 0, c) && !parse("CMX,7,1,2,3,4", 0, c));
    LineReader r;
    int lines = 0;
    for (int i = 0; i < 500; ++i) lines += r.add('x');
    lines += r.add('\n');
    CHECK(lines == 0);
    for (const char *p = "junk$CMD,1*00\n"; *p; ++p) if (r.add(*p)) { ++lines; CHECK(!strcmp(r.text, "$CMD,1*00")); }
    CHECK(lines == 1);
  }
  printf("%d failures\n", failures);
  return failures != 0;
}
