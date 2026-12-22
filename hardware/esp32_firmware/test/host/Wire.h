// Simulated BMI160 at rest, mounted upside down.
#pragma once
#include "Arduino.h"
struct FakeWire {
  uint8_t reg = 0, sent = 0, data[16] = {}, pos = 0;
  uint32_t lastSample = 0;
  void begin(int, int, uint32_t) {}
  void setTimeOut(int) {}
  void beginTransmission(uint8_t a) { addr = a; sent = 0; }
  void write(uint8_t v) { if (sent++ == 0) reg = v; }
  int endTransmission(bool = true) { return addr == 0x69 ? 0 : 2; }
  int requestFrom(int, int n) {
    pos = 0;
    memset(data, 0, sizeof(data));
    if (reg == 0x00) data[0] = 0xD1;
    if (reg == 0x03) data[0] = 0x14;
    if (reg == 0x1B) data[0] = micros() - lastSample >= 5000 ? 0x40 : 0;
    if (reg == 0x0C) { lastSample = micros(); data[11] = 0xE0; }  // acceleration z = -8192 = -1 g
    return n;
  }
  uint8_t read() { return data[pos++]; }
  uint8_t addr = 0;
};
static FakeWire Wire;
