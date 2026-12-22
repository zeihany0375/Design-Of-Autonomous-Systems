// Just enough of the Arduino and FreeRTOS functions to run the firmware on Linux.
// The simulated motors react to the pins the firmware writes, and drive its encoder pins.
#pragma once
#include <math.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#define IRAM_ATTR
#define ESP_ARDUINO_VERSION_MAJOR 3
enum { LOW = 0, HIGH = 1, OUTPUT, INPUT_PULLUP, CHANGE };
static std::atomic<int> pinLevel[40], pinDuty[40];
static void (*isr[40])() = {};

inline uint32_t micros() {
  static const auto start = std::chrono::steady_clock::now();
  return (uint32_t)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start).count();
}
inline uint32_t millis() { return micros() / 1000; }
inline void delay(int ms) { usleep(ms * 1000); }
inline void pinMode(int, int) {}
inline void digitalWrite(int p, int v) { pinLevel[p] = v; }
inline int digitalRead(int p) { return pinLevel[p]; }
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int p, void (*f)(), int) { isr[p] = f; }
inline bool ledcAttach(int, int, int) { return true; }
inline void ledcWrite(int p, int duty) { pinDuty[p] = duty; }

typedef std::recursive_mutex portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(m) (m)->lock()
#define portEXIT_CRITICAL(m) (m)->unlock()
#define portENTER_CRITICAL_ISR(m) (m)->lock()
#define portEXIT_CRITICAL_ISR(m) (m)->unlock()
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) (ms)
inline TickType_t xTaskGetTickCount() { return millis(); }
inline void vTaskDelayUntil(TickType_t *wake, TickType_t ticks) {
  *wake += ticks;
  const int32_t left = (int32_t)(*wake - millis());
  if (left > 0) usleep(left * 1000);
}
inline void xTaskCreatePinnedToCore(void (*f)(void *), const char *, int, void *arg, int, void *, int) {
  std::thread(f, arg).detach();
}

struct FakeSerial {  // a virtual serial port. Its name is printed at start
  int fd = -1, peeked = -1;
  void setTxBufferSize(int) {}
  void begin(uint32_t) {
    fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    grantpt(fd);
    unlockpt(fd);
    const int side = open(ptsname(fd), O_RDWR | O_NOCTTY);  // kept open so the port survives reconnects
    termios t;
    tcgetattr(side, &t);
    cfmakeraw(&t);
    tcsetattr(side, TCSANOW, &t);
    printf("%s\n", ptsname(fd));
    fflush(stdout);
  }
  void write(const uint8_t *p, int n) { if (::write(fd, p, n) < 0) {} }
  int available() {
    uint8_t c;
    if (peeked < 0 && ::read(fd, &c, 1) == 1) peeked = c;
    return peeked >= 0;
  }
  int read() { const int c = peeked; peeked = -1; return c; }
};
static FakeSerial Serial;
