// MCT443s robot ESP32 firmware: BMI160 IMU, wheel encoders and wheel-speed loops over USB serial.
//
// Wiring (PCB "IMU" connector, GY-BMI160 breakout): SDA = GPIO21, SCL = GPIO22.
// The Pi talks to this board through its USB (CP2102) port at 460800 baud.
//
// Output: one ASCII line per message, NMEA-style, so it can be read with any
// serial monitor and checked with an XOR checksum:
//   $IMU,<seq>,<t_us>,<ax>,<ay>,<az>,<gx>,<gy>,<gz>*HH
//       raw signed 16-bit counts in the IMU's own axes, t_us = ESP32 micros()
//       when the sample was read. Scaling is given by the $INFO line.
//   $INFO,fw=...,chip=0xD1,addr=0x69,odr_hz=200,acc_lsb_per_g=8192,gyr_lsb_per_dps=65.6*HH
//   $STAT,<uptime_ms>,<samples>,<i2c_errors>,<reinits>,<imu_ok>*HH  (every second)
//   $ENC,<seq>,<t_us>,<m1_count>,<m2_count>,<m1_cps>,<m2_cps>,<m1_mV>,<m2_mV>,<state>*HH  (50 Hz)
//       state: 0 released, 1 driving, 2 braking, 3 stalled, 4 turning the wrong way (see wheel.h)
//   $ERR,<text>*HH
//
// Input, at least every 0.2 s or the motors stop:
//   $CMD,<seq>,<m1_cps>,<m2_cps>,<m1_volt>,<m2_volt>*HH
//       wanted encoder counts per second and expected motor voltage (0 = work it out here)
//
// The motors stay off after power-up until a valid non-zero $CMD arrives.
// The wheel part runs in its own task, so a slow or missing IMU cannot delay a stop.

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "protocol.h"
#include "wheel.h"

static const char *FW_VERSION = "0.2.0";
static const uint32_t SERIAL_BAUD = 460800;
static const uint32_t I2C_HZ = 400000;

// BMI160 registers (datasheet BST-BMI160-DS000).
static const uint8_t REG_CHIP_ID = 0x00;   // reads 0xD1
static const uint8_t REG_ERR = 0x02;
static const uint8_t REG_PMU_STATUS = 0x03;
static const uint8_t REG_DATA_GYR = 0x0C;  // gyr x,y,z then acc x,y,z (12 bytes, little endian)
static const uint8_t REG_STATUS = 0x1B;    // bit6 drdy_gyr, bit7 drdy_acc
static const uint8_t REG_ACC_CONF = 0x40;
static const uint8_t REG_ACC_RANGE = 0x41;
static const uint8_t REG_GYR_CONF = 0x42;
static const uint8_t REG_GYR_RANGE = 0x43;
static const uint8_t REG_CMD = 0x7E;
static const uint8_t CHIP_ID = 0xD1;

static const uint8_t ODR_200HZ = 0x09;        // acc_odr / gyr_odr code for 200 Hz
static const uint8_t BWP_NORMAL = 0x02 << 4;  // normal filter mode
static const uint8_t ACC_RANGE_4G = 0x05;     // 8192 LSB/g
static const uint8_t GYR_RANGE_500 = 0x02;    // 65.6 LSB/(deg/s)

static uint8_t imuAddr = 0;
static bool imuOk = false;
static uint32_t seq = 0;
static uint32_t samples = 0;
static uint32_t i2cErrors = 0;
static uint32_t reinits = 0;
static uint32_t consecutiveErrors = 0;
static uint32_t lastStatMs = 0;
static uint32_t lastInitTryMs = 0;
static uint32_t lastSampleMs = 0;

// ---------------------------------------------------------------- output
static void sendLine(const char *body) {  // one write per line, because two tasks use the port
  char line[180];
  const int n = snprintf(line, sizeof(line), "$%s*%02X\r\n", body, checksum(body, strlen(body)));
  if (n > 0 && n < (int)sizeof(line)) Serial.write((const uint8_t *)line, n);
}

static void sendError(const char *text) {
  char buf[96];
  snprintf(buf, sizeof(buf), "ERR,%s", text);
  sendLine(buf);
}

// ---------------------------------------------------------------- I2C
static bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool readRegs(uint8_t reg, uint8_t *dst, size_t len) {
  Wire.beginTransmission(imuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)imuAddr, (int)len) != (int)len) return false;
  for (size_t i = 0; i < len; ++i) dst[i] = Wire.read();
  return true;
}

static bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// ---------------------------------------------------------------- BMI160
static bool initImu() {
  imuOk = false;
  imuAddr = probe(0x69) ? 0x69 : (probe(0x68) ? 0x68 : 0);
  if (!imuAddr) {
    sendError("imu_not_found_on_i2c");
    return false;
  }
  uint8_t id = 0;
  if (!readRegs(REG_CHIP_ID, &id, 1) || id != CHIP_ID) {
    char msg[48];
    snprintf(msg, sizeof(msg), "unexpected_chip_id_0x%02X", id);
    sendError(msg);
    return false;
  }
  bool ok = writeReg(REG_CMD, 0xB6);  // soft reset
  delay(100);
  ok = ok && writeReg(REG_CMD, 0x11);  // accelerometer -> normal mode
  delay(5);
  ok = ok && writeReg(REG_CMD, 0x15);  // gyroscope -> normal mode
  delay(90);
  ok = ok && writeReg(REG_ACC_CONF, BWP_NORMAL | ODR_200HZ);
  ok = ok && writeReg(REG_ACC_RANGE, ACC_RANGE_4G);
  ok = ok && writeReg(REG_GYR_CONF, BWP_NORMAL | ODR_200HZ);
  ok = ok && writeReg(REG_GYR_RANGE, GYR_RANGE_500);
  delay(10);
  uint8_t pmu = 0, err = 0;
  ok = ok && readRegs(REG_PMU_STATUS, &pmu, 1) && readRegs(REG_ERR, &err, 1);
  // PMU_STATUS: acc bits[5:4] == 01 and gyr bits[3:2] == 01 mean normal mode.
  if (!ok || ((pmu >> 4) & 0x3) != 1 || ((pmu >> 2) & 0x3) != 1 || err != 0) {
    char msg[64];
    snprintf(msg, sizeof(msg), "imu_config_failed_pmu_0x%02X_err_0x%02X", pmu, err);
    sendError(msg);
    return false;
  }
  char info[160];
  snprintf(info, sizeof(info),
           "INFO,fw=%s,chip=0x%02X,addr=0x%02X,odr_hz=200,acc_lsb_per_g=8192,gyr_lsb_per_dps=65.6",
           FW_VERSION, id, imuAddr);
  sendLine(info);
  imuOk = true;
  consecutiveErrors = 0;
  lastSampleMs = millis();
  return true;
}

static inline int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static void pollImu() {
  uint8_t status = 0;
  if (!readRegs(REG_STATUS, &status, 1)) {
    ++i2cErrors;
    ++consecutiveErrors;
    return;
  }
  if (!(status & 0x40)) {  // no new gyro sample yet
    if (millis() - lastSampleMs > 100) {  // sensor stopped producing data
      sendError("imu_data_timeout");
      imuOk = false;
    }
    return;
  }
  uint8_t d[12];
  uint32_t t = micros();
  if (!readRegs(REG_DATA_GYR, d, sizeof(d))) {
    ++i2cErrors;
    ++consecutiveErrors;
    return;
  }
  consecutiveErrors = 0;
  lastSampleMs = millis();
  ++samples;
  char buf[112];
  snprintf(buf, sizeof(buf), "IMU,%lu,%lu,%d,%d,%d,%d,%d,%d", (unsigned long)seq++, (unsigned long)t,
           le16(d + 6), le16(d + 8), le16(d + 10), le16(d + 0), le16(d + 2), le16(d + 4));
  sendLine(buf);
}

// ---------------------------------------------------------------- wheels
static portMUX_TYPE edgeLock = portMUX_INITIALIZER_UNLOCKED;
static Edges edges[2];
static Drive drive;
static LineReader reader;

static void IRAM_ATTR onEdge(int i) {
  const bool same = digitalRead(PIN_ENC_A[i]) == digitalRead(PIN_ENC_B[i]);
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&edgeLock);
  edges[i].add(same ? 1 : -1, now);
  portEXIT_CRITICAL_ISR(&edgeLock);
}
static void IRAM_ATTR onEdge1() { onEdge(0); }
static void IRAM_ATTR onEdge2() { onEdge(1); }

static const int PWM_HZ = 20000, PWM_BITS = 10;

static void setupPwm(int i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_PWM[i], PWM_HZ, PWM_BITS);
#else
  ledcSetup(i, PWM_HZ, PWM_BITS);
  ledcAttachPin(PIN_PWM[i], i);
#endif
}

static void writePwm(int i, int duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_PWM[i], duty);
#else
  ledcWrite(i, duty);
#endif
}

static void writeMotors() {
  const int full = (1 << PWM_BITS) - 1;
  for (int i = 0; i < 2; ++i) {
    const float v = drive.volts[i];
    const bool brake = drive.state >= BRAKING || (drive.state == DRIVING && v == 0);
    digitalWrite(PIN_IN1[i], v > 0 || brake ? HIGH : LOW);
    digitalWrite(PIN_IN2[i], v < 0 || brake ? HIGH : LOW);
    writePwm(i, brake ? full : (int)lroundf(fabsf(v) / SUPPLY_V * full));
  }
  digitalWrite(PIN_STBY, drive.state == RELEASED ? LOW : HIGH);
}

static void wheelTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t encSeq = 0;
  bool report = false;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));  // LOOP_S
    while (Serial.available() > 0) {
      float c[4];
      if (reader.add((char)Serial.read()) && parseCommand(reader.text, c)) drive.command(c[0], c[1], c[2], c[3]);
    }
    portENTER_CRITICAL(&edgeLock);
    const Edges now[2] = {edges[0], edges[1]};
    const uint32_t t = micros();
    portEXIT_CRITICAL(&edgeLock);
    const float speed[2] = {now[0].speed(t), now[1].speed(t)};
    drive.step(speed);
    writeMotors();
    report = !report;
    if (report) {
      char buf[128];
      snprintf(buf, sizeof(buf), "ENC,%lu,%lu,%ld,%ld,%.1f,%.1f,%d,%d,%d", (unsigned long)encSeq++, (unsigned long)t,
               (long)now[0].count, (long)now[1].count, speed[0], speed[1], (int)lroundf(drive.volts[0] * 1000),
               (int)lroundf(drive.volts[1] * 1000), (int)drive.state);
      sendLine(buf);
    }
  }
}

static void setupWheels() {
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);  // driver off before anything else
  for (int i = 0; i < 2; ++i) {
    pinMode(PIN_IN1[i], OUTPUT);
    pinMode(PIN_IN2[i], OUTPUT);
    setupPwm(i);
    pinMode(PIN_ENC_A[i], INPUT_PULLUP);
    pinMode(PIN_ENC_B[i], INPUT_PULLUP);
  }
  writeMotors();
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[0]), onEdge1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[1]), onEdge2, CHANGE);
}

// ---------------------------------------------------------------- main
void setup() {
  setupWheels();
  Serial.setTxBufferSize(4096);
  Serial.begin(SERIAL_BAUD);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(5);
  delay(50);
  char hello[64];
  snprintf(hello, sizeof(hello), "INFO,fw=%s,boot=1", FW_VERSION);
  sendLine(hello);
  xTaskCreatePinnedToCore(wheelTask, "wheels", 6144, nullptr, 5, nullptr, 1);  // above loop()
  lastInitTryMs = millis();
  initImu();
}

void loop() {
  uint32_t now = millis();
  if (imuOk) {
    pollImu();
    if (consecutiveErrors >= 10) {
      sendError("imu_i2c_lost");
      imuOk = false;
    }
  } else if (now - lastInitTryMs >= 500) {  // retry, e.g. after a loose connector
    lastInitTryMs = now;
    ++reinits;
    initImu();
  }
  if (now - lastStatMs >= 1000) {
    lastStatMs = now;
    char buf[96];
    snprintf(buf, sizeof(buf), "STAT,%lu,%lu,%lu,%lu,%d", (unsigned long)now, (unsigned long)samples,
             (unsigned long)i2cErrors, (unsigned long)reinits, imuOk ? 1 : 0);
    sendLine(buf);
  }
}
