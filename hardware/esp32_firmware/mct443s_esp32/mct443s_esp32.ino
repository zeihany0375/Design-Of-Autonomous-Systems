// MCT443s robot ESP32 firmware - stage 1: BMI160 IMU over USB serial.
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
//   $ERR,<text>*HH
//
// Encoders and motor control are not implemented yet: this firmware never
// drives any motor pin.

#include <Arduino.h>
#include <Wire.h>

static const char *FW_VERSION = "0.1.0-imu";
static const uint32_t SERIAL_BAUD = 460800;
static const int PIN_SDA = 21;
static const int PIN_SCL = 22;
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
static void sendLine(const char *body) {
  uint8_t cs = 0;
  for (const char *p = body; *p; ++p) cs ^= (uint8_t)*p;
  char tail[8];
  snprintf(tail, sizeof(tail), "*%02X\r\n", cs);
  Serial.write('$');
  Serial.print(body);
  Serial.print(tail);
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

// ---------------------------------------------------------------- main
void setup() {
  Serial.setTxBufferSize(2048);
  Serial.begin(SERIAL_BAUD);
  Wire.begin(PIN_SDA, PIN_SCL, I2C_HZ);
  Wire.setTimeOut(5);
  delay(50);
  char hello[64];
  snprintf(hello, sizeof(hello), "INFO,fw=%s,boot=1", FW_VERSION);
  sendLine(hello);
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
