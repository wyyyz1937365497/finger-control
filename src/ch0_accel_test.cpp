// CH0-only accelerometer stream: hardware I2C SDA=GPIO8, SCL=GPIO9, TCA9548A
// /RESET=GPIO10, mux 0x70. No motor pins are touched. Prints the CH0 MPU's
// three-axis acceleration at 20 Hz so the sensor's local axes can be checked
// by hand. Guarded by CH0_ACCEL_BUILD; other environments compile it empty.
#ifdef CH0_ACCEL_BUILD

#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>
#include <cmath>
#include <cstdint>

namespace {
constexpr int kSda = 8;
constexpr int kScl = 9;
constexpr int kReset = 10;
constexpr uint32_t kClockHz = 100000;
constexpr uint16_t kTimeoutMs = 20;
constexpr uint8_t kMuxAddr = 0x70;
constexpr uint8_t kAccelXoutH = 0x3B;
constexpr uint8_t kWhoAmI = 0x75;
constexpr uint32_t kPeriodMs = 50;  // 20 Hz
constexpr float kG = 9.80665f;
constexpr float kAccelLsbPerG = 8192.0f;  // +/-4 g

uint8_t g_addr = 0;
uint8_t g_who = 0;
uint32_t g_last_print_ms = 0;
uint32_t g_last_retry_ms = 0;

bool writeMux(uint8_t mask) {
  Wire.beginTransmission(kMuxAddr);
  Wire.write(mask);
  return Wire.endTransmission(true) == 0;
}

bool selectCh0() {
  if (!writeMux(0x01)) return false;
  if (Wire.requestFrom(static_cast<uint16_t>(kMuxAddr), static_cast<uint8_t>(1)) != 1) {
    return false;
  }
  return Wire.read() == 0x01;
}

bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission(true) == 0;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission(true) == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t size) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<uint16_t>(addr), size, true) != size) return false;
  for (size_t i = 0; i < size; ++i) data[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

void resetMux() {
  digitalWrite(kReset, LOW);
  pinMode(kReset, OUTPUT_OPEN_DRAIN);
  delayMicroseconds(10);
  digitalWrite(kReset, HIGH);
  pinMode(kReset, INPUT_PULLUP);
  delay(1);
}

bool initCh0() {
  g_addr = 0;
  g_who = 0;
  if (!selectCh0()) return false;
  const bool at68 = probe(0x68);
  const bool at69 = probe(0x69);
  if (!at68 && !at69) return false;
  if (at68 && at69) {
    Serial.println("CH0: two sensors on one channel (0x68 and 0x69)");
    return false;
  }
  const uint8_t addr = at68 ? 0x68 : 0x69;
  uint8_t who = 0;
  if (!readRegs(addr, kWhoAmI, &who, 1)) return false;
  if (who != 0x68 && who != 0x70 && who != 0x71) {
    Serial.printf("CH0: unsupported WHO_AM_I=0x%02X\n", who);
    return false;
  }
  if (!writeReg(addr, 0x6B, 0x01)) return false;  // PLL gyro X, leave sleep
  delay(10);
  if (!(writeReg(addr, 0x6C, 0x00) && writeReg(addr, 0x19, 9) &&
        writeReg(addr, 0x1A, 0x03) && writeReg(addr, 0x1B, 0x08) &&
        writeReg(addr, 0x1C, 0x08))) {
    return false;
  }
  uint8_t config[4] = {};
  if (!readRegs(addr, 0x19, config, sizeof(config)) || config[0] != 9 ||
      config[1] != 3 || config[2] != 0x08 || config[3] != 0x08) {
    return false;
  }
  g_addr = addr;
  g_who = who;
  Serial.printf("CH0: ready addr=0x%02X WHO_AM_I=0x%02X +/-4g 100Hz\n", addr, who);
  return true;
}

int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}
}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.println("CH0 accelerometer stream; no motor pins touched");
  resetMux();
  Wire.setTimeOut(kTimeoutMs);
  if (!Wire.begin(kSda, kScl, kClockHz)) {
    Serial.println("CH0: Wire.begin failed");
    return;
  }
  if (!initCh0()) {
    Serial.println("CH0: init failed; retrying every 1s");
    g_last_retry_ms = millis();
  }
}

void loop() {
  if (g_addr == 0) {
    if (millis() - g_last_retry_ms < 1000) {
      delay(10);
      return;
    }
    g_last_retry_ms = millis();
    resetMux();
    if (!initCh0()) return;
  }
  if (millis() - g_last_print_ms < kPeriodMs) {
    delay(1);
    return;
  }
  g_last_print_ms = millis();
  uint8_t raw[14];
  const bool ok = selectCh0() && readRegs(g_addr, kAccelXoutH, raw, sizeof(raw));
  const bool closed = writeMux(0);
  if (!closed) resetMux();
  if (!ok || !closed) {
    Serial.println("CH0: read failed");
    return;
  }
  const float ax = be16(raw + 0) / kAccelLsbPerG * kG;
  const float ay = be16(raw + 2) / kAccelLsbPerG * kG;
  const float az = be16(raw + 4) / kAccelLsbPerG * kG;
  const float norm = std::sqrt(ax * ax + ay * ay + az * az);
  Serial.printf("CH0 t_us=%lld ax=%.4f ay=%.4f az=%.4f |a|=%.4f\n",
                static_cast<long long>(esp_timer_get_time()), ax, ay, az, norm);
}

#endif  // CH0_ACCEL_BUILD
