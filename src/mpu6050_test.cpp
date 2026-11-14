// Minimal MPU6050/MPU6500 reader for wiring check.
// SDA = GPIO17, SCL = GPIO18, address 0x68 (AD0 low), 100 kHz.
//
// This file is guarded so the full firmware environments compile an empty
// translation unit. Only [env:mpu6050_test] defines MPU6050_TEST_BUILD and
// selects this file with build_src_filter; it does not initialize motors.
// Do not connect the TB6612 inputs to GPIO17/18 while using this test build.

#ifdef MPU6050_TEST_BUILD

#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr uint8_t kSdaPin = 17;
constexpr uint8_t kSclPin = 18;
constexpr uint32_t kI2cHz = 100000;
constexpr uint8_t kMpuAddr = 0x68;

constexpr uint8_t kRegSmplrtDiv = 0x19;
constexpr uint8_t kRegConfig = 0x1A;
constexpr uint8_t kRegGyroConfig = 0x1B;
constexpr uint8_t kRegAccelConfig = 0x1C;
constexpr uint8_t kRegAccelXoutH = 0x3B;
constexpr uint8_t kRegPwrMgmt1 = 0x6B;
constexpr uint8_t kRegWhoAmI = 0x75;

// +/-4 g, +/-500 dps, DLPF 44 Hz, 100 Hz output.
constexpr uint8_t kAccelConfig4G = 0x08;
constexpr uint8_t kGyroConfig500Dps = 0x08;
constexpr uint8_t kDlpf44Hz = 0x03;
constexpr uint8_t kSampleDiv100Hz = 9;

// MPU6050 and pin-compatible MPU6500/MPU9250 register maps.
constexpr float kAccelMps2PerLsb = 9.80665f / 8192.0f;      // +/-4 g
constexpr float kGyroRadSPerLsb = 0.017453292519943295f / 65.5f;  // +/-500 dps
constexpr float kTempCPerLsb = 1.0f / 340.0f;
constexpr float kTempOffsetC = 36.53f;

bool g_ready = false;

bool writeReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(kMpuAddr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t* data, size_t len) {
  Wire.beginTransmission(kMpuAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(kMpuAddr, static_cast<uint8_t>(len)) != len) {
    return false;
  }
  for (size_t i = 0; i < len; ++i) data[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

bool initSensor() {
  uint8_t who = 0;
  if (!readRegs(kRegWhoAmI, &who, 1)) {
    Serial.println("WHO_AM_I read failed (I2C NACK)");
    return false;
  }
  Serial.printf("WHO_AM_I=0x%02X\n", who);
  if (who != 0x68 && who != 0x70 && who != 0x71) {
    Serial.println("unexpected WHO_AM_I; refusing to configure");
    return false;
  }

  if (!writeReg(kRegPwrMgmt1, 0x00)) return false;
  delay(10);
  if (!writeReg(kRegSmplrtDiv, kSampleDiv100Hz)) return false;
  if (!writeReg(kRegConfig, kDlpf44Hz)) return false;
  if (!writeReg(kRegGyroConfig, kGyroConfig500Dps)) return false;
  if (!writeReg(kRegAccelConfig, kAccelConfig4G)) return false;

  Serial.println("MPU6050 ready");
  return true;
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);
  Wire.begin(kSdaPin, kSclPin, kI2cHz);
  Wire.setTimeOut(50);
  Serial.printf("MPU6050 test: SDA=GPIO%u SCL=GPIO%u addr=0x%02X\n",
                static_cast<unsigned>(kSdaPin),
                static_cast<unsigned>(kSclPin),
                static_cast<unsigned>(kMpuAddr));
  g_ready = initSensor();
  if (!g_ready) Serial.println("init failed; retrying every 2s");
}

void loop() {
  if (!g_ready) {
    delay(2000);
    Serial.println("retrying MPU6050 init...");
    g_ready = initSensor();
    return;
  }

  uint8_t raw[14];
  if (!readRegs(kRegAccelXoutH, raw, sizeof raw)) {
    Serial.println("read failed");
    delay(200);
    return;
  }

  const int16_t ax = be16(raw + 0);
  const int16_t ay = be16(raw + 2);
  const int16_t az = be16(raw + 4);
  const int16_t temp = be16(raw + 6);
  const int16_t gx = be16(raw + 8);
  const int16_t gy = be16(raw + 10);
  const int16_t gz = be16(raw + 12);

  Serial.printf(
      "a[%6.2f %6.2f %6.2f] m/s2  g[%7.3f %7.3f %7.3f] rad/s  t=%5.2f C\n",
      ax * kAccelMps2PerLsb, ay * kAccelMps2PerLsb, az * kAccelMps2PerLsb,
      gx * kGyroRadSPerLsb, gy * kGyroRadSPerLsb, gz * kGyroRadSPerLsb,
      temp * kTempCPerLsb + kTempOffsetC);
  delay(200);
}

#endif  // MPU6050_TEST_BUILD
