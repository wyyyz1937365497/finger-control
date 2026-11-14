// Independent wiring test, selected only by env:soft4_mpu_test.
// Disconnect the TCA, including its RESET connection to GPIO10.
#ifdef SOFT4_MPU_TEST_BUILD

#include <Arduino.h>
#include <esp_timer.h>
#include <cstdlib>
#include <cstring>

#include "line_reader.h"
#include "soft_i2c.h"

namespace {

constexpr uint8_t kMpuAddr = 0x68;
constexpr uint32_t kRetryMs = 2000;
constexpr uint32_t kSamplePeriodMs = 20;
constexpr int64_t kStaleUs = 100000;
constexpr float kAccelScale = 9.80665f / 8192.0f;
constexpr float kGyroScale = 0.017453292519943295f / 65.5f;


SoftI2c g_buses[] = {{8, 9}, {6, 7}, {10, 11}, {1, 2}};
constexpr size_t kCount = sizeof(g_buses) / sizeof(g_buses[0]);
bool g_ready[kCount] = {};
uint32_t g_lastInit[kCount] = {};

struct Sample {
  float accel[3] = {};
  float gyro[3] = {};
  uint32_t seq = 0;
  int64_t time_us = 0;
  bool valid = false;
};
Sample g_samples[kCount];
LineReader g_lines;
uint8_t g_stream_hz = 20;
uint32_t g_next_sample_ms = 0;
uint32_t g_next_stream_ms = 0;

int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

void initSensor(size_t channel) {
  SoftI2c& bus = g_buses[channel];
  g_lastInit[channel] = millis();
  g_ready[channel] = false;
  g_samples[channel].valid = false;
  uint8_t who = 0;
  if (!bus.readRegs(0x75, &who, 1)) {
    Serial.printf("MPU%u WHO_AM_I failed: %s (SDA=%d SCL=%d)\n",
                  static_cast<unsigned>(channel), bus.error(),
                  digitalRead(bus.sda()), digitalRead(bus.scl()));
    return;
  }
  Serial.printf("MPU%u WHO_AM_I=0x%02X\n", static_cast<unsigned>(channel), who);
  if (who != 0x68 && who != 0x70 && who != 0x71) {
    Serial.printf("MPU%u unsupported WHO_AM_I\n", static_cast<unsigned>(channel));
    return;
  }
  // Reset before configuring so previous firmware settings cannot leak in.
  if (!bus.writeReg(0x6B, 0x80)) {
    Serial.printf("MPU%u reset failed: %s\n",
                  static_cast<unsigned>(channel), bus.error());
    return;
  }
  delay(100);
  // Wake using the X-gyro PLL, enable every axis, 100 Hz, +/-500 dps, +/-4 g.
  const bool ok = bus.writeReg(0x6B, 0x01) && bus.writeReg(0x6C, 0x00) &&
                  bus.writeReg(0x19, 9) && bus.writeReg(0x1A, 0x03) &&
                  bus.writeReg(0x1B, 0x08) && bus.writeReg(0x1C, 0x08);
  g_ready[channel] = ok;
  Serial.printf("MPU%u %s\n", static_cast<unsigned>(channel),
                ok ? "ready" : bus.error());
}

void readSample(size_t channel) {
  uint8_t raw[14];
  Sample& sample = g_samples[channel];
  SoftI2c& bus = g_buses[channel];
  ++sample.seq;
  sample.valid = bus.readRegs(0x3B, raw, sizeof(raw));
  sample.time_us = esp_timer_get_time();
  if (!sample.valid) {
    Serial.printf("MPU%u read failed: %s\n",
                  static_cast<unsigned>(channel), bus.error());
    g_ready[channel] = false;
    g_lastInit[channel] = millis();
    return;
  }
  for (size_t axis = 0; axis < 3; ++axis) {
    sample.accel[axis] = be16(raw + 2 * axis) * kAccelScale;
    sample.gyro[axis] = be16(raw + 8 + 2 * axis) * kGyroScale;
  }
}

void printSweep() {
  const int64_t now_us = esp_timer_get_time();
  Serial.printf("IMUALL t=%lld", static_cast<long long>(now_us));
  for (size_t i = 0; i < kCount; ++i) {
    const Sample& s = g_samples[i];
    if (!s.valid || now_us - s.time_us > kStaleUs) {
      Serial.printf(";c%u=none", static_cast<unsigned>(i));
      continue;
    }
    Serial.printf(";c%u=%lu,%lld,1,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f",
                  static_cast<unsigned>(i), static_cast<unsigned long>(s.seq),
                  static_cast<long long>(s.time_us),
                  s.accel[0], s.accel[1], s.accel[2],
                  s.gyro[0], s.gyro[1], s.gyro[2]);
  }
  Serial.println();
}

void processCommand(const char* line) {
  if (std::strcmp(line, "IMUALL") == 0) {
    printSweep();
  } else if (std::strncmp(line, "STREAM ", 7) == 0) {
    const char* value = line + 7;
    char* end = nullptr;
    const long hz = std::strtol(value, &end, 10);
    if (end == value || *end != '\0' || hz < 0 || hz > 20) {
      Serial.println("ERR STREAM RANGE 0..20");
      return;
    }
    g_stream_hz = static_cast<uint8_t>(hz);
    g_next_stream_ms = millis();
    Serial.printf("OK STREAM %u\n", static_cast<unsigned>(g_stream_hz));
  } else if (*line != '\0') {
    Serial.println("ERR COMMAND use IMUALL or STREAM 0..20");
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("SOFT4 MPU: four independent software I2C buses; no TCA, no motors");
  for (size_t i = 0; i < kCount; ++i) {
    SoftI2c& bus = g_buses[i];
    bus.begin();
    delay(2);
    Serial.printf("MPU%u SDA=GPIO%u SCL=GPIO%u addr=0x%02X idle=%d,%d\n",
                  static_cast<unsigned>(i), bus.sda(), bus.scl(), kMpuAddr,
                  digitalRead(bus.sda()), digitalRead(bus.scl()));
  }
  for (size_t i = 0; i < kCount; ++i) initSensor(i);
}

void loop() {
  for (unsigned budget = 0; budget < 64 && Serial.available(); ++budget) {
    if (g_lines.feed(static_cast<uint8_t>(Serial.read()))) {
      processCommand(g_lines.line());
    }
  }
  const uint32_t now = millis();
  if (static_cast<int32_t>(now - g_next_sample_ms) >= 0) {
    g_next_sample_ms = now + kSamplePeriodMs;
    for (size_t i = 0; i < kCount; ++i) {
      if (g_ready[i]) {
        readSample(i);
      } else if (static_cast<uint32_t>(now - g_lastInit[i]) >= kRetryMs) {
        initSensor(i);
      }
    }
  }
  if (g_stream_hz && static_cast<int32_t>(now - g_next_stream_ms) >= 0) {
    g_next_stream_ms = now + 1000 / g_stream_hz;
    printSweep();
  }
  delay(1);
}

#endif  // SOFT4_MPU_TEST_BUILD
