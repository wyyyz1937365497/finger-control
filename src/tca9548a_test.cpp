// Hardware I2C diagnostic only; no motor pins are initialized.
// SDA=GPIO8, SCL=GPIO9, TCA /RESET=GPIO10. IMUs on CH0..CH3.
#ifdef TCA9548A_TEST_BUILD

#include <Arduino.h>
#include <Wire.h>
#include <cmath>

namespace {
constexpr int kSda = 8;
constexpr int kScl = 9;
constexpr int kReset = 10;
constexpr uint32_t kClockHz = 100000;
constexpr uint16_t kTimeoutMs = 20;
constexpr uint32_t kRetryMs = 2000;
constexpr uint32_t kSampleMs = 200;
constexpr uint8_t kCount = 4;

struct Imu {
  bool ready = false;
  uint8_t addr = 0;
  uint8_t who = 0;
  uint32_t seq = 0;
  uint32_t last_attempt_ms = 0;
};
Imu g_imus[kCount];
bool g_bus_ready = false;
uint8_t g_mux = 0;
uint8_t g_tx_error = 0;
size_t g_rx_count = 0;
uint32_t g_last_mux_probe_ms = 0;
uint32_t g_last_sample_ms = 0;
uint32_t g_last_status_ms = 0;

void resetMux() {
  // Active low, open drain: do not fight a module-side reset pull-up.
  digitalWrite(kReset, LOW);
  pinMode(kReset, OUTPUT_OPEN_DRAIN);
  delayMicroseconds(10);
  digitalWrite(kReset, HIGH);
  pinMode(kReset, INPUT_PULLUP);
  delay(1);
  g_mux = 0;
  for (auto& imu : g_imus) {
    imu.ready = false;
    imu.last_attempt_ms = millis() - kRetryMs;
  }
  Serial.printf("TCA RESET GPIO10 released=%d\n", digitalRead(kReset));
}

bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  g_tx_error = Wire.endTransmission(true);
  return g_tx_error == 0;
}

bool writeControl(uint8_t mask) {
  Wire.beginTransmission(g_mux);
  Wire.write(mask);
  g_tx_error = Wire.endTransmission(true);
  return g_tx_error == 0;
}

bool readBytes(uint8_t addr, uint8_t* data, size_t size) {
  g_rx_count = Wire.requestFrom(static_cast<uint16_t>(addr), size, true);
  if (g_rx_count != size) return false;
  for (size_t i = 0; i < size; ++i) data[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

bool selectChannel(uint8_t ch) {
  const uint8_t mask = static_cast<uint8_t>(1u << ch);
  if (!writeControl(mask)) return false;
  // TCA has no register pointer. Reading must not first write a zero byte.
  uint8_t actual = 0;
  if (!readBytes(g_mux, &actual, 1)) return false;
  if (actual != mask) {
    Serial.printf("TCA mask mismatch: expected=0x%02X actual=0x%02X\n", mask, actual);
    return false;
  }
  return true;
}

bool writeReg(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  g_tx_error = Wire.endTransmission(true);
  return g_tx_error == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t* data, size_t size) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  g_tx_error = Wire.endTransmission(false);
  if (g_tx_error != 0) return false;
  // In core 2.0.17 this completes the pending write/repeated START and
  // releases Wire's transaction lock, including when the slave NACKs.
  return readBytes(addr, data, size);
}

bool testMux() {
  constexpr uint8_t masks[] = {
      0x00, 0x01, 0x02, 0x04, 0x08, 0x10, 0x20,
      0x40, 0x80, 0x55, 0xAA, 0xFF, 0x00};
  bool passed = true;
  for (uint8_t mask : masks) {
    uint8_t actual = 0;
    if (!writeControl(mask) || !readBytes(g_mux, &actual, 1) || actual != mask) {
      Serial.printf("TCA TEST FAIL mask=0x%02X read=0x%02X tx_err=%u rx=%u\n",
                    mask, actual, g_tx_error, static_cast<unsigned>(g_rx_count));
      passed = false;
      break;
    }
  }
  const bool closed = writeControl(0);
  Serial.printf("TCA TEST %s addr=0x%02X hardware I2C; channels off=%u\n",
                passed && closed ? "PASS" : "FAIL", g_mux, closed);
  return passed && closed;
}

void discoverMux() {
  Serial.println("TCA SCAN begin 0x70..0x77");
  Serial.flush();
  uint8_t count = 0;
  for (uint8_t addr = 0x70; addr <= 0x77; ++addr) {
    Serial.printf("TCA PROBE 0x%02X ", addr);
    Serial.flush();
    const bool found = probe(addr);
    Serial.printf("tx_err=%u\n", g_tx_error);
    if (found) {
      g_mux = addr;
      ++count;
    }
  }
  if (count != 1) {
    Serial.printf("TCA missing/ambiguous: %u responding addresses; retry in 2s\n", count);
    g_mux = 0;
    return;
  }
  if (!testMux()) resetMux();
}

void channelLost(uint8_t ch, const char* stage) {
  g_imus[ch].ready = false;
  g_imus[ch].last_attempt_ms = millis();
  Serial.printf("CH%u %s tx_err=%u rx=%u; retry in 2s\n",
                ch, stage, g_tx_error, static_cast<unsigned>(g_rx_count));
}

void initImu(uint8_t ch) {
  auto& imu = g_imus[ch];
  imu.last_attempt_ms = millis();
  g_rx_count = 0;
  if (!selectChannel(ch)) {
    channelLost(ch, "TCA_SELECT_FAIL");
    return;
  }
  const bool at68 = probe(0x68);
  const bool at69 = probe(0x69);
  if (at68 == at69) {
    Serial.printf("CH%u %s (0x68=%u 0x69=%u)\n", ch,
                  at68 ? "TWO_IMUS: use one per channel" : "IMU missing",
                  at68, at69);
    return;
  }
  imu.addr = at68 ? 0x68 : 0x69;
  if (!readRegs(imu.addr, 0x75, &imu.who, 1)) {
    channelLost(ch, "WHO_READ_FAIL");
    return;
  }
  if (imu.who != 0x68 && imu.who != 0x70 && imu.who != 0x71) {
    Serial.printf("CH%u addr=0x%02X unsupported WHO_AM_I=0x%02X\n",
                  ch, imu.addr, imu.who);
    return;
  }
  if (!writeReg(imu.addr, 0x6B, 0x01)) {
    channelLost(ch, "WAKE_FAIL");
    return;
  }
  delay(10);
  const bool configured = writeReg(imu.addr, 0x6C, 0x00) &&
      writeReg(imu.addr, 0x19, 9) && writeReg(imu.addr, 0x1A, 3) &&
      writeReg(imu.addr, 0x1B, 0x08) && writeReg(imu.addr, 0x1C, 0x08);
  uint8_t config[4] = {};
  if (!configured || !readRegs(imu.addr, 0x19, config, sizeof(config)) ||
      config[0] != 9 || config[1] != 3 || config[2] != 0x08 || config[3] != 0x08) {
    channelLost(ch, "CONFIG_VERIFY_FAIL");
    return;
  }
  imu.ready = true;
  Serial.printf("CH%u READY addr=0x%02X WHO_AM_I=0x%02X config_verified=1 "
                "accel=4g gyro=500dps sensor_odr=100Hz\n", ch, imu.addr, imu.who);
}

int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

void sampleImu(uint8_t ch) {
  auto& imu = g_imus[ch];
  uint8_t raw[14];
  g_rx_count = 0;
  if (!selectChannel(ch) || !readRegs(imu.addr, 0x3B, raw, sizeof(raw))) {
    channelLost(ch, "SAMPLE_FAIL");
    return;
  }
  constexpr float accel_scale = 9.80665f / 8192.0f;
  constexpr float gyro_scale = 0.017453292519943295f / 65.5f;
  const float ax = be16(raw) * accel_scale;
  const float ay = be16(raw + 2) * accel_scale;
  const float az = be16(raw + 4) * accel_scale;
  const float temp = imu.who == 0x68 ? be16(raw + 6) / 340.0f + 36.53f
                                    : be16(raw + 6) / 333.87f + 21.0f;
  Serial.printf("IMU CH%u seq=%lu t_ms=%lu addr=0x%02X WHO=0x%02X "
                "ax=%.3f ay=%.3f az=%.3f a_norm=%.3f "
                "gx=%.4f gy=%.4f gz=%.4f tempC=%.2f\n",
                ch, static_cast<unsigned long>(++imu.seq),
                static_cast<unsigned long>(millis()), imu.addr, imu.who,
                ax, ay, az, std::sqrt(ax * ax + ay * ay + az * az),
                be16(raw + 8) * gyro_scale, be16(raw + 10) * gyro_scale,
                be16(raw + 12) * gyro_scale, temp);
}
}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nTCA + CH0..CH3 IMU test; hardware I2C only; no motor pins");
  resetMux();
  pinMode(kSda, INPUT);
  pinMode(kScl, INPUT);
  Serial.printf("idle digital: SDA(GPIO8)=%d SCL(GPIO9)=%d\n",
                digitalRead(kSda), digitalRead(kScl));
  // Do not take ADC ownership of SDA/SCL to measure an already-known voltage.
  // Mark each initialization/scan boundary rather than guessing where it hangs.
  Serial.println("I2C INIT begin: Wire.begin(8,9,100000)");
  Serial.flush();
  Wire.setTimeOut(kTimeoutMs);
  g_bus_ready = Wire.begin(kSda, kScl, kClockHz);
  Serial.printf("I2C INIT returned=%u\n", g_bus_ready);
  Serial.flush();
  if (!g_bus_ready) return;
  Serial.printf("I2C clock=%lu timeout_ms=%u\n",
                static_cast<unsigned long>(Wire.getClock()), Wire.getTimeOut());
  discoverMux();
  g_last_mux_probe_ms = millis();
  for (auto& imu : g_imus) imu.last_attempt_ms = millis() - kRetryMs;
  Serial.println("IMU units: accel=m/s^2 gyro=rad/s; live reads 5Hz; missing channels retried every 2s");
}

void loop() {
  if (!g_bus_ready) {
    delay(100);
    return;
  }
  const uint32_t now = millis();
  if (!g_mux) {
    if (static_cast<uint32_t>(now - g_last_mux_probe_ms) >= kRetryMs) {
      g_last_mux_probe_ms = now;
      resetMux();
      discoverMux();
    }
    delay(1);
    return;
  }
  if (static_cast<uint32_t>(now - g_last_sample_ms) < kSampleMs) {
    delay(1);
    return;
  }
  g_last_sample_ms = now;
  for (uint8_t ch = 0; ch < kCount; ++ch) {
    auto& imu = g_imus[ch];
    if (imu.ready) {
      sampleImu(ch);
    } else if (static_cast<uint32_t>(now - imu.last_attempt_ms) >= kRetryMs) {
      // After waking/changing ranges, let a full sample interval elapse.
      // Reading immediately can mix old-range accel with unstarted gyro data.
      initImu(ch);
    }
    // One selected branch at a time; never leave same-address IMUs paralleled.
    if (!writeControl(0)) {
      Serial.printf("TCA DISABLE_FAIL tx_err=%u; checking mux again in 2s\n", g_tx_error);
      resetMux();
      g_last_mux_probe_ms = millis();
      return;
    }
  }
  if (static_cast<uint32_t>(now - g_last_status_ms) >= 1000) {
    g_last_status_ms = now;
    Serial.printf("STATUS hardware_i2c=1 mux=0x%02X ready=%u,%u,%u,%u\n", g_mux,
                  g_imus[0].ready, g_imus[1].ready, g_imus[2].ready, g_imus[3].ready);
  }
}

#endif  // TCA9548A_TEST_BUILD
