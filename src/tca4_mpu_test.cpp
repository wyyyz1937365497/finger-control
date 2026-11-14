// TCA9548A + four MPU6050 bring-up test.
// SDA = GPIO8, SCL = GPIO9, 100 kHz; TCA9548A at 0x70; MPU6050 at 0x68.
//
// This file is guarded so full-firmware environments compile an empty
// translation unit. Only [env:tca4_mpu_test] defines TCA4_MPU_TEST_BUILD and
// selects this file with build_src_filter. It does not initialize motors.
//
// Output:
//   - startup scan of TCA channels 0..7 (WHO_AM_I at 0x68)
//   - per-channel init result for CH0..CH3
//   - 5 Hz accel/gyro/temp lines for every ready channel
//   - missing channels are retried every 2 s

#ifdef TCA4_MPU_TEST_BUILD

#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr uint8_t kSdaPin = 8;
constexpr uint8_t kSclPin = 9;
constexpr uint8_t kResetPin = 10;  // TCA9548A RESET, active low
constexpr uint32_t kI2cHz = 100000;
constexpr uint8_t kMuxAddrDefault = 0x70;
constexpr uint8_t kMuxAddrMax = 0x77;
constexpr uint8_t kMpuAddr = 0x68;
constexpr uint8_t kChannelCount = 4;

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

constexpr float kAccelMps2PerLsb = 9.80665f / 8192.0f;
constexpr float kGyroRadSPerLsb = 0.017453292519943295f / 65.5f;
constexpr float kTempCPerLsb = 1.0f / 340.0f;
constexpr float kTempOffsetC = 36.53f;

bool g_ready[kChannelCount] = {};
uint8_t g_who[kChannelCount] = {};
uint8_t g_mux_addr = kMuxAddrDefault;

bool selectMux(uint8_t ch) {
  Wire.beginTransmission(g_mux_addr);
  Wire.write(static_cast<uint8_t>(1u << ch));
  return Wire.endTransmission() == 0;
}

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

bool initChannel(uint8_t ch) {
  g_ready[ch] = false;
  g_who[ch] = 0;

  if (!selectMux(ch)) {
    Serial.printf("CH%u: TCA write NACK\n", static_cast<unsigned>(ch));
    return false;
  }

  uint8_t who = 0;
  if (!readRegs(kRegWhoAmI, &who, 1)) {
    Serial.printf("CH%u: MPU not responding\n", static_cast<unsigned>(ch));
    return false;
  }
  g_who[ch] = who;
  if (who != 0x68 && who != 0x70 && who != 0x71) {
    Serial.printf("CH%u: unexpected WHO_AM_I=0x%02X\n",
                  static_cast<unsigned>(ch), static_cast<unsigned>(who));
    return false;
  }

  if (!writeReg(kRegPwrMgmt1, 0x00)) return false;
  delay(10);
  if (!writeReg(kRegSmplrtDiv, kSampleDiv100Hz)) return false;
  if (!writeReg(kRegConfig, kDlpf44Hz)) return false;
  if (!writeReg(kRegGyroConfig, kGyroConfig500Dps)) return false;
  if (!writeReg(kRegAccelConfig, kAccelConfig4G)) return false;

  g_ready[ch] = true;
  Serial.printf("CH%u: ready WHO_AM_I=0x%02X\n", static_cast<unsigned>(ch),
                static_cast<unsigned>(who));
  return true;
}

void busClear() {
  // Standard I2C recovery: release SDA, clock SCL nine times, then STOP.
  // Open-drain outputs avoid fighting a slave that is still holding a line low.
  pinMode(kSdaPin, OUTPUT_OPEN_DRAIN);
  pinMode(kSclPin, OUTPUT_OPEN_DRAIN);
  digitalWrite(kSdaPin, HIGH);
  digitalWrite(kSclPin, HIGH);
  delayMicroseconds(5);
  for (int i = 0; i < 9; ++i) {
    digitalWrite(kSclPin, LOW);
    delayMicroseconds(5);
    digitalWrite(kSclPin, HIGH);
    delayMicroseconds(5);
  }
  digitalWrite(kSdaPin, LOW);
  delayMicroseconds(5);
  digitalWrite(kSclPin, HIGH);
  delayMicroseconds(5);
  digitalWrite(kSdaPin, HIGH);
  delayMicroseconds(5);
  pinMode(kSdaPin, INPUT_PULLUP);
  pinMode(kSclPin, INPUT_PULLUP);
  Serial.println("I2C bus clear attempted");
}

void checkIdleLevels() {
  pinMode(kSdaPin, INPUT_PULLUP);
  pinMode(kSclPin, INPUT_PULLUP);
  delay(2);
  Serial.printf("idle levels: SDA=GPIO%u=%d SCL=GPIO%u=%d (expect 1,1)\n",
                static_cast<unsigned>(kSdaPin), digitalRead(kSdaPin),
                static_cast<unsigned>(kSclPin), digitalRead(kSclPin));
}

bool checkTca() {
  // A0..A2 may be floating, so probe all eight TCA addresses.
  for (uint8_t addr = kMuxAddrDefault; addr <= kMuxAddrMax; ++addr) {
    Wire.beginTransmission(addr);
    Wire.write(static_cast<uint8_t>(1u << 0));
    const uint8_t err = Wire.endTransmission();
    if (err == 0) {
      g_mux_addr = addr;
      Serial.printf("TCA 0x%02X: ACK\n", static_cast<unsigned>(addr));
      return true;
    }
  }
  Serial.printf("TCA 0x%02X..0x%02X: no ACK\n",
                static_cast<unsigned>(kMuxAddrDefault),
                static_cast<unsigned>(kMuxAddrMax));
  return false;
}

void scanAllChannels() {
  Serial.println("TCA scan (MPU at 0x68):");
  for (uint8_t ch = 0; ch < 8; ++ch) {
    if (!selectMux(ch)) {
      Serial.printf("  CH%u: TCA write NACK\n", static_cast<unsigned>(ch));
      return;
    }
    uint8_t who = 0;
    if (readRegs(kRegWhoAmI, &who, 1)) {
      Serial.printf("  CH%u: WHO_AM_I=0x%02X\n", static_cast<unsigned>(ch),
                    static_cast<unsigned>(who));
    } else {
      Serial.printf("  CH%u: no response\n", static_cast<unsigned>(ch));
    }
  }
}

void readAndPrint(uint8_t ch) {
  if (!selectMux(ch)) {
    Serial.printf("CH%u: TCA write NACK\n", static_cast<unsigned>(ch));
    g_ready[ch] = false;
    return;
  }

  uint8_t raw[14];
  if (!readRegs(kRegAccelXoutH, raw, sizeof raw)) {
    Serial.printf("CH%u: read failed\n", static_cast<unsigned>(ch));
    g_ready[ch] = false;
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
      "CH%u a[%6.2f %6.2f %6.2f] m/s2  g[%7.3f %7.3f %7.3f] rad/s  "
      "t=%5.2f C\n",
      static_cast<unsigned>(ch), ax * kAccelMps2PerLsb, ay * kAccelMps2PerLsb,
      az * kAccelMps2PerLsb, gx * kGyroRadSPerLsb, gy * kGyroRadSPerLsb,
      gz * kGyroRadSPerLsb, temp * kTempCPerLsb + kTempOffsetC);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);

  // TCA9548A RESET is active low. Pulse it low, then release the GPIO to
  // input so the module's 10k pull-up holds RST high. Driving it high is
  // also valid, but releasing lets us read the actual RST level.
  pinMode(kResetPin, OUTPUT);
  digitalWrite(kResetPin, LOW);
  delay(10);
  pinMode(kResetPin, INPUT);
  delay(10);
  Serial.printf("TCA RST=GPIO%u released (read=%d, expect 1)\n",
                static_cast<unsigned>(kResetPin), digitalRead(kResetPin));

  busClear();
  checkIdleLevels();
  Wire.begin(kSdaPin, kSclPin, kI2cHz);
  Wire.setTimeOut(50);
  Serial.printf("TCA4 MPU test: SDA=GPIO%u SCL=GPIO%u mux=0x%02X..0x%02X "
                "mpu=0x%02X\n",
                static_cast<unsigned>(kSdaPin),
                static_cast<unsigned>(kSclPin),
                static_cast<unsigned>(kMuxAddrDefault),
                static_cast<unsigned>(kMuxAddrMax),
                static_cast<unsigned>(kMpuAddr));

  bool tca_ok = checkTca();
  if (!tca_ok) {
    Serial.println("retry with SDA/SCL swapped (SDA=GPIO9, SCL=GPIO8)...");
    Wire.end();
    Wire.begin(kSclPin, kSdaPin, kI2cHz);
    Wire.setTimeOut(50);
    tca_ok = checkTca();
    if (tca_ok) {
      Serial.println("TCA ACK only with swapped pins; fix SDA/SCL wiring");
    }
  }
  if (!tca_ok) {
    Serial.println("TCA missing; check 3V3, GND, SDA/SCL, pull-ups, A0..A2");
  }
  scanAllChannels();
  for (uint8_t ch = 0; ch < kChannelCount; ++ch) initChannel(ch);
}

void loop() {
  bool any_ready = false;
  for (uint8_t ch = 0; ch < kChannelCount; ++ch) {
    if (g_ready[ch]) {
      any_ready = true;
      readAndPrint(ch);
    }
  }

  if (!any_ready) {
    Serial.println("no ready MPU channels; rescanning in 2 s");
    delay(2000);
    checkTca();
    scanAllChannels();
    for (uint8_t ch = 0; ch < kChannelCount; ++ch) initChannel(ch);
    return;
  }

  // Retry missing channels at 2 s cadence without blocking ready channels.
  static uint32_t last_retry_ms = 0;
  if (millis() - last_retry_ms >= 2000) {
    last_retry_ms = millis();
    for (uint8_t ch = 0; ch < kChannelCount; ++ch) {
      if (!g_ready[ch]) initChannel(ch);
    }
  }

  delay(200);
}

#endif  // TCA4_MPU_TEST_BUILD
