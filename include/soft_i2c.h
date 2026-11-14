#pragma once
#include <Arduino.h>

// One MPU on each independent open-drain bus; AD0 is grounded.
class SoftI2c {
 public:
  SoftI2c(uint8_t sda, uint8_t scl) : sda_(sda), scl_(scl) {}

  void begin() {
    digitalWrite(sda_, HIGH);
    digitalWrite(scl_, HIGH);
    pinMode(sda_, OUTPUT_OPEN_DRAIN);
    pinMode(scl_, OUTPUT_OPEN_DRAIN);
  }
  uint8_t sda() const { return sda_; }
  uint8_t scl() const { return scl_; }
  const char* error() const { return error_; }

  bool writeReg(uint8_t reg, uint8_t value) {
    error_ = "OK";
    const bool ok = start() && writeByte(kMpuAddr << 1) &&
                    writeByte(reg) && writeByte(value);
    return finish(ok);
  }
  bool readRegs(uint8_t reg, uint8_t* data, size_t count) {
    error_ = "OK";
    bool ok = start() && writeByte(kMpuAddr << 1) && writeByte(reg) &&
              start() && writeByte((kMpuAddr << 1) | 1);
    for (size_t i = 0; ok && i < count; ++i) ok = readByte(data[i], i + 1 < count);
    return finish(ok);
  }

 private:
  static constexpr uint8_t kMpuAddr = 0x68;
  static constexpr uint32_t kHalfPeriodUs = 5;
  static constexpr uint32_t kClockTimeoutUs = 1000;
  bool clockHigh() {
    digitalWrite(scl_, HIGH);
    const uint32_t began = micros();
    while (digitalRead(scl_) == LOW) {
      if (static_cast<uint32_t>(micros() - began) >= kClockTimeoutUs) {
        error_ = "SCL_TIMEOUT";
        return false;
      }
    }
    delayMicroseconds(kHalfPeriodUs);
    return true;
  }
  void clockLow() {
    digitalWrite(scl_, LOW);
    delayMicroseconds(kHalfPeriodUs);
  }
  bool start() {
    digitalWrite(sda_, HIGH);
    delayMicroseconds(kHalfPeriodUs);
    if (!clockHigh()) return false;
    if (digitalRead(sda_) == LOW) {
      error_ = "SDA_LOW";
      return false;
    }
    digitalWrite(sda_, LOW);
    delayMicroseconds(kHalfPeriodUs);
    clockLow();
    return true;
  }
  bool finish(bool ok) {
    clockLow();
    digitalWrite(sda_, LOW);
    delayMicroseconds(kHalfPeriodUs);
    const bool stopped = clockHigh();
    digitalWrite(sda_, HIGH);
    delayMicroseconds(kHalfPeriodUs);
    return ok && stopped;
  }
  bool writeByte(uint8_t value) {
    for (uint8_t mask = 0x80; mask; mask >>= 1) {
      digitalWrite(sda_, (value & mask) ? HIGH : LOW);
      delayMicroseconds(kHalfPeriodUs);
      if (!clockHigh()) return false;
      clockLow();
    }
    digitalWrite(sda_, HIGH);
    delayMicroseconds(kHalfPeriodUs);
    if (!clockHigh()) return false;
    const bool ack = digitalRead(sda_) == LOW;
    clockLow();
    if (!ack) error_ = "NACK";
    return ack;
  }
  bool readByte(uint8_t& value, bool ack) {
    value = 0;
    digitalWrite(sda_, HIGH);
    delayMicroseconds(kHalfPeriodUs);
    for (uint8_t bit = 0; bit < 8; ++bit) {
      if (!clockHigh()) return false;
      value = static_cast<uint8_t>((value << 1) | digitalRead(sda_));
      clockLow();
    }
    digitalWrite(sda_, ack ? LOW : HIGH);
    delayMicroseconds(kHalfPeriodUs);
    if (!clockHigh()) return false;
    clockLow();
    digitalWrite(sda_, HIGH);
    return true;
  }
  uint8_t sda_;
  uint8_t scl_;
  const char* error_ = "OK";
};
