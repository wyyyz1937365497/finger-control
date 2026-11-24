#include "imu_array.h"

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <Wire.h>

#include "imu_codec.h"

namespace {
constexpr uint8_t MPU_REG_ACCEL_XOUT_H = 0x3B;  // 14-byte burst: accel, temp, gyro
constexpr uint8_t MPU_REG_WHO_AM_I = 0x75;
constexpr size_t MPU_BURST_BYTES = 14;

bool probe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission(true) == 0;
}

bool writeMux(uint8_t mask) {
  Wire.beginTransmission(cfg::IMU_MUX_ADDR);
  Wire.write(mask);
  return Wire.endTransmission(true) == 0;
}

bool selectMux(uint8_t channel) {
  const uint8_t mask = static_cast<uint8_t>(1u << channel);
  if (!writeMux(mask)) return false;
  // TCA has no register pointer; reading its control byte must not write 0.
  if (Wire.requestFrom(cfg::IMU_MUX_ADDR, static_cast<uint8_t>(1)) != 1) return false;
  return Wire.read() == mask;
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
  // Complete the pending repeated START and release Wire's transaction lock.
  if (Wire.requestFrom(static_cast<uint16_t>(addr), size, true) != size) return false;
  for (size_t i = 0; i < size; ++i) data[i] = static_cast<uint8_t>(Wire.read());
  return true;
}

void resetMux() {
  digitalWrite(cfg::IMU_RESET_PIN, LOW);
  pinMode(cfg::IMU_RESET_PIN, OUTPUT_OPEN_DRAIN);
  delayMicroseconds(10);
  digitalWrite(cfg::IMU_RESET_PIN, HIGH);
  pinMode(cfg::IMU_RESET_PIN, INPUT_PULLUP);
  vTaskDelay(pdMS_TO_TICKS(1));
}

constexpr uint32_t IMU_TASK_STACK_BYTES = 4096;
// Above Arduino loopTask (priority 1): the task blocks in vTaskDelayUntil()
// every sweep, so a higher priority still lets core 0 idle normally.
constexpr UBaseType_t IMU_TASK_PRIORITY = 2;
}  // namespace

ImuArray g_imu;

bool ImuArray::startTask() {
  if (started_.load(std::memory_order_acquire)) return true;
  TaskHandle_t handle = nullptr;
  const BaseType_t ok =
      xTaskCreatePinnedToCore(taskEntry, "imu4acq", IMU_TASK_STACK_BYTES, this,
                              IMU_TASK_PRIORITY, &handle, 0 /* core 0 */);
  return ok == pdPASS;
}

bool ImuArray::snapshot(uint8_t channel, ImuSnapshot& out) const {
  if (channel >= cfg::IMU_COUNT) return false;
  portENTER_CRITICAL(&lock_);
  out = snap_[channel];
  portEXIT_CRITICAL(&lock_);
  return true;
}

bool ImuArray::channelReady(uint8_t channel) const {
  if (channel >= cfg::IMU_COUNT) return false;
  return ready_[channel];
}

ImuErr ImuArray::initError(uint8_t channel) const {
  if (channel >= cfg::IMU_COUNT) return ImuErr::NO_SAMPLE;
  return init_err_[channel];
}

void ImuArray::taskEntry(void* arg) {
  static_cast<ImuArray*>(arg)->taskRun();
  // Unreachable; keeps vTaskDelete requirements explicit.
  vTaskDelete(nullptr);
}

void ImuArray::taskRun() {
  initBusAndSensors();
  const TickType_t period = pdMS_TO_TICKS(cfg::IMU_SWEEP_PERIOD_MS);
  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
      if (ready_[ch]) pollChannel(ch);
    }
    // A fault can consume the I2C timeout. Do not spin trying to catch up
    // missed sweeps; yield even when the bus takes longer than one period.
    const TickType_t now = xTaskGetTickCount();
    if (static_cast<TickType_t>(now - last_wake) >= period) {
      last_wake = now;
      vTaskDelay(pdMS_TO_TICKS(1));
    } else {
      vTaskDelayUntil(&last_wake, period);
    }
  }
}

void ImuArray::initBusAndSensors() {
  for (auto& error : init_err_) error = ImuErr::BUS_TIMEOUT;
  resetMux();
  Wire.setTimeOut(cfg::IMU_I2C_TIMEOUT_MS);
  if (Wire.begin(cfg::IMU_SDA_PIN, cfg::IMU_SCL_PIN, cfg::IMU_I2C_HZ)) {
    for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
      initChannel(ch);
      if (!writeMux(0)) {
        ready_[ch] = false;
        init_err_[ch] = ImuErr::BUS_TIMEOUT;
        resetMux();
      }
    }
    // Allow the final sensor's gyro and range-scaled output to settle.
    vTaskDelay(pdMS_TO_TICKS(50));
  }

  // Publishes ready_/init_err_: written-before-release, read-after-acquire.
  started_.store(true, std::memory_order_release);
}

// One-shot init: never retried, never blocks the control loop. A channel that
// fails here stays failed, so a missing or miswired device cannot stall every
// sweep with timeouts.
void ImuArray::initChannel(uint8_t ch) {
  ready_[ch] = false;
  init_err_[ch] = ImuErr::BUS_TIMEOUT;
  if (!selectMux(ch)) return;
  const bool at68 = probe(0x68);
  const bool at69 = probe(0x69);
  if (!at68 && !at69) return;
  if (at68 && at69) {
    init_err_[ch] = ImuErr::INIT;  // one sensor per mux channel
    return;
  }
  addresses_[ch] = at68 ? 0x68 : 0x69;
  const uint8_t addr = addresses_[ch];
  uint8_t who = 0;
  if (!readRegs(addr, MPU_REG_WHO_AM_I, &who, 1)) return;
  if (who != 0x68 && who != 0x70 && who != 0x71) {
    init_err_[ch] = ImuErr::WRONG_ID;
    return;
  }
  who_[ch] = who;
  init_err_[ch] = ImuErr::INIT;
  if (!writeReg(addr, 0x6B, 0x01)) return;  // PWR_MGMT_1: clock from gyro X
  vTaskDelay(pdMS_TO_TICKS(10));
  if (!(writeReg(addr, 0x6C, 0x00) &&  // PWR_MGMT_2: no standby
        writeReg(addr, 0x19, 9) &&     // SMPLRT_DIV: 1 kHz / 10 = 100 Hz
        writeReg(addr, 0x1A, 0x03) &&  // CONFIG: DLPF 44 Hz
        writeReg(addr, 0x1B, 0x08) &&  // GYRO_CONFIG: +/-500 dps
        writeReg(addr, 0x1C, 0x08))) { // ACCEL_CONFIG: +/-4 g
    return;
  }
  uint8_t config[4] = {};
  if (!readRegs(addr, 0x19, config, sizeof(config)) ||
      config[0] != 9 || config[1] != 3 || config[2] != 0x08 || config[3] != 0x08) {
    return;
  }
  ready_[ch] = true;
  init_err_[ch] = ImuErr::NONE;
}

void ImuArray::pollChannel(uint8_t ch) {
  ImuSnapshot s;
  s.seq = next_seq_[ch] + 1;
  uint8_t raw[MPU_BURST_BYTES];
  const bool read_ok = selectMux(ch) &&
      readRegs(addresses_[ch], MPU_REG_ACCEL_XOUT_H, raw, MPU_BURST_BYTES);
  if (read_ok) s.t_us = esp_timer_get_time();
  const bool closed = writeMux(0);
  if (!closed) resetMux();  // physically isolate a branch holding SDA low
  if (!read_ok || !closed) {
    s.valid = false;
    s.error = ImuErr::BUS_TIMEOUT;
    store(ch, s);
    return;
  }

  imu_codec::decode(raw, who_[ch], s.accel_mps2, s.gyro_rad_s, s.temp_c);
  s.valid = true;
  s.error = ImuErr::NONE;
  store(ch, s);
}

void ImuArray::store(uint8_t ch, const ImuSnapshot& s) {
  next_seq_[ch] = s.seq;
  portENTER_CRITICAL(&lock_);
  snap_[ch] = s;
  portEXIT_CRITICAL(&lock_);
}
