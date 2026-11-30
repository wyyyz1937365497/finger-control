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

// A configured sensor that fails this many sweeps in a row is re-initialized
// from scratch instead of being polled forever. Five sweeps = 50 ms, long
// enough not to mistake a single cable glitch for a dead sensor.
constexpr uint8_t SAMPLE_FAILURES_BEFORE_REINIT = 5;
// One recovery attempt per failed channel at least this often, staggered by
// channel so four missing sensors do not retry in the same sweep.
constexpr uint32_t RETRY_BASE_MS = 1000;
constexpr uint32_t RETRY_STAGGER_MS = 250;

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

uint32_t retryDelayMs(uint8_t channel) {
  return RETRY_BASE_MS + RETRY_STAGGER_MS * channel;
}

uint32_t nowMs() { return static_cast<uint32_t>(millis()); }

// Wrap-safe "now has reached deadline" for the 32-bit millis() clock.
bool due(uint32_t now_ms, uint32_t deadline_ms) {
  return static_cast<int32_t>(now_ms - deadline_ms) >= 0;
}
}  // namespace

ImuArray::ImuArray() {
  for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
    diag_state_[ch] = ImuDiagState::kNoSample;
  }
}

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

ImuDiagnostic ImuArray::diagnostic(uint8_t channel) const {
  ImuDiagnostic out;
  if (channel >= cfg::IMU_COUNT) return out;
  portENTER_CRITICAL(&lock_);
  out.state = static_cast<uint8_t>(diag_state_[channel]);
  out.address = diag_address_[channel];
  out.who = diag_who_[channel];
  out.sequence = snap_[channel].seq;
  portEXIT_CRITICAL(&lock_);
  return out;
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
    bool sweep_ok = true;
    for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
      if (!ready_[ch]) continue;
      if (!pollChannel(ch)) sweep_ok = false;
    }
    // Recovery shares the four-sensor bus. Attempt at most one channel per
    // sweep, and only when this sweep had no ready-channel failure: a sick bus
    // must not also carry reconfiguration traffic.
    if (sweep_ok) retryFailedChannel(nowMs());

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
  for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
    addresses_[ch] = 0;
    who_[ch] = 0;
    sample_fail_[ch] = 0;
    next_retry_ms_[ch] = 0;
    setChannelState(ch, false, ImuDiagState::kNoSample, 0, 0);
  }

  resetMux();
  (void)Wire.setTimeOut(cfg::IMU_I2C_TIMEOUT_MS);
  bus_ready_ = Wire.begin(cfg::IMU_SDA_PIN, cfg::IMU_SCL_PIN, cfg::IMU_I2C_HZ);
  if (bus_ready_) {
    for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
      initChannel(ch);
      // Leave the bus on no channel between sensors; recovery does the same.
      if (!writeMux(0)) {
        setChannelState(ch, false, ImuDiagState::kMuxFailure, addresses_[ch],
                        who_[ch]);
        resetMux();
      }
    }
    // Allow the final sensor's gyro and range-scaled output to settle.
    vTaskDelay(pdMS_TO_TICKS(50));
  }
  // Bus bring-up has no dedicated ImuDiagState: if Wire.begin() failed, no
  // transaction ran and the channels correctly report "no sample". Its failure
  // is a configuration error, so it is not retried here.

  if (bus_ready_) {
    const uint32_t now_ms = nowMs();
    for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
      if (!ready_[ch]) next_retry_ms_[ch] = now_ms + retryDelayMs(ch);
    }
  }

  // Publishes ready_ and the diagnostic stage. Snapshot and diagnostic copies
  // still take lock_ for coherent per-channel views.
  started_.store(true, std::memory_order_release);
}

// Configure one sensor. Every exit publishes the exact stage reached; only the
// final success leaves the channel ready (with state kNoSample until the first
// poll). Retried by retryFailedChannel() after a missed startup init or five
// consecutive failed sample sweeps.
bool ImuArray::initChannel(uint8_t ch) {
  addresses_[ch] = 0;
  who_[ch] = 0;
  sample_fail_[ch] = 0;
  if (!selectMux(ch)) {
    setChannelState(ch, false, ImuDiagState::kMuxFailure,
                    0, 0);
    return false;
  }

  const bool at68 = probe(0x68);
  const bool at69 = probe(0x69);
  if (!at68 && !at69) {
    setChannelState(ch, false, ImuDiagState::kNoAck, 0, 0);
    return false;
  }
  if (at68 && at69) {
    setChannelState(ch, false, ImuDiagState::kBothAck, 0, 0);
    return false;
  }

  addresses_[ch] = at68 ? 0x68 : 0x69;
  const uint8_t addr = addresses_[ch];
  uint8_t who = 0;
  if (!readRegs(addr, MPU_REG_WHO_AM_I, &who, 1)) {
    setChannelState(ch, false, ImuDiagState::kWhoReadFailed, addr, 0);
    return false;
  }
  who_[ch] = who;
  if (who != 0x68 && who != 0x70 && who != 0x71) {
    setChannelState(ch, false, ImuDiagState::kWhoUnsupported, addr, who);
    return false;
  }

  if (!writeReg(addr, 0x6B, 0x01)) {  // PWR_MGMT_1: clock from gyro X
    setChannelState(ch, false, ImuDiagState::kConfigFailed, addr, who);
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(10));
  if (!(writeReg(addr, 0x6C, 0x00) &&  // PWR_MGMT_2: no standby
        writeReg(addr, 0x19, 9) &&     // SMPLRT_DIV: 1 kHz / 10 = 100 Hz
        writeReg(addr, 0x1A, 0x03) &&  // CONFIG: DLPF 44 Hz
        writeReg(addr, 0x1B, 0x08) &&  // GYRO_CONFIG: +/-500 dps
        writeReg(addr, 0x1C, 0x08))) { // ACCEL_CONFIG: +/-4 g
    setChannelState(ch, false, ImuDiagState::kConfigFailed, addr, who);
    return false;
  }
  uint8_t config[4] = {};
  if (!readRegs(addr, 0x19, config, sizeof(config)) ||
      config[0] != 9 || config[1] != 3 || config[2] != 0x08 ||
      config[3] != 0x08) {
    setChannelState(ch, false, ImuDiagState::kConfigFailed, addr, who);
    return false;
  }

  setChannelState(ch, true, ImuDiagState::kNoSample, addr, who);
  return true;
}

void ImuArray::retryFailedChannel(uint32_t now_ms) {
  if (!bus_ready_) return;
  int best = -1;
  for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
    if (ready_[ch]) continue;
    if (best < 0 ||
        static_cast<int32_t>(next_retry_ms_[ch] - next_retry_ms_[best]) < 0) {
      best = ch;
    }
  }
  if (best < 0 || !due(now_ms, next_retry_ms_[best])) return;

  const uint8_t ch = static_cast<uint8_t>(best);
  const bool configured = initChannel(ch);
  // initChannel leaves the mux on `ch`; close it before returning, exactly as
  // a normal sweep does. A failed stage returns immediately, so one attempt
  // costs only the successful transactions plus at most one Wire timeout per
  // stage; it can never loop or hold the bus indefinitely.
  const bool isolated = writeMux(0);
  if (!isolated) resetMux();
  if (configured && !isolated) {
    setChannelState(ch, false, ImuDiagState::kMuxFailure,
                    addresses_[ch], who_[ch]);
  }
  if (!configured || !isolated) {
    next_retry_ms_[ch] = nowMs() + retryDelayMs(ch);
  }
}

bool ImuArray::pollChannel(uint8_t ch) {
  ImuSnapshot s;
  s.seq = next_seq_[ch] + 1;
  const uint8_t addr = addresses_[ch];
  const uint8_t who = who_[ch];
  uint8_t raw[MPU_BURST_BYTES];
  const bool selected = selectMux(ch);
  const bool read_ok =
      selected && readRegs(addr, MPU_REG_ACCEL_XOUT_H, raw, MPU_BURST_BYTES);
  if (read_ok) s.t_us = esp_timer_get_time();
  const bool closed = writeMux(0);
  if (!closed) resetMux();  // physically isolate a branch holding SDA low

  ImuDiagState state = ImuDiagState::kOk;
  if (!selected) {
    state = ImuDiagState::kMuxFailure;
  } else if (!read_ok) {
    state = ImuDiagState::kSampleReadFailed;
  } else if (!closed) {
    state = ImuDiagState::kMuxFailure;
  }

  if (state != ImuDiagState::kOk) {
    s.valid = false;
    // No sensor transaction ran if the mux select itself failed.
    const uint8_t diag_addr = selected ? addr : 0;
    // One lock covers the snapshot and the diagnostic that describes it.
    store(ch, s, state, diag_addr, who);
    if (++sample_fail_[ch] >= SAMPLE_FAILURES_BEFORE_REINIT) {
      sample_fail_[ch] = 0;
      setChannelState(ch, false, state, diag_addr, who);
      next_retry_ms_[ch] = nowMs() + retryDelayMs(ch);
    }
    return false;
  }

  imu_codec::decode(raw, who, s.accel_mps2, s.gyro_rad_s, s.temp_c);
  s.valid = true;
  sample_fail_[ch] = 0;
  store(ch, s, ImuDiagState::kOk, addr, who);
  return true;
}

void ImuArray::setChannelState(uint8_t ch, bool ready, ImuDiagState state,
                               uint8_t address, uint8_t who) {
  portENTER_CRITICAL(&lock_);
  ready_[ch] = ready;
  diag_state_[ch] = state;
  diag_address_[ch] = address;
  diag_who_[ch] = who;
  portEXIT_CRITICAL(&lock_);
}

void ImuArray::store(uint8_t ch, const ImuSnapshot& s, ImuDiagState state,
                     uint8_t address, uint8_t who) {
  portENTER_CRITICAL(&lock_);
  next_seq_[ch] = s.seq;
  snap_[ch] = s;
  diag_state_[ch] = state;
  diag_address_[ch] = address;
  diag_who_[ch] = who;
  portEXIT_CRITICAL(&lock_);
}
