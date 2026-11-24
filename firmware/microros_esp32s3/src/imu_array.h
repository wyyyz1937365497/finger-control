#pragma once
// Hardware I2C + TCA9548A CH0..CH3 acquisition, isolated from the micro-ROS loop.
// Adapted from the serial firmware's src/imu_array.{h,cpp}: the acquisition task
// pinned to core 0 does all I2C; the main loop only copies snapshots under a
// short spinlock and never touches the bus.
#include <Arduino.h>

#include <atomic>

#include "config.h"

// Why a channel has no usable data. Reported once per failed transaction.
enum class ImuErr : uint8_t {
  NONE = 0,        // last transaction succeeded
  NO_SAMPLE = 1,   // channel polled, but no sample stored yet
  BUS_TIMEOUT = 2, // I2C transaction failed (NACK, lost arbitration, timeout)
  WRONG_ID = 3,    // WHO_AM_I mismatch: wrong or unsupported device
  INIT = 4,        // configuration stage failed after a good WHO_AM_I
};

// Fixed-size, trivially copyable per-channel snapshot.
struct ImuSnapshot {
  uint32_t seq = 0;   // increments on every stored sample OR failed read
  int64_t t_us = 0;   // esp_timer_get_time() taken at read completion
  bool valid = false; // false: never trust or send the numbers below
  ImuErr error = ImuErr::NO_SAMPLE;
  float accel_mps2[3] = {0, 0, 0};  // SI: m/s^2, raw sensor axes
  float gyro_rad_s[3] = {0, 0, 0};  // SI: rad/s, raw sensor axes
  float temp_c = 0.0f;
};

class ImuArray {
 public:
  // Create and pin the acquisition task to core 0. Returns false only when the
  // task could not be created.
  bool startTask();

  // Copy one channel snapshot under a short critical section.
  bool snapshot(uint8_t channel, ImuSnapshot& out) const;

  bool started() const { return started_.load(std::memory_order_acquire); }
  bool channelReady(uint8_t channel) const;
  ImuErr initError(uint8_t channel) const;

 private:
  static void taskEntry(void* arg);
  void taskRun();
  void initBusAndSensors();
  void initChannel(uint8_t channel);
  void pollChannel(uint8_t channel);
  void store(uint8_t channel, const ImuSnapshot& s);

  mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
  ImuSnapshot snap_[cfg::IMU_COUNT]{};

  bool ready_[cfg::IMU_COUNT] = {};
  ImuErr init_err_[cfg::IMU_COUNT] = {};
  uint32_t next_seq_[cfg::IMU_COUNT] = {};
  uint8_t addresses_[cfg::IMU_COUNT] = {};
  uint8_t who_[cfg::IMU_COUNT] = {};
  std::atomic<bool> started_{false};
};

extern ImuArray g_imu;
