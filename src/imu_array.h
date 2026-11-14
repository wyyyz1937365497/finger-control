#pragma once
// Hardware I2C + TCA CH0..CH3, isolated from the motor timing loop.
// Arduino/FreeRTOS layer: the native tests never include this file.
#include <Arduino.h>

#include <atomic>

#include "config.h"
#include "imu_codec.h"

// Ownership model:
// - The acquisition task (pinned to core 0, created by startTask) does ALL
//   I2C: bus initialization, sensor configuration, and every read. It never
//   blocks the motor loop; initialization failures remain queryable.
// - The main loop (core 1) only copies fixed-size snapshots under a short
//   spinlock and reads esp_timer_get_time(). It never performs I2C and never
//   waits for the bus, so the 10 ms pulse-stop path keeps its deadline.
class ImuArray {
 public:
  // Create and pin the acquisition task to core 0. Returns false only when
  // the task could not be created; setup() never blocks on I2C either way.
  bool startTask();

  // Copy one channel snapshot under a short critical section. Always fills
  // out for a valid channel: a channel that has not been polled yet yields
  // zeroed defaults (seq 0 -> classified NO_DATA).
  bool snapshot(uint8_t channel, ImuSnapshot& out) const;

  // Inputs for imu_codec::classify(). channelReady/initError are written
  // once before started_ flips true (release/acquire pair), so the main
  // loop reads them without a lock once started() returned true.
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
