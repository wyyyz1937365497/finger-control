#pragma once
// Non-blocking motion state machine: DISARMED/ARMED latch plus at most one
// timed, single-motor action. Pure C++; clock and output backend injected.
#include <cstdint>

#include "config.h"
#include "driver_iface.h"
#include "protocol.h"

enum class StartResult : uint8_t { STARTED, ERR_DISARMED, ERR_BUSY, ERR_RANGE };

class MotionCore {
 public:
  void begin(IDriver& drv, IClock& clk) {
    drv_ = &drv;
    clk_ = &clk;
  }

  // Latch only: never touches the driver.
  bool arm() {
    armed_ = true;
    return true;
  }

  // Stop everything and drop the latch. Idempotent; the driver is only
  // commanded to idle if something was actually running.
  void stopAll() {
    if (active_) drv_->idle();
    active_ = false;
    motor_ = 0;
    armed_ = false;
  }

  // Reject, never queue: BUSY leaves the running action untouched.
  StartResult start(uint8_t motor, Direction dir, uint32_t duration_ms) {
    if (!armed_) return StartResult::ERR_DISARMED;
    if (active_) return StartResult::ERR_BUSY;
    if (motor < 1 || motor > cfg::NUM_MOTORS || duration_ms < 1 ||
        duration_ms > cfg::MAX_ACTION_MS) {
      return StartResult::ERR_RANGE;
    }
    drv_->drive(motor, dir);
    motor_ = motor;
    dir_ = dir;
    duration_ = duration_ms;
    start_ms_ = clk_->millis();
    active_ = true;
    return StartResult::STARTED;
  }

  // Call every loop iteration. Stops the active motor once its time is up
  // and stays ARMED. Unsigned subtraction keeps this correct across
  // millis() rollover (durations are far below 2^31 ms).
  void tick() {
    if (!active_) return;
    if (elapsed_ms() >= duration_) {
      drv_->idle();
      active_ = false;
      motor_ = 0;
    }
  }

  bool armed() const { return armed_; }
  bool active() const { return active_; }
  uint8_t active_motor() const { return motor_; }
  Direction active_dir() const { return dir_; }

  // Remaining run time of the active motor; 0 when idle or already elapsed.
  uint32_t remaining_ms() const {
    if (!active_) return 0;
    const uint32_t elapsed = elapsed_ms();
    return elapsed >= duration_ ? 0 : duration_ - elapsed;
  }

 private:
  uint32_t elapsed_ms() const { return clk_->millis() - start_ms_; }

  IDriver* drv_ = nullptr;
  IClock* clk_ = nullptr;
  bool armed_ = false;
  bool active_ = false;
  uint8_t motor_ = 0;
  Direction dir_ = Direction::FWD;
  uint32_t duration_ = 0;
  uint32_t start_ms_ = 0;
};
