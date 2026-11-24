#include "joint_servo.h"

#include <cmath>

namespace {

float clamp_to(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

}  // namespace

bool JointServo::within_limits(float value, uint8_t joint) const {
  return std::isfinite(value) && value >= cfg::JOINT_MIN_RAD[joint] - 1e-6f &&
         value <= cfg::JOINT_MAX_RAD[joint] + 1e-6f;
}

void JointServo::release_all() {
  for (auto& c : cmd_) {
    c.on = false;
    c.dir = 1;
  }
  for (auto& r : run_ms_) r = 0;
}

void JointServo::begin(uint32_t now_ms) {
  for (uint8_t j = 0; j < 4; ++j) {
    pos_[j] = clamp_to(cfg::JOINT_HOME_RAD[j], cfg::JOINT_MIN_RAD[j],
                       cfg::JOINT_MAX_RAD[j]);
    setpoint_[j] = pos_[j];
    target_[j] = pos_[j];
  }
  release_all();
  armed_ = false;
  fault_ = false;
  last_cmd_ms_ = now_ms;
  last_tick_ms_ = now_ms;
  accepted_ = 0;
  rejected_ = 0;
}

bool JointServo::arm(uint32_t now_ms) {
  if (fault_) return false;
  for (uint8_t j = 0; j < 4; ++j) {
    if (!within_limits(pos_[j], j) || !within_limits(setpoint_[j], j) ||
        !within_limits(target_[j], j)) {
      return false;
    }
  }
  // Re-reference: the operator/agent arms from the current (modeled) pose.
  for (uint8_t j = 0; j < 4; ++j) {
    target_[j] = pos_[j];
    setpoint_[j] = pos_[j];
  }
  release_all();
  armed_ = true;
  last_cmd_ms_ = now_ms;
  last_tick_ms_ = now_ms;
  return true;
}

void JointServo::stopAll(uint32_t now_ms) {
  release_all();
  armed_ = false;
  fault_ = false;
  for (uint8_t j = 0; j < 4; ++j) {
    setpoint_[j] = pos_[j];
    target_[j] = pos_[j];
  }
  last_cmd_ms_ = now_ms;
  last_tick_ms_ = now_ms;
}

bool JointServo::command(const double targets[4], uint32_t now_ms) {
  if (!armed_) {
    ++rejected_;
    return false;
  }
  float clamped[4];
  for (uint8_t j = 0; j < 4; ++j) {
    if (!std::isfinite(targets[j])) {
      ++rejected_;  // reject the whole message, never move on half of it
      return false;
    }
    clamped[j] = clamp_to(static_cast<float>(targets[j]), cfg::JOINT_MIN_RAD[j],
                          cfg::JOINT_MAX_RAD[j]);
  }
  for (uint8_t j = 0; j < 4; ++j) target_[j] = clamped[j];
  last_cmd_ms_ = now_ms;
  ++accepted_;
  return true;
}

void JointServo::tick(uint32_t now_ms) {
  const uint32_t dt_ms = now_ms - last_tick_ms_;
  last_tick_ms_ = now_ms;

  if (!armed_ || fault_ || (now_ms - last_cmd_ms_) > cfg::CMD_WATCHDOG_MS) {
    release_all();  // watchdog expiry only stops the motors, the latch stays
    return;
  }

  float dt = static_cast<float>(dt_ms) * 0.001f;
  if (dt > cfg::MAX_LOOP_DT_S) dt = cfg::MAX_LOOP_DT_S;  // stall guard
  const float slew = cfg::JOINT_SETPOINT_SLEW_RAD_S * dt;

  for (uint8_t j = 0; j < 4; ++j) {
    // Rate-limited setpoint toward the target.
    const float delta = target_[j] - setpoint_[j];
    setpoint_[j] += clamp_to(delta, -slew, slew);

    const float error = setpoint_[j] - pos_[j];
    if (std::fabs(error) <= cfg::JOINT_STOP_DEADBAND_RAD) {
      cmd_[j].on = false;
      run_ms_[j] = 0;
      continue;
    }

    // Hard cap on one uninterrupted run: the model may disagree with the
    // mechanism, so never drive a joint indefinitely.
    if (run_ms_[j] + dt_ms > cfg::MAX_CONTINUOUS_RUN_MS) {
      release_all();
      armed_ = false;
      fault_ = true;
      return;
    }

    const int8_t joint_dir = error > 0.0f ? 1 : -1;
    cmd_[j].on = true;
    cmd_[j].dir = static_cast<int8_t>(joint_dir * cfg::JOINT_DIR_SIGN[j]);
    run_ms_[j] += dt_ms;

    pos_[j] += static_cast<float>(joint_dir) * cfg::MOTOR_MODEL_RAD_S[j] * dt;
    pos_[j] = clamp_to(pos_[j], cfg::JOINT_MIN_RAD[j], cfg::JOINT_MAX_RAD[j]);
  }
}
