#include "joint_servo.h"

#include <cmath>

namespace {

float clamp_to(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

}  // namespace

void JointServo::release(uint8_t joint) {
  cmd_[joint].on = false;
  cmd_[joint].dir = 1;
  setpoint_[joint] = pos_[joint];
  target_[joint] = pos_[joint];
}

void JointServo::release_all() {
  for (uint8_t j = 0; j < 4; ++j) release(j);
}

void JointServo::begin(uint32_t now_ms) {
  for (uint8_t j = 0; j < 4; ++j) {
    pos_[j] = cfg::JOINT_HOME_RAD[j];
    setpoint_[j] = pos_[j];
    target_[j] = pos_[j];
    last_cmd_ms_[j] = now_ms;
  }
  release_all();
  armed_ = false;
  fault_ = false;
  last_tick_ms_ = now_ms;
}

bool JointServo::arm(uint32_t now_ms) {
  if (fault_) return false;
  // A repeated true must not disturb a running motion: keep targets,
  // setpoints, commands and receipt deadlines exactly as they are.
  if (armed_) return true;
  // Fresh arm: the operator/agent arms from the current (modeled) pose.
  for (uint8_t j = 0; j < 4; ++j) {
    target_[j] = pos_[j];
    setpoint_[j] = pos_[j];
    last_cmd_ms_[j] = now_ms;
  }
  release_all();
  armed_ = true;
  last_tick_ms_ = now_ms;
  return true;
}

void JointServo::stopAll(uint32_t now_ms) {
  release_all();
  armed_ = false;
  fault_ = false;
  for (uint8_t j = 0; j < 4; ++j) last_cmd_ms_[j] = now_ms;
  last_tick_ms_ = now_ms;
}

CommandResult JointServo::commandOne(uint8_t joint, double target,
                                     uint32_t now_ms) {
  if (joint >= 4) return CommandResult::kRejectedValue;
  if (fault_) return CommandResult::kRejectedFault;
  if (!armed_) return CommandResult::kRejectedDisarmed;
  // NaN is the explicit release command for this axis only.
  if (std::isnan(target)) {
    release(joint);
    last_cmd_ms_[joint] = now_ms;
    return CommandResult::kReleased;
  }
  // Infinities (and finite doubles that overflow float) are rejected: never
  // move on a value the model cannot represent.
  if (!std::isfinite(target)) return CommandResult::kRejectedValue;
  const float value = static_cast<float>(target);
  if (!std::isfinite(value)) return CommandResult::kRejectedValue;
  target_[joint] = value;
  last_cmd_ms_[joint] = now_ms;
  return CommandResult::kApplied;
}

void JointServo::tick(uint32_t now_ms) {
  const uint32_t dt_ms = now_ms - last_tick_ms_;
  last_tick_ms_ = now_ms;

  if (!armed_ || fault_) {
    release_all();  // watchdog expiry only stops the motors, the latch stays
    return;
  }

  float dt = static_cast<float>(dt_ms) * 0.001f;
  if (dt > cfg::MAX_LOOP_DT_S) dt = cfg::MAX_LOOP_DT_S;  // stall guard
  const float slew = cfg::JOINT_SETPOINT_SLEW_RAD_S * dt;

  for (uint8_t j = 0; j < 4; ++j) {
    // Per-joint receipt watchdog: no message for this axis releases only this
    // axis; the arm latch and every other joint are untouched.
    if (now_ms - last_cmd_ms_[j] > cfg::MOTOR_WATCHDOG_MS) {
      release(j);
      last_cmd_ms_[j] = now_ms;  // one release per stale interval
      continue;
    }

    // Rate-limited setpoint toward the target.
    const float delta = target_[j] - setpoint_[j];
    setpoint_[j] += clamp_to(delta, -slew, slew);

    const float error = setpoint_[j] - pos_[j];
    if (std::fabs(error) <= cfg::JOINT_STOP_DEADBAND_RAD) {
      cmd_[j].on = false;
      continue;
    }

    const int8_t joint_dir = error > 0.0f ? 1 : -1;
    cmd_[j].on = true;
    cmd_[j].dir = static_cast<int8_t>(joint_dir * cfg::JOINT_DIR_SIGN[j]);

    // Never integrate past the setpoint: a long loop interval must not overshoot
    // the modeled target and force an avoidable direction reversal.
    const float step = cfg::MOTOR_MODEL_RAD_S[j] * dt;
    const float bounded = step < std::fabs(error) ? step : std::fabs(error);
    pos_[j] += static_cast<float>(joint_dir) * bounded;
  }
}
