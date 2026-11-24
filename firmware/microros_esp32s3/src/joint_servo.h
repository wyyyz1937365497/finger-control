#pragma once
// Joint servo state machine: arm latch, joint limits, setpoint slew, command
// watchdog, per-joint run-time cap and the dead-reckoned position model.
// Pure C++ (no Arduino), so it can be exercised on the host.
//
// The firmware has NO joint-angle measurement: while a motor runs, the model
// integrates cfg::MOTOR_MODEL_RAD_S into the joint position and the motor is
// released when the model reaches the setpoint. The measured joint angle lives
// in the host (/finger/joints); targets are absolute in this boot-referenced
// frame, and the host must re-issue corrected targets to close the loop.
#include <cstdint>

#include "config.h"

// One motor command per joint (index 0..3 = J1..J4).
struct MotorCommand {
  bool on = false;
  int8_t dir = 1;  // motor-space direction, valid while on
};

class JointServo {
 public:
  // Assumes the mechanism sits at cfg::JOINT_HOME_RAD; disarmed afterwards.
  void begin(uint32_t now_ms);

  // Arm motion. Fails while a fault is latched or a modeled position/setpoint/
  // target is outside the joint limits. Arming re-references the targets to the
  // current modeled position, so nothing moves until a new command arrives.
  bool arm(uint32_t now_ms);

  // Immediate stop: all motors off, latch dropped, fault cleared.
  void stopAll(uint32_t now_ms);

  // New target joint angles (rad, J1..J4). Ignored unless armed; non-finite
  // values reject the whole message; finite values are clamped to the limits.
  bool command(const double targets[4], uint32_t now_ms);

  // Call from the control loop: watchdog, setpoint slew, position model and
  // per-joint motor commands.
  void tick(uint32_t now_ms);

  const MotorCommand& motor(uint8_t joint) const { return cmd_[joint]; }
  bool armed() const { return armed_; }
  bool fault() const { return fault_; }
  float position(uint8_t joint) const { return pos_[joint]; }
  float setpoint(uint8_t joint) const { return setpoint_[joint]; }
  float target(uint8_t joint) const { return target_[joint]; }
  uint32_t accepted() const { return accepted_; }
  uint32_t rejected() const { return rejected_; }

 private:
  bool within_limits(float value, uint8_t joint) const;
  void release_all();

  float pos_[4] = {};       // dead-reckoned joint position
  float setpoint_[4] = {};  // slew-limited command the motors chase
  float target_[4] = {};    // latest clamped command
  MotorCommand cmd_[4] = {};
  uint32_t run_ms_[4] = {};  // continuous run time of each joint
  uint32_t last_cmd_ms_ = 0;
  uint32_t last_tick_ms_ = 0;
  bool armed_ = false;
  bool fault_ = false;
  uint32_t accepted_ = 0;
  uint32_t rejected_ = 0;
};
