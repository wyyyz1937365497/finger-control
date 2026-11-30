#pragma once
// Joint servo state machine: arm latch, per-joint receipt watchdog, setpoint
// slew and the dead-reckoned position model. Pure C++ (no Arduino), so it can
// be exercised on the host.
//
// The firmware has NO joint-angle measurement: while a motor runs, the model
// integrates cfg::MOTOR_MODEL_RAD_S into the joint position and the motor is
// released when the model reaches the setpoint. The measured joint angle lives
// in the host (/finger/joints). There are no software angle limits and no
// run-time caps: real end stops and power are the operator's responsibility.
//
// Each joint is independent. /finger/motor/JN carries one absolute target in
// motor-model radians (boot-referenced frame). A NaN target releases only that
// joint immediately; a joint that receives no command for
// cfg::MOTOR_WATCHDOG_MS is released on its own. In both cases the other
// joints keep their targets and motion, and the arm latch is unaffected.
#include <cstdint>

#include "config.h"

// One motor command per joint (index 0..3 = J1..J4).
struct MotorCommand {
  bool on = false;
  int8_t dir = 1;  // motor-space direction, valid while on
};

enum class CommandResult : uint8_t {
  kApplied,           // finite target stored for this joint
  kReleased,          // NaN target: this joint released immediately
  kRejectedDisarmed,  // arm latch down: ignored
  kRejectedFault,     // latched fault: ignored
  kRejectedValue,     // infinity, bad joint index or non-float target
};

class JointServo {
 public:
  // Assumes the mechanism sits at cfg::JOINT_HOME_RAD; disarmed afterwards.
  void begin(uint32_t now_ms);

  // Arm motion. Arming re-references the targets to the current modeled
  // position, so nothing moves until a new command arrives. A repeated arm
  // while already armed is a no-op: it does not cancel active motion.
  bool arm(uint32_t now_ms);

  // Immediate stop: all motors off, latch dropped, fault cleared.
  void stopAll(uint32_t now_ms);

  // One independent joint target from its own interface, absolute radians in
  // the boot-referenced model frame. NaN releases this joint. Missing
  // interfaces do not change or release the other joints; each joint has its
  // own receipt watchdog in tick().
  CommandResult commandOne(uint8_t joint, double target, uint32_t now_ms);

  // Call from the control loop: per-joint watchdog, setpoint slew, position
  // model and per-joint motor commands.
  void tick(uint32_t now_ms);

  const MotorCommand& motor(uint8_t joint) const { return cmd_[joint]; }
  bool armed() const { return armed_; }
  bool fault() const { return fault_; }
  float position(uint8_t joint) const { return pos_[joint]; }
  float setpoint(uint8_t joint) const { return setpoint_[joint]; }
  float target(uint8_t joint) const { return target_[joint]; }

 private:
  // Stop one axis and re-reference its setpoint and target to the modeled
  // position. Other axes are untouched.
  void release(uint8_t joint);
  void release_all();

  float pos_[4] = {};       // dead-reckoned joint position
  float setpoint_[4] = {};  // slew-limited command the motors chase
  float target_[4] = {};    // latest command
  MotorCommand cmd_[4] = {};
  uint32_t last_cmd_ms_[4] = {};  // last accepted command per joint
  uint32_t last_tick_ms_ = 0;
  bool armed_ = false;
  bool fault_ = false;
};
