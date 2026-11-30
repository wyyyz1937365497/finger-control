// Host-side behaviour check for the pure JointServo logic (no ESP32 headers,
// no Arduino, no micro-ROS). Build and run from firmware/microros_esp32s3:
//
//   g++ -std=c++17 -Wall -Wextra -Isrc -Iinclude test/test_joint_servo.cpp
//     src/joint_servo.cpp -o /tmp/test_joint_servo
//   /tmp/test_joint_servo
#include <cmath>
#include <cstdio>

#include "joint_servo.h"

namespace {

int g_failures = 0;

void check(bool condition, const char* what) {
  if (condition) return;
  std::printf("FAIL: %s\n", what);
  ++g_failures;
}

bool near(float actual, float expected) {
  return std::fabs(actual - expected) <= 1e-6f;
}

}  // namespace

int main() {
  JointServo servo;
  servo.begin(0);

  check(!servo.armed(), "boots disarmed");
  check(servo.commandOne(0, 0.2, 10) == CommandResult::kRejectedDisarmed,
        "disarmed target ignored");
  check(servo.commandOne(0, 0.2, 10) != CommandResult::kApplied,
        "disarmed target is not applied");

  check(servo.arm(100), "arm succeeds");
  check(servo.armed(), "arm latch set");

  check(servo.commandOne(0, 0.5, 110) == CommandResult::kApplied,
        "finite target applied");
  servo.tick(120);
  check(servo.motor(0).on, "axis 0 drives toward target");
  const float moving_position = servo.position(0);

  // A repeated arm must not cancel an active motion or re-reference targets.
  check(servo.arm(130), "repeated arm succeeds");
  check(servo.motor(0).on, "repeated arm keeps the motor running");
  check(near(servo.target(0), 0.5f), "repeated arm keeps the target");
  check(near(servo.position(0), moving_position),
        "repeated arm does not move the model");

  // NaN releases only its own axis.
  check(servo.commandOne(1, -0.5, 140) == CommandResult::kApplied,
        "axis 1 target applied");
  servo.tick(150);
  check(servo.motor(1).on, "axis 1 drives");
  check(servo.commandOne(0, NAN, 160) == CommandResult::kReleased,
        "NaN releases axis 0");
  check(!servo.motor(0).on, "axis 0 motor off after NaN");
  check(near(servo.target(0), servo.position(0)),
        "NaN resets axis 0 target to position");
  check(near(servo.setpoint(0), servo.position(0)),
        "NaN resets axis 0 setpoint to position");
  check(servo.motor(1).on && near(servo.target(1), -0.5f),
        "NaN leaves axis 1 running and targeted");

  // Infinity and float overflow are rejected without touching the axis.
  check(servo.commandOne(1, INFINITY, 200) == CommandResult::kRejectedValue,
        "positive infinity rejected");
  check(servo.commandOne(1, -INFINITY, 200) == CommandResult::kRejectedValue,
        "negative infinity rejected");
  check(servo.commandOne(1, 1e300, 200) == CommandResult::kRejectedValue,
        "double that overflows float rejected");
  check(servo.commandOne(9, 0.0, 200) == CommandResult::kRejectedValue,
        "bad joint index rejected");
  check(servo.motor(1).on && near(servo.target(1), -0.5f),
        "rejections leave axis 1 untouched");

  // Independent 150 ms receipt deadlines: axis 1 last receipt 140, axis 2 last
  // receipt 300. At 451 both are stale; axis 3 (receipt 300 too) is also stale,
  // so use a fresh axis 0 receipt to show only stale axes release.
  check(servo.commandOne(2, 0.2, 300) == CommandResult::kApplied,
        "axis 2 target applied");
  check(servo.commandOne(3, 0.2, 451) == CommandResult::kApplied,
        "axis 3 target applied");
  servo.tick(451);
  check(!servo.motor(1).on, "stale axis 1 released");
  check(near(servo.target(1), servo.position(1)),
        "stale axis 1 target reset to position");
  check(!servo.motor(2).on, "stale axis 2 released");
  check(near(servo.target(2), servo.position(2)),
        "stale axis 2 target reset to position");
  check(servo.armed(), "watchdog release keeps the arm latch");
  check(near(servo.target(3), 0.2f), "fresh axis 3 keeps its target");
  check(servo.motor(3).on, "fresh axis 3 keeps running");

  // A stale axis can be driven again without re-arming.
  check(servo.commandOne(1, 0.3, 500) == CommandResult::kApplied,
        "stale axis accepts a new target");
  servo.tick(510);
  check(servo.motor(1).on, "axis 1 drives again while armed");

  // The model never integrates past the setpoint, even when a long loop
  // interval is clamped to MAX_LOOP_DT_S (0.05 s * 1.0 rad/s = 0.05 rad).
  servo.stopAll(600);
  JointServo fresh;
  fresh.begin(0);
  check(fresh.arm(0), "fresh arm");
  check(fresh.commandOne(3, -0.03, 10) == CommandResult::kApplied,
        "small target applied");
  fresh.tick(100);  // 100 ms loop -> 50 ms clamped step > the 0.03 rad error
  check(near(fresh.position(3), -0.03f),
        "model step capped at the remaining error");

  servo.stopAll(1000);
  check(!servo.armed(), "stop drops the arm latch");
  check(!servo.fault(), "stop clears the fault");
  check(!servo.motor(0).on && !servo.motor(1).on && !servo.motor(2).on &&
            !servo.motor(3).on,
        "stop releases every axis");

  if (g_failures == 0) {
    std::printf("joint_servo host checks passed\n");
    return 0;
  }
  std::printf("%d checks failed\n", g_failures);
  return 1;
}
