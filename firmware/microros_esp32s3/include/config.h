#pragma once
// Central configuration for the micro-ROS firmware.
//
// Board: ESP32-S3-DevKitC-1 N16R8 (16 MB quad flash, 8 MB octal PSRAM).
// Hardware:
//   * 2x TB6612FNG, four motors M1..M4
//   * TCA9548A I2C mux at 0x70, one MPU6050 per channel CH0..CH3
//   * console on UART0 at 115200 (USB CDC stays off: GPIO19/20 are motor PWM)
//
// Everything marked PLACEHOLDER must be measured or confirmed on the real
// hardware before the motors are allowed to move. The defaults come from the
// earlier simulation and bench values; they are NOT calibrated facts.
//
// How to fill the placeholders
// ----------------------------
// Network credentials
//   WIFI_SSID / WIFI_PASSWORD / AGENT_IP / NTP_SERVERS are deployment values,
//   not tracked defaults. Copy include/network_config.example.h to the
//   gitignored include/network_config.local.h and fill it in. Without that
//   file the empty fallbacks keep the build working offline: the firmware
//   boots disarmed, never calls WiFi.begin() and never starts the agent link.
//
//   AGENT_IP is the micro-ROS agent host as seen from the ESP32 (the agent
//   listens on UDP 8888; the Arduino client also binds its local socket there).
//
// NTP_SERVERS / ROS_DOMAIN_ID
//   NTP_SERVERS holds 1..3 SNTP servers (DNS names or IP strings); empty
//   entries are skipped. The board syncs UTC once per boot and then freezes the
//   Unix-minus-monotonic offset; without that sync it never publishes IMU or
//   motor state and refuses to arm. ROS_DOMAIN_ID must match the agent
//   (`--ros-domain-id 42`) and every host shell (ROS_DOMAIN_ID=42).
//
// IMU_CHANNEL_OF_LINK
//   Which TCA9548A channel carries the IMU mounted on linkN. The 2026-11-23
//   hand measurement gives CH0->link4, CH1->link3, CH2->link2, CH3->link1.
//   Recheck on the rig before trusting it.
//
// IMU_MOUNT_ROT
//   Rotation from the raw MPU6050 axes to the published `linkN_imu` frame.
//   Identity publishes the sensor axes unchanged, which is what the host-side
//   estimator expects (it applies its own R_body_sensor from the calibration
//   profile). Set a non-identity matrix only if the consumer wants the mount
//   rotation baked into the firmware.
//
// MOTOR_OF_JOINT / JOINT_DIR_SIGN
//   Operator-confirmed motor->joint assignment: M4=J1 (base), M1=J2
//   (abduction), M3=J3, M2=J4 (tip). JOINT_DIR_SIGN says which motor direction
//   increases the joint angle; flip the entries that move a joint the wrong way
//   (verify with one short low-duty test per motor, mechanism free).
//
// MOTOR_MODEL_RAD_S
//   Dead-reckoned joint speed at MOTOR_DUTY. The firmware has no joint-angle
//   feedback: while a motor runs it integrates this speed into its position
//   model, and it stops the motor when the model reaches the target. Measure the
//   value with short low-duty tests plus IMU integration, or leave the motors
//   disabled until the host closes the loop on /finger/joints.
//
// MOTOR_DUTY
//   Fixed PWM duty (0..255) of every drive. 90/255 is the earlier bench value;
//   start low and raise only after the direction signs are verified.

#include <cstddef>
#include <cstdint>

// Deployment network settings are read from the gitignored local header
// include/network_config.local.h (copy network_config.example.h and fill it
// in). When that file is absent the empty fallbacks below keep the firmware
// compiling offline: WiFi stays off and the agent link never starts, so no
// credentials or deployment addresses live in tracked files.
#if defined(__has_include)
#if __has_include("network_config.local.h")
#include "network_config.local.h"
#else
// Compiling without deployment values is supported: the example supplies the
// same empty defaults documented above.
#include "network_config.example.h"
#endif
#endif

#ifndef FINGER_WIFI_SSID
#define FINGER_WIFI_SSID ""
#endif
#ifndef FINGER_WIFI_PASSWORD
#define FINGER_WIFI_PASSWORD ""
#endif
#ifndef FINGER_AGENT_IP
#define FINGER_AGENT_IP ""
#endif
#ifndef FINGER_NTP_SERVERS
#define FINGER_NTP_SERVERS {"", "", ""}
#endif

namespace cfg {

// ---------------------------------------------------------------- WiFi / agent
constexpr char WIFI_SSID[] = FINGER_WIFI_SSID;
constexpr char WIFI_PASSWORD[] = FINGER_WIFI_PASSWORD;
constexpr char AGENT_IP[] = FINGER_AGENT_IP;  // PLACEHOLDER: micro-ROS agent host
constexpr uint16_t AGENT_PORT = 8888;

constexpr uint32_t WIFI_RETRY_MS = 2000;      // re-arm WiFi.begin() while down
constexpr uint32_t SERIAL_BAUD = 115200;      // console only, not a transport

// ------------------------------------------------------------------- clock
// One NTP sync per boot. The Unix-minus-monotonic offset is captured at the
// sync instant and frozen for the rest of the boot; every stamp is
// offset + esp_timer_get_time(). There is no uptime or arrival-time fallback:
// until the first sync the clock is invalid, IMU/motor state are suppressed
// and arming is refused. Empty server entries are skipped (1..3 usable).
constexpr uint8_t NTP_SERVER_COUNT = 3;
constexpr char NTP_SERVERS[NTP_SERVER_COUNT][32] = FINGER_NTP_SERVERS;
// Re-kick SNTP while the first sync is still pending (SNTP itself retries too).
constexpr uint32_t NTP_RETRY_MS = 30000;

// --------------------------------------------------------------- micro-ROS
constexpr char NODE_NAME[] = "finger_esp32";
// ROS 2 domain of the agent and every host node. Jazzy forwards this id to the
// agent in the participant creation, so the agent must run with
// --ros-domain-id 42 and host shells need ROS_DOMAIN_ID=42.
constexpr size_t ROS_DOMAIN_ID = 42;
constexpr uint32_t IMU_PUBLISH_HZ = 100;      // hard contract
constexpr uint32_t IMU_PUBLISH_MAX_AGE_US = 30000;  // skip stale samples
constexpr uint32_t IMU_STATUS_PERIOD_MS = 1000;     // /finger/imu/status cadence
// Liveness probes govern the XRCE session, not motor output. One dropped
// ping must not disarm an otherwise working loop; each motor independently
// releases after 150 ms without a target. Disarmed sessions get extra grace.
constexpr uint32_t AGENT_PING_PERIOD_MS = 1000;     // liveness check while up
constexpr int AGENT_PING_TIMEOUT_MS = 50;           // armed: usually one RTT
constexpr int AGENT_PING_TIMEOUT_DISARMED_MS = 150; // disarmed: more headroom
constexpr uint8_t AGENT_PING_MISS_LIMIT = 3;
constexpr uint32_t AGENT_LIVENESS_DEADLINE_MS_DISARMED = 10000;
constexpr uint32_t EXECUTOR_SPIN_TIMEOUT_MS = 2;    // rclc_executor_spin_some

// ------------------------------------------------------------------ motors
constexpr uint8_t NUM_MOTORS = 4;

struct MotorPins {
  uint8_t pwm;
  uint8_t in1;
  uint8_t in2;
};

// M1 = U3/A, M2 = U3/B, M3 = U4/A, M4 = U4/B.
constexpr MotorPins PINS[NUM_MOTORS] = {
    {21, 14, 15},  // M1
    {20, 16, 17},  // M2
    {19,  4,  5},  // M3
    {18, 13, 12},  // M4
};

// TB6612 STBY per chip (U3, U4) and the chip each motor sits on.
constexpr uint8_t STBY_PINS[2] = {42, 41};
constexpr uint8_t CHIP_OF[NUM_MOTORS] = {0, 0, 1, 1};

// Swap IN1/IN2 per motor if the wiring drives a motor backwards.
constexpr bool INVERT_DIRECTION[NUM_MOTORS] = {false, false, false, false};

constexpr uint8_t PWM_DUTY = 90;        // PLACEHOLDER: 0..255, start low
constexpr uint32_t PWM_FREQ_HZ = 20000;  // above the audible range
constexpr uint8_t PWM_RES_BITS = 8;      // duty units: 0..255

// ------------------------------------------------------------- joints (J1..J4)
// Joint index j (0..3) is J(j+1); motor numbers are 1..4 as wired above.
// Operator-confirmed: M4=J1 base, M1=J2 abduction, M3=J3, M2=J4 tip.
constexpr uint8_t MOTOR_OF_JOINT[4] = {4, 1, 3, 2};

// Motor direction (in motor space) that increases the joint angle.
constexpr int8_t JOINT_DIR_SIGN[4] = {1, 1, 1, 1};  // PLACEHOLDER per joint

// Pose assumed at boot (mechanism at the mechanical zero); the dead-reckoned
// model starts here and no other reference exists in the firmware.
constexpr float JOINT_HOME_RAD[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// Setpoint slew: commanded joint angles approach the target at most this fast.
constexpr float JOINT_SETPOINT_SLEW_RAD_S = 1.0f;
// Below this error the joint is considered arrived and its motor is released.
constexpr float JOINT_STOP_DEADBAND_RAD = 0.02f;
// PLACEHOLDER: dead-reckoned joint speed while the motor runs at PWM_DUTY.
constexpr float MOTOR_MODEL_RAD_S[4] = {1.0f, 1.0f, 1.0f, 1.0f};

// Command contract: /finger/motor/J1..J4 are four independent std_msgs/Float64
// absolute targets in motor-model radians (boot-referenced frame), each reliable
// / keep-last / depth 1. A NaN releases that joint immediately (setpoint and
// target back to the modeled position); infinities and values that cannot be
// represented as float are rejected without changing the joint. Messages have
// no header, so freshness is the local receipt time: each axis stops on its own
// after MOTOR_WATCHDOG_MS without a message, and the arm latch is untouched.
constexpr uint32_t MOTOR_WATCHDOG_MS = 150;
// /finger/motors/state (dead-reckoned positions) and armed/fault cadence.
constexpr uint32_t MOTORS_STATE_HZ = 20;
constexpr uint32_t MOTORS_STATUS_PERIOD_MS = 1000;  // armed/fault refresh
constexpr uint32_t MOTOR_LOG_PERIOD_MS = 1000;  // console throttle
// Longest loop interval integrated into the position model (stall guard).
constexpr float MAX_LOOP_DT_S = 0.05f;

// ------------------------------------------------------------------- IMUs
constexpr uint8_t IMU_COUNT = 4;
constexpr int IMU_SDA_PIN = 8;
constexpr int IMU_SCL_PIN = 9;
constexpr int IMU_RESET_PIN = 10;
constexpr uint8_t IMU_MUX_ADDR = 0x70;
constexpr uint32_t IMU_I2C_HZ = 100000;  // proven bench bus rate
constexpr uint16_t IMU_I2C_TIMEOUT_MS = 20;
// One full sweep (four channels) per publishing period.
constexpr uint32_t IMU_SWEEP_PERIOD_MS = 10;

// TCA9548A channel holding the IMU of linkN (index link-1). See the header
// comment: hand-measured mounts currently give link1<-CH3, link2<-CH2,
// link3<-CH1, link4<-CH0.
constexpr uint8_t IMU_CHANNEL_OF_LINK[4] = {3, 2, 1, 0};

// PLACEHOLDER: rotation raw MPU axes -> published linkN_imu frame (row major).
// Identity = publish the sensor axes unchanged (host applies its own mounts).
constexpr float IMU_MOUNT_ROT[4][3][3] = {
    {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
    {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
    {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
    {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
};

// Frame ids of the published IMUs, index link-1 (hard contract).
constexpr char IMU_FRAME_ID[4][12] = {"link1_imu", "link2_imu", "link3_imu",
                                      "link4_imu"};

// Fixed sensor configuration: +/-4 g, +/-500 dps, DLPF 44 Hz, divider 9
// (100 Hz internal output rate). The conversion factors below are only valid for
// these ranges; update the register writes in src/imu_array.cpp with them.
constexpr float IMU_ACCEL_RANGE_G = 4.0f;
constexpr float IMU_GYRO_RANGE_DPS = 500.0f;
constexpr float IMU_G_MPS2 = 9.80665f;
constexpr float IMU_DEG_TO_RAD = 0.017453292519943295f;
constexpr float IMU_ACCEL_LSB_PER_G = 65536.0f / (2.0f * IMU_ACCEL_RANGE_G);  // 8192
constexpr float IMU_GYRO_LSB_PER_DPS = 65.5f;  // MPU6050 datasheet: +/-500 dps
constexpr float IMU_TEMP_LSB_PER_C = 340.0f;
constexpr float IMU_TEMP_OFFSET_C = 36.53f;
constexpr float IMU_6500_TEMP_LSB_PER_C = 333.87f;
constexpr float IMU_6500_TEMP_OFFSET_C = 21.0f;

}  // namespace cfg

// Keep the deployment macros local to this header.
#undef FINGER_WIFI_SSID
#undef FINGER_WIFI_PASSWORD
#undef FINGER_AGENT_IP
#undef FINGER_NTP_SERVERS
