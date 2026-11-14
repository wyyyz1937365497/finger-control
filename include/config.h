#pragma once
// Central configuration: pin map, fixed drive duty, protocol limits.
// Pure C++ (no Arduino.h) so the native tests can include it.
#include <cstddef>
#include <cstdint>

namespace cfg {

constexpr uint8_t NUM_MOTORS = 4;

// Per-motor wiring: PWM -> TB6612 PWMA/PWMB, IN1/IN2 -> AIN or BIN inputs.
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

// TB6612 STBY pin per physical chip (U3, U4) ...
constexpr uint8_t STBY_PINS[2] = {42, 41};
// ... and which chip each motor sits on (index into STBY_PINS).
constexpr uint8_t CHIP_OF[NUM_MOTORS] = {0, 0, 1, 1};

// Swap FWD/REV per motor if a finger moves the wrong way; fix in config,
// not in wiring. Serial output always uses the logical direction.
constexpr bool INVERT_DIRECTION[NUM_MOTORS] = {false, false, false, false};

// Fixed build-time drive strength; calibration firmware uses a lower duty.
#ifndef FINGER_PWM_DUTY
#define FINGER_PWM_DUTY 170
#endif
constexpr uint8_t PWM_DUTY = FINGER_PWM_DUTY;
static_assert(FINGER_PWM_DUTY > 0 && FINGER_PWM_DUTY <= 255, "invalid PWM duty");
constexpr uint32_t PWM_FREQ_HZ = 20000;  // above the audible range
constexpr uint8_t PWM_RES_BITS = 8;      // duty units: 0..255

// Longest single MOVE, in ms. This is also the serial protocol upper bound.
#ifndef FINGER_MAX_ACTION_MS
#define FINGER_MAX_ACTION_MS 2000
#endif
constexpr uint32_t MAX_ACTION_MS = FINGER_MAX_ACTION_MS;

constexpr uint32_t SERIAL_BAUD = 115200;

// Serial lines longer than SERIAL_LINE_CAPACITY - 1 bytes are discarded through
// the next newline. Avoid LINE_MAX: libc defines that name as a macro.
constexpr size_t SERIAL_LINE_CAPACITY = 64;

// Four IMUs behind TCA9548A CH0..CH3, using the hardware I2C controller.
constexpr uint8_t IMU_COUNT = 4;
constexpr int IMU_SDA_PIN = 8;
constexpr int IMU_SCL_PIN = 9;
constexpr int IMU_RESET_PIN = 10;
constexpr uint8_t IMU_MUX_ADDR = 0x70;
constexpr uint32_t IMU_I2C_HZ = 100000;
constexpr uint16_t IMU_I2C_TIMEOUT_MS = 20;
constexpr uint8_t IMU_STREAM_MAX_HZ = 20;

// Fixed sensor configuration: +/-4 g, +/-500 dps, DLPF 44 Hz, divider 9
// (100 Hz internal output rate). The SI conversion factors below are only
// valid for these ranges; update the register configuration in
// src/imu_array.cpp together with these values.
constexpr float IMU_ACCEL_RANGE_G = 4.0f;
constexpr float IMU_GYRO_RANGE_DPS = 500.0f;
constexpr float IMU_G_MPS2 = 9.80665f;
constexpr float IMU_DEG_TO_RAD = 0.017453292519943295f;
constexpr float IMU_ACCEL_LSB_PER_G = 65536.0f / (2.0f * IMU_ACCEL_RANGE_G);    // 8192
constexpr float IMU_GYRO_LSB_PER_DPS = 65.5f;  // MPU6050 datasheet: +/-500 dps
constexpr float IMU_TEMP_LSB_PER_C = 340.0f;
constexpr float IMU_TEMP_OFFSET_C = 36.53f;
constexpr float IMU_6500_TEMP_LSB_PER_C = 333.87f;
constexpr float IMU_6500_TEMP_OFFSET_C = 21.0f;

// One 20ms sweep = 50Hz per channel; hardware I2C handles the bus clocks.
constexpr uint32_t IMU_SWEEP_PERIOD_MS = 20;

// A valid sample older than this is reported STALE (never as fresh data).
constexpr uint64_t IMU_STALE_US = 50000;

}  // namespace cfg
