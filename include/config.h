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

// Fixed drive strength, deliberately not exposed on the serial protocol.
constexpr uint8_t PWM_DUTY = 170;        // 0..255
constexpr uint32_t PWM_FREQ_HZ = 20000;  // above the audible range
constexpr uint8_t PWM_RES_BITS = 8;      // duty units: 0..255

// Longest single MOVE, in ms. This is also the serial protocol upper bound.
constexpr uint32_t MAX_ACTION_MS = 2000;

constexpr uint32_t SERIAL_BAUD = 115200;

// Serial lines longer than SERIAL_LINE_CAPACITY - 1 bytes are discarded through
// the next newline. Avoid LINE_MAX: libc defines that name as a macro.
constexpr size_t SERIAL_LINE_CAPACITY = 64;

}  // namespace cfg
