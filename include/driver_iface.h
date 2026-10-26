#pragma once
// Interfaces the pure motion core depends on, so it never touches Arduino.
#include <cstdint>

#include "protocol.h"  // Direction

// Output backend (implemented by the Arduino TB6612 driver in src/, faked in
// the native tests).
class IDriver {
 public:
  virtual ~IDriver() = default;
  // Energize one motor in the given logical direction; every other motor is
  // left de-energized.
  virtual void drive(uint8_t motor, Direction dir) = 0;
  // Safety idle: all PWM to 0, all IN pins low, both STBY pins low.
  virtual void idle() = 0;
};

// Millisecond clock, injectable so timeouts are testable including rollover.
class IClock {
 public:
  virtual ~IClock() = default;
  virtual uint32_t millis() const = 0;
};
