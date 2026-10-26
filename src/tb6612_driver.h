#pragma once
#include <Arduino.h>

#include "driver_iface.h"

// TB6612 backend: four channels across two chips (U3: M1/M2, U4: M3/M4).
// Safety states are explicit: both STBY low + all PWM 0 + all IN low whenever
// nothing is running.
class Tb6612Driver : public IDriver {
 public:
  // Boot sequence: both STBY low first, then IN pins low, then PWM channels
  // attached at duty 0. Outputs stay dead until the first drive().
  void begin();

  void drive(uint8_t motor, Direction dir) override;
  void idle() override;

 private:
  void motor_off(uint8_t motor);  // PWM 0 + IN low for one motor
};
