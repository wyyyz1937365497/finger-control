#include "tb6612_driver.h"

#include "config.h"
#include "tb6612_map.h"

namespace {

// One LEDC channel per motor: 0..3.
inline uint8_t pwm_channel(uint8_t motor) { return static_cast<uint8_t>(motor - 1); }

}  // namespace

void Tb6612Driver::begin() {
  // 1) Both STBY low before anything else is configured: the chips stay dead.
  for (uint8_t c = 0; c < 2; ++c) {
    pinMode(cfg::STBY_PINS[c], OUTPUT);
    digitalWrite(cfg::STBY_PINS[c], LOW);
  }
  // 2) All IN pins low.
  for (uint8_t m = 0; m < cfg::NUM_MOTORS; ++m) {
    pinMode(cfg::PINS[m].in1, OUTPUT);
    pinMode(cfg::PINS[m].in2, OUTPUT);
    digitalWrite(cfg::PINS[m].in1, LOW);
    digitalWrite(cfg::PINS[m].in2, LOW);
  }
  // 3) PWM channels attached at duty 0.
  for (uint8_t m = 1; m <= cfg::NUM_MOTORS; ++m) {
    ledcSetup(pwm_channel(m), cfg::PWM_FREQ_HZ, cfg::PWM_RES_BITS);
    ledcAttachPin(cfg::PINS[m - 1].pwm, pwm_channel(m));
    ledcWrite(pwm_channel(m), 0);
  }
}

void Tb6612Driver::motor_off(uint8_t motor) {
  ledcWrite(pwm_channel(motor), 0);
  digitalWrite(cfg::PINS[motor - 1].in1, LOW);
  digitalWrite(cfg::PINS[motor - 1].in2, LOW);
}

void Tb6612Driver::drive(uint8_t motor, Direction dir) {
  // Single-active invariant: park every channel first, then energize only
  // the target. Only its chip's STBY is raised.
  for (uint8_t m = 1; m <= cfg::NUM_MOTORS; ++m) motor_off(m);
  const tb6612_map::Coil coil =
      tb6612_map::coil_levels(dir, cfg::INVERT_DIRECTION[motor - 1]);
  digitalWrite(cfg::PINS[motor - 1].in1, coil.in1 ? HIGH : LOW);
  digitalWrite(cfg::PINS[motor - 1].in2, coil.in2 ? HIGH : LOW);
  digitalWrite(cfg::STBY_PINS[cfg::CHIP_OF[motor - 1]], HIGH);
  ledcWrite(pwm_channel(motor), cfg::PWM_DUTY);
}

void Tb6612Driver::idle() {
  for (uint8_t m = 1; m <= cfg::NUM_MOTORS; ++m) motor_off(m);
  for (uint8_t c = 0; c < 2; ++c) digitalWrite(cfg::STBY_PINS[c], LOW);
}
