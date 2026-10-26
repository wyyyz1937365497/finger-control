#pragma once
// TB6612 logic-level mapping (pure): logical direction -> IN1/IN2 levels,
// honoring the per-motor invert flag. The Arduino backend stays a thin shell
// around this so polarity rules are unit-testable.
#include <cstdint>

#include "config.h"
#include "protocol.h"

namespace tb6612_map {

struct Coil {
  uint8_t in1;  // 0/1 logic level
  uint8_t in2;
};

inline Coil coil_levels(Direction logical_dir, bool invert) {
  const Direction eff = invert ? (logical_dir == Direction::FWD ? Direction::REV
                                                                : Direction::FWD)
                               : logical_dir;
  return eff == Direction::FWD ? Coil{1, 0} : Coil{0, 1};
}

}  // namespace tb6612_map
