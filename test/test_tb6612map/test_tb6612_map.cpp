#include <unity.h>

#include <cstdint>

#include "config.h"
#include "tb6612_map.h"

void setUp(void) {}
void tearDown(void) {}


void test_logical_directions_have_opposite_polarity(void) {
  const tb6612_map::Coil fwd = tb6612_map::coil_levels(Direction::FWD, false);
  TEST_ASSERT_EQUAL_UINT8(1, fwd.in1);
  TEST_ASSERT_EQUAL_UINT8(0, fwd.in2);
  const tb6612_map::Coil rev = tb6612_map::coil_levels(Direction::REV, false);
  TEST_ASSERT_EQUAL_UINT8(0, rev.in1);
  TEST_ASSERT_EQUAL_UINT8(1, rev.in2);
}

void test_invert_flag_swaps_polarity_both_directions(void) {
  const tb6612_map::Coil fwd = tb6612_map::coil_levels(Direction::FWD, true);
  TEST_ASSERT_EQUAL_UINT8(0, fwd.in1);
  TEST_ASSERT_EQUAL_UINT8(1, fwd.in2);
  const tb6612_map::Coil rev = tb6612_map::coil_levels(Direction::REV, true);
  TEST_ASSERT_EQUAL_UINT8(1, rev.in1);
  TEST_ASSERT_EQUAL_UINT8(0, rev.in2);
}


int run_all(void) {
  UNITY_BEGIN();
  RUN_TEST(test_logical_directions_have_opposite_polarity);
  RUN_TEST(test_invert_flag_swaps_polarity_both_directions);
  return UNITY_END();
}

#ifdef ARDUINO
void setup() { (void)run_all(); }
void loop() {}
#else
int main(void) { return run_all(); }
#endif
