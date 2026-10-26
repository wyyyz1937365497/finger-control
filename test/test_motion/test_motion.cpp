#include <unity.h>

#include <cstdint>

#include "driver_iface.h"
#include "motion_core.h"
#include "protocol.h"

namespace {

class FakeClock : public IClock {
 public:
  uint32_t millis() const override { return now; }
  void advance(uint32_t ms) { now += ms; }  // unsigned wrap mirrors millis()
  uint32_t now = 0;
};

class FakeDriver : public IDriver {
 public:
  void drive(uint8_t motor, Direction dir) override {
    ++drive_calls;
    last_motor = motor;
    last_dir = dir;
  }
  void idle() override { ++idle_calls; }
  int drive_calls = 0;
  int idle_calls = 0;
  uint8_t last_motor = 0;
  Direction last_dir = Direction::FWD;
};

}  // namespace

void setUp(void) {}
void tearDown(void) {}

void test_move_while_disarmed_rejected_without_power(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  TEST_ASSERT_FALSE(core.armed());
  TEST_ASSERT_EQUAL(StartResult::ERR_DISARMED, core.start(1, Direction::FWD, 500));
  TEST_ASSERT_EQUAL(0, drv.drive_calls);  // no energize on rejection
  TEST_ASSERT_FALSE(core.active());
}

void test_arm_then_move_energizes_requested_channel(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  core.arm();
  TEST_ASSERT_EQUAL(StartResult::STARTED, core.start(2, Direction::REV, 700));
  TEST_ASSERT_EQUAL(1, drv.drive_calls);
  TEST_ASSERT_EQUAL_UINT8(2, drv.last_motor);
  TEST_ASSERT_EQUAL(Direction::REV, drv.last_dir);
  TEST_ASSERT_TRUE(core.active());
  TEST_ASSERT_EQUAL_UINT8(2, core.active_motor());
  TEST_ASSERT_EQUAL(Direction::REV, core.active_dir());
  TEST_ASSERT_EQUAL_UINT32(700, core.remaining_ms());
}

void test_busy_move_rejected_without_touching_running_action(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  core.arm();
  TEST_ASSERT_EQUAL(StartResult::STARTED, core.start(1, Direction::FWD, 1000));
  clk.advance(300);
  TEST_ASSERT_EQUAL(StartResult::ERR_BUSY, core.start(2, Direction::REV, 500));
  TEST_ASSERT_EQUAL(1, drv.drive_calls);  // rejected MOVE never drove anything
  TEST_ASSERT_EQUAL_UINT8(1, core.active_motor());
  TEST_ASSERT_EQUAL_UINT32(700, core.remaining_ms());  // timer not reset
  clk.advance(700);
  core.tick();
  TEST_ASSERT_FALSE(core.active());  // original deadline stands
  TEST_ASSERT_TRUE(core.armed());
  TEST_ASSERT_EQUAL(StartResult::STARTED,
                    core.start(2, Direction::REV, 500));  // channel free again
}

void test_stop_halts_and_disarms(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  core.arm();
  core.start(3, Direction::REV, 500);
  core.stopAll();
  TEST_ASSERT_EQUAL(1, drv.idle_calls);
  TEST_ASSERT_FALSE(core.active());
  TEST_ASSERT_FALSE(core.armed());
  TEST_ASSERT_EQUAL_UINT32(0, core.remaining_ms());
  TEST_ASSERT_EQUAL(StartResult::ERR_DISARMED, core.start(3, Direction::REV, 500));
}


void test_timeout_completes_and_stays_armed(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  core.arm();
  clk.advance(100);  // non-zero start timestamp
  TEST_ASSERT_EQUAL(StartResult::STARTED, core.start(4, Direction::FWD, 2000));
  clk.advance(1999);
  core.tick();
  TEST_ASSERT_TRUE(core.active());  // 1 ms short of the deadline
  TEST_ASSERT_EQUAL_UINT32(1, core.remaining_ms());
  TEST_ASSERT_EQUAL(0, drv.idle_calls);
  clk.advance(1);
  core.tick();
  TEST_ASSERT_FALSE(core.active());  // auto-stop, no STOP needed
  TEST_ASSERT_EQUAL(1, drv.idle_calls);
  TEST_ASSERT_TRUE(core.armed());  // remains ARMED for the next MOVE
  TEST_ASSERT_EQUAL(StartResult::STARTED, core.start(4, Direction::REV, 5));
  TEST_ASSERT_EQUAL(2, drv.drive_calls);
  TEST_ASSERT_EQUAL(Direction::REV, drv.last_dir);
}

void test_start_range_rejected_even_when_armed(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  core.arm();
  TEST_ASSERT_EQUAL(StartResult::ERR_RANGE, core.start(0, Direction::FWD, 100));
  TEST_ASSERT_EQUAL(StartResult::ERR_RANGE, core.start(5, Direction::FWD, 100));
  TEST_ASSERT_EQUAL(StartResult::ERR_RANGE, core.start(1, Direction::FWD, 0));
  TEST_ASSERT_EQUAL(StartResult::ERR_RANGE, core.start(1, Direction::FWD, 2001));
  TEST_ASSERT_EQUAL(0, drv.drive_calls);
  TEST_ASSERT_FALSE(core.active());
}

void test_millis_rollover_does_not_end_action_early(void) {
  FakeDriver drv;
  FakeClock clk;
  MotionCore core;
  core.begin(drv, clk);
  core.arm();
  clk.now = 0xFFFFFF00u;  // deadline crosses the 32-bit wrap
  TEST_ASSERT_EQUAL(StartResult::STARTED, core.start(1, Direction::FWD, 2000));
  clk.advance(1999);  // now wraps to 0x6CF
  TEST_ASSERT_TRUE(core.active());
  TEST_ASSERT_EQUAL_UINT32(1, core.remaining_ms());
  core.tick();
  TEST_ASSERT_TRUE(core.active());
  TEST_ASSERT_EQUAL(0, drv.idle_calls);
  clk.advance(1);
  core.tick();
  TEST_ASSERT_FALSE(core.active());
  TEST_ASSERT_EQUAL(1, drv.idle_calls);
}

int run_all(void) {
  UNITY_BEGIN();
  RUN_TEST(test_move_while_disarmed_rejected_without_power);
  RUN_TEST(test_arm_then_move_energizes_requested_channel);
  RUN_TEST(test_busy_move_rejected_without_touching_running_action);
  RUN_TEST(test_stop_halts_and_disarms);
  RUN_TEST(test_timeout_completes_and_stays_armed);
  RUN_TEST(test_start_range_rejected_even_when_armed);
  RUN_TEST(test_millis_rollover_does_not_end_action_early);
  return UNITY_END();
}

#ifdef ARDUINO
void setup() { (void)run_all(); }
void loop() {}
#else
int main(void) { return run_all(); }
#endif
