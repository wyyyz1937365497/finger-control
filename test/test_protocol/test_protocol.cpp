#include <unity.h>

#include <cstdio>
#include <cstring>

#include "protocol.h"

void setUp(void) {}
void tearDown(void) {}

static ParsedLine p(const char* s) { return parse_line(s, strlen(s)); }

void test_single_commands(void) {
  TEST_ASSERT_EQUAL(CmdId::HELP, p("HELP").cmd);
  TEST_ASSERT_EQUAL(CmdId::STATUS, p("STATUS").cmd);
  TEST_ASSERT_EQUAL(CmdId::ARM, p("ARM").cmd);
  TEST_ASSERT_EQUAL(CmdId::STOP, p("STOP").cmd);
}


void test_move_valid_boundaries(void) {
  ParsedLine r = p("MOVE 1 FWD 1");
  TEST_ASSERT_EQUAL(CmdId::MOVE, r.cmd);
  TEST_ASSERT_EQUAL_UINT8(1, r.motor);
  TEST_ASSERT_EQUAL(Direction::FWD, r.dir);
  TEST_ASSERT_EQUAL_UINT32(1, r.duration_ms);

  r = p("MOVE 4 REV 2000");
  TEST_ASSERT_EQUAL(CmdId::MOVE, r.cmd);
  TEST_ASSERT_EQUAL_UINT8(4, r.motor);
  TEST_ASSERT_EQUAL(Direction::REV, r.dir);
  TEST_ASSERT_EQUAL_UINT32(2000, r.duration_ms);
}

void test_move_custom_max_duration(void) {
  // The serial upper bound follows the configured MAX_ACTION_MS.
  ParsedLine r = parse_line("MOVE 1 FWD 1000", 15, 1000);
  TEST_ASSERT_EQUAL(CmdId::MOVE, r.cmd);
  r = parse_line("MOVE 1 FWD 2000", 15, 1000);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, r.err);
  TEST_ASSERT_EQUAL(CmdId::NONE, r.cmd);
}

void test_move_range_rejected(void) {
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("MOVE 0 FWD 100").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("MOVE 5 FWD 100").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("MOVE 1 FWD 0").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("MOVE 1 FWD 2001").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("MOVE 1 FWD 4294967296").err);  // 2^32
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("MOVE 1 FWD 99999999999").err);  // 11 digits
}

void test_move_syntax_rejected(void) {
  // Signed, decorated or malformed numbers are syntax errors, not range.
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 FWD -1").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE +1 FWD 100").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 FWD 100x").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 FWD 10.0").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 FWD").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 FWD 100 200").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1X FWD 100").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 foward 100").err);
}

void test_case_sensitive_uppercase(void) {
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("help").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("Status").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("MOVE 1 fwd 100").err);
}

void test_unknown_and_extra_garbage(void) {
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("FOO").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("ARM 1").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("STATUS now").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("STOP x").err);
}

void test_whitespace_tolerance(void) {
  const ParsedLine r = p("  MOVE\t 2  REV   500 ");
  TEST_ASSERT_EQUAL(CmdId::MOVE, r.cmd);
  TEST_ASSERT_EQUAL_UINT8(2, r.motor);
  TEST_ASSERT_EQUAL(Direction::REV, r.dir);
  TEST_ASSERT_EQUAL_UINT32(500, r.duration_ms);
  TEST_ASSERT_EQUAL(CmdId::ARM, p(" ARM ").cmd);
}

void test_blank_line_is_silent(void) {
  TEST_ASSERT_EQUAL(CmdId::NONE, p("").cmd);
  TEST_ASSERT_EQUAL(CmdId::NONE, p("   ").cmd);
}

void test_leading_zero_numbers_are_decimal(void) {
  const ParsedLine r = p("MOVE 02 FWD 0001");
  TEST_ASSERT_EQUAL(CmdId::MOVE, r.cmd);
  TEST_ASSERT_EQUAL_UINT8(2, r.motor);
  TEST_ASSERT_EQUAL_UINT32(1, r.duration_ms);
}

void test_error_lines_never_yield_a_command(void) {
  // Executor acts only when err == NONE && cmd != NONE: errors must not
  // implicitly start, stop or re-target anything.
  const ParsedLine a = p("MOVE 5 FWD 100");
  TEST_ASSERT_EQUAL(CmdId::NONE, a.cmd);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, a.err);
  const ParsedLine b = p("MOVE 1 FWD 100 extra");
  TEST_ASSERT_EQUAL(CmdId::NONE, b.cmd);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, b.err);
}

void test_cr_inside_line_is_garbage(void) {
  // LineReader strips only one trailing CR; an embedded CR is junk.
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("AR\rM").err);
}

void test_imu_valid_channels(void) {
  // Channels are 0-based mux ports, unlike 1-based motors.
  for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
    char line[8];
    snprintf(line, sizeof(line), "IMU %u", static_cast<unsigned>(ch));
    const ParsedLine r = p(line);
    TEST_ASSERT_EQUAL(CmdId::IMU, r.cmd);
    TEST_ASSERT_EQUAL(ParseErr::NONE, r.err);
    TEST_ASSERT_EQUAL_UINT8(ch, r.channel);
  }
}

void test_imu_range_rejected(void) {
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("IMU 4").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("IMU 255").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("IMU 4294967296").err);   // 2^32
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("IMU 99999999999").err);  // 11 digits
  // Errors never yield a command or re-target a channel.
  TEST_ASSERT_EQUAL(CmdId::NONE, p("IMU 4").cmd);
  TEST_ASSERT_EQUAL_UINT8(0, p("IMU 4").channel);
}

void test_imu_syntax_rejected(void) {
  // Missing, malformed, signed, duplicated or trailing arguments.
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU x").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU -1").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU +1").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU 1 2").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU 1 FWD").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMU 1.0").err);
  // Case-sensitive like every other command.
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("imu 1").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("Imu 1").err);
}

void test_imu_whitespace_and_leading_zeros(void) {
  const ParsedLine a = p("  IMU\t 2 ");
  TEST_ASSERT_EQUAL(CmdId::IMU, a.cmd);
  TEST_ASSERT_EQUAL_UINT8(2, a.channel);
  const ParsedLine b = p("IMU 02");
  TEST_ASSERT_EQUAL(CmdId::IMU, b.cmd);
  TEST_ASSERT_EQUAL_UINT8(2, b.channel);
}

void test_stream_disable_and_upper_rate_boundary(void) {
  const auto off = p("STREAM 0");
  TEST_ASSERT_EQUAL(CmdId::STREAM, off.cmd);
  TEST_ASSERT_EQUAL_UINT8(0, off.stream_hz);
  const auto max = p("STREAM 20");
  TEST_ASSERT_EQUAL(CmdId::STREAM, max.cmd);
  TEST_ASSERT_EQUAL_UINT8(20, max.stream_hz);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("STREAM 21").err);
  TEST_ASSERT_EQUAL(ParseErr::RANGE, p("STREAM 42949672960").err);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("STREAM -1").err);
}

void test_aggregate_query_rejects_extra_arguments(void) {
  TEST_ASSERT_EQUAL(CmdId::IMUALL, p("IMUALL").cmd);
  TEST_ASSERT_EQUAL(ParseErr::SYNTAX, p("IMUALL 0").err);
  TEST_ASSERT_EQUAL(CmdId::NONE, p("IMUALL 0").cmd);
}

int run_all(void) {
  UNITY_BEGIN();
  RUN_TEST(test_single_commands);
  RUN_TEST(test_move_valid_boundaries);
  RUN_TEST(test_move_custom_max_duration);
  RUN_TEST(test_move_range_rejected);
  RUN_TEST(test_move_syntax_rejected);
  RUN_TEST(test_case_sensitive_uppercase);
  RUN_TEST(test_unknown_and_extra_garbage);
  RUN_TEST(test_whitespace_tolerance);
  RUN_TEST(test_blank_line_is_silent);
  RUN_TEST(test_leading_zero_numbers_are_decimal);
  RUN_TEST(test_error_lines_never_yield_a_command);
  RUN_TEST(test_cr_inside_line_is_garbage);
  RUN_TEST(test_imu_valid_channels);
  RUN_TEST(test_imu_range_rejected);
  RUN_TEST(test_imu_syntax_rejected);
  RUN_TEST(test_imu_whitespace_and_leading_zeros);
  RUN_TEST(test_stream_disable_and_upper_rate_boundary);
  RUN_TEST(test_aggregate_query_rejects_extra_arguments);
  return UNITY_END();
}

#ifdef ARDUINO
void setup() { (void)run_all(); }
void loop() {}
#else
int main(void) { return run_all(); }
#endif
