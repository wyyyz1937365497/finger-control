#include <unity.h>

#include <cstdint>
#include <cstring>

#include "imu_codec.h"

void setUp(void) {}
void tearDown(void) {}

// ---- decode: 14-byte big-endian signed burst -> SI values ----------------

void test_decode_zero_burst_is_zero(void) {
  const uint8_t raw[14] = {0};
  float a[3] = {1, 1, 1};
  float g[3] = {1, 1, 1};
  float t = 0;
  imu_codec::decode(raw, 0x68, a, g, t);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 36.53f, t);  // raw 0 -> offset only
}

void test_decode_positive_scales(void) {
  // accel x = +256 -> 256/8192 g = 0.03125 g -> 0.30646 m/s^2
  // accel z = +8192 -> exactly 1 g -> 9.80665 m/s^2
  // temp    = +340 -> 1 degC above offset -> 37.53
  // gyro z  = +655 -> 10.0 deg/s -> 0.174533 rad/s
  const uint8_t raw[14] = {
      0x01, 0x00,  // accel x:  256
      0x00, 0x00,  // accel y:    0
      0x20, 0x00,  // accel z: 8192
      0x01, 0x54,  // temp:    340
      0x00, 0x00,  // gyro x:    0
      0x00, 0x00,  // gyro y:    0
      0x02, 0x8F,  // gyro z:  655
  };
  float a[3], g[3], t;
  imu_codec::decode(raw, 0x68, a, g, t);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.30646f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, a[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 9.80665f, a[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 37.53f, t);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.174532925f, g[2]);
}

void test_decode_negative_and_full_scale(void) {
  // -1 is a strict sign check; full-scale -32768 -> -4 g -> -39.2266 m/s^2
  // and gyro -32768 / 65.5 -> -500.2748 deg/s -> -8.73144 rad/s.
  const uint8_t raw[14] = {
      0xFF, 0xFF,  // accel x:   -1
      0x80, 0x00,  // accel y: -32768
      0x00, 0x00,  // accel z:    0
      0xFF, 0x4C,  // temp:    -180 -> 36.53 - 180/340 degC
      0x80, 0x00,  // gyro x: -32768
      0xFF, 0xFF,  // gyro y:    -1
      0x00, 0x00,  // gyro z:     0
  };
  float a[3], g[3], t;
  imu_codec::decode(raw, 0x68, a, g, t);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -9.80665f / 8192.0f, a[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -39.2266f, a[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, a[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -8.731443f, g[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -1.0f / 65.5f * 0.0174532925f, g[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 36.53f - 180.0f / 340.0f, t);
}

void test_decode_6500_and_9250_temperature(void) {
  uint8_t raw[14] = {};
  raw[6] = 0x0D; raw[7] = 0x0B;  // +3339, about +10 C from the 21 C origin
  float a[3], g[3], t;
  imu_codec::decode(raw, 0x70, a, g, t);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 31.0f, t);
  imu_codec::decode(raw, 0x71, a, g, t);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 31.0f, t);
  raw[6] = 0xF2; raw[7] = 0xF5;  // -3339
  imu_codec::decode(raw, 0x70, a, g, t);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 11.0f, t);
}

// ---- classify: freshness / validity of one channel -----------------------

static ImuSnapshot fresh_valid(uint32_t seq, int64_t t_us) {
  ImuSnapshot s;
  s.seq = seq;
  s.t_us = t_us;
  s.valid = true;
  s.error = ImuErr::NONE;
  return s;
}

void test_classify_task_not_started(void) {
  const ImuSnapshot s = fresh_valid(5, 1000);
  const auto v = imu_codec::classify(false, true, ImuErr::NONE, s, 2000, 50);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::NOT_STARTED, v.state);
}

void test_classify_init_failed_reports_init_error(void) {
  const ImuSnapshot s = fresh_valid(5, 1000);
  const auto v = imu_codec::classify(true, false, ImuErr::WRONG_ID, s, 2000, 50);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::INIT_FAILED, v.state);
  TEST_ASSERT_EQUAL(ImuErr::WRONG_ID, v.err);
}

void test_classify_no_data_before_first_sample(void) {
  ImuSnapshot s;  // seq 0: nothing stored yet
  const auto v = imu_codec::classify(true, true, ImuErr::NONE, s, 2000, 50);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::NO_DATA, v.state);
}

void test_classify_fresh_valid(void) {
  const ImuSnapshot s = fresh_valid(7, 100000);
  const auto v =
      imu_codec::classify(true, true, ImuErr::NONE, s, 100100, 50000);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::OK, v.state);
}

void test_classify_stale_boundary(void) {
  const ImuSnapshot s = fresh_valid(7, 0);
  // Exactly at the threshold: still OK; one microsecond past: STALE.
  const auto ok = imu_codec::classify(true, true, ImuErr::NONE, s, 50000, 50000);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::OK, ok.state);
  const auto stale =
      imu_codec::classify(true, true, ImuErr::NONE, s, 50001, 50000);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::STALE, stale.state);
}

void test_classify_read_failed_keeps_reason(void) {
  ImuSnapshot s = fresh_valid(9, 100000);
  s.valid = false;
  s.error = ImuErr::BUS_TIMEOUT;
  const auto v = imu_codec::classify(true, true, ImuErr::NONE, s, 101000, 50000);
  TEST_ASSERT_EQUAL(imu_codec::QueryState::READ_FAILED, v.state);
  TEST_ASSERT_EQUAL(ImuErr::BUS_TIMEOUT, v.err);
}

void test_error_names(void) {
  TEST_ASSERT_EQUAL_STRING("NO_DATA", imu_codec::error_name(ImuErr::NO_SAMPLE));
  TEST_ASSERT_EQUAL_STRING("BUS_TIMEOUT", imu_codec::error_name(ImuErr::BUS_TIMEOUT));
  TEST_ASSERT_EQUAL_STRING("WHO_AM_I", imu_codec::error_name(ImuErr::WRONG_ID));
  TEST_ASSERT_EQUAL_STRING("INIT", imu_codec::error_name(ImuErr::INIT));
}

void test_state_names_for_err_line(void) {
  TEST_ASSERT_EQUAL_STRING("NOT_STARTED", imu_codec::state_name(
      imu_codec::QueryState::NOT_STARTED, ImuErr::NO_SAMPLE));
  TEST_ASSERT_EQUAL_STRING("NO_DATA", imu_codec::state_name(
      imu_codec::QueryState::NO_DATA, ImuErr::NO_SAMPLE));
  TEST_ASSERT_EQUAL_STRING("STALE", imu_codec::state_name(
      imu_codec::QueryState::STALE, ImuErr::NONE));
  TEST_ASSERT_EQUAL_STRING("WHO_AM_I", imu_codec::state_name(
      imu_codec::QueryState::INIT_FAILED, ImuErr::WRONG_ID));
  TEST_ASSERT_EQUAL_STRING("BUS_TIMEOUT", imu_codec::state_name(
      imu_codec::QueryState::READ_FAILED, ImuErr::BUS_TIMEOUT));
}

// ---- format_reply: single-line success reply -----------------------------

void test_format_reply_shape(void) {
  const ImuSnapshot s = fresh_valid(42, 1000000);
  char buf[256];
  const int n = imu_codec::format_reply(buf, sizeof(buf), 2, s, 1000234);
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_LESS_THAN_size_t(sizeof(buf), static_cast<size_t>(n) + 1);
  // Header fields: "IMU 2 seq=42 t_us=1000000 age_us=234 valid=1" (44 chars).
  TEST_ASSERT_EQUAL_STRING_LEN(
      "IMU 2 seq=42 t_us=1000000 age_us=234 valid=1", buf, 44);
  // SI fields present, in order, after the header.
  TEST_ASSERT_NOT_NULL(strstr(buf, "ax="));
  TEST_ASSERT_NOT_NULL(strstr(buf, "gz="));
  TEST_ASSERT_NOT_NULL(strstr(buf, "tempC="));
}

void test_format_reply_truncated_is_rejected(void) {
  const ImuSnapshot s = fresh_valid(1, 1000);
  char small[40];
  TEST_ASSERT_EQUAL(-1, imu_codec::format_reply(small, sizeof(small), 0, s, 1000));
}

void test_format_reply_age_never_negative(void) {
  const ImuSnapshot s = fresh_valid(1, 5000);
  char buf[256];
  const int n = imu_codec::format_reply(buf, sizeof(buf), 0, s, 4000);
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_NOT_NULL(strstr(buf, "age_us=0"));
}

int run_all(void) {
  UNITY_BEGIN();
  RUN_TEST(test_decode_zero_burst_is_zero);
  RUN_TEST(test_decode_positive_scales);
  RUN_TEST(test_decode_negative_and_full_scale);
  RUN_TEST(test_decode_6500_and_9250_temperature);
  RUN_TEST(test_classify_task_not_started);
  RUN_TEST(test_classify_init_failed_reports_init_error);
  RUN_TEST(test_classify_no_data_before_first_sample);
  RUN_TEST(test_classify_fresh_valid);
  RUN_TEST(test_classify_stale_boundary);
  RUN_TEST(test_classify_read_failed_keeps_reason);
  RUN_TEST(test_error_names);
  RUN_TEST(test_state_names_for_err_line);
  RUN_TEST(test_format_reply_shape);
  RUN_TEST(test_format_reply_truncated_is_rejected);
  RUN_TEST(test_format_reply_age_never_negative);
  return UNITY_END();
}

#ifdef ARDUINO
void setup() { (void)run_all(); }
void loop() {}
#else
int main(void) { return run_all(); }
#endif
