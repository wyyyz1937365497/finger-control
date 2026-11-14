#pragma once
// Pure-C++ IMU query protocol helpers: snapshot layout, 14-byte MPU burst
// decode, freshness classification and reply formatting. No Arduino, no
// allocation, so the native tests exercise everything; only the timestamp
// source (esp_timer_get_time) stays in the firmware layer.
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "config.h"

// Last-error reason of one channel. Reported verbatim in ERR IMU replies.
enum class ImuErr : uint8_t {
  NONE = 0,        // last transaction succeeded
  NO_SAMPLE = 1,   // channel polled, but no sample stored yet
  BUS_TIMEOUT = 2, // I2C transaction failed (NACK, lost arbitration, timeout)
  WRONG_ID = 3,    // WHO_AM_I mismatch: wrong or unsupported device
  INIT = 4,        // configuration stage failed after a good WHO_AM_I
};

// Fixed-size, trivially copyable per-channel snapshot. The main loop copies
// one under a short spinlock; the numbers are meaningful only when valid.
// No channel->joint assumption lives anywhere in this type: channel 0..3 are
// TCA9548A channel indices, nothing else.
struct ImuSnapshot {
  uint32_t seq = 0;   // increments on every stored sample OR failed read
  int64_t t_us = 0;   // esp_timer_get_time() taken at read completion
  bool valid = false; // false: never trust or send the numbers below
  ImuErr error = ImuErr::NO_SAMPLE;
  float accel_mps2[3] = {0, 0, 0};  // SI: m/s^2
  float gyro_rad_s[3] = {0, 0, 0};  // SI: rad/s
  float temp_c = 0.0f;
};

namespace imu_codec {

// Why a query cannot return data right now. NOT_STARTED / STALE are derived
// at query time from the caller's own state; the others come from storage.
enum class QueryState : uint8_t {
  OK,
  NOT_STARTED,  // acquisition task not running (or never created)
  NO_DATA,      // task running, channel not sampled yet
  STALE,        // newest sample older than the freshness threshold
  INIT_FAILED,  // channel failed its one-shot init (err = init error)
  READ_FAILED,  // newest sample was a failed read (err = read error)
};

struct QueryVerdict {
  QueryState state;
  ImuErr err;  // meaningful for INIT_FAILED / READ_FAILED
};

// Classification, in order: task not started -> NOT_STARTED; channel failed
// its one-shot init -> INIT_FAILED(init_err); no sample ever stored
// (seq == 0) -> NO_DATA; newest sample older than stale_us -> STALE; newest
// sample flagged invalid -> READ_FAILED(error); otherwise OK. A sample
// exactly stale_us old is still OK. Ages use 64-bit microsecond timestamps:
// esp_timer is monotonic, so there is no rollover to guard against.
inline QueryVerdict classify(bool task_started, bool channel_ready,
                             ImuErr init_err, const ImuSnapshot& s,
                             int64_t now_us, uint64_t stale_us) {
  if (!task_started) return {QueryState::NOT_STARTED, ImuErr::NO_SAMPLE};
  if (!channel_ready) return {QueryState::INIT_FAILED, init_err};
  if (s.seq == 0) return {QueryState::NO_DATA, ImuErr::NO_SAMPLE};
  const int64_t age = now_us > s.t_us ? now_us - s.t_us : 0;
  if (static_cast<uint64_t>(age) > stale_us) {
    return {QueryState::STALE, s.error};
  }
  if (!s.valid) return {QueryState::READ_FAILED, s.error};
  return {QueryState::OK, ImuErr::NONE};
}

// Decode one 14-byte MPU burst (0x3B..0x48): accel XYZ, temp, gyro XYZ.
// Configured ranges are +/-4g / +/-500dps. WHO selects the datasheet
// temperature conversion: MPU6050 (0x68) versus MPU6500/9250 (0x70/0x71).
inline void decode(const uint8_t raw[14], uint8_t who, float accel_mps2[3],
                   float gyro_rad_s[3], float& temp_c) {
  const auto s16 = [](int hi, int lo) {
    return static_cast<int16_t>((static_cast<uint16_t>(hi) << 8) | lo);
  };
  for (int i = 0; i < 3; ++i) {
    const float g = static_cast<float>(s16(raw[2 * i], raw[2 * i + 1])) /
                    cfg::IMU_ACCEL_LSB_PER_G;
    accel_mps2[i] = g * cfg::IMU_G_MPS2;
  }
  const bool mpu6050 = who == 0x68;
  temp_c = static_cast<float>(s16(raw[6], raw[7])) /
               (mpu6050 ? cfg::IMU_TEMP_LSB_PER_C : cfg::IMU_6500_TEMP_LSB_PER_C) +
           (mpu6050 ? cfg::IMU_TEMP_OFFSET_C : cfg::IMU_6500_TEMP_OFFSET_C);
  for (int i = 0; i < 3; ++i) {
    const float dps = static_cast<float>(s16(raw[8 + 2 * i], raw[9 + 2 * i])) /
                      cfg::IMU_GYRO_LSB_PER_DPS;
    gyro_rad_s[i] = dps * cfg::IMU_DEG_TO_RAD;
  }
}

// Reason token for ERR IMU replies. ImuErr::NO_SAMPLE is reported as
// NO_DATA; anything unknown (impossible) maps to UNKNOWN instead of crashing.
inline const char* error_name(ImuErr e) {
  switch (e) {
    case ImuErr::NONE:
      return "NONE";
    case ImuErr::NO_SAMPLE:
      return "NO_DATA";
    case ImuErr::BUS_TIMEOUT:
      return "BUS_TIMEOUT";
    case ImuErr::WRONG_ID:
      return "WHO_AM_I";
    case ImuErr::INIT:
      return "INIT";
  }
  return "UNKNOWN";
}

// Reason token for the ERR IMU line of a classify() verdict. OK never
// reaches the error path; READ_FAILED / INIT_FAILED carry their enum.
inline const char* state_name(QueryState st, ImuErr e) {
  switch (st) {
    case QueryState::NOT_STARTED:
      return "NOT_STARTED";
    case QueryState::NO_DATA:
      return "NO_DATA";
    case QueryState::STALE:
      return "STALE";
    case QueryState::INIT_FAILED:
    case QueryState::READ_FAILED:
      return error_name(e);
    case QueryState::OK:
      return "NONE";
  }
  return "UNKNOWN";
}

// One-line success reply (no CRLF; the caller appends it):
//   IMU <ch> seq=<n> t_us=<n> age_us=<n> valid=1
//   ax=.. ay=.. az=.. gx=.. gy=.. gz=.. tempC=..
// t_us is the acquisition timestamp (read completion), age_us = now - t_us.
// Returns the full line length, or -1 when it would not fit cap: the caller
// then drops the reply instead of emitting a truncated line.
inline int format_reply(char* out, size_t cap, uint8_t channel,
                        const ImuSnapshot& s, int64_t now_us) {
  const int64_t age_us = now_us > s.t_us ? now_us - s.t_us : 0;
  const int n =
      snprintf(out, cap,
               "IMU %u seq=%lu t_us=%lld age_us=%lld valid=1 "
               "ax=%.3f ay=%.3f az=%.3f gx=%.3f gy=%.3f gz=%.3f tempC=%.2f",
               static_cast<unsigned>(channel),
               static_cast<unsigned long>(s.seq),
               static_cast<long long>(s.t_us), static_cast<long long>(age_us),
               static_cast<double>(s.accel_mps2[0]),
               static_cast<double>(s.accel_mps2[1]),
               static_cast<double>(s.accel_mps2[2]),
               static_cast<double>(s.gyro_rad_s[0]),
               static_cast<double>(s.gyro_rad_s[1]),
               static_cast<double>(s.gyro_rad_s[2]),
               static_cast<double>(s.temp_c));
  if (n < 0 || static_cast<size_t>(n) >= cap) return -1;
  return n;
}

}  // namespace imu_codec
