#include <Arduino.h>

#include <cstdio>
#include <cstring>

#include <esp_timer.h>

#include "config.h"
#include "driver_iface.h"
#include "imu_array.h"
#include "imu_codec.h"
#include "line_reader.h"
#include "motion_core.h"
#include "protocol.h"
#include "tb6612_driver.h"

namespace {

class EspClock : public IClock {
 public:
  uint32_t millis() const override { return ::millis(); }
};

Tb6612Driver g_driver;
EspClock g_clock;
MotionCore g_motion;
LineReader g_reader;
uint8_t g_stream_hz = 0;
uint32_t g_next_stream_ms = 0;

// Every reply is staged here and transmitted only if the UART can accept it
// whole in one shot. That keeps Serial output non-blocking: when the host
// stops reading, replies (pure diagnostics) are dropped instead of delaying
// the timed stop. No partial replies are ever emitted.
constexpr size_t kOutMax = 640;
char g_out[kOutMax];

// Bytes read from the UART per loop() iteration; between batches the loop
// re-enters and g_motion.tick() runs, so a serial flood cannot starve it.
constexpr int kRxBytesPerLoop = 32;

void send_reply(size_t len) {
  if (len == 0 || len >= kOutMax) return;  // truncated: drop, never split
  if (Serial.availableForWrite() < static_cast<int>(len)) return;
  Serial.write(reinterpret_cast<const uint8_t*>(g_out), len);
}

void send_text(const char* s) {
  snprintf(g_out, kOutMax, "%s", s);
  send_reply(strlen(s));
}

void print_help() {
  const int len = snprintf(g_out, kOutMax,
                           "Commands (newline or CRLF terminated, uppercase)\r\n"
                           "  HELP\r\n"
                           "  STATUS\r\n"
                           "  ARM\r\n"
                           "  STOP\r\n"
                           "  MOVE <motor 1-%u> <FWD|REV> <ms 1-%lu>\r\n"
                           "  IMU <imu 0-%u>\r\n"
                           "  IMUALL\r\n"
                           "  STREAM <hz 0-20>\r\n",
                           static_cast<unsigned>(cfg::NUM_MOTORS),
                           static_cast<unsigned long>(cfg::MAX_ACTION_MS),
                           static_cast<unsigned>(cfg::IMU_COUNT - 1));
  if (len > 0) send_reply(static_cast<size_t>(len));
}

void print_status() {
  const char* dir = "-";
  if (g_motion.active()) {
    dir = g_motion.active_dir() == Direction::FWD ? "FWD" : "REV";
  }
  const int len = snprintf(g_out, kOutMax,
                           "STATUS armed=%u active=%u dir=%s remaining_ms=%lu "
                           "invert=%u,%u,%u,%u duty=%u/255 imu=tca9548a max_ms=%lu stream_max_hz=%u\r\n",
                           static_cast<unsigned>(g_motion.armed()),
                           static_cast<unsigned>(g_motion.active_motor()), dir,
                           static_cast<unsigned long>(g_motion.remaining_ms()),
                           static_cast<unsigned>(cfg::INVERT_DIRECTION[0]),
                           static_cast<unsigned>(cfg::INVERT_DIRECTION[1]),
                           static_cast<unsigned>(cfg::INVERT_DIRECTION[2]),
                           static_cast<unsigned>(cfg::INVERT_DIRECTION[3]),
                           static_cast<unsigned>(cfg::PWM_DUTY),
                           static_cast<unsigned long>(cfg::MAX_ACTION_MS),
                           static_cast<unsigned>(cfg::IMU_STREAM_MAX_HZ));
  if (len > 0) send_reply(static_cast<size_t>(len));
}

// IMU channel query: classify the latest snapshot and answer in one line.
// No automatic streaming, no retries: whatever the acquisition task last
// stored is what gets reported. Missing/stale/invalid data is answered with
// ERR + reason, never with old numbers dressed up as valid. The parser has
// already range-checked the channel.
void print_imu(uint8_t channel) {
  ImuSnapshot snap;  // zeroed defaults until the channel has been polled
  g_imu.snapshot(channel, snap);  // short spinlock copy, no I2C, no wait
  const auto v =
      imu_codec::classify(g_imu.started(), g_imu.channelReady(channel),
                          g_imu.initError(channel), snap, esp_timer_get_time(),
                          cfg::IMU_STALE_US);
  if (v.state == imu_codec::QueryState::OK) {
    const int len =
        imu_codec::format_reply(g_out, kOutMax - 2, channel, snap,
                                esp_timer_get_time());
    if (len > 0) {
      g_out[len] = '\r';
      g_out[len + 1] = '\n';
      send_reply(static_cast<size_t>(len) + 2);
    }
    return;
  }
  const int len = snprintf(g_out, kOutMax, "ERR IMU %u %s\r\n",
                           static_cast<unsigned>(channel),
                           imu_codec::state_name(v.state, v.err));
  if (len > 0) send_reply(static_cast<size_t>(len));
}

void print_sweep() {
  const int64_t now = esp_timer_get_time();
  int n = snprintf(g_out, kOutMax, "IMUALL t=%lld", static_cast<long long>(now));
  if (n < 0 || static_cast<size_t>(n) >= kOutMax) return;
  size_t used = static_cast<size_t>(n);
  for (uint8_t ch = 0; ch < cfg::IMU_COUNT; ++ch) {
    ImuSnapshot s;
    g_imu.snapshot(ch, s);
    const auto verdict = imu_codec::classify(g_imu.started(), g_imu.channelReady(ch),
                                            g_imu.initError(ch), s, now, cfg::IMU_STALE_US);
    if (verdict.state != imu_codec::QueryState::OK) {
      n = snprintf(g_out + used, kOutMax - used, ";c%u=none", ch);
    } else {
      n = snprintf(g_out + used, kOutMax - used,
                   ";c%u=%lu,%lld,1,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f",
                   ch, static_cast<unsigned long>(s.seq), static_cast<long long>(s.t_us),
                   s.accel_mps2[0], s.accel_mps2[1], s.accel_mps2[2],
                   s.gyro_rad_s[0], s.gyro_rad_s[1], s.gyro_rad_s[2]);
    }
    if (n < 0 || static_cast<size_t>(n) >= kOutMax - used) return;
    used += static_cast<size_t>(n);
  }
  if (used + 2 >= kOutMax) return;
  g_out[used++] = '\r';
  g_out[used++] = '\n';
  send_reply(used);
}

void handle_line(const char* line, size_t len) {
  const ParsedLine p = parse_line(line, len);
  if (p.err == ParseErr::SYNTAX) {
    send_text("ERR SYNTAX\r\n");
    return;
  }
  if (p.err == ParseErr::RANGE) {
    send_text("ERR RANGE\r\n");
    return;
  }
  switch (p.cmd) {
    case CmdId::NONE:
      return;  // blank line: stay silent
    case CmdId::HELP:
      print_help();
      return;
    case CmdId::STATUS:
      print_status();
      return;
    case CmdId::IMU:
      print_imu(p.channel);
      return;
    case CmdId::IMUALL:
      print_sweep();
      return;
    case CmdId::STREAM: {
      g_stream_hz = p.stream_hz;
      g_next_stream_ms = millis();
      const int n = snprintf(g_out, kOutMax, "OK STREAM %u\r\n", g_stream_hz);
      if (n > 0) send_reply(static_cast<size_t>(n));
      return;
    }
    case CmdId::ARM:
      g_motion.arm();  // latch only, never touches the driver
      send_text("OK ARMED\r\n");
      return;
    case CmdId::STOP:
      g_motion.stopAll();
      send_text("OK STOPPED\r\n");
      return;
    case CmdId::MOVE: {
      const StartResult r = g_motion.start(p.motor, p.dir, p.duration_ms);
      if (r == StartResult::STARTED) {
        const int len =
            snprintf(g_out, kOutMax, "OK MOVE %u %s %lu\r\n",
                     static_cast<unsigned>(p.motor),
                     p.dir == Direction::FWD ? "FWD" : "REV",
                     static_cast<unsigned long>(p.duration_ms));
        if (len > 0) send_reply(static_cast<size_t>(len));
      } else if (r == StartResult::ERR_DISARMED) {
        send_text("ERR DISARMED\r\n");
      } else if (r == StartResult::ERR_BUSY) {
        send_text("ERR BUSY\r\n");
      } else {
        send_text("ERR RANGE\r\n");
      }
      return;
    }
  }
}

}  // namespace

void setup() {
  // Safety first: both STBY low, IN low, PWM 0 before anything else happens.
  g_driver.begin();
  // Configure the TX ring before begin(): Arduino core 2.x cannot resize a
  // running UART. Whole replies fit without blocking on transmission.
  Serial.setTxBufferSize(1024);
  Serial.begin(cfg::SERIAL_BAUD);
  g_motion.begin(g_driver, g_clock);
  // Hardware I2C/TCA is confined to core 0, independent of timed motor stops.
  // Queries before sensor initialization completes answer NOT_STARTED.
  (void)g_imu.startTask();
  // No startup banner, no self-test: the first output is a reply.
}

void loop() {
  // Timed stop is checked every iteration, before and between serial work:
  // flooding RX or TX can delay replies but never the stop deadline.
  g_motion.tick();

  for (int i = 0; i < kRxBytesPerLoop && Serial.available() > 0; ++i) {
    const int b = Serial.read();
    if (b < 0) break;
    if (g_reader.feed(static_cast<uint8_t>(b))) {
      handle_line(g_reader.line(), g_reader.length());
    }
  }
  const uint32_t now = millis();
  if (g_stream_hz && static_cast<int32_t>(now - g_next_stream_ms) >= 0) {
    g_next_stream_ms = now + 1000 / g_stream_hz;
    print_sweep();
  }
}
