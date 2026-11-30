#include "clock.h"

#include <sys/time.h>

#include <Arduino.h>
#include <esp_sntp.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>

#include "config.h"

namespace board_clock {
namespace {

// 64-bit state shared between the lwIP/SNTP callback and the control loop.
// A portMUX spinlock avoids depending on 64-bit atomics (no libatomic on the
// ESP32 toolchain) and keeps the pair (offset, valid) consistent.
portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;
int64_t g_offset_us = 0;   // unix - monotonic, frozen at the first sync
bool g_valid = false;
bool g_just_synced = false;

bool g_ntp_started = false;
bool g_ntp_stopped = false;
uint32_t g_last_retry_ms = 0;

// Runs in the lwIP/tcpip thread after the system clock has been set. Keep it
// short and allocation-free: it only freezes the offset of the first sync.
void onSync(struct timeval* tv) {
  if (tv == NULL) return;
  const int64_t unix_us = static_cast<int64_t>(tv->tv_sec) * 1000000LL +
                          static_cast<int64_t>(tv->tv_usec);
  const int64_t mono_us = esp_timer_get_time();
  if (unix_us <= 0) return;  // a pre-1970 answer is not a clock
  portENTER_CRITICAL(&g_lock);
  if (!g_valid) {
    g_offset_us = unix_us - mono_us;
    g_valid = true;
    g_just_synced = true;
  }
  portEXIT_CRITICAL(&g_lock);
}

bool isValid() {
  portENTER_CRITICAL(&g_lock);
  const bool valid = g_valid;
  portEXIT_CRITICAL(&g_lock);
  return valid;
}

}  // namespace

void startNtp(uint32_t now_ms) {
  if (g_ntp_started) return;
  esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
  esp_sntp_set_sync_mode(SNTP_SYNC_MODE_IMMED);
  esp_sntp_set_time_sync_notification_cb(&onSync);
  for (uint8_t i = 0; i < cfg::NTP_SERVER_COUNT; ++i) {
    if (cfg::NTP_SERVERS[i][0] == '\0') continue;
    esp_sntp_setservername(i, cfg::NTP_SERVERS[i]);
  }
  esp_sntp_init();
  g_ntp_started = true;
  g_last_retry_ms = now_ms;
}

bool poll(uint32_t now_ms) {
  if (!g_ntp_started) return false;
  if (!isValid()) {
    // SNTP retries on its own; this covers "WiFi was not ready at init".
    if (now_ms - g_last_retry_ms >= cfg::NTP_RETRY_MS) {
      g_last_retry_ms = now_ms;
      (void)esp_sntp_restart();
    }
    return false;
  }
  if (!g_ntp_stopped) {
    // One sync per boot: stop SNTP so the frozen offset can never step.
    esp_sntp_stop();
    g_ntp_stopped = true;
  }
  portENTER_CRITICAL(&g_lock);
  const bool just_synced = g_just_synced;
  g_just_synced = false;
  portEXIT_CRITICAL(&g_lock);
  return just_synced;
}

bool valid() { return isValid(); }

int64_t unixFromMonoUs(int64_t mono_us) {
  portENTER_CRITICAL(&g_lock);
  const bool valid = g_valid;
  const int64_t offset_us = g_offset_us;
  portEXIT_CRITICAL(&g_lock);
  if (!valid) return 0;
  return offset_us + mono_us;
}

int64_t nowUnixUs() { return unixFromMonoUs(esp_timer_get_time()); }

}  // namespace board_clock
