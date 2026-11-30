#pragma once
// Board UTC clock: one NTP sync per boot, then a frozen Unix-minus-monotonic
// offset.
//
// The firmware syncs UTC from SNTP (cfg::NTP_SERVERS) exactly once per boot.
// The notification callback captures the pair (server Unix time,
// esp_timer_get_time()) and stores `unix - monotonic`; every timestamp the
// firmware emits is `offset + mono_us`, so the clock never steps and never
// re-syncs. SNTP is stopped once the offset is frozen.
//
// There is deliberately no uptime or arrival-time fallback: until the first
// sync valid() is false, so IMU and motor-state publishing is suppressed and
// arming is refused. The offset drifts with the crystal (tens of ppm); the
// 150 ms command-age window is sized for a session of a few hours.
#include <cstdint>

namespace board_clock {

// Start SNTP with cfg::NTP_SERVERS. Idempotent; safe to call on every WiFi
// reconnect until the first sync.
void startNtp(uint32_t now_ms);

// Call every loop iteration. Restarts SNTP while the first sync is pending and
// stops it once the offset is frozen. Returns true exactly once, on the
// transition to a valid clock.
bool poll(uint32_t now_ms);

// False until the first successful NTP sync.
bool valid();

// Frozen Unix time [us] of a monotonic esp_timer timestamp; 0 when invalid.
int64_t unixFromMonoUs(int64_t mono_us);

// Frozen Unix time [us] now; 0 when invalid.
int64_t nowUnixUs();

}  // namespace board_clock
