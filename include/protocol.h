#pragma once
// Serial parser: HELP / STATUS / ARM / STOP / MOVE / IMU / IMUALL / STREAM.
// Pure C++: fixed-size locals only, no allocation, no Arduino.
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "config.h"

enum class Direction : uint8_t { FWD, REV };
enum class CmdId : uint8_t { NONE, HELP, STATUS, ARM, STOP, MOVE, IMU, IMUALL, STREAM };
enum class ParseErr : uint8_t { NONE, SYNTAX, RANGE };

struct ParsedLine {
  CmdId cmd = CmdId::NONE;
  ParseErr err = ParseErr::NONE;   // != NONE: executor replies ERR and acts no further
  uint8_t motor = 0;               // MOVE only: 1..NUM_MOTORS
  uint8_t channel = 0;             // IMU only: 0..IMU_COUNT-1
  Direction dir = Direction::FWD;  // MOVE only
  uint32_t duration_ms = 0;        // MOVE only
  uint8_t stream_hz = 0;          // STREAM only: 0 disables output
};

namespace detail {

inline bool is_sep(char c) { return c == ' ' || c == '\t'; }

// Strict unsigned decimal: digits only, no sign, no other characters.
// Returns false when malformed. too_big marks a syntactically valid number
// that overflows uint32_t (> 10 digits) so it is rejected as a range error
// instead of wrapping around.
inline bool parse_u32(const char* s, size_t len, uint32_t& out, bool& too_big) {
  out = 0;
  too_big = false;
  if (len == 0) return false;
  for (size_t i = 0; i < len; ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
  }
  if (len > 10) {  // 4294967295 has 10 digits: anything longer overflows
    too_big = true;
    return true;
  }
  uint64_t v = 0;
  for (size_t i = 0; i < len; ++i) v = v * 10 + static_cast<uint64_t>(s[i] - '0');
  if (v > 0xFFFFFFFFull) {
    too_big = true;
    return true;
  }
  out = static_cast<uint32_t>(v);
  return true;
}

}  // namespace detail

// Parse one line without its terminator (trailing CR already stripped by the
// LineReader). Case-sensitive uppercase. Separators: spaces/tabs, any count.
// max_duration_ms bounds MOVE duration; it defaults to MAX_ACTION_MS so the
// serial protocol always follows the configured safety limit.
inline ParsedLine parse_line(const char* s, size_t len,
                             uint32_t max_duration_ms = cfg::MAX_ACTION_MS) {
  ParsedLine out;

  // Tokenize in place; at most 4 tokens, anything more is garbage.
  const char* tok[4];
  size_t tlen[4];
  int n = 0;
  size_t i = 0;
  while (i < len) {
    while (i < len && detail::is_sep(s[i])) ++i;
    if (i >= len) break;
    if (n == 4) {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    tok[n] = s + i;
    while (i < len && !detail::is_sep(s[i])) ++i;
    tlen[n] = i - static_cast<size_t>(tok[n] - s);
    ++n;
  }
  if (n == 0) return out;  // blank line: caller stays silent

  const auto tok_eq = [&](int idx, const char* lit) {
    const size_t l = std::strlen(lit);
    return tlen[idx] == l && std::memcmp(tok[idx], lit, l) == 0;
  };

  if (tok_eq(0, "MOVE")) {
    if (n != 4) {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    uint32_t v = 0;
    bool big = false;
    if (!detail::parse_u32(tok[1], tlen[1], v, big)) {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    if (big || v < 1 || v > cfg::NUM_MOTORS) {
      out.err = ParseErr::RANGE;
      return out;
    }
    out.motor = static_cast<uint8_t>(v);
    if (tok_eq(2, "FWD")) {
      out.dir = Direction::FWD;
    } else if (tok_eq(2, "REV")) {
      out.dir = Direction::REV;
    } else {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    if (!detail::parse_u32(tok[3], tlen[3], v, big)) {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    if (big || v < 1 || v > max_duration_ms) {
      out.err = ParseErr::RANGE;
      return out;
    }
    out.duration_ms = v;
    out.cmd = CmdId::MOVE;
    return out;
  }

  if (tok_eq(0, "IMU") || tok_eq(0, "STREAM")) {
    if (n != 2) {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    uint32_t v = 0;
    bool big = false;
    if (!detail::parse_u32(tok[1], tlen[1], v, big)) {
      out.err = ParseErr::SYNTAX;
      return out;
    }
    const bool stream = tok_eq(0, "STREAM");
    if (big || (stream ? v > cfg::IMU_STREAM_MAX_HZ : v >= cfg::IMU_COUNT)) {
      out.err = ParseErr::RANGE;
      return out;
    }
    if (stream) {
      out.stream_hz = static_cast<uint8_t>(v);
      out.cmd = CmdId::STREAM;
    } else {
      out.channel = static_cast<uint8_t>(v);
      out.cmd = CmdId::IMU;
    }
    return out;
  }

  if (n != 1) {
    out.err = ParseErr::SYNTAX;
    return out;
  }
  if (tok_eq(0, "HELP")) {
    out.cmd = CmdId::HELP;
  } else if (tok_eq(0, "STATUS")) {
    out.cmd = CmdId::STATUS;
  } else if (tok_eq(0, "ARM")) {
    out.cmd = CmdId::ARM;
  } else if (tok_eq(0, "STOP")) {
    out.cmd = CmdId::STOP;
  } else if (tok_eq(0, "IMUALL")) {
    out.cmd = CmdId::IMUALL;
  } else {
    out.err = ParseErr::SYNTAX;  // unknown command
  }
  return out;
}
