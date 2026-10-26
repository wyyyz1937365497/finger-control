#pragma once
// Fixed-buffer newline assembler for the serial protocol. Pure C++.
// The Arduino loop feeds bytes in bounded batches per iteration, so a serial
// flood cannot starve the motion tick: at most one line is completed per
// delivered byte and the loop re-ticks between batches.
#include <cstddef>
#include <cstdint>

#include "config.h"

class LineReader {
 public:
  // Feed one received byte. Returns true when a complete line is available
  // in line()/length() (content stays valid only until the next feed()).
  // The returned line carries no LF; a single trailing CR is stripped (CRLF).
  bool feed(uint8_t b) {
    if (b == '\n') {
      if (overflow_) {  // overlong line: dropped silently up to here
        overflow_ = false;
        len_ = 0;
        return false;
      }
      ready_len_ = len_;
      if (ready_len_ > 0 && buf_[ready_len_ - 1] == '\r') --ready_len_;
      buf_[ready_len_] = '\0';
      len_ = 0;
      return true;
    }
    if (overflow_) return false;  // keep discarding until the newline
    if (len_ + 1 >= cfg::SERIAL_LINE_CAPACITY) {
      overflow_ = true;
      return false;
    }
    buf_[len_++] = static_cast<char>(b);
    return false;
  }

  // NUL-terminated line; valid after feed() returned true, until next feed().
  const char* line() const { return buf_; }
  size_t length() const { return ready_len_; }

  void reset() {
    len_ = 0;
    ready_len_ = 0;
    overflow_ = false;
    buf_[0] = '\0';
  }

 private:
  char buf_[cfg::SERIAL_LINE_CAPACITY];
  size_t len_ = 0;        // fill position of the line currently arriving
  size_t ready_len_ = 0;  // length of the last delivered line
  bool overflow_ = false;
};
