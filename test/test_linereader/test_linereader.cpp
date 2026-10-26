#include <unity.h>

#include <cstdint>

#include "config.h"
#include "line_reader.h"

void setUp(void) {}
void tearDown(void) {}

static bool feed_str(LineReader& r, const char* s) {
  bool ready = false;
  for (const char* q = s; *q; ++q) ready = r.feed(static_cast<uint8_t>(*q));
  return ready;
}

void test_plain_lf_line(void) {
  LineReader r;
  TEST_ASSERT_TRUE(feed_str(r, "ARM\n"));
  TEST_ASSERT_EQUAL_STRING("ARM", r.line());
  TEST_ASSERT_EQUAL_UINT32(3, r.length());
}

void test_crlf_line_strips_trailing_cr(void) {
  LineReader r;
  TEST_ASSERT_TRUE(feed_str(r, "STATUS\r\n"));
  TEST_ASSERT_EQUAL_STRING("STATUS", r.line());
  TEST_ASSERT_EQUAL_UINT32(6, r.length());
}

void test_empty_line(void) {
  LineReader r;
  TEST_ASSERT_TRUE(feed_str(r, "\n"));
  TEST_ASSERT_EQUAL_UINT32(0, r.length());
  TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(r.line()[0]));
}

void test_line_with_spaces_preserved_for_parser(void) {
  LineReader r;
  TEST_ASSERT_TRUE(feed_str(r, "   ARM  \n"));
  TEST_ASSERT_EQUAL_STRING("   ARM  ", r.line());
  TEST_ASSERT_EQUAL_UINT32(8, r.length());
}

void test_max_length_line_accepted(void) {
  LineReader r;
  for (size_t i = 0; i < cfg::SERIAL_LINE_CAPACITY - 1; ++i) {
    TEST_ASSERT_FALSE(r.feed(static_cast<uint8_t>('M')));
  }
  TEST_ASSERT_TRUE(r.feed(static_cast<uint8_t>('\n')));
  TEST_ASSERT_EQUAL_UINT32(cfg::SERIAL_LINE_CAPACITY - 1, r.length());
}

void test_overlong_line_dropped_until_newline(void) {
  LineReader r;
  // One content byte beyond capacity switches to discard mode.
  for (size_t i = 0; i < cfg::SERIAL_LINE_CAPACITY; ++i) {
    TEST_ASSERT_FALSE(r.feed(static_cast<uint8_t>('A')));
  }
  TEST_ASSERT_FALSE(r.feed(static_cast<uint8_t>('B')));  // still discarding
  TEST_ASSERT_FALSE(r.feed(static_cast<uint8_t>('C')));
  TEST_ASSERT_FALSE(r.feed(static_cast<uint8_t>('\n')));  // dropped silently
  // Reader is usable again for the next line.
  TEST_ASSERT_TRUE(feed_str(r, "STOP\n"));
  TEST_ASSERT_EQUAL_STRING("STOP", r.line());
  TEST_ASSERT_EQUAL_UINT32(4, r.length());
}

void test_reset_clears_partial_line(void) {
  LineReader r;
  (void)feed_str(r, "AR");
  r.reset();
  TEST_ASSERT_TRUE(feed_str(r, "ARM\n"));
  TEST_ASSERT_EQUAL_STRING("ARM", r.line());
}

void test_lf_flushes_even_after_binary_garbage(void) {
  LineReader r;
  TEST_ASSERT_FALSE(r.feed(0x00));
  TEST_ASSERT_FALSE(r.feed(0xFF));
  TEST_ASSERT_FALSE(r.feed(static_cast<uint8_t>('\t')));
  TEST_ASSERT_TRUE(r.feed(static_cast<uint8_t>('\n')));
  TEST_ASSERT_EQUAL_UINT32(3, r.length());  // parser then treats it as junk
}

void test_shorter_second_command_has_no_previous_suffix(void) {
  LineReader r;
  (void)feed_str(r, "STATUS\n");
  TEST_ASSERT_EQUAL_STRING("STATUS", r.line());
  (void)feed_str(r, "ARM\n");
  TEST_ASSERT_EQUAL_STRING("ARM", r.line());
}

int run_all(void) {
  UNITY_BEGIN();
  RUN_TEST(test_plain_lf_line);
  RUN_TEST(test_crlf_line_strips_trailing_cr);
  RUN_TEST(test_empty_line);
  RUN_TEST(test_line_with_spaces_preserved_for_parser);
  RUN_TEST(test_max_length_line_accepted);
  RUN_TEST(test_overlong_line_dropped_until_newline);
  RUN_TEST(test_reset_clears_partial_line);
  RUN_TEST(test_lf_flushes_even_after_binary_garbage);
  RUN_TEST(test_shorter_second_command_has_no_previous_suffix);
  return UNITY_END();
}

#ifdef ARDUINO
void setup() { (void)run_all(); }
void loop() {}
#else
int main(void) { return run_all(); }
#endif
