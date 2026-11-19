// Reusable manual motor test: energize one motor for a requested duration.
//
// Commands (LF or CRLF):
//   M <1-4> <FWD|REV> <ms>   energize one motor for ms, then stop automatically
//   STOP                     all motors off, both STBY low
//   STATUS                   active motor/direction/remaining time
//   HELP
//
// Power is specified by ON TIME, never by a duty value; the drive strength is
// the build-time cfg::PWM_DUTY. Only one motor is active at a time. STBY/IN/PWM
// are off at boot. Guarded by MOTOR_PULSE_TEST_BUILD; selected only by
// [env:motor_pulse_test].

#ifdef MOTOR_PULSE_TEST_BUILD

#include <Arduino.h>
#include <cstdlib>
#include <cstring>

#include "config.h"
#include "line_reader.h"
#include "protocol.h"

#ifndef FINGER_MANUAL_MAX_MS
#define FINGER_MANUAL_MAX_MS 5000
#endif

namespace {

constexpr uint32_t kMaxPulseMs = FINGER_MANUAL_MAX_MS;
constexpr uint8_t kNone = 0;

LineReader g_reader;
uint8_t g_motor = kNone;
Direction g_direction = Direction::FWD;
uint32_t g_started_ms = 0;
uint32_t g_duration_ms = 0;

uint8_t pwmChannel(uint8_t motor) { return static_cast<uint8_t>(motor - 1); }

void stopAll() {
  for (uint8_t m = 1; m <= cfg::NUM_MOTORS; ++m) {
    ledcWrite(pwmChannel(m), 0);
    digitalWrite(cfg::PINS[m - 1].in1, LOW);
    digitalWrite(cfg::PINS[m - 1].in2, LOW);
  }
  for (uint8_t c = 0; c < 2; ++c) digitalWrite(cfg::STBY_PINS[c], LOW);
  g_motor = kNone;
  g_duration_ms = 0;
}

void setupPins() {
  for (uint8_t c = 0; c < 2; ++c) {
    pinMode(cfg::STBY_PINS[c], OUTPUT);
    digitalWrite(cfg::STBY_PINS[c], LOW);
  }
  for (uint8_t m = 0; m < cfg::NUM_MOTORS; ++m) {
    pinMode(cfg::PINS[m].in1, OUTPUT);
    pinMode(cfg::PINS[m].in2, OUTPUT);
    digitalWrite(cfg::PINS[m].in1, LOW);
    digitalWrite(cfg::PINS[m].in2, LOW);
    ledcSetup(pwmChannel(m + 1), cfg::PWM_FREQ_HZ, cfg::PWM_RES_BITS);
    ledcAttachPin(cfg::PINS[m].pwm, pwmChannel(m + 1));
    ledcWrite(pwmChannel(m + 1), 0);
  }
}

void startPulse(uint8_t motor, Direction direction, uint32_t duration_ms) {
  stopAll();
  const bool forward = direction == Direction::FWD;
  digitalWrite(cfg::PINS[motor - 1].in1, forward ? HIGH : LOW);
  digitalWrite(cfg::PINS[motor - 1].in2, forward ? LOW : HIGH);
  digitalWrite(cfg::STBY_PINS[cfg::CHIP_OF[motor - 1]], HIGH);
  ledcWrite(pwmChannel(motor), cfg::PWM_DUTY);
  g_motor = motor;
  g_direction = direction;
  g_started_ms = millis();
  g_duration_ms = duration_ms;
}

uint32_t remainingMs() {
  if (g_motor == kNone) return 0;
  const uint32_t elapsed = millis() - g_started_ms;
  return elapsed >= g_duration_ms ? 0 : g_duration_ms - elapsed;
}

void printStatus() {
  Serial.print("STATUS active=");
  Serial.print(g_motor == kNone ? 0 : g_motor);
  Serial.print(" dir=");
  Serial.print(g_motor == kNone ? "-" : (g_direction == Direction::FWD ? "FWD" : "REV"));
  Serial.print(" remaining_ms=");
  Serial.print(remainingMs());
  Serial.print(" duty=");
  Serial.print(cfg::PWM_DUTY);
  Serial.print("/255 max_ms=");
  Serial.println(kMaxPulseMs);
}

bool parseMs(const char* token, uint32_t& value) {
  if (token == nullptr || *token == '\0') return false;
  char* end = nullptr;
  const unsigned long parsed = strtoul(token, &end, 10);
  if (end == token || *end != '\0' || parsed == 0 || parsed > kMaxPulseMs) return false;
  value = static_cast<uint32_t>(parsed);
  return true;
}

void handleLine(const char* line) {
  char buffer[cfg::SERIAL_LINE_CAPACITY];
  strncpy(buffer, line, sizeof(buffer) - 1);
  buffer[sizeof(buffer) - 1] = '\0';
  char* save = nullptr;
  const char* command = strtok_r(buffer, " \t", &save);
  if (command == nullptr) return;
  if (strcmp(command, "STOP") == 0) {
    stopAll();
    Serial.println("OK STOPPED");
    return;
  }
  if (strcmp(command, "STATUS") == 0) {
    printStatus();
    return;
  }
  if (strcmp(command, "HELP") == 0) {
    Serial.print("M <1-4> <FWD|REV> <ms 1-");
    Serial.print(kMaxPulseMs);
    Serial.println("> | STOP | STATUS | HELP");
    return;
  }
  if (strcmp(command, "M") == 0) {
    const char* motor_token = strtok_r(nullptr, " \t", &save);
    const char* dir_token = strtok_r(nullptr, " \t", &save);
    const char* ms_token = strtok_r(nullptr, " \t", &save);
    char* motor_end = nullptr;
    const long motor = motor_token ? strtol(motor_token, &motor_end, 10) : -1;
    uint32_t duration_ms = 0;
    Direction direction;
    if (motor < 1 || motor > cfg::NUM_MOTORS || !motor_end || *motor_end != '\0'
        || dir_token == nullptr || !parseMs(ms_token, duration_ms)) {
      Serial.println("ERR RANGE");
      return;
    }
    if (strcmp(dir_token, "FWD") == 0) {
      direction = Direction::FWD;
    } else if (strcmp(dir_token, "REV") == 0) {
      direction = Direction::REV;
    } else {
      Serial.println("ERR SYNTAX");
      return;
    }
    startPulse(static_cast<uint8_t>(motor), direction, duration_ms);
    Serial.print("OK M ");
    Serial.print(motor);
    Serial.print(' ');
    Serial.print(direction == Direction::FWD ? "FWD" : "REV");
    Serial.print(' ');
    Serial.println(duration_ms);
    return;
  }
  Serial.println("ERR SYNTAX");
}

}  // namespace

void setup() {
  setupPins();
  Serial.begin(cfg::SERIAL_BAUD);
  Serial.println("MOTOR PULSE TEST: M <1-4> <FWD|REV> <ms>, STOP, STATUS, HELP");
  Serial.print("ON-TIME ONLY; fixed duty ");
  Serial.print(cfg::PWM_DUTY);
  Serial.print("/255; max ");
  Serial.print(kMaxPulseMs);
  Serial.println(" ms per command");
}

void loop() {
  while (Serial.available() > 0) {
    if (g_reader.feed(static_cast<uint8_t>(Serial.read()))) {
      handleLine(g_reader.line());
    }
  }
  if (g_motor != kNone && remainingMs() == 0) {
    const uint8_t finished = g_motor;
    stopAll();
    Serial.print("PULSE DONE ");
    Serial.println(finished);
  }
}

#endif  // MOTOR_PULSE_TEST_BUILD
