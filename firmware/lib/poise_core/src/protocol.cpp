#include "protocol.h"

#include <stdlib.h>
#include <string.h>

#include "joint.h"

namespace poise {

namespace {

const char* skipSpaces(const char* p) {
  while (*p == ' ' || *p == '\t') ++p;
  return p;
}

// Matches a keyword followed by end of string or whitespace.
bool keyword(const char*& p, const char* word) {
  const size_t n = strlen(word);
  if (strncmp(p, word, n) != 0) return false;
  const char next = p[n];
  if (next != '\0' && next != ' ' && next != '\t') return false;
  p = skipSpaces(p + n);
  return true;
}

bool atEnd(const char* p) { return *skipSpaces(p) == '\0'; }

}  // namespace

Command parseCommand(const char* line) {
  Command c;
  if (line == nullptr) return c;
  const char* p = skipSpaces(line);
  char* end = nullptr;

  if (keyword(p, "PING")) {
    if (atEnd(p)) c.type = CommandType::Ping;
  } else if (keyword(p, "STATUS")) {
    if (atEnd(p)) c.type = CommandType::Status;
  } else if (keyword(p, "TARE")) {
    if (atEnd(p)) c.type = CommandType::Tare;
  } else if (keyword(p, "STATE")) {
    if (atEnd(p)) c.type = CommandType::State;
  } else if (keyword(p, "HOME")) {
    if (atEnd(p)) c.type = CommandType::Home;
  } else if (keyword(p, "STOP")) {
    if (atEnd(p)) c.type = CommandType::Stop;
  } else if (keyword(p, "CAL")) {
    const float v = strtof(p, &end);
    if (end != p && atEnd(end) && v == v && v > 0.0f && v < 1.0e6f) {
      c.type = CommandType::Calibrate;
      c.value = v;
    }
  } else if (keyword(p, "POS")) {
    const long j = strtol(p, &end, 10);
    // Joint 0 is the rail, in metres; the rest are rotary joints in radians.
    if (end == p || j < 0 || j >= kNumJoints) return c;
    p = end;
    const float v = strtof(p, &end);
    const float lim = (j == 0) ? 2.0f : 100.0f;
    if (end == p || !atEnd(end) || v != v || v < -lim || v > lim) return c;
    c.type = CommandType::Position;
    c.joint = static_cast<uint8_t>(j);
    c.value = v;
  } else if (keyword(p, "EN")) {
    const long v = strtol(p, &end, 10);
    if (end != p && atEnd(end) && (v == 0 || v == 1)) {
      c.type = CommandType::Enable;
      c.value = static_cast<float>(v);
    }
  } else if (keyword(p, "CMD")) {
    const long j = strtol(p, &end, 10);
    if (end == p || j < 0 || j >= kNumJoints) return c;
    p = end;
    const float v = strtof(p, &end);
    if (end == p || !atEnd(end) || v != v || v < -1.0f || v > 1.0f) return c;
    c.type = CommandType::JointCommand;
    c.joint = static_cast<uint8_t>(j);
    c.value = v;
  }
  return c;
}

bool LineBuffer::push(char c) {
  if (c == '\r') return false;
  if (c == '\n') {
    const bool ok = !overflow_ && len_ > 0;
    buf_[len_] = '\0';
    len_ = 0;
    overflow_ = false;
    return ok;
  }
  if (overflow_) return false;
  if (len_ >= kMaxLine) {
    overflow_ = true;
    len_ = 0;
    buf_[0] = '\0';
    return false;
  }
  buf_[len_++] = c;
  return false;
}

}  // namespace poise
