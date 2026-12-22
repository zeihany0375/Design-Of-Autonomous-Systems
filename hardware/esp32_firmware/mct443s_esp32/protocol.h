// Text lines: $BODY*HH, HH = XOR of all characters of BODY.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static inline uint8_t checksum(const char *body, size_t length) {
  uint8_t cs = 0;
  for (size_t i = 0; i < length; ++i) cs ^= (uint8_t)body[i];
  return cs;
}

// Reads "$CMD,seq,m1_cps,m2_cps,m1_volt,m2_volt*HH". Returns false for anything else.
static inline bool parseCommand(char *line, float out[4]) {
  char *star = strrchr(line, '*');
  if (line[0] != '$' || !star || strlen(star) != 3) return false;
  char *end;
  if (strtoul(star + 1, &end, 16) != checksum(line + 1, star - line - 1) || *end) return false;
  *star = 0;
  if (strncmp(line, "$CMD,", 5) != 0) return false;
  strtoul(line + 5, &end, 10);
  if (end == line + 5) return false;
  for (int i = 0; i < 4; ++i) {
    if (*end != ',') return false;
    char *start = end + 1;
    out[i] = strtof(start, &end);
    if (end == start) return false;
  }
  return *end == 0;
}

struct LineReader {
  char text[96];
  size_t length = 0;
  bool overflow = false;

  // Add one received character. True when a whole line is in text.
  bool add(char c) {
    if (c == '$') length = 0, overflow = false;
    if (c == '\n' || c == '\r') {
      const bool ready = length > 0 && !overflow;
      text[length] = 0;
      length = 0;
      overflow = false;
      return ready;
    }
    if (length + 1 >= sizeof(text)) overflow = true;
    else text[length++] = c;
    return false;
  }
};
