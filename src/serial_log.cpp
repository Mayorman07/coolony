#include "serial_log.h"

#include <stdarg.h>

size_t LineBuffer::write(uint8_t c) {
  if (len_ >= sizeof(buf_) - 1) {
    return 0;  // full: drop the rest of the line
  }
  buf_[len_++] = static_cast<char>(c);
  return 1;
}

void LineBuffer::emit() {
  Serial.write(reinterpret_cast<const uint8_t*>(buf_), len_);
  len_ = 0;
}

void logLine(const char* format, ...) {
  char text[LOG_LINE_MAX];
  va_list args;
  va_start(args, format);
  int n = vsnprintf(text, sizeof(text) - 2, format, args);  // leave room for CRLF
  va_end(args);
  if (n < 0) {
    return;
  }
  size_t len = static_cast<size_t>(n) < sizeof(text) - 2 ? static_cast<size_t>(n) : sizeof(text) - 3;
  text[len++] = '\r';
  text[len++] = '\n';
  Serial.write(reinterpret_cast<const uint8_t*>(text), len);
}
