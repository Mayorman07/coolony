// Serial logging that is safe to use from several FreeRTOS tasks.
//
// Every line is assembled in RAM first and handed to Serial in a single
// write() call. The ESP32 core holds the UART lock for the whole of one
// write(), so two tasks logging at once produce two whole lines, never a
// mix of both.

#pragma once

#include <Arduino.h>

#include "config.h"

// A Print target that collects one line in a fixed buffer. Use it exactly
// like Serial (print, println, print(x, 2) ...), then call emit(). Using
// Print keeps the number formatting identical to v1's Serial.print calls.
// Text beyond LOG_LINE_MAX - 1 characters is dropped.
class LineBuffer : public Print {
 public:
  size_t write(uint8_t c) override;
  using Print::write;  // keep the buffer/string overloads

  // Sends the collected text to Serial in one call and clears the buffer.
  void emit();

 private:
  char buf_[LOG_LINE_MAX];
  size_t len_ = 0;
};

// printf-style log line; CRLF is appended (like Serial.println).
void logLine(const char* format, ...) __attribute__((format(printf, 1, 2)));
