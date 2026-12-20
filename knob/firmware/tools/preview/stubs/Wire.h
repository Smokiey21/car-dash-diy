#pragma once
#include "Arduino.h"
struct TwoWire {
  void begin(int, int) {} void setClock(int) {} void setBufferSize(int) {}
  void beginTransmission(int) {} int endTransmission(bool = true) { return 2; }
  size_t write(uint8_t) { return 1; } size_t write(const uint8_t *, size_t n) { return n; }
  int requestFrom(int, int) { return 0; } int read() { return 0; }
};
extern TwoWire Wire;
