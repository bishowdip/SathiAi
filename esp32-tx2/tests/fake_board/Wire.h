#pragma once
#include <Arduino.h>
// Pretends to be a motion sensor that lies flat and doesn't turn
struct FakeWire {
  int at = 0;
  void begin(int, int) {}
  void setTimeOut(int) {}
  void beginTransmission(int) {}
  void write(int) {}
  int endTransmission(bool = true) { return i2cWorks ? 0 : 2; }
  int requestFrom(int, int count) { at = 0; return count; }
  int read() { return at++ == 4 ? 0x40 : 0; }       // 0x4000 is 1 g on z
};
inline FakeWire Wire;
