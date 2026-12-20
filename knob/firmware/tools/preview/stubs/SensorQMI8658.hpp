#pragma once
#include "Wire.h"
#define QMI8658_L_SLAVE_ADDRESS 0x6B
struct SensorQMI8658 {
  enum { ACC_RANGE_4G, ACC_ODR_250Hz, LPF_MODE_0, GYR_RANGE_512DPS, GYR_ODR_224_2Hz };
  bool begin(TwoWire &, int, int, int) { return true; }
  void configAccelerometer(int, int, int) {} void enableAccelerometer() {}
  void configGyroscope(int, int, int) {} void enableGyroscope() {}
  bool getAccelerometer(float &x, float &y, float &z) { x = 0; y = 0; z = 1; return true; }
  bool getGyroscope(float &x, float &y, float &z) { x = y = z = 0; return true; }
};
