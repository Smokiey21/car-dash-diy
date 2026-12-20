#pragma once
#include "Wire.h"
#define CST92XX_SLAVE_ADDRESS 0x5A
// The harness can put a finger on the glass: g_touchN contacts at panel (native) coordinates g_touchX/Y.
extern int g_touchN; extern int16_t g_touchX, g_touchY;
struct TouchDrvCST92xx { void setPins(int, int) {} bool begin(TwoWire &, int, int, int) { return true; }
  int getPoint(int16_t *x, int16_t *y, int) { if (g_touchN) { x[0] = g_touchX; y[0] = g_touchY; } return g_touchN; } };
