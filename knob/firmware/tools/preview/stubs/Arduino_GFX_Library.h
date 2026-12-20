// NATIVE PREVIEW STUB: the REAL Arduino_GFX drawing code + canvas, with a do-nothing QSPI bus and CO5300 panel.
#pragma once
#include "Arduino_DataBus.h"
#include "Arduino_GFX.h"
#include "canvas/Arduino_Canvas.h"
#define RGB565_WHITE 0xFFFF
#define RGB565_GREEN 0x07E0
#define RGB565_YELLOW 0xFFE0
class Arduino_ESP32QSPI : public Arduino_DataBus {
 public:
  Arduino_ESP32QSPI(int, int, int, int, int, int) {}
  bool begin(int32_t = 0, int8_t = 0) override { return true; }
  void beginWrite() override {} void endWrite() override {}
  void writeCommand(uint8_t) override {} void writeCommand16(uint16_t) override {}
  void writeCommandBytes(uint8_t *, uint32_t) override {}
  void write(uint8_t) override {} void write16(uint16_t) override {}
  void writeRepeat(uint16_t, uint32_t) override {} void writeBytes(uint8_t *, uint32_t) override {}
  void writePixels(uint16_t *, uint32_t) override {}
};
class Arduino_CO5300 : public Arduino_G {
 public:
  int bright = 0;
  Arduino_CO5300(Arduino_DataBus *, int, int, int w, int h, int, int, int, int) : Arduino_G(w, h) {}
  bool begin(int32_t = 0) override { return true; }
  void drawBitmap(int16_t, int16_t, uint8_t *, int16_t, int16_t, uint16_t, uint16_t) override {}
  void drawIndexedBitmap(int16_t, int16_t, uint8_t *, uint16_t *, int16_t, int16_t, int16_t) override {}
  void draw3bitRGBBitmap(int16_t, int16_t, uint8_t *, int16_t, int16_t) override {}
  void draw16bitRGBBitmap(int16_t, int16_t, uint16_t *, int16_t, int16_t) override {}
  void draw24bitRGBBitmap(int16_t, int16_t, uint8_t *, int16_t, int16_t) override {}
  void setBrightness(int b) { bright = b; }
  void startWrite() {} void endWrite() {}
  void writeAddrWindow(int, int, int, int) {}
};
