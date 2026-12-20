// NATIVE PREVIEW STUB (tools/preview): just enough Arduino + ESP-IDF + FreeRTOS for main.cpp's drawing code to run on a PC.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include <stdarg.h>
#include <algorithm>
#include <string>
#include <functional>
#include <map>
using std::min; using std::max;
#define PROGMEM
#define PGM_P const char *
#define pgm_read_byte(a) (*(const uint8_t *)(a))
#define pgm_read_word(a) (*(const uint16_t *)(a))
#define pgm_read_dword(a) (*(const uint32_t *)(a))
#define pgm_read_ptr(a) (*(void *const *)(a))
class __FlashStringHelper;
#define F(x) (reinterpret_cast<const __FlashStringHelper *>(x))
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT 0
#define INPUT_PULLUP 2
#define DEC 10
#define HEX 16
#define _swap_int16_t(a, b) { int16_t t = a; a = b; b = t; }
typedef bool boolean;
typedef uint8_t byte;
extern uint32_t g_fakeMs;
static inline uint32_t millis() { return g_fakeMs; }
static inline uint32_t micros() { return g_fakeMs * 1000u; }
static inline void delay(uint32_t ms) { g_fakeMs += ms; }
static inline void delayMicroseconds(uint32_t) {}
static inline void yield() {}
static inline void pinMode(int, int) {}
static inline void digitalWrite(int, int) {}
static inline int digitalRead(int) { return 0; }
template <class T, class L, class H> static inline T constrain(T x, L lo, H hi) { return x < lo ? lo : x > hi ? hi : x; }
static inline float temperatureRead() { return 40.0f; }
#define abs(x) ((x) > 0 ? (x) : -(x))
#include "Print.h"
#include "WString.h"
class HardwareSerial : public Print {
 public:
  void begin(long) {}
  void setTxBufferSize(size_t) {}
  void setRxBufferSize(size_t) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t read(uint8_t *, size_t) { return 0; }
  size_t readBytes(uint8_t *, size_t) { return 0; }
  void flush() { fflush(stdout); }
  size_t write(uint8_t c) override { fputc(c, stderr); return 1; }
  size_t write(const uint8_t *b, size_t n) override { fwrite(b, 1, n, stderr); return n; }
  explicit operator bool() const { return false; }
};
extern HardwareSerial Serial;
struct EspClass { uint64_t getEfuseMac() { return 0x1234567890ABull; } };
extern EspClass ESP;
#include "freertos_stub.h"
#include "esp_stub.h"
