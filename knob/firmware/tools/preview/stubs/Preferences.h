#pragma once
#include "Arduino.h"
#include <map>
#include <vector>
// In-memory NVS. The preview harness can seed keys before setup-like code runs.
struct Preferences {
  std::map<std::string, std::vector<uint8_t>> kv;
  int writes = 0;                                   // every put / remove (behaviour tests: "nothing saved")
  bool begin(const char *, bool) { return true; }
  bool isKey(const char *k) { return kv.count(k); }
  void remove(const char *k) { writes++; kv.erase(k); }
  template <class T> T getT(const char *k, T d) { auto it = kv.find(k); if (it == kv.end() || it->second.size() != sizeof(T)) return d; T v; memcpy(&v, it->second.data(), sizeof v); return v; }
  template <class T> size_t putT(const char *k, T v) { writes++; kv[k] = std::vector<uint8_t>((uint8_t *)&v, (uint8_t *)&v + sizeof v); return sizeof v; }
  uint8_t getUChar(const char *k, uint8_t d = 0) { return getT(k, d); }
  size_t putUChar(const char *k, uint8_t v) { return putT(k, v); }
  int8_t getChar(const char *k, int8_t d = 0) { return getT(k, d); }          // 12-19: the 3.0.9.x knob source uses these; the stub had fallen behind
  size_t putChar(const char *k, int8_t v) { return putT(k, v); }
  uint16_t getUShort(const char *k, uint16_t d = 0) { return getT(k, d); }
  size_t putUShort(const char *k, uint16_t v) { return putT(k, v); }
  uint32_t getUInt(const char *k, uint32_t d = 0) { return getT(k, d); }
  size_t putUInt(const char *k, uint32_t v) { return putT(k, v); }
  size_t getBytes(const char *k, void *p, size_t n) { auto it = kv.find(k); if (it == kv.end()) return 0; size_t m = std::min(n, it->second.size()); memcpy(p, it->second.data(), m); return m; }
  size_t putBytes(const char *k, const void *p, size_t n) { writes++; kv[k] = std::vector<uint8_t>((const uint8_t *)p, (const uint8_t *)p + n); return n; }
  String getString(const char *k, const char *d = "") { auto it = kv.find(k); if (it == kv.end()) return String(d); return String(std::string(it->second.begin(), it->second.end())); }
  size_t putString(const char *k, const char *v) { writes++; kv[k] = std::vector<uint8_t>(v, v + strlen(v)); return strlen(v); }
  size_t putString(const char *k, const String &v) { return putString(k, v.c_str()); }
};
