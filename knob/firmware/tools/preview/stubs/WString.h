#pragma once
#include <string>
#include <string.h>
#include <stdlib.h>
class String {
 public:
  std::string s;
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &x) : s(x) {}
  String(int v) : s(std::to_string(v)) {}
  const char *c_str() const { return s.c_str(); }
  size_t length() const { return s.size(); }
  void reserve(size_t n) { s.reserve(n); }
  String &operator+=(const String &o) { s += o.s; return *this; }
  String &operator+=(const char *o) { s += o; return *this; }
  String &operator+=(char c) { s += c; return *this; }
  String operator+(const String &o) const { return String(s + o.s); }
  String operator+(const char *o) const { return String(s + o); }
  bool operator==(const String &o) const { return s == o.s; }
  bool operator==(const char *o) const { return s == o; }
  bool operator!=(const char *o) const { return s != o; }
  char operator[](size_t i) const { return s[i]; }
  int indexOf(const char *k) const { size_t p = s.find(k); return p == std::string::npos ? -1 : (int)p; }
  int indexOf(char k) const { size_t p = s.find(k); return p == std::string::npos ? -1 : (int)p; }
  String substring(int a, int b) const { return String(s.substr(a, b - a)); }
  void toUpperCase() { for (auto &c : s) c = toupper(c); }
  long toInt() const { return atol(s.c_str()); }
  float toFloat() const { return atof(s.c_str()); }
  std::string::const_iterator begin() const { return s.begin(); }
  std::string::const_iterator end() const { return s.end(); }
};
inline String operator+(const char *a, const String &b) { return String(std::string(a) + b.s); }
