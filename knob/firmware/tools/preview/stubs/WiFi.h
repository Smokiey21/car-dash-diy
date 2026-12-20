#pragma once
#include "Arduino.h"
#define WL_CONNECTED 3
#define WIFI_STA 1
#define WIFI_AP_STA 3
#define WIFI_IF_STA 0
#define WIFI_SECOND_CHAN_NONE 0
struct IPAddress { String toString() const { return String("192.168.4.2"); } };
struct WiFiClass {
  int fakeStatus = 0;
  int status() { return fakeStatus; }
  IPAddress localIP() { return IPAddress(); }
  void persistent(bool) {} void setHostname(const char *) {} void mode(int) {}
  void softAP(const char *, const char *, int, int, int) {} void softAPdisconnect(bool) {}
  void begin(const char *, const char *) {} void disconnect(bool) {}
};
extern WiFiClass WiFi;
