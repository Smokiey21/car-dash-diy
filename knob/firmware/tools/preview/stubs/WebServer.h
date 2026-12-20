#pragma once
#include "Arduino.h"
enum { HTTP_GET, HTTP_POST };
enum { UPLOAD_FILE_START, UPLOAD_FILE_WRITE, UPLOAD_FILE_END, UPLOAD_FILE_ABORTED };
struct HTTPUpload { int status = 0; uint8_t *buf = nullptr; size_t currentSize = 0; };
struct WebServer {
  std::map<std::string, std::string> args; HTTPUpload up; int lastCode = 0; std::string lastBody;
  WebServer(int) {}
  void on(const char *, std::function<void()>) {}
  void on(const char *, int, std::function<void()>, std::function<void()>) {}
  void onNotFound(std::function<void()>) {}
  void begin() {} void stop() {} void handleClient() {}
  String arg(const char *k) { auto it = args.find(k); return it == args.end() ? String("") : String(it->second); }
  bool hasArg(const char *k) { return args.count(k); }
  void send(int c, const char *, const String &b) { lastCode = c; lastBody = b.s; }
  void send(int c, const char *, const char *b) { lastCode = c; lastBody = b; }
  void send_P(int c, const char *, const char *b) { lastCode = c; lastBody = b; }
  void setContentLength(size_t) {} void sendContent(const char *, size_t) {}
  HTTPUpload &upload() { return up; }
};
