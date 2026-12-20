#pragma once
struct MDNSClass { void begin(const char *) {} void addService(const char *, const char *, int) {} void end() {} };
static MDNSClass MDNS;
