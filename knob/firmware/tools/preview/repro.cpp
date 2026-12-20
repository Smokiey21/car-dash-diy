// NATIVE PREVIEW RENDERER. Compiles the REAL knob firmware (src/main.cpp and the headers it includes, plus
// the real Arduino_GFX canvas code) for the PC against the do-nothing hardware in stubs/, runs setup() and loopBody()
// with a fake clock and seeded car data, and writes each scene's framebuffer as a PPM. tools/preview/run.sh builds it
// and turns the PPMs into PNGs + a contact sheet (render.py). Nothing here is part of the knob image.
#include "../../src/main.cpp"
#include <sys/stat.h>

uint32_t g_fakeMs = 0;
int g_touchN = 0; int16_t g_touchX = 0, g_touchY = 0;
HardwareSerial Serial; EspClass ESP; TwoWire Wire; WiFiClass WiFi;
size_t Print::print(const String &s) { return write(s.c_str()); }
size_t Print::println(const String &s) { return println(s.c_str()); }

static const char *OUT = "out";
static bool live = true;                       // feed "fresh" frames from Car Home each pass

static void keepLive() {
  if (!live) return;
  connCount = 1; everFrame = true; lastFrameMs = g_fakeMs; hubLive = true;
}
static void frames(int n, int stepMs = 16) { for (int i = 0; i < n; i++) { g_fakeMs += stepMs; keepLive(); loopBody(); } }

static void dump(const char *name) {
  char path[256]; snprintf(path, sizeof path, "%s/%s.ppm", OUT, name);
  FILE *f = fopen(path, "wb"); if (!f) { perror(path); exit(1); }
  fprintf(f, "P6\n%d %d\n255\n", W, H);
  for (int i = 0; i < W * H; i++) {
    uint16_t p = FB[i];
    uint8_t r = (p >> 8) & 0xF8, g = (p >> 3) & 0xFC, b = (p << 3) & 0xF8;
    r |= r >> 5; g |= g >> 6; b |= b >> 5;
    fputc(r, f); fputc(g, f); fputc(b, f);
  }
  fclose(f);
  fprintf(stderr, "[preview] %s\n", name);
}

// Back to a plain driving state between scenes.
static void reset() {
  live = true;
  toastUntil = 0; infoUntil = 0; calStep = -1; warnDismissed = 0; heatForce = -1; heatLevel = 0;
  hubCoolC = 88; hubVolt10 = 141; hubRpm = 2400; hubKph = 60; hubGear = 3; hubGearValid = true; mReady = false;
  gearArmedUntil = gameArmedUntil = 0;
#ifndef NO_TESTMODE
  tmOn = false; tmInfoUntil = 0;
#endif
  fakeNav(0); navDismissed = false;
  frames(400);                                  // > 5 s: any warning from the last scene clears
  needFull = true;
}
static void face(int n) { cfg.layout = n; needFull = true; }


static int strayCount(const char *tag) {         // lit pixels in the bottom-right corner band where the driver saw the leftover
  int n = 0, mx = 0, my = 0;
  for (int y = 330; y < 466; y++) for (int x = 330; x < 466; x++) {
    int dx = x - CX, dy = y - CY; int r2 = dx*dx + dy*dy; if (r2 < 190*190 || r2 > 236*236) continue;
    if (FB[y*W+x]) { n++; mx = x; my = y; }
  }
  fprintf(stderr, "%-40s stray=%d last=(%d,%d)\n", tag, n, mx, my);
  return n;
}
int main() {
  setup(); animId = ANIM_NONE; needFull = true; screenOff = false; frames(10);
  reset(); face(0);
  { const float R[6] = {115, 62, 42.5f, 33.4f, 27.2f, 22.1f}; for (int i = 0; i < 6; i++) { gearRatio[i] = R[i]; gearSeen[i] = 200; } }
  int worst = 0, shown = 0;
  for (int g = 2; g <= 6; g++) for (int kph = 30; kph <= 200; kph += 10) {
    hubGear = g; hubGearValid = true; hubKph = kph; hubRpm = (int)(kph * 30); frames(8); if (revMatch(L_OK, g)) shown++;
    for (int y = 204; y < 404; y++) for (int x = 431; x < 466; x++) if (FB[y * W + x]) { if (x > worst) worst = x; }
  }
  // rev-match on, then off: anything left outside the band?
  fprintf(stderr, "rev-match shown in %d cases; ", shown); fprintf(stderr, "furthest lit pixel right of x=430 in the gear/speed band: %d (0 = none)\n", worst);
  return 0;
}
