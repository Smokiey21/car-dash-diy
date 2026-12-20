// NATIVE PREVIEW RENDERER. Compiles the REAL knob firmware (src/main.cpp and the headers it includes, plus
// the real Arduino_GFX canvas code) for the PC against the do-nothing hardware in stubs/, runs setup() and loopBody()
// with a fake clock and seeded car data, and writes each scene's framebuffer as a PPM. tools/preview/run.sh builds it
// and turns the PPMs into PNGs + a contact sheet (render.py). Nothing here is part of the knob image.
// Built twice by run.sh: the car build (scenes below) and with -DSOLO (the standalone build's scenes, names "solo-...").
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
  connCount = 1; everFrame = true; lastFrameMs = g_fakeMs; hubLive = true; obdUp = true;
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
  menuUntil = 0; gameArmed = false; gs.on = false; choiceOpen = false;
#ifndef NO_TESTMODE
  tmOn = false; tmInfoUntil = 0;
#endif
  fakeNav(0); navDismissed = false;
  frames(400);                                  // > 5 s: any warning from the last scene clears
  needFull = true;
}
static void face(int n) { cfg.layout = n; needFull = true; }
// a finger on the glass at picture (x, y) for ms (rotation 0: panel = picture)
static void touchFor(int x, int y, int ms) { g_touchN = 1; g_touchX = x; g_touchY = y; frames(ms / 16 + 1); g_touchN = 0; }
static void holdMenu() { touchFor(CX, CY, 3100); frames(6); }            // the 3 s hold, lifted at once
static void swipeUp() { g_touchN = 1; g_touchX = CX; for (int i = 0; i <= 10; i++) { g_touchY = 330 - 20 * i; frames(1); } g_touchN = 0; frames(4); }

int main(int argc, char **argv) {
  if (argc > 1) OUT = argv[1];
  mkdir(OUT, 0755);
  setup();
  animId = ANIM_NONE; needFull = true; screenOff = false;
  frames(10);

  // ---- faces ----
#ifndef SOLO
  reset(); face(0); hubRpm = 4300; hubKph = 72; hubGear = 3;
  gearRatio[1] = 62.0f / 1.0f * 1.0f; gearSeen[1] = 100;            // rev-match "TO 2" line (hidden: SHOW_REV_MATCH false)
  frames(60); dump("tach");
  // 3.0.4.0: no shift light. 6900 rpm used to turn every bar + the gear red at 6200; now the bars just fill (full at 6500)
  reset(); face(0); hubRpm = 6900; hubKph = 98; hubGear = 4; frames(60); dump("tach-high-noshift");
  reset(); face(1); hubRpm = 6900; imuOk = true; frames(40); dump("gforce-high-noshift");
  reset(); face(5); hubGear = 4; hubRpm = 6900; frames(30); dump("gate-high-noshift");
  reset(); face(1); hubRpm = 3800; gLat = -0.35f; gLon = 0.42f; imuOk = true;
  for (int i = 0; i < TRAIL; i++) { trailX[i] = CX + 10 * i; trailY[i] = 226 + 12 * i; }
  frames(40); dump("gforce");
  // the dot sweeping through the LEARNING DIRECTION label
  reset(); face(1); imuOk = true; frames(4);
  for (int k = 0; k <= 30; k++) { gLat = 0.25f - 0.02f * k; gLon = -0.78f; frames(2); }
  gLat = 0.0f; gLon = 0.0f; frames(40); dump("gforce-after-trail");
  reset(); face(2); hubGpsAt = g_fakeMs; hubGpsHead = 142; hubGpsKph10 = 1000;
  for (int i = 0; i < 80; i++) { hubGpsAt = g_fakeMs; frames(1); } dump("gps");
  reset(); face(3); spState = SP_DONE; spResult = 7440; spBest = 7440; hubKph = 98; frames(30); dump("sprint");
  reset(); face(4); hubCoolC = 91; hubVolt10 = 141; frames(30); dump("vitals");
  reset(); face(5); hubGear = 3; hubRpm = 3150; frames(30); dump("gate");
  reset(); face(6); frames(30); dump("nav-noroute");
  reset(); face(6); fakeNav(2); frames(30); dump("nav-route");
  reset(); face(6); fakeNav(1);
  portENTER_CRITICAL(&navMux); strcpy(navStreet, "MARTIN LUTHER KING JR PKWY"); strcpy(navDist, "0.3 MI"); navDirty = true; portEXIT_CRITICAL(&navMux);
  frames(30); dump("nav-longstreet");
  reset(); face(0); fakeNav(3); frames(30); dump("nav-popup");

  // ---- other screens ----
  reset(); face(0); live = false; connCount = 0; everFrame = false; hubLive = false; frames(20);
  infoUntil = g_fakeMs + 4000; needFull = true; frames(20); dump("info-pairing");
  reset(); face(0); hubCoolC = 112; frames(400); dump("warn-hot");
  reset(); face(0); hubVolt10 = 115; hubRpm = 900; hubKph = 0; frames(400); dump("warn-lowvolts");
  reset(); face(0); hubKph = 0; calStart(); calStep = 3; needFull = true; frames(20); dump("calibration");
  reset(); face(0); hubKph = 0; calStart(); calStep = 0; needFull = true; frames(20); dump("calibration-neutral");
  reset(); face(0); snprintf(toast, sizeof toast, "REAR DEFROST ON"); toastUntil = g_fakeMs + 2000; frames(10); dump("toast-1line");
  reset(); face(0); snprintf(toast, sizeof toast, "TAP INFO  2X GEARS"); toastUntil = g_fakeMs + 2000; frames(10); dump("toast-2line");
  reset(); face(4); snprintf(toast, sizeof toast, "A/C ON"); toastUntil = g_fakeMs + 2000; frames(10); dump("toast-vitals");
#ifndef NO_TESTMODE
  reset(); face(0); hubKph = 0; realKph = 0; tmStart(); WiFi.fakeStatus = WL_CONNECTED; needFull = true; frames(20); dump("testmode-info");
  tmStop("TEST MODE OFF"); WiFi.fakeStatus = 0;
#endif
  reset(); face(0); heatForce = 2; frames(200); dump("heat-resting");
  reset(); face(0); heatForce = -1; frames(10);

  // ---- 3.0.4.0: parked menu card, colour cycle, calibration rules ----
  reset(); face(0); hubRpm = 0; hubKph = 0; holdMenu(); frames(20); dump("menu-engine-off");          // TAP GAME only with -DGAME_SLOT
  reset(); face(0); hubRpm = 820; hubKph = 0; holdMenu(); frames(120); dump("menu-idling");            // no GAME; rim ~2 s drained
  reset(); face(0); live = false; connCount = 0; everFrame = false; hubLive = false; frames(20);
  holdMenu(); frames(20); dump("menu-no-link");                                                       // TAP INFO + PAIR ME
  reset(); face(0); hubRpm = 0; hubKph = 0; holdMenu(); swipeUp(); frames(10); dump("menu-colour-1-ember");
  swipeUp(); frames(10); dump("menu-colour-2-sunset");
  // a custom Car Home scheme: cycling runs through the presets and comes back to CUSTOM
  reset(); applyTheme({0x20, 0xFF, 0xC0}, {0xFF, 0xD0, 0x20}); face(0); hubRpm = 0; hubKph = 0; holdMenu(); frames(10); dump("menu-colour-custom");
  for (int i = 0; i < PRESET_N; i++) { swipeUp(); frames(4); }
  dump("menu-colour-last-preset");
  swipeUp(); frames(10); dump("menu-colour-back-to-custom");
  nextPreset(1, false); frames(4);                                          // back to NEON for the rest
  menuClose(); frames(10);
  reset(); face(0); hubRpm = 0; hubKph = 0; calStart(); calStep = 0; needFull = true; frames(20); dump("calibration-step0-2x-cancel");
  reset(); face(0); hubRpm = 0; hubKph = 0; calStart(); calStep = 3; needFull = true; frames(20); dump("calibration-step3-2x-back");
  reset(); face(0); hubRpm = 0; hubKph = 0; calStart(); calStep = 3; frames(20); hubKph = 12; hubRpm = 1500; frames(20); dump("calibration-moving-stopped");
#else
  // ---- STANDALONE (-DSOLO) ----
  reset(); cfg.trans = TRANS_UNSET; choiceOpen = true; needFull = true; frames(20); dump("solo-first-start-choice");
  touchFor(CX - 120, CY, 100); frames(20); dump("solo-picked-manual-setup-1st");   // no ratios yet: straight into GEAR SETUP
  hubRpm = 3400; hubKph = 12; frames(20); dump("solo-setup-too-slow");
  hubRpm = 3500; hubKph = 30; frames(100); dump("solo-setup-holding");             // ~1.5 s of a steady 1st
  frames(100); frames(4); dump("solo-setup-got-1st");
  frames(100); dump("solo-setup-shift-to-2nd");
  frames(200); dump("solo-setup-same-gear");                                      // still in 1st after 3 s more: refused
  for (int k = 1; k < 5; k++) { static const float R[6] = {115, 62, 42.5f, 33.4f, 27.2f, 22.1f}; hubKph = 60; hubRpm = (int)(R[k] * 60); frames(240); }
  dump("solo-setup-after-5th");
  hubKph = 0; hubRpm = 800; frames(100);                                         // stopped (touch is blanked 1.2 s after moving with no gear)
  touchFor(CX, CY, 3100); frames(10); dump("solo-setup-done-5");
  reset(); face(0); cfg.trans = TRANS_MANUAL; hubKph = 60; hubRpm = (int)(42.5f * 60); frames(60); dump("solo-manual-tach-3rd");
  reset(); face(0); cfg.trans = TRANS_MANUAL; hubRpm = 0; hubKph = 0; holdMenu(); frames(10); dump("solo-menu-manual");
  menuClose(); frames(4);
  // AUTOMATIC: no gear anywhere
  reset(); cfg.trans = TRANS_MANUAL; choiceOpen = true; needFull = true; frames(10); dump("solo-choice-reopened");
  touchFor(CX + 120, CY, 100); frames(20);
  reset(); face(0); hubRpm = 2400; hubKph = 72; frames(60); dump("solo-auto-tach");
  reset(); face(1); hubRpm = 2400; hubKph = 72; imuOk = true; frames(40); dump("solo-auto-gforce");
  reset(); face(0); hubRpm = 2400; hubKph = 72; heatForce = 2; frames(200); dump("solo-auto-heat"); heatForce = -1;
  reset(); face(0); hubRpm = 0; hubKph = 0; holdMenu(); frames(10); dump("solo-menu-auto");
  menuClose(); frames(4);
#endif

  // ---- 3.0.5.0: filming demos (strips: <prefix>-film-strip.png / -tour-strip.png) ----
  {
    const char *P = SOLO_BUILD ? "solo-" : "";
    auto at = [](uint32_t t0, uint32_t ms) { while ((int32_t)(g_fakeMs - (t0 + ms)) < 0) frames(1); };
    char nm[64];
#ifndef SOLO
    reset(); face(4); frames(20);
    dmStart(1); uint32_t t0 = millis();
    static const struct { uint32_t ms; const char *n; } F[] = {
      {3000, "01-warp-start"}, {8000, "02-idle-n"}, {11500, "03-1st"}, {12800, "04-clutch"}, {18500, "05-3rd"}, {23500, "06-4th"},
      {27000, "07-turn-800ft"}, {30000, "08-turn-300ft"}, {33000, "09-turn-100ft"}, {36500, "10-cruise"}, {41000, "11-hot"},
      {45000, "12-slowing"}, {51500, "13-parked-n"}, {54500, "14-shutdown"}, {56800, "15-dark"}, {58500, "16-back-to-face"}};
    for (auto &f : F) { at(t0, f.ms); snprintf(nm, sizeof nm, "film-%s", f.n); dump(nm); }
#endif
    reset(); face(4); frames(20);
    dmStart(2); uint32_t t1 = millis(), a = 0; int k = 0;
    for (int s = 0; s < DS_N; s++) {
      if (!dmSceneOn(s)) continue;
      static const char *SN[DS_N] = {"tach", "gforce", "gps", "sprint", "vitals", "gate", "nav", "warn", "menu", "startups", "end"};
      uint32_t shots[3] = {900, 5200, 0};
      if (s == DS_SPRINT) { shots[1] = DM_CARD + 4500; shots[2] = DM_CARD + 10000; }
      if (s == DS_WARN) { shots[1] = DM_CARD + 1500; shots[2] = DM_CARD + 4800; }
      if (s == DS_BOOTS) { shots[0] = 900; shots[1] = DM_CARD + 3000; shots[2] = DM_CARD + 7000; }
      if (s == DS_END) { shots[0] = 2500; shots[1] = 0; }
      for (int i = 0; i < 3 && shots[i]; i++) {
        at(t1, a + shots[i]);
        snprintf(nm, sizeof nm, "%stour-%02d-%s-%s", P, ++k, SN[s], i == 0 ? (s == DS_END ? "card" : "caption") : i == 1 ? "a" : "b");
        dump(nm);
      }
      if (s == DS_BOOTS) { at(t1, a + DM_CARD + 12000); snprintf(nm, sizeof nm, "%stour-%02d-startups-c", P, ++k); dump(nm); }
      a += DM_TOUR[s].ms;
    }
    at(t1, a + 500); dmStop(nullptr); frames(10);
  }
  return 0;
}
