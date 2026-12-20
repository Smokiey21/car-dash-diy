// Native behaviour checks (run by run.sh, built twice: the car build and -DSOLO).
// 3.0.3.0: swipes follow cfg.rot, nav pop-up dismissal follows the manoeuvre, the Wi-Fi upload refuses a full USB image
// (files on the command line: "app:<path>" must pass, "full:<path>" must be refused).
// 3.0.4.0: tap timing, the parked menu card, colours (CUSTOM kept), calibration vs the gripping hand, no shift light,
// control 5 ignored; standalone: no motion gear / gate face, MANUAL / AUTOMATIC choice, ratio gear, the guided gear setup.
#include "../../src/main.cpp"
uint32_t g_fakeMs = 1000; int g_touchN = 0; int16_t g_touchX = 0, g_touchY = 0;
HardwareSerial Serial; EspClass ESP; TwoWire Wire; WiFiClass WiFi;
size_t Print::print(const String &s) { return write(s.c_str()); }
size_t Print::println(const String &s) { return println(s.c_str()); }
static const char *EV[] = {"NONE", "TAP", "DOUBLE", "TRIPLE", "LONG", "SWIPE_L", "SWIPE_R", "SWIPE_D", "SWIPE_U"};
static int bad = 0;
static void check(bool ok, const char *what) { printf("  %-62s %s\n", what, ok ? "ok" : "FAIL"); if (!ok) bad++; }

static TouchEvt swipe(int x0, int y0, int x1, int y1) {          // native-panel swipe over 200 ms
  TouchEvt e = T_NONE; g_fakeMs += 2000;
  for (int i = 0; i <= 10; i++) { g_touchN = 1; g_touchX = x0 + (x1 - x0) * i / 10; g_touchY = y0 + (y1 - y0) * i / 10; g_fakeMs += 20; TouchEvt r = pollTouch(false); if (r) e = r; }
  g_touchN = 0; g_fakeMs += 20; TouchEvt r = pollTouch(false); if (r) e = r; return e;
}
// pollTouch alone, polled every 10 ms: n taps of 80 ms, 120 ms apart; returns the event and when it came (ms after the last lift)
static TouchEvt taps(int n, bool multi, int *afterLift = nullptr) {
  g_fakeMs += 2000; pollTouch(false, multi);
  uint32_t lift = 0;
  for (int k = 0; k < n; k++) {
    g_touchN = 1; g_touchX = 200; g_touchY = 200;
    for (int i = 0; i < 8; i++) { g_fakeMs += 10; if (TouchEvt r = pollTouch(false, multi)) return r; }
    g_touchN = 0; lift = g_fakeMs;
    if (k < n - 1) for (int i = 0; i < 12; i++) { g_fakeMs += 10; if (TouchEvt r = pollTouch(false, multi)) return r; }
  }
  for (int i = 0; i < 100; i++) { g_fakeMs += 10; if (TouchEvt r = pollTouch(false, multi)) { if (afterLift) *afterLift = (int)(g_fakeMs - lift); return r; } }
  return T_NONE;
}

// ---- whole-firmware helpers: loopBody() with a live car link, 10 ms steps ----
static bool live = true;
static void run(int ms) {
  for (int i = 0; i < ms / 10; i++) {
    g_fakeMs += 10;
    if (live) { connCount = 1; everFrame = true; lastFrameMs = g_fakeMs; hubLive = true; obdUp = true; }
    loopBody();
  }
}
static void toPanel(int x, int y) {                              // picture (x, y) -> where the finger is on the panel (cfg.rot)
  switch (cfg.rot) { case 1: g_touchX = H - 1 - y; g_touchY = x; break; case 2: g_touchX = W - 1 - x; g_touchY = H - 1 - y; break;
                     case 3: g_touchX = y; g_touchY = W - 1 - x; break; default: g_touchX = x; g_touchY = y; }
}
static void finger(int x, int y, int ms) { g_touchN = 1; toPanel(x, y); run(ms); g_touchN = 0; }
static void tap(int x = CX, int y = CY) { finger(x, y, 90); run(200); }   // a face tap fires 150 ms after the lift
static void tapsLoop(int n) { for (int k = 0; k < n; k++) { finger(CX, CY, 90); if (k < n - 1) run(110); } run(600); }
static void hold() { finger(CX, CY, 3100); run(60); }
static void swipeLoop(int dx, int dy) {                         // picture = panel at rot 0
  g_touchN = 1; for (int i = 0; i <= 10; i++) { toPanel(CX - dx / 2 + dx * i / 10, CY - dy / 2 + dy * i / 10); run(20); } g_touchN = 0; run(60);
}
static bool menuOn() { return beforeMs(millis(), menuUntil); }
static bool menuHas(uint8_t id) { MenuItem it[8]; int n = menuItems(it, linkState(millis()) == L_OK); for (int i = 0; i < n; i++) if (it[i].id == id) return true; return false; }
static int countPx(RGB c) { uint16_t p = pack(c); int n = 0; for (int i = 0; i < W * H; i++) n += FB[i] == p; return n; }
static void face(int n) { cfg.layout = n; needFull = true; }
static void parked(bool engineOff) { live = true; hubKph = 0; hubRpm = engineOff ? 0 : 820; hubGear = 7; hubGearValid = true; }

int main(int argc, char **argv) {
#ifndef SOLO
  printf("swipes follow the screen rotation\n");
  for (int rot = 0; rot < 4; rot++) {
    cfg.rot = rot;
    TouchEvt r = rot == 0 ? swipe(100, 233, 300, 233) : rot == 1 ? swipe(233, 100, 233, 300) : rot == 2 ? swipe(300, 233, 100, 233) : swipe(233, 300, 233, 100);
    TouchEvt d = rot == 0 ? swipe(233, 100, 233, 300) : rot == 1 ? swipe(300, 233, 100, 233) : rot == 2 ? swipe(233, 300, 233, 100) : swipe(100, 233, 300, 233);
    char b[64]; snprintf(b, sizeof b, "rot %d: right -> %s, down -> %s", rot, EV[r], EV[d]); check(r == T_SWIPE_R && d == T_SWIPE_D, b);
  }
  cfg.rot = 0;
  printf("nav pop-up dismissal\n");
  auto want = [] { navDismissCheck(); return navPopupWanted(); };
  fakeNav(2); check(want(), "route near a turn -> shown"); navDismiss(); check(!want(), "tapped -> hidden");
  fakeNav(3); check(!want(), "same turn, arrow id changed -> still hidden");
  portENTER_CRITICAL(&navMux); strcpy(navStreet, "ELM ST"); navMeters = 200; portEXIT_CRITICAL(&navMux);
  check(want(), "new street, same arrow -> shown");
  navDismiss(); portENTER_CRITICAL(&navMux); navMeters = 30; portEXIT_CRITICAL(&navMux); want();
  portENTER_CRITICAL(&navMux); navMeters = 280; portEXIT_CRITICAL(&navMux);
  check(want(), "distance jumped up -> shown");
  fakeNav(0);
  printf("Wi-Fi upload file check\n");
  for (int a = 1; a < argc; a++) {
    bool wantFull = !strncmp(argv[a], "full:", 5); const char *path = argv[a] + 5 - (argv[a][0] == 'a' ? 1 : 0);
    FILE *f = fopen(path, "rb"); if (!f) { printf("  %s missing, skipped\n", path); continue; }
    static uint8_t b[1436]; uint32_t at = 0; size_t n; bool full = false;
    while (!full && (n = fread(b, 1, sizeof b, f)) > 0) { full = tmLooksFull(b, n, at); at += n; }
    fclose(f); char m[200]; snprintf(m, sizeof m, "%s -> %s", strrchr(path, '/') + 1, full ? "refused (USB file)" : "accepted"); check(full == wantFull, m);
  }
#endif

  printf("tap timing (3.0.4.0)\n");
  { int ms = 0; TouchEvt e = taps(1, false, &ms); char b[80]; snprintf(b, sizeof b, "single tap outside the menu -> %s %d ms after the lift", EV[e], ms); check(e == T_TAP && ms <= 200, b); }
  { int ms = 0; TouchEvt e = taps(1, true, &ms); char b[80]; snprintf(b, sizeof b, "single tap in the menu -> %s %d ms after the lift", EV[e], ms); check(e == T_TAP && ms >= 400, b); }
  check(taps(2, true) == T_DOUBLE, "double tap in the menu -> DOUBLE");
  check(taps(3, true) == T_TRIPLE, "triple tap in the menu -> TRIPLE");
  check(taps(4, true) == T_NONE, "four taps in the menu -> nothing");
  check(taps(3, false) == T_TAP, "three quick taps outside the menu -> one TAP (no multi-tap there)");
  check(swipe(233, 330, 233, 130) == T_SWIPE_U, "swipe up -> SWIPE_U");

  setup();
  animId = ANIM_NONE; needFull = true; screenOff = false;
#ifdef SOLO
  check(choiceOpen, "standalone first start (nothing saved) -> MANUAL / AUTOMATIC screen");
  cfg.trans = TRANS_MANUAL; choiceOpen = false;                   // the menu / colour checks below run as a manual
#endif
  run(200);
  printf("colours\n");
  {
    nextPreset(1, false); while (presetOf() != 0) nextPreset(1, false);
    RGB p0 = C_PRI;
    face(0);
    parked(false); hubKph = 40; hubRpm = 2000; run(2000);
    tapsLoop(3);
    check(!memcmp(&C_PRI, &p0, 3), "triple tap outside the menu (driving) keeps the scheme");
    applyTheme({0x20, 0xFF, 0xC0}, {0xFF, 0xD0, 0x20});          // Car Home sends its own colours
    check(presetOf() < 0 && !strcmp(schemeName(), "CUSTOM"), "Car Home colours = CUSTOM");
    for (int i = 0; i < PRESET_N; i++) nextPreset(1, false);
    check(presetOf() == PRESET_N - 1, "8 steps forward -> the last preset");
    nextPreset(1, false);
    check(C_PRI.r == 0x20 && C_PRI.g == 0xFF && C_SEC.r == 0xFF && C_SEC.g == 0xD0, "one more step -> the custom colours are back");
    nextPreset(-1, false); check(presetOf() == PRESET_N - 1, "a step back from CUSTOM -> the last preset");
    haveCustom = false; loadCfg();
    check(haveCustom && custPri.r == 0x20, "CUSTOM survives a restart (NVS)");
    while (presetOf() != 0) nextPreset(1, false);
  }

  printf("parked menu card\n");
  {
    face(0); parked(true); run(2000);
    int f0 = cfg.layout; tap(); run(200);
    check(cfg.layout == nextFace(f0), "tap on a face -> next face");
    hubKph = 50; hubRpm = 2500; run(2500); hold(); check(!menuOn(), "hold while driving -> no menu");
    parked(true); run(2500); hold();
    check(menuOn(), "hold 3 s parked -> menu card open");
#ifdef GAME_SLOT
    check(menuHas(MI_GAME), "engine off + lifted -> TAP GAME listed");
#else
    check(!menuHas(MI_GAME), "no GAME_SLOT build -> GAME never listed");
#endif
#ifndef SOLO
    check(menuHas(MI_CAL) && menuHas(MI_ROT) && menuHas(MI_COLOUR), "lists CALIBRATE GEARS, ROTATE, COLOUR");
    check(menuHas(MI_WIFI), "lists WIFI TEST");
#endif
    run(3000); check(menuOn(), "3 s untouched -> still open");
    int r0 = cfg.rot; swipeLoop(200, 0);
    check(cfg.rot == ((r0 + 1) & 3) && menuOn(), "side swipe -> rotated, card stays open");
    swipeLoop(-200, 0); check(cfg.rot == r0, "other side swipe -> back");
    int p0 = presetOf(); swipeLoop(0, -200);
    check(presetOf() == (p0 + 1) % PRESET_N && menuOn(), "swipe up -> next colour scheme, card stays open");
    swipeLoop(0, 200); check(presetOf() == p0, "swipe down -> previous colour scheme");
    run(6500); check(!menuOn(), "6 s with no touch -> closed");
    hold(); check(menuOn(), "hold again -> open"); hold(); check(!menuOn(), "hold inside the card -> closed");
    // a hand that keeps resting after the hold loses GAME
    g_touchN = 1; g_touchX = CX; g_touchY = CY; run(3100 + 1700);
    check(menuOn() && !menuHas(MI_GAME), "finger not lifted within 1.5 s -> no GAME row");
    g_touchN = 0; run(100); menuClose(); run(100);
    parked(false); hold(); check(menuOn() && !menuHas(MI_GAME), "engine running -> no GAME row");
    hubKph = 5; hubRpm = 1200; run(100); check(!menuOn(), "the car moves -> card closes");
    live = false; connCount = 0; hubLive = false; obdUp = false; run(4000);
    hold(); check(menuOn() && menuHas(MI_INFO), "no car link -> TAP INFO listed");
    tapsLoop(1); check(!menuOn() && beforeMs(millis(), infoUntil), "TAP INFO -> info screen");
    tap(); check(!beforeMs(millis(), infoUntil), "tap on the info screen -> closes it");
    live = true; parked(true); run(2000);
  }

#ifndef SOLO
  printf("gear calibration vs the gripping hand\n");
  {
    parked(true); run(500); hold(); tapsLoop(2);
    check(calStep == 0, "menu 2X -> calibration starts");
    tap(); run(600); check(calStep == 0, "single tap -> nothing");
    hold(); run(600); check(calStep == 0, "3 s rest -> nothing (no cancel)");
    calStep = 3; tapsLoop(2); check(calStep == 2, "double tap at step 4 -> back one");
    calStep = 0; tapsLoop(2); check(calStep == -1, "double tap at the first step -> cancelled");
    calStart(); run(100); hubKph = 8; hubRpm = 1500; run(200);
    check(calStep == -1 && !strcmp(toast, "CAL STOPPED - MOVING"), "the car moves -> CAL STOPPED - MOVING");
    parked(true); run(500);
  }
  printf("no shift light\n");
  {
    RGB red = {255, 52, 52};
    while (presetOf() != 0) nextPreset(1, false);                  // NEON: nothing red in the scheme itself
    for (int f : {0, 1, 5}) {
      face(f); hubKph = 100; hubRpm = 6900; hubGear = 4; run(1500);
      char b[64]; snprintf(b, sizeof b, "face %d at 6900 rpm: no shift-red pixels (%d)", f, countPx(red)); check(countPx(red) == 0, b);
    }
    CtlMsg m = {5, {0x70, 0x17, 0, 0}}; xQueueSend(ctlQ, &m, 0); run(100);
    check(!prefs.isKey("shift"), "control 5 accepted and ignored (nothing saved)");
    sendStatus(); NimBLEAttValue v = evCh->getValue();
    check(v.size() >= 10 && v.data()[8] == 0 && v.data()[9] == 0, "STATUS shift-light rpm = 0");
    parked(true); face(0); run(500);
  }
#else
  printf("standalone: no lever motion, faces\n");
  {
    calStart(); check(calStep == -1, "motion calibration cannot start");
    check(!faceOk(5) && nextFace(4) == 6, "no gate face (4 -> 6)");
  }
  printf("standalone: ratio gear\n");
  {
    const float R[6] = {115, 62, 42.5f, 33.4f, 27.2f, 22.1f};
    bool ok = true; for (int g = 1; g <= 6; g++) ok &= ratioGear(R, 6, (int)(R[g - 1] * 60), 60) == g;
    check(ok, "exact ratios -> gears 1..6");
    check(ratioGear(R, 6, (int)(42.5f * 1.05f * 60), 60) == 3, "5 % off 3rd -> still 3rd");
    check(ratioGear(R, 6, (int)(42.5f * 1.10f * 60), 60) == 7, "10 % off (between 2nd and 3rd) -> '-'");
    check(ratioGear(R, 6, 900, 60) == 7, "clutch in, idling at 60 km/h -> '-'");
    check(ratioGear(R, 0, 3000, 60) == 7, "no ratios -> '-'");
  }
  printf("standalone: first start MANUAL / AUTOMATIC\n");
  {
    prefs.remove("trans"); prefs.remove("sratio"); sRatioN = 0; loadCfg();
    choiceOpen = cfg.trans == TRANS_UNSET; needFull = true; run(200);
    check(choiceOpen && cfg.trans == TRANS_UNSET, "no choice saved -> the choice screen is up");
    tap(CX + 10, CY); run(300); check(choiceOpen, "tap near the middle -> ignored");
    tap(CX + 120, CY); run(300);
    check(!choiceOpen && cfg.trans == TRANS_AUTO && prefs.getUChar("trans", 0) == TRANS_AUTO, "tap right half -> AUTOMATIC, saved");
    hubKph = 60; hubRpm = 2550; run(500);
    check(displayGear(linkState(millis())) == -1 && !gearShown(), "AUTOMATIC -> no gear");
    parked(true); run(500); hold(); check(menuHas(MI_TRANS) && !menuHas(MI_SETUP), "menu: MANUAL / AUTO, no GEAR SETUP");
    tapsLoop(3); check(choiceOpen, "menu 3X -> the choice screen");
    cfg.rot = 1;                                                    // turned picture: the panel's (nx, ny) -> picture (ny, H-1-nx)
    tap(CX - 120, CY); run(300);                                    // picture left half; the finger lands at panel (H-1-CY, CX-120)
    check(cfg.trans == TRANS_MANUAL && gs.on, "tap left half (rotated) -> MANUAL, guided setup starts (no ratios)");
    cfg.rot = 0;
  }
  printf("standalone: guided gear setup\n");
  {
    const float R[6] = {115, 62, 42.5f, 33.4f, 27.2f, 22.1f};
    auto drive = [&](float ratio, int kph, int ms, float jitter = 0) {
      for (int i = 0; i < ms / 100; i++) { hubKph = kph; hubRpm = (int)(ratio * kph * (1 + jitter * ((i % 2) ? 1 : -1))); run(100); }
    };
    gsStart(); run(100);
    drive(R[0], 12, 5000); check(gs.next == 0, "1st at 12 km/h (under 15) -> nothing taken");
    drive(R[0], 40, 5000, 0.05f); check(gs.next == 0, "1st with +-5 % wobble -> nothing taken");
    drive(R[0], 40, 2500, 0.01f); check(gs.next == 0 && gs.prog > 0.5f, "2.5 s steady (+-1 %) -> ring filling, not taken yet");
    drive(R[0], 40, 800, 0.01f); check(gs.next == 1 && fabsf(gs.got[0] - R[0]) < 2, "3 s steady -> GOT 1ST");
    drive(R[0], 40, 3500); check(gs.next == 1 && gs.msg == GS_SAME, "still in 1st -> SAME GEAR - SHIFT UP");
    drive(R[0] * 0.95f, 40, 3500); check(gs.next == 1, "only 5 % lower -> refused");
    for (int g = 2; g <= 5; g++) drive(R[g - 1], 70, 3500);
    check(gs.next == 5, "2nd..5th taken");
    hubKph = 0; hubRpm = 800; run(1500); hold();                    // stopped (touch stays blanked 1.2 s after a "shifting" lock)
    check(!gs.on && sRatioN == 5 && !strcmp(toast, "5 GEARS SAVED"), "hold 3 s -> done, 5 gears saved");
    sRatioN = 0; soloRatiosLoad(); check(sRatioN == 5 && fabsf(sRatio[2] - R[2]) < 1, "ratios survive a restart (NVS)");
    hubKph = 60; hubRpm = (int)(R[3] * 60); run(300); check(displayGear(linkState(millis())) == 4, "driving in 4th -> gear 4");
    bool falling = true; for (int i = 1; i < sRatioN; i++) falling &= sRatio[i] < sRatio[i - 1] * (1 - GS_SEP); check(falling, "saved ratios strictly falling");
    parked(true); run(300); gsStart(); drive(R[0], 40, 3500); hubKph = 0; run(1500); hold();
    check(!gs.on && sRatioN == 5 && !strcmp(toast, "SETUP CANCELLED"), "done with only 1 gear -> cancelled, old ratios kept");
    gsStart(); for (int g = 1; g <= 6; g++) drive(R[g - 1], 80, 3500);
    check(!gs.on && sRatioN == 6, "6 gears -> finishes by itself");
  }
#endif
  printf("filming demos (3.0.5.0)\n");
  {
    gs.on = false; choiceOpen = false; calStep = -1; menuClose(); realAt = 0;
    gpsOff = true;                                                   // no GPS wake-up pauses (a 0.5 s delay() on a silent module) in these timed checks
    live = true; parked(false); face(4); run(61000);                 // parked > 60 s: the earlier drives' gear-ratio save is done
    fakeNav(1); spBest = 8120;                                       // the driver's own state: vitals face, a route, a 0-60 best
    warnDismissed = 0; run(200);
    const uint8_t lay = cfg.layout; const RGB p0 = C_PRI, s0 = C_SEC; const auto kv0 = prefs.kv; const int w0 = prefs.writes;
    const int rpm0 = hubRpm, kph0 = hubKph, cool0 = hubCoolC, volt0 = hubVolt10; const uint8_t wb0 = warnBits;
    auto restored = [&](const char *what) {
      char b[96];
      snprintf(b, sizeof b, "%s: face, colours, car data, route, 0-60 best put back", what);
      check(!dmN && cfg.layout == lay && !memcmp(&C_PRI, &p0, 3) && !memcmp(&C_SEC, &s0, 3) && hubRpm == rpm0 && hubKph == kph0 && hubCoolC == cool0 &&
            hubVolt10 == volt0 && warnBits == wb0 && !tmFeed && navActive && !strcmp(navDist, "1.0 MI") && spBest == 8120 && !screenOff && !dmGps, b);
      snprintf(b, sizeof b, "%s: nothing written to NVS (%d writes)", what, prefs.writes - w0);
      check(prefs.writes == w0 && prefs.kv == kv0, b);
      if (prefs.kv != kv0) for (auto &e : prefs.kv) if (!kv0.count(e.first) || kv0.at(e.first) != e.second) printf("    changed key: %s\n", e.first.c_str());
    };
    auto to = [&](uint32_t ms) { while ((int32_t)(millis() - dmT0) < (int32_t)ms) run(10); };
    auto gearNow = [] { return displayGear(linkState(millis())); };

    realKph = 30; realAt = millis();
    check(!dmStart(1) && !dmN && !strcmp(toast, "STOP THE CAR FIRST"), "moving -> refused (STOP THE CAR FIRST)");
    realAt = 0; run(100);
    // ---- film run, start to end ----
    check(dmStart(1) && dmN == 1 && animId == ANIM_BOOT_WARP, "film run starts with the galaxy warp");
    evCh->setValue((const uint8_t *)"\x77", 1);
    to(9000); check(cfg.layout == 0 && animId == ANIM_NONE && gearNow() == 0, "film 9 s: tach face, idling in N");
    to(11500); check(gearNow() == 1 && hubRpm > 1300 && hubRpm < 5800, "film 11.5 s: 1st, revs rising");
    to(12800); check(gearNow() == 7, "film 12.8 s: clutch in between gears ('-')");
    to(14500); check(gearNow() == 2, "film 14.5 s: 2nd");
    to(18500); check(gearNow() == 3, "film 18.5 s: 3rd");
    to(23500); check(gearNow() == 4, "film 23.5 s: 4th");
    { int r1 = hubRpm; to(25000); check(hubRpm < r1, "film 25 s: lifting off, revs falling"); }
    to(27000); check(navPopupShowing && !strcmp(navDist, "800 FT"), "film 27 s: turn pop-up 800 FT");
    to(30000); check(navPopupShowing && !strcmp(navDist, "300 FT"), "film 30 s: 300 FT");
    to(33000); check(navPopupShowing && !strcmp(navDist, "100 FT"), "film 33 s: 100 FT");
    to(35000); check(!navPopupShowing, "film 35 s: turned, pop-up gone");
    to(39100); check(warnShowing && (warnBits & 1), "film 39.1 s: ENGINE HOT shown at once (no 5 s wait)");
    to(43200); check(!warnShowing && !warnBits, "film 43.2 s: warning cleared");
    to(51000); check(gearNow() == 0 && hubKph == 0, "film 51 s: parked in N");
    to(54000); check(animId == ANIM_OFF_WARP, "film 54 s: warp shutdown playing");
    to(56800); check(screenOff, "film 56.8 s: dark");
    { NimBLEAttValue v = evCh->getValue(); check(v.size() == 1 && v.data()[0] == 0x77, "film: nothing sent to Car Home while it ran"); }
    to(57600); run(100); restored("film run end");
#ifndef SOLO
    check(evCh->getValue().size() && evCh->getValue().data()[0] == 1, "film end: Car Home brought up to date (STATUS)");
#endif
    // ---- screen tour, start to end ----
    check(dmStart(2) && dmN == 2, "screen tour starts");
    bool sawGate = false, sawR = false, sawG = false, sawGps = false, sawBest = false, sawMenu = false, sawWarn2 = false, sawCard = false; int maxFace = 0;
    uint32_t tourMs = 0; for (int s = 0; s < DS_N; s++) if (dmSceneOn(s)) tourMs += DM_TOUR[s].ms;
    while (dmN && (int32_t)(millis() - dmT0) < (int32_t)tourMs + 1000) {
      run(50);
      if (!dmN) break;
      sawGate |= cfg.layout == 5; sawR |= gearNow() == 8; sawG |= cfg.layout == 1 && fabsf(gLat) > 0.3f; sawGps |= cfg.layout == 2 && gpsView().fix && gpsView().courseOk;
      sawBest |= cfg.layout == 3 && spState == SP_DONE && spBest == 7440; sawMenu |= menuOn(); sawWarn2 |= warnShowing && warnBits == 2; sawCard |= dmCardShowing();
      maxFace = max(maxFace, (int)cfg.layout);
    }
    char b[96]; snprintf(b, sizeof b, "tour ran %u ms and ended by itself", (unsigned)(millis() - dmT0));
    check(!dmN && (int32_t)(millis() - dmT0) <= (int32_t)tourMs + 100, b);
    check(sawCard && sawG && sawGps && sawBest && sawMenu && sawWarn2, "tour: captions, g-force dot, GPS, 0-60 BEST, menu, low-volts warning");
#ifndef SOLO
    check(sawGate && sawR, "tour: gate face with the lever reaching R");
#else
    check(!sawGate, "standalone tour: no gate face");
#endif
    restored("tour end");
    // ---- stopping ----
    dmStart(2); to(20000); finger(CX, CY, 90);
    check(!dmN && !strcmp(toast, "DEMO STOPPED"), "tour: a tap on the knob stops it");
    run(1000); restored("tap stop (the tap itself is used up: no face change)");
    dmStart(1); to(14000); finger(CX, CY, 90);
    check(!dmN, "film: a touch during the launch (shift lock) still stops it");
    run(1000); restored("touch while 'shifting'");
    dmStart(2); to(5000); finger(CX, CY, 3200); run(800);
    check(!dmN && !menuOn(), "a 3 s hold stops it and does not open the menu");
    restored("hold stop");
    dmStart(1); to(3000); realKph = 25; realAt = millis(); run(100);
    check(!dmN && !strcmp(toast, "DEMO OFF - MOVING"), "the car moving -> stopped (DEMO OFF - MOVING)");
    realAt = 0; run(3500); restored("moving stop");
    dmRequest(2); to(3000); check(dmN == 2, "/api/demo?n=2 -> tour"); dmRequest(0); check(!dmN, "/api/demo?n=0 -> stopped"); run(300); restored("API stop");
    dmKey('Z'); to(2000); check(dmN == 1, "serial 'Z' -> film run"); dmKey('V'); check(dmN == 2, "serial 'V' -> switches to the tour"); dmKey('q'); run(300);
    check(!dmN, "serial 'q' -> stopped"); restored("serial stop");
#ifndef NO_TESTMODE
    tmStart(); run(200); dmRequest(2); to(4000); tmStop("TEST MODE OFF"); run(300);
    check(!dmN && !tmIsOn(), "test mode off -> the demo ends with it"); restored("test mode off");
#endif
  }
  printf("behaviour: %s\n", bad ? "FAIL" : "ALL OK"); return bad != 0;
}
