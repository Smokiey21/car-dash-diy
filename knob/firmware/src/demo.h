// ---- FILMING DEMOS (3.0.5.0: clean, repeatable takes for a build video) ---------------------------------------
// Included by main.cpp after testmode.h; uses main.cpp's statics directly. Two scripted shows. Every value is a function of
// the time since the start (not of frame timing), so every take looks the same:
//   1 FILM RUN (57.5 s): galaxy-warp start-up, tach idling in N, a launch through 1-4 (rpm rising and falling), a Maps turn
//     counting down 800 FT -> 300 FT -> 100 FT, cruise, an engine-hot warning (at once, no 5 s wait) for 4 s, park in N,
//     the matching warp shutdown, a dark beat, then the driver's own face again.
//   2 SCREEN TOUR (~94 s, ~86 s standalone: no gate face): every screen gets a title card (1.8 s), then plays with live
//     example data and a small name tag at the bottom; ends on a DASHKNOB / DIY BUILD card.
// Start: the test page's "Filming" buttons (/api/demo?n=1|2), serial 'Z' (film run) / 'V' (tour). Stop: any touch on the
// knob, serial 'q', /api/demo?n=0, any other control on the test page, test mode going off, a Bluetooth update or the car
// moving (same rule as test mode, carMoving()). Refused while moving or while another screen (start-up, calibration, gear
// setup, update, MANUAL / AUTO choice) is up.
// While one runs it owns the car data (tmFeed: Car Home's frames and directions are ignored, the standalone build's OBD
// answers too), the g-force dot, the GPS face, the gear the faces show and the 0-60 timer, and tells Car Home nothing
// (sendEv). NOTHING is saved: faces and animations are set directly (no saveCfg), and the 0-60 best, gear ratios, the
// forward direction and the take-turns start-up are not written while it runs. Stopping puts back every value it touched.

static const uint32_t DM_CARD = 1800, DM_FILM_MS = 57500;
static const float DM_R[6] = {115.0f, 62.0f, 42.5f, 33.4f, 27.2f, 22.1f};   // rpm per km/h, rough (same as the drive sim)
struct DmScene { uint16_t ms; uint8_t face; const char *title, *l1, *l2; };
enum { DS_TACH, DS_G, DS_GPS, DS_SPRINT, DS_VITALS, DS_GATE, DS_NAV, DS_WARN, DS_MENU, DS_BOOTS, DS_END, DS_N };
static const DmScene DM_TOUR[DS_N] = {                          // knob fonts: ' A-Z 0-9 . - / = : °' only
  {7500, 0, "TACH", "BARS = RPM", "BIG = GEAR"},
  {7500, 1, "G-FORCE", "THE DOT SHOWS", "CORNERING"},
  {7500, 2, "GPS", "SPEED AND HEADING", ""},
  {12500, 3, "0-60", "TIMES EVERY LAUNCH", ""},
  {7500, 4, "VITALS", "COOLANT AND BATTERY", ""},
  {7500, 5, "GATE", "WHERE THE LEVER IS", ""},
  {7500, 6, "DIRECTIONS", "FROM GOOGLE MAPS", ""},
  {8000, 0, "WARNINGS", "HOT ENGINE / BATTERY", ""},
  {7000, 0, "MENU", "HOLD 3 S", ""},
  {16000, 0, "START-UPS", "3 STYLES", ""},
  {5000, 0, "", "", ""},
};
static bool dmSceneOn(int s) { return !(SOLO_BUILD && s == DS_GATE); }   // standalone: no lever gear, no gate face

static uint32_t dmT0 = 0, dmIgnoreUntil = 0, dmDone = 0;
static int dmScene = -1, dmNavCur = -1;
static bool dmCard = false, dmCardDrawn = false;
static char dmTag[16] = "";

// everything a demo touches, as it was before it started
static struct {
  uint8_t layout, warnBits, warnDismissed, spState, navArrow[512], navArrowId;
  bool tmFeed, tmSim, hubLive, hubGearValid, everFrame, screenOff, navActive, navDismissed;
  int hubRpm, hubKph, hubGear, hubCoolC, hubVolt10, spPrevK, spPeak;
  uint32_t lastFrameMs, spT0, spResult, spBest, spStill, spPrevT, navAt;
  uint16_t navMeters, navDismissMin; char navDist[13], navStreet[33], navDismissStreet[33];
  float gLat, gLon, trailX[TRAIL], trailY[TRAIL];
} dmS;

static void dmSave() {
  dmS.layout = cfg.layout; dmS.warnBits = warnBits; dmS.warnDismissed = warnDismissed; dmS.screenOff = screenOff;
  dmS.tmFeed = tmFeed; dmS.hubLive = hubLive; dmS.hubGearValid = hubGearValid; dmS.everFrame = everFrame; dmS.lastFrameMs = lastFrameMs;
  dmS.hubRpm = hubRpm; dmS.hubKph = hubKph; dmS.hubGear = hubGear; dmS.hubCoolC = hubCoolC; dmS.hubVolt10 = hubVolt10;
#ifndef NO_TESTMODE
  dmS.tmSim = tmSim;
#endif
  dmS.spState = spState; dmS.spT0 = spT0; dmS.spResult = spResult; dmS.spBest = spBest; dmS.spStill = spStill;
  dmS.spPrevK = spPrevK; dmS.spPrevT = spPrevT; dmS.spPeak = spPeak;
  dmS.gLat = gLat; dmS.gLon = gLon; memcpy(dmS.trailX, trailX, sizeof trailX); memcpy(dmS.trailY, trailY, sizeof trailY);
  portENTER_CRITICAL(&navMux);
  memcpy(dmS.navArrow, navArrow, 512); dmS.navArrowId = navArrowId; dmS.navActive = navActive; dmS.navMeters = navMeters;
  strcpy(dmS.navDist, navDist); strcpy(dmS.navStreet, navStreet); dmS.navAt = navAt;
  portEXIT_CRITICAL(&navMux);
  dmS.navDismissed = navDismissed; dmS.navDismissMin = navDismissMin; strcpy(dmS.navDismissStreet, navDismissStreet);
}
static void dmRestore() {
  cfg.layout = dmS.layout; warnBits = dmS.warnBits; warnDismissed = dmS.warnDismissed; screenOff = dmS.screenOff;
  tmFeed = dmS.tmFeed; hubLive = dmS.hubLive; hubGearValid = dmS.hubGearValid; everFrame = dmS.everFrame; lastFrameMs = dmS.lastFrameMs;
  hubRpm = dmS.hubRpm; hubKph = dmS.hubKph; hubGear = dmS.hubGear; hubCoolC = dmS.hubCoolC; hubVolt10 = dmS.hubVolt10;
#ifndef NO_TESTMODE
  tmSim = dmS.tmSim;
#endif
  spState = dmS.spState; spT0 = dmS.spT0; spResult = dmS.spResult; spBest = dmS.spBest; spStill = dmS.spStill;
  spPrevK = dmS.spPrevK; spPrevT = dmS.spPrevT; spPeak = dmS.spPeak;
  gLat = dmS.gLat; gLon = dmS.gLon; memcpy(trailX, dmS.trailX, sizeof trailX); memcpy(trailY, dmS.trailY, sizeof trailY);
  portENTER_CRITICAL(&navMux);
  memcpy(navArrow, dmS.navArrow, 512); navArrowId = dmS.navArrowId; navActive = dmS.navActive; navMeters = dmS.navMeters;
  strcpy(navDist, dmS.navDist); strcpy(navStreet, dmS.navStreet); navAt = dmS.navAt; navDirty = true;
  portEXIT_CRITICAL(&navMux);
  navDismissed = dmS.navDismissed; navDismissMin = dmS.navDismissMin; strcpy(navDismissStreet, dmS.navDismissStreet);
}

// fake car data for this pass. gear: 0 = clutch in ('-'), 1..6, 7 = N, 8 = R (gate face only)
static void dmFeed(float rpm, float kph, int gear, int cool = 90, int volt = 141) {
  hubLive = true; hubRpm = (int)lroundf(rpm); hubKph = (int)lroundf(kph); hubGear = gear; hubGearValid = gear != 0;
  hubCoolC = cool; hubVolt10 = volt; lastFrameMs = millis(); everFrame = true;
}
// fake directions: 0 none, 1 800 FT, 2 300 FT, 3 100 FT, 4 0.5 MI (a right turn onto MAIN ST); only redrawn on a change
static void dmNav(int step) {
  if (step == dmNavCur) return;
  dmNavCur = step;
  if (!step) { portENTER_CRITICAL(&navMux); navActive = false; navAt = millis(); navDirty = true; portEXIT_CRITICAL(&navMux); return; }
  static const uint16_t M[5] = {0, 244, 91, 30, 805}; static const char *D[5] = {"", "800 FT", "300 FT", "100 FT", "0.5 MI"};
  fakeNav(2);                                                   // the right-turn arrow
  portENTER_CRITICAL(&navMux); navMeters = M[step]; strcpy(navDist, D[step]); strcpy(navStreet, "MAIN ST"); navAt = millis(); navDirty = true; portEXIT_CRITICAL(&navMux);
}
static bool dmOnce(int bit) { if (dmDone & (1u << bit)) return false; dmDone |= 1u << bit; return true; }
static float dmLin(uint32_t ms, uint32_t a, uint32_t b, float v0, float v1) { return v0 + (v1 - v0) * clamp01(((int32_t)ms - (int32_t)a) / (float)(b - a)); }
static void dmWarn(uint8_t want) { if (want && warnBits != want) { warnBits = want; warnDismissed = 0; needFull = true; } }

static bool dmBlocked() { return otaState != OTA_IDLE || calStep >= 0 || gs.on || choiceOpen; }

static void dmStop(const char *why) {
  if (!dmN) return;
  dmRestore();
  dmN = 0; dmGps = false; dmTag[0] = 0; dmCard = false; dmScene = -1;
  animId = ANIM_NONE; offPreview = false; menuClose(); needFull = true;
  if (why) { snprintf(toast, sizeof toast, "%s", why); toastUntil = millis() + 1500; }
  uint8_t b[2] = {5, warnBits}; sendEv(b, 2); sendStatus();      // Car Home heard nothing while it ran: bring it up to date
  Serial.printf("\ndemo off%s%s\n", why ? ": " : "", why ? why : "");
}
static bool dmStart(int n) {
  if (dmN) dmStop(nullptr);                                     // switching shows: back to the driver's state first
  if (carMoving()) { snprintf(toast, sizeof toast, "STOP THE CAR FIRST"); toastUntil = millis() + 2500; return false; }
  if (dmBlocked() || animId != ANIM_NONE) return false;
  dmSave();
  tmFeed = true;
#ifndef NO_TESTMODE
  tmSim = false; tmInfoUntil = 0;
#endif
  toastUntil = 0; infoUntil = 0; menuClose(); warnBits = 0; warnDismissed = 0; navDismissed = false;
  dmNavCur = -1; dmNav(0); dmDone = 0; dmScene = -1; dmCard = false; dmTag[0] = 0;
  gLat = gLon = 0; for (int i = 0; i < TRAIL; i++) { trailX[i] = CX; trailY[i] = 226; }
  shownRpm = 0; spState = SP_WAIT;
  dmN = n; dmT0 = millis();
  if (n == 1) { cfg.layout = 0; dmFeed(820, 0, 7); startAnim(ANIM_BOOT_WARP); }
  needFull = true;
  Serial.printf("\ndemo %d on (%s)\n", n, n == 1 ? "film run" : "screen tour");
  return true;
}
static bool dmRequest(int n) { if (n == 0) { dmStop("DEMO STOPPED"); return true; } return dmStart(n); }
static bool dmKey(int c) {                                       // serial: 'Z' film run, 'V' screen tour, 'q' stop
  if (c == 'Z') dmStart(1); else if (c == 'V') dmStart(2); else if (c == 'q') dmStop("DEMO STOPPED"); else return false;
  return true;
}
// any finger on the glass ends a demo; the rest of that touch (its tap, hold or swipe) is swallowed
static bool dmTouch(uint32_t t, TouchEvt ev) {
  if (dmN && (touchDown || ev != T_NONE)) { dmStop("DEMO STOPPED"); dmIgnoreUntil = t + 700; return true; }
  if (dmIgnoreUntil) {
    if (touchDown) dmIgnoreUntil = t + 700;
    if (beforeMs(t, dmIgnoreUntil)) return true;
    dmIgnoreUntil = 0;
  }
  return false;
}

// ---- 1 FILM RUN ----
static void dmFilm(uint32_t ms) {
  struct Seg { uint32_t a, b; uint8_t g; float r0, r1; };
  static const Seg L[] = {{10000, 12600, 1, 1300, 5800}, {12950, 16200, 2, 3150, 5800}, {16550, 20300, 3, 4000, 5700},
                          {20650, 22500, 4, 4400, 4700}, {22500, 26000, 4, 4700, 2300}};   // between them: clutch in, revs drop
  int volt = 141 + (int)lroundf(sinf(ms / 2300.0f));
  if (ms < 10000) dmFeed(820 + 12 * sinf(ms / 180.0f), 0, 7, 90, volt);                            // start-up, idle in N
  else if (ms < 26000) {                                                                           // launch through 1-4
    for (int i = 0; i < 5; i++) {
      if (ms >= L[i].a && ms < L[i].b) { float r = dmLin(ms, L[i].a, L[i].b, L[i].r0, L[i].r1); dmFeed(r, r / DM_R[L[i].g - 1], L[i].g, 90, volt); break; }
      if (i < 4 && ms >= L[i].b && ms < L[i + 1].a) {
        float k0 = L[i].r1 / DM_R[L[i].g - 1], k1 = L[i + 1].r0 / DM_R[L[i + 1].g - 1];
        dmFeed(dmLin(ms, L[i].b, L[i + 1].a, L[i].r1, L[i + 1].r0), dmLin(ms, L[i].b, L[i + 1].a, k0, k1), 0, 90, volt); break;
      }
    }
  } else if (ms < 43000) {                                                                         // cruise in 4th, slowing for the turn
    float r = ms < 31000 ? 2300 : ms < 34000 ? dmLin(ms, 31000, 34000, 2300, 1700) : ms < 37000 ? dmLin(ms, 34000, 37000, 1700, 2400) : 2400 + 10 * sinf(ms / 400.0f);
    bool hot = ms >= 39000;                                                                        // 39..43 s: engine hot, shown at once
    dmFeed(r, r / DM_R[3], 4, hot ? 112 : 90, volt);
    if (hot) dmWarn(1);
  } else if (ms < 47000) { float r = dmLin(ms, 43000, 47000, 2400, 1300); dmFeed(r, r / DM_R[3], 4, 90, volt); }   // slowing down
  else if (ms < 50000) dmFeed(dmLin(ms, 47000, 48000, 1300, 820), dmLin(ms, 47000, 50000, 1300 / DM_R[3], 0), 0, 90, volt);   // clutch in, rolling to a stop
  else dmFeed(ms < 53000 ? 820 + 12 * sinf(ms / 180.0f) : 0, 0, 7, 90, ms < 53000 ? volt : 124);   // parked in N, then key off
  dmNav(ms >= 26000 && ms < 29000 ? 1 : ms >= 29000 && ms < 32000 ? 2 : ms >= 32000 && ms < 34500 ? 3 : 0);
  if (ms >= 53000 && dmOnce(0)) startAnim(ANIM_OFF_WARP);        // 3 s; when it ends the screen stays dark (screenOff)
  if (ms >= DM_FILM_MS) dmStop(nullptr);                         // screen back on: the driver's own face
}

// ---- 2 SCREEN TOUR ----
static void dmEnter(int s) {                                     // a new scene: clear whatever the last one left up
  menuClose(); dmNav(0); dmGps = false; animId = ANIM_NONE; gLat = gLon = 0; dmDone = 0;
  if (warnBits) { warnBits = 0; needFull = true; }
  if (faceOk(DM_TOUR[s].face)) cfg.layout = DM_TOUR[s].face;
  if (s == DS_SPRINT) { spState = SP_WAIT; spBest = 0; spResult = 0; }
  snprintf(dmTag, sizeof dmTag, "%s", DM_TOUR[s].title);
  dmScene = s; dmCard = true; dmCardDrawn = false; needFull = true;
}
static void dmTour(uint32_t ms, uint32_t t) {
  uint32_t a = 0; int s = 0;
  for (; s < DS_N; s++) { if (!dmSceneOn(s)) continue; if (ms < a + DM_TOUR[s].ms) break; a += DM_TOUR[s].ms; }
  if (s >= DS_N) { dmStop(nullptr); return; }
  if (s != dmScene) dmEnter(s);
  int32_t lm = (int32_t)(ms - a) - (int32_t)DM_CARD;             // ms into the screen itself; < 0 while its title card shows
  uint32_t lc = lm < 0 ? 0 : (uint32_t)lm;
  bool card = s == DS_END || lm < 0;
  if (card != dmCard) { dmCard = card; dmCardDrawn = false; needFull = true; if (!card && s == DS_MENU) menuShow(t, true, 0); }
  switch (s) {
    case DS_TACH: {                                              // four pulls, 1.4 s each, a quick clutch between
      int i = min(3, (int)(lc / 1425)); uint32_t w = lc - i * 1425;
      if (i > 0 && w < 250) dmFeed(dmLin(w, 0, 250, 6000, 3300), 6000 / DM_R[i - 1], 0);
      else { float r = dmLin(w, i ? 250 : 0, 1425, i ? 3300 : 1500, 6000); dmFeed(r, r / DM_R[i], i + 1); }
      break;
    }
    case DS_G: {                                                 // a figure of eight every 4 s
      float ph = lc / 4000.0f * 6.2831853f;
      gLat = 0.62f * sinf(ph); gLon = 0.45f * sinf(2 * ph);
      dmFeed(3600 + 300 * sinf(ph * 2), 3600 / DM_R[2], 3);
      break;
    }
    case DS_GPS:
      dmGps = true; dmGpsHead = fmodf(30 + lc * 0.05f, 360); dmGpsKph = 72 + 12 * sinf(lc / 900.0f);
      dmFeed(dmGpsKph * DM_R[3], dmGpsKph, 4);
      break;
    case DS_SPRINT: {                                            // READY, then a 7.44 s run, then the time and BEST
      if (lm < 1000) { spState = SP_READY; dmFeed(2400 + 300 * sinf(lc / 120.0f), 0, 1); break; }
      uint32_t r = lc - 1000;
      if (r < 7440) {
        if (spState != SP_RUN) { spState = SP_RUN; spT0 = t - r; }
        float x = r / 7440.0f, k = K60 * (1 - powf(1 - x, 1.7f));
        int g = 1; while (g < 4 && k * DM_R[g - 1] > 6200) g++;
        dmFeed(max(2500.0f, k * DM_R[g - 1]), k, g);
      } else {
        if (spState != SP_DONE) { spState = SP_DONE; spResult = 7440; spBest = 7440; }
        float k = K60 + (r - 7440) / 400.0f; dmFeed(k * DM_R[3], k, 4);
      }
      break;
    }
    case DS_VITALS:                                              // a cold engine warming up, the alternator coming in
      dmFeed(1100 + 20 * sinf(lc / 300.0f), 0, 7, 66 + (int)lroundf(26 * ease(lc / 4500.0f)),
             lc < 1500 ? 124 : (int)lroundf(dmLin(lc, 1500, 2100, 124, 143)) - (int)((lc / 700) % 2));
      break;
    case DS_GATE: {                                              // the lever through the pattern
      static const uint8_t SEQ[9] = {7, 1, 2, 3, 4, 5, 6, 7, 8};
      dmFeed(2200 + 60 * sinf(lc / 250.0f), 0, SEQ[min(8, (int)(lc / 630))]);
      break;
    }
    case DS_NAV: dmNav(lc < 1425 ? 4 : lc < 2850 ? 1 : lc < 4275 ? 2 : 3); dmFeed(2600, 2600 / DM_R[2], 3); break;
    case DS_WARN: {
      bool hot = lm >= 0 && lm < 3000, low = lm >= 3000;
      dmFeed(820, 0, 7, hot ? 112 : 90, low ? 116 : 141);
      dmWarn(hot ? 1 : low ? 2 : 0);
      break;
    }
    case DS_BOOTS:
      dmFeed(820, 0, 7);
      if (lm >= 0 && dmOnce(1)) { startAnim(ANIM_BOOT_ORBIT); strcpy(dmTag, "ORBIT"); }
      if (lm >= 4200 && dmOnce(2)) { startAnim(ANIM_BOOT_CHECK); strcpy(dmTag, "SYSTEM CHECK"); }
      if (lm >= 8400 && dmOnce(3)) { startAnim(ANIM_BOOT_WARP); strcpy(dmTag, "GALAXY WARP"); }
      break;
    default: dmFeed(820, 0, 7); break;                           // menu, end card: parked, idling
  }
}

static void dmStep(uint32_t t) {
  if (!dmN) return;
  if (carMoving()) { dmStop("DEMO OFF - MOVING"); return; }
  if (dmBlocked()) { dmStop(nullptr); return; }
  uint32_t ms = t - dmT0;
  if (dmN == 1) dmFilm(ms); else dmTour(ms, t);
}

// ---- drawing ----
static bool dmCardShowing() { return dmN == 2 && dmCard && dmScene >= 0; }
static void dmRenderCard() {
  if (!needFull && dmCardDrawn) return;
  needFull = false; dmCardDrawn = true; clearAll();
  if (dmScene == DS_END) {                                       // closing card
    rimArc(0, 1, 1.0f, false);
    badge(CY + 6, 1.0f, C_PRI);
    drawText(F_LABEL_L, "DASHKNOB", CX, CY + 76, C_WHITE, 5);
    for (int x = -70; x <= 70; x++) { float a = 1 - fabsf((float)x) / 71; uint16_t c = dim(mix(C_PRI, C_SEC, (x + 70) / 140.0f), a); FB[(CY + 92) * W + CX + x] = c; FB[(CY + 93) * W + CX + x] = c; }
    markDirty(CX - 70, CY + 92, CX + 70, CY + 93);
    drawText(F_LABEL, "DIY BUILD", CX, CY + 124, C_SEC, 8);
    return;
  }
  const DmScene &S = DM_TOUR[dmScene];
  rimArc(0, 1, 0.45f, false);
  int n = 0, k = 0; for (int s = 0; s < DS_END; s++) if (dmSceneOn(s)) { if (s == dmScene) k = n; n++; }
  char num[32]; snprintf(num, sizeof num, "%d / %d", k + 1, n);
  drawText(F_LABEL, num, CX, CY - 92, C_MUTED, 5);
  drawText(F_LABEL_L, S.title, CX, CY - 22, C_WHITE, 6);
  int hw = min(110, textWidth(F_LABEL_L, S.title, 6) / 2 + 24);
  for (int x = -hw; x <= hw; x++) { float a = 1 - fabsf((float)x) / (hw + 1); uint16_t c = dim(mix(C_PRI, C_SEC, (x + hw) / (2.0f * hw)), a); FB[(CY - 4) * W + CX + x] = c; FB[(CY - 3) * W + CX + x] = c; }
  markDirty(CX - hw, CY - 4, CX + hw, CY - 3);
  const char *l2 = S.l2;
  if (dmScene == DS_TACH && !gearShown()) l2 = "BIG = SPEED";        // standalone automatic: the tach shows speed
  drawText(F_LABEL, S.l1, CX, CY + 32, C_PRI, 3);
  if (l2[0]) drawText(F_LABEL, l2, CX, CY + 60, C_PRI, 3);
  int y = CY + (l2[0] ? 104 : 80);                               // where in the tour: a row of dots
  for (int i = 0; i < n; i++) {
    int x = CX + (int)((i - (n - 1) / 2.0f) * 18);
    if (i == k) { glowDot(x, y, 4, 10, C_SEC, 255); } else gfx->fillCircle(x, y, 3, i < k ? dim(C_PRI, 0.7f) : pack(52, 56, 62));
  }
  markDirty(CX - n * 9 - 12, y - 12, CX + n * 9 + 12, y + 12);
}
// the name tag at the bottom of a playing screen: redrawn when its text changes or the screen drew under it
static void dmOverlay() {
  static char last[16] = "#"; static int lastHw = 0;
  const int Y0 = dmScene == DS_G ? 424 : 416, Y1 = Y0 + 28;      // g-force: its readout sits low, its ring is open at the bottom
  if (dmN != 2 || dmCardShowing() || !dmTag[0]) { last[0] = '#'; last[1] = 0; lastHw = 0; return; }
  bool changed = strcmp(dmTag, last) != 0, under = dX1 >= dX0 && dY1 >= Y0 && dY0 <= Y1;
  if (!changed && !under) return;
  int hw = textWidth(F_LABEL, dmTag, 3) / 2 + 16;
  if (changed && lastHw > hw) clearRect(CX - lastHw, Y0, CX + lastHw, Y1);
  gfx->fillRoundRect(CX - hw, Y0, 2 * hw, Y1 - Y0, 14, pack(8, 10, 14));
  gfx->drawRoundRect(CX - hw, Y0, 2 * hw, Y1 - Y0, 14, dim(C_PRI, 0.6f));
  markDirty(CX - hw, Y0, CX + hw, Y1);
  drawText(F_LABEL, dmTag, CX, Y0 + (Y1 - Y0 + capH(F_LABEL)) / 2, C_WHITE, 3);
  snprintf(last, sizeof last, "%s", dmTag); lastHw = hw;
}
