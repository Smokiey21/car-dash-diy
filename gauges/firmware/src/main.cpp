// Gauge box screen (3 per car: LEFT / CENTRE / RIGHT under the climate knobs), gauge build 1 (2026-12-11).
// Forked from the climate-knob screen (build 9): same board (Waveshare ESP32-S3-Touch-AMOLED-1.43, CO5300 or SH8601 panel,
// FT3168 touch), same drawing kit, Wi-Fi update page, boot guard, burn-in guard, rotation. All screens live in ui.h.
// Data: the SHIFT KNOB is the hub (it is the one Bluetooth link to Car Home) and broadcasts over ESP-NOW (tclink.h):
// TCK1 live engine data 5 Hz, TCF1 car info 1 Hz, TCM1 music, TCA1 motion, TCP1 pairing. This screen answers with TCG1
// (hello 1 Hz + touches: music keys, cabin light colour, drive mode, service done). Knob firmware that sends TCF1 / TCM1 /
// TCA1 / TCP1 is the NEXT step; until then those faces show "--" and pairing waits.
// PAIRING: hold 3 s > PAIR while the knob's "pair gauges" is on -> this screen saves the knob's address and from then on
// ignores every other knob (bench knob, test rig). Not paired = listens to any knob, like the climate screens did.
// Serial: i I2C, f redraw, S screenshot, l link status, n / p next / previous face, P next position, M menu, D demo data
// (bench, no knob needed), r / R turn 5 deg, u Wi-Fi update, + / - brightness trim, b boot guard, c panel chip.
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include "Arduino_GFX_Library.h"
#include "TouchDrvFT6X36.hpp"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <WebServer.h>
#include <esp_ota_ops.h>
#include "tclink.h"
static const uint8_t GAUGE_FW = 8;      // b8 12-19 ("quickly change all 3 gauges at once from the knob or the head unit"): five sets picked by the drive mode Car Home sends (MODE_FACE in ui.h); a new mode switches every screen to its face in that set at once, also while parked. b7 12-19 (driver in the car: start-up "laggy and not smooth", "easier to swipe"): start-up = the finished picture FADES in on the panel brightness (one small command per step, smooth at any frame rate) instead of ~10 full-screen frames; swipe fires while the finger moves, from 60 px; fault / vitals / music text fits; menu shows frame times. b6 12-19 (driver photo): range face bottom line fits the round screen (ui.h fitLine). b5 12-16 (nothing automatic): no idle half-dim, night only from the screen's own NIGHT drive mode (not the knob's flag). b4 12-11: start-up sweep pre-drawn once (was redrawn every frame = laggy)
// The gauge update page only installs images containing GAUGE_MARKER. The build ALSO carries the climate screen's marker
// on purpose, so the climate update page that is on the boards today accepts this firmware ONCE (first install over
// Wi-Fi, no USB). Never put either string in knob firmware.
extern "C" __attribute__((used)) const char GAUGE_MARKER[] = "TC-GAUGE-FW-V1";
extern "C" __attribute__((used)) const char CLIM_MARKER[] = "TC-CLIMATE-FW-V1";
#include <esp_system.h>
#include <esp_random.h>

static const int QCS = 9, QCLK = 10, QD0 = 11, QD1 = 12, QD2 = 13, QD3 = 14, LRST = 21, LEN = 42, SDA_P = 47, SCL_P = 48;
static const int TCX = 233, TCY = 233;   // touch geometry: the glass centre (the drawing centre CX/CY in ui.h moves a few px)
Arduino_DataBus *bus = new Arduino_ESP32QSPI(QCS, QCLK, QD0, QD1, QD2, QD3);
Arduino_GFX *panel = nullptr;
Arduino_Canvas *gfx = nullptr;
TouchDrvFT6X36 touch;
bool touchOk = false;
Preferences prefs;                      // namespace "climate" kept on purpose: chip, trim, rotation and the update guard's
uint8_t chip = 0;                       // trial slot carry over from the climate firmware on the same board
uint8_t pos = 1;                        // POS_CENTRE; where this screen sits (saved "pos"; 255 in NVS = never set)
bool posSet = false;

#include "ui.h"
static void noteActivity();
static void drawFace();
// ---- touch sampling ----------------------------------------------------------------------------------------------------
// Sampled every loop AND just before/after each full-screen flush (present), so a quick second tap during a redraw is
// not merged into the first. Releases go into a small queue that loop() handles.
struct TouchRel { int sx, sy, ex, ey; uint32_t dur; bool moved, longDone; };
static TouchRel relQ[4]; static uint8_t relN = 0;
static bool tDown = false, tLongDone = false, tMoved = false; static uint32_t tDownAt = 0; static int tsx = 0, tsy = 0, tlx = 0, tly = 0;
static inline int r2c(int x, int y) { return (x - TCX) * (x - TCX) + (y - TCY) * (y - TCY); }   // squared distance from the centre
// ---- picture rotation (build 9, 11-30): the screen tray screws on and stops at any angle, so the whole picture can be
// turned to upright (menu > ROTATE, saved as NVS "rot", degrees). Drawing stays upright in FB; present() pushes a rotated
// copy; touches are turned back the same way, so every touch area keeps working.
static int16_t rotDeg = 0; static uint16_t *ROTBUF = nullptr; static bool rotOn = false; static void drawRotate();
static int32_t rotC = 65536, rotS = 0;                                   // cos / sin x 65536
static void rotSet(int d) { rotDeg = (int16_t)(((d % 360) + 360) % 360); float a = rotDeg * 0.0174533f; rotC = lroundf(cosf(a) * 65536); rotS = lroundf(sinf(a) * 65536); }
static int rawX = 0, rawY = 0;                                         // last touch, screen coordinates (not turned back)
static void rotRender() {                                              // ROTBUF(o) = FB(R(-a)(o - c) + c), nearest pixel
  if (rotDeg == 180) { const uint16_t *f = FB + W * H; for (int i = 0; i < W * H; i++) ROTBUF[i] = *--f; return; }   // b4: outer boards, plain reverse (fast)
  for (int oy = 0; oy < H; oy++) {
    int dy = oy - TCY;
    int32_t ux = -rotC * TCX + rotS * dy + TCX * 65536 + 32768, uy = rotS * TCX + rotC * dy + TCY * 65536 + 32768;
    uint16_t *o = ROTBUF + oy * W;
    for (int ox = 0; ox < W; ox++, ux += rotC, uy -= rotS) {
      int x = ux >> 16, y = uy >> 16;
      o[ox] = ((unsigned)x < (unsigned)W && (unsigned)y < (unsigned)H) ? FB[y * W + x] : 0;
    }
  }
}
static void sampleTouch() {
  if (!touchOk) return;
  int16_t x[1], y[1];
  bool now = touch.getPoint(x, y, 1) > 0; uint32_t t = millis();
  if (now) {
    rawX = x[0]; rawY = y[0];
    if (rotDeg) { int dx = x[0] - TCX, dy = y[0] - TCY;                 // screen -> drawing: R(-a)
      x[0] = (int16_t)(TCX + ((rotC * dx + rotS * dy) >> 16)); y[0] = (int16_t)(TCY + ((-rotS * dx + rotC * dy) >> 16)); }
  }
  if (now && !tDown) { noteActivity(); tDownAt = t; tLongDone = false; tMoved = false; tsx = tlx = x[0]; tsy = tly = y[0]; }
  if (now) { tlx = x[0]; tly = y[0]; if (abs(tlx - tsx) > 25 || abs(tly - tsy) > 25) tMoved = true; }
  if (!now && tDown && relN < 4) relQ[relN++] = {tsx, tsy, tlx, tly, t - tDownAt, tMoved, tLongDone};
  tDown = now;
}
static void present() {
  sampleTouch();
  if (rotDeg && ROTBUF) { rotRender(); panel->draw16bitRGBBitmap(0, 0, ROTBUF, W, H); } else gfx->flush();
  sampleTouch();
}


// ---- what is on screen ------------------------------------------------------------------------------------------------
static bool linked = false, warnShown = false;
static uint8_t warnBits = 0, warnDismissed = 0;
static uint32_t linkLostUntil = 0;
static float startFade = 1; static void applyBright();                 // b7: 0..1 while the start-up picture fades in, else 1
static uint32_t stN = 0, stDraw = 0, stPush = 0, fcDraw = 0, fcPush = 0;   // b7: start-up frames (count, total ms) + the last face frame, shown in the menu
static bool dirty = false; static uint32_t lastDraw = 0, frameDraw = 0, framePush = 0;   // last frame: ms drawing / ms sending (serial l)
static uint32_t confirmUntil = 0;                                      // service face "tap again"
static bool otaOn = false, menuOn = false, pairOn = false, pairDone = false; static uint32_t menuUntil = 0, pairUntil = 0, pairDoneUntil = 0;
static void drawFace() {
  if (rotOn) { drawRotate(); return; }
  warnShown = (warnBits & ~warnDismissed) != 0;
  ui.pos = pos; ui.linked = linked; ui.warn = warnBits & ~warnDismissed; ui.linkLost = linkLostUntil != 0;
  ui.confirm = confirmUntil && (int32_t)(millis() - confirmUntil) < 0;
  uint32_t t0 = millis(); uiDraw(); uint32_t t1 = millis(); present(); dirty = false; lastDraw = millis();
  frameDraw = t1 - t0; framePush = lastDraw - t1;
  if (ui.scene == SC_START) { stN++; stDraw += frameDraw; stPush += framePush; } else { fcDraw = frameDraw; fcPush = framePush; }
}

// ---- link to the shift knob (lib/tclink/tclink.h) ---------------------------------------------------------------------
static portMUX_TYPE rxMux = portMUX_INITIALIZER_UNLOCKED;
static TcHubPkt hubRx; static TcCarPkt carRx; static TcMusicPkt musRx; static TcMotionPkt motRx;
static volatile bool hubNew = false, carNew = false, musNew = false, motNew = false;
static volatile uint32_t hubAt = 0, carAt = 0, musAt = 0, motAt = 0;
static volatile bool pairHeard = false; static uint8_t pairMac[6], pairChan = TCLINK_CHANNEL;
static uint8_t knobMac[6]; static bool paired = false;
static uint8_t chan = TCLINK_CHANNEL; static uint32_t hops = 0, pktCount = 0, otherKnob = 0;
static uint8_t curBright = 60;          // boot dim until the knob links and sends its brightness
static float brightTrim = 1.0f;
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *d, int n) {
  if (n < 4) return;
  if (n == (int)sizeof(TcPairPkt) && !memcmp(d, "TCP1", 4)) {          // pairing is accepted from any knob, only in PAIR mode
    if (pairOn && !pairHeard) { memcpy(pairMac, info->src_addr, 6); pairChan = ((const TcPairPkt *)d)->channel; pairHeard = true; }
    return;
  }
  if (paired && memcmp(info->src_addr, knobMac, 6)) { otherKnob++; return; }   // a different knob: not ours
  uint32_t t = millis();
  portENTER_CRITICAL(&rxMux);
  if (n == (int)sizeof(TcHubPkt) && !memcmp(d, "TCK1", 4)) { memcpy(&hubRx, d, n); hubAt = t; hubNew = true; }
  else if (n == (int)sizeof(TcCarPkt) && !memcmp(d, "TCF1", 4)) { memcpy(&carRx, d, n); carAt = t; carNew = true; }
  else if (n == (int)sizeof(TcMusicPkt) && !memcmp(d, "TCM1", 4)) { memcpy(&musRx, d, n); musAt = t; musNew = true; }
  else if (n == (int)sizeof(TcMotionPkt) && !memcmp(d, "TCA1", 4)) { memcpy(&motRx, d, n); motAt = t; motNew = true; }
  portEXIT_CRITICAL(&rxMux);
}
// touches go out 3 times 40 ms apart with one pressId; the knob acts once per id
static uint8_t pressId = 0, repEvent = 0, repArg = 0, repLeft = 0; static uint32_t repAt = 0;
static void sendGauge(uint8_t ev, uint8_t arg) {
  TcGaugePkt p = {{'T', 'C', 'G', '1'}, posSet ? pos : (uint8_t)255, GAUGE_FW, ev, arg, pressId, (uint8_t)paired};
  esp_now_send(BCAST, (const uint8_t *)&p, sizeof p);
}
static void gaugeEvent(uint8_t ev, uint8_t arg) { pressId++; repEvent = ev; repArg = arg; repLeft = 2; repAt = millis() + 40; sendGauge(ev, arg); Serial.printf("touch event %d arg %d%s\n", ev, arg, linked ? "" : " (no knob heard)"); }
static void repeatStep() { if (repLeft && (int32_t)(millis() - repAt) >= 0) { repLeft--; repAt = millis() + 40; sendGauge(repEvent, repArg); } }
static void linkInit() {
  WiFi.mode(WIFI_STA); WiFi.disconnect();
  esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("esp-now init failed"); return; }
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t pi = {}; memcpy(pi.peer_addr, BCAST, 6); pi.channel = 0; pi.ifidx = WIFI_IF_STA; esp_now_add_peer(&pi);
}
// Channel hunt (only when nothing is heard): a PAIRED screen waits 10 s on its saved channel first (the knob in the car is
// always on 6; a short drop-out heals itself), an unpaired one 5 s. Then 6,1,6,2,...,6,13 every 450 ms.
static uint8_t huntChan() {
  static uint32_t n = 0; static uint8_t other = 0;
  if (++n & 1) { other = other % 13 + 1; if (other == TCLINK_CHANNEL) other = other % 13 + 1; return other; }
  return TCLINK_CHANNEL;
}
static void applyBright();
static void pushHist() {                                               // battery sparkline: one point every 12.5 s (10 min)
  static uint32_t last = 0; uint32_t t = millis();
  if (!ui.hubHave || !ui.hub.volt10 || (last && t - last < 12500)) return;
  last = t; int v = ui.hub.volt10 - 100; v = v < 0 ? 0 : v > 255 ? 255 : v;
  if (ui.vHistN < HIST) ui.vHist[ui.vHistN++] = (uint8_t)v; else { memmove(ui.vHist, ui.vHist + 1, HIST - 1); ui.vHist[HIST - 1] = (uint8_t)v; }
  if (ui.face == FC_BATTERY || ui.face == FC_HEALTH) dirty = true;
}
static void linkStep() {
  uint32_t t = millis(), at = hubAt;
  bool fresh = at && (int32_t)(t - at) < 3000;
  bool hunt = !fresh && (int32_t)(t - at) > (paired ? 10000 : 5000);
  static uint32_t lastHop = 0, lastHello = 0;
  if (hunt && !otaOn && t - lastHop >= 450) { lastHop = t; chan = huntChan(); esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE); hops++; }
  if (t - lastHello > 1000) { lastHello = t; sendGauge(GEV_HELLO, 0); }
  if (fresh != linked) {
    linked = fresh; dirty = true; noteActivity();
    if (fresh) linkLostUntil = 0;
    else if (warnBits & ~warnDismissed) linkLostUntil = t + 3000;
    else { warnBits = 0; warnDismissed = 0; }
  }
  if (linkLostUntil && (int32_t)(t - linkLostUntil) >= 0) { linkLostUntil = 0; warnBits = 0; warnDismissed = 0; dirty = true; }
  if (hubNew) {
    TcHubPkt h; portENTER_CRITICAL(&rxMux); memcpy(&h, &hubRx, sizeof h); hubNew = false; portEXIT_CRITICAL(&rxMux);
    pktCount++;
    bool ch = !ui.hubHave || h.coolC != ui.hub.coolC || h.volt10 != ui.hub.volt10 || h.link != ui.hub.link || h.gear != ui.hub.gear ||
              ((ui.face == FC_RPM) && h.rpm / 50 != ui.hub.rpm / 50);
    ui.hub = h; ui.hubHave = true; if (ch) dirty = true;
    RGB p = {h.pri[0], h.pri[1], h.pri[2]}, q = {h.sec[0], h.sec[1], h.sec[2]};
    if (memcmp(&p, &C_PRI, 3) || memcmp(&q, &C_SEC, 3)) { C_PRI = p; C_SEC = q; dirty = true; }
    bool night = ui.carHave && ui.car.driveMode == 2;                  // b5: manual NIGHT drive mode only
    if (night != nightOn) { setNight(night); dirty = true; }
    uint8_t b = h.bright < 10 ? 10 : h.bright;
    if (b != curBright) { curBright = b; applyBright(); }
    if (h.warn != warnBits) {
      uint8_t newBits = h.warn & ~warnBits;
      warnBits = h.warn; warnDismissed &= warnBits; dirty = true; noteActivity();
      if (newBits && menuOn) { menuOn = false; Serial.println("warning: menu closed"); }
    }
    if (warnBits) { ui.warnCool = h.coolC; ui.warnVolt = h.volt10; }
    pushHist();
  }
  if (carNew) {
    TcCarPkt c; portENTER_CRITICAL(&rxMux); memcpy(&c, &carRx, sizeof c); carNew = false; portEXIT_CRITICAL(&rxMux);
    TcCarPkt old = ui.car; c.seq = old.seq;                              // compare without the sequence number
    if (!ui.carHave || memcmp(&c, &old, sizeof c)) dirty = true;
    ui.car = c; ui.carHave = true;
  }
  if (musNew) {
    TcMusicPkt m; portENTER_CRITICAL(&rxMux); memcpy(&m, &musRx, sizeof m); musNew = false; portEXIT_CRITICAL(&rxMux);
    if (!ui.musicHave || memcmp(&m, &ui.music, sizeof m)) { ui.music = m; ui.musicHave = true; if (ui.face == FC_MUSIC) dirty = true; }
  }
  if (motNew) {
    TcMotionPkt m; portENTER_CRITICAL(&rxMux); memcpy(&m, &motRx, sizeof m); motNew = false; portEXIT_CRITICAL(&rxMux);
    ui.motion = m; ui.motionHave = true;
    int8_t gx = (int8_t)constrain(m.gxMilli / 10, -127, 127), gy = (int8_t)constrain(m.gyMilli / 10, -127, 127);
    if (ui.gHistN < HIST) { ui.gHist[ui.gHistN][0] = gx; ui.gHist[ui.gHistN][1] = gy; ui.gHistN++; }
    else { memmove(ui.gHist, ui.gHist + 1, sizeof ui.gHist[0] * (HIST - 1)); ui.gHist[HIST - 1][0] = gx; ui.gHist[HIST - 1][1] = gy; }
    if (ui.face == FC_GFORCE) dirty = true;
  }
  if (ui.carHave && t - carAt > 5000) { ui.carHave = false; dirty = true; }        // stale car info -> "--"
  if (ui.musicHave && t - musAt > 8000) { ui.musicHave = false; if (ui.face == FC_MUSIC) dirty = true; }
  if (ui.motionHave && t - motAt > 2000) { ui.motionHave = false; if (ui.face == FC_GFORCE) dirty = true; }
}

// ---- scenes: what all three screens show together ----------------------------------------------------------------------
// START-UP: the sweep starts when this screen first hears the knob (all three hear the same packet, so they move
// together) or 6 s after power-up without a knob. ENGINE OFF: the engine stopped after running -> trip picture 30 s
// (or until tapped), then PARKED. PARKED: key on, engine not running. DAILY / SPIRITED: engine running, by drive mode.
static uint32_t startAt = 0, keyOffUntil = 0; static bool running = false;
static uint8_t sceneNow() {
  uint32_t t = millis();
  if (startAt == 0 && (hubAt || t > 6000)) startAt = t;
  if (startAt == 0 || t - startAt < 3300) return SC_START;
  if (keyOffUntil && (int32_t)(t - keyOffUntil) < 0) return SC_KEYOFF;
  if (!running) return SC_PARKED;
  return ui.carHave && ui.car.driveMode == 1 ? SC_SPIRITED : SC_DAILY;
}
static void engineStep() {                                             // running = rpm > 300 for 2 s; stopped = 0 rpm for 3 s
  static uint32_t since = 0; static bool want = false;
  uint32_t t = millis();
  bool r = linked && ui.hubHave && ui.hub.link && ui.hub.rpm > 300;
  bool stopped = linked && ui.hubHave && (!ui.hub.link || ui.hub.rpm == 0);
  bool next = running ? !stopped : r;
  if (next == running) { want = running; return; }
  if (want != next) { want = next; since = t; return; }
  if (t - since < (running ? 3000u : 2000u)) return;
  running = next;
  if (!running) {                                                     // engine stopped: freeze the trip numbers
    ui.offMi10 = ui.carHave ? ui.car.tripMi10 : 0xFFFF; ui.offMpg10 = ui.carHave ? ui.car.tripMpg10 : 0xFFFF; ui.offMin = ui.carHave ? ui.car.tripMin : 0xFFFF;
    keyOffUntil = t + 30000;
  }
  Serial.printf("engine %s\n", running ? "running" : "stopped");
}
static uint8_t lastScene = 255;
// b8: this screen's face for the scene: the parked set when the engine is off, else the set of the drive mode in force
static uint8_t curMode() { uint8_t m = ui.carHave ? ui.car.driveMode : 0; return m < MODE_SETS ? m : 0; }
static uint8_t homeFace(uint8_t scene) { return scene == SC_PARKED ? SCENE_FACE[2][pos] : MODE_FACE[curMode()][pos]; }
static void sceneStep() {
  engineStep();
  uint8_t s = sceneNow();
  static uint8_t lastMode = 255;                                        // b8: a new drive mode = all three screens to that set, at once
  if (ui.carHave && ui.car.driveMode != lastMode) {
    bool first = lastMode == 255; lastMode = ui.car.driveMode;
    if (!first && s <= SC_PARKED && !menuOn && !otaOn) { ui.face = MODE_FACE[curMode()][pos]; dirty = true; noteActivity(); Serial.printf("mode %d face %s\n", lastMode, FACE_NAME[ui.face]); }
  }
  if (s == SC_START && startAt && !otaOn && !menuOn) {              // b7: draw the finished picture once, dark, then fade it in
    static uint32_t shownAt = 0, fadeFrom = 0;
    if (ui.anim != 1) { ui.anim = 1; startFade = 0; if (panel) applyBright(); dirty = true; shownAt = millis(); fadeFrom = 0; }
    else if (startFade < 1 && lastDraw > shownAt) {
      if (!fadeFrom) fadeFrom = millis();
      float f = (millis() - fadeFrom) / 900.0f; f = f > 1 ? 1 : f; f = f * f * (3 - 2 * f);
      if (f >= 1 || f - startFade >= 0.008f) { startFade = f >= 1 ? 1 : f; if (panel) applyBright(); }
    }
  }
  if (s != SC_START && startFade < 1) { startFade = 1; if (panel) applyBright(); }
  if (s != lastScene) {
    lastScene = s; ui.scene = s; dirty = true; noteActivity();
    if (s <= SC_PARKED) ui.face = homeFace(s);                          // a new scene: every screen back to its face
    Serial.printf("scene %d face %s\n", s, FACE_NAME[ui.face]);
  }
}

static void setBright(uint8_t b) { if (chip) ((Arduino_SH8601 *)panel)->setBrightness(b); else ((Arduino_CO5300 *)panel)->setBrightness(b); }
// ---- burn-in protection (unchanged from the climate screen) -------------------------------------------------------------
static const uint32_t IDLE_DIM_MS = 120000, SHIFT_MS = 180000;
static uint32_t lastActivity = 0; static bool idleDim = false;
static const int8_t SHIFT_PAT[8][2] = {{0, 0}, {2, 1}, {3, -1}, {1, -3}, {-1, -2}, {-3, 0}, {-2, 2}, {0, 3}};
static void applyBright() {
  int b = (int)lroundf(curBright * brightTrim * startFade);          // b5: no idle half-dim
  int lo = startFade < 1 ? 1 : 5;
  setBright((uint8_t)(b < lo ? lo : b > 255 ? 255 : b));
}
static void noteActivity() { lastActivity = millis(); if (idleDim) { idleDim = false; if (panel) applyBright(); } }
static void burnInStep(uint32_t t) {
  static uint32_t lastShift = 0; static uint8_t step = 0;
  if (t - lastShift >= SHIFT_MS && !otaOn && !menuOn) { lastShift = t; step = (step + 1) % 8; uiShift(SHIFT_PAT[step][0], SHIFT_PAT[step][1]); dirty = true; }
}
static uint32_t otaUntil = 0;
static WebServer *ota = nullptr; static char code[9] = "";
static esp_ota_handle_t oh = 0; static const esp_partition_t *opart = nullptr; static bool oerr = false; static uint32_t ogot = 0;
static const char *owhy = "";
static void makeCode() {
  static const char A[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";   // 32 symbols, no I/O/0/1
  for (int i = 0; i < 8; i++) code[i] = A[esp_random() % 32]; code[8] = 0;   // hardware RNG (radio is on = true random)
}
static bool imageContains(const esp_partition_t *p, uint32_t len, const char *mk) {
  static uint8_t buf[4096 + 32]; size_t ml = strlen(mk);
  for (uint32_t off = 0; off < len; off += 4096 - 32) {             // overlapping windows so a marker on a seam is found
    size_t n = min((uint32_t)sizeof buf, len - off);
    if (esp_partition_read(p, off, buf, n) != ESP_OK) return false;
    for (size_t i = 0; i + ml <= n; i++) if (buf[i] == mk[0] && !memcmp(buf + i, mk, ml)) return true;
  }
  return false;
}
static const char OTA_PAGE[] PROGMEM = R"H(<!doctype html><meta name=viewport content="width=device-width,initial-scale=1"><body style="background:#07080d;color:#fff;font:16px system-ui;padding:20px">
<h2 style="color:#19d3ff">DashKnob gauge screen</h2><p>Install gauge firmware (.bin)</p><input type=file id=f><p><button onclick="go()" style="font-size:18px;padding:10px 18px">Install</button></p><p id=s></p>
<script>async function go(){const f=document.getElementById('f').files[0];if(!f)return;const c=prompt('Code shown on the screen');s.textContent='Sending...';const d=new FormData();d.append('f',f);
const r=await fetch('/update?k='+encodeURIComponent((c||'').toUpperCase()),{method:'POST',body:d});s.textContent=r.ok?'Installed - restarting':'Refused: '+await r.text()}</script>)H";
static void drawOta(const char *msg) { uiOta(pos, code, msg); present(); }
static void otaFinish() {                                            // POST done: check everything, then arm the guard
  const char *why = owhy; const char *scr = "FAILED - RETRY";
  if (!oerr) {
    if (ogot < 65536) { esp_ota_abort(oh); why = "file too small"; }
    else if (esp_ota_end(oh) != ESP_OK) {                              // esp_ota_end frees the handle either way
      uint8_t pt[2] = {0, 0}; esp_partition_read(opart, 0x8000, pt, 2);   // a FULL (USB) image has its partition table at 0x8000
      if (pt[0] == 0xAA && pt[1] == 0x50) { why = "this is the USB (FULL) file - use the WIFI-INSTALL file"; scr = "USE WIFI-INSTALL FILE"; }
      else why = "not a valid firmware image";
    }
    else if (!imageContains(opart, ogot, GAUGE_MARKER)) { why = "not gauge firmware (climate, knob or other file?)"; scr = "WRONG FILE"; }
    else {
      const esp_partition_t *run = esp_ota_get_running_partition();
      prefs.putString("trial", opart->label); prefs.putString("prev", run ? run->label : ""); prefs.putUChar("bootfail", 0);
      if (esp_ota_set_boot_partition(opart) != ESP_OK) { prefs.remove("trial"); why = "could not select the new firmware"; }
      else { ota->send(200, "text/plain", "ok"); drawOta("INSTALLED"); Serial.printf("update ok: %u bytes -> %s\n", (unsigned)ogot, opart->label); delay(600); ESP.restart(); return; }
    }
  }
  oerr = true;                                                       // handle is closed; a new upload starts clean
  Serial.printf("update refused: %s\n", why);
  ota->send(400, "text/plain", why); drawOta(scr);
}
static void otaStart() {
  if (otaOn) return;
  makeCode();                                                        // new code every time update mode starts
  char ss[24]; snprintf(ss, sizeof ss, "DASHKNOB GAUGE %c", "LCR"[pos % 3]);
  WiFi.mode(WIFI_AP_STA); WiFi.softAP(ss, code, chan, 0, 2);
  if (!ota) {
    ota = new WebServer(80);
    ota->on("/", [] { otaUntil = millis() + 600000; ota->send_P(200, "text/html", OTA_PAGE); });
    ota->on("/update", HTTP_POST, otaFinish, [] {
      HTTPUpload &u = ota->upload();
      if (u.status == UPLOAD_FILE_START) {
        ogot = 0; owhy = ""; oerr = ota->arg("k") != code; if (oerr) owhy = "wrong code";
        opart = esp_ota_get_next_update_partition(nullptr);
        if (!oerr && (!opart || esp_ota_begin(opart, OTA_SIZE_UNKNOWN, &oh) != ESP_OK)) { oerr = true; owhy = "could not start the update"; }
        if (!oerr) drawOta("RECEIVING");
      }
      else if (u.status == UPLOAD_FILE_WRITE && !oerr) {
        if (ogot + u.currentSize > opart->size) { oerr = true; owhy = "file too big for the firmware slot"; esp_ota_abort(oh); }
        else if (esp_ota_write(oh, u.buf, u.currentSize) != ESP_OK) { oerr = true; owhy = "write failed"; esp_ota_abort(oh); }
        else ogot += u.currentSize;
      }
      else if (u.status == UPLOAD_FILE_ABORTED && !oerr) { oerr = true; owhy = "upload cut off"; esp_ota_abort(oh); }
    });
  }
  ota->begin(); otaOn = true; otaUntil = millis() + 600000; drawOta("HOLD TO CANCEL");
  Serial.printf("\ngauge update mode: wifi %s code %s\n", ss, code);
}

// ---- BOOT GUARD (ported from the knob, build 5) ------------------------------------------------------------------------
// Every crash / watchdog / brown-out start counts in NVS; 20 s of uptime clears the count. After a Wi-Fi update the new
// slot is a TRIAL: if it gets 2 bad starts in a row (before surviving 20 s) the screen switches back to the previous
// slot and restarts. Surviving 20 s confirms the trial. Note a brown-out counts as bad (cranking can cause two).
static uint8_t bootFails = 0; static esp_reset_reason_t bootWhy = ESP_RST_UNKNOWN;
static const char *resetName(esp_reset_reason_t r) {
  switch (r) { case ESP_RST_POWERON: return "POWER ON"; case ESP_RST_SW: return "RESTART"; case ESP_RST_PANIC: return "CRASH"; case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG";
               case ESP_RST_BROWNOUT: return "BROWNOUT"; case ESP_RST_USB: return "USB"; case ESP_RST_DEEPSLEEP: return "SLEEP"; default: return "OTHER"; }
}
static void bootGuard() {
  bootWhy = esp_reset_reason();
  bool bad = bootWhy == ESP_RST_PANIC || bootWhy == ESP_RST_INT_WDT || bootWhy == ESP_RST_TASK_WDT || bootWhy == ESP_RST_WDT || bootWhy == ESP_RST_BROWNOUT;
  bootFails = bad ? (uint8_t)min(255, prefs.getUChar("bootfail", 0) + 1) : 0;
  prefs.putUChar("bootfail", bootFails);
  const esp_partition_t *run = esp_ota_get_running_partition();
  String trial = prefs.getString("trial", ""), prev = prefs.getString("prev", "");
  Serial.printf("start reason %s, bad starts in a row %d, slot %s, trial %s\n", resetName(bootWhy), bootFails, run ? run->label : "?", trial.length() ? trial.c_str() : "-");
  if (!trial.length()) return;
  if (!run || trial != run->label) { prefs.remove("trial"); return; }   // running something else (e.g. a USB flash)
  if (bootFails < 2) return;
  const esp_partition_t *back = prev.length() ? esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_ANY, prev.c_str()) : nullptr;
  prefs.remove("trial"); prefs.putUChar("bootfail", 0);
  if (back && back != run && esp_ota_set_boot_partition(back) == ESP_OK) { Serial.printf("new firmware keeps crashing -> back to %s\n", back->label); delay(100); ESP.restart(); }
  Serial.println("new firmware keeps crashing but no previous slot to go back to");
}
static void bootGuardStep(uint32_t t) {
  static bool cleared = false;
  if (cleared || t < 20000) return;
  cleared = true;
  if (bootFails) prefs.putUChar("bootfail", 0);
  if (prefs.isKey("trial")) { prefs.remove("trial"); Serial.println("new firmware confirmed (20 s up)"); }
}

// ---- hold 3 s = menu: position (saved), PAIR, ROTATE, UPDATE --------------------------------------------------------------
static void drawMenu() {
  uiMenu(pos, paired);
  char b[40]; snprintf(b, sizeof b, "B%d  %lu+%lu MS", GAUGE_FW, (unsigned long)fcDraw, (unsigned long)fcPush);   // build + last face frame: draw + send
  drawText(F_SMALL, b, CX, CY - 178, C_MUTED, 1);
  present();
}
static void drawPair() { uiPair(pairOn ? (int)((pairUntil - millis()) / 1000) : 0, pairDone); present(); }
static void setPos(uint8_t p) {
  pos = p % 3; posSet = true; prefs.putUChar("pos", pos);
  rotSet(pos == POS_CENTRE ? 0 : 180); prefs.putShort("rot", rotDeg);  // outer boards sit USB-C up in the v27 plate
  if (ui.scene <= SC_PARKED) ui.face = SCENE_FACE[ui.scene][pos];
  ui.pos = pos; uiStartPrepare();                                     // the sweep is a different part on each position
  Serial.printf("\nposition %s, rotation %d\n", POS_NAME[pos], rotDeg);
}
static void pairStart() { pairOn = true; pairDone = false; pairHeard = false; pairUntil = millis() + 60000; drawPair(); Serial.println("\npairing: waiting for the knob (60 s)"); }
static void pairStep() {
  uint32_t t = millis();
  if (pairOn) {
    if (pairHeard) {
      memcpy(knobMac, pairMac, 6); paired = true; prefs.putBytes("knob", knobMac, 6); prefs.putUChar("kchan", pairChan);
      chan = pairChan; esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE);
      pairOn = false; pairDone = true; pairDoneUntil = t + 2500; drawPair(); gaugeEvent(GEV_PAIRED, pos);
      Serial.printf("paired with knob %02X:%02X:%02X:%02X:%02X:%02X ch %d\n", knobMac[0], knobMac[1], knobMac[2], knobMac[3], knobMac[4], knobMac[5], chan);
    } else if ((int32_t)(t - pairUntil) > 0) { pairOn = false; drawFace(); Serial.println("pairing: timed out"); }
    else { static uint32_t last = 0; if (t - last > 1000) { last = t; drawPair(); } }
  }
  if (pairDone && (int32_t)(t - pairDoneUntil) > 0) { pairDone = false; drawFace(); }
}
static void otaStart();
// ---- ROTATE mode: drag a finger round the edge to turn the picture; tap the middle = keep it -------------------------
static bool rotDrag = false; static int16_t rotFrom = 0; static float rotAng0 = 0; static uint32_t rotUntil = 0, rotDrawn = 0;
static void drawRotate() { uiRotate(rotDeg); present(); rotDrawn = millis(); }
static void rotStart() { rotOn = true; rotDrag = false; rotUntil = millis() + 30000; drawRotate(); Serial.printf("\nrotate mode (%d deg)\n", rotDeg); }
static void rotStop(bool keep) {
  if (keep) prefs.putShort("rot", rotDeg); else rotSet(prefs.getShort("rot", 0));
  rotOn = false; drawFace(); Serial.printf("\nrotation %d deg %s\n", rotDeg, keep ? "saved" : "cancelled");
}
static float rotAngPrev = 0, rotAcc = 0;
static void rotStep() {                                                // called from loop() while rotOn
  uint32_t t = millis();
  if (tDown) {
    int dx = rawX - TCX, dy = rawY - TCY; float a = atan2f((float)dy, (float)dx);
    if (!rotDrag) { if (dx * dx + dy * dy > 100 * 100) { rotDrag = true; rotFrom = rotDeg; rotAngPrev = a; rotAcc = 0; } }
    else {
      float da = a - rotAngPrev; if (da > 3.14159f) da -= 6.28319f; if (da < -3.14159f) da += 6.28319f;
      rotAngPrev = a; rotAcc += da * 57.2958f;
      int d = (((rotFrom + (int)lroundf(rotAcc)) % 360) + 360) % 360;
      if (d != rotDeg) { rotSet(d); if (t - rotDrawn > 50) drawRotate(); }
      rotUntil = t + 30000;
    }
  } else if (rotDrag) { rotDrag = false; drawRotate(); }
  if ((int32_t)(t - rotUntil) > 0) rotStop(true);                       // left alone 30 s: keep what is shown
}
static void menuTap(int x, int y) {
  menuUntil = millis() + 15000;
  for (int i = 0; i < 3; i++) if (abs(x - TCX) <= MENU_ROW_HALF + 14 && abs(y - (TCY + MENU_ROW_DY[i])) <= 27) { setPos(i); menuOn = false; drawFace(); return; }
  if (abs(x - TCX) <= MENU_PAIR_HALF + 10 && y >= TCY + MENU_PAIR_DY - 36 && y <= TCY + MENU_PAIR_DY + MENU_PAIR_R + 8) { menuOn = false; pairStart(); return; }
  if (abs(x - TCX) <= MENU_BOT_DX + MENU_BOT_HALF + 14 && y > TCY + MENU_PAIR_DY + MENU_PAIR_R + 8 && y <= TCY + MENU_UPD_DY + 32) {
    menuOn = false; if (x < TCX) rotStart(); else otaStart(); return;
  }
  menuOn = false; drawFace();
}
static void otaStop() { if (!otaOn) return; ota->stop(); WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE); otaOn = false; drawFace(); }

// ---- bench: demo data without a knob (serial D toggles) ----------------------------------------------------------------
static bool demoOn = false;
static void demoStep() {
  if (!demoOn) return;
  static uint32_t last = 0; uint32_t t = millis(); if (t - last < 200) return; last = t;
  float s = t / 1000.0f;
  portENTER_CRITICAL(&rxMux);
  memset(&hubRx, 0, sizeof hubRx); memcpy(hubRx.magic, "TCK1", 4); memcpy(hubRx.pri, &C_PRI, 3); memcpy(hubRx.sec, &C_SEC, 3);
  hubRx.bright = 200; hubRx.link = 1; hubRx.rpm = (uint16_t)(2500 + 2000 * sinf(s / 3)); hubRx.kph = 70; hubRx.gear = 4; hubRx.coolC = 89; hubRx.volt10 = 141 + (int)(2 * sinf(s));
  hubAt = t; hubNew = true;
  memset(&carRx, 0, sizeof carRx); memcpy(carRx.magic, "TCF1", 4);
  carRx.fuelPct = 48; carRx.rangeMi = 214; carRx.tripMi10 = 427; carRx.tripMpg10 = 314; carRx.tripMin = 51; carRx.svcMi = 420; strcpy(carRx.svcName, "OIL CHANGE");
  carRx.dtcCount = 1; strcpy(carRx.dtc, "P0420"); strcpy(carRx.dtcText, "Catalytic converter not cleaning well"); carRx.dtcSafe = 1;
  carRx.restV10 = 126; carRx.crankV10 = 109; carRx.iatC = 22; carRx.loadPct = 38; carRx.throttlePct = 22; carRx.timingDeg = 14;
  carRx.psi[0] = 34; carRx.psi[1] = 35; carRx.psi[2] = 33; carRx.psi[3] = 27; carRx.hour = 21; carRx.minute = (uint8_t)((t / 60000) % 60); carRx.month = 12; carRx.day = 11; carRx.wday = 4; carRx.outC = 1;
  carRx.driveMode = ui.carHave ? ui.car.driveMode : 0; carRx.lightsPct = 80; carRx.lightsRgb[0] = 25; carRx.lightsRgb[1] = 211; carRx.lightsRgb[2] = 255; carRx.sprintMs = 7440; carRx.sprintBestMs = 7210;
  carAt = t; carNew = true;
  memset(&musRx, 0, sizeof musRx); memcpy(musRx.magic, "TCM1", 4); musRx.playing = 1; musRx.posS = (uint16_t)((t / 1000) % 243); musRx.durS = 243;
  strcpy(musRx.title, "Midnight City"); strcpy(musRx.artist, "M83"); strcpy(musRx.source, "SPOTIFY"); musAt = t; musNew = true;
  memcpy(motRx.magic, "TCA1", 4); motRx.gxMilli = (int16_t)(500 * sinf(s)); motRx.gyMilli = (int16_t)(400 * cosf(s * 0.7f)); motRx.peakMilli = 910; motAt = t; motNew = true;
  portEXIT_CRITICAL(&rxMux);
}
static void i2cScan() {
  Serial.printf("\npanel chip setting: %s\nI2C:", chip ? "SH8601" : "CO5300");
  for (int a = 8; a < 120; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) Serial.printf(" %02X", a); }
  Serial.printf("  (expect 38 touch, 51 RTC, 6B/6A IMU)  touch %s\n", touchOk ? "OK" : "not found");
}


void setup() {
  Serial.setTxBufferSize(16384);
  Serial.begin(115200);
  prefs.begin("climate", false);
  bootGuard();                                                    // may switch back to the previous firmware and restart
  chip = prefs.getUChar("chip", 0) & 1;
  uint8_t ps = prefs.getUChar("pos", 255); posSet = ps < 3; pos = posSet ? ps : POS_CENTRE;
  paired = prefs.getBytesLength("knob") == 6 && prefs.getBytes("knob", knobMac, 6) == 6;
  if (paired) chan = prefs.getUChar("kchan", TCLINK_CHANNEL);
  brightTrim = prefs.getFloat("trim", 1.0f); if (!(brightTrim >= 0.2f && brightTrim <= 2.0f)) brightTrim = 1.0f;
  pinMode(LEN, OUTPUT); digitalWrite(LEN, HIGH);                  // AMOLED power enable
  delay(20);
  if (chip) panel = new Arduino_SH8601(bus, LRST, 0, W, H);
  else panel = new Arduino_CO5300(bus, LRST, 0, W, H, 6, 0, 0, 0);
  gfx = new Arduino_Canvas(W, H, panel);
  if (!gfx->begin(40000000)) Serial.println("display init failed");
  FB = gfx->getFramebuffer();
  ROTBUF = (uint16_t *)ps_malloc((size_t)W * H * 2);
  rotSet(prefs.getShort("rot", posSet && pos != POS_CENTRE ? 180 : 0));
  applyBright();
  Wire.begin(SDA_P, SCL_P);
  touchOk = touch.begin(Wire, 0x38, SDA_P, SCL_P);
  linkInit();
  lastActivity = millis();
  ui.face = SCENE_FACE[SC_DAILY][pos];
  startCache = (uint16_t *)ps_malloc((size_t)W * H * 2); startOrder = (uint8_t *)ps_malloc((size_t)W * H);
  { uint32_t t0 = millis(); ui.pos = pos; uiStartPrepare(); Serial.printf("start-up sweep prepared in %lu ms\n", (unsigned long)(millis() - t0)); }
  sceneStep(); drawFace();
  i2cScan();
  Serial.printf("(also accepted by the climate update page: %s)\n", CLIM_MARKER);
  Serial.printf("gauge firmware build %d (%s), position %s%s, %s, trim %.2f, rotation %d\n", GAUGE_FW, GAUGE_MARKER, POS_NAME[pos], posSet ? "" : " (not set)",
                paired ? "paired" : "not paired", brightTrim, rotDeg);
  if (!posSet) { menuOn = true; menuUntil = millis() + 60000; drawMenu(); }   // first start: pick LEFT / CENTRE / RIGHT
}

// One finished touch. The gauge box has no ring to grip, so taps count anywhere inside r 225; swipes need > 120 px sideways.
static const int R_TAP = 225, R_SWIPE = 210;
static void faceTap(int x, int y) {
  int dx = x - TCX, dy = y - TCY; float r = sqrtf((float)(dx * dx + dy * dy));
  switch (ui.face) {
    case FC_MUSIC:
      if (dy > -10) { if (dx < -60) gaugeEvent(GEV_PREV, 0); else if (dx > 60) gaugeEvent(GEV_NEXT, 0); else { gaugeEvent(GEV_PLAY, 0); ui.music.playing ^= 1; dirty = true; } }
      return;
    case FC_LIGHTS:
      if (r < 110) gaugeEvent(GEV_LIGHT_TOGGLE, 0);
      else if (r > 150) { float a = atan2f((float)dy, (float)dx) - LIGHT_A0; while (a < 0) a += TAU; gaugeEvent(GEV_LIGHT_COLOUR, (uint8_t)((int)(a / (45 * DEG)) % 8)); }
      return;
    case FC_MODE:
      for (int i = 0; i < 3; i++) if (abs(dx) <= MODE_HALF && abs(dy - MODE_DY[i]) <= MODE_R + 6) { gaugeEvent(GEV_DRIVE_MODE, i); if (ui.carHave) ui.car.driveMode = i; dirty = true; return; }
      return;
    case FC_SERVICE:
      if (!ui.carHave || ui.car.svcMi == 0x7FFF) return;
      if (confirmUntil && (int32_t)(millis() - confirmUntil) < 0) { confirmUntil = 0; gaugeEvent(GEV_SERVICE_DONE, ui.car.svcId); }
      else confirmUntil = millis() + 3000;
      dirty = true; return;
    default:
      if (ui.scene <= SC_PARKED && ui.face != homeFace(ui.scene)) { ui.face = homeFace(ui.scene); dirty = true; }   // tap = home face
  }
}
// b7 ("easier to swipe between screens"): a sideways drag of 60 px (was 120) changes the face, and it changes WHILE
// the finger is still down (swipeLive), not only after the lift. Up to 50 degrees off level still counts.
static const int SWIPE_PX = 60;
static void swipeGo(int dx) {
  if (ui.scene == SC_KEYOFF) keyOffUntil = 0;
  else { ui.face = (ui.face + (dx < 0 ? 1 : FACES - 1)) % FACES; Serial.printf("face %s\n", FACE_NAME[ui.face]); }
  dirty = true;
}
static void swipeLive() {
  if (!tDown || tLongDone || rotOn || menuOn || pairOn || otaOn || warnShown || ui.scene == SC_START) return;
  int dx = tlx - tsx, dy = tly - tsy;
  if (r2c(tsx, tsy) > R_TAP * R_TAP || abs(dx) <= SWIPE_PX || abs(dx) * 5 <= abs(dy) * 6) return;
  tLongDone = true;                                                   // this touch is used up: its release does nothing more
  noteActivity(); swipeGo(dx);
}
static void handleRelease(const TouchRel &r) {
  if (r.longDone) return;
  int sr = r2c(r.sx, r.sy);
  if (rotOn) { if (!r.moved && r.dur < 600 && sr <= 95 * 95) rotStop(true); return; }
  if (menuOn) { if (!r.moved && r.dur < 600 && sr <= R_SWIPE * R_SWIPE) menuTap(r.ex, r.ey); return; }
  if (pairOn) { if (!r.moved && r.dur < 600) { pairOn = false; drawFace(); } return; }
  if (otaOn) return;
  int dx = r.ex - r.sx, dy = r.ey - r.sy;
  noteActivity();
  if (!warnShown && ui.scene != SC_START && r.moved && r.dur < 1500 && sr <= R_TAP * R_TAP && abs(dx) > SWIPE_PX && abs(dx) * 5 > abs(dy) * 6) {   // b7: was 120 px, 2:1, 0.8 s
    swipeGo(dx); return;
  }
  if (r.moved || r.dur < 40 || r.dur >= 600 || sr > R_TAP * R_TAP) return;
  if (warnShown) { warnDismissed |= warnBits; dirty = true; return; }
  if (ui.scene == SC_KEYOFF) { keyOffUntil = 0; return; }
  if (ui.scene == SC_START) return;
  faceTap(r.ex, r.ey);
}

void loop() {
  if (Serial.available()) {
    int c = Serial.read();
    if (c == 'i') i2cScan();
    else if (c == 'f') drawFace();
    else if (c == 'S') { Serial.write((const uint8_t *)"FRAME466", 8); Serial.write((const uint8_t *)FB, (size_t)W * H * 2); Serial.flush(); }   // screenshot
    else if (c == 'l') Serial.printf("\nlink %s ch %d packets %lu hops %lu other-knob %lu %s scene %d face %s warn %d bright %d x %.2f night %d engine %s frame %lu+%lu ms\n",
                                     linked ? "UP" : "searching", chan, (unsigned long)pktCount, (unsigned long)hops, (unsigned long)otherKnob, paired ? "paired" : "unpaired",
                                     ui.scene, FACE_NAME[ui.face], warnBits, curBright, brightTrim, nightOn, running ? "running" : "stopped", (unsigned long)frameDraw, (unsigned long)framePush);
    else if (c == 'n' || c == 'p') { ui.face = (ui.face + (c == 'n' ? 1 : FACES - 1)) % FACES; dirty = true; Serial.printf("\nface %s\n", FACE_NAME[ui.face]); }
    else if (c == 'P') { setPos(pos + 1); dirty = true; }
    else if (c == 'D') { demoOn = !demoOn; Serial.printf("\ndemo data %s\n", demoOn ? "ON" : "off"); }
    else if (c == 'M') { menuOn = true; menuUntil = millis() + 15000; drawMenu(); }
    else if (c == 'r' || c == 'R') { rotSet(rotDeg + (c == 'r' ? 5 : -5)); prefs.putShort("rot", rotDeg); dirty = true; Serial.printf("\nrotation %d deg\n", rotDeg); }
    else if (c == 'u') { if (otaOn) otaStop(); else otaStart(); }
    else if (c == '+' || c == '-') {
      brightTrim += c == '+' ? 0.1f : -0.1f; brightTrim = brightTrim < 0.2f ? 0.2f : brightTrim > 2.0f ? 2.0f : brightTrim;
      prefs.putFloat("trim", brightTrim); applyBright(); Serial.printf("\nbrightness trim %.2f\n", brightTrim);
    }
    else if (c == 'b') Serial.printf("\nstart reason %s, bad starts %d, slot %s, trial %s\n", resetName(bootWhy), bootFails, esp_ota_get_running_partition()->label, prefs.getString("trial", "-").c_str());
    else if (c == 'c') { prefs.putUChar("chip", chip ^ 1); Serial.println("\nswitching panel chip, restarting"); delay(100); ESP.restart(); }
  }
  sampleTouch();
  if (rotOn) rotStep();
  if (!rotOn && tDown && !tLongDone && !tMoved && r2c(tsx, tsy) <= R_TAP * R_TAP && millis() - tDownAt > 3000) {   // hold 3 s
    tLongDone = true; if (otaOn) otaStop(); else if (pairOn) { pairOn = false; drawFace(); } else if (!menuOn) { menuOn = true; menuUntil = millis() + 15000; drawMenu(); }
  }
  swipeLive();
  for (uint8_t i = 0; i < relN; i++) { TouchRel r = relQ[i]; handleRelease(r); }
  relN = 0;
  demoStep(); linkStep(); repeatStep(); sceneStep(); pairStep(); bootGuardStep(millis()); burnInStep(millis());
  uint32_t t = millis();
  if (confirmUntil && (int32_t)(t - confirmUntil) >= 0) { confirmUntil = 0; dirty = true; }
  if (menuOn && (int32_t)(t - menuUntil) > 0) { menuOn = false; dirty = true; }
  bool busy = otaOn || menuOn || pairOn || pairDone || rotOn;
  uint32_t gap = ui.scene == SC_START ? 0 : ui.face == FC_GFORCE ? 60 : 150;   // redraws: at most ~6 a second (motion ~15)
  if (!busy && (dirty || (ui.face == FC_MUSIC && ui.musicHave && ui.music.playing && t - lastDraw > 1000)) && t - lastDraw >= gap) drawFace();
  if (otaOn) { ota->handleClient(); if ((int32_t)(t - otaUntil) > 0) otaStop(); }
  delay(otaOn ? 2 : 5);
}
