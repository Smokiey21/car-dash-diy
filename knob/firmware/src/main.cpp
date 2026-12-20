// Display shift knob — 2011 Scion tC 6MT
// Board: Waveshare ESP32-S3-Touch-AMOLED-1.75 (CO5300 466x466 QSPI AMOLED, CST9217 touch)
//
// Data: Car Home on the ATOTO head unit is the hub. It reads the car (OBD), works out the gear (calibrated once,
// in the app) and WRITES an 8-byte frame to this knob over BLE. The knob is a BLE peripheral and never talks to
// the car itself, so no second OBD adapter or Y-splitter. Protocol = Car Home docs/KNOB-PROTOCOL.md (KnobFrame.java):
//   [0] version=1  [1] flags bit0 LINK_LIVE, bit1 GEAR_VALID  [2-3] rpm uint16 BE  [4] speed km/h
//   [5] gear 0 unknown / 1-6 / 7 neutral  [6-7] reserved. Unknown versions are ignored; extra bytes are ignored.
//
// Pairing (one time): head unit Settings > Bluetooth > Pair new device > "DashKnob" (no PIN),
// then Car Home > Settings > "Shift knob" on that row.
//
// Faces: 0 = gradient bar tach + gear + speed, 1 = g-force dot (QMI8658 IMU).
// Touch (3.0.4.0): tap -> next face (saved; fires ~150 ms after the finger lifts, no multi-tap wait outside the menu)
//         hold 3 s while parked -> MENU card (multi-tap gestures only live there, see menuItems())
//         swipe right / left / down -> next / previous / play-pause (Car Home)
// Serial: 'S' dumps the framebuffer (tools/screenshot.py), '0'/'1' pick a face.

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <NimBLEDevice.h>
#include "Arduino_GFX_Library.h"
#include "TouchDrvCSTXXX.hpp"
#include "SensorQMI8658.hpp"
#include "fonts.h"
#include "esp_memory_utils.h"
#include "pin_config.h"
#include "ratio_guard.h"                                         // 3.0.7.1: when the hub's ratio gear may correct the lever (pure, PC-tested)

// ---------------- settings ----------------
static const char *BLE_NAME = "DashKnob";
// Start-up badge text. Must only use letters that tools/gen_fonts.py rendered into F_LOGO (BADGE there, default "DASHKNOB").
#ifndef BADGE_TEXT
#define BADGE_TEXT "DASHKNOB"
#endif
static const char *SERVICE_UUID = "9ee355d0-b8f3-4b5f-8678-e9e98d1f605b";
static const char *FRAME_UUID = "ec9f73df-88e2-43f9-a7c1-58fde783084e";
static const char *THEME_UUID = "963b147b-400c-4e86-baa5-e7aa565f4b45";   // colour scheme, 7 bytes
// 3.0.4.0: NO SHIFT LIGHT any more. Nothing turns red at a set rpm; the bar tach is simply full at the redline.
static const uint16_t TACH_FULL_RPM = 6500;      // 2AR-FE redline ~6500: all 22 bars lit
static const uint16_t RPM_MAX = 7000;            // full-scale for the ring
static const uint32_t FRAME_TIMEOUT_MS = 3000;   // hub refreshes at least every 1 s
static const uint8_t BRIGHTNESS = 200;
static const int32_t QSPI_HZ = 80000000;         // screen link clock (library default is 40 MHz); drop to 40000000 if the picture glitches

// Firmware version reported to Car Home (STATUS event). Bump the build number on every flash.
static const uint8_t FW_VER[4] = {3, 0, 11, 0};   // 3.0.11.0 (12-19: change all 3 gauges at once from the knob): swipe UP on the face (was unused) asks Car Home for the next gauge set (event 7, GEV_DRIVE_MODE, 255). 3.0.10.0 (12-19: choose what the head-up display shows from the head unit): INFO type 3 = HUD settings, re-broadcast as TcHudPkt every 2 s (nothing on the knob uses it). 3.0.9.1 (12-16, driver): the picture turns to ANY angle like the gauge screens (menu: swipe sideways = ROTATE, drag round the edge, tap the middle = keep). 3.0.9.0 (12-16, driver): no automatic night dimming (brightness = the head unit's own level only); Car Home's gear corrects the lever 2 s after the lever's gear last changed (road bumps no longer block it); touch locks around real gear changes only, and a face change just before a shift is undone. 3.0.8.1 (12-11): gauge radio back to 6 s after power-up (2.5 s made the start-up laggy). 3.0.8.0: gauge box hub (Info characteristic, TCF1/TCM1/TCA1/TCP1, gauge touches)
// Car Home only sends images containing this marker, and the knob refuses any update without it.
extern "C" __attribute__((used)) const char KNOB_MARKER[] = "TC-KNOB-FIRMWARE-V2";
static const char *EVENT_UUID = "42d00157-63ab-4100-b003-c1e72817445c";
static const char *CONTROL_UUID = "d3550587-5347-4852-8024-1e1161abaeec";
static const char *OTA_CTRL_UUID = "715f4b96-5249-4b0b-bf37-e8f908bd90a2";
static const char *OTA_DATA_UUID = "a4be052a-540e-42f7-b1ba-5d2b7403e7c0";
static const char *NAV_UUID = "0a3887ed-bd7c-4d6f-ac8d-4fb455f33460";      // v2.2 turn-by-turn
#include "tclink.h"
static const char *INFO_UUID = "5e7a1c3d-9a4b-4f6e-8c21-7d3b2a9e6f10";     // v2.6 (3.0.8.0) car info + music for the gauge box

// ---------------- display ----------------
Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *panel = new Arduino_CO5300(bus, LCD_RESET, 0, LCD_WIDTH, LCD_HEIGHT, 6, 0, 0, 0);
Arduino_Canvas *gfx = new Arduino_Canvas(LCD_WIDTH, LCD_HEIGHT, panel);
static const int CX = LCD_WIDTH / 2, CY = LCD_HEIGHT / 2;

TouchDrvCST92xx touch;
SensorQMI8658 imu;
static bool imuOk = false;
// One I2C bus carries touch, motion sensor, GPS and the IO expander. Since 3.0.2.0 the motion sensor is read by its own task
// (imuTask), so every Wire user takes this lock for its whole exchange: a register write + read pair, or one GPS chunk.
static SemaphoreHandle_t i2cLock = nullptr;
struct I2cGuard { I2cGuard() { if (i2cLock) xSemaphoreTake(i2cLock, portMAX_DELAY); } ~I2cGuard() { if (i2cLock) xSemaphoreGive(i2cLock); } };
Preferences prefs;

// ---------------- state ----------------
struct {
  uint8_t rot;
  int8_t fine;      // 3.0.9.1: extra turn in degrees (-45..44) on top of rot x 90, like the gauge screens
  uint8_t layout;  // face: 0 = bar tach, 1 = g-force
  uint8_t boot;    // start-up animation 1..3, 4 = take turns between 2 (orbit) and 3 (system check)
  uint8_t trans;   // STANDALONE build only: TRANS_UNSET (ask on the first start) / TRANS_MANUAL / TRANS_AUTO
} cfg;
enum { TRANS_UNSET = 0, TRANS_MANUAL = 1, TRANS_AUTO = 2 };
#ifdef SOLO
static const bool SOLO_BUILD = true;
#else
static const bool SOLO_BUILD = false;
#endif
#ifdef SIM
static const bool SIM_BUILD = true;
#else
static const bool SIM_BUILD = false;
#endif
// Is there a gear number to show at all? The car build always has one (lever motion / Car Home). The standalone build only in
// MANUAL mode (it may sit in a dash pod or in an automatic): AUTOMATIC or not chosen yet = no gear anywhere.
static inline bool gearShown() { return !SOLO_BUILD || cfg.trans == TRANS_MANUAL; }

// Written by the BLE task (onWrite), read by loop(). Each field is a single aligned word: no tearing that matters.
static volatile int hubRpm = 0, hubKph = 0, hubGear = 0;
static volatile int hubCoolC = -100, hubVolt10 = 0;   // coolant deg C (-100 = not sent), battery volts x10 (0 = not sent)
static volatile bool hubNight = false;
static volatile int hubGpsHead = 0, hubGpsKph10 = 0; static volatile uint32_t hubGpsAt = 0;
static volatile bool obdUp = false;                    // SOLO build: connected to a Bluetooth LE OBD adapter
static volatile int hubBright = 0;                    // head-unit screen brightness 1..255 (frame byte 8, Car Home 2.9+); 0 = not sent
static volatile bool hubLive = false, hubGearValid = false;
static volatile uint32_t lastFrameMs = 0;
static volatile bool everFrame = false;
static volatile int connCount = 0;
// Wi-Fi test mode (testmode.h): while fake data is on, Car Home's frames are ignored but its speed is still watched
static volatile bool tmFeed = false; static volatile int realKph = 0; static volatile uint32_t realAt = 0;
// FILMING DEMOS (3.0.5.0, demo.h): 0 = none, 1 = film run, 2 = screen tour. While one runs it owns the car data (tmFeed on),
// the g-force dot (imuStep skipped), the GPS face (dmGps*), the gear the faces show and the 0-60 timer; nothing is saved.
static volatile uint8_t dmN = 0;
static bool dmGps = false; static float dmGpsKph = 0, dmGpsHead = 0;

static float shownRpm = 0;          // eased toward hubRpm so the ring sweeps instead of stepping at the hub's ~5 Hz
// parked MENU card (3.0.4.0): open until menuUntil; GAME is offered only if the hold that opened it was lifted within 1.5 s
static uint32_t infoUntil = 0, menuUntil = 0, menuOpenedAt = 0; static bool gameArmed = false, gameLifted = false;
static uint32_t toastUntil = 0; static char toast[24] = "";
// Time helpers (3.0.2.0). millis() is read on one core while the BLE / web tasks stamp times on another, so a
// stamp can be a moment NEWER than the `now` it is compared with: unsigned `now - at` then wraps to ~4 billion ("very old")
// for one pass. Signed differences fix that (the linkState flash of was the same bug).
static inline int32_t ageMs(uint32_t since) { return (int32_t)(millis() - since); }
// A deadline such as toastUntil: 0 = none; otherwise "not reached yet", signed so it also survives the 49-day wrap.
static inline bool beforeMs(uint32_t now, uint32_t until) { return until && (int32_t)(now - until) < 0; }
static volatile bool themePending = false;                     // written by the BLE task, applied in loop()
static volatile uint8_t themeBytes[6];

// ---------------- BLE peripheral ----------------
class FrameCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue();
    const uint8_t *b = v.data();
    if (v.size() < 6 || b[0] != 1) return;                  // too short / unknown version: ignore
    realKph = (b[1] & 0x01) ? b[4] : 0; realAt = millis();
    if (tmFeed) return;                                        // test mode is showing fake data
    hubLive = b[1] & 0x01;
    hubGearValid = (b[1] & 0x02) && hubLive;
    hubRpm = hubLive ? ((int)b[2] << 8 | b[3]) : 0;
    hubKph = hubLive ? b[4] : 0;
    hubGear = b[5] <= 7 ? b[5] : 0;
    // Frame v1 additions (Car Home 2.8+): flag bit2 = night, byte 6 = coolant C + 40, byte 7 = volts x10; 0 = not sent.
    // The hub zeroes all of them while OBD is offline and may blank a value briefly on a slow adapter, so: keep the
    // last night state while offline, and keep a reading for 6 s before showing it as missing.
    static uint32_t coolAt = 0, voltAt = 0;
    uint32_t nowMs = millis();
    if (hubLive) hubNight = b[1] & 0x04;
    if (v.size() >= 9) hubBright = b[8];                     // sent even while OBD is offline
    if (v.size() >= 14 && (b[9] & 1)) {                        // head-unit GPS (protocol v2), sent offline too
      hubGpsHead = b[10] | b[11] << 8; hubGpsKph10 = b[12] | b[13] << 8; hubGpsAt = millis();
    }
    if (v.size() >= 8) {
      if (b[6]) { hubCoolC = (int)b[6] - 40; coolAt = nowMs; } else if (nowMs - coolAt > 6000) hubCoolC = -100;
      if (b[7]) { hubVolt10 = b[7]; voltAt = nowMs; } else if (nowMs - voltAt > 6000) hubVolt10 = 0;
    }
    lastFrameMs = millis();
    everFrame = true;
  }
};

// Colour scheme from Car Home: [1, pR, pG, pB, sR, sG, sB]
class ThemeCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue();
    const uint8_t *b = v.data();
    if (v.size() < 7 || b[0] != 1) return;
    for (int i = 0; i < 6; i++) themeBytes[i] = b[1 + i];
    themePending = true;
  }
};

// ---- protocol v2: events to Car Home, commands from it, firmware update (docs/KNOB-PROTOCOL-V2.md) ----
static NimBLECharacteristic *evCh = nullptr, *otaCh = nullptr;
static volatile bool statusPending = false, otaReqPending = false, otaFinishPending = false, otaAbortPending = false;
// Car Home commands (control characteristic) go through a small queue (3.0.2.0): the old single ctlCmd/ctlArg mailbox lost
// one of two quick writes, or paired the second command with the first one's argument. Drained in v2Step().
struct CtlMsg { uint8_t cmd; uint8_t a[4]; };
static QueueHandle_t ctlQ = nullptr;
// OTA_WIFI (3.0.2.0): a Wi-Fi test-page upload owns the update machinery, so a Bluetooth update cannot start alongside it.
enum { OTA_IDLE, OTA_ASK, OTA_PREP, OTA_RECV, OTA_DONE, OTA_WIFI };
static volatile uint8_t otaState = OTA_IDLE;
static volatile uint32_t otaSize = 0, otaCrcWant = 0, otaGot = 0, otaCrc = 0, otaAskAt = 0, otaLastAt = 0;
static volatile uint8_t otaTarget = 0;                            // 0 = this knob firmware, 1 = the game slot (protocol v2.1)
static volatile uint32_t otaGameVer = 0;                          // version Car Home says the game image is (start byte 10..13)
// Stored reversed so the knob's own image never contains the game marker (otherwise a knob file would pass as a game).
static const char GAME_MARKER_REV[] = "1V-EMAG-BONK-CT";
static char GAME_MARKER[sizeof GAME_MARKER_REV];
static void gameMarkerInit() { size_t n = sizeof GAME_MARKER_REV - 1; for (size_t i = 0; i < n; i++) GAME_MARKER[i] = GAME_MARKER_REV[n - 1 - i]; GAME_MARKER[n] = 0; }
static volatile bool otaErr = false;
static esp_ota_handle_t otaH = 0;
static const esp_partition_t *otaPart = nullptr;
static uint32_t crcTab[256];
static void crcInit() { for (uint32_t i = 0; i < 256; i++) { uint32_t c = i; for (int k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1; crcTab[i] = c; } }
static uint32_t crcAdd(uint32_t crc, const uint8_t *d, size_t n) { crc = ~crc; while (n--) crc = crcTab[(crc ^ *d++) & 0xFF] ^ (crc >> 8); return ~crc; }   // zlib CRC-32
static void otaNotify(const uint8_t *b, size_t n) { if (otaCh) { otaCh->setValue(b, n); otaCh->notify(); } }
static void otaStatus(uint8_t kind, uint8_t st) { uint8_t b[2] = {kind, st}; otaNotify(b, 2); Serial.printf("ota %02x %u\n", kind, st); }

class ControlCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); const uint8_t *b = v.data();
    if (v.size() < 1 || !ctlQ) return;
    CtlMsg m = {b[0], {0, 0, 0, 0}};
    for (size_t i = 1; i < v.size() && i <= 4; i++) m.a[i - 1] = b[i];
    xQueueSend(ctlQ, &m, 0);                                   // handled in loop(); a full queue (8 waiting) drops the newest
  }
};
class EventCallbacks : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *, NimBLEConnInfo &, uint16_t sub) override { if (sub) statusPending = true; }
};
class OtaCtrlCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); const uint8_t *b = v.data();
    if (v.size() < 1) return;
    if (b[0] == 1 && v.size() >= 9 && otaState == OTA_IDLE) {
      otaSize = b[1] | b[2] << 8 | b[3] << 16 | (uint32_t)b[4] << 24; otaCrcWant = b[5] | b[6] << 8 | b[7] << 16 | (uint32_t)b[8] << 24;
      otaTarget = v.size() >= 10 ? b[9] : 0;
      otaGameVer = v.size() >= 14 ? (b[10] | b[11] << 8 | b[12] << 16 | (uint32_t)b[13] << 24) : 0;
      otaReqPending = true;
    } else if (b[0] == 2) otaFinishPending = true;
    else if (b[0] == 3) otaAbortPending = true;
  }
};
static bool serialOta = false;                                 // bench: the same update fed over USB instead of Bluetooth
static void otaFeed(const uint8_t *d, size_t n) {
  if (otaState != OTA_RECV || otaErr) return;
  if (otaGot + n > otaSize || esp_ota_write(otaH, d, n) != ESP_OK) { otaErr = true; return; }
  otaCrc = crcAdd(otaCrc, d, n);
  uint32_t before = otaGot; otaGot = otaGot + n; otaLastAt = millis();
  uint32_t step = serialOta ? 2048 : 16384;                    // USB receive buffer is smaller than the Bluetooth window
  if (otaGot / step != before / step || otaGot == otaSize) {
    uint32_t g = otaGot;
    if (serialOta) Serial.printf("ack %lu\n", (unsigned long)g);
    else { uint8_t a[5] = {0x11, (uint8_t)g, (uint8_t)(g >> 8), (uint8_t)(g >> 16), (uint8_t)(g >> 24)}; otaNotify(a, 5); }
  }
}
class OtaDataCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override { NimBLEAttValue v = c->getValue(); otaFeed(v.data(), v.size()); }
};

// ---- v2.2 directions from Car Home (Google Maps' notification) ----
static portMUX_TYPE navMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t navArrow[512], navAsm[512];                       // shown arrow / arrow being assembled
static volatile uint8_t navArrowId = 0, navAsmId = 0, navAsmMask = 0, navAsmTotal = 0, navWantId = 0;
static volatile bool navActive = false, navDirty = false;
static volatile uint16_t navMeters = 0xFFFF;
static char navDist[13] = "", navStreet[33] = "";
static volatile uint32_t navAt = 0;
class NavCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); const uint8_t *b = v.data(); size_t n = v.size();
    if (n < 1 || dmN) return;                                      // a filming demo shows its own directions
    portENTER_CRITICAL(&navMux);
    if (b[0] == 1 && n >= 6) {                                   // [1, flags, meters lo, hi, arrowId, nDist, dist.., nStreet, street..]
      navActive = b[1] & 1; navMeters = b[2] | b[3] << 8; navWantId = b[4];
      size_t i = 6, nd = min((size_t)b[5], (size_t)12);
      if (i + nd <= n) { memcpy(navDist, b + i, nd); navDist[nd] = 0; i += nd; }
      if (i < n) { size_t ns = min((size_t)b[i], (size_t)32); i++; if (i + ns <= n) { memcpy(navStreet, b + i, ns); navStreet[ns] = 0; } }
      if (navWantId == navAsmId && navAsmTotal && navAsmMask == (uint8_t)((1u << navAsmTotal) - 1)) { memcpy(navArrow, navAsm, 512); navArrowId = navWantId; }
      if (navWantId != navArrowId) navArrowId = 0;                 // 3.0.7.1: a lost ARROW piece must not leave the PREVIOUS turn's arrow up with the new street (was: only cleared for id 0)
      navAt = millis(); navDirty = true;
    } else if (b[0] == 2 && n >= 5 && b[3] >= 1 && b[3] <= 8 && b[2] < b[3]) {
      if (b[1] != navAsmId) { navAsmId = b[1]; navAsmMask = 0; navAsmTotal = b[3]; }
      size_t off = (size_t)b[2] * 200, len = min(n - 4, (size_t)200);
      if (off + len <= 512) { memcpy(navAsm + off, b + 4, len); navAsmMask = navAsmMask | (1u << b[2]); }
    } else if (b[0] == 3) { navActive = false; navAt = millis(); navDirty = true; }
    portEXIT_CRITICAL(&navMux);
  }
};

// v2.6 (3.0.8.0): Car Home -> knob INFO for the gauge box. [1, TcCarPkt body after magic+seq] or [2, TcMusicPkt body
// after magic]. The knob only re-broadcasts it over ESP-NOW (climlink.h); nothing on the knob uses it.
static portMUX_TYPE infoMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t infoCar[sizeof(TcCarPkt) - 5], infoMus[sizeof(TcMusicPkt) - 4];
static volatile uint32_t infoCarAt = 0, infoMusAt = 0; static volatile bool infoMusNew = false;
static uint8_t infoHud[TC_HUD_CFG_LEN]; static volatile bool infoHudHave = false;   // 3.0.10.0: head-up display settings from Car Home
class InfoCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &) override {
    NimBLEAttValue v = c->getValue(); const uint8_t *b = v.data(); size_t n = v.size();
    if (n < 2) return;
    portENTER_CRITICAL(&infoMux);
    if (b[0] == 1 && n - 1 == sizeof infoCar) { memcpy(infoCar, b + 1, sizeof infoCar); infoCarAt = millis(); }
    else if (b[0] == 3 && n - 1 == sizeof infoHud) { memcpy(infoHud, b + 1, sizeof infoHud); infoHudHave = true; }
    else if (b[0] == 2 && n - 1 == sizeof infoMus) { if (memcmp(infoMus, b + 1, sizeof infoMus)) infoMusNew = true; memcpy(infoMus, b + 1, sizeof infoMus); infoMusAt = millis(); }
    portEXIT_CRITICAL(&infoMux);
  }
};
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *, NimBLEConnInfo &) override { connCount = connCount + 1; }
  void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) override {
    if (connCount > 0) connCount = connCount - 1;
    if (otaState != OTA_IDLE) otaAbortPending = true;          // a dropped link ends an update
    NimBLEDevice::startAdvertising();                        // always findable again for the hub's 5 s retry
  }
};

static void bleSetup() {
  NimBLEDevice::init(BLE_NAME);
  NimBLEDevice::setPower(9);
  NimBLEDevice::setMTU(247);                                   // bigger firmware-update chunks
  // Bonding with no PIN ("Just Works"): Android Settings can pair it, so it shows in Car Home's bonded-device list.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);

  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new ServerCallbacks());
  NimBLEService *svc = srv->createService(SERVICE_UUID);
  NimBLECharacteristic *ch = svc->createCharacteristic(FRAME_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  ch->setCallbacks(new FrameCallbacks());
  NimBLECharacteristic *th = svc->createCharacteristic(THEME_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  th->setCallbacks(new ThemeCallbacks());
  evCh = svc->createCharacteristic(EVENT_UUID, NIMBLE_PROPERTY::NOTIFY | NIMBLE_PROPERTY::READ);
  evCh->setCallbacks(new EventCallbacks());
  svc->createCharacteristic(CONTROL_UUID, NIMBLE_PROPERTY::WRITE)->setCallbacks(new ControlCallbacks());
  otaCh = svc->createCharacteristic(OTA_CTRL_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);
  otaCh->setCallbacks(new OtaCtrlCallbacks());
  svc->createCharacteristic(OTA_DATA_UUID, NIMBLE_PROPERTY::WRITE_NR | NIMBLE_PROPERTY::WRITE)->setCallbacks(new OtaDataCallbacks());
  svc->createCharacteristic(NAV_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new NavCallbacks());
  svc->createCharacteristic(INFO_UUID, NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR)->setCallbacks(new InfoCallbacks());
  svc->start();

  // 31-byte advert: flags + name here, the 128-bit service UUID in the scan response.
  NimBLEAdvertisementData adv, rsp;
  adv.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  adv.setName(BLE_NAME);
  rsp.setCompleteServices(NimBLEUUID(SERVICE_UUID));
  NimBLEAdvertising *a = NimBLEDevice::getAdvertising();
  a->setAdvertisementData(adv);
  a->setScanResponseData(rsp);
  a->start();
}


#ifdef SOLO
// ---- STANDALONE (product) build: the knob reads the car itself through a Bluetooth LE ELM327 OBD adapter ----------
// (Vgate iCar Pro BLE, vLinker MC+/FS BLE, Veepeak OBDCheck BLE, OBDLink CX ...). Classic-Bluetooth adapters such as the
// car's "Mini OBDII" cannot work: the ESP32-S3 has Bluetooth LE only. The first adapter found is remembered ("obdaddr").
// It fills the same hub* values Car Home would send, so every face, warning and the 0-60 work unchanged. Gear (3.0.4.0):
// NOT from lever motion (the knob may sit in a dash pod or in an automatic); MANUAL = RPM / speed against ratios taught by
// the guided GEAR SETUP, AUTOMATIC = no gear at all (first start asks).
static NimBLEClient *obdClient = nullptr;
static NimBLERemoteCharacteristic *obdRx = nullptr, *obdTx = nullptr;
static portMUX_TYPE obdMux = portMUX_INITIALIZER_UNLOCKED;
static char obdBuf[600]; static size_t obdLen = 0;
static volatile const char *obdStatus = "START";
static volatile uint32_t obdPolls = 0, obdAnswers = 0;

static void obdNotify(NimBLERemoteCharacteristic *, uint8_t *d, size_t n, bool) {
  portENTER_CRITICAL(&obdMux);
  for (size_t i = 0; i < n; i++) { if (obdLen >= sizeof obdBuf - 1) { memmove(obdBuf, obdBuf + 300, obdLen - 300); obdLen -= 300; } obdBuf[obdLen++] = (char)d[i]; }
  portEXIT_CRITICAL(&obdMux);
}
static String obdTake() { portENTER_CRITICAL(&obdMux); String r; r.reserve(obdLen); for (size_t i = 0; i < obdLen; i++) r += obdBuf[i]; obdLen = 0; portEXIT_CRITICAL(&obdMux); return r; }
static bool looksLikeObd(const NimBLEAdvertisedDevice *d) {
  String n = d->getName().c_str(); n.toUpperCase();
  const char *keys[] = {"OBD", "VLINK", "VGATE", "ELM", "VEEPEAK", "KONNWEI", "ICAR"};
  for (auto k : keys) if (n.indexOf(k) >= 0) return true;
  return d->isAdvertisingService(NimBLEUUID((uint16_t)0xFFF0)) || d->isAdvertisingService(NimBLEUUID((uint16_t)0xFFE0)) || d->isAdvertisingService(NimBLEUUID((uint16_t)0x18F0));
}
static bool obdPick(NimBLERemoteService *svc) {
  obdRx = obdTx = nullptr;
  for (auto *c : svc->getCharacteristics(true)) {
    if (!obdRx && (c->canNotify() || c->canIndicate())) obdRx = c;
    if (!obdTx && (c->canWrite() || c->canWriteNoResponse())) obdTx = c;
  }
  return obdRx && obdTx;
}
static bool obdConnect() {
  obdStatus = "SCAN";
  String saved = prefs.getString("obdaddr", "");
  NimBLEScan *scan = NimBLEDevice::getScan();
  scan->setActiveScan(true);
  NimBLEScanResults res = scan->getResults(5000, false);
  const NimBLEAdvertisedDevice *pick = nullptr;
  for (int i = 0; i < res.getCount(); i++) {
    const NimBLEAdvertisedDevice *d = res.getDevice(i);
    if (saved.length() && String(d->getAddress().toString().c_str()) == saved) { pick = d; break; }
    if (!pick && !saved.length() && looksLikeObd(d)) pick = d;           // only adopt a new adapter if none is remembered
  }
  if (!pick) { obdStatus = "NO ADAPTER"; return false; }
  obdStatus = "CONNECT";
  if (!obdClient) obdClient = NimBLEDevice::createClient();
  if (!obdClient->connect(pick)) { obdStatus = "CONN FAIL"; return false; }
  bool ok = false;
  for (uint16_t u : {(uint16_t)0xFFF0, (uint16_t)0xFFE0, (uint16_t)0x18F0}) { NimBLERemoteService *sv = obdClient->getService(NimBLEUUID(u)); if (sv && obdPick(sv)) { ok = true; break; } }
  if (!ok) for (auto *sv : obdClient->getServices(true)) if (obdPick(sv)) { ok = true; break; }
  if (!ok || !obdRx->subscribe(true, obdNotify)) { obdStatus = "NO CHAR"; obdClient->disconnect(); return false; }
  prefs.putString("obdaddr", pick->getAddress().toString().c_str());
  return true;
}
static String elm(const char *cmd, uint32_t timeoutMs = 1200) {   // send, wait for '>', return reply without spaces
  obdTake();
  String c = String(cmd) + "\r";
  obdTx->writeValue((const uint8_t *)c.c_str(), c.length(), obdTx->canWrite());
  String acc; uint32_t t0 = millis();
  while (millis() - t0 < timeoutMs) { acc += obdTake(); if (acc.indexOf('>') >= 0) break; vTaskDelay(pdMS_TO_TICKS(4)); }
  String out; for (char ch : acc) if (ch != ' ' && ch != '\r' && ch != '\n' && ch != '>') out += ch;
  out.toUpperCase(); obdPolls++;
  return out;
}
static bool elmInit() {
  obdStatus = "ELM INIT";
  elm("ATZ", 3000);
  for (const char *c : {"ATE0", "ATL0", "ATS0", "ATH0", "ATSP0"}) elm(c);
  if (elm("0100", 10000).indexOf("4100") < 0) { obdStatus = "NO ECU"; return false; }  // key on: protocol search ("NO ECU": the fonts have no "?")
  obdStatus = "OK"; return true;
}
static int hexAt(const String &s, int pos, int n) { if (pos < 0 || pos + n > (int)s.length()) return -1; return (int)strtol(s.substring(pos, pos + n).c_str(), nullptr, 16); }
static void obdTask(void *) {
  uint32_t n = 0;
  for (;;) {
    if (!obdClient || !obdClient->isConnected() || !obdTx) {
      obdUp = false; if (!tmFeed) hubLive = false;
      if (!obdConnect() || !elmInit()) { vTaskDelay(pdMS_TO_TICKS(3000)); continue; }
      obdUp = true;
    }
    bool got = false;
    String r = elm("010C"); int p = r.indexOf("410C");
    if (p >= 0) { int a = hexAt(r, p + 4, 2), b = hexAt(r, p + 6, 2); if (a >= 0 && b >= 0) { if (!tmFeed) hubRpm = (a * 256 + b) / 4; got = true; } }
    r = elm("010D"); p = r.indexOf("410D");
    if (p >= 0) { int a = hexAt(r, p + 4, 2); if (a >= 0) { realKph = a; realAt = millis(); if (!tmFeed) hubKph = a; got = true; } }
    if (n % 10 == 0) { r = elm("0105"); p = r.indexOf("4105"); if (p >= 0) { int a = hexAt(r, p + 4, 2); if (a >= 0 && !tmFeed) hubCoolC = a - 40; } }
    if (n % 20 == 5) { r = elm("ATRV"); float v = r.toFloat(); if (v > 5 && v < 25 && !tmFeed) hubVolt10 = (int)lroundf(v * 10); }
    n++;
    // 3.0.5.0: while a filming demo feeds its own data (tmFeed) the adapter's answers are read but not shown; realKph
    // still tells the demo the car is moving
    if (got) { obdAnswers++; if (!tmFeed) { hubLive = true; hubGearValid = false; lastFrameMs = millis(); everFrame = true; } }
    else if ((int32_t)(millis() - lastFrameMs) > 3000 && !tmFeed) hubLive = false;
  }
}
#endif

#ifdef SIM
// Bench test with no car / no head unit: fake hub frames sweeping through the gears.
static void simTask(void *) {
  uint32_t t = 0; int lastG = 0; uint32_t shiftAt = 0;
  static const float RATIO[6] = {115.0f, 62.0f, 42.5f, 33.4f, 27.2f, 22.1f};  // rpm per km/h, rough
  for (;;) {
    t += 100;
    uint32_t c = t % 30000;                 // 4 s stopped, 20 s flat-out launch, 6 s coasting down
    if (tmFeed) { connCount = 1; vTaskDelay(pdMS_TO_TICKS(100)); continue; }   // a filming demo feeds its own data
    hubLive = true; hubCoolC = 88 + (int)(4 * sinf(t / 9000.0f)); hubVolt10 = 141 + (int)(2 * sinf(t / 2300.0f));
    if (c < 4000) { hubRpm = 800; hubKph = 0; hubGear = 7; hubGearValid = true; lastG = 0; }
    else if (c < 24000) {
      float kph = 210 * (1 - expf(-(float)(c - 4000) / 12000.0f));
      int g = 1; while (g < 6 && kph * RATIO[g - 1] > 6500) g++;
      if (g != lastG) { lastG = g; shiftAt = t; }
      hubKph = (int)kph;
      if (t - shiftAt < 300 && g > 1) { hubRpm = 3000; hubGear = 0; hubGearValid = false; }      // clutch in
      else { hubRpm = max(900, (int)(kph * RATIO[g - 1])); hubGear = g; hubGearValid = true; }
    } else {
      float kph = 210 * (1 - expf(-20000 / 12000.0f)) * (1 - (float)(c - 24000) / 6000.0f);
      hubKph = (int)kph; hubRpm = 900 + (int)(kph * 6); hubGear = 0; hubGearValid = false;
    }
    lastFrameMs = millis(); everFrame = true; connCount = 1;
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
#endif

// ---------------- link state ----------------
enum Link { L_PAIR, L_WAIT_HUB, L_NO_DATA, L_NO_OBD, L_OK };

static Link linkState(uint32_t now) {
  // A frame can arrive (other core / BLE task) AFTER `now` was read: now - lastFrameMs then wraps to ~4 billion and
  // looked "stale" for one drawn frame = the tC badge flashing every so often. Signed age fixes it.
  int32_t age = (int32_t)(now - lastFrameMs);
  bool fresh = everFrame && age <= (int32_t)FRAME_TIMEOUT_MS;
  if (tmFeed) return hubLive ? L_OK : L_NO_OBD;                  // Wi-Fi test mode's fake data
#ifdef SOLO
  if (!obdUp) return everFrame ? L_WAIT_HUB : L_PAIR;            // standalone: our own OBD adapter is the "hub"
#else
  if (connCount == 0) return everFrame ? L_WAIT_HUB : L_PAIR;
#endif
  if (!fresh) return L_NO_DATA;
  if (!hubLive) return L_NO_OBD;
  return L_OK;
}

// -1 nothing, 0 = N, 1..6, 7 = '-' (clutch in / between gears / not calibrated in the app)
// Gear from the lever's own motion (see "motion gear" below). 0 N, 1..6, 7 R, -1 not sure. Display codes: 0 N, 1..6, 7 '-', 8 R.
static volatile int8_t mGear = -1;
static bool mReady = false;

// ---- STANDALONE gear (3.0.4.0): engine rpm / road speed against the ratios the guided GEAR SETUP taught ---------------------
// sRatio[] = rpm per km/h, 1st first, strictly falling (the setup refuses anything else). Gear = the nearest ratio when it is
// within 7 %, otherwise '-' (clutch in, coasting, between gears, too slow to tell). Not #ifdef'd: tested natively.
static float sRatio[6] = {0}; static uint8_t sRatioN = 0;
static const float GS_STEADY = 0.03f, GS_SEP = 0.08f, GS_MATCH = 0.07f;   // capture window +-3 %, gears >= 8 % apart, match within 7 %
static const uint32_t GS_HOLD_MS = 3000;
static const int GS_MIN_KPH = 15, GS_MIN_RPM = 1000;
static int ratioGear(const float *R, int n, int rpm, int kph) {   // 1..n, or 7 = '-'
  if (n <= 0 || kph < 5 || rpm < 400) return 7;
  float r = rpm / (float)kph, bd = 1e9f; int best = -1;
  for (int i = 0; i < n; i++) { float d = fabsf(r - R[i]) / R[i]; if (d < bd) { bd = d; best = i; } }
  return bd <= GS_MATCH ? best + 1 : 7;
}
static void soloRatiosLoad() {
  struct { float r[6]; uint8_t n; } d;
  if (prefs.getBytes("sratio", &d, sizeof d) == sizeof d && d.n >= 2 && d.n <= 6) { memcpy(sRatio, d.r, sizeof sRatio); sRatioN = d.n; }
}
static void soloRatiosSave() { struct { float r[6]; uint8_t n; } d; memset(&d, 0, sizeof d); memcpy(d.r, sRatio, sizeof d.r); d.n = sRatioN; prefs.putBytes("sratio", &d, sizeof d); }

static int displayGear(Link l) {
  if (l != L_OK) return -1;
#ifdef SOLO
  if (cfg.trans != TRANS_MANUAL) return -1;                               // automatic / not chosen: no gear anywhere
  if (!dmN) return ratioGear(sRatio, sRatioN, hubRpm, hubKph);           // a filming demo says its gear itself (below)
#endif
  if (mReady && mGear >= 0 && !tmFeed) return mGear == 7 ? 8 : mGear;     // the lever knows; RPM ratio below is only the backup
  if (!hubGearValid) return 7;
  if (hubGear == 8 && dmN) return 8;                                      // filming demo only: R on the gate face
  if (hubGear == 7) return 0;
  if (hubGear >= 1 && hubGear <= 6) return hubGear;
  return 7;
}

// ---------------- drawing ----------------
// PERFORMANCE DESIGN: measured on the board, a full frame cost ~57 ms to send and
// 40-100 ms to redraw (the 434 KB framebuffer is in PSRAM). So nothing is redrawn or resent unless it changed:
//   * the framebuffer is always stored upright, row by row; the driver's rotation is applied while copying out,
//   * every drawing helper reports the rectangle it touched (markDirty); only that rectangle is sent (presentDirty),
//   * faces remember what they last drew (bars lit, gear, speed...) and animations draw only the new part each frame.
static uint16_t *FB = nullptr;
static const int W = LCD_WIDTH, H = LCD_HEIGHT;
static uint32_t usFlush = 0, usFrame = 0, nTimed = 0, pxSent = 0;     // serial 'U'

struct RGB { uint8_t r, g, b; };
static const RGB C_WHITE = {245, 245, 244}, C_MUTED = {110, 116, 124},
                 C_ORANGE = {255, 122, 26}, C_YELLOW = {234, 179, 8}, C_DARK = {20, 23, 27}, C_BLACK = {0, 0, 0};

// ---- colour scheme: primary + secondary are chosen at run time (Car Home sends them; the menu's swipe up/down steps the presets) ----
// The palette and presets are SHARED with Car Home (obd-core ColorScheme): same order, same values.
static RGB C_PRI = {25, 211, 255}, C_SEC = {255, 45, 170}, C_SHIFT = {255, 52, 52};
struct NamedColor { const char *name; RGB c; };
static const NamedColor PALETTE[] = {
  {"CYAN", {0x19, 0xD3, 0xFF}}, {"MAGENTA", {0xFF, 0x2D, 0xAA}}, {"RED", {0xFF, 0x34, 0x34}}, {"ORANGE", {0xFF, 0x7A, 0x1A}}, {"AMBER", {0xFF, 0xB4, 0x00}},
  {"LIME", {0x9B, 0xFF, 0x2E}}, {"GREEN", {0x22, 0xE0, 0x6B}}, {"BLUE", {0x3D, 0x7B, 0xFF}}, {"PURPLE", {0x9B, 0x5C, 0xFF}}, {"WHITE", {0xF5, 0xF5, 0xF4}}};
static const int PALETTE_N = sizeof PALETTE / sizeof PALETTE[0];
struct Preset { const char *name; uint8_t pri, sec; };
static const Preset PRESETS[] = {{"NEON", 0, 1}, {"EMBER", 3, 2}, {"SUNSET", 4, 1}, {"TOXIC", 5, 8}, {"ICE", 7, 9}, {"ROYAL", 8, 0}, {"FOREST", 6, 4}, {"REDLINE", 2, 9}};
static const int PRESET_N = sizeof PRESETS / sizeof PRESETS[0];
static inline bool isRedish(RGB c) { return c.r > 200 && c.g < 90 && c.b < 90; }
static bool themeChanged = false;                              // loop(): repaint everything
static bool themeEvPending = false;                            // 3.0.7.0: colours changed ON THE KNOB: tell Car Home (event 6)
static void setTheme(RGB pri, RGB sec) {
  C_PRI = pri; C_SEC = sec;
  C_SHIFT = (isRedish(pri) || isRedish(sec)) ? RGB{245, 245, 244} : RGB{255, 52, 52};   // WARNING colour (heat, volts): must not look like the scheme
  themeChanged = true;
}

static inline uint16_t pack(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
static inline uint16_t pack(RGB c) { return pack(c.r, c.g, c.b); }
static inline RGB mix(RGB a, RGB b, float t) {
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  return {(uint8_t)(a.r + (b.r - a.r) * t), (uint8_t)(a.g + (b.g - a.g) * t), (uint8_t)(a.b + (b.b - a.b) * t)};
}
static inline float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
static inline float ease(float p) { p = clamp01(p); return p * p * (3 - 2 * p); }
static inline uint16_t dim(RGB c, float k) { k = clamp01(k); return pack((uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k)); }

// ---- dirty rectangle -------------------------------------------------------------------------------------------------
static int dX0 = W, dY0 = H, dX1 = -1, dY1 = -1;
static inline void markDirty(int x0, int y0, int x1, int y1) {
  if (x0 < dX0) dX0 = x0; if (y0 < dY0) dY0 = y0; if (x1 > dX1) dX1 = x1; if (y1 > dY1) dY1 = y1;
}
static inline void markAll() { dX0 = 0; dY0 = 0; dX1 = W - 1; dY1 = H - 1; }

static uint16_t *strip = nullptr;
static const int STRIP_PX = 8192;
// 3.0.9.1: ANY angle (cfg.rot x 90 + cfg.fine). native = c + R(a)(logical - c); each panel pixel takes the nearest logical
// pixel through the inverse turn. Only the panel box covering the turned dirty rectangle is sent (at most ~2x its area), so
// the dirty-rectangle speed is kept; the 4 square angles still use the plain copy below.
static const float RC = (LCD_WIDTH - 1) * 0.5f;
static inline void angleCS(float &c, float &sn) { float a = (cfg.rot * 90 + cfg.fine) * 0.01745329f; c = cosf(a); sn = sinf(a); }
static void presentRectAny(int x0, int y0, int x1, int y1) {
  float cs, sn; angleCS(cs, sn);
  float nxs[4], nys[4]; const int xs[4] = {x0, x1 + 1, x0, x1 + 1}, ys[4] = {y0, y0, y1 + 1, y1 + 1};
  for (int i = 0; i < 4; i++) { float u = xs[i] - RC, v = ys[i] - RC; nxs[i] = RC + u * cs - v * sn; nys[i] = RC + u * sn + v * cs; }
  int nx0 = (int)floorf(min(min(nxs[0], nxs[1]), min(nxs[2], nxs[3]))) - 1, nx1 = (int)ceilf(max(max(nxs[0], nxs[1]), max(nxs[2], nxs[3]))) + 1;
  int ny0 = (int)floorf(min(min(nys[0], nys[1]), min(nys[2], nys[3]))) - 1, ny1 = (int)ceilf(max(max(nys[0], nys[1]), max(nys[2], nys[3]))) + 1;
  nx0 = max(0, nx0) & ~1; ny0 = max(0, ny0) & ~1; nx1 = min(W - 1, nx1) | 1; ny1 = min(H - 1, ny1) | 1;
  if (nx1 < nx0 || ny1 < ny0) return;
  int nw = nx1 - nx0 + 1, nh = ny1 - ny0 + 1;
  const int32_t C16 = lroundf(cs * 65536), S16 = lroundf(sn * 65536);
  uint32_t t0 = micros();
  panel->startWrite();
  panel->writeAddrWindow(nx0, ny0, nw, nh);
  int rowsPer = max(1, STRIP_PX / nw);
  for (int r0 = 0; r0 < nh; r0 += rowsPer) {
    int rows = min(rowsPer, nh - r0);
    for (int r = 0; r < rows; r++) {
      float u = nx0 - RC, v = ny0 + r0 + r - RC;                     // logical = c + R(-a)(native - c)
      int32_t lx = lroundf((RC + u * cs + v * sn) * 65536) + 32768, ly = lroundf((RC - u * sn + v * cs) * 65536) + 32768;
      uint16_t *d = strip + r * nw;
      for (int i = 0; i < nw; i++, lx += C16, ly -= S16) {
        int x = lx >> 16, y = ly >> 16;
        d[i] = ((unsigned)x < (unsigned)W && (unsigned)y < (unsigned)H) ? FB[y * W + x] : 0;
      }
    }
    bus->writePixels(strip, (uint32_t)rows * nw);
  }
  panel->endWrite();
  usFlush += micros() - t0; pxSent += (uint32_t)nw * nh;
}
// Send one logical rectangle. The panel needs even start coordinates and even sizes.
static void presentRect(int x0, int y0, int x1, int y1) {
  x0 = max(0, x0) & ~1; y0 = max(0, y0) & ~1; x1 = min(W - 1, x1) | 1; y1 = min(H - 1, y1) | 1;
  if (x1 < x0 || y1 < y0) return;
  if (!strip) strip = (uint16_t *)heap_caps_malloc(STRIP_PX * 2, MALLOC_CAP_INTERNAL);
  if (!strip) return;
  if (cfg.fine) { presentRectAny(x0, y0, x1, y1); return; }
  int nx0, ny0, nw, nh;                                       // the same rectangle in panel (native) coordinates
  switch (cfg.rot) {
    case 1: nx0 = H - 1 - y1; ny0 = x0; nw = y1 - y0 + 1; nh = x1 - x0 + 1; break;
    case 2: nx0 = W - 1 - x1; ny0 = H - 1 - y1; nw = x1 - x0 + 1; nh = y1 - y0 + 1; break;
    case 3: nx0 = y0; ny0 = W - 1 - x1; nw = y1 - y0 + 1; nh = x1 - x0 + 1; break;
    default: nx0 = x0; ny0 = y0; nw = x1 - x0 + 1; nh = y1 - y0 + 1; break;
  }
  uint32_t t0 = micros();
  panel->startWrite();
  panel->writeAddrWindow(nx0, ny0, nw, nh);
  int rowsPer = max(1, STRIP_PX / nw);
  for (int r0 = 0; r0 < nh; r0 += rowsPer) {
    int rows = min(rowsPer, nh - r0);
    switch (cfg.rot) {
      case 0:
        for (int r = 0; r < rows; r++) memcpy(strip + r * nw, FB + (ny0 + r0 + r) * W + nx0, nw * 2);
        break;
      case 1:                                                 // native (nx, ny) = logical (x = ny, y = H-1-nx)
        for (int i = 0; i < nw; i++) { const uint16_t *src = FB + (H - 1 - (nx0 + i)) * W + (ny0 + r0); for (int r = 0; r < rows; r++) strip[r * nw + i] = src[r]; }
        break;
      case 2:                                                 // native (nx, ny) = logical (W-1-nx, H-1-ny)
        for (int r = 0; r < rows; r++) { const uint16_t *src = FB + (H - 1 - (ny0 + r0 + r)) * W + (W - 1 - nx0); uint16_t *d = strip + r * nw; for (int i = 0; i < nw; i++) d[i] = *(src - i); }
        break;
      default:                                                // native (nx, ny) = logical (x = W-1-ny, y = nx)
        for (int i = 0; i < nw; i++) { const uint16_t *src = FB + (nx0 + i) * W + (W - 1 - (ny0 + r0)); for (int r = 0; r < rows; r++) strip[r * nw + i] = *(src - r); }
        break;
    }
    bus->writePixels(strip, (uint32_t)rows * nw);
  }
  panel->endWrite();
  usFlush += micros() - t0; pxSent += (uint32_t)nw * nh;
}
static void presentDirty() {
  if (dX1 >= dX0 && dY1 >= dY0) presentRect(dX0, dY0, dX1, dY1);
  dX0 = W; dY0 = H; dX1 = -1; dY1 = -1;
}

// Black out a rectangle of CONTENT. Clipped to the disc inside the rim ring (radius 219), so clearing a block near the
// edge can never bite a notch out of the ring.
static const int CONTENT_R = 219;
static void clearRect(int x0, int y0, int x1, int y1) {
  x0 = max(0, x0); y0 = max(0, y0); x1 = min(W - 1, x1); y1 = min(H - 1, y1);
  if (x1 < x0 || y1 < y0) return;
  for (int y = y0; y <= y1; y++) {
    int dy = y - CY, rr = CONTENT_R * CONTENT_R - dy * dy;
    if (rr <= 0) continue;
    int hw = (int)sqrtf((float)rr), a = max(x0, CX - hw), b = min(x1, CX + hw);
    if (b >= a) memset(FB + y * W + a, 0, (b - a + 1) * 2);
  }
  markDirty(x0, y0, x1, y1);
}
static void clearAll() { memset(FB, 0, (size_t)W * H * 2); markAll(); }
static void fillRectC(int x0, int y0, int x1, int y1, uint16_t col) {
  x0 = max(0, x0); y0 = max(0, y0); x1 = min(W - 1, x1); y1 = min(H - 1, y1);
  if (x1 < x0 || y1 < y0) return;
  for (int y = y0; y <= y1; y++) { uint16_t *d = FB + y * W + x0; for (int x = x0; x <= x1; x++) *d++ = col; }
  markDirty(x0, y0, x1, y1);
}
// Black out a disc (keeps the rim ring outside it).
static void clearDisc(int cx, int cy, int r) {
  for (int dy = -r; dy <= r; dy++) {
    int y = cy + dy; if ((unsigned)y >= (unsigned)H) continue;
    int hw = (int)sqrtf((float)(r * r - dy * dy));
    int x0 = max(0, cx - hw), x1 = min(W - 1, cx + hw);
    memset(FB + y * W + x0, 0, (x1 - x0 + 1) * 2);
  }
  markDirty(cx - r, cy - r, cx + r, cy + r);
}

static inline void blendTo(uint16_t *p, RGB c, uint32_t a) {         // a: 0..255
  if (a >= 250) { *p = pack(c); return; }
  uint16_t d = *p;
  uint32_t dr = (d >> 8) & 0xF8, dg = (d >> 3) & 0xFC, db = (d << 3) & 0xF8;
  *p = pack(dr + (((int)c.r - (int)dr) * (int)a >> 8), dg + (((int)c.g - (int)dg) * (int)a >> 8), db + (((int)c.b - (int)db) * (int)a >> 8));
}

// Missing glyphs (3.0.3.0: "TAP = BACK ONE" lost its '=' without a word): still skipped on the screen, but
// each (font, character) pair is reported ONCE over serial, so a new text with a character the font lacks shows up on the bench.
static const char *fontName(const Font &f) {
  return &f == &F_LABEL ? "F_LABEL" : &f == &F_LABEL_L ? "F_LABEL_L" : &f == &F_MONO ? "F_MONO" : &f == &F_NUM || &f == &F_NUM_GLOW ? "F_NUM"
       : &f == &F_SPEED ? "F_SPEED" : &f == &F_MED ? "F_MED" : &f == &F_GEAR || &f == &F_GEAR_GLOW ? "F_GEAR" : "F_LOGO";
}
static void glyphMissing(const Font &f, uint8_t ch) {
  static const Font *seenF[24]; static uint8_t seenC[24]; static int n = 0;
  for (int i = 0; i < n; i++) if (seenF[i] == &f && seenC[i] == ch) return;
  if (n < 24) { seenF[n] = &f; seenC[n] = ch; n++; }
  Serial.printf("missing glyph '%c' (0x%02X) in %s\n", ch >= 32 && ch < 127 ? ch : '?', ch, fontName(f));
}
static const Glyph *findGlyph(const Font &f, uint8_t ch, bool report = true) {
  for (uint8_t i = 0; i < f.n; i++) if (f.g[i].ch == ch) return &f.g[i];
  if (report) glyphMissing(f, ch);
  return nullptr;
}
// Next character code of a text. Texts are plain ASCII except the degree sign: written "°" (UTF-8 C2 B0) in the source,
// stored in the fonts as the single byte 0xB0.
static inline uint8_t nextCh(const char *&p) {
  uint8_t c = (uint8_t)*p; if (!c) return 0;
  p++;
  if (c == 0xC2 && (uint8_t)*p == 0xB0) { p++; return 0xB0; }
  return c;
}
static int textWidth(const Font &f, const char *s, int spacing) {
  int w = 0;
  for (const char *p = s; *p;) { const Glyph *g = findGlyph(f, nextCh(p)); if (g) w += g->adv + spacing; }
  return w > 0 ? w - spacing : 0;
}
// (x, y) = pen position on the baseline. alpha scales the whole glyph (0..255).
static void drawGlyph(const Font &f, const Glyph *g, int x, int y, RGB col, uint8_t alpha = 255) {
  if (!g || !g->w || !alpha) return;
  const uint8_t *d = f.data + g->off;
  int stride = (g->w + 1) / 2, gx = x + g->xo, gy = y + g->yo;
  int cx0 = max(0, -gx), cx1 = min((int)g->w, W - gx);
  if (cx1 <= cx0) return;
  uint32_t scale = (uint32_t)alpha * 17;                      // a4 * scale >> 8  ->  0..255
  for (int row = 0; row < g->h; row++) {
    int py = gy + row;
    if ((unsigned)py >= (unsigned)H) continue;
    const uint8_t *r = d + row * stride;
    uint16_t *dst = FB + py * W + gx;
    for (int cx = cx0; cx < cx1; cx++) {
      uint8_t b = r[cx >> 1];
      uint8_t a4 = (cx & 1) ? (b & 0x0F) : (b >> 4);
      if (a4) blendTo(dst + cx, col, (a4 * scale) >> 8);
    }
  }
  markDirty(gx + cx0, max(0, gy), gx + cx1 - 1, min(H - 1, gy + g->h - 1));
}
static void drawTextLeft(const Font &f, const char *s, int x, int yBase, RGB col, int spacing = 0, uint8_t alpha = 255) {
  for (const char *p = s; *p;) {
    const Glyph *g = findGlyph(f, nextCh(p));
    if (!g) continue;
    drawGlyph(f, g, x, yBase, col, alpha);
    x += g->adv + spacing;
  }
}
static void drawText(const Font &f, const char *s, int xCenter, int yBase, RGB col, int spacing = 0, uint8_t alpha = 255) {
  drawTextLeft(f, s, xCenter - textWidth(f, s, spacing) / 2, yBase, col, spacing, alpha);
}

// ---- fit-or-shrink (3.0.3.0): centred text that never runs past the round edge --------------------------------------------
// TEXT_R = how far from the centre any text may reach (the rim ring starts at 222; 206 leaves a clear gap before it).
// lineRoom() = the chord of that circle at the line's narrowest row (cap top or baseline, whichever is further from the centre).
// fitPlan() tries, in order: the big font with spacing spMax..0 on one line; two lines (split at the space that balances them);
// the same with the small font; finally the small font cut short at a word (or letter) boundary. fitDraw() draws the plan.
static const int TEXT_R = 206;
static int capH(const Font &f) { const Glyph *g = findGlyph(f, 'H', false); if (!g) g = findGlyph(f, '8', false); return g ? -g->yo : 20; }
static int lineRoom(const Font &f, int yBase, int r = TEXT_R) {
  int top = yBase - capH(f), bot = yBase + 2;
  int dy = max(abs(top - CY), abs(bot - CY));
  return dy >= r ? 0 : 2 * (int)sqrtf((float)(r * r - dy * dy));
}
struct FitPlan { const Font *f; int sp, lines, y[2], w; char t[2][40]; };
static FitPlan fitPlan(const Font &big, const Font &small, const char *s, int y1, int y2a, int gap, int spMax, int maxLines = 2, int r = TEXT_R) {
  FitPlan p = {}; p.lines = 1;
  const Font *fs[2] = {&big, &small};
  for (int k = 0; k < (&big == &small ? 1 : 2); k++) {
    const Font &f = *fs[k];
    const int spMin = (k == 0 && &big == &F_LABEL_L && spMax > 0) ? 1 : 0;   // the condensed big font needs a pixel between letters
    for (int sp = spMax; sp >= spMin; sp--) {
      int w = textWidth(f, s, sp);
      if (w <= lineRoom(f, y1, r)) { p.f = &f; p.sp = sp; p.lines = 1; p.y[0] = y1; p.w = w; snprintf(p.t[0], sizeof p.t[0], "%s", s); return p; }
    }
    if (maxLines < 2) continue;
    // every split at a space, a double space first, then the most balanced; the first one whose two lines both fit wins (widest spacing first)
    size_t n = strlen(s); int cut[16], bal[16], nc = 0;
    for (size_t i = 1; i + 1 < n && nc < 16; i++) if (s[i] == ' ' && s[i - 1] != ' ') {
      char a[40], b[40]; snprintf(a, sizeof a, "%.*s", (int)i, s); const char *rr = s + i; while (*rr == ' ') rr++; snprintf(b, sizeof b, "%s", rr);
      cut[nc] = (int)i; bal[nc] = max(textWidth(f, a, 0), textWidth(f, b, 0)) - (s[i + 1] == ' ' ? 1000 : 0); nc++;   // "A  B" = two items: split there first
    }
    for (int i = 1; i < nc; i++) for (int j = i; j > 0 && bal[j] < bal[j - 1]; j--) { std::swap(bal[j], bal[j - 1]); std::swap(cut[j], cut[j - 1]); }
    for (int sp = spMax; sp >= spMin; sp--) for (int c = 0; c < nc; c++) {
      char a[40], b[40]; snprintf(a, sizeof a, "%.*s", cut[c], s); const char *rr = s + cut[c]; while (*rr == ' ') rr++; snprintf(b, sizeof b, "%s", rr);
      // 3.0.4.0: "CAL STOPPED - MOVING" broke as "CAL STOPPED -" / "MOVING": a dash at the line break is dropped
      size_t la = strlen(a); if (la > 2 && a[la - 1] == '-' && a[la - 2] == ' ') a[la - 2] = 0;
      if (b[0] == '-' && b[1] == ' ') memmove(b, b + 2, strlen(b + 2) + 1);
      int wa = textWidth(f, a, sp), wb = textWidth(f, b, sp);
      if (wa <= lineRoom(f, y2a, r) && wb <= lineRoom(f, y2a + gap, r)) {
        p.f = &f; p.sp = sp; p.lines = 2; p.y[0] = y2a; p.y[1] = y2a + gap; p.w = max(wa, wb);
        snprintf(p.t[0], sizeof p.t[0], "%s", a); snprintf(p.t[1], sizeof p.t[1], "%s", b); return p;
      }
    }
  }
  // nothing fits whole: the small font, one line, cut at the last space that fits (or letter by letter for one long word)
  p.f = &small; p.sp = 0; p.lines = 1; p.y[0] = y1;
  char t[40]; snprintf(t, sizeof t, "%s", s); int room = lineRoom(small, y1, r);
  while (t[0] && textWidth(small, t, 0) > room) {
    char *sp = strrchr(t, ' ');
    if (sp && sp != t) *sp = 0; else t[strlen(t) - 1] = 0;   // drop the last word; one long word loses letters
  }
  snprintf(p.t[0], sizeof p.t[0], "%s", t); p.w = textWidth(small, t, 0);
  return p;
}
static void fitDraw(const FitPlan &p, RGB col, uint8_t alpha = 255) { for (int i = 0; i < p.lines; i++) drawText(*p.f, p.t[i], CX, p.y[i], col, p.sp, alpha); }
static FitPlan fitText(const Font &big, const Font &small, const char *s, int y1, int y2a, int gap, RGB col, int spMax, int maxLines = 2, int r = TEXT_R) {
  FitPlan p = fitPlan(big, small, s, y1, y2a, gap, spMax, maxLines, r); fitDraw(p, col); return p;
}

// Small soft dot (g-force face, comet head). Blends, so keep the radius small.
static void glowDot(int cx, int cy, int r0, int r1, RGB col, uint8_t alpha = 255) {
  int rr1 = r1 * r1, rr0 = r0 * r0;
  for (int y = -r1; y <= r1; y++) {
    int py = cy + y; if ((unsigned)py >= (unsigned)H) continue;
    for (int x = -r1; x <= r1; x++) {
      int px = cx + x; if ((unsigned)px >= (unsigned)W) continue;
      int d2 = x * x + y * y;
      if (d2 > rr1) continue;
      uint32_t a = alpha;
      if (d2 > rr0) { uint32_t t = 255 - (uint32_t)(d2 - rr0) * 255 / (uint32_t)(rr1 - rr0); a = alpha * t / 255 * t / 255; }
      if (a) blendTo(FB + py * W + px, col, a);
    }
  }
  markDirty(max(0, cx - r1), max(0, cy - r1), min(W - 1, cx + r1), min(H - 1, cy + r1));
}

// ---- rings: 1/8-degree radial strokes from an integer sine table ------------------------------------------------------
static const int TRIG_N = 2880;
static int16_t SINQ[TRIG_N], COSQ[TRIG_N];                    // Q14
static void initTrig() { for (int i = 0; i < TRIG_N; i++) { float a = i * (6.2831853f / TRIG_N); SINQ[i] = (int16_t)lroundf(sinf(a) * 16384); COSQ[i] = (int16_t)lroundf(cosf(a) * 16384); } }
// f0..f1 = fractions of a full turn clockwise from startDeg (0 = 3 o'clock, 270 = 12 o'clock). colAt(f) -> colour.
template <typename ColFn> static void ringArc(int ro, int ri, float startDeg, float f0, float f1, ColFn colAt) {
  if (f1 <= f0) return;
  int i0 = (int)(f0 * TRIG_N), i1 = (int)(f1 * TRIG_N), base = (int)(startDeg / 360.0f * TRIG_N);
  uint16_t col = 0; int lastSeg = -1;
  int bx0 = W, by0 = H, bx1 = -1, by1 = -1;
  for (int i = i0; i <= i1; i++) {
    int seg = i / 60;                                         // colour step every 7.5 degrees
    if (seg != lastSeg) { lastSeg = seg; col = colAt((float)(seg * 60) / TRIG_N); }
    int k = ((i + base) % TRIG_N + TRIG_N) % TRIG_N;
    int c = COSQ[k], sn = SINQ[k];
    for (int r = ri; r <= ro; r++) {
      int x = CX + ((r * c + 8192) >> 14), y = CY + ((r * sn + 8192) >> 14);
      if ((unsigned)x < (unsigned)W && (unsigned)y < (unsigned)H) FB[y * W + x] = col;
    }
    int ex = CX + ((ro * c) >> 14), ey = CY + ((ro * sn) >> 14), ix = CX + ((ri * c) >> 14), iy = CY + ((ri * sn) >> 14);
    bx0 = min(bx0, min(ex, ix)); bx1 = max(bx1, max(ex, ix)); by0 = min(by0, min(ey, iy)); by1 = max(by1, max(ey, iy));
  }
  markDirty(max(0, bx0 - 1), max(0, by0 - 1), min(W - 1, bx1 + 1), min(H - 1, by1 + 1));
}
static inline RGB sweepColor(float f) { return mix(C_PRI, C_SEC, f < 0.5f ? f * 2 : (1 - f) * 2); }
// Full-circle rim (animations): fractions from 12 o'clock.
static void rimArc(float f0, float f1, float bright, bool red, int ro = 231, int ri = 222) {
  ringArc(ro, ri, 270, clamp01(f0), clamp01(f1), [&](float f) { return dim(red ? C_SHIFT : sweepColor(f), bright); });
}

// ---- bar tach block ------------------------------------------------------------------------------------------------
static const int BARS = 22, BAR_X0 = 60, BAR_X1 = 404, BAR_Y0 = 66, BAR_Y1 = 198;
static void barsBlock(int lit, bool red) {                    // clear + redraw the whole block (direct writes, ~3 ms)
  clearRect(BAR_X0, BAR_Y0, BAR_X1, BAR_Y1);
  for (int pass = 0; pass < 2; pass++)                        // glows first, then the solid bars on top
    for (int i = 0; i < BARS; i++) {
      int x = 68 + (int)(i * 14.4f), h = 28 + (int)(i * 4.2f);
      bool on = i < lit;
      if (pass == 0 && !on) continue;
      RGB c = !on ? C_DARK : red ? C_SHIFT : mix(C_PRI, C_SEC, (float)i / (BARS - 1));
      uint16_t col = pass == 0 ? dim(c, 0.27f) : pack(c);
      int bx = pass == 0 ? x - 3 : x, yb = pass == 0 ? 195 : 192, bh = pass == 0 ? h + 6 : h, bw = pass == 0 ? 16 : 10;
      // 3.0.3.0: the last, tallest bars' glow grazed the round edge. Every row is cut at a circle (glow r 224,
      // bar r 220), so the top-right corners of the last bars follow the rim instead of touching it.
      const int rLim = pass == 0 ? 224 : 220;
      for (int k = 0; k < bh; k++) {
        int xs = bx + (6 * k) / (bh > 1 ? bh - 1 : 1), y = yb - k, dy = y - CY;
        if ((unsigned)y >= (unsigned)H || dy * dy >= rLim * rLim) continue;
        int xe = min(xs + bw, CX + (int)sqrtf((float)(rLim * rLim - dy * dy)));
        uint16_t *d = FB + y * W;
        for (int q = xs; q < xe; q++) d[q] = col;
      }
    }
}

static const char *gearStr(int g) {            // -1 nothing, 0 N, 1..6, 7 '-', 8 R
  static const char *T[] = {"N", "1", "2", "3", "4", "5", "6", "-", "R"};
  return (g < 0 || g > 8) ? "" : T[g];
}
static const char *linkText(Link l) {
  switch (l) {
#ifdef SOLO
    case L_PAIR: return "FIND OBD";
    case L_WAIT_HUB: return "OBD LOST";
#else
    case L_PAIR: return "PAIR ME";
    case L_WAIT_HUB: return "NO HUB";
#endif
    case L_NO_DATA: return "NO DATA";
    case L_NO_OBD: return "NO OBD";
    default: return "";
  }
}

// ---- per-knob style --------------------------------------
// Optional "style" flash area (data subtype 0x41) written per order by tools/make-knob.py. Missing/bad -> built-in look.
// Header 32 B: "KSTY", u16 ver=1, u16 hdrlen=32, u32 len, u32 crc32(payload, zlib), 16 B reserved. Payload v1 (little endian):
//   u8 flags, u8 pri[3], u8 sec[3], u8 face, u8 boot, u16 shift, u8 rsv[5]   = 16 B
//   char name[24]
//   if ST_BADGE: u16 w, u16 h, i16 below (image rows below the text baseline), u16 rsv, w*h alpha (letters), w*h alpha (glow)
// The badge replaces the built-in BADGE_TEXT everywhere badge() is drawn (start-up, shutdowns, waiting screen).
enum { ST_COLORS = 1, ST_FACE = 2, ST_BOOT = 4, ST_SHIFT = 8, ST_BADGE = 16 };
struct Style { uint8_t flags; RGB pri, sec; uint8_t face, boot; uint16_t shift; char name[25]; uint16_t bw, bh; int16_t below; const uint8_t *ba, *bg; };
static Style style = {};
static uint32_t crc32buf(const uint8_t *p, size_t n) {
  uint32_t c = 0xFFFFFFFF;
  while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1))); }
  return ~c;
}
static void loadStyle() {
  const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x41, "style");
  if (!p) { Serial.println("style: no style area (built-in look)"); return; }
  uint8_t h[32];
  if (esp_partition_read(p, 0, h, sizeof h) != ESP_OK || memcmp(h, "KSTY", 4)) { Serial.println("style: empty (built-in look)"); return; }
  uint16_t ver = h[4] | h[5] << 8, hl = h[6] | h[7] << 8;
  uint32_t len, crc; memcpy(&len, h + 8, 4); memcpy(&crc, h + 12, 4);
  if (ver != 1 || hl != 32 || len < 40 || len > p->size - 32) { Serial.println("style: bad header"); return; }
  uint8_t *d = (uint8_t *)heap_caps_malloc(len, MALLOC_CAP_SPIRAM);
  if (!d) { Serial.println("style: no memory"); return; }
  if (esp_partition_read(p, 32, d, len) != ESP_OK || crc32buf(d, len) != crc) { Serial.println("style: bad checksum"); free(d); return; }
  Style s = {};
  s.flags = d[0]; s.pri = {d[1], d[2], d[3]}; s.sec = {d[4], d[5], d[6]}; s.face = d[7]; s.boot = d[8]; s.shift = d[9] | d[10] << 8;
  memcpy(s.name, d + 16, 24); s.name[24] = 0;
  if (s.flags & ST_BADGE) {
    const uint8_t *b = d + 40;
    s.bw = b[0] | b[1] << 8; s.bh = b[2] | b[3] << 8; s.below = (int16_t)(b[4] | b[5] << 8);
    if (len < 48 || !s.bw || !s.bh || s.bw > W || s.bh > H || len < 48 + 2u * s.bw * s.bh) { s.flags &= ~ST_BADGE; Serial.println("style: bad badge, ignored"); }
    else { s.ba = d + 48; s.bg = s.ba + s.bw * s.bh; }
  }
  style = s;
  Serial.printf("style: \"%s\" flags %02x badge %dx%d\n", style.name, style.flags, style.bw, style.bh);
}
// 8-bit alpha map, top-left (x, y), tinted with col, scaled by alpha. Clipped to the screen.
static void drawAlpha8(const uint8_t *m, int w, int h, int x, int y, RGB col, uint8_t alpha) {
  if (!m || !alpha) return;
  int cx0 = max(0, -x), cx1 = min(w, W - x), cy0 = max(0, -y), cy1 = min(h, H - y);
  if (cx1 <= cx0 || cy1 <= cy0) return;
  for (int row = cy0; row < cy1; row++) {
    const uint8_t *r = m + row * w;
    uint16_t *dst = FB + (y + row) * W + x;
    for (int cx = cx0; cx < cx1; cx++) if (r[cx]) blendTo(dst + cx, col, (r[cx] * (uint32_t)alpha) >> 8);
  }
  markDirty(x + cx0, y + cy0, x + cx1 - 1, y + cy1 - 1);
}

static bool needFull = true;                                  // the next face frame must redraw everything
static void badge(int yBase, float alpha, RGB glow) {         // BADGE_TEXT + its soft glow (pre-blurred sprite)
  if (alpha <= 0) return;
  uint8_t a = (uint8_t)(255 * clamp01(alpha));
  if (style.flags & ST_BADGE) {                               // custom-order badge (same look: tinted glow + white letters)
    int x = CX - style.bw / 2, y = yBase + style.below - style.bh;
    drawAlpha8(style.bg, style.bw, style.bh, x, y, glow, (uint8_t)(a * 0.55f));
    drawAlpha8(style.ba, style.bw, style.bh, x, y, C_WHITE, a);
    return;
  }
  drawText(F_LOGO_GLOW, BADGE_TEXT, CX, yBase, glow, 0, (uint8_t)(a * 0.55f));
  drawText(F_LOGO, BADGE_TEXT, CX, yBase, C_WHITE, 0, a);
}

// Info / pairing screen (hold 3 s while the car link is not live). 3.0.3.0: rebuilt in the knob's own fonts (it was the only
// screen in the tiny built-in mixed-case font, with lines running into the edge), dim gradient rim like the vitals face,
// every line fitted inside TEXT_R.
static void renderInfo(Link l) {
  static Link last = L_OK; static uint32_t lastDraw = 0;
  if (!needFull && l == last && millis() - lastDraw < 1000) return;
  needFull = false; last = l; lastDraw = millis();
  clearAll();
  rimArc(0, 1, 0.4f, false);
  fitText(F_MONO, F_LABEL, "DASHKNOB", 100, 100, 0, C_PRI, 2, 1);
  char b[40];
#ifdef SIM
  snprintf(b, sizeof b, "SIM - NO RADIO");
#else
  snprintf(b, sizeof b, "%s", NimBLEDevice::getAddress().toString().c_str());
  for (char *q = b; *q; q++) *q = toupper((unsigned char)*q);
#endif
  fitText(F_LABEL, F_LABEL, b, 134, 134, 0, C_MUTED, 2, 1);
  bool ok = l == L_OK;                                           // the state, big, in the colours the faces use for it
  drawText(F_LABEL_L, ok ? "LINK OK" : linkText(l), CX, 196, ok ? C_PRI : C_YELLOW, 4);
  fillRectC(CX - 60, 216, CX + 60, 218, dim(ok ? C_PRI : C_YELLOW, 0.5f));
#ifdef SOLO
  snprintf(b, sizeof b, "OBD ADAPTER %s", (const char *)obdStatus);
  fitText(F_LABEL, F_LABEL, b, 262, 262, 0, C_WHITE, 3, 1);
  fitText(F_LABEL, F_LABEL, "BLUETOOTH LE OBD ADAPTER IN THE PORT", 296, 296, 26, C_MUTED, 2, 2);
#else
  fitText(F_LABEL, F_LABEL, "1  HEAD UNIT BLUETOOTH", 258, 258, 0, C_WHITE, 2, 1);
  fitText(F_LABEL, F_LABEL, "PAIR NEW DEVICE", 284, 284, 0, C_MUTED, 2, 1);
  fitText(F_LABEL, F_LABEL, "2  CAR HOME SETTINGS", 318, 318, 0, C_WHITE, 2, 1);
  fitText(F_LABEL, F_LABEL, "SHIFT KNOB", 344, 344, 0, C_MUTED, 2, 1);
#endif
  snprintf(b, sizeof b, "V%d.%d.%d.%d  MOTION %s", FW_VER[0], FW_VER[1], FW_VER[2], FW_VER[3], imuOk ? "OK" : "MISSING");
  fitText(F_LABEL, F_LABEL, b, 384, 384, 0, imuOk ? C_MUTED : C_YELLOW, 2, 1);
}

// ---- face 0: gradient bar tach, italic gear with glow, speed -------------------------------------------------------------
// Rev-match: rpm per km/h learned for each gear while cruising, so the face can show where the engine will be one gear down.
static float gearRatio[6] = {0}; static uint16_t gearSeen[6] = {0};
// No shift cues: the rev-match hint is not shown (SHOW_REV_MATCH).
// The ratios are still learned (cheap, kept for a possible later option).
static const bool SHOW_REV_MATCH = false;
static int revMatch(Link l, int g) {
  if (!SHOW_REV_MATCH) return 0;
  if (l != L_OK || g < 2 || g > 6 || hubKph < 20 || gearSeen[g - 2] < 40) return 0;
  return (int)lroundf(gearRatio[g - 2] * hubKph / 50.0f) * 50;
}
static void bigNum(const char *s, int cx, int yBase, RGB glow, RGB ink);
static void renderBars(Link l, int g) {
  static int lastRm = -1;
  static int lastLit = -1, lastGear = -99, lastMph = -1; static bool lastOk = false, lastShown = false; static Link lastLink = L_OK;
  int r = (int)shownRpm;
  bool ok = l == L_OK, shown = gearShown();
  int lit = !ok ? 0 : (int)lroundf(BARS * min(1.0f, (float)r / TACH_FULL_RPM));   // 3.0.4.0: no shift light, the bars keep their colours
  int mph = (int)lroundf(hubKph * 0.621371f);
  bool full = needFull || ok != lastOk || (!ok && l != lastLink) || shown != lastShown;
  if (full) { clearAll(); needFull = false; lastLit = -1; lastGear = -99; lastMph = -1; }
  if (lit != lastLit || full) barsBlock(lit, false);
  if (!ok) {
    if (full) { badge(340, 0.32f, C_PRI); drawText(F_MONO, linkText(l), CX, 398, C_YELLOW, 1); }
  } else if (!shown) {                                         // STANDALONE in an automatic: no gear, the speed takes the whole band
    if (mph != lastMph || full) {
      clearRect(0, 204, W - 1, 404);
      char buf[8]; snprintf(buf, sizeof buf, "%d", mph);
      bigNum(buf, CX, 348, C_PRI, C_WHITE);
      drawText(F_LABEL, "MPH", CX, 386, C_MUTED, 7);
    }
  } else if (g != lastGear || mph != lastMph || full || revMatch(l, g) != lastRm) {
    clearRect(0, 204, W - 1, 404);                             // gear, speed, labels + rev-match live in this band (full width: the old rev-match line ran past x 430 and left its tail behind)
    const char *gs = gearStr(g);
    drawText(F_GEAR_GLOW, gs, 168, 362, C_PRI, 0, 150);
    drawText(F_GEAR, gs, 168, 362, C_WHITE);
    drawText(F_LABEL, "GEAR", 168, 398, C_MUTED, 7);
    char buf[8]; snprintf(buf, sizeof buf, "%d", mph);
    drawText(F_SPEED, buf, 330, 330, C_PRI, -1);
    drawText(F_LABEL, "MPH", 330, 362, C_MUTED, 7);
    // Rev-match (shift info, read while driving): 3.0.3.0 = the big label font, ABOVE the speed (the free corner under the
    // bars); at the old spot under MPH a 24 px line would have run into the edge.
    int rm = revMatch(l, g); lastRm = rm;
    if (rm) { char rb[16]; snprintf(rb, sizeof rb, "TO %d  %d", g - 1, rm); drawText(F_LABEL_L, rb, 322, 240, C_SEC, 1); }
  }
  lastLit = lit; lastGear = g; lastMph = mph; lastOk = ok; lastLink = l; lastShown = shown;
}

// ---- g-force: IMU -> acceleration of the car in g (lon + = speeding up, lat + = turning left) ------------------------
struct V3 { float x, y, z; };
static inline V3 vsub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
static inline V3 vadd(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
static inline V3 vmul(V3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
static inline float vdot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 vcross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
static inline float vlen(V3 a) { return sqrtf(vdot(a, a)); }
static inline V3 vnorm(V3 a) { float n = vlen(a); return n > 1e-6f ? vmul(a, 1.0f / n) : V3{0, 0, 1}; }

// The knob leans a different way in every gear, so "level" (the resting gravity reading) is learned per gear slot:
// slot 0..6 = N, 1..6; slot 7 = gear unknown. Learned only while the car is neither speeding up nor slowing down.
static V3 rest[8]; static bool restOk[8];
static V3 fwdAcc = {0, 0, 0};          // running sum that points toward the FRONT of the car in sensor axes
static bool fwdKnown = false;
static V3 accF = {0, 0, 1};            // filtered accelerometer, g
static float gLon = 0, gLat = 0;       // result
static float dvdt = 0;                 // from hub speed, m/s^2
static bool speedSteady = false;
static uint32_t stillSince = 0;
static const int TRAIL = 6;
static float trailX[TRAIL], trailY[TRAIL];

// ---- motion gear: the lever's position, no RPM needed ------------------------------------------------
// Calibration stores which way gravity points in the board for each lever slot (N, 1-6, R). While driving, gravity readings
// are polluted by acceleration and hills, so a shift is tracked with the GYRO instead: start from the slot we were in, integrate
// the rotation until the lever settles (under a second, so no drift), and pick the nearest slot. Bumps rotate the lever too
// little to reach another slot. Absolute gravity is only used to find the first slot, while stopped.
// Thresholds are first guesses until measured on the real lever: serial 'm' prints them live.
static V3 imuA = {0, 0, 1}, mCal[8], mBias = {0, 0, 0}, mAF = {0, 0, 1};
static bool imuFresh = false;
static float mSign = 1, mLastDeg = 0, mPeakDps = 0;
static int8_t calStep = -1;
static volatile float calHold = 0;                               // 0..1 while the lever is held still in a valid spot
static V3 calTmp[8];
static float calTally = 0;
static uint32_t calActive = 0, mShifts = 0, mUnsure = 0, mGaps = 0, mFixes = 0;
static const float M_START = 30, M_END = 8, M_QUIET = 4, M_MIN_SEP = 1.5f;   // deg/s, deg/s, deg/s, degrees between slots

static inline float angDeg(V3 a, V3 b) { return acosf(constrain(vdot(vnorm(a), vnorm(b)), -1.0f, 1.0f)) * 57.29578f; }
static void motionLoad() {
  if (SOLO_BUILD) return;                                          // standalone: no lever-motion gear (3.0.4.0)
  struct { V3 c[8]; float sign; } d;
  if (prefs.getBytes("gearcal", &d, sizeof d) == sizeof d) { memcpy(mCal, d.c, sizeof mCal); mSign = d.sign; mReady = true; }
}
static int nearestSlot(V3 x, float limit) {                    // -1 unless clearly closer to one slot than to any other
  float a1 = 1e9f, a2 = 1e9f; int best = -1;
  for (int i = 0; i < 8; i++) { float d = angDeg(x, mCal[i]); if (d < a1) { a2 = a1; a1 = d; best = i; } else if (d < a2) a2 = d; }
  mLastDeg = a1;
  return a1 <= limit && a1 <= 0.65f * a2 ? best : -1;
}
static void calStart() {
  if (SOLO_BUILD) return;                                          // standalone: GEAR SETUP (ratios) instead, see gsStart()
  calStep = 0; calTally = 0; calActive = millis(); gameArmed = false; menuUntil = 0; needFull = true; Serial.println("\ngear cal start");
}
static void calCancel(const char *msg) { calStep = -1; needFull = true; snprintf(toast, sizeof toast, "%s", msg); toastUntil = millis() + 2500; }
static void calFinish() {
  float closest = 1e9f;
  for (int i = 0; i < 8; i++) for (int j = i + 1; j < 8; j++) closest = min(closest, angDeg(calTmp[i], calTmp[j]));
  Serial.printf("\ngear cal: closest slots %.1f deg, sign tally %.1f\n", closest, calTally);
  if (closest < M_MIN_SEP) { calCancel("TOO CLOSE - REDO"); return; }
  memcpy(mCal, calTmp, sizeof mCal); mSign = calTally >= 0 ? 1 : -1;
  struct { V3 c[8]; float sign; } d; memcpy(d.c, mCal, sizeof mCal); d.sign = mSign;
  prefs.putBytes("gearcal", &d, sizeof d);
  mReady = true; mGear = 7;                                    // the last slot taught was reverse
  calCancel("GEARS SAVED");
}
// IMU SAMPLING TASK (3.0.2.0): motionPoll used to read the sensor itself from loop() every 5 ms, so any slow
// pass (a full-screen send ~57 ms, a GPS read, the web page waiting on the lock) became a gap in the gyro integration and the
// shift was thrown away as "unsure". Now imuTask reads the sensor 200 times a second on its own and stamps each reading with
// the time it was TAKEN; loop() drains the queue and runs exactly the same gear logic on every reading, with dt from those
// stamps. A slow loop pass therefore only delays the answer; it no longer spoils it. Only a real gap in the readings (the
// bus held by the GPS wake-up, the queue overflowing after ~0.3 s) still marks a shift as untrusted, as it should.
// The logic stays on loop()'s side on purpose: calibration writes NVS and toasts, and nothing else has to be shared.
struct ImuSample { float ax, ay, az, gx, gy, gz; uint32_t us; };
static QueueHandle_t imuQ = nullptr;
static volatile uint32_t imuDrops = 0, imuReads = 0;
static void imuTask(void *) {
  const TickType_t period = pdMS_TO_TICKS(5);
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    TickType_t now = xTaskGetTickCount();
    if ((TickType_t)(now - wake) > 4 * period) wake = now;      // after a long wait for the bus: no burst of catch-up reads
    vTaskDelayUntil(&wake, period);
    ImuSample s; bool ok;
    { I2cGuard g_; ok = imu.getAccelerometer(s.ax, s.ay, s.az) && imu.getGyroscope(s.gx, s.gy, s.gz); }
    if (!ok) continue;
    s.us = micros(); imuReads++;
    if (xQueueSend(imuQ, &s, 0) != pdTRUE) imuDrops++;          // loop() stalled > 0.3 s: the gap shows up in the next dt
  }
}
static void motionPoll(const ImuSample &s) {                     // every reading, in order, from loop()
  static uint32_t lastUs = 0, settleUs = 0, quietMs = 0; static bool moving = false, bad = false; static V3 v = {0, 0, 1}, vAlt = {0, 0, 1};
  if (!imuOk) return;
  uint32_t nowUs = s.us;
  float gx = s.gx, gy = s.gy, gz = s.gz;
  V3 a = {s.ax, s.ay, s.az}; imuA = a; imuFresh = true;
  float dt = lastUs ? (nowUs - lastUs) * 1e-6f : 0; lastUs = nowUs;
  mAF = vadd(mAF, vmul(vsub(a, mAF), 0.05f));
  V3 w = vsub({gx, gy, gz}, mBias);
  float dps = vlen(w);
  if (dps > mPeakDps) mPeakDps = dps;
  uint32_t ms = nowUs / 1000;
  if (!moving) {
    if (dps < M_QUIET) mBias = vadd(mBias, vmul(w, 0.01f));
    if (dps > M_END) quietMs = ms;
    if (dps > M_START) {
      moving = true; bad = false; settleUs = 0; mShifts++;
      v = vAlt = (calStep < 0 && mReady && mGear >= 0) ? mCal[mGear] : vnorm(mAF);
    }
  }
  if (moving) {
    if (dt > 0.06f) { bad = true; mGaps++; }                   // readings missing mid-shift (bus busy): this one cannot be trusted
    V3 r = vmul(w, dt * 0.0174533f);
    v = vnorm(vsub(v, vmul(vcross(r, v), calStep >= 0 ? 1.0f : mSign)));
    vAlt = vnorm(vadd(vAlt, vcross(r, vAlt)));
    if (dps < M_END) {
      if (!settleUs) settleUs = nowUs;
      else if (nowUs - settleUs > 120000) {
        moving = false; quietMs = ms;
        if (calStep >= 0) { V3 t = vnorm(a); calTally += angDeg(vAlt, t) - angDeg(v, t); calActive = millis(); }
        else if (mReady) { int n = bad ? -1 : nearestSlot(v, 12); if (n < 0) mUnsure++; mGear = n; }
      }
    } else settleUs = 0;
    return;
  }
  uint32_t held = ms - quietMs;
  if (calStep >= 0) {
    if ((int32_t)(millis() - calActive) > 90000) { calCancel("CAL TIMED OUT"); return; }
    // 0.5 s grabbed the lever on its way through NEUTRAL. Now a gear is only taken when it is (a) held still
    // 1.5 s, (b) clearly away from neutral (at least 2 deg, and at least 60 % as far from N as 1st gear is), and (c) away
    // from every gear already taught. calHold (0..1) drives the progress ring on the screen.
    V3 here = vnorm(mAF);
    bool ok = fabsf(vlen(mAF) - 1) < 0.08f;
    if (ok && calStep > 0) {
      float fromN = angDeg(here, calTmp[0]);
      float need = calStep >= 2 ? max(2.0f, 0.6f * angDeg(calTmp[1], calTmp[0])) : 2.0f;
      if (fromN < need) ok = false;
      for (int i = 1; i < calStep && ok; i++) if (angDeg(here, calTmp[i]) < M_MIN_SEP) ok = false;
    }
    calHold = ok ? min(1.0f, held / 1500.0f) : 0;
    if (ok && held > 1500) {
      calTmp[calStep] = here; calStep++; calActive = millis(); needFull = true; quietMs = ms; calHold = 0;
      if (calStep >= 8) calFinish();
    }
    return;
  }
  // first slot after power-up or an unsure shift: only from gravity, only while the car is stopped
  if (mReady && mGear < 0 && held > 1000 && hubLive && hubKph == 0 && fabsf(vlen(mAF) - 1) < 0.02f) mGear = nearestSlot(mAF, 3);
}
static void renderCal() {
  static int last = -2, lastDots = -1;
  int dots = (int)(calHold * 24 + 0.5f);
  if (!needFull && last == calStep) {
    if (dots == lastDots) return;
    for (int i = 0; i < 24; i++) {                                  // progress ring: fills while the lever is held still
      float a = (i / 24.0f) * 6.2832f - 1.5708f; int x = CX + (int)(206 * cosf(a)), y = CY + (int)(206 * sinf(a));
      gfx->fillCircle(x, y, 6, i < dots ? pack(C_PRI) : pack(30, 34, 40)); markDirty(x - 7, y - 7, x + 7, y + 7);
    }
    lastDots = dots; return;
  }
  needFull = false; last = calStep; lastDots = -1; clearAll();
  static const char *SLOT[] = {"N", "1", "2", "3", "4", "5", "6", "R"};
  // 3.0.3.0: every line fitted inside the progress ring (dots at r 200..212), "TAP = BACK ONE" now has its '='.
  const int RIN = 192;
  fitText(F_LABEL, F_LABEL, "ENGINE OFF  CLUTCH IN", 112, 112, 0, C_MUTED, 3, 1, RIN);
  fitText(F_MONO, F_LABEL, calStep == 0 ? "HOLD IN NEUTRAL" : "MOVE TO", 148, 148, 0, C_PRI, 1, 1, RIN);
  drawText(F_GEAR_GLOW, SLOT[calStep], CX, 300, C_PRI, 0, 150);
  drawText(F_GEAR, SLOT[calStep], CX, 300, C_WHITE);
  fitText(F_LABEL, F_LABEL, "HOLD STILL TILL RING FILLS", 340, 340, 0, C_MUTED, 2, 1, RIN);
  char b[8]; snprintf(b, sizeof b, "%d OF 8", calStep + 1);
  drawText(F_MONO, b, CX, 374, C_SEC);
  // 3.0.4.0: the hand GRIPS the lever here, so a single tap or a 3 s rest does nothing; only a deliberate
  // double-tap steps back (at the first step it cancels). Moving cancels by itself (loopBody: "CAL STOPPED - MOVING").
  fitText(F_LABEL, F_LABEL, calStep > 0 ? "2X TAP = BACK" : "2X TAP = STOP", 402, 402, 0, C_MUTED, 3, 1, RIN);
}
static void calBack() {                                            // double-tap during calibration
  if (calStep <= 0) { calCancel("CAL CANCELLED"); return; }
  calStep--; calHold = 0; needFull = true; calActive = millis(); snprintf(toast, sizeof toast, "BACK ONE"); toastUntil = millis() + 800;
}

static void imuSetup() {
  imuOk = imu.begin(Wire, QMI8658_L_SLAVE_ADDRESS, IIC_SDA, IIC_SCL);
  if (!imuOk) { Serial.println("imu init failed"); return; }
  imu.configAccelerometer(SensorQMI8658::ACC_RANGE_4G, SensorQMI8658::ACC_ODR_250Hz, SensorQMI8658::LPF_MODE_0);
  imu.enableAccelerometer();
  imu.configGyroscope(SensorQMI8658::GYR_RANGE_512DPS, SensorQMI8658::GYR_ODR_224_2Hz, SensorQMI8658::LPF_MODE_0);
  imu.enableGyroscope();
  imuQ = xQueueCreate(64, sizeof(ImuSample));                   // 64 readings = 0.32 s of loop() stall before any is lost
  // Core 1 next to loop() (priority 1), one step higher so a reading is never late behind a frame; each read is ~0.3 ms.
  if (imuQ) xTaskCreatePinnedToCore(imuTask, "imu", 4096, nullptr, 2, nullptr, 1);
  motionLoad();
  if (prefs.isKey("fwd")) {
    size_t n = prefs.getBytes("fwd", &fwdAcc, sizeof fwdAcc);
    fwdKnown = n == sizeof fwdAcc && vlen(fwdAcc) > 0.6f;
  }
}

static uint32_t leverMovedAt = 0, gearChangedAt = 0;       // touch guard: when the lever last moved / the gear last changed
static int faceUndoFrom = -1; static uint32_t faceChangedAt = 0;   // 3.0.9.0: the face before the last tap, for the shift undo
static void imuStep(Link l, int g, uint32_t now) {       // ~50 Hz
  if (dmN) return;                                       // a filming demo moves the dot itself (and learns nothing)
#ifdef SIM
  float ph = (now % 9000) / 9000.0f * 6.2832f;           // bench: a slow figure-of-eight so the face can be judged
  gLon = 0.55f * sinf(ph * 2);
  gLat = 0.7f * sinf(ph);
#else
  if (!imuOk) return;
  if (!imuFresh) return;
  imuFresh = false;
  V3 a = imuA;
  accF = vadd(accF, vmul(vsub(a, accF), 0.25f));
  // lever activity for the touch guard: the reading jumping away from its ~1 s average = the lever is being moved (or a big bump)
  static V3 slow = {0, 0, 1};
  slow = vadd(slow, vmul(vsub(a, slow), 0.02f));
  if (vlen(vsub(a, slow)) > 0.12f) leverMovedAt = now;

  // hub speed -> dv/dt once a second (speed is whole km/h)
  static uint32_t lastV = 0; static int prevKph = -1, steadyN = 0;
  bool hub = l == L_OK;
  if (now - lastV >= 1000) {
    lastV = now;
    if (hub && prevKph >= 0) { dvdt = (hubKph - prevKph) / 3.6f; steadyN = dvdt == 0 ? steadyN + 1 : 0; }
    else { dvdt = 0; steadyN = 0; }
    prevKph = hub ? hubKph : -1;
    speedSteady = steadyN >= 2;
  }
  // "level" for the current gear slot: with the hub, while speed is steady; without it (bench), while the board is still
  int slot = !hub ? 7 : g == 0 ? 0 : (g >= 1 && g <= 6) ? g : 7;
  bool calm = fabsf(vlen(accF) - 1.0f) < 0.04f && vlen(vsub(a, accF)) < 0.03f;
  if (!calm) stillSince = now;
  bool learn = calm && (hub ? speedSteady : now - stillSince > 1500);
  if (learn) {
    if (!restOk[slot]) { rest[slot] = accF; restOk[slot] = true; }
    else rest[slot] = vadd(rest[slot], vmul(vsub(accF, rest[slot]), hub ? 0.01f : 0.05f));
  }
  int use = restOk[slot] ? slot : -1;
  if (use < 0) for (int i = 0; i < 8; i++) if (restOk[i]) { use = i; break; }
  if (use < 0) { gLon = gLat = 0; return; }
  V3 up = vnorm(rest[use]);
  V3 d = vsub(accF, rest[use]);
  V3 hz = vsub(d, vmul(up, vdot(d, up)));                 // part of the change that is level with the road

  // which way is forward? speeding up pushes the reading toward the front, braking toward the rear
  if (hub && fabsf(dvdt) >= 1.1f && vlen(hz) > 0.05f) {
    fwdAcc = vadd(vmul(fwdAcc, 0.995f), vmul(hz, dvdt * 0.02f));
    if (!fwdKnown && vlen(fwdAcc) > 0.6f) { fwdKnown = true; prefs.putBytes("fwd", &fwdAcc, sizeof fwdAcc); }
  }
  V3 f;
  if (fwdKnown) f = vnorm(vsub(fwdAcc, vmul(up, vdot(fwdAcc, up))));
  else {                                                  // not learned yet: assume the top of the screen faces the front
    V3 sy = {0, 1, 0};
    f = vnorm(vsub(sy, vmul(up, vdot(sy, up))));
  }
  V3 left = vcross(up, f);
  gLon += (vdot(hz, f) - gLon) * 0.3f;
  gLat += (vdot(hz, left) - gLat) * 0.3f;
#endif
}

// ---- face 1: g-force dot -------------------------------------------------------------------------------------------
static void renderG(Link l, int g) {
  static float lastFrac = 0; static int lastGear = -99; static char lastTxt[24] = "";
  static int oX[TRAIL + 1], oY[TRAIL + 1]; static bool haveOld = false;
  const int gx = CX, gy = 226;
  const float PX_PER_G = 186.0f;                          // outer ring (168 px) = 0.9 g
  bool ok = l == L_OK;
  int r = (int)shownRpm;
  float frac = ok ? min(1.0f, (float)r / RPM_MAX) : 0;
  bool full = needFull;
  if (full) { clearAll(); needFull = false; lastFrac = -1; lastGear = -99; lastTxt[0] = 0; haveOld = false; }
  // thin RPM ring: draw only the part that changed (3.0.4.0: no shift light, the gradient never turns red)
  if (lastFrac < 0) {
    ringArc(231, 222, 135, 0, 0.75f, [&](float) { return pack(C_DARK); });
    if (frac > 0) ringArc(231, 222, 135, 0, 0.75f * frac, [&](float f) { return pack(mix(C_PRI, C_SEC, f / 0.68f)); });
  } else if (frac > lastFrac + 0.002f) ringArc(231, 222, 135, 0.75f * lastFrac, 0.75f * frac, [&](float f) { return pack(mix(C_PRI, C_SEC, f / 0.68f)); });
  else if (frac < lastFrac - 0.002f) ringArc(231, 222, 135, 0.75f * frac, 0.75f * lastFrac, [&](float) { return pack(C_DARK); });
  else frac = lastFrac;
  lastFrac = frac;

  // erase last frame's dots, then put the grid back (cheap: thin lines only)
  // 3.0.3.0: the status label and the g readout were drawn once, so the dot's trail wiped bits of them for
  // good ("LEAR    ION"). Now a cleared box that overlaps either one makes it redraw.
  const char *lbl = !imuOk ? "NO MOTION SENSOR" : "";
#ifndef SIM
  if (imuOk && !fwdKnown) lbl = "LEARNING DIRECTION";
#endif
  if (dmN) lbl = "";                                              // filming demo: the dot only
  const int LY = imuOk ? 372 : 300;                               // label baseline; its box = LY-16 .. LY+3
  int lw = lbl[0] ? textWidth(F_LABEL, lbl, 3) : 0;
  bool lblHit = full, txtHit = false;
  if (haveOld) for (int i = 0; i <= TRAIL; i++) {
    int x0 = oX[i] - 31, y0 = oY[i] - 31, x1 = oX[i] + 31, y1 = oY[i] + 31;
    clearRect(x0, y0, x1, y1);
    if (lw && x1 >= CX - lw / 2 && x0 <= CX + lw / 2 && y1 >= LY - 16 && y0 <= LY + 3) lblHit = true;
    if (y1 >= 388 && y0 <= 420 && x1 >= 90 && x0 <= 376) txtHit = true;
  }
  if (lblHit && lw) clearRect(CX - lw / 2 - 2, LY - 16, CX + lw / 2 + 2, LY + 3);
  uint16_t grid = pack(44, 49, 56);
  for (int rr = 56; rr <= 168; rr += 56) gfx->drawCircle(gx, gy, rr, grid);
  gfx->drawFastHLine(gx - 172, gy, 344, grid);
  gfx->drawFastVLine(gx, gy - 172, 344, grid);
  if (lblHit && lw) drawText(F_LABEL, lbl, CX, LY, imuOk ? C_MUTED : C_YELLOW, 3);
  if (txtHit) lastTxt[0] = 0;

  float x = gx - gLat * PX_PER_G, y = gy - gLon * PX_PER_G;      // dot moves the way the car is accelerating
  float dx = x - gx, dy = y - gy, dist = sqrtf(dx * dx + dy * dy);
  if (dist > 150) { x = gx + dx * 150 / dist; y = gy + dy * 150 / dist; }
  for (int i = 0; i < TRAIL; i++) { glowDot((int)trailX[i], (int)trailY[i], 3 + i, 7 + i * 2, C_ORANGE, 40 + i * 22); oX[i] = (int)trailX[i]; oY[i] = (int)trailY[i]; }
  glowDot((int)x, (int)y, 11, 30, C_ORANGE, 255);
  glowDot((int)x, (int)y, 6, 9, C_WHITE, 255);
  oX[TRAIL] = (int)x; oY[TRAIL] = (int)y; haveOld = true;
  static uint32_t lastTrail = 0;
  if (millis() - lastTrail > 90) {
    lastTrail = millis();
    for (int i = 0; i < TRAIL - 1; i++) { trailX[i] = trailX[i + 1]; trailY[i] = trailY[i + 1]; }
    trailX[TRAIL - 1] = x; trailY[TRAIL - 1] = y;
  }

  // gear box at the top (always on top of the grid). STANDALONE automatic: the speed instead of a gear.
  bool shown = gearShown();
  int gshow = !shown ? (ok ? (int)lroundf(hubKph * 0.621371f) : -1) + 1000 : ok ? g : 7;
  const int bw = shown ? 44 : 58;
  gfx->fillRoundRect(CX - bw, 30, 2 * bw, 70, 16, pack(8, 9, 11));
  gfx->drawRoundRect(CX - bw, 30, 2 * bw, 70, 16, pack(C_PRI));
  gfx->drawRoundRect(CX - bw + 1, 31, 2 * bw - 2, 68, 15, pack(C_PRI));
  if (shown) drawText(F_MED, gearStr(gshow), CX, 91, C_PRI);
  else { char sb[8]; if (gshow >= 1000) snprintf(sb, sizeof sb, "%d", gshow - 1000); else strcpy(sb, "--"); drawText(F_MONO, sb, CX, 72, C_PRI); drawText(F_LABEL, "MPH", CX, 93, C_MUTED, 4); }
  if (gshow != lastGear || full) markDirty(CX - bw, 30, CX + bw, 100);
  lastGear = gshow;

  float mag = sqrtf(gLon * gLon + gLat * gLat);
  char buf[24];
  const char *dir = mag < 0.05f ? "" : fabsf(gLon) >= fabsf(gLat) ? (gLon > 0 ? " ACCEL" : " BRAKE") : (gLat > 0 ? " LEFT" : " RIGHT");
  snprintf(buf, sizeof buf, "%.2f g%s", mag, dir);
  if (strcmp(buf, lastTxt) != 0 || full) {
    clearRect(90, 388, 376, 420);
    drawText(F_MONO, buf, CX, 414, C_WHITE, 0);
    strcpy(lastTxt, buf);
  }
}


// ---- GPS: LC76G on the shared I2C bus (write to 0x50, read from 0x54; sequence from Waveshare's 09_LC76G_I2C example) -----
// Bench findings the first query after a quiet spell is not answered (it only wakes the module); if nobody
// reads for ~20 s its buffer fills and it stops talking until reset (IO expander 0x20, pin P7). So: poll every second,
// always, and pulse the reset when it has been silent for a while.
static bool gpsFix = false, gpsCourseOk = false, gpsTimeOk = false;
static float gpsKph = 0, gpsCourse = 0;
static double gpsLat = 0, gpsLon = 0;
static int gpsSats = 0, gpsInView = 0, gpsY = 0, gpsMo = 0, gpsD = 0, gpsH = 0, gpsMi = 0;
static uint32_t gpsFixMs = 0, gpsBytes = 0, gpsLines = 0, gpsBad = 0, gpsResets = 0;
static int gsvView[5] = {0, 0, 0, 0, 0};
static bool isNight = false, forceNight = false; static int curBright = BRIGHTNESS;

static double nmeaDeg(const char *f) { double v = atof(f); int d = (int)(v / 100); return d + (v - d * 100) / 60.0; }
static void gpsSentence(char *ln) {                              // one complete line, no CR/LF
  if (ln[0] != '$') return;
  char *star = strchr(ln, '*'); if (!star) { gpsBad++; return; }
  uint8_t sum = 0; for (char *p = ln + 1; p < star; p++) sum ^= (uint8_t)*p;
  if (sum != (uint8_t)strtol(star + 1, nullptr, 16)) { gpsBad++; return; }
  *star = 0; gpsLines++;
  char *f[24]; int n = 0; f[n++] = ln;
  for (char *p = ln; *p && n < 24; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
  const char *type = strlen(f[0]) >= 6 ? f[0] + 3 : "";
  if (!strcmp(type, "RMC") && n >= 10) {
    bool ok = f[2][0] == 'A';
    if (ok) {
      gpsLat = nmeaDeg(f[3]) * (f[4][0] == 'S' ? -1 : 1); gpsLon = nmeaDeg(f[5]) * (f[6][0] == 'W' ? -1 : 1);
      gpsKph = atof(f[7]) * 1.852f;
      if (f[8][0] && gpsKph > 5) { gpsCourse = atof(f[8]); gpsCourseOk = true; }   // course is noise when barely moving
      if (strlen(f[1]) >= 6 && strlen(f[9]) == 6) {
        gpsH = (f[1][0] - '0') * 10 + f[1][1] - '0'; gpsMi = (f[1][2] - '0') * 10 + f[1][3] - '0';
        gpsD = (f[9][0] - '0') * 10 + f[9][1] - '0'; gpsMo = (f[9][2] - '0') * 10 + f[9][3] - '0'; gpsY = 2000 + (f[9][4] - '0') * 10 + f[9][5] - '0';
        gpsTimeOk = gpsY >= 2025;
      }
      gpsFixMs = millis();
    }
    gpsFix = ok;
  } else if (!strcmp(type, "GGA") && n >= 8) gpsSats = atoi(f[7]);
  else if (!strcmp(type, "GSV") && n >= 4 && atoi(f[2]) == 1) {
    int k = f[0][2] == 'P' ? 0 : f[0][2] == 'L' ? 1 : f[0][2] == 'A' ? 2 : f[0][2] == 'B' ? 3 : 4;
    gsvView[k] = atoi(f[3]); gpsInView = gsvView[0] + gsvView[1] + gsvView[2] + gsvView[3] + gsvView[4];
  }
}
static void gpsFeed(const uint8_t *d, int n) {
  static char ln[128]; static int len = 0;
  gpsBytes += n;
  for (int i = 0; i < n; i++) {
    char c = (char)d[i];
    if (c == '\n' || c == '\r') { if (len) { ln[len] = 0; gpsSentence(ln); len = 0; } }
    else if (len < (int)sizeof ln - 1) ln[len++] = c;
    else len = 0;
  }
}
// expWrite / expRead: callers hold i2cLock
static void expWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(0x20); Wire.write(r); Wire.write(v); Wire.endTransmission(); }
static uint8_t expRead(uint8_t r) { Wire.beginTransmission(0x20); Wire.write(r); Wire.endTransmission(false); Wire.requestFrom(0x20, 1); return (uint8_t)Wire.read(); }
static uint32_t gpsFail4 = 0, gpsZero = 0, gpsUsMax = 0, gpsWakes = 0; static bool gpsOff = false;
// One back-to-back exchange per second: query -> 2 ms -> length -> request -> 2 ms -> data (~0.4 KB, ~12 ms at 400 kHz).
// Measured on the bench (many dead ends): after power-up or a reset the module's I2C side is ASLEEP and its
// read address does not answer. It wakes when it gets a query followed by ~0.5 s with NO other traffic on the bus
// (touch / motion reads in that window keep it asleep), then stays awake while it is polled. So an unanswered read
// triggers one blocking 0.5 s wake (rare: start-up and after a reset). If nobody reads for ~20 s its buffer fills.
static void gpsStep(uint32_t t) {
  static uint32_t next = 1500, lastData = 0, lastWake = 0; static uint8_t rst = 0; static uint8_t buf[1024];
  if (gpsOff || (int32_t)(t - next) < 0) return;
  if (rst == 1) { I2cGuard g_; expWrite(1, expRead(1) | 0x80); rst = 0; gpsResets++; lastData = t; next = t + 2500; return; }   // release the reset
  uint32_t u0 = micros();
  static const uint8_t q[] = {0x08, 0x00, 0x51, 0xAA, 0x04, 0x00, 0x00, 0x00};
  next = t + 1000;
  bool woke = false;
  // The bus is held for one whole chunk (query, length, data: ~16 ms for the usual 0.4 KB). After the wake-up query it stays
  // held through the 0.5 s silent wait AND the retry, since any other traffic in that window keeps the module asleep.
  // Between chunks it is let go so a 3 KB backlog does not starve the motion sensor.
  bool held = false;
  auto busTake = [&] { if (!held && i2cLock) xSemaphoreTake(i2cLock, portMAX_DELAY); held = true; };
  auto busGive = [&] { if (held && i2cLock) xSemaphoreGive(i2cLock); held = false; };
  for (int chunk = 0; chunk < 3; chunk++) {                      // at most 3 KB per visit; a backlog drains over a few seconds
    busTake();
    Wire.beginTransmission(0x50); Wire.write(q, 8); Wire.endTransmission(); delay(2);
    uint8_t l[4] = {0, 0, 0, 0};
    int got = Wire.requestFrom(0x54, 4); for (int i = 0; i < got && i < 4; i++) l[i] = Wire.read();
    uint32_t n = l[0] | l[1] << 8 | l[2] << 16 | (uint32_t)l[3] << 24;
    if (got != 4) {
      gpsFail4++;
      if (!woke && !dmN && (t - lastWake > 4000 || !lastWake)) { woke = true; lastWake = t; gpsWakes++; delay(500); chunk--; continue; }   // asleep: that query was the wake-up call
      break;
    }
    if (n == 0 || n > 200000) { gpsZero++; break; }
    uint32_t want = n > sizeof buf ? sizeof buf : n;
    uint8_t r[8] = {0x00, 0x20, 0x51, 0xAA, (uint8_t)want, (uint8_t)(want >> 8), 0, 0};
    delay(2); Wire.beginTransmission(0x50); Wire.write(r, 8); Wire.endTransmission(); delay(2);
    int g2 = Wire.requestFrom(0x54, (int)want);
    for (int i = 0; i < g2; i++) buf[i] = Wire.read();
    if (g2 > 0) { gpsFeed(buf, g2); lastData = t; }
    if (n <= sizeof buf) break;
    next = t + 150; busGive(); delay(2);
  }
  busGive();
  uint32_t us = micros() - u0; if (us > gpsUsMax && !woke) gpsUsMax = us;
  if (t - lastData > 20000) { I2cGuard g_; uint8_t out = expRead(1), cfg = expRead(3); expWrite(1, out & 0x7F); expWrite(3, cfg & 0x7F); rst = 1; next = t + 200; }   // silent: reset it
  if (gpsFix && t - gpsFixMs > 5000) gpsFix = false;
}
// What the GPS face shows. On the bench (SIM, no sky) it borrows the fake drive so the face can be judged.
struct GpsView { bool fix; float kph, course; bool courseOk; int sats; };
static GpsView gpsView() {
  if (dmGps) return {true, dmGpsKph, dmGpsHead, true, 9};          // filming demo
#ifdef SIM
  if (!gpsFix) return {true, (float)hubKph, fmodf(millis() / 60.0f, 360.0f), true, 11};
#endif
  if (hubGpsAt && ageMs(hubGpsAt) < 3000) return {true, hubGpsKph10 / 10.0f, (float)hubGpsHead, hubGpsKph10 >= 30, gpsFix ? gpsSats : 0};   // head unit's GPS wins
  return {gpsFix, gpsKph, gpsCourse, gpsCourseOk, gpsSats};
}

// ---- night (3.0.9.0, 12-16: "nothing automatic"): no sunset / head-unit night dimming any more. Brightness follows the
// head unit's own level (brightStep), which the driver sets by hand. isNight is only the bench / test-mode switch now.
static void nightStep() { isNight = forceNight; }
// ---- heat guard (a hot summer, knob in the sun under a sunroof) -------------------------------------
// Uses the chip's own temperature sensor (reads some degrees above the air around it; ~bench value is printed by 'g').
// Level 1 (>= 75 C): brightness capped at half. Level 2 (>= 88 C): brightness very low + a bare face (gear only) until
// it cools. 6 C of hysteresis so it does not flap. The processor module is rated to about 65 C AMBIENT while running.
static float chipC = 0; static uint8_t heatLevel = 0; static int8_t heatForce = -1;
static void heatStep() {
  static uint32_t last = 0; uint32_t t = millis();
  if (t - last < 2000) return; last = t;
  float c = temperatureRead();
  if (c > -40 && c < 150) chipC = chipC == 0 ? c : chipC + (c - chipC) * 0.3f;
  uint8_t lv = heatLevel;
  if (chipC >= 88) lv = 2; else if (chipC >= 75 && lv < 1) lv = 1;
  if (lv == 2 && chipC < 82) lv = 1;
  if (lv == 1 && chipC < 69) lv = 0;
  if (heatForce >= 0) lv = heatForce;
  if (lv != heatLevel) { heatLevel = lv; needFull = true; }
}
// 3.0.3.0: same idea, still mostly dark (an AMOLED's heat is in its lit pixels) and drawn once, but in the
// knob's own style: a dim amber rim, the italic gear with a soft glow, the reason in the big label font.
static void renderHot(Link l, int g) {
  static int lastG = -99;
  const RGB AMB = {255, 150, 40};
  if (needFull) {
    clearAll(); needFull = false; lastG = -99;
    ringArc(229, 224, 270, 0, 1, [&](float f) { return dim(mix(AMB, C_SHIFT, f < 0.5f ? f * 2 : (1 - f) * 2), 0.45f); });
    fitText(F_LABEL_L, F_LABEL, "SCREEN RESTING", 330, 330, 0, mix(AMB, C_BLACK, 0.25f), 2, 1);
    fitText(F_LABEL, F_LABEL, "TOO HOT - COOLING DOWN", 362, 362, 0, C_MUTED, 3, 1);
  }
  bool shown = gearShown(); int mph = l == L_OK ? (int)lroundf(hubKph * 0.621371f) : -1;
  int gs = shown ? (l == L_OK ? g : 7) : 2000 + mph;
  if (gs != lastG) {
    clearRect(CX - 110, 130, CX + 110, 290);
    if (shown) {
      drawText(F_GEAR_GLOW, gearStr(gs), CX, 274, AMB, 0, 90);
      drawText(F_GEAR, gearStr(gs), CX, 274, {200, 200, 196});
    } else {                                                     // STANDALONE automatic: the speed, same quiet colours
      char b[8]; if (mph >= 0) snprintf(b, sizeof b, "%d", mph); else strcpy(b, "--");
      drawText(F_NUM_GLOW, b, CX, 260, AMB, -2, 90); drawText(F_NUM, b, CX, 260, {200, 200, 196}, -2);
      drawText(F_LABEL, "MPH", CX, 288, C_MUTED, 6);
    }
    lastG = gs;
  }
}

static void brightStep() {                                       // glide, never jump
  // Follow the head unit's own dim level when it tells us (same proportion of our range, floor 25 so it never goes
  // black); otherwise day / night. Stale after the link is gone = fall back.
  bool follow = hubBright > 0 && everFrame && (int32_t)(millis() - lastFrameMs) < 5000 && !forceNight;
  int target = follow ? 25 + (BRIGHTNESS - 25) * hubBright / 255 : isNight ? 60 : BRIGHTNESS;
  if (heatLevel == 1) target = min(target, 100); else if (heatLevel >= 2) target = min(target, 35);
  if (curBright == target) return;
  curBright += curBright < target ? min(3, target - curBright) : -min(3, curBright - target);
  panel->setBrightness(curBright);
}

// ---- 0-60 timer (from the car's speed over the link; 5 readings a second, so good to about 0.1 s) -------------------------
enum { SP_WAIT, SP_READY, SP_RUN, SP_DONE };
static bool spNew = false, spNewBest = false;
static uint8_t spState = SP_WAIT; static uint32_t spT0 = 0, spResult = 0, spBest = 0, spStill = 0;
static int spPrevK = 0; static uint32_t spPrevT = 0; static int spPeak = 0;
static const float K60 = 96.56f;
static void sprintStep(Link l, uint32_t t) {
  if (dmN) return;                                               // a filming demo runs the timer itself (no best saved)
  static int lastK = -1;
  int k = l == L_OK ? hubKph : -1;
  if (k == lastK && spState != SP_WAIT) { if (k != 0) return; }
  if (k < 0) { spState = SP_WAIT; spStill = 0; lastK = k; return; }
  switch (spState) {
    case SP_WAIT: case SP_DONE:
      if (k == 0) { if (!spStill) spStill = t; else if (t - spStill > 800) spState = SP_READY; } else spStill = 0;
      break;
    case SP_READY: if (k > 0) { spState = SP_RUN; spT0 = t - 100; spPeak = k; spPrevK = 0; spPrevT = spT0; } break;   // half a reading period of lag allowed for
    case SP_RUN:
      if (k >= K60) {
        float fr = k > spPrevK ? (K60 - spPrevK) / (float)(k - spPrevK) : 1;
        spResult = (spPrevT - spT0) + (uint32_t)((t - spPrevT) * fr);
        if (!spBest || spResult < spBest) {
          spBest = spResult;
#ifndef SIM
          prefs.putUInt("best60", spBest);
#endif
        }
        spState = SP_DONE; spStill = 0; spNew = true; spNewBest = spBest == spResult;
      } else if (k == 0 || k < spPeak - 8) { spState = SP_WAIT; spStill = 0; }      // lifted off
      spPeak = max(spPeak, k);
      break;
  }
  if (k != lastK) { spPrevK = k; spPrevT = t; }
  lastK = k;
}

// Big italic number with glow, centred. `s` may hold digits, '.' and '-'.
static void bigNum(const char *s, int cx, int yBase, RGB glow, RGB ink) {
  drawText(F_NUM_GLOW, s, cx, yBase, glow, -2, 150);
  drawText(F_NUM, s, cx, yBase, ink, -2);
}
static const char *compass8(float deg) { static const char *N[] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"}; return N[((int)((deg + 22.5f) / 45.0f)) & 7]; }

// ---- face 2: GPS speed + compass rim ---------------------------------------------------------------------------------------
static void renderGps(Link) {
  static float shownHead = 0, drawnHead = -999; static int lastMph = -2, lastSats = -1; static bool lastFix = false; static char lastHd[12] = "";
  GpsView v = gpsView();
  bool full = needFull;
  if (full) { clearAll(); needFull = false; drawnHead = -999; lastMph = -2; lastSats = -1; lastHd[0] = 0; }
  // compass rim, heading-up: the letters turn, the marker at the top stays
  if (v.fix && v.courseOk) { float d = fmodf(v.course - shownHead + 540, 360) - 180; shownHead = fmodf(shownHead + d * 0.18f + 360, 360); }
  if (fabsf(shownHead - drawnHead) >= 1.0f || full) {
    drawnHead = shownHead;
    ringArc(233, 178, 270, 0, 1, [](float) { return (uint16_t)0; });
    for (int b = 0; b < 360; b += 15) {
      int k = (int)(((b - shownHead - 90) / 360.0f) * TRIG_N); k = ((k % TRIG_N) + TRIG_N) % TRIG_N;
      bool card = b % 90 == 0, mid = b % 45 == 0;
      int r0 = 231, r1 = card ? 231 : mid ? 214 : 222;
      uint16_t col = mid ? pack(mix(C_PRI, C_SEC, b / 360.0f)) : pack(70, 76, 84);
      if (!card) for (int o = -1; o <= 1; o++) gfx->drawLine(CX + ((r0 * COSQ[k]) >> 14) + o, CY + ((r0 * SINQ[k]) >> 14), CX + ((r1 * COSQ[k]) >> 14) + o, CY + ((r1 * SINQ[k]) >> 14), col);
      else {
        const char *L = b == 0 ? "N" : b == 90 ? "E" : b == 180 ? "S" : "W";
        int x = CX + ((206 * COSQ[k]) >> 14), y = CY + ((206 * SINQ[k]) >> 14);
        drawText(F_MONO, L, x, y + 11, b == 0 ? C_SEC : C_WHITE);
      }
    }
    gfx->fillTriangle(CX - 11, 2, CX + 11, 2, CX, 22, pack(C_PRI));             // fixed marker = where the nose points
    markAll();
  }
  int mph = v.fix ? (int)lroundf(v.kph * 0.621371f) : -1;
  if (mph != lastMph || v.fix != lastFix) {
    clearRect(CX - 168, 150, CX + 168, 300);
    char b[8]; if (mph >= 0) snprintf(b, sizeof b, "%d", mph); else strcpy(b, "--");
    bigNum(b, CX, 268, C_PRI, C_WHITE);
    drawText(F_LABEL, "MPH  GPS", CX, 296, C_MUTED, 6);
    lastMph = mph;
  }
  char hd[12];
  if (!v.fix) strcpy(hd, "SEARCHING"); else if (!v.courseOk) strcpy(hd, "---"); else snprintf(hd, sizeof hd, "%s %03d", compass8(shownHead), (int)shownHead);
  if (strcmp(hd, lastHd) || v.sats != lastSats || v.fix != lastFix) {
    clearRect(CX - 120, 306, CX + 120, 372);
    drawText(F_MONO, hd, CX, 338, v.fix ? C_PRI : C_YELLOW, 1);
    char sb[16]; snprintf(sb, sizeof sb, "%d SATS", v.fix ? v.sats : gpsInView);
    drawText(F_LABEL, sb, CX, 366, C_MUTED, 4);
    strcpy(lastHd, hd); lastSats = v.sats;
  }
  lastFix = v.fix;
}

// ---- face 3: 0-60 ---------------------------------------------------------------------------------------------------------
static void renderSprint(Link l) {
  static int lastState = -1, lastShown = -1, lastBest = -1; static float lastFrac = -1;
  bool full = needFull;
  if (full) { clearAll(); needFull = false; lastState = -1; lastShown = -1; lastBest = -1; lastFrac = -1; drawText(F_LABEL, "0 - 60 MPH", CX, 92, C_MUTED, 7); }
  uint32_t t = millis();
  float frac = l == L_OK ? clamp01(hubKph / K60) : 0;
  if (spState == SP_DONE) frac = 1;
  if (lastFrac < 0) { ringArc(231, 222, 270, 0, 1, [](float) { return pack(C_DARK); }); lastFrac = 0; }
  if (frac > lastFrac + 0.003f) { rimArc(lastFrac, frac, 1.0f, false); lastFrac = frac; }
  else if (frac < lastFrac - 0.003f) { ringArc(231, 222, 270, frac, lastFrac, [](float) { return pack(C_DARK); }); lastFrac = frac; }
  int shown = spState == SP_RUN ? (int)((t - spT0) / 100) : spState == SP_DONE ? (int)(spResult / 10) + 100000 : -5;
  if (shown != lastShown || spState != lastState) {
    clearRect(CX - 170, 120, CX + 170, 330);
    char b[12];
    if (spState == SP_RUN) snprintf(b, sizeof b, "%d.%d", shown / 10, shown % 10);
    else if (spState == SP_DONE) snprintf(b, sizeof b, "%lu.%02lu", (unsigned long)(spResult / 1000), (unsigned long)(spResult % 1000 / 10));
    else strcpy(b, "-.-");
    bigNum(b, CX, 258, spState == SP_DONE ? C_SEC : C_PRI, C_WHITE);
    const char *msg = l != L_OK ? "NO DATA" : spState == SP_READY ? "READY  -  LAUNCH" : spState == SP_RUN ? "GO" : spState == SP_DONE ? "SECONDS" : "STOP TO ARM";
    drawText(F_MONO, msg, CX, 316, spState == SP_READY ? C_PRI : spState == SP_DONE ? C_SEC : C_MUTED, 1);
    lastShown = shown; lastState = spState;
  }
  if ((int)spBest != lastBest) {
    clearRect(CX - 110, 346, CX + 110, 392);
    char b[20]; if (spBest) snprintf(b, sizeof b, "BEST %lu.%02lu", (unsigned long)(spBest / 1000), (unsigned long)(spBest % 1000 / 10)); else strcpy(b, "BEST -.--");
    drawText(F_MONO, b, CX, 380, C_WHITE, 0);
    lastBest = (int)spBest;
  }
}

// ---- face 4: engine vitals (coolant + battery; sent by Car Home 2.8+) --------------------------------------------------------
static void vitalRow(int yTop, const char *label, const char *val, const char *unit, const char *note, RGB col, float frac) {
  clearRect(CX - 170, yTop, CX + 170, yTop + 132);
  drawText(F_LABEL, label, CX, yTop + 20, C_MUTED, 7);
  int w = textWidth(F_SPEED, val, -1), uw = textWidth(F_MONO, unit, 0), x = CX - (w + 10 + uw) / 2;
  drawTextLeft(F_SPEED, val, x, yTop + 92, C_WHITE, -1);
  drawTextLeft(F_MONO, unit, x + w + 10, yTop + 92, col);
  if (note[0]) drawText(F_LABEL, note, CX + 118, yTop + 20, col, 3);
  int bx0 = CX - 120, bx1 = CX + 120, by = yTop + 110;
  fillRectC(bx0, by, bx1, by + 9, pack(C_DARK));
  int fx = bx0 + (int)((bx1 - bx0) * clamp01(frac));
  for (int x2 = bx0; x2 <= fx; x2++) { uint16_t c = pack(mix(col, C_WHITE, 0.25f * (x2 - bx0) / (float)(bx1 - bx0))); for (int y = by; y <= by + 9; y++) FB[y * W + x2] = c; }
}
static void renderVitals(Link l) {
  static int lastF = -9999, lastV = -1; static bool lastOk = false;
  bool full = needFull, ok = l == L_OK;
  if (full) { clearAll(); needFull = false; lastF = -9999; lastV = -1; rimArc(0, 1, 0.4f, false); }
  int f = ok && hubCoolC > -100 ? (int)lroundf(hubCoolC * 1.8f + 32) : -999, v = ok ? hubVolt10 : 0;
  if (f != lastF || ok != lastOk) {
    char b[8]; if (f > -999) snprintf(b, sizeof b, "%d", f); else strcpy(b, "--");
    bool cold = f > -999 && f < 160, hot = f >= 225;
    vitalRow(84, "COOLANT", b, "°F", hot ? "HOT" : cold ? "COLD" : "", hot ? C_SHIFT : cold ? C_MUTED : C_PRI, f > -999 ? (f - 100) / 150.0f : 0);
    lastF = f;
  }
  if (v != lastV || ok != lastOk) {
    char b[8]; if (v > 0) snprintf(b, sizeof b, "%d.%d", v / 10, v % 10); else strcpy(b, "--");
    bool low = v > 0 && v < 122, high = v > 150;
    vitalRow(244, "BATTERY", b, "V", low ? "LOW" : high ? "HIGH" : "", high ? C_SHIFT : low ? C_YELLOW : C_SEC, v > 0 ? (v - 110) / 40.0f : 0);
    lastV = v;
  }
  lastOk = ok;
}

// ---- face 5: shift pattern (6-speed gate, the gear you are in lights up) -------------------------------------------------------
// R is top-left, left of 1st; it never lights (the car does not report reverse).
static void thickLine(int x0, int y0, int x1, int y1, int half, uint16_t col) {
  if (x0 == x1) fillRectC(x0 - half, min(y0, y1), x0 + half, max(y0, y1), col); else fillRectC(min(x0, x1), y0 - half, max(x0, x1), y0 + half, col);
}
static void renderGate(Link l, int g) {
  static int lastG = -99, lastRpm = -1;
  static const int GX[4] = {CX - 158, CX - 62, CX + 38, CX + 138}, HALF = 78, GY = CY - 14;
  bool full = needFull;
  if (full) { clearAll(); needFull = false; lastG = -99; lastRpm = -1; }
  if (g != lastG) {
    clearRect(0, GY - HALF - 50, W - 1, GY + HALF + 56);
    uint16_t rail = pack(58, 64, 72);
    thickLine(GX[0], GY, GX[3], GY, 4, rail);
    thickLine(GX[0], GY, GX[0], GY - HALF, 4, rail);
    for (int c = 1; c <= 3; c++) thickLine(GX[c], GY - HALF, GX[c], GY + HALF, 4, rail);
    int col = g >= 1 && g <= 6 ? (g + 1) / 2 : -1; bool up = g % 2 == 1;
    if (col > 0) {                                              // lit path: across the neutral bar from the centre, then up or down
      int ex = GX[col], ey = up ? GY - HALF : GY + HALF;
      for (int x = min(GX[2], ex); x <= max(GX[2], ex); x++) { uint16_t c = pack(mix(C_SEC, C_PRI, fabsf(x - GX[2]) / 110.0f)); for (int y = GY - 4; y <= GY + 4; y++) FB[y * W + x] = c; }
      thickLine(ex, GY, ex, ey, 4, pack(C_PRI));
      glowDot(ex, ey, 9, 30, C_PRI, 255); glowDot(ex, ey, 6, 9, C_WHITE, 255);
    } else if (g == 8) {
      thickLine(GX[0], GY, GX[2], GY, 4, pack(C_PRI)); thickLine(GX[0], GY, GX[0], GY - HALF, 4, pack(C_PRI));
      glowDot(GX[0], GY - HALF, 9, 30, C_PRI, 255); glowDot(GX[0], GY - HALF, 6, 9, C_WHITE, 255);
    } else if (g == 0) { glowDot(GX[2], GY, 9, 30, C_SEC, 255); glowDot(GX[2], GY, 6, 9, C_WHITE, 255); }
    for (int n = 1; n <= 6; n++) {
      int c = (n + 1) / 2; bool u = n % 2 == 1; char b[2] = {(char)('0' + n), 0};
      drawText(F_MONO, b, GX[c], u ? GY - HALF - 20 : GY + HALF + 44, n == g ? C_WHITE : C_MUTED);
    }
    drawText(F_MONO, "R", GX[0], GY - HALF - 20, g == 8 ? C_WHITE : C_MUTED);
    if (g == 0) drawText(F_LABEL, "NEUTRAL", CX, GY + HALF + 96, C_SEC, 6);
    else clearRect(CX - 80, GY + HALF + 74, CX + 80, GY + HALF + 100);
    lastG = g;
  }
  int rpm = l == L_OK ? ((int)shownRpm / 50) * 50 : -1;
  if (rpm != lastRpm) {
    clearRect(CX - 90, 58, CX + 90, 92);
    char b[16]; if (rpm >= 0) snprintf(b, sizeof b, "%d RPM", rpm); else strcpy(b, linkText(l));
    drawText(F_MONO, b, CX, 86, C_PRI, 0);                     // 3.0.4.0: no shift light
    lastRpm = rpm;
  }
}
static const int FACES = 7;
static const char *FACE_NAME[FACES] = {"TACH", "G-FORCE", "GPS", "0-60", "VITALS", "GATE", "NAV"};

// ---- start-up / shutdown animations -----------------------------------------------------------------------------------
// Time-based (ms since start) and INCREMENTAL: each frame draws only what is new, so they run at the screen's full rate.
enum { ANIM_NONE = 0, ANIM_BOOT_SWEEP = 1, ANIM_BOOT_ORBIT = 2, ANIM_BOOT_CHECK = 3, ANIM_BOOT_WARP = 4, ANIM_SHUTDOWN = 9, ANIM_OFF_PARK = 10, ANIM_OFF_REV = 11, ANIM_OFF_WARP = 12 };   // 9 = implode
static uint8_t animId = ANIM_NONE;
static uint32_t animT0 = 0;
static bool animFirst = false, screenOff = false;
static const int BOOT_STYLES = 3;
static float aRing; static int aLit, aStep, aAlpha; static bool aRed;       // what the running animation has drawn so far

static void startAnim(uint8_t id);
static const uint8_t BOOT_ALTERNATE = 4;                       // cfg.boot: 1-3 one style, 4 take turns, 5 warp only
static const uint8_t BOOT_WARP_ONLY = 5;
static uint8_t lastBoot = 2;
static uint8_t bootPending = 0;
static bool offPreview = false;                               // a shutdown played as a preview: wake again afterwards                               // take-turns style to record as played when its animation ends
// Start-up animation for this power-on. In "take turns" mode the style used last is remembered across power cycles.
static void startBoot() {
  uint8_t id = cfg.boot;
  if (id == BOOT_ALTERNATE) {
    uint8_t last = prefs.getUChar("bootlast", ANIM_BOOT_WARP);    // orbit -> system check -> warp -> orbit ...
    id = last == ANIM_BOOT_ORBIT ? ANIM_BOOT_CHECK : last == ANIM_BOOT_CHECK ? ANIM_BOOT_WARP : ANIM_BOOT_ORBIT;
    bootPending = id;                                            // only counts as "used" once it has played to the end
                                                                 // (cranking dips the power and restarts the knob mid start-up)
  }
  if (id == BOOT_WARP_ONLY) id = ANIM_BOOT_WARP;
  lastBoot = id;
  startAnim(id);
}
// Shutdown that mirrors the start-up this drive began with: orbit -> implode, system check -> system park, rev sweep -> last rev.
static void startShutdown() { startAnim(lastBoot == ANIM_BOOT_CHECK ? ANIM_OFF_PARK : lastBoot == ANIM_BOOT_SWEEP ? ANIM_OFF_REV : lastBoot == ANIM_BOOT_WARP ? ANIM_OFF_WARP : ANIM_SHUTDOWN); }
static void startAnim(uint8_t id) { animId = id; animT0 = millis(); animFirst = true; screenOff = false; aRing = 0; aLit = -1; aStep = -1; aAlpha = -1; aRed = false; }

// Grow / shrink the rim to `target` (0..1), drawing or erasing only the difference.
static void rimTo(float target, bool red) {
  target = clamp01(target);
  if (red != aRed) { rimArc(0, max(aRing, target), 1.0f, red); aRed = red; aRing = max(aRing, target); return; }
  if (target > aRing) rimArc(aRing, target, 1.0f, red);
  else if (target < aRing) ringArc(233, 220, 270, target, aRing, [](float) { return (uint16_t)0; });
  aRing = target;
}
static void barsTo(int lit, bool red) { if (lit != aLit || red != aRed) barsBlock(lit, red); aLit = lit; }
// Badge with fade: redrawn only when its (quantised) opacity changes.
static void badgeTo(int yBase, float alpha, RGB glow) {
  int q = (int)(clamp01(alpha) * 24 + 0.5f);
  if (q == aAlpha) return;
  aAlpha = q;
  clearRect(CX - 150, yBase - 170, CX + 150, yBase + 36);
  badge(yBase, q / 24.0f, glow);
}

// 1. REV SWEEP: the bar tach revs to the redline and back while the rim lights up, then the badge.
static bool bootSweep(uint32_t ms) {
  if (ms > 2900) return false;
  bool peak = ms >= 900 && ms < 1250;
  float up = ease(ms / 900.0f), down = ease((ms - 1250.0f) / 650.0f);
  int lit = ms < 900 ? (int)(BARS * up + 0.5f) : peak ? BARS : (int)(BARS * (1 - down) + 0.5f);
  bool wasRed = aRed;
  rimTo(ms < 900 ? up : 1, peak);
  if (lit != aLit || wasRed != peak) { barsBlock(lit, peak); aLit = lit; }
  if (ms >= 1250) {
    float a = clamp01((ms - 1250) / 650.0f);
    float pulse = ms > 1900 ? 0.8f + 0.2f * sinf((ms - 1900) / 110.0f) : 1;
    badgeTo(372, a * pulse, C_PRI);
  }
  return true;
}

// 2. NEON ORBIT: a comet runs the rim leaving the ring behind, the ring fires streaks inward, shock rings, the badge.
static bool bootOrbit(uint32_t real) {
  // longer start-up (~6 s). The whole show plays 1.6x slower, then the badge keeps pulsing.
  if (real > 6000) return false;
  uint32_t ms = real < 3840 ? real * 10 / 16 : 2400 + (real - 3840);
  if (ms < 1100) {
    float p = ease(ms / 1100.0f);
    float tail0 = max(0.0f, p - 0.17f);
    rimArc(max(0.0f, aRing - 0.18f), tail0, 0.35f, false, 233, 218);                 // what the tail has left behind: dim
    ringArc(233, 218, 270, tail0, p, [&](float f) { return dim(sweepColor(f), 0.35f + 0.65f * clamp01((f - tail0) / 0.17f)); });
    ringArc(233, 218, 270, max(0.0f, p - 0.012f), p, [](float) { return pack(C_WHITE); });   // head (same band as the tail, so nothing is left behind)
    aRing = p;
    return true;
  }
  if (aStep < 1) { aStep = 1; clearAll(); rimArc(0, 1, 1.0f, false); }
  float q = clamp01((ms - 1100) / 700.0f);
  clearDisc(CX, CY, 217);
  if (q < 1) for (int i = 0; i < 32; i++) {
    int k = (i * (TRIG_N / 32) + 40) % TRIG_N;
    float r1 = 214 - 150 * ease(q), r0 = r1 + 46 * (1 - q);
    uint16_t col = dim(mix(C_PRI, C_SEC, (i % 16) / 15.0f), 1 - q * 0.6f);
    int x0 = CX + (((int)r0 * COSQ[k]) >> 14), y0 = CY + (((int)r0 * SINQ[k]) >> 14), x1 = CX + (((int)r1 * COSQ[k]) >> 14), y1 = CY + (((int)r1 * SINQ[k]) >> 14);
    gfx->drawLine(x0, y0, x1, y1, col); gfx->drawLine(x0 + 1, y0, x1 + 1, y1, col);
  }
  if (ms > 1500) {
    float r = clamp01((ms - 1500) / 900.0f);
    for (int k = 0; k < 3; k++) {
      float rr = r - k * 0.18f;
      if (rr <= 0 || rr >= 1) continue;
      int rad = 30 + (int)(180 * rr);
      uint16_t col = dim(mix(C_PRI, C_SEC, rr), 1 - rr);
      gfx->drawCircle(CX, CY, rad, col); gfx->drawCircle(CX, CY, rad + 1, col);
    }
    float a = clamp01((ms - 1500) / 500.0f);
    float pulse = ms > 2000 ? 0.85f + 0.15f * sinf((ms - 2000) / 120.0f) : 1;
    badge(CY + 62, a * pulse, C_SEC);
  }
  return true;
}

// 3. SYSTEM CHECK: real self-test lines tick off while the rim fills, then READY.
static bool bootCheck(uint32_t ms) {
  // longer start-up (~6 s): eight real checks, one every 0.45 s, then READY holds.
  if (ms > 6000) return false;
  rimTo(ms / 3600.0f, false);
  if (ms < 3700) {
    int shown = min(8, (int)(ms / 450) + 1);
    for (int i = aStep + 1; i < shown; i++) {
      int y = 122 + i * 36;
      bool gpsOk = gpsFix || (hubGpsAt && ageMs(hubGpsAt) < 3000);
      char ver[12]; snprintf(ver, sizeof ver, "V%d.%d", FW_VER[0], FW_VER[1]);
      const char *name = i == 0 ? "DASHKNOB" : i == 1 ? "DISPLAY" : i == 2 ? "TOUCH" : i == 3 ? "MOTION" : i == 4 ? "GEARS" : i == 5 ? "GPS" : i == 6 ? "LINK" : "FIRMWARE";
      const char *gearsVal = SOLO_BUILD ? (cfg.trans == TRANS_AUTO ? "AUTO" : cfg.trans == TRANS_MANUAL && sRatioN ? "OK" : "SETUP") : mReady ? "OK" : "LEARN";
      const char *val = i == 0 ? "" : i == 3 ? (imuOk ? "OK" : "--") : i == 4 ? gearsVal : i == 5 ? (gpsOk ? "OK" : "WAIT")
                      : i == 6 ? (connCount > 0 ? "OK" : "WAIT") : i == 7 ? ver : "OK";
      if (i == 0) drawText(F_MONO, name, CX, y, C_PRI);
      else { drawTextLeft(F_MONO, name, 108, y, {200, 204, 210}); drawTextLeft(F_MONO, val, 300, y, val[0] == 'O' || val[0] == 'V' ? C_PRI : C_YELLOW); }
    }
    aStep = max(aStep, shown - 1);
  } else {
    if (aStep < 10) { aStep = 10; clearDisc(CX, CY, 217); aAlpha = -1; }
    int q = (int)(clamp01((ms - 3700) / 300.0f) * 12 + 0.5f);
    if (q != aAlpha) {
      aAlpha = q;
      clearRect(CX - 150, CY - 130, CX + 150, CY + 124);
      badge(CY + 40, q / 12.0f, C_PRI);
      drawText(F_MONO, "READY", CX, CY + 110, C_PRI, 4, (uint8_t)(255 * q / 12));
    }
  }
  return true;
}

// 4. GALAXY WARP: a two-armed galaxy spins up, its stars stretch into a wormhole and rush past,
//    a flash, then the badge. Each frame is drawn whole from the time alone, so the shutdown simply plays it backwards.
static uint32_t starHash(uint32_t i) { uint32_t h = i * 2654435761u; h ^= h >> 15; h *= 2246822519u; h ^= h >> 13; return h; }
static inline int polarK(float turns) { int k = (int)(turns * TRIG_N) % TRIG_N; return k < 0 ? k + TRIG_N : k; }
static void warpFrame(uint32_t ms) {
  float t = ms / 1000.0f;
  clearDisc(CX, CY, 229);
  float warp = ease((t - 2.0f) / 0.9f);                        // 0 = galaxy, 1 = wormhole
  float flash = clamp01((t - 4.3f) / 0.5f);
  float fade = 1 - flash;
  if (t < 4.8f) {
    if (warp > 0) for (int j = 0; j < 5; j++) {                // tunnel rings sliding outward
      float f = fmodf(t * (0.6f + 0.9f * warp) + j / 5.0f, 1.0f); f *= f;
      gfx->drawCircle(CX, CY, 10 + (int)(215 * f), dim(mix(C_SEC, C_PRI, f), warp * fade * (0.12f + 0.5f * f)));
    }
    float rot = 0.10f * t + 0.28f * t * t;                     // galaxy turns, faster and faster
    float grow = ease(t / 1.3f);
    for (uint32_t i = 0; i < 160; i++) {
      uint32_t h = starHash(i);
      float z = ((h >> 8) & 1023) / 1023.0f, jit = ((h >> 20) & 255) / 255.0f - 0.5f;
      float rg = (14 + 195 * powf(z, 0.75f)) * grow;
      float ang = (h & 1) * 0.5f + rg * 0.0042f + jit * 0.09f + rot + warp * (((h >> 4) & 255) / 255.0f);   // the warp spreads the arms all the way round
      float u = fmodf(z + max(0.0f, t - 2.0f) * (0.35f + 0.55f * z), 1.0f);
      float r = rg * (1 - warp) + (10 + 220 * u * u) * warp;
      if (r < 3 || r > 228) continue;
      RGB c = mix(mix(C_PRI, C_SEC, z), C_WHITE, 0.45f * warp);
      uint16_t col = dim(c, (0.65f + 0.35f * (1 - z * 0.6f)) * fade * (t < 0.4f ? t / 0.4f : 1));
      int k1 = polarK(ang), x1 = CX + (((int)r * COSQ[k1]) >> 14), y1 = CY + (((int)r * SINQ[k1]) >> 14);
      if (warp < 0.05f) { int sz = (h >> 28) == 0 ? 3 : 2; gfx->fillRect(x1, y1, sz, sz, col); continue; }
      float r0 = r * (1 - (0.04f + 0.40f * warp) * (0.5f + u));
      int k0 = polarK(ang - 0.035f * warp), x0 = CX + (((int)r0 * COSQ[k0]) >> 14), y0 = CY + (((int)r0 * SINQ[k0]) >> 14);
      gfx->drawLine(x0, y0, x1, y1, col);
    }
    int core = 4 + (int)(10 * grow + 16 * warp);
    glowDot(CX, CY, 3 + (int)(4 * warp), core, mix(C_SEC, C_WHITE, 0.3f + 0.5f * warp), (uint8_t)(255 * fade));
  }
  if (flash > 0 && t < 5.05f) {                                 // white-hot shockwave ring
    int rr = 10 + (int)(218 * ease(flash)); float a = 1 - clamp01((t - 4.55f) / 0.5f);
    for (int k = 0; k < 12; k++) gfx->drawCircle(CX, CY, rr - k, dim(mix(C_WHITE, C_SEC, k / 11.0f), a * (1 - k / 12.0f)));
  }
  if (t >= 4.75f) {
    float a = clamp01((t - 4.75f) / 0.6f);
    float pulse = t > 5.35f ? 0.85f + 0.15f * sinf((t - 5.35f) * 8.3f) : 1;
    rimArc(0, 1, a, false);
    badge(CY + 40, a * pulse, C_PRI);
  }
}
static bool bootWarp(uint32_t ms) { if (ms > 6000) return false; warpFrame(ms); return true; }
// Shutdown: the same film backwards at double speed (3 s): badge fades, flash, stars fall inward, the galaxy winds down.
static bool offWarp(uint32_t ms) { if (ms > 3000) return false; warpFrame(6000 - ms * 2); return true; }

// ---- shutdowns (three styles) ----
// 1. IMPLODE (mirror of NEON ORBIT): shock rings fall inward onto the badge, it bursts outward as streaks, then a comet
//    runs the rim BACKWARDS eating the ring and dies as a spark at 12 o'clock.
static bool offImplode(uint32_t ms) {
  if (ms > 2900) return false;
  if (aStep < 0) { aStep = 0; rimArc(0, 1, 1.0f, false); aRing = 1; }
  if (ms < 1150) {
    clearDisc(CX, CY, 217);
    if (ms < 800) {
      float q = ms / 800.0f;
      for (int k = 0; k < 3; k++) {
        float rr = q * 1.36f - k * 0.18f;
        if (rr <= 0 || rr >= 1) continue;
        int rad = 212 - (int)(170 * rr);
        uint16_t col = dim(mix(C_SEC, C_PRI, rr), 0.25f + 0.75f * rr);
        gfx->drawCircle(CX, CY, rad, col); gfx->drawCircle(CX, CY, rad + 1, col);
      }
      badge(CY + 62, 1.0f, C_SEC);
    } else {
      float q = (ms - 800) / 350.0f;                              // the burst
      for (int i = 0; i < 32; i++) {
        int k = (i * (TRIG_N / 32) + 40) % TRIG_N;
        float r0 = 50 + 164 * ease(q), r1 = max(40.0f, r0 - 70 * (1 - q * 0.5f));
        uint16_t col = dim(mix(C_PRI, C_SEC, (i % 16) / 15.0f), 1 - q * 0.5f);
        int x0 = CX + (((int)r0 * COSQ[k]) >> 14), y0 = CY + (((int)r0 * SINQ[k]) >> 14), x1 = CX + (((int)r1 * COSQ[k]) >> 14), y1 = CY + (((int)r1 * SINQ[k]) >> 14);
        gfx->drawLine(x0, y0, x1, y1, col); gfx->drawLine(x0 + 1, y0, x1 + 1, y1, col);
      }
      badge(CY + 62, 1 - q, C_SEC);
    }
    return true;
  }
  if (ms < 2350) {
    if (aStep < 1) { aStep = 1; clearDisc(CX, CY, 217); }
    float p = 1 - ease((ms - 1150) / 1200.0f);
    float tail1 = min(1.0f, p + 0.20f);                           // the tail trails BEHIND the head, over the part already eaten
    ringArc(233, 218, 270, tail1, min(1.0f, aRing + 0.21f), [](float) { return (uint16_t)0; });
    ringArc(233, 218, 270, p, tail1, [&](float f) { float k = 1 - clamp01((f - p) / 0.20f); return dim(sweepColor(f), k * k); });
    ringArc(233, 218, 270, p, min(1.0f, p + 0.012f), [](float) { return pack(C_WHITE); });
    aRing = p;
    return true;
  }
  float f = clamp01((ms - 2350) / 500.0f);                         // the tail burns out into a spark
  ringArc(234, 216, 270, 0, 0.25f, [](float) { return (uint16_t)0; });
  if (f < 0.6f) { float len = 0.20f * (1 - f / 0.6f); ringArc(233, 218, 270, 0, len, [&](float g) { float k = 1 - clamp01(g / len); return dim(sweepColor(g), k * k); }); }
  fillRectC(CX - 44, 0, CX + 44, 54, 0);
  if (f < 1) {
    int hw = (int)(40 * (1 - f));
    fillRectC(CX - hw, 9, CX + hw, 10, dim(C_PRI, 1 - f));
    glowDot(CX, 10, 3, (int)(22 * (1 - f)) + 4, C_WHITE, (uint8_t)(255 * (1 - f)));
  }
  return true;
}

// 2. SYSTEM PARK (mirror of SYSTEM CHECK): the systems sign off one by one while the rim drains, then the badge says goodbye.
static bool offPark(uint32_t ms) {
  if (ms > 3100) return false;
  if (aLit < 0) { aLit = 0; rimArc(0, 1, 1.0f, false); aRing = 1; }
  rimTo(1 - ms / 2500.0f, false);
  if (ms < 1750) {
    int shown = min(5, (int)(ms / 300) + 1);
    for (int i = aStep + 1; i < shown; i++) {
      int y = 150 + i * 46;
      const char *name = i == 0 ? "PARKING" : i == 1 ? "LINK" : i == 2 ? "MOTION" : i == 3 ? "TOUCH" : "DISPLAY";
      if (i == 0) drawText(F_MONO, name, CX, y, C_SEC);
      else { drawTextLeft(F_MONO, name, 108, y, {200, 204, 210}); drawTextLeft(F_MONO, "OFF", 300, y, C_SEC); }
    }
    aStep = max(aStep, shown - 1);
    return true;
  }
  if (aStep < 10) { aStep = 10; clearDisc(CX, CY, 217); aAlpha = -1; }
  float a = ms < 2550 ? clamp01((ms - 1750) / 250.0f) : 1 - clamp01((ms - 2550) / 500.0f);
  int q = (int)(a * 16 + 0.5f);
  if (q != aAlpha) {
    aAlpha = q;
    clearRect(CX - 150, CY - 130, CX + 150, CY + 124);
    badge(CY + 40, q / 16.0f, C_SEC);
    drawText(F_MONO, "SEE YOU", CX, CY + 110, C_PRI, 4, (uint8_t)(255 * q / 16));
  }
  return true;
}

// 3. LAST REV: one goodbye blip to the redline, the gears count down 6..1..N as the bars drain, then two heartbeats.
static bool offRev(uint32_t ms) {
  if (ms > 3200) return false;
  if (ms < 1800) {
    bool peak = ms >= 300 && ms < 560;
    float down = ease((ms - 560.0f) / 1150.0f);
    int lit = ms < 300 ? (int)(BARS * ease(ms / 300.0f) + 0.5f) : peak ? BARS : (int)(BARS * (1 - down) + 0.5f);
    bool wasRed = aRed;
    rimTo(ms < 300 ? ease(ms / 300.0f) : ms < 560 ? 1 : 1 - down, peak);
    if (lit != aLit || wasRed != peak) { barsBlock(lit, peak); aLit = lit; }
    int g = ms < 560 ? 6 : max(0, 6 - (int)((ms - 560) / 165));   // 6,5,4,3,2,1,N
    int key = g * 2 + (peak ? 1 : 0);
    if (key != aStep && gearShown()) {                           // STANDALONE automatic: no gear digits, bars + rim only
      aStep = key;
      clearRect(CX - 110, 204, CX + 110, 404);
      drawText(F_GEAR_GLOW, gearStr(g), CX, 362, peak ? C_SHIFT : g == 0 ? C_SEC : C_PRI, 0, 150);
      drawText(F_GEAR, gearStr(g), CX, 362, peak ? C_SHIFT : C_WHITE);
    }
    return true;
  }
  if (aStep < 100) { aStep = 100; clearAll(); }
  uint32_t t = ms - 1800;
  int beat = t < 620 ? 0 : 1;
  float bt = (t - beat * 620) / (beat ? 780.0f : 620.0f);         // 0..1 inside the beat
  float fall = ease((bt - 0.1f) / 0.9f);
  float a = bt < 0.1f ? (beat ? 0.35f + 0.65f * bt / 0.1f : bt / 0.1f) : beat ? 1 - fall : 1 - 0.65f * fall;   // thump, sag, thump, fade out
  float amp = 1.0f;
  clearDisc(CX, CY, 232);
  int rad = 96 + (int)(132 * ease(bt));
  uint16_t col = dim(mix(C_SEC, C_PRI, bt), amp * (1 - bt));
  for (int k = 0; k < 5; k++) gfx->drawCircle(CX, CY, rad + k, col);
  badge(CY + 62, a, C_SEC);
  return true;
}

static bool renderAnim() {
  uint32_t ms = millis() - animT0;
  if (animFirst) { animFirst = false; clearAll(); }
  bool more;
  switch (animId) {
    case ANIM_BOOT_SWEEP: more = bootSweep(ms); break;
    case ANIM_BOOT_ORBIT: more = bootOrbit(ms); break;
    case ANIM_BOOT_CHECK: more = bootCheck(ms); break;
    case ANIM_BOOT_WARP: more = bootWarp(ms); break;
    case ANIM_OFF_WARP: more = offWarp(ms); break;
    case ANIM_SHUTDOWN: more = offImplode(ms); break;
    case ANIM_OFF_PARK: more = offPark(ms); break;
    case ANIM_OFF_REV: more = offRev(ms); break;
    default: more = false;
  }
#ifdef SIM
  if (more && animId < ANIM_SHUTDOWN) {                           // bench demo: say which style is playing
    char b[12]; snprintf(b, sizeof b, "STYLE %d", animId);
    drawText(F_LABEL, b, CX, 448, C_MUTED, 4);
  } else if (more && millis() - animT0 < (animId == ANIM_SHUTDOWN ? 1100u : 1700u)) {
    char b[12]; snprintf(b, sizeof b, "OFF %d", animId - ANIM_SHUTDOWN + 1);
    drawText(F_LABEL, b, CX, 448, C_MUTED, 4);
  }
#endif
  if (!more) {
    if (animId >= ANIM_SHUTDOWN && offPreview) { offPreview = false; screenOff = false; }
    else if (animId >= ANIM_SHUTDOWN) { screenOff = true; clearAll(); }
    else if (bootPending && animId == bootPending && !dmN) { prefs.putUChar("bootlast", bootPending); bootPending = 0; }
    animId = ANIM_NONE; needFull = true;
  }
  return more;
}

static void renderNav(bool popup);
static void render(Link l, int g) {
  if (screenOff) { if (needFull) { clearAll(); needFull = false; } return; }
  if (heatLevel >= 2) { renderHot(l, g); return; }
  switch (cfg.layout) {
    case 1: renderG(l, g); break;
    case 2: renderGps(l); break;
    case 3: renderSprint(l); break;
    case 4: renderVitals(l); break;
    case 5: renderGate(l, g); break;
    case 6: renderNav(false); break;
    default: renderBars(l, g);
  }
}

// ---------------- touch ----------------
enum TouchEvt { T_NONE, T_TAP, T_DOUBLE, T_TRIPLE, T_LONG, T_SWIPE_L, T_SWIPE_R, T_SWIPE_D, T_SWIPE_U };

// ACCIDENT GUARD. A gesture only counts when it looks like
// one deliberate fingertip: a single contact, 40..350 ms long, that does not slide. Anything else (two contacts = palm,
// a long rest, a slide) cancels the gesture and blanks touch for 1.2 s. `locked` (a shift is going on) ignores touch entirely.
// TAP TIMING (3.0.4.0: every face tap waited 400 ms in case a 3rd tap followed). Taps are only COUNTED where a
// multi-tap means something (`multi`: the parked menu card, gear calibration): there a gesture is decided 400 ms after the last
// tap and 2 / 3 taps come out as T_DOUBLE / T_TRIPLE (4 or more = nothing). Everywhere else a tap fires 150 ms after the finger
// lifts (~250 ms after it touched for a normal 100 ms tap); the 150 ms only merges a contact that flickers off and on again.
static const uint32_t TAP_GAP_MULTI = 400, TAP_GAP_SINGLE = 150;
static uint32_t touchRejects = 0;
static bool touchDown = false;                                  // a finger is on the glass right now (last poll)
static int tapX = CX, tapY = CY;                                // where the last tap landed, in PICTURE coordinates (after cfg.rot)
static void panelToPicture(int nx, int ny, int &x, int &y) {    // the inverse of presentRect's turn
  if (cfg.fine) { float cs, sn; angleCS(cs, sn); float u = nx - RC, v = ny - RC;
    x = constrain((int)lroundf(RC + u * cs + v * sn), 0, W - 1); y = constrain((int)lroundf(RC - u * sn + v * cs), 0, H - 1); return; }
  switch (cfg.rot) {
    case 1: x = ny; y = H - 1 - nx; break;
    case 2: x = W - 1 - nx; y = H - 1 - ny; break;
    case 3: x = W - 1 - ny; y = nx; break;
    default: x = nx; y = ny; break;
  }
}
static TouchEvt pollTouch(bool locked, bool multi = false) {
  static bool down = false, longFired = false, spoiled = false, sliding = false;
  static uint32_t downAt = 0, lastTapAt = 0, blockUntil = 0;
  static int taps = 0, x0 = 0, y0 = 0, lx = 0, ly = 0;
  int16_t x[2], y[2];
  int n; { I2cGuard g_; n = touch.getPoint(x, y, 2); }
  bool now = n > 0; touchDown = now;
  uint32_t t = millis();
  if (locked) { down = now; spoiled = true; taps = 0; blockUntil = t + 1200; return T_NONE; }
  if ((int32_t)(t - blockUntil) < 0) { down = now; spoiled = true; taps = 0; if (now) blockUntil = t + 1200; return T_NONE; }   // stays blanked while the hand is still there
  TouchEvt ev = T_NONE;
  if (now && !down) { down = true; downAt = t; longFired = false; spoiled = false; sliding = false; x0 = lx = x[0]; y0 = ly = y[0]; }
  if (now && down && !spoiled) {
    int dx = x[0] - x0, dy = y[0] - y0; lx = x[0]; ly = y[0];
    if (n >= 2) { spoiled = true; sliding = false; taps = 0; blockUntil = t + 1200; touchRejects++; }   // palm
    else if (dx * dx + dy * dy > 45 * 45) sliding = true;                                             // swipe or a hand sliding: judged on release
  }
  if (now && down && !spoiled && !sliding && !longFired && t - downAt > 3000) { longFired = true; taps = 0; return T_LONG; }
  if (!now && down) {
    down = false;
    uint32_t held = t - downAt;
    if (sliding && !spoiled) {                                 // a quick, straight, single-finger swipe = music control
      sliding = false; taps = 0;
      int ndx = lx - x0, ndy = ly - y0, dx, dy;
      // 3.0.3.0 (review 11-28): touch reports PANEL coordinates, the picture is turned by cfg.rot (presentRect), so a swipe
      // is turned the same way before it is judged: "right" is always right as the driver sees the screen.
      if (cfg.fine) { float cs, sn; angleCS(cs, sn); dx = (int)lroundf(ndx * cs + ndy * sn); dy = (int)lroundf(-ndx * sn + ndy * cs); } else
      switch (cfg.rot) {
        case 1: dx = ndy; dy = -ndx; break;                    // logical (x, y) = (ny, H-1-nx)
        case 2: dx = -ndx; dy = -ndy; break;                   // (W-1-nx, H-1-ny)
        case 3: dx = -ndy; dy = ndx; break;                    // (W-1-ny, nx)
        default: dx = ndx; dy = ndy; break;
      }
      if (held <= 450 && abs(dx) >= 110 && abs(dy) * 2 < abs(dx)) return dx > 0 ? T_SWIPE_R : T_SWIPE_L;
      if (held <= 450 && dy >= 110 && abs(dx) * 2 < dy) return T_SWIPE_D;
      if (held <= 450 && -dy >= 110 && abs(dx) * 2 < -dy) return T_SWIPE_U;   // 3.0.4.0: menu card = next colour scheme
      blockUntil = t + 1200; touchRejects++; return T_NONE;   // slow or wandering slide = a hand, not a gesture
    }
    if (!spoiled && !longFired) {
      if (held >= 40 && held <= 350) { taps++; lastTapAt = t; panelToPicture(x0, y0, tapX, tapY); }
      else if (held > 350 && held < 3000) { taps = 0; touchRejects++; }       // a rest, not a tap
    }
  }
  if (taps && !down && t - lastTapAt > (multi ? TAP_GAP_MULTI : TAP_GAP_SINGLE)) {
    ev = !multi || taps == 1 ? T_TAP : taps == 2 ? T_DOUBLE : taps == 3 ? T_TRIPLE : T_NONE;
    taps = 0;
  }
  return ev;
}

static void saveCfg() {
  prefs.putUChar("rot", cfg.rot);
  prefs.putChar("rotf", cfg.fine);
  prefs.putUChar("layout", cfg.layout);
  prefs.putUChar("boot2", cfg.boot);
}
// Faces this build has: the standalone build has no lever-motion gear, so no shift-pattern (gate) face.
static bool faceOk(int f) { return f >= 0 && f < FACES && !(SOLO_BUILD && f == 5); }
static int nextFace(int f) { do f = (f + 1) % FACES; while (!faceOk(f)); return f; }

static void saveTheme() { uint8_t b[6] = {C_PRI.r, C_PRI.g, C_PRI.b, C_SEC.r, C_SEC.g, C_SEC.b}; prefs.putBytes("theme", b, 6); }
static int presetOf() {                                        // which preset is showing, -1 = custom
  for (int i = 0; i < PRESET_N; i++) { RGB p = PALETTE[PRESETS[i].pri].c, q = PALETTE[PRESETS[i].sec].c; if (!memcmp(&p, &C_PRI, 3) && !memcmp(&q, &C_SEC, 3)) return i; }
  return -1;
}
static int paletteOf(RGB c) { for (int i = 0; i < PALETTE_N; i++) if (!memcmp(&PALETTE[i].c, &c, 3)) return i; return -1; }
// CUSTOM scheme (3.0.4.0: the old triple-tap went preset -1 -> 0 and the driver's own Car Home colours were gone for
// good). Any scheme that is not one of the presets is remembered as "custom" (NVS), and the preset cycle has one more stop,
// CUSTOM, after the last preset, so cycling through always comes back to it.
static RGB custPri = {0, 0, 0}, custSec = {0, 0, 0}; static bool haveCustom = false;
static void rememberCustom() {
  if (presetOf() >= 0) return;
  custPri = C_PRI; custSec = C_SEC; haveCustom = true;
  uint8_t b[6] = {C_PRI.r, C_PRI.g, C_PRI.b, C_SEC.r, C_SEC.g, C_SEC.b}; prefs.putBytes("custom", b, 6);
}
static void applyTheme(RGB pri, RGB sec) { setTheme(pri, sec); saveTheme(); rememberCustom(); }   // Car Home / test page / bench
static const char *schemeName() { int p = presetOf(); return p >= 0 ? PRESETS[p].name : "CUSTOM"; }
static void nextPreset(int dir = 1, bool say = true) {         // dir +1 / -1; stops = presets 0..7, then CUSTOM if there is one
  int n = PRESET_N + (haveCustom ? 1 : 0), cur = presetOf();
  int i = ((cur >= 0 ? cur : haveCustom ? PRESET_N : -1) + dir + n) % n;
  if (cur < 0 && !haveCustom) i = dir > 0 ? 0 : PRESET_N - 1;
  if (i == PRESET_N) setTheme(custPri, custSec); else setTheme(PALETTE[PRESETS[i].pri].c, PALETTE[PRESETS[i].sec].c);
  saveTheme();
  themeEvPending = true;                                       // Car Home follows (and the cabin lights with it)
  if (say) { snprintf(toast, sizeof toast, "%s", schemeName()); toastUntil = millis() + 2500; }
}
static void stepColor(bool primary) {                          // bench: walk one of the two colours through the palette
  int i = (paletteOf(primary ? C_PRI : C_SEC) + 1) % PALETTE_N;
  if (primary) applyTheme(PALETTE[i].c, C_SEC); else applyTheme(C_PRI, PALETTE[i].c);
  snprintf(toast, sizeof toast, "%s %s", primary ? "PRI" : "SEC", PALETTE[i].name); toastUntil = millis() + 2500;
}

static void loadCfg() {
  uint8_t tb[6];
  if (prefs.getBytes("custom", tb, 6) == 6) { custPri = {tb[0], tb[1], tb[2]}; custSec = {tb[3], tb[4], tb[5]}; haveCustom = true; }
  if (prefs.getBytes("theme", tb, 6) == 6) setTheme({tb[0], tb[1], tb[2]}, {tb[3], tb[4], tb[5]});
  else if (style.flags & ST_COLORS) setTheme(style.pri, style.sec);   // the order's factory colours until the driver changes them
  if (presetOf() < 0) { custPri = C_PRI; custSec = C_SEC; haveCustom = true; }   // showing custom colours: they are the CUSTOM stop
  cfg.rot = prefs.getUChar("rot", 0) & 3;
  cfg.fine = prefs.getChar("rotf", 0); if (cfg.fine < -45 || cfg.fine > 44) cfg.fine = 0;
  cfg.layout = prefs.getUChar("layout", (style.flags & ST_FACE) ? style.face : 0); if (!faceOk(cfg.layout)) cfg.layout = 0;
  spBest = prefs.getUInt("best60", 0);
  cfg.boot = prefs.getUChar("boot2", (style.flags & ST_BOOT) ? style.boot : BOOT_ALTERNATE);
  if (cfg.boot < 1 || cfg.boot > BOOT_WARP_ONLY) cfg.boot = BOOT_ALTERNATE;
  // (3.0.4.0: the shift light is gone; a saved "shift" rpm and a custom order's ST_SHIFT value are simply not used)
  cfg.trans = SOLO_BUILD ? prefs.getUChar("trans", TRANS_UNSET) : TRANS_MANUAL;
  if (cfg.trans > TRANS_AUTO) cfg.trans = TRANS_UNSET;
  if (SOLO_BUILD) soloRatiosLoad();
}

// ---------------- main ----------------
// Bench check without eyes on the screen: 'S' sends the frame as raw RGB565 (tools/screenshot.py turns it into a PNG).
// Optional game slot: a separate app image in the second firmware slot (NOT part of this release). It must set the boot
// slot back to this firmware as its first action, so a crash, reset or key-off always comes back here. The menu entry
// is compiled in only with -DGAME_SLOT; without it the knob never offers or starts a game.
// ENGINE OFF with the car link up (3.0.2.0: "stopped in neutral" was also true at a red light), or on the
// bench with a computer attached over USB (the car's charger has no data). Gear does not matter with the engine off: a
// manual is often parked in gear.
static bool gameAllowed(bool live, int tg) {
  (void)tg;
#ifndef GAME_SLOT
  (void)live; return false;
#endif
  return (!SIM_BUILD && live && hubKph == 0 && hubRpm == 0) || (!live && (bool)Serial); }
static void launchGame() {
  const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_2, nullptr);
  const esp_partition_t *w = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, (esp_partition_subtype_t)0x40, "wad");
  char sig[4] = {0};
  // The game slot must hold a complete app: game_ok = 0 while a game update is being written (set back to 1 only after
  // esp_ota_end checked it). No key at all = put there over USB before 3.0.2.0: allowed if it at least looks like an app
  // (header + app description); esp_ota_set_boot_partition below then checks the whole image before it is used.
  esp_app_desc_t d;
  bool slotOk = p && prefs.getUChar("game_ok", 1) == 1 && esp_ota_get_partition_description(p, &d) == ESP_OK;
  if (!slotOk || !w || esp_partition_read(w, 0, sig, 4) != ESP_OK || memcmp(sig, "IWAD", 4) || esp_ota_set_boot_partition(p) != ESP_OK) {
    snprintf(toast, sizeof toast, "NO GAME"); toastUntil = millis() + 2000; return;
  }
  prefs.putUChar("gamerun", 1);                                // the next start is the game coming back: not a knob crash
  panel->setBrightness(0);
  esp_restart();
}



// ---- directions face + near-turn pop-up (v2.2) ------------------------------------------------------------------------
// Pop-up dismissal (3.0.3.0): it used to remember the ARROW id, so the next turn with the same arrow shape
// (two rights in a row) stayed hidden. Now a tap remembers the manoeuvre: the street it names and the distance left. A new
// street, or the distance jumping UP (the turn was made and the next one counts down from further away), shows it again,
// whatever the arrow. The route ending clears it too.
static bool navDismissed = false; static char navDismissStreet[33] = ""; static uint16_t navDismissMin = 0xFFFF;
static bool navFresh() { return navActive && navAt && (int32_t)(millis() - navAt) < 15000; }
static void navDismiss() {
  portENTER_CRITICAL(&navMux); strcpy(navDismissStreet, navStreet); navDismissMin = navMeters; portEXIT_CRITICAL(&navMux);
  navDismissed = true;
}
static void navDismissCheck() {                                  // every frame
  if (!navDismissed) return;
  if (!navFresh()) { navDismissed = false; return; }
  char st[33]; uint16_t m;
  portENTER_CRITICAL(&navMux); strcpy(st, navStreet); m = navMeters; portEXIT_CRITICAL(&navMux);
  if (strcmp(st, navDismissStreet) || (m != 0xFFFF && navDismissMin != 0xFFFF && m > navDismissMin + max(40, navDismissMin / 4))) navDismissed = false;
  else if (m < navDismissMin) navDismissMin = m;                  // counting down to the same turn: follow it
}
static bool navPopupWanted() { return navFresh() && navMeters != 0xFFFF && navMeters <= 300 && !navDismissed; }

// Toast (3.0.3.0): the big label font (24 px capitals) when it fits, two lines next, then the small font; fitted inside the
// circle by fitPlan. It wipes a full-width band (the face's own bits used to peek out round the pill: "TO 2 4450" cut in
// half) and is only redrawn when its text changed or the face drew into that band this frame (it was repainted every frame).
// The band starts below the tach's gear digit (baseline 362), so a toast never covers the gear. One line: a pill round it;
// two lines reach too near the edge for a pill, so a thin divider marks the top instead.
static char toastLast[24] = "#"; static int toastTop = -1, toastBot = -1;
static void toastForget() { toastLast[0] = '#'; toastLast[1] = 0; toastTop = toastBot = -1; }   // a frame without the toast
static void drawToast(const char *s) {
  FitPlan p = fitPlan(F_LABEL_L, F_LABEL, s, 402, 394, 30, 3, 2, 204);
  int top = p.y[0] - capH(*p.f) - 8, bot = p.y[p.lines - 1] + 9;
  bool changed = strcmp(s, toastLast) != 0;
  bool under = dX1 >= dX0 && dY1 >= min(top, toastTop) && dY0 <= max(bot, toastBot);
  if (!under && !changed && top == toastTop) return;
  int c0 = toastTop >= 0 && changed ? min(top, toastTop) : top, c1 = toastTop >= 0 && changed ? max(bot, toastBot) : bot;
  clearRect(0, c0, W - 1, c1);
  snprintf(toastLast, sizeof toastLast, "%s", s); toastTop = top; toastBot = bot;
  int dyb = max(abs(bot - CY), abs(top - CY)), room = (int)sqrtf((float)(222 * 222 - dyb * dyb)), hw = p.w / 2 + 18;
  if (p.lines == 1 && hw <= room) {
    gfx->fillRoundRect(CX - hw, top, 2 * hw, bot - top, 16, pack(8, 10, 14));
    gfx->drawRoundRect(CX - hw, top, 2 * hw, bot - top, 16, dim(C_PRI, 0.45f));
    markDirty(CX - hw, top, CX + hw, bot);
  } else {
    int dw = min(p.w / 2, (int)sqrtf((float)(206 * 206 - (top - CY) * (top - CY))));
    for (int x = -dw; x <= dw; x++) { float k = 1 - fabsf((float)x) / (dw + 1); uint16_t c = dim(mix(C_PRI, C_SEC, (x + dw) / (2.0f * dw + 1)), 0.7f * k); FB[(top + 1) * W + CX + x] = c; FB[(top + 2) * W + CX + x] = c; }
    markDirty(CX - dw, top, CX + dw, top + 3);
  }
  fitDraw(p, C_WHITE);
}

// NO ROUTE (3.0.3.0: "bare"): a dim gradient rim and a dotted route climbing to a glowing pin, like the gate face's dot.
static void navNoRoute() {
  rimArc(0, 1, 0.4f, false);
  for (int i = 0; i < 7; i++) {                                    // dotted path: bottom-left, bending up to the pin
    float t = i / 6.0f; int x = CX - 54 + (int)(54 * sinf(t * 1.5708f)), y = 214 - (int)(96 * t);
    glowDot(x, y, 4, 9, mix(C_SEC, C_PRI, t), (uint8_t)(110 + 110 * t));
  }
  glowDot(CX, 104, 10, 30, C_PRI, 255); glowDot(CX, 104, 5, 8, C_WHITE, 255);
  drawText(F_LABEL_L, "NO ROUTE", CX, 280, C_WHITE, 4);
  fitText(F_LABEL, F_LABEL, "START MAPS ON THE HEAD UNIT", 322, 316, 28, C_MUTED, 3, 2);
}
static void renderNav(bool popup) {
  static uint8_t lastId = 0xFE; static char lastDist[13] = "#", lastStreet[33] = "#"; static bool lastOn = false, lastPopup = false;
  bool on = navFresh();
  char dist[13], street[33]; uint8_t id; static uint8_t arrow[512];
  portENTER_CRITICAL(&navMux); strcpy(dist, navDist); strcpy(street, navStreet); id = navArrowId; if (id) memcpy(arrow, navArrow, 512); portEXIT_CRITICAL(&navMux);
  if (!needFull && on == lastOn && popup == lastPopup && id == lastId && !strcmp(dist, lastDist) && !strcmp(street, lastStreet)) return;
  needFull = false; lastOn = on; lastPopup = popup; lastId = id; strcpy(lastDist, dist); strcpy(lastStreet, street);
  clearAll();
  if (popup) for (int k = 0; k < 4; k++) gfx->drawCircle(CX, CY, 228 - k, pack(C_PRI));
  if (!on) { navNoRoute(); return; }
  for (char *q = street; *q; q++) *q = toupper((unsigned char)*q);  // Car Home sends capitals; be sure
  for (char *q = dist; *q; q++) *q = toupper((unsigned char)*q);
  // 3.0.3.0 layout: arrow 56..184, distance 296, unit (big label font) 338, street: one line at 380 or two at 372 / 402
  if (id) {                                                    // Maps' own arrow, 64 x 64 drawn at 2x
    const int S = 2, x0 = CX - 64, y0 = 56; uint16_t c = pack(C_PRI);
    for (int y = 0; y < 64; y++) for (int x = 0; x < 64; x++) if (arrow[y * 8 + (x >> 3)] & (0x80 >> (x & 7))) gfx->fillRect(x0 + x * S, y0 + y * S, S, S, c);
    markDirty(x0, y0, x0 + 64 * S, y0 + 64 * S);
  }
  char num[13] = ""; const char *unit = dist; size_t k = 0;   // "0.3 MI" -> big "0.3" + "MI" under it
  while (dist[k] && (isdigit((unsigned char)dist[k]) || dist[k] == '.') && k < 12) { num[k] = dist[k]; k++; }
  num[k] = 0; unit = dist + k; while (*unit == ' ') unit++;
  if (num[0]) { bigNum(num, CX, 296, C_SEC, C_WHITE); drawText(F_LABEL_L, unit, CX, 338, C_MUTED, 4); }
  else fitText(F_LABEL_L, F_LABEL, dist, 300, 300, 0, C_WHITE, 4, 1);
  fitText(F_LABEL_L, F_LABEL, street, 380, 372, 30, C_WHITE, 2, 2);
}

// ---- protocol v2 work done in loop(): events, commands, warnings, gear ratios, firmware update ----------------------
static uint8_t warnBits = 0, warnDismissed = 0; static bool warnShowing = false, navPopupShowing = false;
static void sendEv(const uint8_t *b, size_t n) { if (evCh && connCount > 0 && !dmN) {   // a filming demo tells Car Home nothing
  evCh->setValue(b, n); evCh->notify(); } }
static void sendStatus() {
  uint32_t gv = prefs.getUInt("gamever", 0);
  // [8-9] shift-light rpm: 0 since 3.0.4.0 = this knob has no shift light (control 5 is accepted and ignored)
  uint8_t b[15] = {1, FW_VER[0], FW_VER[1], FW_VER[2], FW_VER[3], (uint8_t)((mReady ? 1 : 0) | (calStep >= 0 ? 2 : 0)), (uint8_t)(calStep < 0 ? 0 : calStep),
                   cfg.layout, 0, 0, (uint8_t)gv, (uint8_t)(gv >> 8), (uint8_t)(gv >> 16), (uint8_t)(gv >> 24), cfg.boot};
  sendEv(b, sizeof b);
}
static void warnStep(Link l, uint32_t t) {                     // same thresholds as Car Home (protocol v2 doc)
  static uint32_t since[3] = {0, 0, 0};
  bool live = l == L_OK;
  bool on[3] = {hubCoolC > -100 && hubCoolC >= ((warnBits & 1) ? 105 : 108),
                live && hubRpm > 400 && hubVolt10 > 0 && hubVolt10 < ((warnBits & 2) ? 123 : 120),
                hubVolt10 > ((warnBits & 4) ? 149 : 152)};
  uint8_t nb = warnBits;
  for (int i = 0; i < 3; i++) {
    if (on[i] && !(warnBits & (1 << i))) { if (!since[i]) since[i] = t; if (t - since[i] >= 5000) nb |= 1 << i; }
    else if (!on[i]) { since[i] = 0; nb &= ~(1 << i); }
  }
  if (nb != warnBits) { warnBits = nb; warnDismissed &= warnBits; needFull = true; uint8_t b[2] = {5, warnBits}; sendEv(b, 2); }
}
static void renderWarn() {
  static uint8_t lastB = 0xFF; static int lastV = -999;
  int v = (warnBits & 1) ? hubCoolC : hubVolt10;
  if (!needFull && lastB == warnBits && lastV == v) return;
  needFull = false; lastB = warnBits; lastV = v; clearAll();
  for (int k = 0; k < 6; k++) gfx->drawCircle(CX, CY, 226 - k, pack(C_SHIFT));
  // 3.0.3.0: title in the big label font; coolant in deg F like the vitals face and Car Home ("Coolant 234 °F (112 °C)").
  // The thresholds stay in deg C (warnStep, same as Car Home); only the shown number changes.
  const char *what = (warnBits & 1) ? "ENGINE HOT" : (warnBits & 2) ? "LOW VOLTAGE" : "HIGH VOLTAGE";
  fitText(F_LABEL_L, F_MONO, what, 156, 156, 0, C_SHIFT, 4, 1);
  char b[12];
  if (warnBits & 1) snprintf(b, sizeof b, "%d", (int)lroundf(hubCoolC * 1.8f + 32)); else snprintf(b, sizeof b, "%d.%d", hubVolt10 / 10, hubVolt10 % 10);
  bigNum(b, CX, 296, C_SHIFT, C_WHITE);
  fitText(F_LABEL_L, F_LABEL, (warnBits & 1) ? "COOLANT  °F" : "BATTERY  V", 336, 336, 0, C_MUTED, 4, 1);
  fitText(F_LABEL, F_LABEL, "TAP TO HIDE", 392, 392, 0, C_MUTED, 4, 1);
}
static void renderOta() {
  static int lastPct = -1; static uint8_t lastSt = 0xFF;
  bool wifi = otaState == OTA_WIFI;                             // size unknown while it arrives: show kilobytes, redrawn every 64 KB
  int pct = wifi ? (int)(otaGot >> 16) : otaSize ? (int)((uint64_t)otaGot * 100 / otaSize) : 0;
  if (!needFull && lastSt == otaState && lastPct == pct) return;
  needFull = false; lastSt = otaState; lastPct = pct; clearAll();
  drawText(F_MONO, wifi ? "WIFI UPDATE" : otaTarget == 1 ? "GAME UPDATE" : "KNOB UPDATE", CX, 150, C_PRI, 2);
  if (wifi) { char b[8]; snprintf(b, sizeof b, "%d", (int)((pct * 65536u) / 1024)); bigNum(b, CX, 290, C_PRI, C_WHITE); drawText(F_LABEL, "KB IN - KEEP THE KEY ON", CX, 340, C_MUTED, 3); }
  else if (otaState == OTA_ASK) { drawText(F_MONO, "TAP TO UPDATE", CX, 250, C_WHITE, 1); drawText(F_LABEL, "FROM CAR HOME", CX, 290, C_MUTED, 4); }
  else if (otaState == OTA_PREP) drawText(F_MONO, "PREPARING", CX, 250, C_WHITE, 1);
  else { char b[8]; snprintf(b, sizeof b, "%d", pct); bigNum(b, CX, 290, C_PRI, C_WHITE); drawText(F_LABEL, "PERCENT - KEEP THE KEY ON", CX, 340, C_MUTED, 3); }
}
// ---- BOOT GUARD: crash counting, automatic undo of a bad update, SAFE MODE -------------------------------------------------
// SAFE MODE (3.0.1.1, after 3.0.1.0 restarted in a loop on the driver's bench): every start counts in NVS; a start that
// survives 20 s clears the count. After 3 crash/brown-out restarts in a row the knob skips the climate radio link and Wi-Fi.
// 3.0.2.0: bootGuard() is now the FIRST thing setup() does after opening NVS, before the screen, touch and
// motion sensor are set up, so a crash in any of those still gets counted. It draws nothing (the screen is not up yet): it
// only leaves flags, and bootGuardStep() shows the toast once the start-up animation is over.
// TRIAL + UNDO: before every update makes a new knob image the boot slot (Bluetooth otaStep, serial 'U', Wi-Fi page),
// otaMarkTrial() stores "trial" = the new slot and "prev" = the slot that was running. If the new image then CRASHES
// (crash or watchdog restart) twice before it has run 20 s, the knob makes "prev" the boot slot again and restarts into
// the old firmware ("UPDATE UNDONE"). Brown-outs do not count toward the undo: cranking the engine dips the power and can
// restart the knob twice in a row with nothing wrong. After 20 s of running the new image is trusted ("trial" cleared).
// Starts that come back from GAME do not count either: the game crashing is not this firmware crashing.
static bool safeMode = false, safeToast = false, undoneToast = false; static uint8_t bootFails = 0; static esp_reset_reason_t bootWhy = ESP_RST_UNKNOWN;
static const char *resetName(esp_reset_reason_t r) {
  switch (r) { case ESP_RST_POWERON: return "POWER ON"; case ESP_RST_SW: return "RESTART"; case ESP_RST_PANIC: return "CRASH"; case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG";
               case ESP_RST_BROWNOUT: return "BROWNOUT"; case ESP_RST_USB: return "USB"; case ESP_RST_DEEPSLEEP: return "SLEEP"; default: return "OTHER"; }
}
static void otaMarkTrial(const esp_partition_t *next) {          // call right before esp_ota_set_boot_partition(next)
  prefs.putUChar("trial", next->subtype);
  prefs.putUChar("prev", esp_ota_get_running_partition()->subtype);
  prefs.putUChar("trialbad", 0); prefs.putUChar("bootfail", 0);   // the new image starts with a clean count
}
static void otaClearTrial() { prefs.remove("trial"); prefs.remove("trialbad"); }
static void bootGuard() {
  bootWhy = esp_reset_reason();
  bool crash = bootWhy == ESP_RST_PANIC || bootWhy == ESP_RST_INT_WDT || bootWhy == ESP_RST_TASK_WDT || bootWhy == ESP_RST_WDT;
  bool bad = crash || bootWhy == ESP_RST_BROWNOUT;
  if (prefs.getUChar("gamerun", 0)) { prefs.remove("gamerun"); crash = bad = false; }   // back from the game
  bootFails = bad ? min(255, prefs.getUChar("bootfail", 0) + 1) : 0;
  prefs.putUChar("bootfail", bootFails);
  const esp_partition_t *run = esp_ota_get_running_partition();
  uint8_t trial = prefs.getUChar("trial", 0xFF);
  if (trial != 0xFF && trial != run->subtype) otaClearTrial();    // the new slot never ran (the bootloader refused it)
  else if (trial != 0xFF) {
    uint8_t tb = prefs.getUChar("trialbad", 0);
    if (crash) { tb = min(255, tb + 1); prefs.putUChar("trialbad", tb); }
    uint8_t prevSub = prefs.getUChar("prev", 0xFF);
    Serial.printf("trial image in %s, crash starts %d\n", run->label, tb);
    if (tb >= 2 && (prevSub == ESP_PARTITION_SUBTYPE_APP_OTA_0 || prevSub == ESP_PARTITION_SUBTYPE_APP_OTA_1) && prevSub != run->subtype) {
      const esp_partition_t *prev = esp_partition_find_first(ESP_PARTITION_TYPE_APP, (esp_partition_subtype_t)prevSub, nullptr);
      esp_app_desc_t d;
      otaClearTrial();                                            // whatever happens next, never try this twice
      if (prev && esp_ota_get_partition_description(prev, &d) == ESP_OK && esp_ota_set_boot_partition(prev) == ESP_OK) {
        prefs.putUChar("bootfail", 0); prefs.putUChar("undone", 1);
        Serial.printf("new firmware crashed twice: back to %s (%s)\n", prev->label, d.version);
        Serial.flush(); delay(50); esp_restart();
      }
      Serial.println("undo failed: old slot not usable, carrying on");
    }
  }
  if (prefs.getUChar("undone", 0)) { prefs.remove("undone"); undoneToast = true; }
  safeMode = bootFails >= 3;
  safeToast = safeMode;
  Serial.printf("start reason %s, crash starts in a row %d%s\n", resetName(bootWhy), bootFails, safeMode ? " -> SAFE MODE (no climate link)" : "");
}
static void bootGuardStep(uint32_t t) {
  static bool cleared = false;
  if (!cleared && t > 20000) { cleared = true; if (bootFails) prefs.putUChar("bootfail", 0); if (prefs.isKey("trial")) { otaClearTrial(); Serial.println("new firmware ran 20 s: kept"); } }
  if ((safeToast || undoneToast) && animId == ANIM_NONE && t > 1000 && !beforeMs(t, toastUntil)) {   // after the start-up animation, which hides toasts
    snprintf(toast, sizeof toast, "%s", undoneToast ? "UPDATE UNDONE" : "SAFE MODE"); toastUntil = t + 6000;
    if (undoneToast) undoneToast = false; else safeToast = false;
  }
}

static bool imageContains(const char *mk) {
  static uint8_t buf[4096 + 32]; size_t ml = strlen(mk);
  for (uint32_t off = 0; off < otaSize; off += 4096 - 32) {
    size_t n = min((uint32_t)sizeof buf, otaSize - off);
    if (esp_partition_read(otaPart, off, buf, n) != ESP_OK) return false;
    for (size_t i = 0; i + ml <= n; i++) if (buf[i] == 'T' && !memcmp(buf + i, mk, ml)) return true;
  }
  return false;
}
static bool otaHasMarker() {                                    // right marker present, the other one absent
  return otaTarget == 1 ? imageContains(GAME_MARKER) && !imageContains(KNOB_MARKER) : imageContains(KNOB_MARKER) && !imageContains(GAME_MARKER);
}
static void otaStep(Link l, uint32_t t) {
  // A Wi-Fi page upload (OTA_WIFI) belongs to the web task: Bluetooth aborts / finishes (a Car Home disconnect sends one)
  // must not touch it, and a Bluetooth request that slipped in just before it is refused.
  if (otaAbortPending) { otaAbortPending = false; if (otaState == OTA_RECV) esp_ota_abort(otaH); if (otaState != OTA_IDLE && otaState != OTA_WIFI) { otaState = OTA_IDLE; needFull = true; } }
  if (otaState == OTA_WIFI) otaFinishPending = false;
  if (otaReqPending) {
    otaReqPending = false;
    if (otaState != OTA_IDLE) otaStatus(0x10, 1);               // busy (Wi-Fi update running): "refused"
    else if (l == L_OK && hubKph > 0) otaStatus(0x10, 1);
    else if (otaTarget > 1 || otaSize < 65536 || otaSize > (otaTarget == 1 ? 0x100000u : 0x200000u)) otaStatus(0x10, 3);
    else { otaState = OTA_ASK; otaAskAt = t; needFull = true; }
  }
  static uint8_t prepFrames = 0;
  switch (otaState) {
    case OTA_ASK: if (t - otaAskAt > 30000) { otaStatus(0x10, 2); otaState = OTA_IDLE; needFull = true; } prepFrames = 0; break;
    case OTA_PREP: {
      if (++prepFrames < 20) break;                            // let "PREPARING" reach the screen: erasing blocks for a few seconds
      const esp_partition_t *run = esp_ota_get_running_partition();
      otaPart = otaTarget == 1 ? esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_2, nullptr)   // the game never boots by itself
              : esp_partition_find_first(ESP_PARTITION_TYPE_APP, run->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_0 ? ESP_PARTITION_SUBTYPE_APP_OTA_1 : ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
      otaGot = 0; otaCrc = 0; otaErr = false; otaFinishPending = false;
      // GAME safety (3.0.2.0): the game slot is about to be erased, so it is "not OK" until esp_ota_end() has checked the
      // whole new image. launchGame() refuses while game_ok = 0 (an interrupted game update can never be booted).
      if (otaTarget == 1) prefs.putUChar("game_ok", 0);
      if (!otaPart || esp_ota_begin(otaPart, otaSize, &otaH) != ESP_OK) { otaStatus(0x10, 4); otaState = OTA_IDLE; needFull = true; break; }
      otaLastAt = millis(); otaState = OTA_RECV; otaStatus(0x10, 0);
      break;
    }
    case OTA_RECV:
      if (otaErr || ageMs(otaLastAt) > 20000) { esp_ota_abort(otaH); otaStatus(0x10, 4); otaState = OTA_IDLE; needFull = true; break; }
      if (otaFinishPending) {
        otaFinishPending = false;
        uint8_t st = 0;
        if (otaGot != otaSize || otaCrc != otaCrcWant) st = 5;
        else if (!otaHasMarker()) st = 6;
        if (st) { esp_ota_abort(otaH); otaStatus(0x12, st); otaState = OTA_IDLE; needFull = true; break; }
        if (otaTarget == 1) {                                  // game: write it, remember its version, keep running the knob
          if (esp_ota_end(otaH) != ESP_OK) { otaStatus(0x12, 6); otaState = OTA_IDLE; needFull = true; break; }
          prefs.putUInt("gamever", otaGameVer); prefs.putUChar("game_ok", 1); otaStatus(0x12, 0); otaState = OTA_IDLE; needFull = true;
          snprintf(toast, sizeof toast, "GAME UPDATED"); toastUntil = millis() + 3000; statusPending = true;
          break;
        }
        if (esp_ota_end(otaH) != ESP_OK) { otaStatus(0x12, 6); otaState = OTA_IDLE; needFull = true; break; }
        otaMarkTrial(otaPart);                                   // undone by itself if it crashes twice before 20 s (bootGuard)
        if (esp_ota_set_boot_partition(otaPart) != ESP_OK) { otaClearTrial(); otaStatus(0x12, 6); otaState = OTA_IDLE; needFull = true; break; }
        otaStatus(0x12, 0); otaState = OTA_DONE; Serial.println("\nupdate OK, restarting");
        delay(1000); esp_restart();
      }
      break;
  }
}
#include "climlink.h"
#include "testmode.h"

// ---- STANDALONE GUIDED GEAR SETUP (3.0.4.0) ------------------------------------------------------------------
// The sold build cannot use lever motion (dash pod, automatics), so a manual's gear comes from rpm / speed (ratioGear()).
// The ratios are taught by driving: "DRIVE IN 1ST" -> once rpm / speed holds within +-3 % for 3 s above 15 km/h and 1000 rpm the
// ring is full, "GOT 1ST", then "SHIFT TO 2ND" ... up to 6. A capture that is not at least 8 % lower than the gear before is
// refused ("SAME GEAR - SHIFT UP"), so the list is always strictly falling. Hold 3 s = done (5-speeds; fewer than 2 gears =
// cancelled, the old ratios stay). Not #ifdef'd so the logic is tested natively; only the standalone build can start it.
enum { GS_NONE, GS_GOT, GS_SAME };
static struct { bool on; int8_t next; float got[6]; float anchor, sum; int cnt; uint32_t since, msgAt; uint8_t msg; float prog; } gs = {};
static void gsStart() { memset(&gs, 0, sizeof gs); gs.on = true; menuUntil = 0; gameArmed = false; needFull = true; Serial.println("\ngear setup start"); }
static void gsFinish() {
  gs.on = false; needFull = true;
  if (gs.next >= 2) {
    memset(sRatio, 0, sizeof sRatio); memcpy(sRatio, gs.got, sizeof(float) * gs.next); sRatioN = gs.next; soloRatiosSave();
    snprintf(toast, sizeof toast, "%d GEARS SAVED", gs.next);
  } else snprintf(toast, sizeof toast, "SETUP CANCELLED");
  toastUntil = millis() + 2500;
  Serial.printf("\ngear setup end: %d gears", gs.next); for (int i = 0; i < gs.next; i++) Serial.printf(" %.1f", gs.got[i]); Serial.println();
}
static void gsFeed(uint32_t t, bool live, int rpm, int kph) {    // every ~100 ms while the setup runs
  if (!gs.on) return;
  if (!live || kph <= GS_MIN_KPH || rpm <= GS_MIN_RPM) { gs.since = 0; gs.prog = 0; return; }
  float r = rpm / (float)kph;
  if (!gs.since || fabsf(r - gs.anchor) > GS_STEADY * gs.anchor) { gs.anchor = r; gs.sum = r; gs.cnt = 1; gs.since = t | 1; gs.prog = 0; return; }
  gs.sum += r; gs.cnt++;
  // the ring only fills for a NEW gear (>= 8 % below the last one taken): still in the old gear = an empty ring, then the message
  bool higher = gs.next == 0 || gs.anchor <= gs.got[gs.next - 1] * (1 - GS_SEP);
  gs.prog = higher ? clamp01((int32_t)(t - gs.since) / (float)GS_HOLD_MS) : 0;
  if ((int32_t)(t - gs.since) < (int32_t)GS_HOLD_MS) return;
  float m = gs.sum / gs.cnt; gs.since = 0; gs.prog = 0;
  if (gs.next > 0 && m > gs.got[gs.next - 1] * (1 - GS_SEP)) { gs.msg = GS_SAME; gs.msgAt = t; return; }   // not a higher gear
  gs.got[gs.next++] = m; gs.msg = GS_GOT; gs.msgAt = t; needFull = true;
  if (gs.next >= 6) gsFinish();
}
static const char *ordinal(int n) { static const char *O[] = {"1ST", "2ND", "3RD", "4TH", "5TH", "6TH"}; return n >= 1 && n <= 6 ? O[n - 1] : ""; }
static void dotRing(int dots, int &lastDots) {                     // 24-dot progress ring (calibration look), only changed dots
  if (dots == lastDots) return;
  for (int i = 0; i < 24; i++) {
    if (lastDots >= 0 && (i < dots) == (i < lastDots)) continue;
    float a = (i / 24.0f) * 6.2832f - 1.5708f; int x = CX + (int)(206 * cosf(a)), y = CY + (int)(206 * sinf(a));
    gfx->fillCircle(x, y, 6, i < dots ? pack(C_PRI) : pack(30, 34, 40)); markDirty(x - 7, y - 7, x + 7, y + 7);
  }
  lastDots = dots;
}
static void renderGs(Link l, uint32_t t) {
  static int lastKey = -1, lastDots = -1;
  bool got = gs.msg == GS_GOT && (int32_t)(t - gs.msgAt) < 1500, same = gs.msg == GS_SAME && (int32_t)(t - gs.msgAt) < 2500;
  bool ok = l == L_OK && hubKph > GS_MIN_KPH && hubRpm > GS_MIN_RPM;
  bool oldGear = ok && gs.next > 0 && hubRpm / (float)hubKph > gs.got[gs.next - 1] * (1 - GS_SEP);   // still in the gear just taken
  int hint = got ? 0 : same ? 1 : l != L_OK ? 2 : !ok ? 3 : oldGear ? 5 : 4;
  int key = gs.next * 10 + hint + (got ? 100 : 0);
  if (needFull || key != lastKey) {
    needFull = false; lastKey = key; lastDots = -1; clearAll();
    const int RIN = 192;
    fitText(F_LABEL, F_LABEL, "GEAR SETUP", 106, 106, 0, C_MUTED, 4, 1, RIN);
    int n = got ? gs.next : gs.next + 1;                           // the gear on show, 1-based
    fitText(F_MONO, F_LABEL, got ? "SAVED" : gs.next == 0 ? "DRIVE IN" : "SHIFT TO", 148, 148, 0, C_PRI, 1, 1, RIN);
    drawText(F_GEAR_GLOW, gearStr(n), CX, 300, got ? C_SEC : C_PRI, 0, 150);
    drawText(F_GEAR, gearStr(n), CX, 300, C_WHITE);
    char b[24];
    if (got) snprintf(b, sizeof b, "GOT %s", ordinal(n));
    const char *msg = got ? b : same ? "SAME GEAR - SHIFT UP" : hint == 2 ? "NO OBD DATA" : hint == 3 ? "ABOVE 10 MPH  1000 RPM" : hint == 5 ? "SHIFT UP" : "HOLD IT STEADY";
    fitText(F_LABEL_L, F_LABEL, msg, 344, 344, 0, got ? C_PRI : same || hint == 2 ? C_YELLOW : hint == 3 || hint == 5 ? C_MUTED : C_WHITE, 2, 1, RIN);
    snprintf(b, sizeof b, "%d OF 6", n); drawText(F_MONO, b, CX, 378, C_SEC);
    fitText(F_LABEL, F_LABEL, gs.next >= 2 ? "HOLD = DONE" : "HOLD = STOP", 404, 404, 0, C_MUTED, 3, 1, RIN);
  }
  dotRing(got ? 24 : (int)(gs.prog * 24 + 0.5f), lastDots);
}

// ---- STANDALONE: MANUAL / AUTOMATIC choice (first start, and the menu's 3X) ------------------------------------------------
static bool choiceOpen = false;
static void transPick(uint8_t tr) {
  cfg.trans = tr; prefs.putUChar("trans", tr); choiceOpen = false; needFull = true;
  snprintf(toast, sizeof toast, "%s", tr == TRANS_MANUAL ? "MANUAL" : "AUTOMATIC"); toastUntil = millis() + 2000;
  if (tr == TRANS_MANUAL && !sRatioN) gsStart();                   // a manual with no ratios yet: straight into the guided setup
}
static void renderChoice() {
  static uint8_t last = 0xFF;
  if (!needFull && last == cfg.trans) return;
  needFull = false; last = cfg.trans; clearAll();
  // two big half-disc buttons, the current choice brighter
  float kl = cfg.trans == TRANS_MANUAL ? 0.30f : 0.15f, kr = cfg.trans == TRANS_AUTO ? 0.30f : 0.15f;
  uint16_t cl = dim(C_PRI, kl), cr = dim(C_SEC, kr);
  for (int y = CY - 214; y <= CY + 214; y++) {
    int dy = y - CY, hw = (int)sqrtf((float)(214 * 214 - dy * dy));
    for (int x = CX - hw; x <= CX - 4; x++) FB[y * W + x] = cl;
    for (int x = CX + 4; x <= CX + hw; x++) FB[y * W + x] = cr;
  }
  markAll();
  ringArc(231, 222, 90, 0, 0.5f, [](float) { return pack(C_PRI); });   // 6 -> 9 -> 12 o'clock: the left half
  ringArc(231, 222, 270, 0, 0.5f, [](float) { return pack(C_SEC); });  // 12 -> 3 -> 6: the right half
  drawText(F_LABEL, "GEARBOX", CX, 92, C_WHITE, 5);
  // left: a little H-gate; right: P R N D
  const int lx = CX - 104, rx = CX + 104;
  uint16_t ink = pack(C_WHITE);
  for (int c = -1; c <= 1; c++) fillRectC(lx + c * 34 - 3, 140, lx + c * 34 + 3, 216, ink);     // a 6-speed gate, 1st lit
  fillRectC(lx - 34, 175, lx + 34, 181, ink);
  glowDot(lx - 34, 140, 8, 22, C_PRI, 255); glowDot(lx - 34, 140, 5, 7, C_WHITE, 255);
  const char *PRND[4] = {"P", "R", "N", "D"};                                                 // P R N D, D lit
  for (int i = 0; i < 4; i++) {
    int x = rx - 63 + i * 42;
    if (i == 3) { gfx->fillRoundRect(x - 19, 156, 38, 46, 10, pack(C_SEC)); markDirty(x - 19, 156, x + 19, 202); }
    drawText(F_MONO, PRND[i], x, 192, i == 3 ? C_BLACK : C_WHITE);
  }
  drawText(F_LABEL_L, "MANUAL", lx, 262, C_WHITE, 1);
  drawText(F_LABEL_L, "AUTOMATIC", rx, 262, C_WHITE, 1);
  drawText(F_LABEL, "GEAR SHOWN", lx, 294, C_WHITE, 2, 170);
  drawText(F_LABEL, "NO GEAR", rx, 294, C_WHITE, 2, 170);
  if (cfg.trans != TRANS_UNSET) drawText(F_LABEL, "NOW", cfg.trans == TRANS_MANUAL ? lx : rx, 330, C_WHITE, 4);
  drawText(F_LABEL_L, "TAP A SIDE", CX, 376, C_WHITE, 2);
  if (cfg.trans != TRANS_UNSET) drawText(F_LABEL, "HOLD = KEEP", CX, 406, C_WHITE, 3, 170);
}

// ---- PARKED MENU CARD (3.0.4.0: one hold hid 3 actions behind a toast that changed text every 1.3 s) ----------
// Hold 3 s while parked (car link not live, or speed 0) opens a card that lists what can be done RIGHT NOW. Inside it taps are
// counted (pollTouch multi): TAP = GAME (engine off; only if the opening hold was lifted within 1.5 s) or INFO (no car link),
// 2X = gear calibration (car) / GEAR SETUP (standalone manual), 3X = Wi-Fi test mode (car) / MANUAL-AUTO (standalone),
// side swipe = rotate a quarter turn, swipe up / down = next / previous colour scheme (presets + CUSTOM). Rotating and colours
// keep the card open. It closes on a hold, 6 s after the last touch (the rim counts down), or as soon as the car moves.
static const uint32_t MENU_MS = 6000;
static bool menuParked(bool live) { return !live || hubKph == 0; }
static void menuShow(uint32_t t, bool live, int tg) {
  menuUntil = t + MENU_MS; menuOpenedAt = t; gameArmed = gameAllowed(live, tg); gameLifted = false; needFull = true;
}
static void menuClose() { menuUntil = 0; gameArmed = false; needFull = true; }
enum { MI_GAME, MI_INFO, MI_CAL, MI_SETUP, MI_WIFI, MI_TRANS, MI_ROT, MI_COLOUR };
struct MenuItem { const char *gest; char act[24]; uint8_t id; };
static int menuItems(MenuItem *it, bool live) {
  int n = 0;
  auto add = [&](const char *g, const char *a, uint8_t id) { it[n].gest = g; snprintf(it[n].act, sizeof it[n].act, "%s", a); it[n].id = id; n++; };
  if (gameArmed) add("TAP", "GAME", MI_GAME); else if (!live) add("TAP", "INFO", MI_INFO);
#ifdef SOLO
  if (cfg.trans == TRANS_MANUAL) add("2X", "GEAR SETUP", MI_SETUP);
  add("3X", "MANUAL / AUTO", MI_TRANS);
#else
  add("2X", "CALIBRATE GEARS", MI_CAL);
#ifndef NO_TESTMODE
  add("3X", tmIsOn() ? "WIFI OFF" : "WIFI TEST", MI_WIFI);
#endif
#endif
  add("SWIPE SIDE", "ROTATE", MI_ROT);
  char c[24]; snprintf(c, sizeof c, "COLOUR %s", schemeName()); add("SWIPE UP", c, MI_COLOUR);
  return n;
}
// ---- ROTATE mode (3.0.9.1, 12-16: "rotate like the gauges"): drag a finger round the edge to turn the picture, tap the
// middle = keep. Snaps to straight within 2 deg. Left alone 30 s = keep what is shown. Parked only (opened from the menu card).
static bool rotOn = false, rotDirty = false;
static void rotStart() { rotOn = true; rotDirty = true; needFull = true; }
static int rotTotal() { return ((cfg.rot * 90 + cfg.fine) % 360 + 360) % 360; }
static void rotApply(int d) { d = ((d % 360) + 360) % 360; int q = ((d + 45) / 90) & 3; int f = d - q * 90; if (f > 180) f -= 360; if (f < -180) f += 360;
  if (abs(f) <= 2) f = 0; cfg.rot = q; cfg.fine = (int8_t)constrain(f, -45, 44); rotDirty = true; }
static void rotStop() { rotOn = false; saveCfg(); needFull = true; snprintf(toast, sizeof toast, "ROTATION SAVED"); toastUntil = millis() + 1200; }
static void rotStep(uint32_t t, bool moving) {
  static bool down = false, drag = false; static uint32_t downAt = 0, until = 0; static float prevA = 0, acc = 0; static int from = 0, sx = 0, sy = 0;
  if (until == 0 || !down) { if (until == 0) until = t + 30000; }
  if (moving) { rotStop(); until = 0; return; }
  int16_t x[2], y[2]; int n; { I2cGuard g_; n = touch.getPoint(x, y, 2); }
  touchDown = n > 0;
  if (n > 0) {
    int dx = x[0] - (int)RC, dy = y[0] - (int)RC; float a = atan2f((float)dy, (float)dx);
    if (!down) { down = true; downAt = t; drag = false; sx = x[0]; sy = y[0]; }
    if (!drag && dx * dx + dy * dy > 110 * 110 && (abs(x[0] - sx) > 12 || abs(y[0] - sy) > 12 || t - downAt > 150)) { drag = true; prevA = a; acc = 0; from = rotTotal(); }
    if (drag) { float da = a - prevA; if (da > 3.14159f) da -= 6.28319f; if (da < -3.14159f) da += 6.28319f; prevA = a; acc += da * 57.2958f;
      int d = from + (int)lroundf(acc); if (d != rotTotal()) rotApply(d); }
    until = t + 30000;
  } else if (down) {
    down = false;
    int dx = sx - (int)RC, dy = sy - (int)RC;
    if (!drag && t - downAt < 400 && dx * dx + dy * dy < 100 * 100) { rotStop(); until = 0; return; }   // tap in the middle = keep
    drag = false;
  }
  if ((int32_t)(t - until) > 0) { rotStop(); until = 0; }
}
static void renderRotate() {
  static uint32_t lastDraw = 0; uint32_t t = millis();
  if (!rotDirty && !needFull) return;
  if (!needFull && t - lastDraw < 45) return;                         // ~20 redraws a second while dragging
  lastDraw = t; rotDirty = false; needFull = false;
  clearAll();
  for (int k = 0; k < 3; k++) gfx->drawCircle(CX, CY, 226 - k, dim(C_PRI, 0.9f - k * 0.25f));
  gfx->fillTriangle(CX, 26, CX - 20, 62, CX + 20, 62, pack(C_PRI));
  drawText(F_LABEL, "UP", CX, 92, C_PRI, 4);
  drawText(F_LABEL_L, "ROTATE", CX, CY - 6, C_WHITE, 2);
  drawText(F_LABEL, "DRAG ROUND THE EDGE", CX, CY + 40, C_MUTED, 3);
  drawText(F_LABEL, "TAP THE MIDDLE TO KEEP", CX, CY + 70, C_MUTED, 3);
  char b[12]; snprintf(b, sizeof b, "%d DEG", rotTotal()); drawText(F_MONO, b, CX, CY + 128, C_WHITE, 1);
}
static void menuEvent(TouchEvt ev, uint32_t t, bool live, int tg) {
  switch (ev) {
    case T_LONG: menuClose(); return;
    case T_TAP:
      if (gameArmed && gameLifted && gameAllowed(live, tg)) { menuClose(); launchGame(); return; }
      if (!gameArmed && !live) { menuClose(); infoUntil = t + 8000; return; }
      break;
    case T_DOUBLE:
#ifdef SOLO
      if (cfg.trans == TRANS_MANUAL) { menuClose(); gsStart(); return; }
      break;
#else
      menuClose(); calStart(); return;
#endif
    case T_TRIPLE:
#ifdef SOLO
      menuClose(); choiceOpen = true; return;
#else
      if (tmToggle()) { menuClose(); infoUntil = 0; return; }      // the test-mode builds only (SIM: nothing)
      break;
#endif
    case T_SWIPE_R: case T_SWIPE_L: menuClose(); rotStart(); return;             // 3.0.9.1: any angle, like the gauge screens
    case T_SWIPE_U: case T_SWIPE_D: nextPreset(ev == T_SWIPE_U ? 1 : -1, false); break;   // the card shows the scheme's name
    default: return;
  }
  menuUntil = t + MENU_MS;                                         // whatever was done inside keeps the card open
}
static void renderMenu(Link l, uint32_t t) {
  static char lastSig[200] = ""; static int lastQ = -1;
  bool live = l == L_OK;
  MenuItem it[8]; int n = menuItems(it, live);
  char sig[200]; int k = snprintf(sig, sizeof sig, "%d|", (int)l);
  for (int i = 0; i < n && k < (int)sizeof sig; i++) k += snprintf(sig + k, sizeof sig - k, "%s %s|", it[i].gest, it[i].act);
  const int QN = 240;                                              // countdown rim, in 1/240 steps
  int q = (int)(QN * clamp01((int32_t)(menuUntil - t) / (float)MENU_MS) + 0.999f);
  if (needFull || strcmp(sig, lastSig)) {
    needFull = false; strcpy(lastSig, sig); clearAll();
    rimArc(0, 1, 0.22f, false); lastQ = 0;
    drawText(F_MONO, "MENU", CX, 98, C_PRI, 6);
    for (int x = -46; x <= 46; x++) { float a = 1 - fabsf((float)x) / 47; uint16_t c = dim(mix(C_PRI, C_SEC, (x + 46) / 92.0f), a); FB[112 * W + CX + x] = c; FB[113 * W + CX + x] = c; }
    markDirty(CX - 46, 112, CX + 46, 113);
    const char *st = live ? (hubRpm == 0 ? "ENGINE OFF" : "PARKED") : linkText(l);
    drawText(F_LABEL, st, CX, 142, live ? C_MUTED : C_YELLOW, 4);
    // rows: gesture column (secondary colour) right-aligned against the action column (white), the block centred
    const Font *fs[2] = {&F_LABEL_L, &F_LABEL}; const int sps[2] = {1, 2}, gaps[2] = {16, 12}, step[2] = {42, 38};
    for (int f = 0; f < 2; f++) {
      const Font &F = *fs[f]; int sp = sps[f], wg = 0, wa = 0;
      for (int i = 0; i < n; i++) { wg = max(wg, textWidth(F, it[i].gest, sp)); wa = max(wa, textWidth(F, it[i].act, sp)); }
      int left = CX - (wg + gaps[f] + wa) / 2, split = left + wg, y0 = 270 - (n - 1) * step[f] / 2;
      bool fits = true;                                            // every row inside the text circle at its height?
      for (int i = 0; i < n && fits; i++) {
        int y = y0 + i * step[f], top = y - capH(F), dy = max(abs(top - CY), abs(y + 2 - CY)), hw = dy >= TEXT_R ? 0 : (int)sqrtf((float)(TEXT_R * TEXT_R - dy * dy));
        int gx = split - textWidth(F, it[i].gest, sp), ax = split + gaps[f] + textWidth(F, it[i].act, sp);
        if (gx < CX - hw || ax > CX + hw) fits = false;
      }
      if (!fits && f == 0) continue;
      for (int i = 0; i < n; i++) {
        int y = y0 + i * step[f];
        RGB gc = it[i].id == MI_GAME || (C_SEC.r > 200 && C_SEC.g > 200 && C_SEC.b > 200) ? C_PRI : C_SEC;   // a white secondary (ICE, REDLINE) would look like the actions
        drawTextLeft(F, it[i].gest, split - textWidth(F, it[i].gest, sp), y, gc, sp);
        drawTextLeft(F, it[i].act, split + gaps[f], y, C_WHITE, sp);
      }
      break;
    }
    drawText(F_LABEL, "HOLD = CLOSE", CX, 404, C_MUTED, 3);
  }
  if (q != lastQ) {                                                // bright part of the rim = time left
    if (q > lastQ) rimArc(lastQ / (float)QN, q / (float)QN, 1.0f, false);
    else ringArc(231, 222, 270, q / (float)QN, lastQ / (float)QN, [](float f) { return dim(sweepColor(f), 0.22f); });
    lastQ = q;
  }
}

#include "demo.h"                                                // filming demos (3.0.5.0)

static void v2Step(Link l, int g, uint32_t t) {
  bool live = l == L_OK;
  if (statusPending) { statusPending = false; sendStatus(); }
  static int8_t lastCal = -2; static bool lastReady = false;
  if (calStep != lastCal || mReady != lastReady) { lastCal = calStep; lastReady = mReady; sendStatus(); }
  // 3.0.7.0: the lever sensor tells forward from back well, but
  // 3rd / 5th and 4th / 6th differ only by which column the lever is in, a small sideways lean that the gyro tracking can
  // get wrong, and a wrong column then stays wrong (every shift starts from the slot we believe we are in). Car Home's
  // gear from engine speed / road speed is MEASURED, so when it has said the same gear 1-6 for a full second, and the
  // lever has been still for 1.2 s, it corrects the lever's slot. Never while the lever says N or R: coasting in neutral
  // the idling engine can sit on a high gear's ratio for seconds, and the ratio cannot see reverse at all.
  // 3.0.7.1: "the same gear for a second" was also true while coasting with the clutch pressed (3 -> 6 -> 5 -> 4 at every red
  // light). The ratio gear is now only trusted while rpm / speed itself holds still, above idle, for 1.5 s: ratio_guard.h.
  { static RatioGuard rGuard;
    int rpmNow = hubRpm, kphNow = hubKph, hg = hubGear;
    uint8_t rn = (live && hubGearValid && hg >= 1 && hg <= 6 && !tmFeed && !dmN) ? (uint8_t)hg : 0;
    uint32_t trusted = rGuard.feed(t, rpmNow, kphNow, rn);
    // 3.0.9.0 (12-16: "starts fine, wrong after a bit"; Car Home's gear matched speed/rpm 99.5 % of 13 drives): the
    // "lever still 1.2 s" check used the IMU, and road bumps kept resetting it, so a wrong slot was never corrected. Now the
    // correction waits until the LEVER'S gear has not changed for 2 s (a fresh shift is still left alone).
    static int lastLever = -99; static uint32_t leverGearAt = 0;
    if (mGear != lastLever) { lastLever = mGear; leverGearAt = t; }
    if (trusted >= RATIO_TRUST_MS && mReady && calStep < 0 && mGear != rn && mGear != 0 && mGear != 7 && t - leverGearAt >= 2000) { mGear = rn; mFixes++; lastLever = mGear; leverGearAt = t; }
  }
  if (themeEvPending) { themeEvPending = false; uint8_t b[7] = {6, C_PRI.r, C_PRI.g, C_PRI.b, C_SEC.r, C_SEC.g, C_SEC.b}; sendEv(b, 7); }
  // gear event: the lever's answer when it has one, else the hub's ratio gear
  uint8_t gc, src;
  if (mReady && mGear >= 0) { gc = mGear; src = 0; } else { gc = g == 8 ? 7 : (g >= 0 && g <= 6) ? g : 0xFF; src = 1; }
  static uint8_t lastGc = 0xFE, lastSrc = 0xFE;
  if (live && (gc != lastGc || src != lastSrc)) { lastGc = gc; lastSrc = src; uint8_t b[3] = {2, gc, src}; sendEv(b, 3); }
  if (spNew) { spNew = false; uint32_t r = spResult; uint8_t b[6] = {4, (uint8_t)r, (uint8_t)(r >> 8), (uint8_t)(r >> 16), (uint8_t)(r >> 24), (uint8_t)spNewBest}; sendEv(b, 6); }
  CtlMsg m;
  while (ctlQ && xQueueReceive(ctlQ, &m, 0) == pdTRUE) {          // every command in the order it came, each with its own argument
    uint8_t c = m.cmd, ctlArg0 = m.a[0]; uint16_t ctlArg16 = (uint16_t)(m.a[0] | m.a[1] << 8);
    if (c == 1 && faceOk(ctlArg0)) { cfg.layout = ctlArg0; saveCfg(); needFull = true; }
    else if (c == 2 && calStep < 0 && (!live || hubKph == 0)) calStart();
    else if (c == 3 && calStep >= 0) calCancel("CAL CANCELLED");
    else if (c == 5) { (void)ctlArg16; }                                                              // shift-light rpm: no shift light since 3.0.4.0, ignored
    else if (c == 6 && ctlArg0 >= 1 && ctlArg0 <= BOOT_WARP_ONLY) { cfg.boot = ctlArg0; saveCfg(); }      // start-up style (v2.3)
    else if (c == 7 && calStep < 0 && otaState == OTA_IDLE) {                                             // preview (v2.3)
      static const uint8_t P[] = {0, ANIM_BOOT_ORBIT, ANIM_BOOT_CHECK, ANIM_BOOT_WARP, ANIM_SHUTDOWN, ANIM_OFF_PARK, ANIM_OFF_WARP};
      if (ctlArg0 >= 1 && ctlArg0 <= 6) { bool off = ctlArg0 >= 4; startAnim(P[ctlArg0]); if (off) offPreview = true; }
    }
    else if (c == 8) { if (ctlArg0) tmStart(); else tmStop("TEST MODE OFF"); }                        // Wi-Fi test mode (v2.4)
    else if (c == 9 && (!live || hubKph == 0)) {                                                    // rotate the picture (v2.5), parked only
      cfg.rot = ctlArg0 <= 3 ? ctlArg0 : (cfg.rot + 1) & 3; cfg.fine = 0; saveCfg(); needFull = true;
      snprintf(toast, sizeof toast, "ROTATED"); toastUntil = millis() + 1200;
    }
    sendStatus();
  }
  // gear ratios for rev-match: learned only while cruising in a known gear, never right after a shift
  // (not in the standalone build: there the gear itself comes from taught ratios, see ratioGear())
  static uint32_t lastLearn = 0, lastSave = 0; static bool dirty = false;
  if (!SOLO_BUILD && t - lastLearn >= 200 && !tmFeed) {          // 3.0.5.0: never from fake data (test mode, filming demos)
    lastLearn = t;
    if (live && g >= 1 && g <= 6 && hubKph >= 20 && hubRpm >= 1000 && t - leverMovedAt > 2000 && t - gearChangedAt > 2000) {
      float r = hubRpm / (float)hubKph; float &R = gearRatio[g - 1]; uint16_t &n = gearSeen[g - 1];
      if (n < 40 || fabsf(r - R) < 0.08f * R) { R = n ? R + (r - R) * 0.05f : r; if (n < 60000) n++; dirty = true; }
    }
    if (dirty && t - lastSave > 60000) { lastSave = t; dirty = false; prefs.putBytes("ratios", gearRatio, sizeof gearRatio); prefs.putBytes("ratioN", gearSeen, sizeof gearSeen); }
  }
  warnStep(l, t);
  otaStep(l, t);
}

static uint32_t statFrames = 0, statNotOk = 0;
static bool demoOn = true;
static void serialCommands() {
  if (serialOta && otaState == OTA_RECV) {
    static uint8_t buf[1024];
    while (Serial.available()) { size_t n = Serial.read(buf, min((int)sizeof buf, Serial.available())); otaFeed(buf, n); }
    if (otaGot == otaSize) otaFinishPending = true;
    return;
  }
  if (otaState == OTA_IDLE) serialOta = false;
  while (Serial.available()) {
    int c = Serial.read();
#ifdef SOLO
    if (c == 'o') Serial.printf("\nOBD %s up %d polls %lu answers %lu rpm %d kph %d cool %d volt10 %d addr %s\n", (const char *)obdStatus, obdUp, (unsigned long)obdPolls, (unsigned long)obdAnswers, hubRpm, hubKph, hubCoolC, hubVolt10, prefs.getString("obdaddr", "-").c_str());
    else if (c == 'X') { prefs.remove("obdaddr"); Serial.println("\nOBD adapter forgotten"); }
    else
#endif
    if (c == 'N') { static int step = 0; step = (step + 1) % 4; fakeNav(step); Serial.printf("\nfake nav step %d\n", step); }   // bench: fake a route, N again = next step, then end
    else if (dmKey(c)) {}                                          // filming demos: 'Z' film run, 'V' screen tour, 'q' stop
    else if (c == 'K') tmToggle();                                // bench: Wi-Fi test mode on/off
    else if (c == 'k') tmStatusSerial();
    else if (c == 'L') Serial.printf("\nclimate link %s out %lu in %lu | fan %ds on %d  mode %ds on %d  temp %ds on %d (-1 = never)\n", climOk ? "up" : "FAILED", (unsigned long)climPktsOut, (unsigned long)climPktsIn, climAge(0), climOn[0], climAge(1), climOn[1], climAge(2), climOn[2]);
    else if (c == 'v') Serial.printf("\nknob firmware %d.%d.%d.%d slot %s\n", FW_VER[0], FW_VER[1], FW_VER[2], FW_VER[3], esp_ota_get_running_partition()->label);
    else if (c == 'm') Serial.printf("\nmotion ready %d gear %d cal %d peak %.0f dps nearest %.1f deg shifts %lu unsure %lu gaps %lu ratio fixes %lu sign %.0f | imu reads %lu dropped %lu\n", mReady, mGear, calStep, mPeakDps, mLastDeg, (unsigned long)mShifts, (unsigned long)mUnsure, (unsigned long)mGaps, (unsigned long)mFixes, mSign, (unsigned long)imuReads, (unsigned long)imuDrops), mPeakDps = 0;
    else if (c == 'C') calStart();
    else if (c == 'U' && otaState == OTA_IDLE) {                // bench update over USB: 'U' + size u32 LE + crc32 u32 LE, then 'Y', then the image
      uint8_t h[8]; if (Serial.readBytes(h, 8) == 8) { otaSize = h[0] | h[1] << 8 | h[2] << 16 | (uint32_t)h[3] << 24; otaCrcWant = h[4] | h[5] << 8 | h[6] << 16 | (uint32_t)h[7] << 24; otaTarget = 0; serialOta = true; otaReqPending = true; }
    }
    else if (c == 'G' && otaState == OTA_IDLE) {                // bench: same, into the game slot ('G' + size + crc + version u32)
      uint8_t h[12]; if (Serial.readBytes(h, 12) == 12) { otaSize = h[0] | h[1] << 8 | h[2] << 16 | (uint32_t)h[3] << 24; otaCrcWant = h[4] | h[5] << 8 | h[6] << 16 | (uint32_t)h[7] << 24; otaGameVer = h[8] | h[9] << 8 | h[10] << 16 | (uint32_t)h[11] << 24; otaTarget = 1; serialOta = true; otaReqPending = true; }
    }
    else if (c == 'Y' && otaState == OTA_ASK) { otaState = OTA_PREP; needFull = true; }   // bench: USB attached = someone is at the knob
    else if (c == 'D' && gameAllowed(false, 0)) launchGame();                                 // bench: start the game (USB attached)
    else if (c == 'F') { heatForce = heatForce >= 2 ? -1 : heatForce + 1; Serial.printf("\nheat force %d\n", heatForce); }   // bench: force heat level 0/1/2, then back to automatic
    else if (c == 't') Serial.printf("\ntouch rejects %lu\n", (unsigned long)touchRejects);
    else if (c == 'h') { static const int LV[] = {255, 140, 50, 0}; static int li = 3; li = (li + 1) % 4; hubBright = LV[li]; Serial.printf("head unit brightness %d\n", hubBright); }   // bench: pretend the head unit dimmed
    else if (c >= '0' && c < '0' + FACES && faceOk(c - '0')) { cfg.layout = c - '0'; needFull = true; }
    else if (c == 'a' || c == 'b' || c == 'c') startAnim(1 + (c - 'a'));        // play start-up style 1..3
    else if (c == 'w') startAnim(ANIM_BOOT_WARP);                               // galaxy warp start-up
    else if (c == 'W') startAnim(ANIM_OFF_WARP);                                // its shutdown
    else if (c == 'x' || c == 'y' || c == 'z') startAnim(ANIM_SHUTDOWN + (c - 'x'));   // play shutdown 1..3
    else if (c == 'B') { cfg.boot = cfg.boot % BOOT_WARP_ONLY + 1; saveCfg(); Serial.printf("boot style %d\n", cfg.boot); }   // 4 = take turns 2/3
    else if (c == 'I') {                                        // I2C scan
      I2cGuard g_; Serial.print("\nI2C:"); for (int a = 8; a < 120; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) Serial.printf(" %02X", a); } Serial.println(" .");
    }
    else if (c == 'g') { Serial.printf("\nGPS fix %d sats %d view %d kph %.1f course %.0f utc %02d:%02d date %d-%d-%d bytes %lu lines %lu bad %lu resets %lu night %d bright %d fail %lu empty %lu wakes %lu worst %lu us | chip %.1f C heat level %d\n", gpsFix, gpsSats, gpsInView, gpsKph, gpsCourse,
                                     gpsH, gpsMi, gpsY, gpsMo, gpsD, (unsigned long)gpsBytes, (unsigned long)gpsLines, (unsigned long)gpsBad, (unsigned long)gpsResets, (int)isNight, curBright, (unsigned long)gpsFail4, (unsigned long)gpsZero, (unsigned long)gpsWakes, (unsigned long)gpsUsMax, chipC, heatLevel); gpsUsMax = 0; }
    else if (c == 'O') { gpsOff = !gpsOff; Serial.printf("gps reader %s\n", gpsOff ? "off" : "on"); }
    else if (c == 'n') forceNight = !forceNight;                // bench: pretend it is dark
    else if (c == 'p') nextPreset();                            // colour scheme: next preset
    else if (c == 'P' || c == 'Q') stepColor(c == 'P');         // custom: step primary / secondary
    else if (c == 'd') demoOn = !demoOn;                        // bench demo cycle on/off
    else if (c == 'r') { cfg.rot = (cfg.rot + 1) & 3; needFull = true; }          // rotate (not saved)
    else if (c == 'U') {
      Serial.printf("\nUP %lu ms, frames %lu, not-ok %lu, avg frame %lu us (send %lu us, %lu px) over %lu, rot %d\n", (unsigned long)millis(), (unsigned long)statFrames,
                    (unsigned long)statNotOk, (unsigned long)(nTimed ? usFrame / nTimed : 0), (unsigned long)(nTimed ? usFlush / nTimed : 0),
                    (unsigned long)(nTimed ? pxSent / nTimed : 0), (unsigned long)nTimed, cfg.rot);
      usFrame = usFlush = nTimed = pxSent = 0;
    }
    else if (c == 'M') {                                       // how long does a full-screen send take?
      markAll(); uint32_t t0 = micros(); presentDirty(); uint32_t tP = micros() - t0;
      Serial.printf("\nBENCH full send %lu us, rot %d\n", (unsigned long)tP, cfg.rot);
      usFrame = usFlush = nTimed = pxSent = 0;
    }
    else if (c == 'S') {
      Serial.printf("\nFB %d %d %d\n", W, H, 0);               // the buffer is always upright
      const uint8_t *p = (const uint8_t *)FB;
      size_t left = (size_t)W * H * 2;
      while (left) { size_t n = left > 4096 ? 4096 : left; Serial.write(p, n); p += n; left -= n; }
      Serial.print("\nEND\n");
      Serial.flush();
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxBufferSize(8192);
  Serial.setRxBufferSize(8192);
  prefs.begin("knob", false);
  bootGuard();                                                 // FIRST: counts crash restarts, undoes a bad update, 3 in a row = safe mode
  i2cLock = xSemaphoreCreateMutex();
  ctlQ = xQueueCreate(8, sizeof(CtlMsg));
  loadStyle();
  loadCfg();
  crcInit();
  gameMarkerInit();
  { const esp_partition_t *run = esp_ota_get_running_partition();          // the game returns here when it quits
    uint8_t home = run->subtype - ESP_PARTITION_SUBTYPE_APP_OTA_MIN;
    if (prefs.getUChar("home", 0xFF) != home) prefs.putUChar("home", home); }
  if (prefs.getBytes("ratios", gearRatio, sizeof gearRatio) != sizeof gearRatio || prefs.getBytes("ratioN", gearSeen, sizeof gearSeen) != sizeof gearSeen) { memset(gearRatio, 0, sizeof gearRatio); memset(gearSeen, 0, sizeof gearSeen); }
  Serial.printf("knob firmware %d.%d.%d.%d %s slot %s\n", FW_VER[0], FW_VER[1], FW_VER[2], FW_VER[3], KNOB_MARKER, esp_ota_get_running_partition()->label);

  Wire.setBufferSize(2200);                                    // GPS sentences arrive as one long I2C read
  Wire.begin(IIC_SDA, IIC_SCL);
  Wire.setClock(400000);                                       // GPS read is ~0.4 KB a second: 10 ms at 400 kHz
  if (!gfx->begin(QSPI_HZ)) Serial.println("display init failed");
  FB = gfx->getFramebuffer();
  initTrig();
  panel->setBrightness(BRIGHTNESS);
  clearAll(); presentDirty();

  touch.setPins(TP_RESET, TP_INT);
  if (!touch.begin(Wire, CST92XX_SLAVE_ADDRESS, IIC_SDA, IIC_SCL)) Serial.println("touch init failed");
  imuSetup();
  for (int i = 0; i < TRAIL; i++) { trailX[i] = CX; trailY[i] = 226; }
  startBoot();
  tmInit();
  choiceOpen = SOLO_BUILD && cfg.trans == TRANS_UNSET;           // standalone first start: MANUAL or AUTOMATIC? (after the start-up)

#ifdef SIM
  xTaskCreatePinnedToCore(simTask, "sim", 4096, nullptr, 1, nullptr, 0);
#else
  bleSetup();
  Serial.printf("BLE peripheral '%s' at %s\n", BLE_NAME, NimBLEDevice::getAddress().toString().c_str());
#ifdef SOLO
  xTaskCreatePinnedToCore(obdTask, "obd", 8192, nullptr, 1, nullptr, 0);
#endif
#endif
}

static void loopBody();
void loop() { tmLoopEnter(); loopBody(); tmLoopLeave(); }   // the Wi-Fi test page waits for each pass to finish

static void loopBody() {
  static uint32_t lastFrame = 0, lastTouch = 0, lastImu = 0;
  uint32_t t = millis();
  serialCommands();
  { ImuSample s; while (imuQ && xQueueReceive(imuQ, &s, 0) == pdTRUE) motionPoll(s); }   // readings taken by imuTask

  if (t - lastTouch >= 30) {
    lastTouch = t;
    Link tl = linkState(t);
    bool live = tl == L_OK;
    // Touch stays usable while driving, but not while a shift is going on: it is off whenever the
    // lever moved or the gear changed in the last 1.5 s, or the clutch is in / no gear is selected at speed.
    static int lastTg = -99;
    int tg = displayGear(tl);
    if (tg != lastTg) {
      lastTg = tg; gearChangedAt = t;
      // 3.0.9.0: a face change in the 1.5 s before a gear change was the hand going to the lever: put the face back
      if (faceUndoFrom >= 0 && t - faceChangedAt < 1500) { cfg.layout = faceUndoFrom; saveCfg(); needFull = true; snprintf(toast, sizeof toast, "%s", FACE_NAME[cfg.layout]); toastUntil = t + 1200; }
      faceUndoFrom = -1;
    }
#ifdef SIM
    bool shifting = false;                                      // bench: the fake drive shifts all the time, keep touch usable
#else
    // 3.0.9.0 (12-16: taps ignored while driving): the IMU "lever moved" signal also fires on road bumps and braking,
    // which locked touch for much of a drive. Lock only around a real gear change or while no gear is known.
    bool shifting = live && hubKph > 3 && (t - gearChangedAt < 1500 || tg == 7);
#endif
    // menu card + calibration safety (3.0.4.0)
    bool menuOn = beforeMs(t, menuUntil);
    if (menuOn && (!menuParked(live) || calStep >= 0 || gs.on || choiceOpen || otaState != OTA_IDLE || animId != ANIM_NONE)) { menuClose(); menuOn = false; }
    if (!menuOn && menuUntil) menuClose();                                  // timed out
    if (calStep >= 0 && live && hubKph > 0) calCancel("CAL STOPPED - MOVING");   // the car is rolling: never teach gears on the move
    if (rotOn) rotStep(t, live && hubKph > 0);
    TouchEvt ev = rotOn ? T_NONE : pollTouch(shifting, menuOn || calStep >= 0);
    if (dmTouch(t, ev)) { ev = T_NONE; menuOn = beforeMs(t, menuUntil); }   // a filming demo: any finger stops it, the touch is used up
    static bool wasDown = false;
    if (menuOn && wasDown && !touchDown) menuUntil = t + MENU_MS;            // every lift inside the card = still being used
    wasDown = touchDown;
    // GAME (3.0.2.0): offered only if the finger that opened the card LIFTS within 1.5 s. A hand that just stays resting on the
    // knob loses the GAME row, so the launching tap is always a fresh, separate touch.
    if (gameArmed) {
      if (!touchDown) gameLifted = true;
      else if (!gameLifted && t - menuOpenedAt > 1500) { gameArmed = false; needFull = true; }
    }
    if (ev == T_NONE) {}
    else if (otaState == OTA_ASK) { if (ev == T_TAP) { otaState = OTA_PREP; needFull = true; } }
    else if (choiceOpen && animId == ANIM_NONE) {                            // standalone MANUAL / AUTOMATIC: tap a half
      if (ev == T_TAP && abs(tapX - CX) >= 40) transPick(tapX < CX ? TRANS_MANUAL : TRANS_AUTO);
      else if (ev == T_LONG && cfg.trans != TRANS_UNSET) { choiceOpen = false; needFull = true; }
    }
    else if (gs.on) { if (ev == T_LONG) gsFinish(); }                       // guided setup: only the 3 s hold (= done)
    // calibration: the hand grips the lever, so no single-tap back and no 3 s-rest cancel; 2X = back one / cancel
    else if (calStep >= 0) { if (ev == T_DOUBLE) calBack(); }
    else if (menuOn) menuEvent(ev, t, live, tg);
    else switch (ev) {
      case T_LONG:                                                          // the parked menu card; nothing while driving
        if (menuParked(live) && animId == ANIM_NONE) menuShow(t, live, tg);
        break;
      case T_SWIPE_R: case T_SWIPE_L: case T_SWIPE_D: {                     // music control (swipe up: menu only)
        uint8_t m = ev == T_SWIPE_R ? 1 : ev == T_SWIPE_L ? 2 : 3;
        uint8_t b[2] = {3, m}; sendEv(b, 2);
        snprintf(toast, sizeof toast, "%s", m == 1 ? "NEXT" : m == 2 ? "PREVIOUS" : "PLAY - PAUSE"); toastUntil = t + 1200;
        break;
      }
      case T_TAP:
        if (tmInfoShowing()) { tmHideInfo(); break; }
        if (beforeMs(t, infoUntil)) { infoUntil = 0; needFull = true; break; }
        if (warnShowing) { warnDismissed |= warnBits; needFull = true; break; }
        if (navPopupShowing) { navDismiss(); break; }               // hide until the next manoeuvre (street / distance)
        if (animId == ANIM_NONE) { faceUndoFrom = cfg.layout; faceChangedAt = t; cfg.layout = nextFace(cfg.layout); saveCfg(); needFull = true; snprintf(toast, sizeof toast, "%s", FACE_NAME[cfg.layout]); toastUntil = t + 1500; }
        break;
      case T_SWIPE_U: {                                                     // 3.0.11.0: next gauge set (all three gauge screens change together); Car Home 3.13.1+ acts on it
        uint8_t b[3] = {7, GEV_DRIVE_MODE, 255}; sendEv(b, 3);
        snprintf(toast, sizeof toast, "GAUGES: NEXT"); toastUntil = t + 1200;
        break;
      }
      default: break;                                                       // multi-taps outside the card: nothing (3.0.4.0)
    }
  }

  Link l = linkState(t);
  int g = displayGear(l);
  if (t - lastImu >= 20) { lastImu = t; imuStep(l, g, t); }
  gpsStep(t); sprintStep(l, t); nightStep(); heatStep(); v2Step(l, g, t); climStep(l, g, t); tmStep(t); dmStep(t); bootGuardStep(t);
  { static uint32_t lastGs = 0; if (gs.on && t - lastGs >= 100) { lastGs = t; gsFeed(t, l == L_OK, hubRpm, hubKph); } }

  if (t - lastFrame >= 12) {                                   // as fast as the changes can be sent, capped near 80 fps
    static bool wasInfo = false;
    float dtScale = min(4.0f, (t - lastFrame) / 40.0f);        // the RPM easing was tuned at 25 fps
    lastFrame = t;
    float target = l == L_OK ? (float)hubRpm : 0.0f;
    shownRpm += (target - shownRpm) * min(1.0f, 0.35f * dtScale);
    if (fabsf(target - shownRpm) < 5) shownRpm = target;
    statFrames++; if (l != L_OK) statNotOk++;
#ifdef SIM
    // bench demo: start-up -> run 7 s -> shutdown -> next start-up (follows cfg.boot, so "take turns" shows 2, 3, 2, ...)
    static uint32_t demoMark = 0; static uint8_t demoPhase = 0;   // 0 boot, 1 run, 2 shutdown, 3 dark
    if (demoMark == 0) { demoMark = t; }
    if (!demoOn || dmN) { demoPhase = 1; demoMark = t; }
    else if (demoPhase == 0 && animId == ANIM_NONE) { demoPhase = 1; demoMark = t; }
    else if (demoPhase == 1 && t - demoMark > 45000 && !beforeMs(t, infoUntil)) { demoPhase = 2; startShutdown(); }
    else if (demoPhase == 2 && animId == ANIM_NONE) { demoPhase = 3; demoMark = t; }
    else if (demoPhase == 3 && t - demoMark > 900) { demoPhase = 0; startBoot(); }
#else
    // car: the link was live and is gone = maybe the key was turned off (only seen if the knob still has power).
    // 3.0.2.0: 1.5 s of no link used to be enough, so a Bluetooth / OBD hiccup at speed played the shutdown
    // and then the 6 s start-up: ~9 s with no gear or shift light while driving. Now the shutdown needs BOTH the link gone
    // for 6 s AND the last known speed 0 (or no speed known for 10 s). Speed comes from the car link while it is live, and
    // from the head unit's or the knob's own GPS while it is not, so a drop on the move keeps the face up. If the link comes
    // back while the screen is dark or a start-up / shutdown is playing and the car is MOVING, the face comes straight back.
    static bool wasLive = false, prevOk = false; static uint32_t lostAt = 0, speedAt = 0; static int lastKph = -1;
    if (!dmN) {                                                 // a filming demo plays its own start-up / shutdown
    bool okNow = l == L_OK;
    int spd = okNow ? (int)hubKph : -1;
    if (spd < 0) { GpsView gv = gpsView(); if (gv.fix) spd = gv.kph > 8 ? (int)gv.kph : 0; }   // GPS: under 8 km/h is noise
    if (spd >= 0) { lastKph = spd; speedAt = t; }
    if (okNow) {
      bool booting = animId != ANIM_NONE && !offPreview && (animId >= ANIM_SHUTDOWN || animId == lastBoot);
      if (!prevOk && hubKph > 0 && (screenOff || booting)) {    // back on the move: no animation
        animId = ANIM_NONE; screenOff = false; needFull = true;
        Serial.println("link back while moving: straight to the face");
      } else if (screenOff) startBoot();
      wasLive = true; lostAt = 0;
    } else if (wasLive && animId == ANIM_NONE && !screenOff) {
      if (!lostAt) lostAt = t;
      bool parked = lastKph <= 0 || ageMs(speedAt) > 10000;
      if ((int32_t)(t - lostAt) >= 6000 && parked) { wasLive = false; startShutdown(); }
    }
    prevOk = okNow;
    }
#endif
    if (themePending) {                                         // Car Home chose a scheme
      themePending = false;
      applyTheme({themeBytes[0], themeBytes[1], themeBytes[2]}, {themeBytes[3], themeBytes[4], themeBytes[5]});   // remembered as CUSTOM if not a preset
    }
    static bool toastOn = false;
    if (themeChanged) { themeChanged = false; needFull = true; }
    if (toastOn && !beforeMs(t, toastUntil)) { toastOn = false; needFull = true; }
    brightStep();
    uint32_t f0 = micros();
    bool info = animId == ANIM_NONE && beforeMs(t, infoUntil);
    if (wasInfo && !info) needFull = true;
    wasInfo = info;
    warnShowing = (warnBits & ~warnDismissed) && animId == ANIM_NONE && calStep < 0 && otaState == OTA_IDLE && !screenOff;
    navDismissCheck();
    { bool want = !warnShowing && cfg.layout != 6 && navPopupWanted() && animId == ANIM_NONE && calStep < 0 && otaState == OTA_IDLE && !screenOff && heatLevel < 2;
      if (want != navPopupShowing) { navPopupShowing = want; needFull = true; } }
    if (navDirty) { navDirty = false; if (cfg.layout == 6 || navPopupShowing) needFull = true; }
    bool menuShowing = beforeMs(t, menuUntil) && animId == ANIM_NONE && otaState == OTA_IDLE && calStep < 0 && !gs.on && !choiceOpen;
    bool choiceShowing = choiceOpen && animId == ANIM_NONE && otaState == OTA_IDLE;
    { static bool was = false; bool is = menuShowing || choiceShowing || gs.on; if (was && !is) needFull = true; was = is; }
    if (rotOn) renderRotate();
    else if (otaState != OTA_IDLE) renderOta();
    else if (calStep >= 0) renderCal();
    else if (dmCardShowing()) dmRenderCard();
    else if (animId != ANIM_NONE) renderAnim();
    else if (gs.on) renderGs(l, t);
    else if (choiceShowing) renderChoice();
    else if (menuShowing) renderMenu(l, t);
    else if (warnShowing) renderWarn();
    else if (navPopupShowing) renderNav(true);
    else if (tmInfoShowing()) renderTmInfo();
    else if (info) renderInfo(l);
    else render(l, g);
    { static bool wasTm = false; bool is = tmInfoShowing(); if (wasTm && !is) needFull = true; wasTm = is; }
    if (dmN) { toastForget(); dmOverlay(); }                   // filming demo: its name tag instead of toasts
    else if (beforeMs(t, toastUntil) && animId == ANIM_NONE && calStep < 0 && otaState == OTA_IDLE && !warnShowing && !navPopupShowing && !tmInfoShowing() && !menuShowing && !choiceShowing && !gs.on) { toastOn = true; drawToast(toast); }
    else toastForget();
    presentDirty();
    usFrame += micros() - f0; nTimed++;
  }
}
