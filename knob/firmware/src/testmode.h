// ---- Wi-Fi TEST MODE -----------------------------------------
// Included by main.cpp just before v2Step(): it uses main.cpp's statics directly.
//
// Turn on: hold 3 s (parked menu card), then TRIPLE-tap  |  Car Home control [8, 1]  |  serial 'K'.
// The knob then makes its own Wi-Fi network "DASHKNOB TEST" (password = the 8-character code on the screen) and, if a home
// network was saved from the page, joins that too. Page: http://192.168.4.1 (or http://dashknob.local / the home IP).
// Every /api call needs ?k=<code>. The page asks for it once and remembers it.
//
// Safety: only while stopped (refused and switched off as soon as Car Home or the knob's GPS sees the car moving); off
// after 15 min without a page request; never in the SIM bench build or the SOLO (sold) build.
//
// What the page can do: fake car data that the knob HOLDS (sliders), a looping drive simulation, faces, colours,
// start-up / shutdown previews, fake directions, warnings, night + head-unit brightness, gear calibration,
// a live copy of the screen (/api/shot.bmp), saving the home Wi-Fi, and installing knob firmware (/api/update).

// fake directions, shared with the serial 'N' bench key. step 0 = end, 1..3 = 1.0 MI / 800 FT / 100 FT to a right turn
static void fakeNav(int step) {
  portENTER_CRITICAL(&navMux);
  if (step == 0) navActive = false;
  else {
    memset(navArrow, 0, 512);
    for (int y = 8; y < 56; y++) for (int x = 26; x < 38; x++) if (y > 24) navArrow[y * 8 + (x >> 3)] |= 0x80 >> (x & 7);   // stem
    for (int y = 14; y < 34; y++) for (int x = 26; x < 54; x++) if (y >= 18 && y < 30 && x < 46) navArrow[y * 8 + (x >> 3)] |= 0x80 >> (x & 7);
    for (int i = 0; i < 16; i++) for (int y = 24 - i; y <= 24 + i; y++) { int x = 60 - i; if (x >= 0 && y >= 0 && y < 64) navArrow[y * 8 + (x >> 3)] |= 0x80 >> (x & 7); }
    navActive = true; navArrowId = step; navMeters = step == 1 ? 1600 : step == 2 ? 250 : 40;
    strcpy(navDist, step == 1 ? "1.0 MI" : step == 2 ? "800 FT" : "100 FT"); strcpy(navStreet, "MAIN ST");
  }
  navAt = millis(); navDirty = true;
  portEXIT_CRITICAL(&navMux);
}

// The car is moving: Car Home's live speed in the last 3 s (the standalone build: its own OBD adapter's), or the knob's GPS.
// Test mode and the filming demos (demo.h) refuse to start, and stop, on it.
static bool carMoving() {
  uint32_t t = millis();
  return (realAt && (int32_t)(t - realAt) < 3000 && realKph > 0) || (gpsFix && gpsKph > 8);
}
static void dmStop(const char *why);                            // demo.h

#if defined(SIM) || defined(SOLO)
#define NO_TESTMODE
#endif

#ifdef NO_TESTMODE
static inline void tmStep(uint32_t) {}
static inline bool tmToggle() { return false; }
static inline void tmStart() {}
static inline void tmStop(const char *) {}
static inline bool tmInfoShowing() { return false; }
static inline void tmHideInfo() {}
static inline void renderTmInfo() {}
static inline bool tmIsOn() { return false; }
static inline void tmStatusSerial() {}
static inline void tmInit() {}
static inline void tmLoopEnter() {}
static inline void tmLoopLeave() {}
#else
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>

static bool tmOn = false, tmSim = false;
static uint32_t tmLastUse = 0, tmInfoUntil = 0, tmSimT0 = 0;
static const uint32_t TM_IDLE_MS = 15UL * 60 * 1000;
static const char *TM_SSID = "DASHKNOB TEST";
static char tmCode[9] = "";
static WebServer *tmSrv = nullptr;
static int tmRpm = 800, tmKph = 0, tmGear = 7, tmCool = 90, tmVolt = 141; static bool tmLive = true;
static bool tmOffReq = false;
// The web server runs in its OWN task on core 0 (start-ups were laggy while testing from the phone:
// serving a 108 KB live picture from loop() stalled the drawing). loop() holds tmLock for each of its passes; every
// handler that touches knob state takes it too, so the two never run at the same time. The picture is copied under the
// lock (a few ms) and sent from the copy without it.
static SemaphoreHandle_t tmLock = nullptr;
static volatile int tmWaiting = 0;
static volatile bool tmWant = false, tmUp = false;               // server wanted (loop) / running (task)
static char tmHomeSsid[33] = "", tmHomePass[65] = "";
static uint8_t *tmShotBuf = nullptr;
struct TmGuard { TmGuard() { tmWaiting = tmWaiting + 1; xSemaphoreTake(tmLock, portMAX_DELAY); tmWaiting = tmWaiting - 1; } ~TmGuard() { xSemaphoreGive(tmLock); } };                                  // /api/off: stop after the reply has gone out

static void tmMakeCode() {                                      // fixed per board, letters + digits the knob's fonts can show
  static const char A[] = "ABCDEFGHJKLMNPQRSTUVWXYZ23456789";
  uint64_t m = ESP.getEfuseMac(); uint32_t h = 2166136261u;
  for (int i = 0; i < 8; i++) { h = (h ^ (uint8_t)(m >> (8 * i))) * 16777619u; }
  for (int i = 0; i < 8; i++) { h = (h ^ (0x5A + i)) * 16777619u; tmCode[i] = A[(h >> 7) % 32]; }
  tmCode[8] = 0;
}
static bool tmMoving() { return carMoving(); }
static void tmRoutes();
static void tmStart() {
  if (tmOn) { tmInfoUntil = millis() + 20000; needFull = true; return; }
  if (safeMode) { snprintf(toast, sizeof toast, "SAFE MODE - NO WIFI"); toastUntil = millis() + 2500; return; }
  if (tmMoving()) { snprintf(toast, sizeof toast, "STOP THE CAR FIRST"); toastUntil = millis() + 2500; return; }
  if (!tmCode[0]) tmMakeCode();
  snprintf(tmHomeSsid, sizeof tmHomeSsid, "%s", prefs.getString("wssid", "").c_str());
  snprintf(tmHomePass, sizeof tmHomePass, "%s", prefs.getString("wpass", "").c_str());
  tmOn = true; tmWant = true; tmLastUse = millis(); tmInfoUntil = millis() + 20000; needFull = true;   // the web task brings the network up
  Serial.printf("\ntest mode ON: wifi '%s' code %s, home '%s'\n", TM_SSID, tmCode, tmHomeSsid);
}
static void tmStop(const char *why) {
  if (!tmOn) return;
  dmStop(nullptr);                                               // a filming demo ends with test mode (everything put back first)
  tmWant = false;                                                // the web task takes the network down
  bool wasFeed = tmFeed;
  tmOn = false; tmFeed = false; tmSim = false; tmInfoUntil = 0; needFull = true;
  if (wasFeed) { hubLive = false; hubRpm = 0; hubKph = 0; }
  snprintf(toast, sizeof toast, "%s", why); toastUntil = millis() + 2500;
  Serial.printf("\ntest mode OFF (%s)\n", why);
}
static bool tmToggle() { if (tmOn) tmStop("TEST MODE OFF"); else tmStart(); return true; }
static bool tmInfoShowing() { return tmOn && tmInfoUntil && (int32_t)(millis() - tmInfoUntil) < 0; }
static void tmHideInfo() { tmInfoUntil = 0; needFull = true; }
static bool tmIsOn() { return tmOn; }
static void tmStatusSerial() {
  Serial.printf("\ntest mode %s code %s home %s ip %s feed %d sim %d\n", tmOn ? "on" : "off", tmCode, prefs.getString("wssid", "-").c_str(),
                WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "-", (int)tmFeed, (int)tmSim);
}

static void renderTmInfo() {
  static char last[48] = "";
  char ip[20] = "";
  if (WiFi.status() == WL_CONNECTED) snprintf(ip, sizeof ip, "%s", WiFi.localIP().toString().c_str());
  char key[48]; snprintf(key, sizeof key, "%s|%s", tmCode, ip);
  if (!needFull && !strcmp(key, last)) return;
  needFull = false; strcpy(last, key); clearAll();
  for (int k = 0; k < 4; k++) gfx->drawCircle(CX, CY, 228 - k, pack(C_PRI));
  drawText(F_MONO, "TEST MODE", CX, 110, C_PRI, 2);
  drawText(F_LABEL, "JOIN WIFI", CX, 160, C_MUTED, 4);
  drawText(F_MONO, TM_SSID, CX, 200, C_WHITE, 1);
  drawText(F_LABEL, "CODE", CX, 245, C_MUTED, 4);
  drawText(F_MONO, tmCode, CX, 285, C_SEC, 3);
  drawText(F_LABEL, "OPEN 192.168.4.1", CX, 330, C_WHITE, 3);
  if (ip[0]) { char b[32]; snprintf(b, sizeof b, "HOME %s", ip); drawText(F_LABEL, b, CX, 362, C_WHITE, 3); }
  drawText(F_LABEL, "TAP TO HIDE", CX, 410, C_MUTED, 4);
}

// ---- drive simulation: one 62 s loop ----
static void tmSimStep(uint32_t t) {
  static uint32_t last = 0; if (t - last < 100) return; last = t;
  static const float RATIO[6] = {115.0f, 62.0f, 42.5f, 33.4f, 27.2f, 22.1f};   // rpm per km/h, rough
  static int lastG = 0, navStep = -1; static uint32_t shiftAt = 0;
  uint32_t c = (t - tmSimT0) % 62000;
  tmLive = true; tmVolt = 141 + (int)(2 * sinf(t / 2300.0f)); tmCool = 90;
  int want = 0;                                                  // directions wanted at this point of the loop
  if (c < 4000) { tmRpm = 820; tmKph = 0; tmGear = 7; lastG = 0; }                    // idle in neutral
  else if (c < 24000) {                                          // flat-out launch through the gears (0-60 in ~7 s)
    float kph = 210 * (1 - expf(-(float)(c - 4000) / 12000.0f));
    int g = 1; while (g < 6 && kph * RATIO[g - 1] > 6500) g++;
    if (g != lastG) { lastG = g; shiftAt = t; }
    tmKph = (int)kph;
    if (t - shiftAt < 300 && g > 1) { tmRpm = 3000; tmGear = 0; } else { tmRpm = max(900, (int)(kph * RATIO[g - 1])); tmGear = g; }
  } else if (c < 30000) {                                        // coast down, clutch in
    float k0 = 210 * (1 - expf(-20000 / 12000.0f)); float kph = k0 + (80 - k0) * (c - 24000) / 6000.0f;
    tmKph = (int)kph; tmRpm = 1100; tmGear = 0;
  } else if (c < 46000) {                                        // cruise in 4th with directions counting down
    tmKph = 80; tmRpm = (int)(80 * RATIO[3]); tmGear = 4;
    want = c < 35000 ? 1 : c < 40000 ? 2 : c < 45000 ? 3 : 0;
  } else if (c < 59000) {                                        // parked, idling, engine getting hot -> warning
    tmKph = 0; tmRpm = 850; tmGear = 7;
    tmCool = min(114, 95 + (int)((c - 46000) / 400));
  } else { tmKph = 0; tmRpm = 820; tmGear = 7; tmCool = 90; }     // cooled again -> warning clears
  if (want != navStep) { navStep = want; fakeNav(want); }
}

// ---- web ----
static bool tmAuth() {
  tmLastUse = millis();
  if (tmSrv->arg("k") == tmCode) return true;
  tmSrv->send(403, "application/json", "{\"err\":\"code\"}");
  return false;
}
static int tmArgI(const char *n, int lo, int hi, int def) { if (!tmSrv->hasArg(n)) return def; long v = tmSrv->arg(n).toInt(); return v < lo ? lo : v > hi ? hi : (int)v; }
static void tmOk() { tmSrv->send(200, "application/json", "{\"ok\":1}"); }
static bool dmRequest(int n);                                    // demo.h
// A page control that changes knob state first ends a running filming demo (which puts everything back), so the change lands
// on the driver's own state, not on the demo's.
static bool tmCtl() { if (!tmAuth()) return false; if (dmN) { TmGuard g_; dmStop("DEMO STOPPED"); } return true; }
static const char *LINK_NAME[] = {"pair", "wait-hub", "no-data", "no-obd", "ok"};

static void tmState() {
  String s; s.reserve(900);
  { TmGuard g_;
  uint32_t t = millis(); Link l = linkState(t); int g = displayGear(l);
  char b[700];
  snprintf(b, sizeof b, "{\"fw\":\"%d.%d.%d.%d\",\"feed\":%d,\"sim\":%d,\"left\":%lu,\"link\":\"%s\",\"face\":%d,\"boot\":%d,\"rpm\":%d,\"kph\":%d,\"gear\":%d,"
           "\"cool\":%d,\"volt\":%d,\"live\":%d,\"warn\":%d,\"cal\":%d,\"calOk\":%d,\"night\":%d,\"bright\":%d,\"chip\":%.1f,\"home\":\"%s\",\"homeIp\":\"%s\",\"reset\":\"%s\",\"safe\":%d,\"demo\":%d,\"clim\":[%d,%d,%d],\"climOn\":[%d,%d,%d],\"faces\":[",
           FW_VER[0], FW_VER[1], FW_VER[2], FW_VER[3], (int)tmFeed, (int)tmSim, (unsigned long)((TM_IDLE_MS - min(TM_IDLE_MS, (uint32_t)max((int32_t)0, (int32_t)(t - tmLastUse)))) / 60000), LINK_NAME[l], cfg.layout, cfg.boot,
           hubRpm, hubKph, g, hubCoolC, hubVolt10, (int)hubLive, warnBits, calStep, (int)mReady, (int)isNight, hubBright, chipC,
           prefs.getString("wssid", "").c_str(), WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "", resetName(bootWhy), (int)safeMode, (int)dmN, climAge(0), climAge(1), climAge(2), climOn[0], climOn[1], climOn[2]);
  s += b;
  for (int i = 0; i < FACES; i++) { s += i ? ",\"" : "\""; s += FACE_NAME[i]; s += "\""; }
  s += "]}";
  }
  tmSrv->send(200, "application/json", s);
}

static void tmShot() {                                         // the framebuffer as a 16-bit BMP (top-down), ?half=1 = 233 x 233
  int s = tmSrv->hasArg("half") ? 2 : 1, w = W / s, h = H / s;
  uint32_t row = (uint32_t)w * 2, pad = (4 - row % 4) % 4, rowP = row + pad, off = 14 + 40 + 12, size = off + rowP * h;
  uint8_t hd[66] = {0};
  auto u32 = [&](int at, uint32_t v) { hd[at] = v; hd[at + 1] = v >> 8; hd[at + 2] = v >> 16; hd[at + 3] = v >> 24; };
  hd[0] = 'B'; hd[1] = 'M'; u32(2, size); u32(10, off);
  u32(14, 40); u32(18, w); u32(22, (uint32_t)(-h)); hd[26] = 1; hd[28] = 16; u32(30, 3); u32(34, rowP * h); u32(38, 2835); u32(42, 2835);
  u32(54, 0xF800); u32(58, 0x07E0); u32(62, 0x001F);
  if (!tmShotBuf) tmShotBuf = (uint8_t *)ps_malloc((size_t)(W * 2 + 4) * H);
  if (!tmShotBuf) { tmSrv->send(500, "text/plain", "no memory"); return; }
  { TmGuard g_;                                                  // copy only: a few ms, the screen keeps drawing
    uint8_t *o = tmShotBuf;
    for (int y = 0; y < h; y++) {
      const uint16_t *src = FB + (size_t)(y * s) * W;
      for (int x = 0; x < w; x++) { uint16_t p = src[x * s]; *o++ = p; *o++ = p >> 8; }
      for (uint32_t k = 0; k < pad; k++) *o++ = 0;
    }
  }
  tmSrv->setContentLength(size);
  tmSrv->send(200, "image/bmp", "");
  tmSrv->sendContent((const char *)hd, 66);
  for (uint32_t o = 0, all = rowP * h; o < all; o += 8192) tmSrv->sendContent((const char *)tmShotBuf + o, min((uint32_t)8192, all - o));
}

// ---- firmware upload from the page (/api/update) ----
// 3.0.2.0: the upload CLAIMS the update machinery (otaState = OTA_WIFI) for its whole length, so a Bluetooth
// update from Car Home cannot start at the same time, and loop() shows the "WIFI UPDATE" screen with the kilobytes received.
// Everything here runs in the web task; tmLock is taken only for the short state changes, never across the flash erase,
// esp_ota_end or the marker scan (those take ~1 s and used to freeze the screen). A watchdog in tmTask() gives up after
// 10 s without data (phone walked away, page closed): the half image is thrown away and the knob carries on as before.
static uint32_t tmUpGot = 0, tmUpAt = 0; static bool tmUpErr = false, tmUpClaimed = false, tmUpOpen = false;
// 3.0.3.0: the USB / first-flash file is a FULL flash image (bootloader at 0, partition table at 0x8000, app at
// 0x10000). Written into an app slot it fails late or worse, so it is refused from its first bytes: an app image carries the
// app description magic 0xABCD5432 at offset 0x20 (a bootloader does not), and a partition table entry (0xAA 0x50, type, a sane
// offset) at offset 0x8000 of the upload is a full image whatever came first. The reason goes back to the phone page and onto the knob.
static const char *TM_USB_FILE = "THIS IS THE USB FILE - USE THE WIFI-INSTALL FILE";
static const char *tmUpWhy = nullptr;
static bool tmLooksFull(const uint8_t *b, size_t n, uint32_t at) {   // this chunk = bytes at .. at+n-1 of the upload
  static uint8_t pt[12];                                          // first partition entry: AA 50, type, subtype, offset u32 LE, size u32 LE
  if (at == 0 && n >= 0x24) {
    uint32_t magic = b[0x20] | b[0x21] << 8 | b[0x22] << 16 | (uint32_t)b[0x23] << 24;
    if (b[0] == 0xE9 && magic != 0xABCD5432u) return true;        // an ESP image, but not an app: the bootloader of a full image
  }
  for (uint32_t off = 0x8000; off < 0x800C; off++) if (off >= at && off < at + n) pt[off - 0x8000] = b[off - at];
  if (0x800B >= at && 0x800B < at + n) {                          // the 12 bytes are complete: a real table entry, not chance
    uint32_t po = pt[4] | pt[5] << 8 | pt[6] << 16 | (uint32_t)pt[7] << 24;
    return pt[0] == 0xAA && pt[1] == 0x50 && pt[2] <= 1 && po >= 0x9000 && po < 0x1000000 && (po & 0xFFF) == 0;
  }
  return false;
}
static esp_ota_handle_t tmUpH = 0; static const esp_partition_t *tmUpPart = nullptr;
static void tmUpRelease(const char *msg) {                      // web task: drop the claim, say why on the knob
  if (tmUpOpen) { esp_ota_abort(tmUpH); tmUpOpen = false; }
  tmUpErr = true;
  if (!tmUpClaimed) return;
  tmUpClaimed = false;
  TmGuard g_;
  if (otaState == OTA_WIFI) { otaState = OTA_IDLE; otaGot = 0; }
  needFull = true;
  if (msg) { snprintf(toast, sizeof toast, "%s", msg); toastUntil = millis() + 2500; } else toastUntil = 0;
}
static void tmUpload() {
  HTTPUpload &u = tmSrv->upload();
  if (u.status == UPLOAD_FILE_START) {
    tmUpGot = 0; tmUpOpen = false; tmUpClaimed = false; tmUpWhy = nullptr;
    tmUpErr = tmSrv->arg("k") != tmCode || tmMoving();
    if (tmUpErr) return;
    { TmGuard g_;                                                // check-and-claim while loop() is between passes
      if (otaState != OTA_IDLE || calStep >= 0) tmUpErr = true;
      else { otaState = OTA_WIFI; otaGot = 0; otaTarget = 0; tmUpClaimed = true; needFull = true; }
    }
    if (tmUpErr) return;
    vTaskDelay(pdMS_TO_TICKS(200));                              // let loop() draw "WIFI UPDATE": the erase below freezes the screen
    const esp_partition_t *run = esp_ota_get_running_partition();
    tmUpPart = esp_partition_find_first(ESP_PARTITION_TYPE_APP, run->subtype == ESP_PARTITION_SUBTYPE_APP_OTA_0 ? ESP_PARTITION_SUBTYPE_APP_OTA_1 : ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
    if (!tmUpPart || esp_ota_begin(tmUpPart, OTA_SIZE_UNKNOWN, &tmUpH) != ESP_OK) { tmUpRelease("UPDATE FAILED"); return; }
    tmUpOpen = true; tmUpAt = millis();
  } else if (u.status == UPLOAD_FILE_WRITE) {
    if (tmUpErr || !tmUpOpen) return;
    if (!tmWant) { tmUpRelease("UPDATE STOPPED"); return; }        // test mode switched off (car moving) mid-upload
    if (tmLooksFull(u.buf, u.currentSize, tmUpGot)) { Serial.println("\nwifi update: full USB image refused"); tmUpWhy = TM_USB_FILE; tmUpRelease("USB FILE - NOT FOR WIFI"); return; }
    if (tmUpGot + u.currentSize > 0x200000u || esp_ota_write(tmUpH, u.buf, u.currentSize) != ESP_OK) { tmUpRelease("UPDATE FAILED"); return; }
    tmUpGot += u.currentSize; otaGot = tmUpGot; tmUpAt = tmLastUse = millis();
  } else if (u.status == UPLOAD_FILE_ABORTED) tmUpRelease("UPDATE STOPPED");
}
static void tmUpWatch() {                                       // tmTask, between requests
  if (tmUpClaimed && ageMs(tmUpAt) > 10000) { Serial.println("\nwifi update: no data for 10 s, dropped"); tmUpRelease("UPDATE STOPPED"); }
}
static void tmUploadDone() {
  if (tmUpErr || !tmUpOpen || tmUpGot < 65536 || !tmWant) {
    tmUpRelease(tmUpClaimed ? "UPDATE FAILED" : nullptr);
    char r[96]; snprintf(r, sizeof r, "{\"err\":\"%s\"}", tmUpWhy ? tmUpWhy : "refused or failed");
    tmSrv->send(400, "application/json", r); return;
  }
  tmUpOpen = false;
  if (esp_ota_end(tmUpH) != ESP_OK) { tmUpRelease("UPDATE FAILED"); tmSrv->send(400, "application/json", "{\"err\":\"image invalid\"}"); return; }
  otaPart = tmUpPart; otaSize = tmUpGot; otaTarget = 0;         // same marker rule as the Bluetooth update (safe: we own otaState)
  if (!otaHasMarker()) { tmUpRelease("NOT KNOB FIRMWARE"); tmSrv->send(400, "application/json", "{\"err\":\"not a knob firmware\"}"); return; }
  otaMarkTrial(tmUpPart);                                       // undone by itself if it crashes twice before 20 s (bootGuard)
  if (esp_ota_set_boot_partition(tmUpPart) != ESP_OK) { otaClearTrial(); tmUpRelease("UPDATE FAILED"); tmSrv->send(500, "application/json", "{\"err\":\"boot slot\"}"); return; }
  { TmGuard g_; otaState = OTA_DONE; }
  tmSrv->send(200, "application/json", "{\"ok\":1,\"restart\":1}");
  Serial.println("\nwifi update OK, restarting");
  delay(500); esp_restart();
}

#include "testpage.h"

static void tmRoutes() {
  WebServer &S = *tmSrv;
  S.on("/", [] { tmLastUse = millis(); tmSrv->send_P(200, "text/html", TM_PAGE); });
  S.on("/api/state", [] { if (tmAuth()) tmState(); });
  S.on("/api/shot.bmp", [] { if (tmAuth()) tmShot(); });
  // Small handlers (3.0.2.0): check the code first (no lock), change knob state inside the TmGuard scope, and send the
  // reply only AFTER the lock is released, so a slow phone never holds up the screen. Arguments are read before the lock.
  S.on("/api/set", [] {                                          // fake car data, held until changed or turned off
    if (!tmCtl()) return;
    { TmGuard g_;
      tmSim = false; tmFeed = true;
      tmRpm = tmArgI("rpm", 0, 9000, tmRpm); tmKph = tmArgI("kph", 0, 255, tmKph); tmGear = tmArgI("gear", 0, 7, tmGear);
      tmCool = tmArgI("cool", -40, 150, tmCool); tmVolt = tmArgI("volt", 0, 255, tmVolt); tmLive = tmArgI("live", 0, 1, tmLive); }
    tmOk();
  });
  S.on("/api/feed", [] { if (!tmCtl()) return; bool on = tmArgI("on", 0, 1, 0); { TmGuard g_; tmFeed = on; if (!on) { tmSim = false; hubLive = false; hubRpm = 0; hubKph = 0; } } tmOk(); });
  S.on("/api/sim", [] { if (!tmCtl()) return; bool on = tmArgI("on", 0, 1, 1); { TmGuard g_; tmSim = on; if (tmSim) { tmFeed = true; tmSimT0 = millis(); } else fakeNav(0); } tmOk(); });
  S.on("/api/face", [] { if (!tmCtl()) return; { TmGuard g_; int n = tmArgI("n", 0, FACES - 1, cfg.layout); if (faceOk(n)) { cfg.layout = n; saveCfg(); needFull = true; } } tmOk(); });
  S.on("/api/theme", [] {
    if (!tmCtl()) return;
    bool next = tmSrv->hasArg("next"), pick = tmSrv->hasArg("pri") && tmSrv->hasArg("sec");
    uint32_t p = pick ? strtoul(tmSrv->arg("pri").c_str(), nullptr, 16) : 0, q = pick ? strtoul(tmSrv->arg("sec").c_str(), nullptr, 16) : 0;
    { TmGuard g_;
      if (next) nextPreset();
      else if (pick) applyTheme({(uint8_t)(p >> 16), (uint8_t)(p >> 8), (uint8_t)p}, {(uint8_t)(q >> 16), (uint8_t)(q >> 8), (uint8_t)q}); }
    tmOk();
  });
  S.on("/api/anim", [] {                                         // same numbers as Car Home's preview (control 7) + 7 = rev sweep
    if (!tmCtl()) return;
    static const uint8_t P[] = {0, ANIM_BOOT_ORBIT, ANIM_BOOT_CHECK, ANIM_BOOT_WARP, ANIM_SHUTDOWN, ANIM_OFF_PARK, ANIM_OFF_WARP, ANIM_BOOT_SWEEP};
    int n = tmArgI("n", 1, 7, 1);
    { TmGuard g_; if (calStep < 0 && otaState == OTA_IDLE) { startAnim(P[n]); if (n >= 4 && n <= 6) offPreview = true; } }
    tmOk();
  });
  S.on("/api/boot", [] { if (!tmCtl()) return; { TmGuard g_; cfg.boot = tmArgI("n", 1, BOOT_WARP_ONLY, cfg.boot); saveCfg(); } tmOk(); });
  S.on("/api/nav", [] { if (!tmCtl()) return; int st = tmArgI("step", 0, 3, 0); { TmGuard g_; fakeNav(st); } tmOk(); });
  S.on("/api/warn", [] {                                         // sets the fake values; the knob shows it after the usual 5 s
    if (!tmCtl()) return;
    String w = tmSrv->arg("w");
    { TmGuard g_;
      tmSim = false; tmFeed = true; tmLive = true; if (tmRpm < 600) tmRpm = 800;
      if (w == "hot") tmCool = 112; else if (w == "low") tmVolt = 115; else if (w == "high") tmVolt = 156; else { tmCool = 90; tmVolt = 141; warnDismissed = 0; } }
    tmOk();
  });
  S.on("/api/night", [] { if (!tmCtl()) return; bool on = tmArgI("on", 0, 1, 0); { TmGuard g_; forceNight = on; } tmOk(); });
  S.on("/api/bright", [] { if (!tmCtl()) return; int n = tmArgI("n", 0, 255, 0); { TmGuard g_; hubBright = n; } tmOk(); });
  S.on("/api/cal", [] { if (!tmCtl()) return; bool cancel = tmSrv->hasArg("cancel"); { TmGuard g_; if (cancel) { if (calStep >= 0) calCancel("CAL CANCELLED"); } else if (calStep < 0 && otaState == OTA_IDLE) calStart(); } tmOk(); });
  S.on("/api/wifi", [] {                                         // home network: NVS + Wi-Fi only, no knob screen state, so no lock
    if (!tmAuth()) return;
    if (tmSrv->hasArg("forget")) { prefs.remove("wssid"); prefs.remove("wpass"); WiFi.disconnect(false); }
    else if (tmSrv->arg("ssid").length()) { prefs.putString("wssid", tmSrv->arg("ssid")); prefs.putString("wpass", tmSrv->arg("pass")); snprintf(tmHomeSsid, sizeof tmHomeSsid, "%s", tmSrv->arg("ssid").c_str()); WiFi.mode(WIFI_AP_STA); WiFi.begin(tmSrv->arg("ssid").c_str(), tmSrv->arg("pass").c_str()); }
    tmOk();
  });
  S.on("/api/demo", [] {                                         // filming demos: n=1 film run, 2 screen tour, 0 stop
    if (!tmAuth()) return;
    int n = tmArgI("n", 0, 2, 0); bool ok;
    { TmGuard g_; ok = dmRequest(n); }
    tmSrv->send(ok ? 200 : 409, "application/json", ok ? "{\"ok\":1}" : "{\"err\":\"not now - stopped, parked and no other screen open?\"}");
  });
  S.on("/api/off", [] { if (!tmAuth()) return; { TmGuard g_; tmOffReq = true; } tmOk(); });   // loop() stops test mode on its next pass, after this reply
  S.on("/api/update", HTTP_POST, tmUploadDone, tmUpload);
  S.onNotFound([] { tmSrv->send(404, "text/plain", "not found"); });
}

static void tmStep(uint32_t t) {
  // (3.0.4.0: the parked menu is a card now, menuItems() in main.cpp; the alternating hint toast that lived here is gone)
  if (!tmOn) return;
  if (tmOffReq) { tmOffReq = false; tmStop("TEST MODE OFF"); return; }
  if (tmMoving()) { tmStop("TEST OFF - MOVING"); return; }
  if ((int32_t)(t - tmLastUse) > (int32_t)TM_IDLE_MS) { tmStop("TEST MODE OFF"); return; }   // signed: tmLastUse can be newer than t
  if (tmSim) tmSimStep(t);
  if (tmFeed) {
    hubLive = tmLive; hubRpm = tmLive ? tmRpm : 0; hubKph = tmLive ? tmKph : 0;
    hubGear = tmGear; hubGearValid = tmLive && tmGear >= 1 && tmGear <= 7;
    hubCoolC = tmCool; hubVolt10 = tmVolt;
    lastFrameMs = t; everFrame = true;
  }
}

static void tmNetUp() {
  WiFi.persistent(false);
  WiFi.setHostname("dashknob");
  WiFi.mode(WIFI_AP_STA);                                       // ALWAYS keep the station side: the climate link (ESP-NOW) sends on it (AP-only cuts the link)
  WiFi.softAP(TM_SSID, tmCode, 6, 0, 2);
  if (tmHomeSsid[0]) WiFi.begin(tmHomeSsid, tmHomePass);
  MDNS.begin("dashknob"); MDNS.addService("http", "tcp", 80);
  if (!tmSrv) { tmSrv = new WebServer(80); tmRoutes(); }
  tmSrv->begin();
}
static void tmNetDown() {
  tmSrv->stop(); MDNS.end();
  WiFi.softAPdisconnect(true); WiFi.disconnect(false); WiFi.mode(WIFI_STA);   // radio stays on for the climate link
  esp_wifi_set_channel(TCLINK_CHANNEL, WIFI_SECOND_CHAN_NONE);
}
static void tmTask(void *) {
  for (;;) {
    if (tmWant && !tmUp) { tmNetUp(); tmUp = true; }
    else if (!tmWant && tmUp) { if (tmUpClaimed) tmUpRelease("UPDATE STOPPED"); tmNetDown(); tmUp = false; }
    if (tmUp) { tmSrv->handleClient(); tmUpWatch(); }
    vTaskDelay(pdMS_TO_TICKS(tmUp ? 2 : 50));
  }
}
static void tmInit() {
  tmLock = xSemaphoreCreateMutex();
  if (!safeMode) xTaskCreatePinnedToCore(tmTask, "webtest", 8192, nullptr, 1, nullptr, 0);   // safe mode: no Wi-Fi at all
}
static void tmLoopEnter() { xSemaphoreTake(tmLock, portMAX_DELAY); }
static void tmLoopLeave() { xSemaphoreGive(tmLock); if (tmWaiting) vTaskDelay(1); }   // let a waiting page request in
#endif
