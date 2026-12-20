// ---- link to the climate-knob screens (lib/tclink/tclink.h), ----------------------------------------------
// Included by main.cpp before testmode.h. The knob is the hub: 5 HUB packets a second (colours, its own brightness,
// night, warnings, car data); climate screens answer with their centre-button state. Wi-Fi radio stays in station mode
// (not connected to anything) on channel 6 so ESP-NOW works; Wi-Fi test mode adds its access point on top.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "tclink.h"

static const uint8_t TC_BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static bool climOk = false, climTried = false;
// (the boot guard / SAFE MODE that used to live here moved to main.cpp in 3.0.2.0: it has to run first thing in setup())
static volatile uint32_t climSeen[3] = {0, 0, 0};                // last packet from fan / mode / temperature screen
static volatile uint8_t climOn[3] = {0, 0, 0};
static volatile int8_t climEvRole = -1; static volatile uint8_t climEvOn = 0;   // a centre button was pressed (loop shows it)
static uint32_t climPktsIn = 0, climPktsOut = 0;
// 3.0.3.0: the label fonts have '/' now, so the temperature knob's centre is "A/C" again (3.0.2.0 spelled it out).
static const char *CLIM_NAME[3] = {"REAR DEFROST", "RECIRC", "A/C"};

// 3.0.8.0: gauge box touches (TCG1). Each touch arrives 3 times with one pressId per gauge; loop() acts once.
static volatile uint8_t gEvQ[8][2]; static volatile uint8_t gEvHead = 0, gEvTail = 0;
static volatile uint32_t gaugeSeen[3] = {0, 0, 0}; static volatile uint8_t gaugeFw[3] = {0, 0, 0};
static void gaugeRecv(const uint8_t *d) {
  const TcGaugePkt *p = (const TcGaugePkt *)d; uint8_t pos = p->pos < 3 ? p->pos : 3;
  static int16_t lastId[4] = {-1, -1, -1, -1}; static uint32_t lastAt[4] = {0, 0, 0, 0};
  uint32_t now = millis();
  if (pos < 3) { gaugeSeen[pos] = now; gaugeFw[pos] = p->fw; }
  if (p->event == GEV_HELLO) return;
  if (lastId[pos] == p->pressId && now - lastAt[pos] < 2000) return;   // a repeat of a touch already queued
  lastId[pos] = p->pressId; lastAt[pos] = now;
  uint8_t nx = (gEvHead + 1) & 7; if (nx == gEvTail) return;          // queue full: drop
  gEvQ[gEvHead][0] = p->event; gEvQ[gEvHead][1] = p->arg; gEvHead = nx;
}
static void climRecv(const esp_now_recv_info_t *, const uint8_t *d, int n) {
  if (n == (int)sizeof(TcGaugePkt) && !memcmp(d, "TCG1", 4)) { gaugeRecv(d); return; }
  // 9 bytes = climate build 4+ (has pressId: each press arrives 3 times, counted once); 8 bytes = build 3 (no repeats)
  if ((n != (int)sizeof(TcClimPkt) && n != (int)sizeof(TcClimPkt) - 1) || memcmp(d, "TCC1", 4)) return;
  const TcClimPkt *p = (const TcClimPkt *)d;
  if (p->role > 2) return;
  static int16_t lastPress[3] = {-1, -1, -1};
  uint32_t now = millis();
  if (climSeen[p->role] && now - climSeen[p->role] > 5000) lastPress[p->role] = -1;   // screen restarted: its count starts again
  climSeen[p->role] = now; climOn[p->role] = p->on; climPktsIn++;
  if (p->event == 1) {
    bool hasId = n == (int)sizeof(TcClimPkt);
    if (hasId && lastPress[p->role] == p->pressId) return;     // a repeat of a press already shown
    if (hasId) lastPress[p->role] = p->pressId;
    climEvOn = p->on; climEvRole = p->role;
  }
}
static void climInit() {
  WiFi.mode(WIFI_STA); WiFi.disconnect(false);
  esp_wifi_set_channel(TCLINK_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("climate link: esp-now init failed"); return; }
  esp_now_register_recv_cb(climRecv);
  esp_now_peer_info_t pi = {}; memcpy(pi.peer_addr, TC_BCAST, 6); pi.channel = 0; pi.ifidx = WIFI_IF_STA;
  climOk = esp_now_add_peer(&pi) == ESP_OK;
}
static void climStep(Link l, int g, uint32_t t) {
  if (!climTried && !safeMode && t > 6000) { climTried = true; climInit(); Serial.printf("climate link %s\n", climOk ? "up" : "FAILED"); }   // after the start-up, not during it
  if (!climOk) return;
  static uint32_t last = 0; static uint8_t seq = 0;
  if (t - last >= 200) {
    last = t;
    bool live = l == L_OK;
    TcHubPkt p = {{'T', 'C', 'K', '1'}, seq++, {C_PRI.r, C_PRI.g, C_PRI.b}, {C_SEC.r, C_SEC.g, C_SEC.b}, (uint8_t)curBright, (uint8_t)isNight, warnBits,
                  (uint8_t)live, (uint16_t)(live ? hubRpm : 0), (uint8_t)(live ? hubKph : 0), (int8_t)g, (int16_t)hubCoolC, (uint8_t)hubVolt10};
    if (esp_now_send(TC_BCAST, (const uint8_t *)&p, sizeof p) == ESP_OK) climPktsOut++;
    // 3.0.6.0: turn-by-turn for the head-up display (tclink.h TcNavPkt)
    static uint8_t navChunk = 0;
    bool nf = navFresh();
    if (nf || seq % 5 == 0) {
      TcNavPkt q = {}; memcpy(q.magic, "TCN1", 4); q.active = nf; q.meters = 0xFFFF;
      if (nf) {
        portENTER_CRITICAL(&navMux);
        q.arrowId = navArrowId; q.meters = navMeters; memcpy(q.dist, navDist, sizeof q.dist); memcpy(q.street, navStreet, sizeof q.street);
        if (q.arrowId) memcpy(q.data, navArrow + navChunk * 128, 128);
        portEXIT_CRITICAL(&navMux);
        q.dist[sizeof q.dist - 1] = 0; q.street[sizeof q.street - 1] = 0;
        q.chunk = navChunk; navChunk = (navChunk + 1) & 3;
      }
      esp_now_send(TC_BCAST, (const uint8_t *)&q, sizeof q);
    }
  }
  // ---- 3.0.8.0 gauge box: car info 1 Hz, music on change / 2 s, motion 10 Hz, pairing beacon 2 s, touches -> Car Home
  static uint32_t lastCar = 0, lastMus = 0, lastMot = 0, lastPair = 0; static uint8_t carSeq = 0; static uint16_t peakMilli = 0;
  if (t - lastCar >= 1000 && infoCarAt && t - infoCarAt < 5000) {
    lastCar = t; TcCarPkt q; memcpy(q.magic, "TCF1", 4); q.seq = carSeq++;
    portENTER_CRITICAL(&infoMux); memcpy((uint8_t *)&q + 5, infoCar, sizeof infoCar); portEXIT_CRITICAL(&infoMux);
    if (spResult) q.sprintMs = (uint16_t)min(spResult, (uint32_t)65535);           // the knob times 0-60 itself (more often)
    if (spBest) q.sprintBestMs = (uint16_t)min(spBest, (uint32_t)65535);
    q.sprintArmed = spState == SP_READY;
    esp_now_send(TC_BCAST, (const uint8_t *)&q, sizeof q);
  }
  static uint32_t lastHud = 0; static uint8_t hudSeq = 0;            // 3.0.10.0: head-up display settings, every 2 s once Car Home has sent them
  if (infoHudHave && t - lastHud >= 2000) {
    lastHud = t; TcHudPkt q; memcpy(q.magic, "TCD1", 4); q.seq = hudSeq++;
    portENTER_CRITICAL(&infoMux); memcpy((uint8_t *)&q + 5, infoHud, sizeof infoHud); portEXIT_CRITICAL(&infoMux);
    esp_now_send(TC_BCAST, (const uint8_t *)&q, sizeof q);
  }
  if (infoMusAt && t - infoMusAt < 10000 && (infoMusNew || t - lastMus >= 2000)) {
    lastMus = t; infoMusNew = false; TcMusicPkt q; memcpy(q.magic, "TCM1", 4);
    portENTER_CRITICAL(&infoMux); memcpy((uint8_t *)&q + 4, infoMus, sizeof infoMus); portEXIT_CRITICAL(&infoMux);
    esp_now_send(TC_BCAST, (const uint8_t *)&q, sizeof q);
  }
  if (t - lastMot >= 100) {
    lastMot = t; uint16_t tot = (uint16_t)min(4000.0f, sqrtf(gLat * gLat + gLon * gLon) * 1000);
    if (l == L_OK && tot > peakMilli) peakMilli = tot;
    TcMotionPkt q = {{'T', 'C', 'A', '1'}, (int16_t)(-gLat * 1000), (int16_t)(gLon * 1000), peakMilli};
    esp_now_send(TC_BCAST, (const uint8_t *)&q, sizeof q);
  }
  if (t - lastPair >= 2000) {                                    // always on: a gauge only listens to it while in PAIR
    lastPair = t; uint8_t ch = TCLINK_CHANNEL; wifi_second_chan_t sc; esp_wifi_get_channel(&ch, &sc);
    TcPairPkt q = {{'T', 'C', 'P', '1'}, ch, 0}; esp_now_send(TC_BCAST, (const uint8_t *)&q, sizeof q);
  }
  while (gEvTail != gEvHead) {
    uint8_t ev = gEvQ[gEvTail][0], arg = gEvQ[gEvTail][1]; gEvTail = (gEvTail + 1) & 7;
    if (ev == GEV_PLAY || ev == GEV_NEXT || ev == GEV_PREV) { uint8_t b[2] = {3, (uint8_t)(ev == GEV_NEXT ? 1 : ev == GEV_PREV ? 2 : 3)}; sendEv(b, 2); }
    else if (ev == GEV_PAIRED) { snprintf(toast, sizeof toast, "GAUGE PAIRED"); toastUntil = t + 1500; }
    else { uint8_t b[3] = {7, ev, arg}; sendEv(b, 3); }           // lights / drive mode / service done: Car Home acts
  }
  if (climEvRole >= 0) {                                         // show the climate button press on the knob for a moment
    int r = climEvRole; climEvRole = -1;
    // on = 255 (newer climate builds): "pressed, state unknown" - the screen cannot see the car's own indicator,
    // and the car changes some states itself (defogger timer, defrost forcing A/C), so only the name is shown, no guess.
    if (climEvOn == 255) snprintf(toast, sizeof toast, "%s", CLIM_NAME[r]);
    else snprintf(toast, sizeof toast, "%s %s", CLIM_NAME[r], climEvOn ? "ON" : "OFF");
    toastUntil = t + 1500;
  }
}
static int climAge(int r) { uint32_t s = climSeen[r]; return s ? (int)((millis() - s) / 1000) : -1; }
