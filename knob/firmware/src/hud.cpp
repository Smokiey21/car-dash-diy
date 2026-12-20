// HEAD-UP DISPLAY test firmware, env "hud": runs on a spare 1.75" knob board lying face-up on the dash under
// HUD film on the windshield. It only LISTENS on the cabin link (lib/tclink/tclink.h): HUB packets from the shift knob
// (speed, gear, warnings, night) and NAV packets (Google Maps arrow, distance, street, from Car Home via the knob).
// Shows: speed (MPH) + gear, the next turn, warnings. No shift indicators.
// BOOT button: short press = next picture flip (the reflection flips the picture; pick the one that reads right),
//              hold 1 s   = demo on/off (fake speed + turn, for a windshield test with no knob nearby).
// Install: Chrome esptool-js, FULL image at 0x0 (the knob's Wi-Fi updater refuses this firmware on purpose: no knob marker).
// Back to a knob: flash the knob FULL image the same way.
#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "Arduino_GFX_Library.h"
#include "pin_config.h"
#include "fonts.h"
#include "tclink.h"

static const char *HUD_VER = "1.2.0";   // 12-19 ("the head up display isn't changing themes"): accents follow the knob's colour scheme (TcHubPkt pri). 1.1.0:   // 12-19 (driver, first car test): bigger text (3 sizes), choose what shows, turn the picture to any angle, all settable from the head unit (TcHudPkt)
Arduino_DataBus *bus = new Arduino_ESP32QSPI(LCD_CS, LCD_SCLK, LCD_SDIO0, LCD_SDIO1, LCD_SDIO2, LCD_SDIO3);
Arduino_CO5300 *panel = new Arduino_CO5300(bus, LCD_RESET, 0, LCD_WIDTH, LCD_HEIGHT, 6, 0, 0, 0);
Arduino_Canvas *gfx = new Arduino_Canvas(LCD_WIDTH, LCD_HEIGHT, panel);
static const int W = LCD_WIDTH, H = LCD_HEIGHT, CX = W / 2, CY = H / 2;
static uint16_t *FB = nullptr;
static Preferences prefs;

struct RGB { uint8_t r, g, b; };
static const RGB C_WHITE = {255, 255, 255}, C_DIM = {150, 156, 164}, C_CYAN = {60, 220, 255}, C_WARN = {255, 70, 40};
static inline uint16_t pack(RGB c) { return ((c.r & 0xF8) << 8) | ((c.g & 0xFC) << 3) | (c.b >> 3); }

// ---- text (same 4-bit fonts as the knob) ----
static inline void blendTo(uint16_t *p, RGB c, uint32_t a) {
  if (a >= 250) { *p = pack(c); return; }
  uint16_t d = *p;
  uint32_t dr = (d >> 8) & 0xF8, dg = (d >> 3) & 0xFC, db = (d << 3) & 0xF8;
  RGB m = {(uint8_t)(dr + (((int)c.r - (int)dr) * (int)a >> 8)), (uint8_t)(dg + (((int)c.g - (int)dg) * (int)a >> 8)), (uint8_t)(db + (((int)c.b - (int)db) * (int)a >> 8))};
  *p = pack(m);
}
static const Glyph *findGlyph(const Font &f, uint8_t ch) {
  if (ch >= 'a' && ch <= 'z') ch -= 32;                         // fonts are capitals only
  for (uint8_t i = 0; i < f.n; i++) if (f.g[i].ch == ch) return &f.g[i];
  return nullptr;
}
static int textWidth(const Font &f, const char *s, int sp) {
  int w = 0; for (const char *p = s; *p; p++) { const Glyph *g = findGlyph(f, (uint8_t)*p); if (g) w += g->adv + sp; }
  return w > 0 ? w - sp : 0;
}
static void drawGlyph(const Font &f, const Glyph *g, int x, int y, RGB col) {
  if (!g || !g->w) return;
  const uint8_t *d = f.data + g->off;
  int stride = (g->w + 1) / 2, gx = x + g->xo, gy = y + g->yo;
  for (int row = 0; row < g->h; row++) {
    int py = gy + row; if ((unsigned)py >= (unsigned)H) continue;
    const uint8_t *r = d + row * stride;
    for (int cx = 0; cx < g->w; cx++) {
      int px = gx + cx; if ((unsigned)px >= (unsigned)W) continue;
      uint8_t b = r[cx >> 1]; uint8_t a4 = (cx & 1) ? (b & 0x0F) : (b >> 4);
      if (a4) blendTo(FB + py * W + px, col, a4 * 17);
    }
  }
}
static void drawText(const Font &f, const char *s, int xc, int yBase, RGB col, int sp = 0) {
  int x = xc - textWidth(f, s, sp) / 2;
  for (const char *p = s; *p; p++) { const Glyph *g = findGlyph(f, (uint8_t)*p); if (!g) continue; drawGlyph(f, g, x, yBase, col); x += g->adv + sp; }
}
// ---- 1.1.0: scaled text (the fonts are bitmaps; bigger sizes are drawn by smooth up-scaling) ----
static void drawGlyphS(const Font &f, const Glyph *g, float x, float y, RGB col, float k) {
  if (!g || !g->w) return;
  if (k > 0.99f && k < 1.01f) { drawGlyph(f, g, (int)lroundf(x), (int)lroundf(y), col); return; }
  const uint8_t *d = f.data + g->off; int stride = (g->w + 1) / 2;
  auto at = [&](int cx, int cy) -> int { if (cx < 0 || cy < 0 || cx >= g->w || cy >= g->h) return 0; uint8_t b = d[cy * stride + (cx >> 1)]; return (cx & 1) ? (b & 0x0F) : (b >> 4); };
  float gx = x + g->xo * k, gy = y + g->yo * k; int dw = (int)ceilf(g->w * k), dh = (int)ceilf(g->h * k);
  for (int row = 0; row < dh; row++) {
    int py = (int)lroundf(gy) + row; if ((unsigned)py >= (unsigned)H) continue;
    float sy = (row + 0.5f) / k - 0.5f; int y0 = (int)floorf(sy); float fy = sy - y0;
    for (int cx = 0; cx < dw; cx++) {
      int px = (int)lroundf(gx) + cx; if ((unsigned)px >= (unsigned)W) continue;
      float sx = (cx + 0.5f) / k - 0.5f; int x0 = (int)floorf(sx); float fx = sx - x0;
      float a = at(x0, y0) * (1 - fx) * (1 - fy) + at(x0 + 1, y0) * fx * (1 - fy) + at(x0, y0 + 1) * (1 - fx) * fy + at(x0 + 1, y0 + 1) * fx * fy;
      int a8 = (int)(a * 17 + 0.5f); if (a8 > 0) blendTo(FB + py * W + px, col, a8 > 255 ? 255 : a8);
    }
  }
}
static float textWidthS(const Font &f, const char *s, int sp, float k) { return textWidth(f, s, sp) * k; }
static void drawTextS(const Font &f, const char *s, float xc, float yBase, RGB col, int sp, float k) {
  float x = xc - textWidthS(f, s, sp, k) / 2;
  for (const char *p = s; *p; p++) { const Glyph *g = findGlyph(f, (uint8_t)*p); if (!g) continue; drawGlyphS(f, g, x, yBase, col, k); x += (g->adv + sp) * k; }
}
// room across the round glass for a line whose ink runs from yTop to yBottom (10 px clear of the edge)
static float roomAt(float yTop, float yBot) {
  float a = fabsf(yTop - CY), b = fabsf(yBot - CY), m = a > b ? a : b, r = W / 2 - 10;
  return m >= r ? 0 : 2 * sqrtf(r * r - m * m);
}
// widest text that fits a chord of the round screen at this line; drops to the small font, then cuts letters
static void fitLine(const char *s, int yBase, RGB col) {
  int dy = abs(yBase - 12 - CY), room = dy < 215 ? 2 * (int)sqrtf(215.f * 215.f - dy * dy) : 0;
  if (textWidth(F_LABEL_L, s, 2) <= room) { drawText(F_LABEL_L, s, CX, yBase, col, 2); return; }
  char b[40]; strncpy(b, s, sizeof b - 1); b[sizeof b - 1] = 0;
  while (strlen(b) > 1 && textWidth(F_LABEL, b, 1) > room) b[strlen(b) - 1] = 0;
  drawText(F_LABEL, b, CX, yBase, col, 1);
}

// ---- settings (1.1.0): saved on the HUD; changed from the head unit (TcHudPkt) or the BOOT button (flip) ----
static uint8_t cfgShow = HUD_SPEED | HUD_GEAR | HUD_NAV, cfgSize = 1, cfgBright = 0; static int16_t cfgRot = 0;
static uint8_t flipMode = 1;   // 0 none, 1 top-bottom, 2 left-right, 3 both (= turned 180)
static const char *FLIP_NAME[4] = {"NO FLIP", "FLIP TOP-BOTTOM", "FLIP LEFT-RIGHT", "TURNED 180"};
static const char *SIZE_NAME[3] = {"NORMAL", "LARGE", "EXTRA LARGE"};
static const float SIZE_K[3] = {1.0f, 1.5f, 2.2f};
static uint8_t lastCfg[TC_HUD_CFG_LEN]; static bool lastCfgHave = false;        // the last settings packet applied
static volatile bool cfgNew = false; static uint8_t cfgRx[TC_HUD_CFG_LEN];

// ---- link ----
static volatile uint32_t hubAt = 0, navPktAt = 0;
static volatile bool carLink = false, night = false; static volatile uint8_t kph = 0, warn = 0; static volatile int8_t gear = -1;
static volatile uint16_t rpm = 0; static volatile int16_t coolC = -100;
static RGB accent = {60, 220, 255};                              // 1.2.0: the colour scheme's first colour, from the knob's packet (the old fixed cyan until one arrives)
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t arrow[512], arrowAsm[512]; static uint8_t arrowId = 0, asmId = 0, asmMask = 0;
static bool navOn = false; static char navDist[13] = "", navStreet[33] = "";
static volatile bool dirty = true;
static uint8_t chan = TCLINK_CHANNEL;

static void onRecv(const esp_now_recv_info_t *, const uint8_t *d, int n) {
  if (n == (int)sizeof(TcHubPkt) && !memcmp(d, "TCK1", 4)) {
    const TcHubPkt *p = (const TcHubPkt *)d;
    portENTER_CRITICAL(&mux);
    hubAt = millis(); carLink = p->link; night = p->night; kph = p->kph; gear = p->gear; warn = p->warn; rpm = p->rpm; coolC = p->coolC;
    if (p->pri[0] | p->pri[1] | p->pri[2]) { accent.r = p->pri[0]; accent.g = p->pri[1]; accent.b = p->pri[2]; }
    portEXIT_CRITICAL(&mux);
    dirty = true;
  } else if (n == (int)sizeof(TcHudPkt) && !memcmp(d, "TCD1", 4)) {
    portENTER_CRITICAL(&mux);
    memcpy(cfgRx, d + 5, TC_HUD_CFG_LEN); cfgNew = true;
    portEXIT_CRITICAL(&mux);
  } else if (n == (int)sizeof(TcNavPkt) && !memcmp(d, "TCN1", 4)) {
    const TcNavPkt *p = (const TcNavPkt *)d;
    portENTER_CRITICAL(&mux);
    navPktAt = millis(); navOn = p->active;
    memcpy(navDist, p->dist, sizeof navDist); navDist[sizeof navDist - 1] = 0;
    memcpy(navStreet, p->street, sizeof navStreet); navStreet[sizeof navStreet - 1] = 0;
    if (!p->active || !p->arrowId) arrowId = 0;
    else if (p->chunk < 4) {
      if (p->arrowId != asmId) { asmId = p->arrowId; asmMask = 0; }
      memcpy(arrowAsm + p->chunk * 128, p->data, 128); asmMask |= 1 << p->chunk;
      if (asmMask == 0x0F && arrowId != asmId) { memcpy(arrow, arrowAsm, 512); arrowId = asmId; }
    }
    portEXIT_CRITICAL(&mux);
    dirty = true;
  }
}
static void linkInit() {
  WiFi.mode(WIFI_STA); WiFi.disconnect(false);
  esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("esp-now init failed"); return; }
  esp_now_register_recv_cb(onRecv);
}
static void linkStep(uint32_t t) {                                // knob silent for 3 s: step through channels 1-13
  static uint32_t lastHop = 0;
  if (hubAt && t - hubAt < 3000) return;
  if (t - lastHop < 450) return;
  lastHop = t; chan = chan % 13 + 1; esp_wifi_set_channel(chan, WIFI_SECOND_CHAN_NONE);
}

static uint32_t toastUntil = 0; static char toast[24] = "";
// A settings packet from the head unit: applied (and saved) only when it differs from the last one applied.
static void cfgStep(uint32_t t) {
  if (!cfgNew) return;
  uint8_t c[TC_HUD_CFG_LEN];
  portENTER_CRITICAL(&mux); memcpy(c, cfgRx, sizeof c); cfgNew = false; portEXIT_CRITICAL(&mux);
  if (lastCfgHave && !memcmp(c, lastCfg, sizeof c)) return;
  memcpy(lastCfg, c, sizeof c); lastCfgHave = true; prefs.putBytes("lastcfg", lastCfg, sizeof lastCfg);
  cfgShow = c[0] & 31; cfgSize = c[1] > 2 ? 2 : c[1];
  if (c[2] <= 3) flipMode = c[2];
  int r = (int16_t)(c[3] | (c[4] << 8)); cfgRot = (int16_t)(((r % 360) + 360) % 360);
  cfgBright = c[5] > 100 ? 100 : c[5];
  prefs.putUChar("show", cfgShow); prefs.putUChar("size", cfgSize); prefs.putUChar("flip", flipMode); prefs.putUShort("rot", (uint16_t)cfgRot); prefs.putUChar("bright", cfgBright);
  snprintf(toast, sizeof toast, "SETTINGS SAVED"); toastUntil = t + 2000; dirty = true;
  Serial.printf("settings from the head unit: show %d size %d flip %d rot %d bright %d\n", cfgShow, cfgSize, flipMode, cfgRot, cfgBright);
}

// ---- picture flip + turn: the windshield reflection flips the picture; the driver picks what reads right ----
static void applyFlip() {
  if (flipMode & 1) for (int y = 0; y < H / 2; y++) {
    uint16_t *a = FB + y * W, *b = FB + (H - 1 - y) * W;
    for (int x = 0; x < W; x++) { uint16_t s = a[x]; a[x] = b[x]; b[x] = s; }
  }
  if (flipMode & 2) for (int y = 0; y < H; y++) {
    uint16_t *r = FB + y * W;
    for (int x = 0; x < W / 2; x++) { uint16_t s = r[x]; r[x] = r[W - 1 - x]; r[W - 1 - x] = s; }
  }
}
static uint16_t *ROTBUF = nullptr;
static void present() {                                           // FB upright (already flipped) -> the panel, turned by cfgRot
  if (!cfgRot || !ROTBUF) { gfx->flush(); return; }
  float a = cfgRot * 0.0174533f; int32_t rc = lroundf(cosf(a) * 65536), rs = lroundf(sinf(a) * 65536);
  for (int oy = 0; oy < H; oy++) {
    int dy = oy - CY; int32_t ux = -rc * CX + rs * dy + CX * 65536 + 32768, uy = rs * CX + rc * dy + CY * 65536 + 32768;
    uint16_t *o = ROTBUF + oy * W;
    for (int ox = 0; ox < W; ox++, ux += rc, uy -= rs) { int x = ux >> 16, y = uy >> 16; o[ox] = ((unsigned)x < (unsigned)W && (unsigned)y < (unsigned)H) ? FB[y * W + x] : 0; }
  }
  panel->draw16bitRGBBitmap(0, 0, ROTBUF, W, H);
}

// ---- demo (no knob needed): speed sweeps, a right turn counting down ----
static bool demo = false;
static void demoArrow(uint8_t *a) {                               // simple right-turn arrow, 64 x 64, 1 bit
  memset(a, 0, 512);
  auto set = [&](int x, int y) { if (x >= 0 && x < 64 && y >= 0 && y < 64) a[y * 8 + (x >> 3)] |= 0x80 >> (x & 7); };
  for (int y = 24; y < 62; y++) for (int x = 14; x < 26; x++) set(x, y);           // stem up
  for (int y = 18; y < 30; y++) for (int x = 14; x < 44; x++) set(x, y);           // across to the right
  for (int y = 6; y < 42; y++) { int hw = 18 - abs(y - 24); for (int x = 44; x < 44 + hw; x++) set(x, y); }   // head
}

// ---- drawing ----
// 1.1.0: the picture is a stack of rows (directions, speed + gear, rpm / coolant, warning). Every row is drawn at the
// chosen size; if the stack is taller than the glass, or a row wider than the glass at its height, it is scaled down to
// fit. So fewer things shown = bigger numbers.
static void render(uint32_t t) {
  bool lk, nt, nav; uint8_t sp, wb; int8_t g; char dist[13], street[33]; uint8_t aid; static uint8_t arr[512]; uint16_t rp; int16_t cc;
  portENTER_CRITICAL(&mux);
  lk = hubAt && t - hubAt < 3000; nt = night; sp = kph; wb = warn; g = gear; rp = rpm; cc = coolC;
  nav = navOn && navPktAt && t - navPktAt < 4000; strcpy(dist, navDist); strcpy(street, navStreet); aid = arrowId; if (aid) memcpy(arr, arrow, 512);
  bool carData = carLink;
  portEXIT_CRITICAL(&mux);
  if (demo) {
    lk = true; carData = true; nt = false; wb = 0; g = 4; nav = true; aid = 1; demoArrow(arr); rp = 2850; cc = 88;
    float ph = (t % 20000) / 20000.f; sp = (uint8_t)(52 + 52 * sinf(ph * 6.283f) * 0.5f + 26);
    int ft = 1500 - (int)((t / 200) % 30) * 50; snprintf(dist, sizeof dist, "%d FT", ft); strcpy(street, "MAIN ST");
  }
  int base = nt && !demo ? 90 : 255; if (cfgBright) base = base * cfgBright / 100;
  panel->setBrightness(base < 8 ? 8 : base);
  memset(FB, 0, (size_t)W * H * 2);
  if (!lk) { drawText(F_LABEL_L, "NO KNOB LINK", CX, CY - 10, C_DIM, 2); char b[16]; snprintf(b, sizeof b, "CH %d", chan); drawText(F_LABEL, b, CX, CY + 24, C_DIM, 2); }
  else {
    bool rNav = nav && (cfgShow & HUD_NAV), rSpeed = (cfgShow & (HUD_SPEED | HUD_GEAR)) != 0, rExtra = carData && (cfgShow & (HUD_RPM | HUD_COOLANT)), rWarn = wb != 0;
    char spd[8] = "", extra[28] = ""; const char *gtxt = nullptr;
    static const char *GN[9] = {"N", "1", "2", "3", "4", "5", "6", "-", "R"};
    if (carData && (cfgShow & HUD_SPEED)) snprintf(spd, sizeof spd, "%d", (int)lroundf(sp * 0.621371f));
    if (carData && (cfgShow & HUD_GEAR) && g >= 0 && g <= 8) gtxt = GN[g];
    if (rExtra) {
      char a[12] = "", c[12] = "";
      if (cfgShow & HUD_RPM) snprintf(a, sizeof a, "%d RPM", (rp + 25) / 50 * 50);
      if ((cfgShow & HUD_COOLANT) && cc > -100) snprintf(c, sizeof c, "%d°", (int)lroundf(cc * 1.8f + 32));
      snprintf(extra, sizeof extra, "%s%s%s", a, a[0] && c[0] ? "  " : "", c);
      if (!extra[0]) rExtra = false;
    }
    // Row heights at size 1 (ink only) and the gaps between rows. With directions on screen, bigger sizes drop the street
    // name (large) and shrink the arrow (extra large) so the speed gets the room: the glass is round, so the wide speed row
    // must sit near the middle, and the stack hangs from the top edge instead of being centred.
    bool street2 = cfgSize == 0; float arrowS = cfgSize == 2 ? 1.2f : 2.0f;
    const float H_NAV = 64 * arrowS + 10 + 28 + (street2 ? 8 + 28 : 0), H_SPEED = 104 + 12 + 17, H_LINE = 28, GAP = 16;
    float k = SIZE_K[cfgSize > 2 ? 2 : cfgSize];
    int rows = (rNav ? 1 : 0) + (rSpeed ? 1 : 0) + (rExtra ? 1 : 0) + (rWarn ? 1 : 0);
    float small = (rExtra ? H_LINE + GAP : 0) + (rWarn ? H_LINE + GAP : 0);
    float main = (rNav ? H_NAV : 0) + (rSpeed ? H_SPEED : 0) + (rNav && rSpeed ? GAP : 0);
    float total = main + small - (main == 0 && small > 0 ? GAP : 0);
    float y;
    if (rNav) { float maxMain = 365, maxAll = 425; if (main * k > maxMain) k = maxMain / main; if (total * k > maxAll) k = maxAll / total; y = 18; }
    else { const float MAX_H = rows > 1 ? 380 : 330; if (total * k > MAX_H) k = MAX_H / total; y = CY - total * k / 2; }
    // the biggest scale (up to k) at which a row w1 x h1 fits across the round glass, centred on the line yc
    auto fitRow = [&](float w1, float h1, float yc) { float kk = k; for (int i = 0; i < 8 && w1 > 0; i++) { float room = roomAt(yc - h1 * kk / 2, yc + h1 * kk / 2); if (w1 * kk <= room) break; float nk = room / w1; kk = nk < kk * 0.97f ? (nk > kk * 0.8f ? nk : kk * 0.8f) : kk * 0.97f; } return kk; };
    if (rNav) {
      float top = y;
      if (aid) {
        float S = arrowS * k, x0 = CX - 32 * S; uint16_t c = pack(accent);
        for (int py = 0; py < (int)(64 * S); py++) for (int px = 0; px < (int)(64 * S); px++) {
          int ax = (int)(px / S), ay = (int)(py / S);
          if (arr[ay * 8 + (ax >> 3)] & (0x80 >> (ax & 7))) { int X = (int)x0 + px, Y = (int)top + py; if ((unsigned)X < (unsigned)W && (unsigned)Y < (unsigned)H) FB[Y * W + X] = c; }
        }
      }
      float yd = top + (64 * arrowS + 10 + 28) * k, kd = fitRow(textWidth(F_LABEL_L, dist, 2), 28, yd - 14 * k);
      drawTextS(F_LABEL_L, dist, CX, yd - 14 * k + 14 * kd, C_WHITE, 2, kd);
      if (street2) {
        float ys = yd + (8 + 28) * k; char sb[33]; strncpy(sb, street, sizeof sb - 1); sb[sizeof sb - 1] = 0;
        float room = roomAt(ys - 28 * k, ys);
        while (strlen(sb) > 1 && textWidth(F_LABEL_L, sb, 2) * k > room) sb[strlen(sb) - 1] = 0;
        drawTextS(F_LABEL_L, sb, CX, ys, C_DIM, 2, k);
      }
      y += (H_NAV + GAP) * k;
    }
    if (rSpeed) {
      float yc = y + H_SPEED * k / 2;
      if (!carData) { float kk = fitRow(textWidth(F_LABEL_L, "NO CAR DATA", 2), 28, yc); drawTextS(F_LABEL_L, "NO CAR DATA", CX, yc + 14 * kk, C_DIM, 2, kk); }
      else if (!spd[0] && gtxt) { float kk = fitRow(textWidth(F_GEAR, gtxt, 0), 128, yc) * (H_SPEED / 128.0f); drawTextS(F_GEAR, gtxt, CX, yc + 64 * kk, accent, 0, kk); }
      else if (spd[0]) {
        float wS = textWidth(F_NUM, spd, 2), wG = gtxt ? textWidth(F_MED, gtxt, 0) : 0, gap = gtxt ? 34 : 0;
        float kk = fitRow(wS + gap + wG, H_SPEED, yc);
        float left = CX - (wS + gap + wG) * kk / 2, yb = yc - H_SPEED * kk / 2 + 104 * kk;
        drawTextS(F_NUM, spd, left + wS * kk / 2, yb, C_WHITE, 2, kk);
        drawTextS(F_LABEL, "MPH", left + wS * kk / 2, yb + 29 * kk, C_DIM, 3, kk);
        if (gtxt) drawTextS(F_MED, gtxt, left + (wS + gap) * kk + wG * kk / 2, yb - 24 * kk, accent, 0, kk);
      }
      y += (H_SPEED + GAP) * k;
    }
    if (rExtra) { float yc = y + H_LINE * k / 2, kk = fitRow(textWidth(F_LABEL_L, extra, 2), 28, yc); drawTextS(F_LABEL_L, extra, CX, yc + 14 * kk, C_DIM, 2, kk); y += (H_LINE + GAP) * k; }
    if (rWarn) { const char *w = (wb & 1) ? "ENGINE HOT" : (wb & 2) ? "LOW VOLTAGE" : "HIGH VOLTAGE"; float yc = y + H_LINE * k / 2, kk = fitRow(textWidth(F_LABEL_L, w, 2), 28, yc); drawTextS(F_LABEL_L, w, CX, yc + 14 * kk, C_WARN, 2, kk); }
    if (!rNav && !rSpeed && !rExtra && !rWarn) drawText(F_LABEL, "NOTHING CHOSEN TO SHOW", CX, CY + 6, C_DIM, 1);
  }
  if (t < toastUntil) { gfx->fillRect(60, 404, W - 120, 34, 0); fitLine(toast, 430, accent); }
  applyFlip();
  present();
}

void setup() {
  Serial.begin(115200);
  pinMode(0, INPUT_PULLUP);
  prefs.begin("hud", false);
  flipMode = prefs.getUChar("flip", 1) & 3;
  cfgShow = prefs.getUChar("show", HUD_SPEED | HUD_GEAR | HUD_NAV) & 31; cfgSize = prefs.getUChar("size", 1); if (cfgSize > 2) cfgSize = 2;
  cfgRot = (int16_t)prefs.getUShort("rot", 0); cfgRot = (int16_t)(((cfgRot % 360) + 360) % 360); cfgBright = prefs.getUChar("bright", 0);
  lastCfgHave = prefs.getBytes("lastcfg", lastCfg, sizeof lastCfg) == sizeof lastCfg;
  if (!gfx->begin(80000000)) Serial.println("display init failed");
  FB = gfx->getFramebuffer();
  ROTBUF = (uint16_t *)ps_malloc((size_t)W * H * 2);
  panel->setBrightness(255);
  linkInit();
  snprintf(toast, sizeof toast, "HUD %s", HUD_VER); toastUntil = millis() + 2500;
  Serial.printf("HUD firmware %s, flip %s, size %s, show %d, turned %d\n", HUD_VER, FLIP_NAME[flipMode], SIZE_NAME[cfgSize], cfgShow, cfgRot);
}

void loop() {
  uint32_t t = millis();
  static uint32_t downAt = 0; static bool held = false;
  bool down = digitalRead(0) == LOW;
  if (down && !downAt) { downAt = t; held = false; }
  if (down && downAt && !held && t - downAt >= 1000) { held = true; demo = !demo; snprintf(toast, sizeof toast, demo ? "DEMO ON" : "DEMO OFF"); toastUntil = t + 2000; }
  if (!down && downAt) {
    if (!held && t - downAt > 30) { flipMode = (flipMode + 1) & 3; prefs.putUChar("flip", flipMode); snprintf(toast, sizeof toast, "%s", FLIP_NAME[flipMode]); toastUntil = t + 2000; }
    downAt = 0;
  }
  linkStep(t); cfgStep(t);
  static uint32_t lastDraw = 0;
  if (t - lastDraw >= 100 && (dirty || demo || t < toastUntil + 150 || t - lastDraw >= 1000)) { lastDraw = t; dirty = false; render(t); }
  delay(5);
}
