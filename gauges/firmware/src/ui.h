// ui.h - every screen the GAUGE BOX draws (gauge build 1, 2026-12-11). Forked from the climate screen's ui.h (build 9):
// same drawing kit, fonts from Car Home's font files, the knob's colour scheme. The climate faces are gone.
// Pure C++ on a 466 x 466 RGB565 framebuffer (FB): tools/preview/ compiles THIS file on the PC and writes PNGs of every
// screen. main.cpp fills `ui` (what to show), calls uiDraw(), then pushes FB to the panel.
//
// Three screens in one face plate: LEFT / CENTRE (20 mm higher) / RIGHT. Each screen knows its position (ui.pos).
// A SCENE picks what all three show together:  DAILY engine | music | fuel,  SPIRITED g-force | rpm | 0-60,
// PARKED (key on, engine off) battery health | clock | cabin lights,  WARNING / START-UP / ENGINE-OFF trip = one picture
// spread over all three. Swiping left / right steps a screen through every face (FACES list); a scene change sends each
// screen back to its scene's face.
// Sizes (0.078 mm per px, read from ~70 cm): hero number F_HUGE 84 px; words the driver reads F_LABEL_L 32 px / F_WORD
// 24 px; captions F_CAP 20 px; hints F_SMALL 15 px.
#pragma once
// Start-up badge text. Must only use letters that tools/gen_fonts_gauge.py rendered into F_LOGO (BADGE there, default "DASHKNOB").
#ifndef BADGE_TEXT
#define BADGE_TEXT "DASHKNOB"
#endif
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <stdio.h>
#include "fonts_gauge.h"
#include "tclink.h"

static const int W = 466, H = 466;
static int CX = 233, CY = 233;              // drawing centre: the burn-in shift moves it by up to +-3 px (uiShift)
static const float TAU = 6.2831853f, DEG = 0.017453293f;
#define DEGS "\xB0"                         // degree sign in the fonts (code 0xB0); close the string before a hex digit

enum { POS_LEFT = 0, POS_CENTRE, POS_RIGHT, POSITIONS };
static const char *const POS_NAME[POSITIONS] = {"LEFT", "CENTRE", "RIGHT"};
enum { FC_ENGINE = 0, FC_MUSIC, FC_FUEL, FC_BATTERY, FC_TRIP, FC_CLOCK, FC_SERVICE, FC_FAULT, FC_HEALTH, FC_TIRES,
       FC_LIGHTS, FC_MODE, FC_RPM, FC_GFORCE, FC_SPRINT, FC_VITALS, FACES };
static const char *const FACE_NAME[FACES] = {"ENGINE", "MUSIC", "FUEL", "BATTERY", "TRIP", "CLOCK", "SERVICE", "FAULT CODES",
  "BATTERY HEALTH", "TIRES", "CABIN LIGHTS", "DRIVE MODE", "RPM", "G-FORCE", "0-60", "ENGINE VITALS"};
enum { SC_DAILY = 0, SC_SPIRITED, SC_PARKED, SC_WARN, SC_START, SC_KEYOFF, SCENES };
static const uint8_t SCENE_FACE[3][POSITIONS] = {{FC_ENGINE, FC_MUSIC, FC_FUEL}, {FC_GFORCE, FC_RPM, FC_SPRINT}, {FC_HEALTH, FC_CLOCK, FC_LIGHTS}};
// b8 (12-19: change all three screens at once): the drive mode from Car Home picks the set. 0 cruise, 1 spirited,
// 2 night (cruise faces, night colours), 3 trip, 4 engine. Parked (engine off) keeps its own set, SCENE_FACE[2].
static const int MODE_SETS = 5;
static const uint8_t MODE_FACE[MODE_SETS][POSITIONS] = {{FC_ENGINE, FC_MUSIC, FC_FUEL}, {FC_GFORCE, FC_RPM, FC_SPRINT}, {FC_ENGINE, FC_MUSIC, FC_FUEL},
                                                        {FC_TRIP, FC_CLOCK, FC_FUEL}, {FC_VITALS, FC_RPM, FC_BATTERY}};
static const int HIST = 48;                 // battery sparkline points / g-force trail points

struct UiState {
  uint8_t pos = POS_CENTRE;  // where this screen sits in the plate
  uint8_t face = FC_MUSIC;   // face shown in the normal scenes
  uint8_t scene = SC_DAILY;
  bool linked = false;       // knob heard in the last 3 s
  uint8_t warn = 0;          // active (not tapped away) warnings: bit0 coolant hot, bit1 volts low, bit2 volts high
  int16_t warnCool = -100; uint8_t warnVolt = 0;
  bool linkLost = false;     // warning still shown but the knob went silent
  bool hubHave = false; TcHubPkt hub = {};
  bool carHave = false; TcCarPkt car = {};
  bool musicHave = false; TcMusicPkt music = {};
  bool motionHave = false; TcMotionPkt motion = {};
  uint8_t vHist[HIST] = {}; uint8_t vHistN = 0;        // volts x10 - 100, oldest first (battery sparkline)
  int8_t gHist[HIST][2] = {}; uint8_t gHistN = 0;      // g x 100 trail (lateral, longitudinal)
  float anim = 1;            // start-up sweep progress 0..1
  bool confirm = false;      // service face: "tap again" showing
  // engine-off trip picture: numbers frozen when the engine stopped
  uint16_t offMi10 = 0xFFFF, offMpg10 = 0xFFFF, offMin = 0xFFFF;
};
static UiState ui;
// ---- colours (the shift knob's scheme) ---------------------------------------------------------------------------------
struct RGB { uint8_t r, g, b; };
static const RGB C_ORANGE = {255, 122, 26}, C_DARK = {20, 23, 27}, C_RED = {255, 52, 52}, C_BLUE = {61, 123, 255};
static RGB C_WHITE = {245, 245, 244}, C_MUTED = {110, 116, 124};
static bool nightOn = false;
static void setNight(bool n) {                                        // night palette: whites ~60 %, grey text ~75 %
  nightOn = n;
  C_WHITE = n ? RGB{147, 147, 146} : RGB{245, 245, 244};
  C_MUTED = n ? RGB{83, 87, 93} : RGB{110, 116, 124};
}
static RGB C_PRI = {25, 211, 255}, C_SEC = {255, 45, 170};          // Neon (default); the knob sends the driver's scheme
static uint16_t *FB = nullptr;
static inline uint16_t pack(uint8_t r, uint8_t g, uint8_t b) { return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3); }
static inline uint16_t pack(RGB c) { return pack(c.r, c.g, c.b); }
static inline float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }
static inline RGB mix(RGB a, RGB b, float t) { t = clamp01(t); return {(uint8_t)(a.r + (b.r - a.r) * t), (uint8_t)(a.g + (b.g - a.g) * t), (uint8_t)(a.b + (b.b - a.b) * t)}; }
static inline void blendTo(uint16_t *p, RGB c, uint32_t a) {
  if (a >= 250) { *p = pack(c); return; }
  uint16_t d = *p; uint32_t dr = (d >> 8) & 0xF8, dg = (d >> 3) & 0xFC, db = (d << 3) & 0xF8;
  *p = pack(dr + (((int)c.r - (int)dr) * (int)a >> 8), dg + (((int)c.g - (int)dg) * (int)a >> 8), db + (((int)c.b - (int)db) * (int)a >> 8));
}
static void uiClear() { memset(FB, 0, (size_t)W * H * 2); }

// ---- text --------------------------------------------------------------------------------------------------------------
static const Glyph *findGlyph(const Font &f, char ch) { for (uint8_t i = 0; i < f.n; i++) if (f.g[i].ch == (uint8_t)ch) return &f.g[i]; return nullptr; }
static int textWidth(const Font &f, const char *s, int sp = 0) { int w = 0; for (const char *p = s; *p; p++) { const Glyph *g = findGlyph(f, *p); if (g) w += g->adv + sp; } return w > 0 ? w - sp : 0; }
static void drawGlyph(const Font &f, const Glyph *g, int x, int y, RGB col, uint8_t alpha = 255) {
  if (!g || !g->w || !alpha) return;
  const uint8_t *d = f.data + g->off; int stride = (g->w + 1) / 2, gx = x + g->xo, gy = y + g->yo;
  uint32_t scale = (uint32_t)alpha * 17;
  for (int row = 0; row < g->h; row++) {
    int py = gy + row; if ((unsigned)py >= (unsigned)H) continue;
    const uint8_t *r = d + row * stride;
    for (int cx = 0; cx < g->w; cx++) { int px = gx + cx; if ((unsigned)px >= (unsigned)W) continue; uint8_t b = r[cx >> 1]; uint8_t a4 = (cx & 1) ? (b & 0x0F) : (b >> 4); if (a4) blendTo(FB + py * W + px, col, (a4 * scale) >> 8); }
  }
}
// x = centre of the text (align 0), its left edge (align 1) or its right edge (align 2); y = baseline
static void drawText(const Font &f, const char *s, int x, int yBase, RGB col, int sp = 0, uint8_t alpha = 255, int align = 0) {
  int w = textWidth(f, s, sp);
  if (align == 0) x -= w / 2; else if (align == 2) x -= w;
  for (const char *p = s; *p; p++) { const Glyph *g = findGlyph(f, *p); if (!g) continue; drawGlyph(f, g, x, yBase, col, alpha); x += g->adv + sp; }
}
// glowing text: the blurred copy in `glowCol` under the sharp copy in `ink` (the knob's numbers)
static void glowText(const Font &f, const Font &fg, const char *s, int x, int y, RGB ink, RGB glowCol, uint8_t glowA = 160, int sp = 0, uint8_t alpha = 255, int align = 0) {
  if (nightOn) glowA = glowA * 11 / 20;                                 // night: the glow dims with the ink
  drawText(fg, s, x, y, glowCol, sp, (uint8_t)(glowA * alpha / 255), align);
  drawText(f, s, x, y, ink, sp, alpha, align);
}
// a big number with a smaller unit after it, the pair centred on x (e.g. "14.1" + "V")
static void numUnit(const Font &nf, const Font &ng, const char *num, const Font &uf, const char *unit, int x, int y, RGB ink, RGB glowCol, RGB unitCol, int gap = 6) {
  int wn = textWidth(nf, num), wu = textWidth(uf, unit), x0 = x - (wn + gap + wu) / 2;
  glowText(nf, ng, num, x0, y, ink, glowCol, 170, 0, 255, 1);
  drawText(uf, unit, x0 + wn + gap, y, unitCol, 0, 255, 1);
}

// ---- anti-aliased shapes with optional glow ----------------------------------------------------------------------------
// paint(): for every pixel of the box, dist(x, y) = distance to the shape's skeleton (or a signed distance for fills with
// hw = 0); the shape is dist <= hw (1 px soft edge); glowR > 0 adds a halo fading out over glowR px at glowA.
// colAt(x, y) gives the colour (gradients).
// Optional annulus (acx, acy, rin..rout): only pixels in that ring are visited (rings and arcs skip their empty middle;
// keeps a full redraw fast on the ESP32).
template <class D, class C>
static void paint(int x0, int y0, int x1, int y1, D dist, C colAt, float hw, float alpha, float glowR = 0, float glowA = 0,
                  float acx = 0, float acy = 0, float rin = -1, float rout = 0) {
  if (x0 < 0) x0 = 0; if (y0 < 0) y0 = 0; if (x1 > W - 1) x1 = W - 1; if (y1 > H - 1) y1 = H - 1;
  float reach = hw + 0.5f + glowR;
  auto px = [&](int x, int y) {
    float d = dist((float)x, (float)y); if (d >= reach) return;
    float a = clamp01(hw + 0.5f - d) * alpha;
    if (glowR > 0 && d > hw) { float g = clamp01(1 - (d - hw) / glowR); g = g * g * glowA; if (g > a) a = g; }
    if (a > 0.004f) blendTo(FB + y * W + x, colAt((float)x, (float)y), (uint32_t)(a * 255));
  };
  for (int y = y0; y <= y1; y++) {
    if (rin < 0) { for (int x = x0; x <= x1; x++) px(x, y); continue; }
    float dy = y - acy, dy2 = dy * dy; if (dy2 > rout * rout) continue;
    float xo = sqrtf(rout * rout - dy2), xi = (rin > 0 && dy2 < rin * rin) ? sqrtf(rin * rin - dy2) : -1;
    int sa[2][2] = {{(int)floorf(acx - xo), (int)ceilf(xi < 0 ? acx + xo : acx - xi)}, {(int)floorf(acx + xi), (int)ceilf(acx + xo)}};
    for (int k = 0; k < (xi < 0 ? 1 : 2); k++) {
      int a = sa[k][0] < x0 ? x0 : sa[k][0], b = sa[k][1] > x1 ? x1 : sa[k][1];
      for (int x = a; x <= b; x++) px(x, y);
    }
  }
}
static inline float segDist(float px, float py, float x0, float y0, float x1, float y1) {
  float vx = x1 - x0, vy = y1 - y0, wx = px - x0, wy = py - y0, l2 = vx * vx + vy * vy;
  float t = l2 > 0 ? clamp01((wx * vx + wy * vy) / l2) : 0; float dx = wx - vx * t, dy = wy - vy * t; return sqrtf(dx * dx + dy * dy);
}
// stroke: line with round caps, half-width hw
static void stroke(float x0, float y0, float x1, float y1, float hw, RGB c, float alpha = 1, float glowR = 0, float glowA = 0) {
  float m = hw + glowR + 2;
  paint((int)(fminf(x0, x1) - m), (int)(fminf(y0, y1) - m), (int)(fmaxf(x0, x1) + m), (int)(fmaxf(y0, y1) + m),
        [=](float x, float y) { return segDist(x, y, x0, y0, x1, y1); }, [=](float, float) { return c; }, hw, alpha, glowR, glowA);
}
// filled disc radius r (signed distance)
static void disc(float cx, float cy, float r, RGB c, float alpha = 1, float glowR = 0, float glowA = 0) {
  float m = r + glowR + 2;
  paint((int)(cx - m), (int)(cy - m), (int)(cx + m), (int)(cy + m), [=](float x, float y) { return hypotf(x - cx, y - cy) - r; }, [=](float, float) { return c; }, 0, alpha, glowR, glowA);
}
// soft glow blob: full alpha inside r0, fading to 0 at r1 (the knob's glowDot)
static void glowDot(float cx, float cy, float r0, float r1, RGB c, uint8_t alpha = 255) {
  float a = alpha / 255.0f;
  paint((int)(cx - r1 - 1), (int)(cy - r1 - 1), (int)(cx + r1 + 1), (int)(cy + r1 + 1), [=](float x, float y) { return hypotf(x - cx, y - cy) - r0; }, [=](float, float) { return c; }, 0, a, r1 - r0, a);
}
// circle outline, half-width hw
static void ring(float cx, float cy, float r, float hw, RGB c, float alpha = 1, float glowR = 0, float glowA = 0) {
  float m = r + hw + glowR + 2;
  paint((int)(cx - m), (int)(cy - m), (int)(cx + m), (int)(cy + m), [=](float x, float y) { return fabsf(hypotf(x - cx, y - cy) - r); }, [=](float, float) { return c; }, hw, alpha, glowR, glowA,
        cx, cy, fmaxf(0, r - hw - glowR - 1.5f), r + hw + glowR + 1.5f);
}
// pill (capsule) outline: the segment (x0,y0)-(x1,y1) widened by rad; fill = true fills it instead
static void pill(float x0, float y0, float x1, float y1, float rad, float hw, RGB c, float alpha = 1, bool fill = false, float glowR = 0, float glowA = 0) {
  float m = rad + hw + glowR + 2;
  paint((int)(fminf(x0, x1) - m), (int)(fminf(y0, y1) - m), (int)(fmaxf(x0, x1) + m), (int)(fmaxf(y0, y1) + m),
        [=](float x, float y) { float d = segDist(x, y, x0, y0, x1, y1) - rad; return fill ? d : fabsf(d); }, [=](float, float) { return c; }, fill ? 0 : hw, alpha, glowR, glowA);
}
// filled triangle (any winding), soft edge + optional glow
static void tri(float ax, float ay, float bx, float by, float cx_, float cy_, RGB c, float alpha = 1, float glowR = 0, float glowA = 0) {
  float s = (bx - ax) * (cy_ - ay) - (by - ay) * (cx_ - ax); if (s < 0) { float tx = bx, ty = by; bx = cx_; by = cy_; cx_ = tx; cy_ = ty; }
  float P[3][2] = {{ax, ay}, {bx, by}, {cx_, cy_}}, N[3][3];
  for (int i = 0; i < 3; i++) { float *p = P[i], *q = P[(i + 1) % 3]; float nx = q[1] - p[1], ny = p[0] - q[0], l = hypotf(nx, ny); N[i][0] = -nx / l; N[i][1] = -ny / l; N[i][2] = -(N[i][0] * p[0] + N[i][1] * p[1]); }
  float m = glowR + 2;
  paint((int)(fminf(ax, fminf(bx, cx_)) - m), (int)(fminf(ay, fminf(by, cy_)) - m), (int)(fmaxf(ax, fmaxf(bx, cx_)) + m), (int)(fmaxf(ay, fmaxf(by, cy_)) + m),
        [=](float x, float y) { float d = -1e9f; for (int i = 0; i < 3; i++) { float e = N[i][0] * x + N[i][1] * y + N[i][2]; if (e > d) d = e; } return d; },
        [=](float, float) { return c; }, 0, alpha, glowR, glowA);
}
// arc band round (cx, cy): radius rc +- hw, screen angles a0..a1 (radians, y down, may run past 2 pi), colour c0 -> c1
// along the arc, square-ish ends with a soft edge; glow follows the band.
static void arc(float cx, float cy, float rc, float hw, float a0, float a1, RGB c0, RGB c1, float alpha = 1, float glowR = 0, float glowA = 0) {
  float span = a1 - a0; bool full = span >= TAU - 1e-3f; float reach = hw + glowR + 1.5f, ro = rc + reach;
  // bounding box: the ends + any 90-degree points inside the span, at the inner and outer edge
  float bx0 = cx + ro, by0 = cy + ro, bx1 = cx - ro, by1 = cy - ro;
  if (full) { bx0 = cx - ro; by0 = cy - ro; bx1 = cx + ro; by1 = cy + ro; }
  else {
    float ri = fmaxf(0, rc - reach);
    auto addPt = [&](float a) { for (int k = 0; k < 2; k++) { float r = k ? ro : ri; float x = cx + r * cosf(a), y = cy + r * sinf(a); bx0 = fminf(bx0, x); bx1 = fmaxf(bx1, x); by0 = fminf(by0, y); by1 = fmaxf(by1, y); } };
    addPt(a0); addPt(a1);
    for (float q = ceilf(a0 / (TAU / 4)) * (TAU / 4); q < a1; q += TAU / 4) addPt(q);
    bx0 -= reach; by0 -= reach; bx1 += reach; by1 += reach;
  }
  float half = (TAU - span) / 2;
  paint((int)bx0, (int)by0, (int)bx1 + 1, (int)by1 + 1,
        [=](float x, float y) {
          float dx = x - cx, dy = y - cy, d = sqrtf(dx * dx + dy * dy), dr = fabsf(d - rc);
          if (dr >= reach || full) return dr;
          float t = fmodf(atan2f(dy, dx) - a0, TAU); if (t < 0) t += TAU; if (t > span + half) t -= TAU;
          float ea = t < 0 ? -t * d : t > span ? (t - span) * d : 0;   // arc length beyond the nearest end
          float e = fmaxf(dr - hw, 0); return ea > 0 ? hw + hypotf(e, ea) : dr;
        },
        [=](float x, float y) {
          if (!memcmp(&c0, &c1, 3)) return c0;
          float t = fmodf(atan2f(y - cy, x - cx) - a0, TAU); if (t < 0) t += TAU; if (t > span + half) t -= TAU;
          return mix(c0, c1, t / span);
        }, hw, alpha, glowR, glowA, cx, cy, fmaxf(0, rc - reach), ro);
}
static inline void arcC(float rc, float hw, float a0, float a1, RGB c0, RGB c1, float alpha = 1, float glowR = 0, float glowA = 0) { arc(CX, CY, rc, hw, a0, a1, c0, c1, alpha, glowR, glowA); }
// polyline / curve helpers built from strokes
static void arcStroke(float cx, float cy, float r, float a0, float a1, float hw, RGB c, float alpha = 1) { arc(cx, cy, r, hw, a0, a1, c, c, alpha); }


// ---- gauge box kit -----------------------------------------------------------------------------------------------------
static const RGB C_GREEN = {60, 230, 140}, C_AMBER = {255, 170, 40};
static RGB track() { return nightOn ? RGB{22, 24, 28} : RGB{34, 37, 42}; }
static const float GA0 = 135 * DEG, GA1 = 405 * DEG;   // standard sweep: 270 degrees, open at the bottom
static float angAt(float f) { return GA0 + (GA1 - GA0) * clamp01(f); }
static bool live() { return ui.linked && ui.hubHave; }
static bool carOk() { return ui.linked && ui.carHave; }
static void caption(const char *t, int dy = -105) { drawText(F_CAP, t, CX, CY + dy, C_MUTED, 3); }
static void hint(const char *t, int dy, RGB c) { drawText(F_SMALL, t, CX, CY + dy, c, 2); }
// b6 (12-19: "TANK ABOUT 100%" ran off both sides of the round screen): a bottom line is drawn in the largest
// font that fits the circle at its own height (12 px clear of the glass edge at the line's top AND its baseline).
static float chordAt(int dy, int topUp) { float r = 221, a = fabsf((float)dy), b = fabsf((float)(dy - topUp)); float m = a > b ? a : b; return m >= r ? 0 : 2 * sqrtf(r * r - m * m); }
static void fitLine(const char *t, int dy, RGB c, int first = 0) {                 // first: 0 = try the large font, 1 = start at the word font
  if (first == 0 && textWidth(F_LABEL_L, t) <= chordAt(dy, 30)) { drawText(F_LABEL_L, t, CX, CY + dy, c); return; }
  if (textWidth(F_WORD, t, 1) <= chordAt(dy, 22)) { drawText(F_WORD, t, CX, CY + dy, c, 1); return; }
  if (textWidth(F_SMALL, t, 2) <= chordAt(dy, 18)) { drawText(F_SMALL, t, CX, CY + dy, c, 2); return; }
  drawText(F_SMALL, t, CX, CY + dy, c, 0);
}
static void fitHint(const char *t, int dy, RGB c) { if (textWidth(F_SMALL, t, 2) <= chordAt(dy, 18)) hint(t, dy, c); else drawText(F_SMALL, t, CX, CY + dy, c, 0); }
static void hero(const char *t, RGB glow, int dy = 29, int dx = 4) { glowText(F_HUGE, F_HUGE_GLOW, t, CX + dx, CY + dy, C_WHITE, glow, 175); }
static void dashes(const char *why) { drawText(F_HUGE, "--", CX, CY + 29, C_MUTED); if (textWidth(F_WORD, why, 1) <= 270) drawText(F_WORD, why, CX, CY + 77, C_MUTED, 1); else drawText(F_CAP, why, CX, CY + 77, C_MUTED, 1); }
// the gauge band: dark track over the whole sweep, then the value from the start, a white dot at the tip
static void band(float frac, RGB c0, RGB c1, float rc = 208, float hw = 8) {
  arcC(rc, hw, GA0, GA1, track(), track());
  if (frac > 0.005f) {
    float a = angAt(frac);
    arcC(rc, hw, GA0, a, c0, mix(c0, c1, frac), 1, 14, 0.45f);
    disc(CX + rc * cosf(a), CY + rc * sinf(a), hw * 0.9f, C_WHITE);
  }
}
static void fmtV(char *b, int n, int v10) { snprintf(b, n, "%d.%d", v10 / 10, v10 % 10); }
static int toF(int c) { return (int)lroundf(c * 9 / 5.0f + 32); }
// fit a line into maxW: the font as given, else the smaller font, else cut with "..."
static void fitText(const Font &f, const Font &small, const char *s, int y, RGB c, int maxW) {
  if (textWidth(f, s) <= maxW) { drawText(f, s, CX, y, c); return; }
  if (textWidth(small, s) <= maxW) { drawText(small, s, CX, y, c); return; }
  char b[64]; strncpy(b, s, sizeof b - 4); b[sizeof b - 4] = 0;
  for (int n = strlen(b); n > 0; n--) { b[n] = 0; char t[68]; snprintf(t, sizeof t, "%s...", b); if (textWidth(small, t) <= maxW) { drawText(small, t, CX, y, c); return; } }
}
// word-wrap into at most 2 lines of maxW (fault-code sentence)
static void wrap2(const Font &f, const char *s, int y0, int lh, RGB c, int maxW) {
  char a[64], line[72] = ""; strncpy(a, s, sizeof a - 1); a[sizeof a - 1] = 0;
  int row = 0; char *save = nullptr;
  for (char *w = strtok_r(a, " ", &save); w; w = strtok_r(nullptr, " ", &save)) {
    char t[140]; snprintf(t, sizeof t, "%s%s%s", line, line[0] ? " " : "", w);
    if (textWidth(f, t) > maxW && line[0]) { drawText(f, line, CX, y0 + row * lh, c); if (++row > 1) return; strncpy(line, w, sizeof line - 1); }
    else strncpy(line, t, sizeof line - 1);
  }
  if (line[0] && row < 2) drawText(f, line, CX, y0 + row * lh, c);
}
static void sparkline(const uint8_t *v, int n, int y0, RGB c) {     // values = volts x10 - 100, 1.8 px per 0.1 V
  for (int i = 1; i < n; i++)
    stroke(CX - 90 + (i - 1) * 180.0f / (HIST - 1), y0 - (v[i - 1] - 26) * 1.8f, CX - 90 + i * 180.0f / (HIST - 1), y0 - (v[i] - 26) * 1.8f, 1.4f, c);
}
static void linkDot() {
  if (ui.linked) glowDot(CX, CY + 214, 4, 9, C_PRI, 255); else glowDot(CX, CY + 214, 3.5f, 5, C_MUTED, 220);
}

// ---- faces --------------------------------------------------------------------------------------------------------------
static void faceEngine() {
  caption("COOLANT");
  int c = ui.hub.coolC;
  if (!live() || c <= -100) { band(0, C_PRI, C_SEC); dashes(ui.linked ? "NO ENGINE DATA" : "NO LINK"); return; }
  int t = toF(c); bool cold = t < 160, hot = (ui.hub.warn & 1) || t >= 230;
  arcC(226, 2, angAt((180 - 100) / 160.0f), angAt((220 - 100) / 160.0f), C_MUTED, C_MUTED, 0.8f);   // normal band
  RGB c0 = hot ? C_RED : cold ? C_BLUE : C_PRI;
  band((t - 100) / 160.0f, c0, hot ? C_RED : cold ? C_PRI : C_SEC);
  char b[16]; snprintf(b, sizeof b, "%d" DEGS, t); hero(b, c0);
  drawText(F_WORD, cold ? "WARMING UP" : hot ? "HOT" : "NORMAL", CX, CY + 77, cold ? C_BLUE : hot ? C_RED : C_GREEN, 1);
  int v = ui.hub.volt10;
  if (v > 0) {
    char vb[12]; fmtV(vb, sizeof vb, v); strcat(vb, " V");
    drawText(F_LABEL_L, vb, CX, CY + 159, v < 120 || v > 152 ? C_RED : C_PRI);
    hint(v > 152 ? "HIGH" : v >= 135 ? "CHARGING" : v >= 120 ? "OK" : "LOW", 186, C_MUTED);
  }
}
static void faceFuel() {
  caption("RANGE");
  arcC(208, 8, GA0, GA1, track(), track());
  arcC(208, 8, GA0, angAt(0.15f), RGB{70, 22, 22}, RGB{70, 22, 22});                    // reserve
  const TcCarPkt &k = ui.car;
  if (!carOk()) { dashes(ui.linked ? "WAITING FOR CAR HOME" : "NO LINK"); return; }
  // fuelPct: 0-100 from the car's sensor, 128 + pct = Car Home's estimate from fill-ups (b3), 255 = unknown
  bool havePct = k.fuelPct != 255, est = havePct && (k.fuelPct & 0x80); int pct = havePct ? (k.fuelPct & 0x7F) : -1;
  bool haveRange = k.rangeMi != 0xFFFF;
  if (!havePct && !haveRange) { dashes("LOG A FULL FILL-UP"); hint("IN CAR HOME TO START", 104, C_MUTED); return; }
  bool low = (havePct && pct < 15) || (haveRange && k.rangeMi < 50);
  RGB c0 = low ? C_RED : C_PRI; char b[24];
  if (havePct) {
    for (int i = 0; i < 2; i++) { float e = (i ? 40 : 140) * DEG; drawText(F_WORD, i ? "F" : "E", CX + 190 * cosf(e), CY + 190 * sinf(e) + 10, C_MUTED); }
    float f = pct / 100.0f, a = angAt(f);
    arcC(208, 8, GA0, a, c0, low ? C_AMBER : mix(C_PRI, C_SEC, f), 1, 14, 0.45f);
    disc(CX + 208 * cosf(a), CY + 208 * sinf(a), 7.2f, C_WHITE);
  }
  if (haveRange) { snprintf(b, sizeof b, "%d", k.rangeMi); hero(b, c0, 29, 0); } else drawText(F_HUGE, "--", CX, CY + 29, C_MUTED);
  drawText(F_WORD, est ? "EST. MILES LEFT" : "MILES LEFT", CX, CY + 77, low ? C_RED : C_MUTED, 1);
  if (havePct) snprintf(b, sizeof b, est ? "TANK ABOUT %d%%" : "TANK %d%%", pct);
  if (low) { fitLine("FILL UP SOON", 159, C_AMBER); if (havePct) fitHint(b, 186, C_MUTED); }
  else if (k.tripMpg10 != 0xFFFF) { char m[16]; snprintf(m, sizeof m, "%d.%d MPG", k.tripMpg10 / 10, k.tripMpg10 % 10); fitLine(m, 159, C_PRI);
    fitHint(havePct ? b : "THIS TRIP", 186, C_MUTED); }
  else if (havePct) { snprintf(b, sizeof b, "TANK %d%%", pct); fitLine(b, 159, C_PRI); }   // "EST." is already on the line above; the long wording only fits in the small font
}
static void triF(float ax, float ay, float bx, float by, float cx_, float cy_, RGB c) {
  float P[3][2] = {{ax, ay}, {bx, by}, {cx_, cy_}};
  float o = (bx - ax) * (cy_ - ay) - (by - ay) * (cx_ - ax); float sg = o > 0 ? 1 : -1;
  paint((int)fminf(ax, fminf(bx, cx_)) - 2, (int)fminf(ay, fminf(by, cy_)) - 2, (int)fmaxf(ax, fmaxf(bx, cx_)) + 2, (int)fmaxf(ay, fmaxf(by, cy_)) + 2,
        [=](float x, float y) { float d = -1e9f; for (int i = 0; i < 3; i++) { const float *p = P[i], *q = P[(i + 1) % 3];
            float ex = q[0] - p[0], ey = q[1] - p[1], l = hypotf(ex, ey); float e = -sg * (ex * (y - p[1]) - ey * (x - p[0])) / l; if (e > d) d = e; } return d; },
        [=](float, float) { return c; }, 0, 1);
}
static void playIcon(float x, float y, bool playing, RGB c) {
  if (playing) { pill(x - 11, y - 20, x - 11, y + 20, 6, 0, c, 1, true); pill(x + 11, y - 20, x + 11, y + 20, 6, 0, c, 1, true); }
  else triF(x - 13, y - 25, x - 13, y + 25, x + 27, y, c);
}
static void skipIcon(float x, float y, int dir, RGB c) {
  triF(x - 13 * dir, y - 17, x - 13 * dir, y + 17, x + 11 * dir, y, c);
  pill(x + 15 * dir, y - 17, x + 15 * dir, y + 17, 3, 0, c, 1, true);
}
static void faceMusic() {
  const TcMusicPkt &m = ui.music; bool have = ui.linked && ui.musicHave && m.title[0];
  arcC(222, 4, 0, TAU, track(), track());
  if (have && m.durS) arcC(222, 4, -90 * DEG, -90 * DEG + TAU * clamp01((float)m.posS / m.durS), C_PRI, C_SEC, 1, 10, 0.5f);
  hint(have ? (m.playing ? "NOW PLAYING" : "PAUSED") : "MUSIC", -121, C_MUTED);
  if (have) { fitText(F_TITLE, F_BODY, m.title, CY - 55, C_WHITE, 310); fitText(F_BODY, F_BODY, m.artist, CY - 20, C_PRI, 290); }
  else drawText(F_TITLE, ui.linked ? "Nothing playing" : "No link", CX, CY - 40, C_MUTED);
  disc(CX, CY + 67, 46, RGB{22, 24, 28});
  playIcon(CX, CY + 67, have && m.playing, C_WHITE);
  skipIcon(CX - 112, CY + 67, -1, RGB{190, 194, 200}); skipIcon(CX + 112, CY + 67, 1, RGB{190, 194, 200});
  if (have && m.durS) { char b[24]; snprintf(b, sizeof b, "%d:%02d / %d:%02d", m.posS / 60, m.posS % 60, m.durS / 60, m.durS % 60); drawText(F_MONO_S, b, CX, CY + 159, C_MUTED); }
  if (have && m.source[0]) fitHint(m.source, 186, RGB{80, 86, 94});
}
static void voltFace(bool parked) {
  caption(parked ? "BATTERY HEALTH" : "BATTERY");
  int v = parked && carOk() && ui.car.restV10 ? ui.car.restV10 : (live() ? ui.hub.volt10 : 0);
  if (v <= 0) { band(0, C_PRI, C_SEC); dashes(ui.linked ? "NO DATA" : "NO LINK"); return; }
  bool bad = v < 120 || v > 152; RGB c0 = bad ? C_RED : parked ? C_GREEN : C_PRI;
  band((v - 110) / 40.0f, c0, bad ? C_RED : parked ? C_GREEN : C_SEC);
  char b[32]; fmtV(b, sizeof b, v); hero(b, c0, 25, 6);
  drawText(F_WORD, parked && carOk() && ui.car.restV10 ? "VOLTS AT REST" : "VOLTS", CX, CY + 69, C_MUTED, 1);
  if (ui.vHistN > 1) sparkline(ui.vHist, ui.vHistN, CY + (parked ? 108 : 122), parked ? C_GREEN : C_PRI);
  if (parked) {
    int cr = carOk() ? ui.car.crankV10 : 0;
    const char *st = v >= 124 && (!cr || cr >= 96) ? "HEALTHY" : v >= 120 ? "CHARGE IT SOON" : "REPLACE SOON";
    drawText(F_WORD, st, CX, CY + 160, st[0] == 'H' ? C_GREEN : C_AMBER, 1);
    if (cr) { char cb[12]; fmtV(cb, sizeof cb, cr); snprintf(b, sizeof b, "CRANKED AT %s V", cb); hint(b, 186, C_MUTED); }
  } else hint(v > 152 ? "VOLTAGE HIGH" : v >= 135 ? "ALTERNATOR OK" : v >= 120 ? "NOT CHARGING" : "LOW", 166, bad ? C_RED : C_MUTED);
}
static void rows3(const char *v[3], const char *u[3], RGB glow) {
  for (int i = 0; i < 3; i++) {
    int y = CY - 47 + i * 92;
    if (i == 0) glowText(F_BIG, F_BIG_GLOW, v[i], CX + 35, y, C_WHITE, glow, 150, 0, 255, 2); else drawText(F_BIG, v[i], CX + 35, y, C_WHITE, 0, 255, 2);
    drawText(F_WORD, u[i], CX + 51, y, i == 2 ? C_SEC : C_PRI, 0, 255, 1);
    if (i < 2) stroke(CX - 83, y + 24, CX + 83, y + 24, 1, RGB{40, 44, 50});
  }
}
static void fmtMi(char *b, int n, uint16_t v) { if (v == 0xFFFF) snprintf(b, n, "--"); else snprintf(b, n, "%d.%d", v / 10, v % 10); }
static void fmtMin(char *b, int n, uint16_t v) { if (v == 0xFFFF) snprintf(b, n, "--"); else snprintf(b, n, "%d:%02d", v / 60, v % 60); }
static void faceTrip() {
  arcC(222, 2, 0, TAU, track(), track());
  caption("THIS TRIP", -125);
  char a[12] = "--", b[12] = "--", c[12] = "--";
  if (carOk()) { fmtMi(a, sizeof a, ui.car.tripMi10); fmtMin(b, sizeof b, ui.car.tripMin); fmtMi(c, sizeof c, ui.car.tripMpg10); }
  const char *v[3] = {a, b, c}, *u[3] = {"MI", "TIME", "MPG"}; rows3(v, u, C_PRI);
}
static void faceClock() {
  const TcCarPkt &k = ui.car; bool have = carOk() && k.hour != 255;
  for (int i = 0; i < 60; i++) {
    float a = i * 6 * DEG - 90 * DEG; bool maj = i % 5 == 0; float r1 = 222, r0 = r1 - (maj ? 16 : 7);
    bool past = have && i <= k.minute;
    stroke(CX + r0 * cosf(a), CY + r0 * sinf(a), CX + r1 * cosf(a), CY + r1 * sinf(a), maj ? 2 : 1, past && maj ? C_PRI : maj ? RGB{60, 64, 70} : RGB{36, 39, 44});
  }
  if (have) arcC(232, 1.5f, -90 * DEG, -90 * DEG + TAU * k.minute / 60.0f, C_PRI, C_SEC, 1, 6, 0.4f);
  if (!have) { dashes(ui.linked ? "NO CLOCK YET" : "NO LINK"); return; }
  char b[24]; int h = k.hour % 12; snprintf(b, sizeof b, "%d:%02d", h ? h : 12, k.minute); hero(b, C_PRI, 29, 2);
  static const char *const WD[7] = {"SUN", "MON", "TUE", "WED", "THU", "FRI", "SAT"};
  static const char *const MO[13] = {"", "JAN", "FEB", "MAR", "APR", "MAY", "JUN", "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"};
  if (k.month >= 1 && k.month <= 12 && k.wday < 7) { snprintf(b, sizeof b, "%s  %s %d", WD[k.wday], MO[k.month], k.day); drawText(F_WORD, b, CX, CY + 85, C_PRI, 1); }
  if (k.outC != -128) { snprintf(b, sizeof b, "%d" DEGS "F OUTSIDE", toF(k.outC)); hint(b, 153, C_MUTED); }
}
static void faceService() {
  caption("SERVICE");
  const TcCarPkt &k = ui.car;
  if (!carOk() || k.svcMi == 0x7FFF) { band(0, C_PRI, C_AMBER); dashes(ui.linked ? "NOTHING DUE" : "NO LINK"); return; }
  bool over = k.svcMi < 0, noMiles = k.svcMi == -32768;           // -32768 = due / overdue, no mileage known (never done)
  band(noMiles ? 1 : 1 - clamp01(k.svcMi / 3000.0f), C_PRI, over ? C_RED : C_AMBER);
  char b[20]; fitText(F_LABEL_L, F_WORD, k.svcName[0] ? k.svcName : "SERVICE", CY - 33, C_WHITE, 300);
  if (noMiles) { glowText(F_WARN, F_WARN_GLOW, "DUE NOW", CX, CY + 45, C_RED, C_RED, 150); drawText(F_WORD, "NEVER LOGGED", CX, CY + 93, C_MUTED, 1); }
  else {
    snprintf(b, sizeof b, "%d", over ? -k.svcMi : k.svcMi); glowText(F_HUGE, F_HUGE_GLOW, b, CX, CY + 55, over ? C_RED : C_AMBER, over ? C_RED : C_AMBER, 150);
    drawText(F_WORD, over ? "MILES OVERDUE" : "MILES TO GO", CX, CY + 93, C_MUTED, 1);
  }
  hint(ui.confirm ? "TAP AGAIN = DONE" : "TAP TWICE = DONE", 167, ui.confirm ? C_SEC : RGB{90, 96, 104});
}
static void engineIcon(float x, float y, RGB c) {
  pill(x - 30, y - 8, x + 22, y - 8, 0.1f, 14, c, 1);  // block (thick outline reads as a solid at this size)
  pill(x - 30, y - 8, x + 22, y - 8, 14, 0, c, 1, true);
  pill(x - 14, y - 26, x + 6, y - 26, 3, 0, c, 1, true); pill(x - 4, y - 26, x - 4, y - 18, 3, 0, c, 1, true);
  pill(x + 30, y - 14, x + 30, y - 2, 4, 0, c, 1, true); pill(x - 40, y - 14, x - 40, y - 2, 4, 0, c, 1, true);
}
static void faceFault() {
  const TcCarPkt &k = ui.car;
  if (!carOk() || k.dtcCount == 255) { arcC(222, 5, 0, TAU, track(), track()); caption("FAULT CODES"); dashes(ui.linked ? "NOT CHECKED YET" : "NO LINK"); return; }
  if (k.dtcCount == 0) {
    arcC(222, 5, 0, TAU, track(), track()); arcC(222, 5, -130 * DEG, -50 * DEG, C_GREEN, C_GREEN, 1, 12, 0.4f);
    caption("FAULT CODES"); engineIcon(CX, CY - 25, C_GREEN);
    drawText(F_LABEL_L, "NO FAULTS", CX, CY + 55, C_WHITE); hint("ENGINE COMPUTER IS HAPPY", 95, C_GREEN); return;
  }
  bool safe = k.dtcSafe == 1;
  RGB c = safe || k.dtcSafe == 255 ? C_AMBER : C_RED;
  arcC(222, 5, 0, TAU, RGB{60, 40, 10}, RGB{60, 40, 10}); arcC(222, 5, -130 * DEG, -50 * DEG, c, c, 1, 14, 0.5f);
  engineIcon(CX, CY - 115, c);
  drawText(F_LABEL_L, "CHECK ENGINE", CX, CY - 47, c);
  drawText(F_MONO, k.dtc, CX, CY + 13, C_WHITE);
  wrap2(F_BODY, k.dtcText[0] ? k.dtcText : "No description for this code", CY + 63, 32, C_WHITE, 300);
  fitLine(k.dtcSafe == 255 ? "HAVE IT CHECKED" : safe ? "SAFE TO DRIVE" : "GET IT CHECKED NOW", 145, safe ? C_GREEN : C_RED, 1);   // b7: the long one ran off the glass
  if (k.dtcCount > 1) { char b[16]; snprintf(b, sizeof b, "+%d MORE", k.dtcCount - 1); hint(b, 177, C_MUTED); }
}
static void faceTires() {
  caption("TIRES", -125);
  pill(CX, CY - 80, CX, CY + 80, 30, 2, C_MUTED, 0.9f);
  bool have = carOk() && (ui.car.psi[0] | ui.car.psi[1] | ui.car.psi[2] | ui.car.psi[3]);
  if (!have) { drawText(F_WORD, "NO SENSORS YET", CX, CY + 150, C_MUTED, 1); return; }
  int hi = 0; for (int i = 0; i < 4; i++) if (ui.car.psi[i] > hi) hi = ui.car.psi[i];
  static const char *const WHERE[4] = {"FRONT LEFT LOW", "FRONT RIGHT LOW", "REAR LEFT LOW", "REAR RIGHT LOW"};
  const char *lowMsg = nullptr;
  for (int i = 0; i < 4; i++) {
    int p = ui.car.psi[i]; int sx = i % 2 ? 1 : -1; float y = CY + (i < 2 ? -46 : 76);
    bool low = p && (p < 28 || p + 4 <= hi); if (low && !lowMsg) lowMsg = WHERE[i];
    RGB c = !p ? C_MUTED : low ? C_AMBER : C_PRI;
    pill(CX + sx * 40, y - 30, CX + sx * 40, y - 4, 6, 0, c, 1, true, 8, 0.4f);
    char b[8]; if (p) snprintf(b, sizeof b, "%d", p); else snprintf(b, sizeof b, "--");
    drawText(F_BIG, b, CX + sx * 62, y + 6, low ? C_AMBER : C_WHITE, 0, 255, sx < 0 ? 2 : 1);
  }
  drawText(F_WORD, lowMsg ? lowMsg : "ALL GOOD", CX, CY + 157, lowMsg ? C_AMBER : C_GREEN, 1);
  hint("PSI", 185, C_MUTED);
}
static const RGB LIGHT_RGB[8] = {{255, 40, 40}, {255, 140, 20}, {255, 230, 40}, {60, 230, 90}, {25, 211, 255}, {61, 90, 255}, {170, 60, 255}, {255, 45, 170}};
static const float LIGHT_A0 = -90 * DEG;     // segment i covers LIGHT_A0 + i*45 deg .. +45 (clockwise from 12 o'clock)
static int lightIndex(const uint8_t *c) {
  int best = 0; long bd = 1L << 30;
  for (int i = 0; i < 8; i++) { long d = 0; const uint8_t *q = &LIGHT_RGB[i].r; for (int k = 0; k < 3; k++) d += (long)(c[k] - q[k]) * (c[k] - q[k]); if (d < bd) { bd = d; best = i; } }
  return best;
}
static void faceLights() {
  bool have = carOk() && ui.car.lightsPct != 255; bool on = have && ui.car.lightsPct > 0;
  int sel = have ? lightIndex(ui.car.lightsRgb) : -1;
  for (int i = 0; i < 8; i++) {
    float a = LIGHT_A0 + i * 45 * DEG;
    arcC(206, 17, a + 3 * DEG, a + 42 * DEG, LIGHT_RGB[i], LIGHT_RGB[i], have ? 1 : 0.35f, i == sel ? 16 : 0, i == sel ? 0.55f : 0);
  }
  if (sel >= 0) { float a = LIGHT_A0 + (sel + 0.5f) * 45 * DEG; disc(CX + 170 * cosf(a), CY + 170 * sinf(a), 7, C_WHITE); }
  hint("CABIN LIGHTS", -95, C_MUTED);
  RGB sw = have ? RGB{ui.car.lightsRgb[0], ui.car.lightsRgb[1], ui.car.lightsRgb[2]} : C_MUTED;
  if (on) { glowDot(CX, CY - 19, 52, 80, sw, 120); disc(CX, CY - 19, 52, sw); ring(CX, CY - 19, 52, 2, C_WHITE); }
  else ring(CX, CY - 19, 52, 2, C_MUTED, 0.8f);
  char b[16];
  if (!have) { drawText(F_WORD, ui.linked ? "NO LIGHTS LINKED" : "NO LINK", CX, CY + 79, C_MUTED, 1); return; }
  if (on) snprintf(b, sizeof b, "%d%%", ui.car.lightsPct); else snprintf(b, sizeof b, "OFF");
  drawText(F_LABEL_L, b, CX, CY + 79, C_WHITE);
  hint(on ? "TAP MIDDLE = OFF" : "TAP MIDDLE = ON", 107, C_MUTED);
}
static const int MODE_DY[3] = {-53, 31, 115}, MODE_HALF = 127, MODE_R = 34;
static void faceMode() {
  hint("DRIVE MODE", -121, C_MUTED);
  static const char *const N[3] = {"CRUISE", "SPIRITED", "NIGHT"};
  int cur = carOk() ? ui.car.driveMode : 0; RGB col[3] = {C_PRI, C_SEC, C_BLUE};
  for (int i = 0; i < 3; i++) {
    float y = CY + MODE_DY[i]; bool s = i == cur;
    pill(CX - MODE_HALF + MODE_R, y, CX + MODE_HALF - MODE_R, y, MODE_R, 0, s ? mix(C_DARK, col[i], 0.18f) : RGB{18, 20, 23}, 1, true);
    pill(CX - MODE_HALF + MODE_R, y, CX + MODE_HALF - MODE_R, y, MODE_R, s ? 2 : 1, s ? col[i] : RGB{44, 48, 54}, 1, false, s ? 10 : 0, 0.45f);
    drawText(F_LABEL_L, N[i], CX, (int)y + 13, s ? C_WHITE : RGB{150, 156, 164});
  }
  hint("ALL SCREENS + KNOB", 172, C_MUTED);
}
static void faceRpm() {
  const float RED0 = 6500 / 7500.0f;
  arcC(208, 13, GA0, GA1, track(), track());
  arcC(208, 13, angAt(RED0), GA1, RGB{70, 22, 22}, RGB{70, 22, 22});
  for (int i = 0; i <= 15; i++) { float a = angAt(i / 15.0f), l = i % 2 ? 10 : 18; stroke(CX + 188 * cosf(a), CY + 188 * sinf(a), CX + (188 - l) * cosf(a), CY + (188 - l) * sinf(a), 1.5f, RGB{90, 96, 104}); }
  for (int k = 0; k <= 7; k++) { float a = angAt(k / 7.5f); char d[2] = {(char)('0' + k), 0}; drawText(F_CAP, d, CX + 152 * cosf(a), CY + 152 * sinf(a) + 8, C_MUTED); }
  if (!live() || !ui.hub.link) { dashes(ui.linked ? "ENGINE OFF" : "NO LINK"); return; }
  int r = ui.hub.rpm; float f = r / 7500.0f;
  arcC(208, 13, GA0, angAt(f), C_PRI, f > RED0 ? C_RED : mix(C_PRI, C_SEC, f * 1.1f), 1, 16, 0.5f);
  char b[12]; snprintf(b, sizeof b, "%d", r); glowText(F_BIG, F_BIG_GLOW, b, CX + 4, CY + 30, C_WHITE, f > RED0 ? C_RED : C_SEC, 175);
  drawText(F_WORD, "RPM", CX, CY + 68, C_MUTED, 1);
  int g = ui.hub.gear; if (g >= 1 && g <= 6) { snprintf(b, sizeof b, "GEAR %d", g); hint(b, 173, C_MUTED); }
}
static void faceGforce() {
  for (int r : {70, 140, 205}) ring(CX, CY, r, 1, RGB{40, 44, 50});
  stroke(CX - 205, CY, CX + 205, CY, 1, RGB{36, 40, 46}); stroke(CX, CY - 205, CX, CY + 205, 1, RGB{36, 40, 46});
  if (!(ui.linked && ui.motionHave)) { drawText(F_WORD, ui.linked ? "WAITING FOR KNOB" : "NO LINK", CX, CY + 150, C_MUTED, 1); return; }
  for (int i = 1; i < ui.gHistN; i++)                                       // trail, fading towards the oldest
    stroke(CX + ui.gHist[i - 1][0] * 1.4f, CY - ui.gHist[i - 1][1] * 1.4f, CX + ui.gHist[i][0] * 1.4f, CY - ui.gHist[i][1] * 1.4f, 2, C_SEC, 0.15f + 0.6f * i / ui.gHistN);
  float gx = ui.motion.gxMilli / 1000.0f, gy = ui.motion.gyMilli / 1000.0f;
  disc(CX + gx * 140, CY - gy * 140, 15, C_SEC, 1, 14, 0.6f);
  char b[16]; snprintf(b, sizeof b, "%.2f", sqrtf(gx * gx + gy * gy));
  int w = textWidth(F_BIG, b) + 8 + textWidth(F_WORD, "G"); int x0 = CX - w / 2;
  glowText(F_BIG, F_BIG_GLOW, b, x0, CY + 150, C_WHITE, C_SEC, 150, 0, 255, 1); drawText(F_WORD, "G", x0 + w - textWidth(F_WORD, "G"), CY + 150, C_SEC, 0, 255, 1);
  snprintf(b, sizeof b, "PEAK %.2f G", ui.motion.peakMilli / 1000.0f); hint(b, 180, C_AMBER);
}
static void faceSprint() {
  const TcCarPkt &k = ui.car;
  arcC(222, 5, 0, TAU, track(), track());
  caption("0-60 MPH");
  if (!carOk()) { dashes(ui.linked ? "WAITING FOR CAR HOME" : "NO LINK"); return; }
  char b[16];
  if (k.sprintMs) {
    if (k.sprintBestMs) arcC(222, 5, -90 * DEG, -90 * DEG + TAU * clamp01((float)k.sprintBestMs / k.sprintMs), C_PRI, C_SEC, 1, 10, 0.5f);
    snprintf(b, sizeof b, "%d.%02d", k.sprintMs / 1000, (k.sprintMs % 1000) / 10); hero(b, C_SEC, 35, 4);
    drawText(F_WORD, "SECONDS", CX, CY + 77, C_SEC, 1);
  } else { drawText(F_HUGE, "--", CX, CY + 35, C_MUTED); drawText(F_WORD, "NO RUN YET", CX, CY + 77, C_MUTED, 1); }
  if (k.sprintBestMs) { snprintf(b, sizeof b, "BEST %d.%02d", k.sprintBestMs / 1000, (k.sprintBestMs % 1000) / 10); drawText(F_MONO_S, b, CX, CY + 145, C_AMBER); }
  hint(k.sprintArmed ? "READY - GO!" : "STOP TO ARM", 177, k.sprintArmed ? C_GREEN : C_MUTED);
}
static void faceVitals() {
  hint("ENGINE VITALS", -129, C_MUTED);
  const TcCarPkt &k = ui.car; bool c = carOk(); char v[4][12];
  if (c && k.iatC != -128) snprintf(v[0], 12, "%d" DEGS, toF(k.iatC)); else strcpy(v[0], "--");
  if (c && k.loadPct != 255) snprintf(v[1], 12, "%d%%", k.loadPct); else strcpy(v[1], "--");
  if (c && k.throttlePct != 255) snprintf(v[2], 12, "%d%%", k.throttlePct); else strcpy(v[2], "--");
  if (c && k.timingDeg != -128) snprintf(v[3], 12, "%d" DEGS, k.timingDeg); else strcpy(v[3], "--");
  static const char *const L[4] = {"INTAKE", "LOAD", "THROTTLE", "TIMING"};
  for (int i = 0; i < 4; i++) {
    int x = CX + (i % 2 ? 74 : -74), y = CY + (i < 2 ? -30 : 92);
    const Font &vf = textWidth(F_WARN, v[i]) <= 132 ? F_WARN : F_LABEL_L;          // b7: "104°" beside "100%" ran into each other
    drawText(vf, v[i], x, y, strcmp(v[i], "--") ? C_WHITE : C_MUTED); drawText(F_SMALL, L[i], x, y + 30, i < 2 ? C_PRI : C_SEC, 2);
  }
  stroke(CX, CY - 93, CX, CY + 137, 1, RGB{40, 44, 50}); stroke(CX - 123, CY + 25, CX + 123, CY + 25, 1, RGB{40, 44, 50});
}

// ---- pictures spread over all three screens -----------------------------------------------------------------------------
static void warnFrame() { arcC(222, 7, 0, TAU, C_RED, C_RED, 1, 18, 0.55f); }
static void uiWarn() {
  warnFrame();
  int bit = ui.warn & 1 ? 0 : ui.warn & 2 ? 1 : 2;
  char b[16];
  if (ui.pos == POS_LEFT) {
    static const char *const A[3] = {"ENGINE", "VOLTAGE", "VOLTAGE"}, *const B[3] = {"HOT", "LOW", "HIGH"}, *const C[3] = {"COOLANT", "BATTERY", "BATTERY"};
    glowText(F_WARN, F_WARN_GLOW, A[bit], CX, CY - 23, C_RED, C_RED, 160);
    glowText(F_WARN, F_WARN_GLOW, B[bit], CX, CY + 37, C_WHITE, C_RED, 200);
    caption(C[bit], 97);
  } else if (ui.pos == POS_CENTRE) {
    if (bit == 0) snprintf(b, sizeof b, "%d" DEGS, ui.warnCool > -100 ? toF(ui.warnCool) : 0); else fmtV(b, sizeof b, ui.warnVolt);
    glowText(F_HUGE, F_HUGE_GLOW, b, CX + 6, CY + 39, C_WHITE, C_RED, 210);
    drawText(F_WORD, bit == 0 ? "COOLANT" : "VOLTS", CX, CY + 87, C_RED, 1);
    hint(ui.linkLost ? "NO LINK" : "TAP TO HIDE", 167, C_MUTED);
  } else {
    static const char *const A[3] = {"PULL OVER", "CHARGING", "CHARGING"}, *const B[3] = {"SAFELY", "FAULT", "FAULT"};
    static const char *const C[3] = {"ENGINE OFF", "KEEP DRIVING", "GET IT CHECKED"}, *const D[3] = {"HEATER ON FULL HELPS", "DON'T SWITCH OFF YET", "LIGHTS MAY FLICKER"};
    drawText(F_WARN, A[bit], CX, CY - 37, C_WHITE); drawText(F_WARN, B[bit], CX, CY + 15, C_WHITE);
    drawText(F_WORD, C[bit], CX, CY + 67, C_RED, 1); hint(D[bit], 103, C_MUTED);
  }
}
// START-UP: one circle in plate coordinates passes through all three glasses (top of it at the raised centre screen);
// each screen draws its own part, so the sweep looks like one line across the whole box. ui.anim grows it left -> right.
static const float PITCH_PX = 47.4f * 466 / 46.0f, RAISE_PX = 20.1f * 466 / 46.0f;
static void startArcs(float anim) {
  float ox = (ui.pos - 1) * PITCH_PX, oy = ui.pos == POS_CENTRE ? 0 : RAISE_PX;
  float k = (PITCH_PX * PITCH_PX + RAISE_PX * RAISE_PX) / (2 * RAISE_PX);
  float cx = CX - ox, cy = CY + 125 + k - oy, a0 = -160 * DEG, span = 140 * DEG * clamp01(anim), a1 = a0 + span;
  if (span > 0.01f) {
    arc(cx, cy, k + 26, 2.5f, a0, a1, C_SEC, C_SEC, 1, 8, 0.5f);
    arc(cx, cy, k, 8, a0, a1, C_PRI, mix(C_PRI, C_SEC, clamp01(anim)), 1, 18, 0.55f);
    arc(cx, cy, k - 22, 1.5f, a0, a1, RGB{60, 70, 90}, RGB{60, 70, 90});
  }
}
// b4 (12-11: start-up "very laggy"): drawing the glowing sweep from scratch every frame is slow on the board, so the
// FINISHED sweep is drawn ONCE (uiStartPrepare, at power-up) into startCache, with startOrder = when each pixel appears
// (0-254 along the sweep, 255 = never). A frame is then one pass copying the pixels whose turn has come (+ the text).
// main.cpp allocates both buffers (PSRAM); without them it falls back to drawing every frame.
static uint16_t *startCache = nullptr; static uint8_t *startOrder = nullptr; static bool startReady = false;
static void uiStartPrepare() {
  if (!startCache || !startOrder) return;
  uiClear(); startArcs(1);
  memcpy(startCache, FB, (size_t)W * H * 2);
  float ox = (ui.pos - 1) * PITCH_PX, oy = ui.pos == POS_CENTRE ? 0 : RAISE_PX;
  float k = (PITCH_PX * PITCH_PX + RAISE_PX * RAISE_PX) / (2 * RAISE_PX);
  float cx = CX - ox, cy = CY + 125 + k - oy, a0 = -160 * DEG, span = 140 * DEG;
  for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) {
    int i = y * W + x;
    if (!startCache[i]) { startOrder[i] = 255; continue; }
    float t = (atan2f(y - cy, x - cx) - a0) / span;                   // glow past the ends: clamp to the ends
    startOrder[i] = (uint8_t)(clamp01(t) * 254);
  }
  startReady = true;
}
static void uiStart() {
  if (startReady) {
    uint8_t lim = (uint8_t)(clamp01(ui.anim) * 254);
    for (int i = 0; i < W * H; i++) FB[i] = startOrder[i] <= lim ? startCache[i] : 0;
  } else { uiClear(); startArcs(ui.anim); }
  uint8_t al = (uint8_t)(255 * clamp01((ui.anim - 0.55f) / 0.35f)); if (!al) return;
  char b[32];
  if (ui.pos == POS_CENTRE) { glowText(F_LOGO, F_LOGO_GLOW, BADGE_TEXT, CX + 6, CY + 57, C_WHITE, C_PRI, 190, 0, al); return; }
  if (ui.pos == POS_LEFT) {
    drawText(F_LABEL_L, "READY", CX - 12, CY + 3, C_WHITE, 1, al);
    if (live() && ui.hub.volt10) { char v[8]; fmtV(v, sizeof v, ui.hub.volt10); snprintf(b, sizeof b, "%s V", v); drawText(F_SMALL, b, CX - 12, CY + 39, C_MUTED, 2, al); }
  } else {
    if (carOk() && ui.car.rangeMi != 0xFFFF) snprintf(b, sizeof b, "%d MI", ui.car.rangeMi); else snprintf(b, sizeof b, "HELLO");
    drawText(F_LABEL_L, b, CX + 34, CY + 3, C_WHITE, 1, al);
    if (carOk() && ui.car.svcMi != 0x7FFF && ui.car.svcMi != -32768) { snprintf(b, sizeof b, "SERVICE IN %d MI", ui.car.svcMi); drawText(F_SMALL, b, CX + 34, CY + 39, C_MUTED, 1, al); }
  }
}
static void uiKeyOff() {
  arcC(222, 2, 0, TAU, track(), track());
  char b[12]; RGB c = ui.pos == POS_CENTRE ? C_SEC : C_PRI;
  if (ui.pos == POS_LEFT) fmtMi(b, sizeof b, ui.offMi10); else if (ui.pos == POS_CENTRE) fmtMi(b, sizeof b, ui.offMpg10); else fmtMin(b, sizeof b, ui.offMin);
  if (ui.pos == POS_CENTRE) caption("TRIP DONE", -83);
  hero(b, c, 35, 4);
  drawText(F_WORD, ui.pos == POS_LEFT ? "MILES" : ui.pos == POS_CENTRE ? "MPG" : "DRIVE TIME", CX, CY + 79, c, 1);
  if (ui.pos == POS_CENTRE) hint("GOODNIGHT", 159, C_MUTED);
}

static void uiFace() {
  switch (ui.face) {
    case FC_ENGINE: faceEngine(); break;   case FC_MUSIC: faceMusic(); break;    case FC_FUEL: faceFuel(); break;
    case FC_BATTERY: voltFace(false); break; case FC_TRIP: faceTrip(); break;    case FC_CLOCK: faceClock(); break;
    case FC_SERVICE: faceService(); break; case FC_FAULT: faceFault(); break;    case FC_HEALTH: voltFace(true); break;
    case FC_TIRES: faceTires(); break;     case FC_LIGHTS: faceLights(); break;  case FC_MODE: faceMode(); break;
    case FC_RPM: faceRpm(); break;         case FC_GFORCE: faceGforce(); break;  case FC_SPRINT: faceSprint(); break;
    default: faceVitals();
  }
}
// The whole normal screen. Warnings > start-up > engine-off trip > the face; then the link dot.
static void uiDraw() {
  if (ui.scene == SC_START && !ui.warn) { uiStart(); return; }      // fills the whole frame itself (no clear)
  uiClear();
  if (ui.warn) uiWarn(); else if (ui.scene == SC_START) uiStart(); else if (ui.scene == SC_KEYOFF) uiKeyOff(); else uiFace();
  if (ui.scene != SC_START) linkDot();
}

// ---- hold-3-s menu: position, pair with the knob, rotate, Wi-Fi update -----------------------------------------------------
static const int MENU_ROW_DY[3] = {-118, -64, -10}, MENU_ROW_HALF = 104, MENU_ROW_R = 23;
static const int MENU_PAIR_DY = 84, MENU_PAIR_HALF = 156, MENU_PAIR_R = 25;
static const int MENU_UPD_DY = 150, MENU_UPD_R = 19, MENU_BOT_DX = 68, MENU_BOT_HALF = 64;
static void menuPill(float y, int half, int rad, RGB c, bool on) {
  if (on) { pill(CX - half + rad, y, CX + half - rad, y, rad, 0, c, 0.22f, true); pill(CX - half + rad, y, CX + half - rad, y, rad, 2.6f, c, 1, false, 6, 0.4f); }
  else pill(CX - half + rad, y, CX + half - rad, y, rad, 1.4f, c, 0.7f);
}
static void uiMenu(uint8_t pos, bool paired) {
  uiClear();
  arcC(216.5f, 2.5f, 0, TAU, C_PRI, C_SEC, 0.6f, 4, 0.2f);
  drawText(F_CAP, "THIS SCREEN IS", CX, CY - 150, C_MUTED, 2);
  for (int i = 0; i < 3; i++) {
    bool on = i == pos; RGB c = on ? mix(C_PRI, C_SEC, i / 2.0f) : C_MUTED; float y = CY + MENU_ROW_DY[i];
    menuPill(y, MENU_ROW_HALF, MENU_ROW_R, c, on);
    drawText(F_LABEL_L, POS_NAME[i], CX, (int)y + 16, on ? C_WHITE : C_MUTED, 2);
  }
  drawText(F_CAP, paired ? "PAIRED WITH YOUR KNOB" : "LISTENS TO ANY KNOB", CX, CY + 46, paired ? C_GREEN : C_MUTED, 2);
  float y = CY + MENU_PAIR_DY;
  pill(CX - MENU_PAIR_HALF + MENU_PAIR_R, y, CX + MENU_PAIR_HALF - MENU_PAIR_R, y, MENU_PAIR_R, 2.0f, C_WHITE, 0.85f);
  drawText(F_LABEL_L, paired ? "PAIR AGAIN" : "PAIR", CX, (int)y + 16, C_WHITE, 2);
  y = CY + MENU_UPD_DY;
  for (int sgn = -1; sgn <= 1; sgn += 2) {
    float cx = CX + sgn * MENU_BOT_DX;
    pill(cx - MENU_BOT_HALF + MENU_UPD_R, y, cx + MENU_BOT_HALF - MENU_UPD_R, y, MENU_UPD_R, 1.4f, C_MUTED, 0.7f);
    drawText(F_CAP, sgn < 0 ? "ROTATE" : "UPDATE", (int)cx, (int)y + 10, C_WHITE, 0);
  }
}
// PAIR screen: waiting for the knob's "pair gauges" packets (secs left), or done
static void uiPair(int secsLeft, bool done) {
  uiClear();
  arcC(216.5f, 2.5f, 0, TAU, done ? C_GREEN : C_PRI, done ? C_GREEN : C_SEC, 1, 6, 0.3f);
  if (done) { glowText(F_LABEL_L, F_LABEL_L_GLOW, "PAIRED", CX, CY + 12, C_WHITE, C_GREEN, 180, 2); hint("ONLY YOUR KNOB FROM NOW ON", 52, C_MUTED); return; }
  drawText(F_LABEL_L, "PAIRING", CX, CY - 40, C_WHITE, 2);
  drawText(F_CAP, "KEEP THE KNOB ON", CX, CY + 6, C_MUTED, 1);
  drawText(F_CAP, "LISTENING FOR IT", CX, CY + 34, C_PRI, 2);
  char b[16]; snprintf(b, sizeof b, "%d S", secsLeft); drawText(F_WORD, b, CX, CY + 92, C_MUTED, 1);
  hint("TAP TO CANCEL", 150, C_MUTED);
}
// ---- ROTATE screen: the whole picture is turned by main.cpp, so this arrow shows where "up" is right now ----------------
static void uiRotate(int deg) {
  uiClear();
  arcC(216.5f, 2.5f, 0, TAU, C_PRI, C_SEC, 0.6f, 4, 0.2f);
  pill(CX, CY + 10, CX, CY - 120, 5, 0, C_WHITE, 1, true);
  pill(CX, CY - 132, CX - 34, CY - 96, 5, 0, C_WHITE, 1, true);
  pill(CX, CY - 132, CX + 34, CY - 96, 5, 0, C_WHITE, 1, true);
  drawText(F_CAP, "DRAG ROUND THE EDGE", CX, CY + 48, C_MUTED, 1);
  drawText(F_CAP, "ARROW STRAIGHT UP", CX, CY + 74, C_MUTED, 1);
  char b[12]; snprintf(b, sizeof b, "%d" DEGS, deg);
  drawText(F_LABEL_L, b, CX, CY + 114, C_WHITE, 1);
  drawText(F_CAP, "TAP MIDDLE TO KEEP", CX, CY + 150, C_SEC, 1);
}
// ---- Wi-Fi update screen -----------------------------------------------------------------------------------------------
static void uiOta(uint8_t pos, const char *code, const char *msg) {
  uiClear();
  arcC(216.5f, 2.5f, 0, TAU, C_PRI, C_SEC, 1, 4, 0.3f);
  drawText(F_CAP, "WIFI UPDATE", CX, CY - 142, C_PRI, 3);
  char ss[24]; snprintf(ss, sizeof ss, "DASHKNOB GAUGE %c", "LCR"[pos % 3]);
  drawText(F_CAP, "1  JOIN WIFI", CX, CY - 102, C_MUTED, 2);
  drawText(F_LABEL_L, ss, CX, CY - 60, C_WHITE, -1);
  drawText(F_CAP, "2  CODE", CX, CY - 20, C_MUTED, 2);
  glowText(F_LABEL_L, F_LABEL_L_GLOW, code, CX, CY + 24, C_WHITE, C_SEC, 140, 3);
  drawText(F_CAP, "3  OPEN", CX, CY + 64, C_MUTED, 2);
  drawText(F_LABEL_L, "192.168.4.1", CX, CY + 106, C_WHITE, 0);
  drawText(F_CAP, msg, CX, CY + 146, C_ORANGE, 2);
}
static void uiShift(int dx, int dy) { CX = 233 + dx; CY = 233 + dy; }
