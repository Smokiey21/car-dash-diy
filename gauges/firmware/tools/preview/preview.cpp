// Native preview of every gauge-box screen: compiles the firmware's own src/ui.h against a plain framebuffer and writes
// one PPM per screen into the output folder; tools/preview/render.py turns them into PNGs + sheets.
// Demo data = a believable drive (the knob does not send TCF1 / TCM1 / TCA1 yet; these show what they will look like).
#include <stdio.h>
#include <stdlib.h>
#include <string>
#include <string.h>
#include <math.h>
#include "../../src/ui.h"

static uint16_t fb[466 * 466];
static std::string outDir;
static void save(const char *name) {
  std::string p = outDir + "/" + name + ".ppm";
  FILE *f = fopen(p.c_str(), "wb"); fprintf(f, "P6\n%d %d\n255\n", W, H);
  for (int i = 0; i < W * H; i++) { uint16_t v = fb[i]; uint8_t r = (v >> 8) & 0xF8, g = (v >> 3) & 0xFC, b = (v << 3) & 0xF8; r |= r >> 5; g |= g >> 6; b |= b >> 5; fputc(r, f); fputc(g, f); fputc(b, f); }
  fclose(f);
}
static void demo() {
  ui = UiState(); ui.linked = true; ui.hubHave = true; ui.hub.link = 1; ui.hub.coolC = 89; ui.hub.kph = 72; ui.hub.gear = 4; ui.hub.rpm = 5400; ui.hub.volt10 = 142;
  ui.carHave = true; TcCarPkt &k = ui.car; memset(&k, 0, sizeof k);
  k.fuelPct = 48; k.rangeMi = 214; k.tripMi10 = 427; k.tripMpg10 = 314; k.tripMin = 51; k.svcMi = 420; strcpy(k.svcName, "OIL CHANGE");
  k.dtcCount = 1; strcpy(k.dtc, "P0420"); strcpy(k.dtcText, "Catalytic converter not cleaning well"); k.dtcSafe = 1;
  k.restV10 = 126; k.crankV10 = 109; k.iatC = 22; k.loadPct = 38; k.throttlePct = 22; k.timingDeg = 14;
  k.psi[0] = 34; k.psi[1] = 35; k.psi[2] = 33; k.psi[3] = 27; k.hour = 21; k.minute = 47; k.month = 12; k.day = 11; k.wday = 4; k.outC = 1;
  k.driveMode = 1; k.lightsPct = 80; k.lightsRgb[0] = 25; k.lightsRgb[1] = 211; k.lightsRgb[2] = 255; k.sprintMs = 7440; k.sprintBestMs = 7210; k.sprintArmed = 0;
  ui.musicHave = true; memset(&ui.music, 0, sizeof ui.music); ui.music.playing = 1; ui.music.posS = 102; ui.music.durS = 243;
  strcpy(ui.music.title, "Midnight City"); strcpy(ui.music.artist, "M83"); strcpy(ui.music.source, "SPOTIFY");
  ui.motionHave = true; ui.motion.gxMilli = 480; ui.motion.gyMilli = -390; ui.motion.peakMilli = 910;
  for (int i = 0; i < HIST; i++) { ui.vHist[i] = 42 + (i * 7 % 5) - 2; ui.gHist[i][0] = (int8_t)(48 * sinf(i / 6.0f) * i / HIST); ui.gHist[i][1] = (int8_t)(-39 * i / (float)HIST + 10 * cosf(i / 4.0f)); }
  ui.vHistN = HIST; ui.gHistN = HIST;
  ui.offMi10 = 427; ui.offMpg10 = 314; ui.offMin = 51;
}
int main(int argc, char **argv) {
  outDir = argc > 1 ? argv[1] : ".";
  FB = fb;
  char n[96];
  for (int night = 0; night < 2; night++) {
    setNight(night); const char *tod = night ? "night" : "day";
    auto shot = [&](const char *what) { snprintf(n, sizeof n, "%s-%s", what, tod); save(n); };
    for (int f = 0; f < FACES; f++) {
      demo(); ui.face = f;
      if (f == FC_HEALTH) { for (int i = 0; i < HIST; i++) ui.vHist[i] = (i == 20 || i == 21) ? 9 : 26; }
      uiDraw(); char w[48]; snprintf(w, sizeof w, "face%02d-%s", f + 1, FACE_NAME[f]); for (char *p = w; *p; p++) if (*p == ' ') *p = '_'; shot(w);
    }
    // states worth seeing
    demo(); ui.face = FC_ENGINE; ui.hub.coolC = 53; uiDraw(); shot("state-engine-cold");
    demo(); ui.face = FC_FUEL; ui.car.fuelPct = 12; ui.car.rangeMi = 38; uiDraw(); shot("state-fuel-low");
    demo(); ui.face = FC_FAULT; ui.car.dtcCount = 0; uiDraw(); shot("state-fault-none");
    demo(); ui.face = FC_SERVICE; ui.confirm = true; uiDraw(); shot("state-service-confirm");
    demo(); ui.face = FC_MUSIC; ui.music.playing = 0; strcpy(ui.music.title, "A Very Long Song Title That Will Not Fit"); uiDraw(); shot("state-music-longtitle");
    demo(); ui.face = FC_ENGINE; ui.linked = false; uiDraw(); shot("state-nolink");
    demo(); ui.face = FC_FUEL; ui.carHave = false; uiDraw(); shot("state-fuel-nocarhome");
    demo(); ui.face = FC_FUEL; ui.car.fuelPct = 255; ui.car.rangeMi = 0xFFFF; uiDraw(); shot("state-fuel-nofillup");
    demo(); ui.face = FC_FUEL; ui.car.fuelPct = 0x80 | 62; ui.car.rangeMi = 251; uiDraw(); shot("state-fuel-estimated");
    // trios
    for (int p = 0; p < 3; p++) {
      char w[48];
      for (int sc = 0; sc < 3; sc++) { demo(); ui.pos = p; ui.scene = sc; ui.face = SCENE_FACE[sc][p];
        if (ui.face == FC_HEALTH) for (int i = 0; i < HIST; i++) ui.vHist[i] = (i == 20 || i == 21) ? 9 : 26;
        uiDraw(); snprintf(w, sizeof w, "trio-%d%s-%d", sc, sc == 0 ? "daily" : sc == 1 ? "spirited" : "parked", p); shot(w); }
      demo(); ui.pos = p; ui.warn = 1; ui.warnCool = 112; uiDraw(); snprintf(w, sizeof w, "trio-3warnhot-%d", p); shot(w);
      demo(); ui.pos = p; ui.warn = 2; ui.warnVolt = 114; uiDraw(); snprintf(w, sizeof w, "trio-4warnlow-%d", p); shot(w);
      startCache = (uint16_t *)malloc(W * H * 2); startOrder = (uint8_t *)malloc(W * H); demo(); ui.pos = p; uiStartPrepare();
      demo(); ui.pos = p; ui.scene = SC_START; ui.anim = 1; uiDraw(); snprintf(w, sizeof w, "trio-5start-%d", p); shot(w);
      demo(); ui.pos = p; ui.scene = SC_START; ui.anim = 0.45f; uiDraw(); snprintf(w, sizeof w, "trio-6starthalf-%d", p); shot(w);
      demo(); ui.pos = p; ui.scene = SC_KEYOFF; uiDraw(); snprintf(w, sizeof w, "trio-7keyoff-%d", p); shot(w);
    }
    demo(); uiMenu(POS_RIGHT, true); shot("menu");
    demo(); uiPair(47, false); shot("pair-waiting");
    demo(); uiPair(0, true); shot("pair-done");
    demo(); uiOta(POS_LEFT, "K7MXQ2RA", "HOLD TO CANCEL"); shot("wifi-update");
  }
  return 0;
}
