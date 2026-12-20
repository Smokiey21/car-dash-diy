// Native preview of the HUD firmware (src/hud.cpp): feeds fake link packets and dumps frames.
// Build + run (from firmware/): g++ -O2 -std=c++17 -w -I tools/preview/stubs -I lib/tclink -I src tools/preview/hud_preview.cpp -o tools/preview/build/hud_preview && tools/preview/build/hud_preview
#include <cstdio>
#include <cstdlib>
#include <cstdint>
uint32_t g_fakeMs = 0;
#include "../../src/hud.cpp"
HardwareSerial Serial; EspClass ESP; WiFiClass WiFi;
static const char *OUT = "tools/preview/build/hud_ppm";
static void dump(const char *name) {
  char path[256]; snprintf(path, sizeof path, "%s/%s.ppm", OUT, name);
  FILE *f = fopen(path, "wb"); if (!f) { perror(path); exit(1); }
  fprintf(f, "P6\n%d %d\n255\n", W, H);
  const uint16_t *src = (cfgRot && ROTBUF) ? ROTBUF : FB;
  for (int i = 0; i < W * H; i++) { uint16_t p = src[i]; uint8_t r = (p >> 8) & 0xF8, g = (p >> 3) & 0xFC, b = (p << 3) & 0xF8; fputc(r | r >> 5, f); fputc(g | g >> 6, f); fputc(b | b >> 5, f); }
  fclose(f);
}
static void hub(uint8_t kph_, int8_t g, uint8_t w, uint8_t lk = 1) {
  TcHubPkt p = {}; memcpy(p.magic, "TCK1", 4); p.link = lk; p.kph = kph_; p.gear = g; p.warn = w; p.coolC = 90; p.volt10 = 140; p.rpm = 3240;
  onRecv(nullptr, (const uint8_t *)&p, sizeof p);
}
static void nav(const char *d, const char *s, uint8_t on = 1) {
  uint8_t a[512]; demoArrow(a);
  for (int c = 0; c < 4; c++) { TcNavPkt q = {}; memcpy(q.magic, "TCN1", 4); q.active = on; q.arrowId = on ? 7 : 0; q.chunk = c; q.meters = 400;
    strcpy(q.dist, d); strcpy(q.street, s); memcpy(q.data, a + c * 128, 128); onRecv(nullptr, (const uint8_t *)&q, sizeof q); }
}
static void cfg(uint8_t show, uint8_t size, uint8_t flip, int rot, uint8_t bright = 0) {
  TcHudPkt p = {}; memcpy(p.magic, "TCD1", 4); p.show = show; p.size = size; p.flip = flip; p.rotDeg = rot; p.brightPct = bright;
  onRecv(nullptr, (const uint8_t *)&p, sizeof p); cfgStep(g_fakeMs);
}
static void shot(const char *name) { toastUntil = 0; render(g_fakeMs); dump(name); }
int main() {
  system("mkdir -p tools/preview/build/hud_ppm");
  setup(); g_fakeMs = 10000; flipMode = 0;
  const uint8_t ALL = HUD_SPEED | HUD_GEAR | HUD_NAV;
  char n[64];
  for (int size = 0; size < 3; size++) {
    cfg(ALL, size, 0, 0); hub(80, 3, 0); nav("", "", 0); snprintf(n, sizeof n, "a%d-speed-gear", size); shot(n);
    hub(80, 3, 0); nav("0.3 MI", "TOWARD MAIN ST"); snprintf(n, sizeof n, "b%d-with-directions", size); shot(n);
    hub(180, 6, 1); nav("500 FT", "UNIVERSITY AVE NORTHWEST EXIT"); snprintf(n, sizeof n, "c%d-worst-112mph-long-street-warning", size); shot(n);
    cfg(HUD_SPEED, size, 0, 0); hub(180, 6, 0); nav("", "", 0); snprintf(n, sizeof n, "d%d-speed-only-112", size); shot(n);
    cfg(ALL | HUD_RPM | HUD_COOLANT, size, 0, 0); hub(80, 3, 0); nav("", "", 0); snprintf(n, sizeof n, "e%d-speed-gear-rpm-coolant", size); shot(n);
    cfg(HUD_GEAR, size, 0, 0); hub(80, 3, 0); snprintf(n, sizeof n, "f%d-gear-only", size); shot(n);
  }
  cfg(ALL, 1, 0, 20); hub(80, 3, 0); nav("0.3 MI", "TOWARD MAIN ST"); shot("g-turned-20");
  cfg(ALL, 1, 1, 0); shot("h-flip-top-bottom");
  cfg(ALL, 1, 0, 0); hub(0, -1, 0, 0); nav("", "", 0); shot("i-no-car-data");
  hubAt = 0; shot("j-no-link");
  cfg(0, 1, 0, 0); hub(80, 3, 0); shot("k-nothing-chosen");
  return 0;
}
