// PC test for src/ratio_guard.h (no board needed):  firmware/test_host/run.sh
// 1. The SHARED VECTORS: the same samples and answers as Car Home's RatioSteadyTest.sameAnswersAsTheKnob
//    (app/obd-core/src/test/java/com/smokiey21/dashknob/obd/RatioSteadyTest.java). Change one side = change both.
// 2. The manoeuvres from the review: coasting with the clutch pressed must never earn trust,
//    really driving in a gear must earn it within 3 s.
#include <cmath>
#include <cstdio>
#include "../src/ratio_guard.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

// 2011 tC 6MT, rpm per km/h; classification like Car Home's GearEstimator (12 % window, not past the midpoint, 3-sample debounce)
static const double TC[7] = {0, 115.7, 67.0, 45.1, 33.7, 28.8, 23.9};
static int classify(double rpm, double kmh) {
  if (kmh < 8 || rpm < 400) return 0;
  double r = rpm / kmh; int best = 0; double bestD = 1e9;
  for (int g = 1; g <= 6; g++) { double d = fabs(log(r / TC[g])); if (d < bestD) { bestD = d; best = g; } }
  if (bestD > log(1.12)) return 0;
  for (int g = 1; g <= 6; g++) { if (g == best) continue; double mid = sqrt(TC[g] * TC[best]); if (TC[g] > TC[best] ? r > mid : r < mid) return 0; }
  return best;
}
struct Debounce { int lastRaw = 0, run = 0, shown = 0; int update(int raw) { if (raw == lastRaw) run++; else { lastRaw = raw; run = 1; } if (run >= 3) shown = raw; return shown; } };

// longest trusted time seen while slowing from kmh0 at decel m/s2 with the engine at a fixed rpm (clutch pressed); frames at 5 Hz
static uint32_t coastMaxTrust(int rpm, double kmh0, double decel) {
  RatioGuard g; Debounce d; uint32_t worst = 0;
  for (uint32_t t = 0;; t += 200) {
    double kmh = kmh0 - decel * 3.6 * t / 1000.0; if (kmh < 10) break;
    int kph = (int)lround(kmh);
    uint32_t tr = g.feed(t, rpm, kph, (uint8_t)d.update(classify(rpm, kph)));
    if (tr > worst) worst = tr;
  }
  return worst;
}

int main() {
  { // shared vectors: {t ms, rpm, km/h, ratio gear, trusted ms}
    static const long V[][5] = {
      {0, 2255, 50, 3, 0}, {100, 2255, 50, 3, 100}, {600, 2300, 51, 3, 600}, {1500, 2345, 52, 3, 1500}, {1600, 2400, 52, 3, 1600},
      {1700, 2500, 52, 3, 0}, {1800, 2500, 52, 3, 100}, {1900, 1000, 40, 5, 0}, {2000, 1400, 58, 6, 0}, {2500, 1400, 57, 6, 500},
      {3000, 1400, 55, 6, 0}, {3100, 1400, 55, 5, 0}, {3200, 1400, 0, 5, 0}, {3300, 3000, 26, 1, 0}, {5000, 3010, 26, 1, 1700},
      {5100, 3010, 26, 0, 0}, {5200, 3010, 26, 7, 0}, {5300, 3010, 26, 1, 0}, {5400, 3010, 26, 1, 100}};
    RatioGuard g;
    for (auto &v : V) { uint32_t got = g.feed((uint32_t)v[0], (int)v[1], (int)v[2], (uint8_t)v[3]); CHECK(got == (uint32_t)v[4], "vector t=%ld: trusted %lu, expected %ld", v[0], (unsigned long)got, v[4]); }
  }
  CHECK(RATIO_MIN_RPM == 1100 && RATIO_TRUST_MS == 1500, "numbers differ from Car Home's RatioSteady / GearSource");
  // clutch pressed, lever untouched: never trusted
  CHECK(coastMaxTrust(800, 50, 1.0) == 0, "warm idle coast from 50 earned %lu ms", (unsigned long)coastMaxTrust(800, 50, 1.0));
  CHECK(coastMaxTrust(800, 50, 0.5) == 0, "gentle warm idle coast earned trust");
  CHECK(coastMaxTrust(750, 60, 1.5) == 0, "coast from 60 earned trust");
  CHECK(coastMaxTrust(1400, 70, 1.0) < RATIO_TRUST_MS, "cold fast idle coast, braking: trusted for %lu ms", (unsigned long)coastMaxTrust(1400, 70, 1.0));
  // KNOWN GAP (accepted, in the build record): on a cold fast idle (above 1100 rpm) a SLOW coast, about 0.5 m/s2 or
  // less, can hold one ratio for 1.5 s (measured here: 1.6 s at 1400 rpm). rpm / speed alone cannot tell that from a gear.
  printf("info: cold fast idle 1400 rpm, 0.5 m/s2 coast is trusted for up to %lu ms (known gap)\n", (unsigned long)coastMaxTrust(1400, 70, 0.5));
  { // really in 3rd, accelerating gently: trusted within 3 s, and stays trusted
    RatioGuard g; Debounce d; long first = -1; uint32_t tr = 0;
    for (uint32_t t = 0; t <= 6000; t += 200) {
      int kph = (int)lround(50 + t / 1000.0 * 2), rpm = (int)lround(TC[3] * kph);
      tr = g.feed(t, rpm, kph, (uint8_t)d.update(classify(rpm, kph)));
      if (first < 0 && tr >= RATIO_TRUST_MS) first = (long)t;
    }
    CHECK(first >= 0 && first <= 3000, "3rd gear trusted at %ld ms", first);
    CHECK(tr >= RATIO_TRUST_MS, "3rd gear lost its trust while still in gear");
  }
  { // millis() wrap-around must not break the time
    RatioGuard g; g.feed(0xFFFFFF00u, 2255, 50, 3);
    CHECK(g.feed(0x00000200u, 2255, 50, 3) == 0x300u, "wrap-around");
  }
  printf(fails ? "ratio_guard: %d FAILED\n" : "ratio_guard: all checks passed\n", fails);
  return fails ? 1 : 0;
}
