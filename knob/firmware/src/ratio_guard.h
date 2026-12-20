// When may Car Home's ratio gear (engine speed / road speed) be TRUSTED against the lever sensor?  3.0.7.1.
// 3.0.7.0 said "the same gear 1-6 for a full second". That is also true while COASTING WITH THE CLUTCH PRESSED (every red
// light): the idling engine's rpm / speed sweeps through the 6th, 5th, 4th windows as the car slows, each for a second or
// two, and the lever's correct 3rd was overwritten 3 -> 6 -> 5 -> 4. A real gear holds rpm / speed itself still; a coast
// does not. So the trusted time only runs while the same gear is read, rpm / speed stays inside one narrow band
// (2 % + one whole-km/h step) and the engine is clearly above idle.
// MUST stay the same rule as Car Home's com.smokiey21.dashknob.obd.RatioSteady (obd-core): same numbers, same shared test vectors
// (firmware/test_host/ratio_guard_test.cpp here, RatioSteadyTest.java there). No Arduino code in this file: it also
// builds on the PC for that test.
#pragma once
#include <stdint.h>

static const int RATIO_MIN_RPM = 1100;          // below this the engine may be idling with the clutch pressed
static const uint32_t RATIO_TRUST_MS = 1500;    // trusted time before the ratio gear may correct the lever's slot

struct RatioGuard {
  uint8_t gear = 0;                             // the gear being timed, 0 = none
  uint32_t since = 0;
  float lo = 0, hi = 0;
  // One sample: the hub's ratio gear (0 = none / not valid) with the rpm and km/h it came with. Returns the trusted ms.
  uint32_t feed(uint32_t now, int rpm, int kph, uint8_t g) {
    if (g < 1 || g > 6 || rpm < RATIO_MIN_RPM || kph <= 0) { gear = 0; return 0; }
    float r = rpm / (float)kph, nlo = (gear && lo < r) ? lo : r, nhi = (gear && hi > r) ? hi : r;
    if (g != gear || nhi > nlo * (1.02f + 1.0f / kph)) { gear = g; since = now; lo = hi = r; return 0; }
    lo = nlo; hi = nhi;
    return now - since;
  }
};
