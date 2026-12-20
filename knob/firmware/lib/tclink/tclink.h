// tC cabin link (2026-11-28): shift knob <-> climate-knob screens over ESP-NOW (Wi-Fi radio, no router, no pairing).
// The KNOB is the hub: it broadcasts a HUB packet 5x a second. Each climate screen broadcasts a CLIM packet once a second
// and at once when its centre button is pressed. Both sides ignore anything without their magic. Plain broadcast:
// nothing secret travels here (colours, brightness, warnings, speed/rpm, button presses).
// Channel: the knob stays on its Wi-Fi channel (6, or the home network's while test mode has joined one); a climate
// screen that hears nothing for 3 s steps through channels 1-13 until it finds the knob again.
#pragma once
#include <stdint.h>

#define TCLINK_CHANNEL 6

struct __attribute__((packed)) TcHubPkt {
  char magic[4];        // "TCK1"
  uint8_t seq;
  uint8_t pri[3], sec[3];   // colour scheme
  uint8_t bright;           // the knob's own screen brightness right now (0..255): climate screens match it
  uint8_t night;            // 1 = night
  uint8_t warn;             // bit0 coolant hot, bit1 voltage low, bit2 voltage high (same as protocol v2 WARN)
  uint8_t link;             // 1 = live car data in the fields below
  uint16_t rpm;
  uint8_t kph;
  int8_t gear;              // knob display code: -1 none, 0 N, 1..6, 7 '-', 8 R
  int16_t coolC;            // -100 = unknown
  uint8_t volt10;           // 0 = unknown
};

// (2026-11-29, HUD) Turn-by-turn from the knob (which gets it from Car Home over BLE): sent right after each HUB packet
// while a route is live, one quarter of the 64x64 1-bit arrow per packet (a whole arrow every 0.8 s); once a second
// with active = 0 when there is no route. Climate screens ignore it (magic + size).
struct __attribute__((packed)) TcNavPkt {
  char magic[4];        // "TCN1"
  uint8_t active;           // 1 = a route is live
  uint8_t arrowId;          // 0 = no arrow; changes when the arrow changes
  uint8_t chunk;            // 0..3: which 128 bytes of the arrow (rows chunk*16 .. +15, 8 bytes a row, MSB = left pixel)
  uint16_t meters;          // 0xFFFF = unknown
  char dist[13];            // "0.3 MI"
  char street[33];          // "MAIN ST"
  uint8_t data[128];
};

// 2026-12-19 (knob 3.0.10.0, HUD 1.1.0): head-up display settings chosen on the head unit (Car Home Settings > Head-up
// display -> knob INFO type 3 -> this packet every 2 s). The HUD applies a packet only when its settings differ from the
// last packet it applied, so the BOOT-button flip on the HUD itself is not undone every 2 s.
enum : uint8_t { HUD_SPEED = 1, HUD_GEAR = 2, HUD_NAV = 4, HUD_RPM = 8, HUD_COOLANT = 16 };
struct __attribute__((packed)) TcHudPkt {
  char magic[4];        // "TCD1"
  uint8_t seq;
  uint8_t show;             // HUD_* bits (warnings always show)
  uint8_t size;             // 0 normal, 1 large, 2 extra large
  uint8_t flip;             // 0 none, 1 top-bottom, 2 left-right, 3 both; 255 = leave the HUD's own choice
  int16_t rotDeg;           // picture turned clockwise, 0..359
  uint8_t brightPct;        // 10..100; 0 = full by day, dim at night (the HUD's own rule)
};
static const int TC_HUD_CFG_LEN = 6;    // INFO type 3 body = TcHudPkt from `show`

struct __attribute__((packed)) TcClimPkt {
  char magic[4];        // "TCC1"
  uint8_t role;             // 0 fan knob (centre = rear defrost), 1 mode knob (recirculate), 2 temperature knob (A/C)
  uint8_t event;            // 0 hello, 1 centre button pressed
  uint8_t on;               // the centre function's state after the event: 0 off, 1 on, 255 = pressed, state unknown (knob shows just the name)
                            // (climate build 5+) 255 = pressed / state unknown (no lamp-sense wire yet); 0/1 only when really sensed
  uint8_t fw;               // climate firmware build
  uint8_t pressId;          // (climate build 4+) counts centre presses; each press is sent 3 times, the knob counts it once
};

// ======================================================================================================================
// (2026-12-11) GAUGE BOX: three 1.43" screens under the climate knobs (gauge-row/firmware). The knob stays the hub.
// Knob -> gauges: TCK1 (above) + TCF1 car info 1x a second + TCM1 music on change / every 2 s + TCA1 motion 10x a
// second (spirited faces only need it) + TCP1 while "pair gauges" is on. Gauges -> knob: TCG1 (hello 1 Hz, touches).
// Unknown values use the marker named on each field. All little-endian. Old screens ignore these (magic + size).
// NOT YET SENT by any knob firmware (knob 3.0.8.x is the next step); the gauge firmware shows "--" until then.

struct __attribute__((packed)) TcCarPkt {
  char magic[4];        // "TCF1"
  uint8_t seq;
  uint8_t fuelPct;          // tank 0..100, 255 = unknown
  uint16_t rangeMi;         // 0xFFFF = unknown
  uint16_t tripMi10;        // miles x 10 this trip, 0xFFFF = unknown
  uint16_t tripMpg10;       // mpg x 10 this trip, 0xFFFF = unknown
  uint16_t tripMin;         // minutes driven this trip, 0xFFFF = unknown
  int16_t svcMi;            // miles to the most urgent service item (negative = overdue), 0x7FFF = none / unknown
  char svcName[16];         // "OIL CHANGE"
  uint8_t svcId;            // Car Home's service item id (sent back with GEV_SERVICE_DONE)
  uint8_t dtcCount;         // stored + pending fault codes, 255 = never read
  char dtc[6];              // first code "P0420"
  char dtcText[44];         // plain English, "Catalytic converter not cleaning well"
  uint8_t dtcSafe;          // 1 = safe to drive, 0 = get it checked now, 255 = unknown
  uint8_t restV10;          // battery resting volts x 10 before the last start, 0 = unknown
  uint8_t crankV10;         // lowest volts x 10 while cranking, 0 = unknown
  int8_t iatC;              // intake air C, -128 = unknown
  uint8_t loadPct;          // engine load, 255 = unknown
  uint8_t throttlePct;      // 255 = unknown
  int8_t timingDeg;         // ignition advance, -128 = unknown
  uint8_t psi[4];           // tires FL FR RL RR, 0 = unknown
  uint8_t hour, minute;     // head unit clock (24 h), 255 = unknown
  uint8_t month, day, wday; // 1..12, 1..31, 0 Sun..6 Sat; 0 / 0 / 255 = unknown
  int8_t outC;              // outside air C, -128 = unknown
  uint8_t driveMode;        // 0 cruise, 1 spirited, 2 night
  uint8_t lightsPct;        // cabin lights brightness 0..100 (0 = off), 255 = no lights linked
  uint8_t lightsRgb[3];     // current cabin light colour
  uint16_t sprintMs;        // last 0-60 time ms, 0 = none
  uint16_t sprintBestMs;    // best 0-60 ms, 0 = none
  uint8_t sprintArmed;      // 1 = stopped and ready to time
};

struct __attribute__((packed)) TcMusicPkt {
  char magic[4];        // "TCM1"
  uint8_t playing;          // 1 playing, 0 paused / stopped
  uint16_t posS, durS;      // seconds; durS 0 = unknown (no progress ring)
  char title[48];           // ASCII only (Car Home folds accents), "" = nothing playing
  char artist[32];
  char source[16];          // "SPOTIFY", "RADIO"
};

struct __attribute__((packed)) TcMotionPkt {
  char magic[4];        // "TCA1"
  int16_t gxMilli, gyMilli; // lateral (+ right) / longitudinal (+ accel), milli-g, from the knob's IMU
  uint16_t peakMilli;       // highest total this drive
};

struct __attribute__((packed)) TcPairPkt {
  char magic[4];        // "TCP1": the knob is in "pair gauges" mode; a gauge in PAIR saves the sender's MAC
  uint8_t channel;
  uint8_t secsLeft;
};

enum : uint8_t { GEV_HELLO = 0, GEV_PLAY = 1, GEV_NEXT = 2, GEV_PREV = 3, GEV_LIGHT_COLOUR = 4, GEV_LIGHT_TOGGLE = 5,
                 GEV_DRIVE_MODE = 6, GEV_SERVICE_DONE = 7, GEV_PAIRED = 8 };
struct __attribute__((packed)) TcGaugePkt {
  char magic[4];        // "TCG1"
  uint8_t pos;              // 0 left, 1 centre, 2 right, 255 = not set
  uint8_t fw;               // gauge firmware build
  uint8_t event;            // GEV_*
  uint8_t arg;              // colour index 0..7 / drive mode / service id
  uint8_t pressId;          // each touch is sent 3 times; the knob acts once per id
  uint8_t paired;           // 1 = this gauge only listens to one knob
};
