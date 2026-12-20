# Third-party parts

## Included in this tree

| What | Where | License | Source |
|---|---|---|---|
| Archivo (Bold, ExtraBold, Black) | pre-rendered into `knob/firmware/src/fonts.h` and `gauges/firmware/src/fonts_gauge.h`; used in the videos | SIL Open Font License 1.1 (`docs/licenses/OFL-Archivo.txt`) | https://github.com/Omnibus-Type/Archivo |
| JetBrains Mono SemiBold | in the firmware font headers | SIL OFL 1.1 (`docs/licenses/OFL-JetBrainsMono.txt`) | https://github.com/JetBrains/JetBrainsMono |
| Inter (Regular, SemiBold) | text in the videos | SIL OFL 1.1 (`docs/licenses/OFL-Inter.txt`) | https://github.com/rsms/inter |
| GFX Library for Arduino 1.6.4, PATCHED | `knob/firmware/lib/GFX_Library_for_Arduino/` (vendored, also used by the gauges) | BSD (Adafruit GFX origin), `license.txt` in the folder | https://github.com/moononournation/Arduino_GFX |

Why GFX Library for Arduino stays vendored: compared with the PlatformIO registry release 1.6.4, two files carry a
local patch: `src/databus/Arduino_ESP32SPI.cpp` and `Arduino_ESP32SPIDMA.cpp` call `spiFrequencyToClockDiv` with the
extra argument Arduino-ESP32 3.3.8+ needs (`GFX_SPI_CLOCK_DIV` macro). The upstream `examples/` folder is left out.

## Downloaded at build time (not in this tree)

| What | Used by | License |
|---|---|---|
| NimBLE-Arduino (h2zero) ^2.1.0 | knob firmware (PlatformIO `lib_deps`) | Apache 2.0 |
| SensorLib (lewisxhe) 0.3.1, pinned | knob + gauge firmware (`lib_deps`; touch + IMU drivers) | MIT |
| pioarduino platform-espressif32 / Arduino-ESP32 3.x / ESP-IDF | knob + gauge firmware | Apache 2.0 / LGPL 2.1 (Arduino core parts) |
