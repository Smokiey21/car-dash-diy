# DashKnob: a digital dash you can build

A touch-screen shift knob, three round gauges and a head-up display for a car, built from off-the-shelf round screens
and 3D-printed housings. It works **with or without an Android head unit**.

This repository holds the **build guide** (two short videos with captions only, a written step-by-step guide and a parts
list) and the **firmware** for the shift knob, the gauges and the head-up display. The head unit app and the printable
files are **not here yet**; they are being prepared and will be added to this same repository.

[![One swipe on the knob changes all three gauges](docs/images/showcase-preview.gif)](https://smokiey21.github.io/car-dash-diy/)

**▶ Watch both videos in your browser: https://smokiey21.github.io/car-dash-diy/**

## Watch

| Video | Length | What it shows |
|---|---|---|
| [Showcase](https://smokiey21.github.io/car-dash-diy/) | 1 min 16 s | What each part is and does, and how they connect |
| [Build it yourself](https://smokiey21.github.io/car-dash-diy/) | 2 min 10 s | Parts, printing, flashing, assembly, power, set-up. Pause on any card. |

GitHub does not play video files inside a repository, so the links open a small page where they play. The files
themselves are in [`video/`](video/).

Every screen in the videos is real: drawn frame by frame by the firmware's own code, and placed in pictures of the
real printed housings rendered from their CAD models. They are renders, not photos.

## Read

- **[Step-by-step guide](docs/GUIDE.md)**: the same steps as the build video, in text
- **[Parts list](docs/PARTS.md)**

| | | |
|---|---|---|
| ![Shift knob](docs/images/showcase-knob.png) | ![Head-up display](docs/images/showcase-heads-up.png) | ![Power](docs/images/build-power.png) |

## Firmware

Source for all three screens, built with [PlatformIO](https://platformio.org). The first build downloads the toolchain.

| Board | Folder | Build and flash over USB-C | Version |
|---|---|---|---|
| Shift knob, fed by the head unit app | `knob/firmware` | `pio run -e knob -t upload` | 3.0.11.0 |
| Shift knob alone, reading its own Bluetooth LE OBD adapter | `knob/firmware` | `pio run -e solo -t upload` | same source, **not road-tested** |
| Head-up display (a second 1.75" board) | `knob/firmware` | `pio run -e hud -t upload` | 1.2.0 |
| Each of the three gauges | `gauges/firmware` | `pio run -e bench -t upload` | build 8 |
| Bench demo with no car (fake revs and speed) | `knob/firmware` | `pio run -e sim -t upload` | |

Read this before you build:

- **The head unit app is not published yet.** The `knob` build shows live data only when that app feeds it, so until
  the app is here, the knob build you can actually run in a car is `solo`, and that one has not been road-tested.
  `sim` is the way to see the screens working on a bench today.
- The gauges and the head-up display only listen to the knob. They show "no link" until a knob is running nearby.
- Head-up display 1.1.0 ran in the test car. 1.2.0 (its accent colour follows the knob's colour scheme) compiles but
  has not been run on a board yet.
- All four knob variants and the gauge firmware were built from this exact tree. The knob's PC test suite
  (`knob/firmware/tools/preview/run.sh`) passes except two menu checks that are out of date with the current menu.
- On screen and over Bluetooth the knob calls itself "DashKnob". Radio packet names still start with "TC".
- Keep `knob/` next to `gauges/`: the gauge build uses the knob's `lib/` folder.

## How it connects

```
With a head unit:   OBD port -> Bluetooth OBD adapter -> head unit app -> shift-knob display -> gauges + head-up display
Without one:        OBD port -> Bluetooth OBD adapter -> shift-knob display -> gauges + head-up display
```

The screens are the same either way. The head unit adds music, turn-by-turn arrows, fuel and trip figures, and control
of the cabin lights.

## What has been tested, and what has not

Tested, on one car (a 2011 Scion tC, 6-speed manual) and one printer:

- the shift knob, the three gauges and the head-up display, running from the head unit app on Android 10
- the printed housings shown in the videos
- power from one 12 V to 5 V converter, through 2-wire connectors, to the gauges and the knob

Not tested yet:

- **the knob working alone, without a head unit.** That build exists but has not been driven. The guide marks it.
- **the fuse tap.** The test car feeds its converter from an added fuse panel. A fuse tap on a key-on fuse is the usual
  way to do the same thing without one.
- any other car, head unit or shifter thread (the knob is drawn for M12×1.25).

A shift knob is something you pull on while driving, and this adds wiring to a car. Check that the knob is tight, that
the wires have slack in every gear, and that every join is the right way round before you power a board.

## Licence

- Firmware source: [MIT](LICENSE).
- Videos, pictures and text: [Creative Commons Attribution 4.0](LICENSE-MEDIA.md).
- Third-party parts and their licences: [THIRD_PARTY.md](THIRD_PARTY.md).

Copyright (c) 2026 Smokiey21.

Scion and tC are trademarks of Toyota. This is a hobby project and is not made or endorsed by Toyota, Waveshare or any
other company whose parts it uses.
