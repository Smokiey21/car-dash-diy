# Step-by-step guide

The same steps as the [build video](../video/build-along.mp4). Parts are in the [parts list](PARTS.md).

> Tested on one car and one printer: a 2011 Scion tC and an Ender 3 with a 0.4 mm nozzle. Read
> "what has been tested, and what has not" in the [README](../README.md) first.

## 1. Print the parts

1. Use PCTG, PETG or ASA. PLA softens in a parked car in summer.
2. Knob: 0.20 mm layers, 4 walls, 40 % infill, no supports, an outer brim. About 3 hours for both halves.
3. Print the thread test rings first. The knob is drawn for an M12×1.25 shifter; check yours.
4. Head-up display puck: flat bottom on the bed, no supports.
5. Gauge box: two parts, the body and the face plate.

## 2. Flash each board first, on the bench

Do this before a board goes into its printed part: the USB port and the BOOT button are easy to reach now, and the
knob's housing has no USB opening.

1. Install [PlatformIO](https://platformio.org) on a computer and download this repository.
2. Connect the board with a USB-C cable.
3. In the board's firmware folder run the build for it (table in the [README](../README.md#firmware)), for example
   `pio run -e knob -t upload` in `knob/firmware` or `pio run -e bench -t upload` in `gauges/firmware`.
4. If the computer does not find the board, hold its BOOT button while you plug it in, then run the command again.
5. Check the screen comes on with the new firmware before you build it in.
6. Later updates need no cable: the gauges update over their own Wi-Fi page, the knob from the head unit.

*Ready-made firmware files and a browser flasher are not published yet.*

## 3. Build the shift knob

1. Screw the board into the cup from underneath: 3 × M2×6 into the board's own standoffs.
2. Plug the power lead into the board's 8-pin socket (5 V and ground).
3. Feed the lead out through the slot in the bottom of the base.
4. Push the cup straight down into the base. A key sets the angle, so the wires never twist.
5. Fit 2 × M3×20 up through the bottom of the base into the cup.
6. Thread it onto the shifter. Check the reverse collar moves freely and the wires have slack in every gear.

**Never feed 5 V into the header pins and plug in USB-C at the same time.**

## 4. Build the gauges

1. Seat the three screens in the face plate, glass forward.
2. Plug a right-angle USB-C pigtail into each board. The flat plug leaves room behind the screen.
3. Slide the face plate onto the body until its two tabs lock.
4. Leave the three pigtails' bare ends reachable. They are joined to the converter in the power step.

## 5. Build the head-up display

1. Drop the board into the puck, screen up. Its three standoffs land on the pads.
2. Fit 3 × M2×6 up through the floor of the puck.
3. Plug the USB-C cable in through the window in the side.
4. Stick the film inside the windscreen and tape the puck to the dash beneath it.

## 6. Power: one small converter, no custom fuse box

![Power diagram](images/build-power.png)

1. Everything runs on 5 V. One 12 V to 5 V converter powers the three gauges and the knob. The test car uses a 5 V, 3 A one.
2. 12 V in: a fuse tap in the car's own fuse panel, on a fuse that is only live with the key on. Fit the fuse the
   converter's instructions call for.
3. Ground the converter to a bare metal bolt on the body.
4. Fit a 2-wire plug-and-socket connector between the converter's 5 V output and each gauge's USB-C pigtail, so a screen
   can be unplugged later.
5. The knob gets the same kind of connector: 5 V and ground into the board's 8-pin socket. Run it down the shifter with
   slack for every gear.
6. Match 5 V to 5 V and ground to ground on every join. Check each one with a meter before a board is plugged in.
7. The head-up display is separate: its own USB-C cable to any USB power in the car.
8. Before closing anything up: key off, everything goes dark; key on, everything starts.

## 7. Link the gauges to the knob

1. Hold a gauge for 3 seconds. Its menu opens.
2. Tap PAIR. It finds the knob and remembers it.
3. Tap LEFT, CENTRE or RIGHT to say where that screen sits.
4. Repeat for the other two. From then on they start together.

## 8. Set up the head unit app

*The app is not published yet. These steps are how it is set up on the test car.*

1. Install the app and make it the home app, so it starts with the car.
2. Pair the OBD adapter and the knob in Android's Bluetooth settings.
3. In Settings, Devices: choose which one is the OBD adapter and which is the shift knob.
4. Allow notification access. That is what feeds the music card and the turn arrows.
5. Drive. It learns your gear ratios by itself from a few seconds of steady driving in each gear.

## 9. Set up the head-up display

1. Power it on the dash under the film.
2. Press BOOT to flip the picture until the reflection reads the right way round.
3. With a head unit: Settings, Gauges & HUD chooses what it shows, how big, and its angle.
4. Hold BOOT for 1 second for a demo with no car connected.

## 10. Without a head unit

The knob can read the OBD adapter itself and feed the gauges and the head-up display. You keep speed, revs, gear,
coolant, battery and warnings. You lose what the head unit adds: music, turn arrows, fuel and trip figures, light control.

**This standalone build exists but has not been road-tested yet.** This chapter will be completed once it has.
