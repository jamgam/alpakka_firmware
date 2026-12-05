# Alpakka Lite Firmware (jamgam fork)

*Firmware for the [Alpakka Lite](https://github.com/steviegalluscio/alpakka-lite)
controller on a Raspberry Pi Pico, Pico 2 or Waveshare RP2350-Zero. A fork of
[steviegalluscio's Alpakka Lite firmware](https://github.com/steviegalluscio/alpakka_firmware/tree/alpakka-lite),
itself a fork of the [Input Labs Alpakka firmware](https://github.com/inputlabs/alpakka_firmware).*

## Project links
- [Alpakka Lite hardware and build guide](https://github.com/steviegalluscio/alpakka-lite).
- [Upstream Alpakka Lite firmware](https://github.com/steviegalluscio/alpakka_firmware/tree/alpakka-lite).
- [This firmware](https://github.com/jamgam/alpakka_firmware) (branch `jamgam`). _(you are here)_
- [Ctrl app (jamgam fork)](https://github.com/jamgam/ctrl-app): the web
  configuration app, with pages for this firmware's own settings. The stock
  Ctrl app still works for everything upstream has.

## What this fork adds
- **Boards:** RP2350 (Raspberry Pi Pico 2, Waveshare RP2350-Zero, see
  [docs/pinout.md](docs/pinout.md)) next to the RP2040 Pico. RP2350 builds run
  from SRAM and measure touch in the background on a PIO state machine.
- **A true 1 kHz loop**, optionally locked to the USB frame, a separate mouse
  endpoint, and tick rates above 1 kHz for testing (`CFG_TICK_FREQUENCY=8000`).
- **Gyro:** LSM6DSV FIFO sampling, gyro fusion modes, per-chip alignment
  calibration (quick calibration bindable), an acceleration curve,
  real-world sensitivity (counts per 360), Local / World / Player coordinate
  spaces, gamepad-axis output with a deadzone, smoothing, yaw invert, and
  stream recording.
- **Buttons:** extra physical microswitches (7 modded switches with their own
  per-profile bindings, hold and double actions), scroll-wheel flick buttons,
  FLICK and SEQUENCE modifiers, and **profile layers** (alternate binding sets
  swapped by a button, below).
- **Passthrough:** a DS4-mode USB host driver (eg the Tegenaria Lite) with a
  live tester feed.
- **Fixes:** RP2350 flash timing, WebUSB log pacing and corrupt WebUSB
  packets, passthrough reliability (including held buttons briefly
  releasing).

The firmware reports version 1.2.0 so the Ctrl app accepts it.

## Getting the firmware
Prebuilt `.uf2` files for each board are attached to each
[release](https://github.com/jamgam/alpakka_firmware/releases), and to every
build in the repo's Actions tab:

| File | Board |
|---|---|
| `alpakka_lite_pico2_*.uf2` | Raspberry Pi Pico 2 (RP2350) |
| `alpakka_lite_rp2350-zero_*.uf2` | Waveshare RP2350-Zero |
| `alpakka_lite_pico_*.uf2` | Raspberry Pi Pico (RP2040); 1 profile layer, as 2 do not fit its RAM |

All are built for the LSM6DSV IMU at 1000 Hz. To flash: put the controller
in bootsel mode (Ctrl app > Tools > Restart in bootsel mode, or hold
Home+Select while plugging it in, or hold the board's BOOT button while
plugging it in) and copy the `.uf2` onto the drive that appears. Calibrate
afterwards ([manual](https://inputlabs.io/alpakka/manual/calibrate)).

## Ctrl protocol
The controller talks to the Ctrl web app over WebUSB. The spec at
[docs/ctrl_protocol.md](docs/ctrl_protocol.md) is the source of truth for
message framing, config/section indexes, and payload layouts.

- Firmware side: `src/headers/ctrl.h`, `src/headers/hid.h`, `src/ctrl.c`,
  `src/webusb.c`.
- App side (in the [ctrl-app fork](https://github.com/jamgam/ctrl-app)):
  `src/lib/ctrl.ts` mirrors the enums, `src/services/webusb.ts` handles
  transport.

When changing the protocol, update the spec and both implementations in
lockstep — the enum indexes must stay byte-for-byte identical.

## Supported developer operative systems
- GNU/Linux (and MacOS) - See [Development in Linux](https://inputlabs.io/devices/alpakka/manual/dev_unix).
- Windows - See [Development in Windows](https://inputlabs.io/devices/alpakka/manual/dev_windows).

## System dependencies
With `apt`, `rpm`, `pacman`, `brew`, or the equivalent package manager of your system, install:
- **gcc**
- **git**
- **cmake**

## Project dependencies
- `DEVICE=<device> make install`: Download and configure dependencies automatically.

## Compilation targets
- `alpakka_lite`: Alias for `alpakka_lite_dsv`.
- `alpakka_lite_dsv`: [Alpakka Lite](https://github.com/steviegalluscio/alpakka-lite) with LSM6DSV and Raspberry Pico.
- `alpakka_lite_ds3`: [Alpakka Lite](https://github.com/steviegalluscio/alpakka-lite) with LSM6DS3 and Raspberry Pico.

Default build (Raspberry Pi Pico 2 / RP2350, 1000 Hz tick rate):
```
DEVICE=alpakka_lite BOARD=pico2 CFG_TICK_FREQUENCY=1000 make
```
Other example usage:
```
DEVICE=alpakka_lite make
```
```
DEVICE=alpakka_lite CFG_TICK_FREQUENCY=500 CFG_IMU_TICK_SAMPLES=64 make
```

## Profile layers
Each profile stores several complete binding sets ("layers"), swapped on the
fly by a bindable action, and edited from the layer tabs on the app's profile
page. The default is 2 layers per profile on the RP2350; `CFG_PROFILE_LAYERS`
raises it, at the cost of 14 flash sectors and about 52 KB of RAM per extra
layer. The RP2040 build defaults to 1 layer (no switching), as 2 overflow its
RAM by about 13 KB; `BOARD=pico2` fits 3:
```
DEVICE=alpakka_lite BOARD=pico2 CFG_PROFILE_LAYERS=3 make
```
Layer 0 keeps the NVM slots profiles have always used, so changing this never
disturbs profiles already stored. See the "Profile layers" section of
[docs/ctrl_protocol.md](docs/ctrl_protocol.md) for the wire format and the
switching semantics.

## Pinout
GPIO assignments and wiring notes (including alternative boards such as the
Waveshare RP2350-Zero) are documented in [docs/pinout.md](docs/pinout.md).
The source of truth is `src/headers/pin.h`.

## Target board (RP2040 / RP2350)
Builds default to the RP2040 Raspberry Pi Pico. To build for the RP2350
Raspberry Pi Pico 2, pass `BOARD=pico2`; the Pico SDK then selects the
`rp2350` platform automatically.
```
DEVICE=alpakka_lite BOARD=pico2 make
```
Run `make clean` when switching boards, since the chip/platform is cached in
the `build/` directory.

RP2350 builds run entirely from SRAM (`copy_to_ram` binary type, copied from
flash at boot) instead of executing from flash through the XIP cache: with
the flash clock slowed for the overclock and both cores sharing the cache,
cache misses made up a large part of each tick. The image uses about 430 KB
of the 520 KB SRAM, leaving room for a third profile layer.

## Archiving builds
`build/alpakka.uf2` is overwritten by every build, so any build worth keeping
(anything flashed to hardware) is archived in `$ARCHIVE` (default
`~/alpakka-lite-firmware-builds`) before the next build clobbers it. That directory is the revert path: to go
back to an earlier firmware, put the controller in bootsel mode and copy the
archived `.uf2` over.

Builds are archived per board, in `pico2/` (`BOARD=pico2`) and `pico2-zero/`
(`BOARD=waveshare_rp2350_zero`) subfolders, each holding an
`alpakka_lite_<tick>hz_<chip>/` folder (e.g. `alpakka_lite_1000hz_rp2350/`).
`scripts/archive_builds.sh` does the whole job: it builds both boards at
1000 Hz (each in its own `build/archive-<board>` directory, leaving `build/`
alone) and writes the `.uf2` into that folder and the `.txt` and patches
described below into its `details/` subfolder:
```
sh scripts/archive_builds.sh <label> "<summary of what the build contains>"
```
`TICK=<Hz>` before the command builds and archives at another tick rate (into
that rate's `alpakka_lite_<tick>hz_rp2350/` folder), for test builds.
Older builds from before this layout sit at the top level or directly in the
board folders, under the old long names.

Name archived builds:
```
[dirty_]<label>-<commit>[-<n>].uf2
```
- `dirty_`: prefix when the working tree had uncommitted changes.
- `<label>`: short tag for what is being tried, e.g. `gyrostick`.
- `<commit>`: short SHA the build came from.
- `-<n>`: `-2`, `-3`... when the same label is archived again at the same
  commit, instead of overwriting. The build date is in the `.txt`.

Alongside each `.uf2`, write:
- `<same-name>.txt`: build command, device, board, tick rate, branch, commit,
  and a summary of what the build contains.
- `<same-name>.patch`: `git diff` output, for `-dirty` builds only. The SHA
  alone cannot reproduce a dirty build; the patch can (`git apply`).
- `<same-name>.ctrl-app.patch`: the same for the Ctrl app repo, when the build
  contains a protocol change (the script writes it whenever the app repo has
  uncommitted changes).

A build carrying a protocol change only works with the matching app build, so
record the app commit in the `.txt` — reverting firmware then also means
reverting the app.

## Development commands
- `DEVICE=<device> make`: Build compilation environment and build executables.
- `make rebuild`: Build executables again using cache (faster).
- `make load`: Load built .uf2 file into the Pico (requires bootsel mode or active session).
- `make reload`: Do both `rebuild` and `load` commands (for dev convenience).
- `make clean`: Delete previous build files.
- `make session`: Connect to UART serial stdio, and display controller log.

While having an active session:
- `make restart`: Restart the controller.
- `make bootsel`: Put the controller in bootsel mode.
- `make calibrate`: Calibrate thumbstick and IMUs.
- `make format`: Format NVM sector and reset to initial values.
- `make test`: Start a semi-manual testing procedure for the buttons and axis.

## Devkit button
- Single press: Restart the controller.
- Double press: Put the controller in bootsel mode.

Read the [Alpakka developer manual](https://inputlabs.io/devices/alpakka/manual/dev) for details about the **devkit** and more.
