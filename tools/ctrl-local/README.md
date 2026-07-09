# Local Ctrl web tool

A minimal, self-contained alternative to the official Ctrl web app, for
experimenting with custom configuration features over WebUSB. It exposes:

- The mouse/gyro sensitivity presets (`SENS_MOUSE`) as a live slider.
- The gyro acceleration curve (`GYRO_ACCEL_CURVE`, custom firmware feature):
  speed-dependent sensitivity that ramps from a *slow* multiplier to a *fast*
  multiplier as angular speed moves between two thresholds, with a live curve
  preview. The multiplier stacks on top of the sensitivity preset. Requires
  firmware built from this branch.
- Gyro recording (`GYRO_STREAM`, custom firmware feature): the Record button
  streams per-tick samples (angular speed, applied curve multiplier, mouse
  x/y output) while the gyro is engaged. Play an aim-training scenario while
  recording, then the tool overlays your time-at-speed distribution on the
  curve chart — showing exactly where your aiming speeds sit relative to the
  slow/fast thresholds — plus a speed-over-time graph (peak per time slice,
  with the thresholds as dashed reference lines) that makes flicks and
  tracking phases visually distinct, and reports p50/p90/p99 speeds. Export
  CSV for deeper analysis.
- Scroll button behavior (`SCROLL_BUTTONS`, custom firmware feature): global
  mode (realistic multi-notch *flick* or plain *single trigger*), notches per
  flick and the flick duration window (min-max ms), plus a per-profile
  override (Global / Single / Flick) stored in each profile's meta section —
  e.g. flick on the desktop profile but single trigger on an FPS profile
  where the buttons are rebound to grenades.
- The active profile (`ACTIVE_PROFILE`, custom firmware feature): shown in
  the connect panel and highlighted in the per-profile grid, updated live
  when you switch profiles on the controller.

All sliders have a paired number field for exact values; typed values may
exceed the slider range up to the wire-format limits (25.5x multipliers,
655.35 dps thresholds with 0.01 dps resolution).

No build step, no dependencies: everything is in `index.html`.

## Run it

WebUSB requires a secure context, and `http://localhost` counts as one.
Serve the directory with any static server:

```sh
python3 -m http.server 8917 --directory tools/ctrl-local
```

Then open <http://localhost:8917> in Chrome or Edge (Firefox and Safari do
not support WebUSB). If the server runs inside WSL2, opening the page in the
Windows browser works as-is thanks to WSL localhost forwarding — and since the
controller is plugged into Windows, the browser talks to it directly, no
usbipd needed.

1. Plug the controller in (wired mode).
2. Close the official Ctrl app tab if it is connected — only one page can
   claim the USB interface at a time.
3. Click **Connect controller** and pick the device in the browser prompt.
4. Drag the slider. The value applies immediately (`gyro.c` reads it every
   cycle), and the controller echoes a `CONFIG_SHARE` back as confirmation,
   shown in the log panel along with regular firmware logs.

The three presets are the same ones cycled from the controller itself
(LED left / up / right). The slider edits the selected preset and makes it
the active one.

## How it works

The firmware exposes a WebUSB vendor interface (interface 1, endpoints
`0x04` out / `0x83` in) speaking the Ctrl protocol: 64-byte packets of
`[protocol flags, device id, message type, payload size, payload...]`.
See `docs/ctrl_protocol.md` for the full message catalogue and
`src/headers/ctrl.h` for the payload structs.

The slider sends `CONFIG_SET` for config index `SENS_MOUSE` with the active
preset index and the three preset values scaled ×10 (one byte each, so the
usable range is 0.1–25.5).

## The gyro acceleration curve

Firmware side (all in this branch):

- `GYRO_ACCEL_CURVE` config index 11 (`src/headers/ctrl.h`), handled in
  `ctrl_config_set()`/`ctrl_config_share()` (`src/ctrl.c`).
- Stored in the NVM config as `gyro_accel_mode` + 4 bytes
  (`src/headers/config.h`); zero mode (the value old saved configs read from
  what used to be padding) means disabled, so no config version bump and no
  calibration wipe.
- Applied in `gyro_accel_curve()` (`src/gyro.c`), called from
  `Gyro__report_incremental()`: the multiplier is interpolated from the raw
  angular speed magnitude and stacks with the sensitivity preset.
- Wire format: mode (0=off, 1=linear ramp), then slow multiplier ×10 and fast
  multiplier ×10 (one byte each), then slow and fast thresholds as uint16
  little-endian in dps ×100 (0.01 dps resolution, max 655.35 dps).
  Thresholds are converted to raw gyro units with 32768 raw = 500 dps (IMU0
  full scale, see `imu_init()`).

Flash the rebuilt firmware (`make DEVICE=alpakka_lite && make load`), then
tune it live from the page while moving the controller.

## Scroll buttons

Firmware side (all in this branch, Alpakka Lite only):

- `SCROLL_BUTTONS` config index 12: global mode (0=flick, 1=single trigger),
  notches per flick (1-24), and the flick total duration window in ms (two
  bytes, 10-255). Stored in 4 former padding bytes of the NVM config; zeros
  (old configs) mean the built-in defaults (flick, 7 notches, 50-70 ms).
- Per-profile override: `scroll_override` byte at offset 28 of the profile
  meta section (0=use global, 1=single, 2=flick). Old profiles read 0, so no
  profile version bump. The page fetches each profile's meta on connect
  (named rows appear as they load) and writes overrides back with
  `SECTION_SET` — read-modify-write, so names and versions are preserved.
- Behavior lives in `profile.c`: flicks interpolate the measured wheel gap
  shape to the configured notch count and rescale it into the configured
  duration window; single-trigger mode presses on the press edge and releases
  on the release edge, so hold bindings work like a normal button.

## Extending

- **Other global settings** (deadzone, touch sensitivity, ...) are more
  `CONFIG_GET`/`CONFIG_SET` indexes, see `Ctrl_cfg_type` in `ctrl.h`.
- **Per-profile settings** such as the thumbstick acceleration curve
  (`accel_curve` in `CtrlThumbstick`, applied by `felix_curve()` in
  `thumbstick.c`) use `SECTION_GET`/`SECTION_SET`: read the 58-byte section,
  modify the byte(s), write it back. The firmware reloads the profile
  immediately.
- Genuinely new behaviors follow the same pattern as the gyro accel curve:
  add a config index or section field in `ctrl.h`, handle it in
  `ctrl_config_set()`/`ctrl_config_share()` (`src/ctrl.c`), then drive it
  from here.
