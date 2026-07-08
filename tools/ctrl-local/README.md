# Local Ctrl web tool

A minimal, self-contained alternative to the official Ctrl web app, for
experimenting with custom configuration features over WebUSB. Currently it
exposes the mouse/gyro sensitivity presets (`SENS_MOUSE`) as a live slider.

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

## Extending

- **Other global settings** (deadzone, touch sensitivity, ...) are more
  `CONFIG_GET`/`CONFIG_SET` indexes, see `Ctrl_cfg_type` in `ctrl.h`.
- **Per-profile settings** such as the thumbstick acceleration curve
  (`accel_curve` in `CtrlThumbstick`, applied by `felix_curve()` in
  `thumbstick.c`) use `SECTION_GET`/`SECTION_SET`: read the 58-byte section,
  modify the byte(s), write it back. The firmware reloads the profile
  immediately.
- Genuinely new behaviors (e.g. a differently shaped gyro response curve)
  need a firmware-side value to exist first: add a config index or section
  field in `ctrl.h`, handle it in `ctrl_config_set()`/`ctrl_config_share()`
  (`src/ctrl.c`), then drive it from here.
