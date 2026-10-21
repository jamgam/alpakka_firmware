# Alpakka Lite pinout

GPIO assignments for the `alpakka_lite` compilation targets. The source of
truth is the `DEVICE_ALPAKKA_LITE` block in `src/headers/pin.h`; this page
explains what each pin connects to electrically. Numbers are RP2040/RP2350
GPIO numbers (not physical Pico pin numbers).

## GPIO map

| GPIO | Define              | Connects to |
|------|---------------------|-------------|
| 0    | `PIN_FUNC`          | Devkit function button (defined, but no consumer in the lite build) |
| 2    | `PIN_SPI_CK`        | SPI0 SCK — IMU #0 |
| 3    | `PIN_SPI_TX`        | SPI0 MOSI — IMU #0 |
| 4    | `PIN_SPI_RX`        | SPI0 MISO — IMU #0 |
| 5    | `PIN_SPI_CS0`       | IMU #0 chip select |
| 7    | `PIN_TOUCH_IN`      | Touch surface sense input |
| 8    | `PIN_TOUCH_OUT`     | Touch surface drive output |
| 10   | `PIN_SPI_EXT_CK`    | SPI1 SCK — IMU #1 (`SPI_EXT` dual-channel mode) |
| 11   | `PIN_SPI_EXT_TX`    | SPI1 MOSI — IMU #1 |
| 12   | `PIN_SPI_EXT_RX`    | SPI1 MISO — IMU #1 |
| 13   | `PIN_SPI_CS1`       | IMU #1 chip select (routed to SPI1 by `GET_SPI_CHANNEL` in `bus.h`) |
| 14   | `PIN_START_2`       | Microswitch: mode (also driven by passthrough); shared with `EXTRA_BUTTONS` slot 6 (ER1) — see `docs/ctrl_protocol.md` Section data and the per-board section below |
| 15   | `PIN_SELECT_2`      | Microswitch: share/capture (also driven by passthrough) |
| 16   | `PIN_DPAD_UP`       | Microswitch: dpad up (also driven by passthrough) |
| 17   | `PIN_DPAD_RIGHT`    | Microswitch: dpad right (also driven by passthrough) |
| 18   | `PIN_SCROLL_UP`     | Microswitch: scroll-wheel flick up (scroll only, not ctrl-app bound) |
| 19   | `PIN_SCROLL_DOWN`   | Microswitch: scroll-wheel flick down |
| 20   | —                   | PIO-USB host D− (implied by `PIN_USB_PINOUT 1`, i.e. DM = DP − 1) |
| 21   | `PIN_USB_DP`        | PIO-USB host D+ (passthrough gamepad port, driven by core1) |
| 22   | `PIN_DPAD_LEFT`     | Microswitch: dpad left (also driven by passthrough) |
| 25   | `PIN_LED_BOARD`     | Board status LED (the Pico's onboard LED) |
| 26   | `PIN_ROTARY_A`      | Mouse-wheel encoder A — `pico2` only (face button A on the Zero) |
| 27   | `PIN_ROTARY_B`      | Mouse-wheel encoder B — `pico2` only (face button B on the Zero) |

Face buttons (`PIN_A`/`PIN_B`/`PIN_X`/`PIN_Y`) are wired on
`BOARD=waveshare_rp2350_zero` only — see the per-board section below.
On `BOARD=pico2` they're still `PIN_VIRTUAL`, unused GPIOs there are
1, 6, 9, 28, 29 (and 23/24, but see the caveat below — don't use those
for anything).

Everything else from the upstream Alpakka (thumbsticks, ABXY triggers
other than the face buttons, home, etc.) is `PIN_VIRTUAL` — sourced from
the passthrough gamepad rather than physical inputs — or `PIN_NONE`.

## Electrical notes

- **Microswitches** are active-low: wire each between the GPIO and GND.
  Internal pull-ups are enabled by the firmware (`button.c`, `profile.c`).
- **IMUs** (LSM6DSV or LSM6DS3 depending on target) sit on two independent
  SPI buses so both can be read simultaneously. Which physical sensor is
  "IMU 0" vs "IMU 1" can be flipped in software (`swap_gyros` config).
- **Touch** uses drive/sense RC timing between `PIN_TOUCH_OUT` and
  `PIN_TOUCH_IN` (see `touch.c`).
- **PIO-USB host port**: D+ and D− must be two *consecutive* GPIOs
  (Pico-PIO-USB requirement). `PIN_USB_PINOUT` selects the order:
  `0` → DM = DP + 1, `1` → DM = DP − 1. The port also needs 5&nbsp;V (VBUS)
  supplied to the downstream gamepad from the board's 5&nbsp;V rail.
- **Rotary encoder** (`pico2` only): a bare 3-pin mouse-wheel encoder
  (e.g. 9&nbsp;mm mouse scroll encoder) — outer pins to GPIO 26/27, middle
  (common) pin to GND (AGND, physical pin 33, is adjacent). No power pin;
  internal pull-ups are enabled by `rotary.c`. Swap A/B if the scroll
  direction is inverted. Actions come from the profile's rotary sections.
- No ADC is used: the lite build has no analog thumbsticks, so GPIO 26–29
  are plain digital pins — 26/27 are the rotary encoder and 28/29 are free
  on `pico2` (all four are face buttons on the Zero instead — see below).
- **GPIO 23/24 are not general-purpose on a genuine Pico/Pico 2**: 23 is
  wired to the onboard SMPS regulator's power-save mode select, and 24 is
  VBUS sense. Both are technically readable/writable as GPIO, but doing so
  fights with what's already wired to them on the board — don't repurpose
  either for a button or anything else on `pico2`. (The Zero's 23/24 don't
  have this conflict — see below.)

## Other boards (e.g. Waveshare RP2350-Zero)

The firmware already builds for RP2350 (`BOARD=pico2`, see the readme), and
the vendored Pico SDK ships a board definition for the RP2350-Zero, so
prefer building with:

```
DEVICE=alpakka_lite BOARD=waveshare_rp2350_zero make
```

Caveats when wiring an RP2350-Zero with the pin map above:

- **GPIO 16 is not usable**: on the Zero it is hardwired to the onboard
  WS2812 RGB LED and not broken out, so `PIN_DPAD_UP` is a hard conflict
  there (not just a preference) and is remapped to **GPIO 1** in `pin.h`,
  keyed off the SDK's `_BOARDS_WAVESHARE_RP2350_ZERO_H` board guard so a
  `BOARD=pico2` build is unaffected and keeps dpad-up on GPIO 16.
- **GPIO 17–25 are rear solder pads** on the Zero, not edge pins (this
  includes 23/24, confirmed on the physical board — they're free GPIOs
  unlike on the Pico, but still on the back). 17–22 and 25 are used as-is
  here (dpad left/right, scroll up/down, the PIO-USB passthrough pair,
  and the LED pin) — no electrical conflict, just less convenient to
  hand-solder. This intentionally uses up the rear-pad budget now so any
  future additions (e.g. more IMUs) only need the front castellated edge;
  23/24 are left free on the rear and aren't part of that front-edge plan.
- **No plain status LED**: the Zero's only LED is the WS2812, which
  `led.c` cannot drive via `gpio_put`. GPIO 25 is an ordinary pad there,
  so either wire an external LED (GPIO → resistor → LED → GND) or accept
  losing the status LED.
- **Face buttons**: `PIN_A`/`PIN_B`/`PIN_X`/`PIN_Y` are GPIO 26/27/28/29
  respectively — silicone domes replaced with physical microswitches,
  keyed off the same `_BOARDS_WAVESHARE_RP2350_ZERO_H` guard as the
  dpad-up remap, so `pico2` is unaffected and keeps them `PIN_VIRTUAL`.
- **No dedicated "M"/mode microswitch**: the Zero board ships with nothing
  wired to GPIO 14 by default. The pin itself (`PIN_START_2`) is *not*
  `PIN_NONE`'d, though: it's shared with `EXTRA_BUTTONS` slot 6 (ER1, see
  `docs/ctrl_protocol.md` Section data), and nulling the pin would also
  null ER1 for anyone who wires that switch. Physical control of GPIO 14
  always belongs to ER1's `EXTRA_BUTTONS` entry — the stock "M"/mode
  section is unconditionally virtual-only now (see `profile.c`'s
  `Profile__load_from_config`), never reading real hardware regardless of
  whether ER1's slot is bound to anything, so an unbound (mode 0) switch
  here just does nothing rather than falling back to stock "M" behavior.
  The only remaining "M" source is passthrough: a Tegenaria's vendor "mode"
  button (`gamepad.bits.mode` in `passthrough.c`) still drives the stock
  section's virtual press.
- **Reserved for future IMUs**: GPIO 6 and 9 are free, front-edge GPIOs,
  left unused so a future 3rd/4th IMU's chip-select lines can go there
  instead of the rear pads — one CS pin per IMU, sharing SPI0/SPI1 with
  IMU0/IMU1, is all that plan actually needs. `GET_SPI_CHANNEL` in
  `bus.h` will need extending to route the new CS pins to a bus.
- Flash is 4&nbsp;MB; the config/NVM area at `NVM_CONFIG_ADDR`
  (0x001D0000 ≈ 1.8&nbsp;MB) fits fine.
- **Power, from the board's own schematic** (`files.waveshare.com/wiki/RP2350-Zero/RP2350_Zero.pdf`):
  the 23-pin front header (`P1`) breaks out GPIO 0–15 and 26–29 (pins 1–20)
  plus, on pins 21–23, `3V3` / `GND` / `VBUS`. Unlike a genuine Raspberry Pi
  Pico, **there's no VSYS pin** — `VBUS` goes directly into an onboard
  3.3&nbsp;V LDO (`ME6217C33M5G`), so it *is* the external power input, not
  just a USB-sense line. To power this from a donor controller's battery/
  regulator: donor 5V → `P1` pin 23 (`VBUS`), donor GND → `P1` pin 22
  (`GND`, or the rear header `P2` pin 1, which is also GND). `P1` pin 21
  (`3V3`) is the LDO's *output* — don't feed power into it. Don't power via
  `VBUS` while a USB-C cable is also plugged in; both share that net with
  no isolation diode between them. The PIO-USB passthrough port's 5V need
  (see above) should tap this same `VBUS` net, since the board's own
  USB-C `VBUS` won't be live unless a cable is actually connected.
