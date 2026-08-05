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
| 14   | `PIN_START_2`       | Microswitch: mode (also driven by passthrough) |
| 15   | `PIN_SELECT_2`      | Microswitch: share/capture (also driven by passthrough) |
| 16   | `PIN_DPAD_UP`       | Microswitch: dpad up (also driven by passthrough) |
| 17   | `PIN_DPAD_RIGHT`    | Microswitch: dpad right (also driven by passthrough) |
| 18   | `PIN_SCROLL_UP`     | Microswitch: scroll-wheel flick up (scroll only, not ctrl-app bound) |
| 19   | `PIN_SCROLL_DOWN`   | Microswitch: scroll-wheel flick down |
| 20   | —                   | PIO-USB host D− (implied by `PIN_USB_PINOUT 1`, i.e. DM = DP − 1) |
| 21   | `PIN_USB_DP`        | PIO-USB host D+ (passthrough gamepad port, driven by core1) |
| 22   | `PIN_DPAD_LEFT`     | Microswitch: dpad left (also driven by passthrough) |
| 25   | `PIN_LED_BOARD`     | Board status LED (the Pico's onboard LED) |

Unused GPIOs: 1, 6, 9, 23, 24, 26–29 (on a regular Pico, 23/24 are reserved
for the onboard regulator and VBUS sense).

Everything else from the upstream Alpakka (thumbsticks, ABXY, triggers,
home, etc.) is `PIN_VIRTUAL` — sourced from the passthrough gamepad rather
than physical inputs — or `PIN_NONE`.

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
- No ADC is used: the lite build has no analog thumbsticks, so GPIO 26–29
  are free.

## Other boards (e.g. Waveshare RP2350-Zero)

The firmware already builds for RP2350 (`BOARD=pico2`, see the readme), and
the vendored Pico SDK ships a board definition for the RP2350-Zero, so
prefer building with:

```
DEVICE=alpakka_lite BOARD=waveshare_rp2350_zero make
```

Caveats when wiring an RP2350-Zero with the pin map above:

- **GPIO 16 is not usable**: on the Zero it is hardwired to the onboard
  WS2812 RGB LED and not broken out. `PIN_DPAD_UP` must be remapped in
  `pin.h` to a free GPIO (1, 6, 9, or 26–29).
- **GPIO 17–22 and 25 are rear solder pads** on the Zero, not edge pins.
  They work, but if you'd rather stay on the castellated edge pins, the
  free pins listed above can take the remapped functions; the PIO-USB pair
  needs two consecutive GPIOs, e.g. 26/27 or 28/29 (adjust `PIN_USB_DP`
  and `PIN_USB_PINOUT` accordingly).
- **No plain status LED**: the Zero's only LED is the WS2812, which
  `led.c` cannot drive via `gpio_put`. GPIO 25 is an ordinary pad there,
  so either wire an external LED (GPIO → resistor → LED → GND) or accept
  losing the status LED.
- GPIO 23/24 are regular free GPIOs on the Zero (unlike the Pico).
- Flash is 4&nbsp;MB; the config/NVM area at `NVM_CONFIG_ADDR`
  (0x001D0000 ≈ 1.8&nbsp;MB) fits fine.
