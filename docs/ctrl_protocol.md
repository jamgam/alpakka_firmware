# Ctrl protocol

## Introduction

The Ctrl protocol is a minimalistic bidirectional communication protocol between the controller and the web app, using USB (WebUSB). For the purpose of exchanging data such as logging, configuration settings and profile mappings.

The exchange is performed with discrete packages of at most 64 bytes.

Both sides of the communication (USB host and USB device) are equally-levelled actors from the point of view of the protocol, both sides can initiate the communication (send a message) at any time.

There is no acknowledge when receiving messages at protocol level, though some messages could trigger a response message from the other side. In such cases the response message is asynchronous, and can happen at any time later or not happen at all. Is up to the "receiver" to determine adequate timeout values.

Verification and error correction is provided by the USB protocol.

Padding zeros to complete the 64 bytes may be used. Therefore the protocol avoids using zero as indexes for any of its enums.

## Package general structure

| Byte 0 | 1 | 2 | 3 | 4~63 |
| - | - | - | - | - |
| Protocol version | Device Id | Message type | Payload size | Payload

### Protocol flags

| Key | Index |
| - | - |
| NONE | 1 |
| WIRELESS | 2 |

### Device id

| Key | Index |
| - | - |
| ALPAKKA | 1
| KAPYBARA | 2

### Message type

| Key | Index |
| - | - |
LOG | 1
PROC | 2
CONFIG_GET | 3
CONFIG_SET | 4
CONFIG_SHARE | 5
SECTION_GET | 6
SECTION_SET | 7
SECTION_SHARE | 8
STATUS_GET | 9
STATUS_SET | 10
STATUS_SHARE | 11
PROFILE_OVERWRITE | 12
GYRO_STREAM | 13
PASSTHROUGH_SET | 14
PASSTHROUGH_STREAM | 15
STICK_MIX_PRESET_GET | 16
STICK_MIX_PRESET_SET | 17
STICK_MIX_PRESET_SHARE | 18

### Procedure index
Procedure index as defined in [hid.h](/src/headers/hid.h).

Custom procedures added by this firmware (mirrored in the app's `hid.ts`):

| Key                    | Index           | Notes |
| -                      | -               | -     |
| PROC_GYRO_INVERT_X     | PROC_INDEX + 44 | Bindable: invert the gyro X (yaw) mouse output while held, to keep tracking past the wrist's range of motion by reversing the controller. Cleared on release and on profile reset. |
| PROC_CALIBRATE_QUICK   | PROC_INDEX + 45 | Bindable: sub-second recalibration of the gyro bias and accel offsets (see Quick calibration). |
| PROC_GYRO_STREAM_START | PROC_INDEX + 50 | Start the untimed gyro stream (see the Gyro STREAM message). |
| PROC_GYRO_STREAM_STOP  | PROC_INDEX + 51 | Stop the untimed gyro stream. |
| PROC_GYRO_RECORD       | PROC_INDEX + 52 | Bindable: toggle a timed gyro recording (see the Gyro STREAM message). |
| PROC_LAYER_HOLD_1      | PROC_INDEX + 46 | Bindable: engage profile layer 1 while held (see Profile layers). |
| PROC_LAYER_HOLD_2      | PROC_INDEX + 47 | Bindable: engage profile layer 2 while held. |
| PROC_LAYER_TOGGLE_1    | PROC_INDEX + 48 | Bindable: latch profile layer 1 on, or back off if it is already on. |
| PROC_LAYER_TOGGLE_2    | PROC_INDEX + 49 | Bindable: latch profile layer 2. |
| MOUSE_SCROLL_FLICK_DOWN | PROC_INDEX + 53 (255) | Bindable: scroll wheel "flick" down (see Scroll flick actions below). Named as a mouse action (it pairs with `MOUSE_SCROLL_FLICK_UP`), but implemented as a procedure because it was the last unused index in the entire action space — the mouse range was already full. |

### Stick mix preset actions
`STICK_MIX_PRESET_1`~`STICK_MIX_PRESET_16` (in [hid.h](/src/headers/hid.h),
mirrored in the app's `hid.ts`) are bindable actions that select a global
stick mix preset (see Stick mix presets). There is no procedure index left, so
they are carved from the keyboard range, from the indexes above 115 this
firmware never defines: presets 1~11 are 116~126 (HID usages 0x74~0x7E,
Execute..Find) and presets 12~16 are 130~134 (after the volume keys). The
keyboard report only scans indexes up to 115, so they cannot reach the host.
These were the last 16 such indexes (153 aside; 1~2 were later taken by the
turn actions below, and 153 by `IMU_FUSION_CYCLE`).

### IMU fusion cycle action
`IMU_FUSION_CYCLE` (153, in [hid.h](/src/headers/hid.h), mirrored in the app's
`hid.ts`) is a bindable action that steps the `IMU_FUSION` config to the next
mode (3 wraps to 0), saves it, and pushes the new value to the app, for A/B
testing gyro modes without opening the app. Like the stick mix preset
actions it is carved from the keyboard range (after `KEY_LANG_9`), never
reaches the keyboard report, and release does nothing.
`hid_press` intercepts them before the HID state matrix; release does
nothing.

### Scroll flick actions
`MOUSE_SCROLL_FLICK_UP` (`MOUSE_INDEX + 11`, in [hid.h](/src/headers/hid.h))
and `MOUSE_SCROLL_FLICK_DOWN` (above) are bindable to any button like any
other action. Pressing a button bound to one fires the same decelerating
burst of scroll notches used by the dedicated Alpakka Lite scroll switches
(see `profile_scroll_flick` in profile.c), sharing that mechanism's
`SCROLL_BUTTONS` notches/min/max timing config, instead of a single tick per
press. Unlike `MOUSE_SCROLL_UP`/`MOUSE_SCROLL_DOWN`, releasing the button does
nothing — the burst is a fire-and-forget timed sequence.

These two actions consume the last free index in the mouse range and the
last free index in the procedure range respectively: no unused action index
remains anywhere in the protocol's action enum after this.

### Flick modifier (any NORMAL-mode button)
Since the action enum has no room left for more dedicated "flick" actions
(see above), applying the flick burst to an arbitrary bound action instead
goes through the `mode` byte, not the action enum: `ButtonMode.FLICK` (`64`,
in [button.h](/src/headers/button.h)) is a modifier bit on `NORMAL` mode,
mirroring how `IMMEDIATE`/`LONG` modify `HOLD`. A `CtrlButton`/
`CtrlExtraButton` mode byte of `NORMAL | FLICK` (`65`) makes
`Button__handle_normal` fire that button's actions via the same
`profile_scroll_flick` burst described above instead of a plain press, for
whatever actions are bound — not limited to scroll. Only `NORMAL` mode
checks this bit; the ctrl app only offers the "Flick" checkbox when a button
has no HOLD/DOUBLE/STICKY modifiers set.

### Sequence modifier (any NORMAL-mode button)
`ButtonMode.SEQUENCE` (`128`, in [button.h](/src/headers/button.h)) is another
modifier bit on `NORMAL` mode, for binding two clicks in a row with a gap
between them (e.g. games that only register the second key if it arrives
after the first has been processed). A `CtrlButton` mode byte of
`NORMAL | SEQUENCE` (`129`) makes `Button__handle_normal`, on press, click
`actions` (the primary action group), wait `sequence_delay`, then click
`actions_secondary` (the same group HOLD uses for its long-press actions),
instead of a plain press of `actions`. Like Flick, the whole sequence fires on
the press edge and self-manages its own release timing; the physical release
does nothing. `sequence_delay` is a `CtrlButton` field (in ctrl.h) in
`CTRL_SEQUENCE_DELAY_FACTOR` (10 ms) steps, giving a 0-2550 ms range; it's
carved from former padding, so profiles saved before this field existed read
as 0 (no delay). Only `NORMAL` mode checks this bit; the ctrl app only offers
the "Sequence" checkbox when a button has no HOLD/DOUBLE/STICKY/Flick
modifiers set.

### Config index
| Key                       | Index |
| -                         | -     |
| PROTOCOL                  | 1
| SENS_TOUCH                | 2
| SENS_MOUSE                | 3
| DEADZONE                  | 4
| LOG_MASK                  | 5
| LONG_CALIBRATION          | 6
| SWAP_GYROS                | 7
| TOUCH_INVERT_POLARITY     | 8
| GYRO_USER_OFFSET          | 9
| THUMBSTICK_SMOOTH_SAMPLES | 10
| GYRO_ACCEL_CURVE          | 11
| SCROLL_BUTTONS            | 12
| ACTIVE_PROFILE            | 13
| PROFILE_LAYERS            | 14
| STICK_MIX_PRESET_ACTIVE   | 15
| IMU_FUSION                | 16
| USB_SOF_LOCK              | 17
| USB_MOUSE_ENDPOINT        | 18

`LOG_MASK` payload: preset byte is a bitmask, `LOG_BASIC` (0) plus any of
`LOG_USB` (1), `LOG_TOUCH_SENS` (2), `LOG_WIRELESS` (4), `LOG_GYRO` (8, a short
`GYRO: flick` block per horizontal gyro-to-stick flick: physical rotation, the
in-game turn wanted and credited to the game, what was dropped, and the
stick settings in use, from
`gyro_trace_tick` in gyro.c). Off by default;
the app's log panel toggles bits so verbose logging doesn't cost anything in normal use.

`IMU_FUSION` payload: preset byte is the gyro range / fusion mode
(`ImuFusion` in [imu.h](/src/headers/imu.h)), no values:

| Mode | Gyro ranges | Output |
| - | - | - |
| 0 (default) | IMU0 ±500 dps, IMU1 ±125 dps | Crossfade on speed (original dual gyro) |
| 1 | Both ±500 dps | Per-axis average |
| 2 | Both ±1000 dps | Per-axis average |
| 3 | Both ±2000 dps | Per-axis average |

Out-of-range values (including configs saved before the field existed) mean
0. A change applies live: the chips switch range, the stored calibration is
rescaled (it is always measured in mode 0), and a noise measurement starts:
after 0.5 s, 2 s of continuous gyro output (the gyro is only read while
engaged, and a gap restarts the window) is logged as per-axis standard deviation in
dps for the fused output and each chip alone, or discarded if the controller
moved. Setting the active mode again re-runs the measurement. Pushed
unsolicited when changed on the controller (`IMU_FUSION_CYCLE`, below).

`USB_SOF_LOCK` payload: preset byte is 0 (free-running 1 kHz tick, default)
or 1 (tick locked to the USB start-of-frame), no values. Other values mean 0.
Applies live. When locked, each tick starts a fixed lead before the next
frame start, so its HID report is armed just before the host's next poll;
the lead covers the slowest tick-to-arm time plus 100 &micro;s (within
150&ndash;800 &micro;s), raised as soon as a tick runs longer and lowered to the
last second's slowest at the end of each second. Only active wired with a 1000 Hz tick
and while frames arrive; otherwise the regular schedule runs. With the
`LOG_USB` mask, the firmware logs once per second in both modes:

```
USB: frame lock=1 lead=513 reports=1000 busy=0 (first at tick -1) before frame=98-222 us, tick-to-arm max=413 us (sync=1 passthrough=2 profile=402 hid=12)
LOOP: buttons=8 sticks=33 gyro=352 touch=138 imu_read=149 | tick 1000 Hz (ran 1000 Hz): avg=230 max=415 us overruns=0
```

`before frame` is how long armed reports waited for the next frame start
(steady when locked, spread over 0&ndash;1000 &micro;s when free-running), `busy` the
ticks whose report found the endpoint still busy and was held back a tick
(`first at tick` is the tick of the second, 0&ndash;999, with the first one;
the line is printed at the end of tick 999, so busy at tick 0&ndash;2 is likely
the log line itself delaying the next tick).
The parenthesis splits the slowest tick-to-arm into the main loop sections
(`config_sync`, passthrough input, profile report, HID report).
The `LOOP:` line that follows (a separate line, log lines are cut at 255
characters) gives each profile section's slowest time over the second (each
section's own maximum, so they need not add up): buttons (including the extra
buttons and the I2C IO expander read), both thumbsticks, and the gyro, which
contains `touch` (the gyro's touch engage check) and `imu_read` (the SPI read
of both IMUs; 0 while the gyro is not engaged). Below 7.68 kHz (the gyro
ODR) `imu_read` is the FIFO read of each chip in turn; at or above it
(`IMU_DIRECT_READ`) both chips' gyro output registers are read at the same
time over their own SPI buses, which is much shorter. The last part is the whole
task's average and slowest time per tick at the build's `CFG_TICK_FREQUENCY`,
the rate the loop really ran at over those ticks (lower than the build rate
when ticks overrun, and then the lines come less than once a second), and
`overruns`, the ticks that ended past the next tick's start. Above
1000 Hz (a test build, eg `CFG_TICK_FREQUENCY=8000`) the frame lock is off,
reports still go out at most once per 1 ms frame, and `busy` counts the
extra ticks per frame; the section and tick times are what such a build is
for.

`USB_MOUSE_ENDPOINT` payload: preset byte is 0 (mouse shares the HID
interface with the keyboard and, in generic mode, the gamepad; default) or 1
(mouse on its own HID interface and endpoint), no values. Other values mean
0. Setting a different value writes the config and restarts the controller,
since it changes the USB descriptors. With 1, the mouse report (still report
id `REPORT_MOUSE`) goes on an extra HID interface appended after the others
(interface 2 in generic mode, 3 in XInput mode, endpoint `0x85`), so the
WebUSB and XInput interface numbers are unchanged; `bcdDevice` becomes
`0x0115` so Windows does not reuse the descriptors it cached for the shared
layout. The mouse is then sent every tick it has data, instead of competing
with keyboard and gamepad reports for the shared endpoint's one report per
frame, and the `USB_SOF_LOCK` stats (`busy`, `before frame`) follow the mouse
endpoint.

`GYRO_ACCEL_CURVE` payload: preset byte is the mode (0 = off, 1 = linear ramp),
followed by 6 value bytes: slow multiplier &times;10, fast multiplier &times;10,
then slow and fast thresholds as uint16 little-endian in dps &times;100
(0.01 dps resolution, max 655.35 dps). The sensitivity multiplier is
interpolated between slow and fast as the angular speed moves between the two
thresholds, and stacks on top of `SENS_MOUSE`.

`SENS_MOUSE` payload: preset byte is the active preset index (0~2), followed
by the three preset multipliers &times;10 (1 byte each). The app displays the
multipliers as DPI (&times;800). Defaults are 1.0/1.5/2.0 with 1.0 active.

`SCROLL_BUTTONS` payload (Alpakka Lite): preset byte is the global mode
(0 = flick, 1 = single trigger), followed by 3 value bytes: notches per flick
(1-24), flick total duration min and max in ms (1 byte each). Zero bytes in
stored configs mean built-in defaults (flick, 7 notches, 50-70 ms). A
per-profile override lives in the profile meta section (see below) and wins
over the global mode.

`ACTIVE_PROFILE` is share-only: the preset byte of the `CONFIG_SHARE` is the
index of the profile currently active on the controller, encoded as a profile
index (layer in the high nibble, see Profile layers). Besides answering
`CONFIG_GET`, the firmware pushes it unsolicited whenever the user switches
profiles or layers on the controller.

`STICK_MIX_PRESET_ACTIVE` is share-only: the preset byte is the stick mix
preset in use, 1-based (1~16), or 0 for the active profile's own stick mix
(see Stick mix presets). Besides answering `CONFIG_GET`, the firmware pushes
it unsolicited whenever it changes: a preset action, or a profile switch
clearing the preset.

Config shares are queued per key (a bitmask of pending keys, sent lowest
first), so a `CONFIG_GET` answer is never overwritten by an unsolicited push,
nor by another `CONFIG_GET` that arrives before it is sent; the
`ACTIVE_PROFILE` and `STICK_MIX_PRESET_ACTIVE` pushes of one profile switch
both go out. The firmware still answers one section and one stick mix preset
at a time, and the app runs its request/response exchanges one at a time.

`PROFILE_LAYERS` is share-only: the preset byte is how many layers per profile
this firmware build stores (`CFG_PROFILE_LAYERS`, at least 1). The app uses it
to know how many layers it can address. A controller that does not answer this
key predates layers and has one layer per profile.

### Section index
| Key              | Index |
| -                | -     |
| META             | 1
| A                | 2
| B                | 3
| X                | 4
| Y                | 5
| DPAD_LEFT        | 6
| DPAD_RIGHT       | 7
| DPAD_UP          | 8
| DPAD_DOWN        | 9
| SELECT_1         | 10
| START_1          | 11
| SELECT_2         | 12
| START_2          | 13
| L1               | 14
| R1               | 15
| L2               | 16
| R2               | 17
| L4               | 18
| R4               | 19
| ROTARY_UP        | 29
| ROTARY_DOWN      | 30
| LSTICK_SETTINGS  | 31
| LSTICK_LEFT      | 32
| LSTICK_RIGHT     | 33
| LSTICK_UP        | 34
| LSTICK_DOWN      | 35
| LSTICK_UL        | 55
| LSTICK_UR        | 56
| LSTICK_DL        | 57
| LSTICK_DR        | 58
| LSTICK_PUSH      | 36
| LSTICK_INNER     | 37
| LSTICK_OUTER     | 38
| RSTICK_SETTINGS  | 59
| RSTICK_LEFT      | 20
| RSTICK_RIGHT     | 21
| RSTICK_UP        | 22
| RSTICK_DOWN      | 23
| RSTICK_UL        | 24
| RSTICK_UR        | 25
| RSTICK_DL        | 26
| RSTICK_DR        | 27
| RSTICK_PUSH      | 28
| RSTICK_INNER     | 60
| RSTICK_OUTER     | 61
| GLYPHS_0         | 39
| GLYPHS_1         | 40
| GLYPHS_2         | 41
| GLYPHS_3         | 42
| DAISY_0          | 43
| DAISY_1          | 44
| DAISY_2          | 45
| DAISY_3          | 46
| GYRO_SETTINGS    | 47
| GYRO_X           | 48
| GYRO_Y           | 49
| GYRO_Z           | 50
| MACRO_1          | 51
| MACRO_2          | 52
| MACRO_3          | 53
| MACRO_4          | 54
| EXTRA_BUTTONS    | 62
| EXTRA_BUTTONS_AUX | 63

### Turn actions
`MOUSE_TURN_LEFT` (`1`) and `MOUSE_TURN_RIGHT` (`2`) (in
[hid.h](/src/headers/hid.h), mirrored in the app's `hid.ts`) are a "flick
stick" on a button: each press turns the in-game camera left/right by a set
angle, sent as mouse X counts. With the action space full, they are carved
from HID keyboard usages 1~2 (ErrorRollOver, POSTFail), which are error codes
rather than real keys; `hid_press` intercepts them before the HID state
matrix, so they never reach the keyboard report, and release does nothing.

The angle and smoothing are per button, in two bytes carved from former
padding (so profiles saved before they existed read as 0):

- `CtrlButton.turn_angle` (and `CtrlExtraButton.turn_angle`): degrees,
  0 = `CFG_TURN_DEFAULT_ANGLE` (90). The app offers 1~180.
- `CtrlButton.turn_time` (and `CtrlExtraButton.turn_time`): smoothing time
  in `CTRL_TURN_TIME_FACTOR` (5 ms) steps, 0 = instant (the whole turn in
  the next report). Smoothing uses the same exponential decay as the
  thumbstick flick stick (`calc_flick_time` in thumbstick/rotation.c): fast
  at first, coasting to a stop, with the tail flushed once under one count
  so the total angle is exact.

Degrees convert to counts with the profile's gyro `rws_counts_per_360` (see
Gyro settings section data), whether or not gyro RWS itself is enabled; with
it at 0 the action does nothing. Presses during an unfinished turn add to it.
The angle comes from the button whose report fires the action
(`button_reporting`). Turns fired from anything else (rotary, macros, and
delayed alarms such as a Sequence second click) use the default angle,
instant. Like any mouse output, it only reaches the game when the active
protocol reports a mouse.

### Section data
Section structs as defined in [ctrl.h](/src/headers/ctrl.h).

`CtrlButton` ends with `sequence_delay` (offset 55, see Sequence modifier),
`turn_angle` (56) and `turn_time` (57) (see Turn actions).

The meta section (58 bytes) carries, after the 24-byte name and the
control/version bytes, a `scroll_override` byte at offset 28: how the Alpakka
Lite scroll buttons behave while this profile is active (0 = use the global
`SCROLL_BUTTONS` config, 1 = single trigger, 2 = flick). **Currently inert**:
this and the global `SCROLL_BUTTONS` config both governed the old dedicated
stock behavior of the GP18/19 scroll switches, which no longer exists now
that those switches (EL3/ER3) are `EXTRA_BUTTONS`-only, same as the other 5
-- see that section below. Still readable/writable over the wire for
backwards compatibility; still stored in profiles/config.

The `EXTRA_BUTTONS` section (Alpakka Lite) holds the 7 physical modded
buttons as 8-byte entries: mode byte (0 = unbound, does nothing; otherwise
ButtonMode bits), 4 action bytes, 1 sequence delay byte (same meaning as
`CtrlButton.sequence_delay`, for the Sequence modifier; 0 in profiles saved
before it was carved from the reserved bytes), then `turn_angle` and
`turn_time` bytes (same meaning as in `CtrlButton`, see Turn actions; 0 in
profiles saved before they were carved from the reserved bytes). Entries per column run
bottom to top physically: left column (dpad left, scroll down, dpad up,
select 2 = EL4 to EL1), then right column (scroll up, dpad right, start 2 =
ER3 to ER1). Each switch does only what this section binds it to -- there is
no fallback to the underlying stock section's own behavior for an unbound
(mode 0) slot. Physical control of the shared pin belongs exclusively to the
extra-button entry; the corresponding stock field (dpad_left/up, select_2,
dpad_right, start_2) is always virtual-only, so it can still be driven by
Tegenaria passthrough but never reads real hardware itself, regardless of
whether the extra-button slot is bound.

The `EXTRA_BUTTONS_AUX` section (Alpakka Lite) is the companion to
`EXTRA_BUTTONS`: 8-byte entries in the same slot order, holding the
secondary (hold) and terciary (double press) action groups, 4 bytes each.
Together with the ButtonMode bits in the `EXTRA_BUTTONS` mode byte this
gives extra buttons the same behaviors as regular buttons (hold, double,
immediate, long, sticky, flick, sequence -- Sequence's second click uses the
secondary group here, as on regular buttons). All-zero in profiles saved before the section
existed, which reads back as plain press-only bindings.

## Log message
Message output by the firmware, as strings of arbitrary size.

Direction: `Controller` -> `App`

| Byte 0 | 1 | 2 | 3 | 4~63 |
| - | - | - | - | - |
| Protocol version | Device Id | Message type | Payload size | Payload
|                  |           | LOG          | 1-60         | Log message

## Proc message
Trigger a procedure (eg: calibration) on the controller.

Direction: `Controller` <- `App`

| Byte 0 | 1 | 2 | 3 | 4 |
| - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload
|         |           | PROC         | 1            | PROC INDEX

## Status GET message
Request status data from the controller.

Direction: `Controller` <- `App`

| Byte 0 | 1 | 2 | 3 | 4 |
| - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload
|         |           | STATUS_GET   | 0            | -

## Status SET message
Send status data to the controller.

Direction: `Controller` <- `App`

| Byte 0 | 1 | 2 | 3 | 4~10
| - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload
|         |           | STATUS_SET   | 8            | SYSTEM CLOCK

## Status SHARE message
Send status data to the app.

Direction: `Controller` -> `App`

| Byte 0 | 1 | 2 | 3 | 4~6
| - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload
|         |           | STATUS_SHARE | 3            | FW SEMANTIC VERSION

## Config GET message
Request the current value of some specific configuration parameter.

Direction: `Controller` <- `App`

| Byte 0 | 1 | 2 | 3 | 4 |
| - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload
|         |           | CONFIG_GET   | 1            | CONFIG INDEX

## Config SET message
Change the value of some specific configuration parameter.

Direction: `Controller` <- `App`

| Byte 0 | 1 | 2 | 3 | 4 | 5 | 6~10
| - | - | - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload      | Payload       | Payload
|         |           | CONFIG_SET   | 6            | CONFIG INDEX | PRESET INDEX  | PRESETS VALUE

## Config SHARE message
Notify the current value of some specific configuration parameter.

Direction: `Controller` -> `App`

| Byte 0 | 1 | 2 | 3 | 4 | 5 | 6~10 |
| - | - | - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload      | Payload       | Payload
|         |           | CONFIG_SHARE | 6            | CONFIG INDEX | PRESET INDEX  | PRESETS VALUE

## Section GET message
Request the current value of some specific profile section.

Direction: `Controller` <- `App`

| Byte 0  | 1         | 2            | 3            | 4             | 5 |
| -       | -         | -            | -            | -             | - |
| Version | Device Id | Message type | Payload size | Payload       | Payload
|         |           | SECTION_GET  | 2            | PROFILE INDEX | SECTION INDEX

Profile index carries the layer in its high nibble (see Profile layers).

## Section SET message
Change the value of some specific profile section.

Direction: `Controller` <- `App`

| Byte 0  | 1         | 2            | 3            | 4             | 5             | 6~64 |
| -       | -         | -            | -            | -             | -             | -    |
| Version | Device Id | Message type | Payload size | Payload       | Payload       | Payload
|         |           | SECTION_SET  | 58           | PROFILE INDEX | SECTION INDEX | SECTION DATA

Profile index carries the layer in its high nibble (see Profile layers).

## Section SHARE message
Notify the current value of some specific profile section.

Direction: `Controller` -> `App`

| Byte 0  | 1         | 2              | 3            | 4             | 5             | 6~64 |
| -       | -         | -              | -            | -             | -             | -    |
| Version | Device Id | Message type   | Payload size | Payload       | Payload       | Payload
|         |           | SECTION_SHARE  | 58           | PROFILE INDEX | SECTION INDEX | SECTION DATA

Profile index carries the layer in its high nibble (see Profile layers).

### Gyro settings section data

`GYRO_SETTINGS` section data reserves byte 2 for the incremental gyro
coordinate space. Existing profiles have zero in this formerly padding byte,
which is Local space.

| Section-data byte | Field | Values |
| - | - | - |
| 0 | Mode | `GYRO_MODE_*` |
| 1 | Engage | Pin |
| 2 | Space | 0 = Local, 1 = World (turn), 2 = Player (turn) |
| 3 | RWS enabled | 0 = per-axis sens percent (legacy), 1 = RWS |
| 4 | RWS horizontal | RWS ×20 (0.05 steps) |
| 5 | RWS vertical | RWS ×20 (0.05 steps) |
| 6~9 | Counts per 360° | uint32 little-endian |
| 10 | Smoothing | Low-speed knee threshold, dps ×2 (0.5 steps). 0 = off |
| 11~12 | Stick turn speed horizontal | Game's turn speed at full stick deflection, dps, uint16 little-endian. 0 = off |
| 13~14 | Stick turn speed vertical | Same, for the vertical axis |
| 15 | Stick angle catch-up | 0 = off, 1 = on |
| 16 | Stick response curve | Game's curve exponent ×10 (turn speed = deflection^exponent). 0 = linear |
| 17~18 | Stick edge boost horizontal | Game's extra turn speed at the edge, dps, uint16 little-endian. 0 = off |
| 19~20 | Stick edge boost vertical | Same, for the vertical axis |
| 21 | Stick edge boost delay | Time at full deflection before the boost starts, 10 ms steps |
| 22 | Stick edge boost ramp | Time for the boost to ramp from zero to full, 10 ms steps. 0 = instant |
| 23 | Stick catch-up while disengaged | 0 = drop pending catch-up on disengage, 1 = keep paying it out |
| 24 | Vertical dampening strength | Percent (0~100) the vertical is reduced during fast horizontal rotation. 0 = off |
| 25 | Vertical dampening start | Horizontal speed where dampening starts, 5 dps steps; full strength at twice it |
| 26 | Stick mix button | 1 + extra button slot (1 = EL4 .. 7 = ER1, `SECTION_EXTRA_BUTTONS` order). 0 = off |
| 27~34 | Stick mix horizontal | Stick mix axis (below), + = right |
| 35~42 | Stick mix vertical | Stick mix axis (below), + = down |
| 43 | Stick deadzone | Game's inner stick deadzone, 0.5 % steps (anti-deadzone). 0 = off |
| 44 | Stick rest threshold | Rotation speed below which the stick turn is softly scaled down, 0.1 dps steps. 0 = off |
| 45 | Stick averaging window | Average the wanted stick turn over this many ms (about one game frame). 0 = off |
| 46 | Stick deadzone shape | 0 = circular (radial), 1 = square (axial) |

Stick mix axis (8 bytes):

| Offset | Field | Values |
| - | - | - |
| 0 | Unit | 0 = percent of full right stick deflection, 1 = dps of in-game turn |
| 1~2 | Start | int16 little-endian, 0.1 steps of the unit (0.1% or 0.1 dps) |
| 3~4 | End | Same, ramp target |
| 5~6 | Ramp time | ms, uint16 little-endian. 0 = no ramp (constant start value) |
| 7 | Ramp curve | 0 = linear, 1 = accelerating (t²), 2 = decelerating (1 − (1 − t)²) |

World and Player use the accelerometer-derived gravity direction. World maps
both mouse axes to gravity-defined axes (yaw about gravity, and the local
pitch axis projected onto the horizontal plane, both taken from the local
rotation); Player keeps local pitch and combines
local yaw/roll with gravity determining the turn direction.

Real-world sensitivity (RWS): 1 RWS means one physical controller rotation is
one full in-game turn. When byte 3 is set (and counts per 360° is non-zero),
the firmware derives the X/Y incremental sensitivities on-device from RWS and
the game's mouse counts per 360°; the conversion depends on the build-time
tick frequency, so it cannot be done app-side. The gyro axis sens percent is
then ignored for X and Y (Z keeps the percent). RWS is exact at the global
mouse sens preset 1.0&times; (800 DPI), above the low-speed smoothing knee,
and with the gyro acceleration curve off. All-zero bytes (profiles saved
before these fields existed) keep the legacy behavior.

Smoothing (byte 10) sets the low-speed smoothing knee (`hssnf`) on the
incremental mouse output: below the knee, slow rotations are scaled down, which
suppresses gyro noise but costs precision when aiming slowly. The byte is the
threshold rotation speed in 0.5 dps steps (`CTRL_GYRO_SMOOTHING_FACTOR`), so
the usable range is 0.5–127.5 dps; the app exposes 0.5–30 dps. Zero is off, so
profiles saved before this field existed come up with the knee disabled — the
knee was previously always on, with a fixed threshold equivalent to about
6 dps at the 1.0&times; mouse sens preset.

The threshold is an angular speed, not a mouse delta: the firmware scales it
through the same sens preset and acceleration-curve factors that produce the
mouse delta, so the knee stays at the same physical rotation speed when either
of those changes. It applies only to axes mapped to mouse movement, not to
gamepad axes.

Vertical dampening (bytes 24~25) calms wrist wobble that leaks into the
vertical aim during fast horizontal turns and flicks. In the incremental
modes, the vertical angular speed (after the coordinate-space transform, so
it applies to mouse and stick output alike) is scaled by
`1 - strength × level`. The level ramps from 0 at the start speed to 1 at
twice the start speed of horizontal rotation; it rises instantly and eases
off over `CFG_GYRO_VDAMP_RELEASE_MS`, so the wobble as a flick stops is
damped too. Slow aiming below the start speed is unaffected. Zero strength is
off, which is what profiles saved before these bytes existed read.

Stick mix (bytes 26~42) mixes a stick movement into the gyro output while an
extra button is held, for example a pull down against recoil, set separately
for the horizontal and vertical axis. It applies only while the gyro reports
incrementally — always-on, or touch modes while engaged — and not in
`AXIS_ABSOLUTE` or while disengaged. The button is read from the physical
switch, so it works regardless of (and in addition to) that extra button's own
binding; bind it to nothing for a mix-only button. Zero button is off, which is
what profiles saved before these bytes existed read. Alpakka Lite only (the
extra buttons do not exist on other devices).

Each axis has its own unit:

- Percent: a right stick deflection (RX / RY), summed with every other right
  stick input that tick (gyro-to-stick, thumbstick) and clamped to the stick
  range. It is added after the RWS turn, so it is not banked as angle
  catch-up. Values beyond ±100% are clamped.
- Dps: an in-game turn speed, added to the turn the gyro asks for in
  gyro-to-stick by RWS (see below) before saturation, catch-up and the game
  curve inversion, so it turns the camera at that speed whatever the game's
  curve, and composes correctly with the gyro turn. It goes out through the
  gyro axis's own gamepad axis actions, so + is the axis's positive actions
  (right / down with the usual mapping). It needs that axis's stick turn speed
  (bytes 11~14) with RWS enabled; without it the axis does nothing. Like RWS,
  it is exact only if the stick deadzone (byte 43) matches the game's.

With a non-zero ramp time, the axis starts at its start value on the press and
moves to its end value over the ramp time, then holds there until release; the
next press starts over. The progress `t` (time since press / ramp time, clamped
to 1) is shaped by the curve: linear `t`, accelerating `t²` (slow start, fast
finish) or decelerating `1 − (1 − t)²` (fast start, slow finish). The ramp
clock runs from the press whether or not the gyro is engaged, so engaging
partway through picks up at the current point. A zero ramp time is the
constant start value.

### Gyro axes mapped to gamepad axes

A gyro axis in an incremental mode (any mode other than `AXIS_ABSOLUTE`) can
be assigned a gamepad axis action, for games without mouse input. The stick
deflection is the angular speed as a fraction of
`CFG_GYRO_STICK_FULL_SCALE_DPS`, scaled by the axis sens percent — derived
from the angular speed rather than the mouse delta, so it does not depend on
the mouse DPI preset or the build's tick frequency. The gyro acceleration
curve and the smoothing knee do not apply.

#### Gyro-to-stick by RWS (bytes 11~15)

When RWS is enabled (byte 3) and an axis's stick turn speed is non-zero, the
X (horizontal) / Y (vertical) gamepad axis output follows RWS instead of the
sens percent, the way Steam Input's gyro-to-joystick does: the in-game turn
wanted this tick is the physical rotation × RWS, and the deflection is that
turn divided by what the game turns per tick at full deflection (the turn
speed). Counts per 360° is not needed for this. Z, and axes with a zero turn
speed, keep the percent of `CFG_GYRO_STICK_FULL_SCALE_DPS`.

That fraction is a turn speed; the firmware turns it into a deflection by
inverting the game's stick response curve (byte 16), modelled as a power
curve: turn speed = deflection^exponent, in `CTRL_GYRO_STICK_CURVE_FACTOR`
(0.1) steps. Zero, the default, is linear (Apex, for example); 20 is quadratic
and 30 cubic. RWS is exact only if the curve and the deadzone (byte 43) match
the game's.

The horizontal and vertical axes are handled together, as one stick, since
games apply the deadzone, the response curve and the clamp at full deflection
to the length of the stick deflection: the wanted turn speeds, each as a
fraction of its axis's turn speed, make a vector whose direction is kept and
whose length goes through the curve inversion. Past full deflection the
stick holds that direction at length 1 (so a fast diagonal does not ask for
the corner, which the game would clamp), and each axis banks its own
catch-up. Both axes are assumed to go to the same stick. An axis with zero
turn speed is left out of the vector and keeps the percent deflection.

Stick deadzone (byte 43), anti-deadzone: the game ignores deflections inside
its inner deadzone and rescales the rest to start from zero at its edge, so
any non-zero deflection length `d` is sent as `deadzone + (1 − deadzone) × d`.
Slow rotations, which would otherwise fall inside the deadzone and do
nothing, then turn the camera by RWS. The shape (byte 46) picks how the game
measures it: circular (radial, the default) applies it to the deflection
length; square (axial, or cross) applies it to each axis on its own, so each
non-zero axis is sent as `deadzone + (1 − deadzone) × |axis|` with its sign.
Either way the game's rescale gives back the deflection the curve inversion
asked for. The model assumes a deadzone that rescales (output starts from
zero at its edge), not one that only cuts off.

Stick rest threshold (byte 44): below this physical rotation speed (the
length of the horizontal and vertical rotation, before RWS) the stick turn is
scaled by speed / threshold, so it grows with the square of the speed and
meets the unscaled turn at the threshold. It keeps gyro noise and calibration
drift from turning the camera at rest, which the anti-deadzone would
otherwise let through.

Stick averaging window (byte 45): the game samples the stick once per frame,
so each frame turns by a single tick's gyro reading, right on average but
noisy. The wanted turn (after RWS, before the stick mix, saturation and
catch-up) is replaced by its box average over the window, rounded down to
whole ticks; about one game frame (16 ms at 60 fps) gives the game the
frame's mean, for half a window of latency. Ticks before the window filled
count as no turn, and the window is emptied while the gyro is disengaged.

Angle catch-up (byte 15): rotating faster than the game can turn saturates the
stick. With catch-up on, the surplus in-game angle is banked and paid out by
keeping the stick deflected on the following ticks, so the camera still ends up
at the full angle, just later. Rotating back the other way cancels banked
angle first. The bank is capped at `CFG_GYRO_STICK_CATCHUP_MAX_DEG`, and
cleared when the profile is reloaded. When the gyro is disengaged (touch
modes), the bank is dropped by default, so ratcheting leaves the stick
centered. With byte 23 set, it keeps being paid out while disengaged instead,
so a flick followed by lifting off still lands on the full angle; any new
rotation is ignored until the gyro is engaged again.

Edge boost (bytes 17~22): some games (Apex's extra yaw/pitch, for example)
add turn speed once the stick has been held at full deflection for a delay,
ramping in over a ramp time. The firmware keeps its own copy of that timer per
stick — restarted whenever the stick leaves the edge or reverses direction — and
credits each full-deflection tick with the base speed plus the reached part of
the boost. So RWS and catch-up stay exact with the boost, and catch-up pays out
faster once it kicks in. A turn between the base and boosted speed cannot be
matched — the game only offers the base speed below the edge and the boosted
one at it — so the stick stays at the edge and the camera runs ahead of RWS
until the turn slows below the base speed; the overshoot is dropped. (Paying
it back would mean dropping off the edge on alternate ticks, which the game,
sampling the stick once per frame, sees as jitter, and it would keep
restarting the game's boost timer.) The model is only exact if the delay and
ramp match the game's.

Profiles saved before these bytes existed read zero, which keeps the legacy
percent deflection.

## Stick mix presets

Sixteen global stick mix presets (`STICK_MIX_PRESETS`), stored in the device
config and shared by all profiles. Each is a `CtrlStickMixPreset` (30 bytes):

| Offset | Field | Values |
| - | - | - |
| 0~13 | Name | ASCII, zero-padded, not null-terminated when all 14 bytes are used |
| 14~21 | Horizontal | Stick mix axis (see Gyro settings section data) |
| 22~29 | Vertical | Stick mix axis |

Binding `STICK_MIX_PRESET_N` and pressing it makes preset N replace the active
profile's own stick mix axes (both of them) until another preset is selected
or the profile changes, which returns to the profile's own. It is not a
toggle: selecting the preset already in use does nothing. Profile layers keep
the active preset. The trigger button, and whether the gyro is active, still
come from the profile's gyro settings: with no stick mix button set in the
profile, a preset does nothing. A never-edited preset is all zeros, so it
mixes nothing. Presets are kept in the config block past the original 256
bytes (`NVM_CONFIG_SIZE` is 768), behind a `NVM_CONTROL_BYTE` header, so
configs saved before they existed start with empty presets; a preset slot
still reading erased flash (first name byte 0xFF, which UTF-8 never
produces), as slots added by raising the count do, is emptied on load.

### Stick mix preset GET message
Request one preset. Payload: preset index (0~15). Answered with a SHARE.

### Stick mix preset SET message
Overwrite one preset. Payload: preset index (0~15), then the 30 preset bytes.
Takes effect immediately if it is the active preset, and is saved with the
config. Answered with a SHARE of the preset as confirmation.

### Stick mix preset SHARE message
Payload: preset index (0~15), then the 30 preset bytes.

## Profile OVERWRITE message
Replaces a controller profile with a profile from another slot or default profile.

Direction: `App` -> `Controller`

| Byte 0  | 1         | 2                  | 3            | 4             | 5
| -       | -         | -                  | -            | -             | -
| Version | Device Id | Message type       | Payload size | Payload       | Payload
|         |           | PROFILE_OVERWRITE  | 2            | PROFILE TO    | PROFILE FROM

**Profile To:** The target profile slot index to be overwritten (1 to 12).

**Profile From:** The profile index to be used as data source. Positive values (1, 12) to use another profile from memory as is. Negative values (-1 to -9) to use profile built-in defaults.

Both are profile indexes, so this message doubles as the copy-between-layers
operation: overwriting `(profile 3, layer 1)` from `(profile 3, layer 0)`
reseeds a layer from the base one. The target profile keeps its name. The
firmware persists the result and reloads the affected runtime, so the copy
takes effect immediately and survives a reboot.

## Profile layers

Every profile stores `CFG_PROFILE_LAYERS` complete copies of its sections — its
layers — and a bindable action swaps between them on the fly, so one profile can
carry a whole alternate binding set behind a modifier button. Layer 0 is the
base layer.

Every message field that carries a profile index encodes the layer in the high
nibble and the profile in the low one:

```
profile index byte = (layer << 4) | profile
```

This covers `SECTION_GET`, `SECTION_SET`, `SECTION_SHARE` (both the message
payload and the profile-index byte inside the section data), `PROFILE_OVERWRITE`
and the `ACTIVE_PROFILE` config share. Layer 0 leaves the byte exactly as it was
before layers existed, so stored profiles, saved `.ctrl` blobs and older
app/firmware combinations keep working unchanged. Profile indexes are therefore
limited to 0-15, and the layer count to 8 (`PROFILE_OVERWRITE` reads its source
as a signed byte, and negative means "built-in default").

In NVM the layers are stored as whole extra banks of profile slots after the
base one, so raising `CFG_PROFILE_LAYERS` never disturbs profiles already
stored. Each extra layer costs 14 more flash sectors and about 52 KB of the RAM
profile cache, which is why the shipped default is 2 (base plus one extra); the
RP2040 build has no room for a third, the RP2350 (`BOARD=pico2`) does.

A layer that has never been written comes up as a copy of the profile's base
layer, so engaging a fresh layer behaves exactly like the base layer instead of
leaving the controller with no bindings.

### Switching layers

`PROC_LAYER_HOLD_*` engages a layer while the button is held; `PROC_LAYER_TOGGLE_*`
latches it until triggered again. Switching profiles always lands on the new
profile's base layer, and holding home returns to the base layer — home is not
part of any profile runtime, so it works from every layer and is the guaranteed
way back.

Only the active profile's layers are kept as runtimes, so a layer swap costs
nothing at runtime; changing profiles reloads them. On the swap the HID state
matrix is cleared, so actions held across a layer change are released and resume
on the next press. Button runtimes are deliberately *not* reset: the button
holding the layer is mid-press, and clearing its state would make it re-fire the
layer action every cycle.

A layer engaged from a physical switch is dropped as soon as that switch is
released, whether or not the layer binds the layer key itself. Buttons driven by
Tegenaria passthrough have no pin of their own to watch, so for those the
release edge comes from the layer's own copy of the binding — which exists
unless it was deliberately cleared, since layers start as a copy of the base.

While a non-base layer is active the front LEDs blink the profile's pattern
instead of showing it steady.

## Gyro STREAM message
Batched gyro samples for recording. Enabled and disabled with the
`PROC_GYRO_STREAM_START` / `PROC_GYRO_STREAM_STOP` procedures (untimed, used
by the local web tool), or toggled with `PROC_GYRO_RECORD` (timed recording,
see below).

Direction: `Controller` -> `App`

| Byte 0  | 1         | 2            | 3            | 4~7       | 8            | 9~62 |
| -       | -         | -            | -            | -         | -            | -    |
| Version | Device Id | Message type | Payload size | Payload   | Payload      | Payload
|         |           | GYRO_STREAM  | 5 + 7n       | TIMESTAMP | SAMPLE COUNT | SAMPLES

Timestamp is `time_us_32()` at the first sample of the packet (little-endian).
Each sample is 7 bytes: uint16 angular speed (dps ×10), uint8 acceleration
curve multiplier (×10), int16 mouse output x (×100), int16 mouse output y
(×100). Up to 7 samples per packet, one sample per gyro tick while the gyro
is engaged.

### Timed gyro recordings (`PROC_GYRO_RECORD`)

`PROC_GYRO_RECORD` (`PROC_INDEX + 52`) is a bindable action: assigning it to
a button lets a recording be toggled from the controller. It starts the gyro
stream, auto-stops it after 60 seconds (or when triggered again earlier), and
brackets the session with marker packets so the app can capture recordings it
did not initiate. The app's Record button sends the same procedure.

Markers are `GYRO_STREAM` packets whose sample count byte is a reserved
value: `0xFF` means recording started (byte 9 is the recording duration in
seconds), `0xFE` means recording stopped. Consumers of the plain stream must
ignore packets with a sample count above 7.

Recordings exported from `tools/ctrl-local` (Export CSV) can be analyzed
offline with `tools/gyro_flick_analysis.py`, which characterizes post-flick
jitter and suggests dampening parameters (stdlib-only, see its docstring).

## Passthrough SET message
Start or stop the passthrough stream (see Passthrough STREAM message below).

Direction: `Controller` <- `App`

| Byte 0 | 1 | 2 | 3 | 4 |
| - | - | - | - | - |
| Version | Device Id | Message type | Payload size | Payload
|         |           | PASSTHROUGH_SET | 1        | ENABLE (0 or 1)

## Passthrough STREAM message
Live snapshot of an external passthrough gamepad (e.g. a Tegenaria Lite in
XInput mode) and how it currently resolves onto the active profile's virtual
button/stick state. For the app's passthrough tester page. Unlike the gyro
stream this has no on-controller use, so there is no bindable procedure for
it — only `PASSTHROUGH_SET` starts/stops it. Sent once per report tick while
enabled, best-effort (dropped if the endpoint is busy); no batching, since
only the latest live state matters here.

Direction: `Controller` -> `App`

| Byte 0  | 1         | 2                | 3            | 4~15  | 16~17         | 18   | 19~26 | 27 |
| -       | -         | -                | -            | -     | -             | -    | -     | -  |
| Version | Device Id | Message type     | Payload size | Payload | Payload     | Payload | Payload | Payload
|         |           | PASSTHROUGH_STREAM | 31         | INPUT | OUTPUT BUTTONS 1 | OUTPUT BUTTONS 2 | OUTPUT STICKS | EXTRA BUTTONS | ROTARY STEPS | ROTARY DIAGNOSTICS

- **INPUT** (12 bytes): `passthrough_input_t` (`src/headers/passthrough.h`)
  verbatim — the raw parsed state of the passthrough gamepad, before any
  profile binding is applied.
- **OUTPUT BUTTONS 1** (uint16): mirrors INPUT's first 16 bits bit-for-bit
  (dpad_up, dpad_down, dpad_left, dpad_right, start, back, l3, r3, l1, r1,
  guide, share, a, b, x, y), each replaced with the corresponding profile
  field's `virtual_press` (start->start_1, back->select_1, l3/r3->the
  thumbsticks' push, share->select_2), **except bit 10 (guide), always 0**:
  a passthrough guide press calls `profile_set_home_virtual_press()`
  directly rather than setting a per-profile field, so there is nothing to
  mirror there.
- **OUTPUT BUTTONS 2** (uint8): bit 0 = start_2 (mirrors INPUT's vendor byte
  bit 0, "mode"), bit 1 = select_2 (mirrors vendor bit 1, "capture" — **this
  duplicates OUTPUT BUTTONS 1 bit 11**, since `passthrough_report()` ORs
  capture and share into the same `select_2` field before either reaches the
  profile, so they cannot be told apart downstream of that point), bit 2 =
  l4 (paddle_l), bit 3 = r4 (paddle_r), bit 4 = l2, bit 5 = r2 (l2/r2 reuse
  the vendor byte's unused bits 4-5; INPUT has no vendor bits for them since
  they are threshold-calculated from the analog triggers, not raw bits), bit
  6 = Home (`profile_get_home_active()` — not a per-profile `virtual_press`
  field like the rest, since a passthrough guide press calls
  `profile_set_home_virtual_press()` directly instead of setting one; read
  separately rather than off the profile pointer).
- **OUTPUT STICKS** (4x int16): left_thumbstick and right_thumbstick's
  `virtual_x`/`virtual_y`, scaled by 32767 — the same ±32767 scale as
  INPUT's raw thumbstick axes, so the two halves plot directly against each
  other.
- **EXTRA BUTTONS** (uint8, Alpakka Lite only — always 0 on other devices):
  the live *physical* (hardware) state of the 7 modded switches, bit i =
  `EXTRA_BUTTONS` section slot i (`docs/ctrl_protocol.md` Section data, and
  `src/headers/ctrl.h`): bit 0 = EL4, bit 1 = EL3, bit 2 = EL2, bit 3 = EL1,
  bit 4 = ER3, bit 5 = ER2, bit 6 = ER1, bit 7 unused. Unlike the INPUT/OUTPUT
  halves this is not driven by the passthrough gamepad at all — these
  switches sit next to the bumpers and are read directly off their GPIO/IO
  expander pins (`profile_get_extra_buttons_physical()`, `src/profile.c`),
  regardless of whether the `EXTRA_BUTTONS` slot is bound to anything. It is
  included here purely for the app's passthrough tester page, so a tester
  can see these switches too while probing a passthrough device, even
  though they have nothing to do with passthrough.
- **ROTARY STEPS** (int16): running count of scroll wheel (rotary encoder)
  steps decoded by `src/rotary.c` (`rotary_get_steps()`), +1 per step up and
  -1 per step down, wrapping. Counted when the decoder emits a step, whether
  or not the active profile binds anything to the rotary. A counter rather
  than a per-packet delta so steps landing between the throttled (~60 Hz)
  packets are not lost; the app diffs consecutive values. Always 0 on builds
  with no rotary pins (e.g. the RP2350-Zero). Like EXTRA BUTTONS, a tester
  page convenience unrelated to passthrough.
- **ROTARY DIAGNOSTICS** (5 bytes, `rotary_get_diagnostics()`,
  `src/rotary.c`): byte 0 = pin levels sampled at send time (bit 0 = B raw,
  bit 1 = A raw, bit 2 = B debounced, bit 3 = A debounced; 1 = high, i.e.
  contact open with the pull-up); bytes 1/2 = A/B debounced level change
  counts; bytes 3/4 = A/B raw edge counts from the edge interrupt, bounce
  included. Counters are uint8 and wrap. For characterising an encoder on the
  tester page (resting levels, changes per notch, bounce). All 0 on builds
  with no rotary pins.

## Quick calibration (`PROC_CALIBRATE_QUICK`)

`PROC_CALIBRATE_QUICK` (`PROC_INDEX + 45`) re-measures only what drifts: the
gyro zero-rate bias and the accelerometer offsets. The alignment matrices,
thumbstick offsets and mouse settings are left alone, so it takes a couple of
seconds instead of tens of them, and can be bound to a button and used
mid-session. It exists because the gyro bias moves as the board warms up,
while a full calibration re-measures things that do not change.

The controller must be still, in the same resting pose the last full
calibration was done in. After a 300 ms settle for the trigger press, sampling
runs in a 2 second window (retried once, so a jolt partway through does not
fail the pass), and the window is only accepted if the gyro stayed quiet
across it: peak-to-peak within ~7 dps, and the two half-window means within
~0.35 dps of each other.

The results are then compared against the stored full calibration rather than
against absolute limits — the gyro bias may not have moved more than ~14 dps,
and the resting pose not more than ~12 degrees. The pose check is what rejects
a pass taken in hand. It is a delta because the accel offsets are not sensor
bias: they are whatever makes the resting pose read as 1 G on body Z, so they
legitimately carry however far off level the controller sits, and a bound
around zero would reject the pose the full calibration itself used.

If any check fails, nothing is written and the LEDs blink — a refused quick
calibration never degrades the stored one, and the log names the gate that
refused along with the measured value. A device that has never had a full
calibration is refused outright, since every comparison is relative to it.

On success the manual gyro trim (`GYRO_USER_OFFSET`) is reset to zero, since
it was dialed in to cancel the drift that has just been measured out. The
app should re-read that config key after sending this procedure.

Also available over the debug UART as `Q`, next to `C` for the full routine.

## Example of config interchange
```mermaid
sequenceDiagram
    participant A as App
    participant C as Controller
    Note over A: App must display current mouse sens
    A->>C: App request the current mouse sensitivity value <br>[CONFIG_GET]
    C->>A: Controller share the current value <br>[CONFIG_SHARE]
    Note over A: App display the current mouse sensitivity
    Note over A: ...
    Note over A: User changes mouse sensitivity in-app
    A->>C: App request to change the current value <br>[CONFIG_SET]
    C->>A: Controller share the new value as confirmation <br>[CONFIG_SHARE]
    Note over A: App display the new mouse sensitivity
```
