// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include "common.h"

#define CTRL_MSG_SIZE 64
#define CTRL_NON_PAYLOAD_SIZE 4
#define CTRL_MAX_PAYLOAD_SIZE (CTRL_MSG_SIZE - CTRL_NON_PAYLOAD_SIZE)

#define CTRL_STICK_SENS_MOUSE_FACTOR 100
#define CTRL_STICK_SENS_AXIS_FACTOR 0.05
#define CTRL_STICK_RWS_FACTOR 0.05
#define CTRL_STICK_FLICK_TIME_FACTOR 5
#define CTRL_GYRO_RWS_FACTOR 0.05
#define CTRL_GYRO_SMOOTHING_FACTOR 0.5  // Threshold step, in dps.
// CtrlButton.sequence_delay wire byte -> ms, for the ButtonMode SEQUENCE
// modifier's gap between its two clicks.
#define CTRL_SEQUENCE_DELAY_FACTOR 10

// Profile layers (custom Alpakka Lite extension). Every message that carries a
// profile index (SECTION_GET / SECTION_SET / SECTION_SHARE, PROFILE_OVERWRITE,
// the ACTIVE_PROFILE config share) uses the low nibble for the profile and the
// high nibble for the layer. Layer 0 is the base layer, so messages produced
// before layers existed decode unchanged.
#define CTRL_PROFILE_MASK 0x0F
#define CTRL_LAYER_SHIFT 4
#define ctrl_profile_of(index) ((uint8_t)((index) & CTRL_PROFILE_MASK))
#define ctrl_layer_of(index) ((uint8_t)((index) >> CTRL_LAYER_SHIFT))
#define ctrl_profile_index(profile, layer) \
    ((uint8_t)(((layer) << CTRL_LAYER_SHIFT) | ((profile) & CTRL_PROFILE_MASK)))

typedef enum _Ctrl_protocol_flags {
    CTRL_FLAG_NONE = 1,
    CTRL_FLAG_WIRELESS,
} Ctrl_protocol_flags;

typedef enum _Ctrl_device {
    ALPAKKA = 1,
    KAPYBARA,
} Ctrl_device;

typedef enum Ctrl_msg_type_enum {
    LOG = 1,
    PROC,
    CONFIG_GET,
    CONFIG_SET,
    CONFIG_SHARE,
    SECTION_GET,
    SECTION_SET,
    SECTION_SHARE,
    STATUS_GET,
    STATUS_SET,
    STATUS_SHARE,
    PROFILE_OVERWRITE,
    GYRO_STREAM,
    PASSTHROUGH_SET,
    PASSTHROUGH_STREAM,
} Ctrl_msg_type;

typedef enum Ctrl_cfg_type_enum {
    PROTOCOL = 1,
    SENS_TOUCH,
    SENS_MOUSE,
    DEADZONE,
    LOG_MASK,
    LONG_CALIBRATION,
    SWAP_GYROS,
    TOUCH_INVERT_POLARITY,
    GYRO_USER_OFFSET,
    THUMBSTICK_SMOOTH_SAMPLES,
    GYRO_ACCEL_CURVE,
    SCROLL_BUTTONS,
    ACTIVE_PROFILE,
    PROFILE_LAYERS,
} Ctrl_cfg_type;

typedef enum CtrlSectionType_enum {
    // Unsorted indexes to keep backwards compatibility.
    SECTION_META = 1,
    SECTION_A,
    SECTION_B,
    SECTION_X,
    SECTION_Y,
    SECTION_DPAD_LEFT,
    SECTION_DPAD_RIGHT,
    SECTION_DPAD_UP,
    SECTION_DPAD_DOWN,
    SECTION_SELECT_1,
    SECTION_START_1,
    SECTION_SELECT_2,
    SECTION_START_2,
    SECTION_L1,
    SECTION_R1,
    SECTION_L2,
    SECTION_R2,
    SECTION_L4,
    SECTION_R4,
    SECTION_ROTARY_UP = 29,
    SECTION_ROTARY_DOWN,
    SECTION_LSTICK_SETTINGS = 31,
    SECTION_LSTICK_LEFT,
    SECTION_LSTICK_RIGHT,
    SECTION_LSTICK_UP,
    SECTION_LSTICK_DOWN,
    SECTION_LSTICK_UL = 55,
    SECTION_LSTICK_UR,
    SECTION_LSTICK_DL,
    SECTION_LSTICK_DR,
    SECTION_LSTICK_PUSH = 36,
    SECTION_LSTICK_INNER,
    SECTION_LSTICK_OUTER,
    SECTION_RSTICK_SETTINGS = 59,
    SECTION_RSTICK_LEFT = 20,
    SECTION_RSTICK_RIGHT,
    SECTION_RSTICK_UP,
    SECTION_RSTICK_DOWN,
    SECTION_RSTICK_UL,
    SECTION_RSTICK_UR,
    SECTION_RSTICK_DL,
    SECTION_RSTICK_DR,
    SECTION_RSTICK_PUSH,
    SECTION_RSTICK_INNER = 60,
    SECTION_RSTICK_OUTER,
    SECTION_GLYPHS_0 = 39,
    SECTION_GLYPHS_1,
    SECTION_GLYPHS_2,
    SECTION_GLYPHS_3,
    SECTION_DAISY_0,
    SECTION_DAISY_1,
    SECTION_DAISY_2,
    SECTION_DAISY_3,
    SECTION_GYRO_SETTINGS,
    SECTION_GYRO_X,
    SECTION_GYRO_Y,
    SECTION_GYRO_Z,
    SECTION_MACRO_1,
    SECTION_MACRO_2,
    SECTION_MACRO_3,
    SECTION_MACRO_4,
    // Custom Alpakka Lite extension: bank of physical modded buttons.
    SECTION_EXTRA_BUTTONS = 62,
    // Hold/double action groups for the extra buttons (companion section).
    SECTION_EXTRA_BUTTONS_AUX = 63,
} CtrlSectionType;

typedef struct _Ctrl {
    Ctrl_protocol_flags protocol_flags;
    Ctrl_device device_id;
    Ctrl_msg_type message_type;
    uint8_t len;
    uint8_t payload[CTRL_MAX_PAYLOAD_SIZE];
} Ctrl;

typedef struct __packed _CtrlProfileMeta {
    // Must be packed (58 bytes).
    char name[24];
    uint8_t control_byte;
    uint8_t version_major;
    uint8_t version_minor;
    uint8_t version_patch;
    // Scroll button behavior for this profile: 0=use global config,
    // 1=single trigger, 2=flick. Carved from former padding, so profiles
    // saved before the field existed read as 0 (use global).
    uint8_t scroll_override;
    uint8_t _padding[29];
} CtrlProfileMeta;

typedef struct __packed _CtrlButton {
    // Must be packed (58 bytes).
    uint8_t mode;
    uint8_t actions[4];
    uint8_t actions_secondary[4];
    uint8_t actions_terciary[4];
    uint8_t hint[14];
    uint8_t hint_secondary[14];
    uint8_t hint_terciary[14];
    // ButtonMode SEQUENCE: delay before actions_secondary, in
    // CTRL_SEQUENCE_DELAY_FACTOR steps. Carved from former padding, so
    // profiles saved before this field existed read as 0 (no delay).
    uint8_t sequence_delay;
    uint8_t _padding[2];
} CtrlButton;

typedef struct __packed _CtrlRotary {
    // Must be packed (58 bytes).
    uint8_t actions_0[4];
    uint8_t actions_1[4];
    uint8_t actions_2[4];
    uint8_t actions_3[4];
    uint8_t actions_4[4];
    uint8_t hint_0[14];
    uint8_t hint_1[6];
    uint8_t hint_2[6];
    uint8_t hint_3[6];
    uint8_t hint_4[6];
} CtrlRotary;

typedef struct __packed _CtrlThumbstick {
    // Must be packed (58 bytes).
    uint8_t mode;
    uint8_t radial_mode;
    uint8_t deadzone;
    uint8_t overlap;
    uint8_t deadzone_override;
    uint8_t antideadzone;
    uint8_t saturation;
    uint8_t outer_threshold;
    uint8_t push_auto_toggle;
    uint8_t sens_mouse;
    uint8_t sens_scroll;
    uint8_t sens_xy_ratio;
    uint8_t accel_curve;
    uint8_t rot_center_deadzone;
    uint8_t rot_entry_deadzone;
    uint8_t rot_anticlockwise;
    uint8_t rot_any_angle;
    uint8_t rot_rws_enabled;
    uint8_t rot_rws;
    uint8_t rot_sens_axis;
    uint8_t rot_smoothing;
    uint8_t rot_flick_time;
    uint8_t rot_keep_value;
    uint8_t _padding[35];
} CtrlThumbstick;

typedef struct __packed _CtrlGlyph {
    uint8_t actions[4];
    uint8_t glyph;
} CtrlGlyph;

typedef struct __packed _CtrlGlyphs {
    // Must be packed (58 bytes).
    CtrlGlyph glyphs[11];
    uint8_t padding[3];
} CtrlGlyphs;

typedef struct __packed _CtrlDaisyGroup {
    uint8_t actions_a[4];
    uint8_t actions_b[4];
    uint8_t actions_x[4];
    uint8_t actions_y[4];
} CtrlDaisyGroup;

typedef struct __packed _CtrlDaisy {
    // Must be packed (58 bytes).
    CtrlDaisyGroup groups[2];
    uint8_t _padding[26];
} CtrlDaisy;

typedef struct __packed _CtrlGyro {
    // Must be packed (58 bytes).
    uint8_t mode;
    uint8_t engage;
    // GyroSpace. Zero is local space, preserving profiles saved before this
    // field was introduced.
    uint8_t space;
    // Real-world sensitivity (1 RWS = one physical controller rotation is one
    // full in-game turn). When enabled, the X/Y incremental sensitivities are
    // derived on-device from RWS and the game's mouse counts per 360 degrees,
    // replacing the per-axis sens percent (Z keeps the percent). Profiles
    // saved before these fields existed read rws_enabled as zero.
    uint8_t rws_enabled;
    uint8_t rws_x;  // RWS, in CTRL_GYRO_RWS_FACTOR steps (horizontal).
    uint8_t rws_y;  // RWS, in CTRL_GYRO_RWS_FACTOR steps (vertical).
    uint8_t rws_counts_per_360[4];  // uint32 little-endian.
    // Low-speed smoothing knee (hssnf) applied to the incremental mouse
    // output: the angular speed below which the output is scaled down, in
    // CTRL_GYRO_SMOOTHING_FACTOR steps. Zero is off, so profiles saved before
    // this field existed (and firmware defaults) come up with the knee
    // disabled.
    uint8_t smoothing;
    uint8_t _padding[47];
} CtrlGyro;

typedef struct __packed _CtrlGyroAxis {
    // Must be packed (58 bytes).
    uint8_t actions_neg[4];
    uint8_t actions_pos[4];
    uint8_t angle_min;
    uint8_t angle_max;
    uint8_t hint_neg[14];
    uint8_t hint_pos[14];
    uint8_t sens;
    uint8_t _padding[19];
} CtrlGyroAxis;

typedef struct __packed _CtrlMacro {
    // Must be packed (58 bytes).
    uint8_t macro[2][28];
    uint8_t _padding[2];
} CtrlMacro;

// Custom Alpakka Lite extension: the physical modded buttons (4 next to the
// left bumper, 3 next to the right bumper). Mode zero (as read from profiles
// saved before the section existed) inherits the stock behavior of the
// switch (dpad/select/start section binding or scroll flick); any other mode
// diverts the physical switch to its own actions, leaving the stock section
// driven by passthrough only. Entries per column run bottom to top
// physically: left column (dpad left, scroll down, dpad up, select 2 = EL4
// to EL1), then right column (scroll up, dpad right, start 2 = ER3 to ER1).
#define EXTRA_BUTTONS_COUNT 7

typedef struct __packed _CtrlExtraButton {
    uint8_t mode;  // 0 = inherit stock behavior, else ButtonMode bits.
    uint8_t actions[4];
    uint8_t _reserved[3];
} CtrlExtraButton;

typedef struct __packed _CtrlExtraButtons {
    // Must be packed (58 bytes).
    CtrlExtraButton buttons[EXTRA_BUTTONS_COUNT];
    uint8_t _padding[2];
} CtrlExtraButtons;

typedef struct __packed _CtrlExtraButtonAux {
    uint8_t actions_secondary[4];  // Hold actions.
    uint8_t actions_terciary[4];   // Double press actions.
} CtrlExtraButtonAux;

typedef struct __packed _CtrlExtraButtonsAux {
    // Must be packed (58 bytes). Companion to CtrlExtraButtons: hold/double
    // action groups per extra button, same slot order. All-zero for profiles
    // saved before this section existed (press-only bindings).
    CtrlExtraButtonAux buttons[EXTRA_BUTTONS_COUNT];
    uint8_t _padding[2];
} CtrlExtraButtonsAux;

typedef union _CtrlSection {
    CtrlProfileMeta meta;
    CtrlButton button;
    CtrlRotary rotary;
    CtrlThumbstick thumbstick;
    CtrlGlyphs glyphs;
    CtrlDaisy daisy;
    CtrlGyro gyro;
    CtrlGyroAxis gyro_axis;
    CtrlMacro macro;
    CtrlExtraButtons extra_buttons;
    CtrlExtraButtonsAux extra_buttons_aux;
} CtrlSection;

#define CTRL_SECTIONS_LEN 64

typedef struct _CtrlProfile {
    CtrlSection sections[CTRL_SECTIONS_LEN];
} CtrlProfile;

Ctrl ctrl_empty();
Ctrl ctrl_log(uint8_t* offset_ptr, uint8_t len);
Ctrl ctrl_status_share();
Ctrl ctrl_config_share(uint8_t index);
Ctrl ctrl_section_share(uint8_t profile_index, uint8_t section_index);

void ctrl_config_set(Ctrl_cfg_type key, uint8_t preset, uint8_t values[6]);
