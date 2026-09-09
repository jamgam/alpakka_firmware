// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include "button.h"
#include "thumbstick.h"
#include "dhat.h"
#include "rotary.h"
#include "gyro.h"
#include "webusb.h"
#include "common.h"
#include "config.h"

#define PROFILE_SLOTS 14

typedef enum ProfileIndex_enum {
    PROFILE_HOME,
    PROFILE_FPS_FUSION,
    PROFILE_RACING,
    PROFILE_CONSOLE,
    PROFILE_DESKTOP,
    PROFILE_FPS_WASD,
    PROFILE_FLIGHT,
    PROFILE_CONSOLE_LEGACY,
    PROFILE_RTS,
    PROFILE_CUSTOM_1,
    PROFILE_CUSTOM_2,
    PROFILE_CUSTOM_3,
    PROFILE_CUSTOM_4,
    PROFILE_HOME_GAMEPAD,
} ProfileIndex;

typedef struct Profile_struct Profile;
struct Profile_struct {
    void (*report) (Profile *self);
    void (*reset) (Profile *self);
    void (*load_from_config) (Profile *self, CtrlProfile *profile);
    Button select_1;
    Button select_2;
    Button start_1;
    Button start_2;
    Button dpad_down;
    Button dpad_right;
    Button dpad_left;
    Button dpad_up;
    Button a;
    Button b;
    Button x;
    Button y;
    Button hat_down;
    Button hat_right;
    Button hat_left;
    Button hat_up;
    Button hat_in;
    Button l1;
    Button l2;
    Button l3;
    Button l4;
    Button r1;
    Button r2;
    Button r4;
    // Physical modded buttons (Alpakka Lite only, see SECTION_EXTRA_BUTTONS).
    Button extras[EXTRA_BUTTONS_COUNT];
    Thumbstick left_thumbstick;
    Thumbstick right_thumbstick;
    Dhat dhat;
    Rotary rotary;
    Gyro gyro;
};
Profile Profile_ ();

// Per-tick breakdown of Profile__report, in microseconds, used to spot which
// input group is responsible when a loop tick overruns its budget.
typedef struct {
    uint32_t buttons;
    uint32_t thumbsticks;
    uint32_t gyro;
    uint32_t extras;
} ProfileReportSectionTimes;
extern ProfileReportSectionTimes profile_report_section_times;

void profile_init();
void profile_report_active();
// Fire one "flick" burst of the given actions (see profile.c): works on any
// action array, not just scroll notches. Used by the dedicated Alpakka Lite
// scroll switches, the bindable MOUSE_SCROLL_FLICK_UP/DOWN actions (see
// hid.c), and any NORMAL-mode button bound with the ButtonMode FLICK bit
// (see Button__handle_normal in button.c).
void profile_scroll_flick(uint8_t *actions);
void profile_reset_home_sleep(bool now);
bool profile_get_home_active();
// Packed bit i = physical (hardware) state of extra modded switch i (Alpakka
// Lite only; 0 on other devices) -- see profile_get_extra_buttons_physical
// in profile.c for the bit order and why it differs from Profile.extras[i].
uint8_t profile_get_extra_buttons_physical();
void profile_set_home(bool state);
void profile_set_home_gamepad(bool state);
void profile_set_home_virtual_press();
void profile_set_active(uint8_t index);
// Profile layers. Only the layers of the active profile are kept as runtimes,
// so switching profiles reloads them and switching layers is just a swap of
// which runtime the main loop reports.
void profile_set_layer(uint8_t layer, bool state);
void profile_toggle_layer(uint8_t layer);
uint8_t profile_get_active_layer();
// Reload the runtime for a wire profile index (layer in the high nibble), if
// that index currently has one. No-op for layers of a non-active profile,
// which are loaded when their profile becomes active.
void profile_load_runtime(uint8_t index);
void profile_set_lock_leds(bool lock);
void profile_set_reported_inputs(bool value);
void profile_notify_protocol_changed(Protocol protocol);
void profile_update_leds();
void profile_enable_all(bool value);
void profile_enable_abxy(bool value);
Profile* profile_get(uint8_t index);
Profile* profile_get_active(bool strict);
uint8_t profile_get_active_index(bool strict);

extern bool profile_led_lock;
