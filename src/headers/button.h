// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include <stdbool.h>
#include <pico/stdlib.h>
#include "ctrl.h"

#define ACTIONS_LEN 4

typedef uint8_t Actions[ACTIONS_LEN];

typedef enum _ButtonMode {
    NORMAL = 1,
    HOLD = 2,
    DOUBLE = 4,
    IMMEDIATE = 8,
    LONG = 16,
    STICKY = 32,
    // Modifier for NORMAL mode: on press, fire the bound actions as a
    // decelerating flick burst (see profile_scroll_flick) instead of a plain
    // press/hold. Shares the SCROLL_BUTTONS notch/timing config. Only
    // Button__handle_normal checks this bit; combining it with HOLD/DOUBLE/
    // STICKY has no effect on firmware, and the ctrl app only exposes it for
    // plain (NORMAL) buttons.
    FLICK = 64,
    // Modifier for NORMAL mode: on press, fire `actions` as a quick click,
    // then after `Button.sequence_delay` (see CtrlButton.sequence_delay in
    // ctrl.h) fire `actions_secondary` as a second quick click, instead of a
    // plain press/hold of `actions`. Like FLICK, only Button__handle_normal
    // checks this bit, it self-manages its own release timing (the physical
    // release does nothing), and it's mutually exclusive with FLICK/HOLD/
    // DOUBLE/STICKY in the ctrl app.
    SEQUENCE = 128,
} ButtonMode;

typedef struct Button_struct Button;
struct Button_struct {
    bool (*is_pressed) (Button *self);
    void (*report) (Button *self);
    void (*reset) (Button *self);
    void (*handle_normal) (Button *self);
    void (*handle_hold) (Button *self);
    void (*handle_double) (Button *self);
    void (*handle_hold_double) (Button *self);
    void (*handle_sticky) (Button *self);
    uint8_t pin;
    ButtonMode mode;
    Actions actions;
    Actions actions_secondary;
    Actions actions_terciary;
    // ButtonMode SEQUENCE: delay before actions_secondary, in ms. Zero for
    // buttons not built from a ctrl profile (see Button_from_ctrl).
    uint16_t sequence_delay;
    // MOUSE_TURN_LEFT/RIGHT bound on this button: angle in degrees (0 =
    // CFG_TURN_DEFAULT_ANGLE) and smoothing time in ms (0 = instant). See
    // CtrlButton.turn_angle/turn_time and hid_turn.
    uint8_t turn_angle;
    uint16_t turn_time;
    bool state_primary;
    bool state_secondary;
    bool state_terciary;
    bool emitted_primary;
    bool virtual_press;
    uint64_t press_timestamp;
    uint64_t press_timestamp_prev;
    bool timestamps_updated;
};

Button Button_ (
    uint8_t pin,
    ButtonMode mode,
    Actions actions,
    Actions actions_secondary,
    Actions actions_terciary
);

Button Button_from_ctrl(
    uint8_t pin,
    CtrlSection section
);

// Button currently being reported, NULL outside of a button report.
extern Button *button_reporting;
bool button_pin_is_pressed(uint8_t pin);
