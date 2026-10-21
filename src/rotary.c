// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pico/time.h>
#include <hardware/gpio.h>
#include <hardware/sync.h>
#include "config.h"
#include "pin.h"
#include "profile.h"
#include "button.h"
#include "rotary.h"
#include "hid.h"
#include "logging.h"

// Running count of emitted rotary steps (+1 up, -1 down), wrapping. Only
// read by the passthrough tester stream (see webusb_stream_passthrough).
static int16_t rotary_steps = 0;

int16_t rotary_get_steps() {
    return rotary_steps;
}

void rotary_set_mode(uint8_t value) {
    Profile* profile = profile_get_active(false);
    Rotary* rotary = &(profile->rotary);
    rotary->mode = value;
}

// Rotary decoder for mechanical mouse-wheel encoders (3 pins: A, common, B),
// written against measurements of the SQXBK 9mm encoder on the passthrough
// tester's encoder diagnostics (state = A << 1 | B, 1 = contact open):
//
// - One notch = one A change + one B change. The wheel rests alternately at
//   00 and 11, so every notch goes 00 -> 11 or 11 -> 00.
// - The two in-between states are very unequal: 10 lasts many milliseconds,
//   01 is so brief that A and B effectively flip together. That made edge
//   order useless on half the notches (B also bounces heavily, ~25 raw edges
//   per notch), which broke every edge/timing based decoder tried before.
//
// So direction comes only from whether the wide 10 state was seen on the way
// between detents, never from timing:
//
//   00 -> 10 -> 11  down        00 -> 11 (via 01)  up
//   11 -> 10 -> 00  up          11 -> 00 (via 01)  down
//
// i.e. the standard quadrature sequence, up = 00 -> 01 -> 11 -> 10 -> 00.
// Seeing 01 needs no special handling: it is "not 10", which is right.
//
// Pins are polled every ROTARY_POLL_US from a hardware timer, and each pin
// is debounced on its own: its accepted level only changes after the raw
// level has disagreed for ROTARY_STABLE_SAMPLES consecutive samples (~1 ms).
// A step is emitted only on settling at the *other* detent, so a notch gives
// at most one step, and going partway and back gives none.
#define ROTARY_POLL_US 250
#define ROTARY_STABLE_SAMPLES 4
#define ROTARY_NO_DETENT 0xFF
static struct repeating_timer rotary_timer;
static uint8_t rotary_state = 0;  // Debounced A << 1 | B.
static uint8_t rotary_raw_counter[2] = {0, 0};  // Indexed by state bit (1 = A, 0 = B).
static uint8_t rotary_last_detent = ROTARY_NO_DETENT;  // 0b00, 0b11, or none yet.
static bool rotary_seen_10 = false;
// Diagnostics for the passthrough tester (see rotary_get_diagnostics), also
// indexed by state bit: debounced level changes, and raw edges (bounce
// included) as seen by the edge interrupt. Both wrap.
static volatile uint8_t rotary_debounced_changes[2] = {0, 0};
static volatile uint8_t rotary_raw_edges[2] = {0, 0};

static uint8_t rotary_read_state() {
    // Boards without an encoder (e.g. RP2350-Zero) never call this (see
    // rotary_init), but shifting by PIN_NONE would not compile.
    #if PIN_ROTARY_A == PIN_NONE || PIN_ROTARY_B == PIN_NONE
        return 0;
    #else
        // Single read of all pins, so A and B are sampled at the same instant.
        uint32_t pins = gpio_get_all();
        return (((pins >> PIN_ROTARY_A) & 1) << 1) | ((pins >> PIN_ROTARY_B) & 1);
    #endif
}

static void rotary_emit(int8_t step) {
    rotary_steps += step;
    Profile* profile = profile_get_active(false);
    Rotary* rotary = &(profile->rotary);
    rotary->timestamp = time_us_32();
    // Accumulate (rather than overwrite) so fast spins between reports are
    // not dropped; clamped well within int8.
    if (abs(rotary->increment + step) <= 16) rotary->increment += step;
    rotary->pending = true;
}

// Diagnostics only: counts raw edges, bounce included. Not used to decode.
static void rotary_edge(uint gpio, uint32_t events) {
    rotary_raw_edges[(gpio == PIN_ROTARY_A) ? 1 : 0]++;
}

static bool rotary_poll(struct repeating_timer *timer) {
    uint8_t raw = rotary_read_state();
    uint8_t state = rotary_state;
    for (uint8_t bit=0; bit<2; bit++) {
        uint8_t mask = 1 << bit;
        if ((raw & mask) == (state & mask)) {
            rotary_raw_counter[bit] = 0;
        } else if (++rotary_raw_counter[bit] >= ROTARY_STABLE_SAMPLES) {
            rotary_raw_counter[bit] = 0;
            state ^= mask;
            rotary_debounced_changes[bit]++;
        }
    }
    if (state == rotary_state) return true;
    rotary_state = state;
    if (state == 0b10) {
        rotary_seen_10 = true;
    } else if (state == 0b00 || state == 0b11) {
        if (rotary_last_detent == ROTARY_NO_DETENT) {
            // First detent after powering up between detents: reference only.
        } else if (state != rotary_last_detent) {
            bool to_11 = state == 0b11;
            bool up = to_11 != rotary_seen_10;
            rotary_emit(up ? 1 : -1);
        }
        rotary_last_detent = state;
        rotary_seen_10 = false;
    }
    return true;
}

void rotary_get_diagnostics(uint8_t out[5]) {
    #if PIN_ROTARY_A == PIN_NONE || PIN_ROTARY_B == PIN_NONE
        memset(out, 0, 5);
    #else
        out[0] = (rotary_state << 2) | rotary_read_state();
        out[1] = rotary_debounced_changes[1];
        out[2] = rotary_debounced_changes[0];
        out[3] = rotary_raw_edges[1];
        out[4] = rotary_raw_edges[0];
    #endif
}

void rotary_init() {
    if (PIN_ROTARY_A == PIN_NONE || PIN_ROTARY_B == PIN_NONE ) return;
    info("INIT: Rotary\n");
    gpio_init(PIN_ROTARY_A);
    gpio_init(PIN_ROTARY_B);
    gpio_set_dir(PIN_ROTARY_A, GPIO_IN);
    gpio_set_dir(PIN_ROTARY_B, GPIO_IN);
    gpio_pull_up(PIN_ROTARY_A);
    gpio_pull_up(PIN_ROTARY_B);
    sleep_us(10);  // Let the pull-ups settle before sampling the start state.
    rotary_state = rotary_read_state();
    // If it powered up between detents, the first detent it reaches only sets
    // the reference instead of counting as a step.
    bool at_detent = rotary_state == 0b00 || rotary_state == 0b11;
    rotary_last_detent = at_detent ? rotary_state : ROTARY_NO_DETENT;
    // Raw edge counting for diagnostics (shared GPIO callback, registered once).
    gpio_set_irq_enabled_with_callback(
        PIN_ROTARY_A,
        GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE,
        true,
        rotary_edge
    );
    gpio_set_irq_enabled(
        PIN_ROTARY_B,
        GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE,
        true
    );
    add_repeating_timer_us(-ROTARY_POLL_US, rotary_poll, NULL, &rotary_timer);
}

void Rotary__report(Rotary *self) {
    if (
        self->pending &&
        (time_us_32() > (self->timestamp + CFG_MOUSE_WHEEL_DEBOUNCE))
    ) {
        // Snapshot and clear with interrupts masked, since rotary_poll
        // accumulates into these from timer interrupt context.
        uint32_t irq_state = save_and_disable_interrupts();
        int8_t increment = self->increment;
        self->increment = 0;
        self->pending = false;
        restore_interrupts(irq_state);
        for(uint8_t rotated=0; rotated<abs(increment); rotated++) {
            uint8_t *actions = (
                increment > 0 ?
                self->actions[self->mode][ROTARY_UP] :
                self->actions[self->mode][ROTARY_DOWN]
            );
            hid_press_multiple(actions);
            hid_release_multiple_later(actions, 10);
        }
    }
}

void Rotary__reset(Rotary *self) {
    self->pending = false;
    self->increment = 0;
    self->timestamp = 0;
    // self->mode = 0;
}

void Rotary__config_mode(
    Rotary *self,
    uint8_t mode,
    Actions actions_up,
    Actions actions_down
) {
    memcpy(self->actions[mode][ROTARY_UP], actions_up, ACTIONS_LEN);
    memcpy(self->actions[mode][ROTARY_DOWN], actions_down, ACTIONS_LEN);
}

Rotary Rotary_ () {
    Rotary rotary;
    rotary.report = Rotary__report;
    rotary.reset = Rotary__reset;
    rotary.config_mode = Rotary__config_mode;
    rotary.pending = false;
    rotary.mode = 0;
    rotary.increment = 0;
    rotary.timestamp = 0;
    return rotary;
}
