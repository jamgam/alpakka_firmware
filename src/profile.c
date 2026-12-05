// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <pico/time.h>
#include <hardware/gpio.h>
#include <string.h>
#include "config.h"
#include "profile.h"
#include "thumbstick.h"
#include "button.h"
#include "bus.h"
#include "pin.h"
#include "hid.h"
#include "led.h"
#include "logging.h"
#include "loop.h"
#include "common.h"
#include "power.h"
#include "wireless.h"

Profile profiles[PROFILE_SLOTS];
uint8_t profile_active_index = -1;
Protocol profile_protocol_was_changed = PROTOCOL_UNDEFINED;
bool profile_reported_inputs = false;

// Profile layers. Only the active profile's extra layers are kept as runtimes
// (index 0 is unused, the base layer lives in profiles[]), so a layer swap is
// just a change of which runtime gets reported, with no reload cost mid-game.
Profile profile_layers[CFG_PROFILE_LAYERS];
uint8_t profile_active_layer = 0;
// Physical pin of the switch holding the active layer, PIN_NONE when the layer
// was latched or engaged from a button with no hardware pin of its own.
uint8_t layer_hold_pin = PIN_NONE;
// Byte offsets, within a Profile struct, of buttons whose press latched a
// layer toggle and has not yet been seen released; -1 for an unused slot.
// More than one slot is needed because two different buttons can each be
// bound to a toggle and held at once. A pin cannot identify these on its own:
// most buttons on a passthrough-driven board (see passthrough_report) share
// the same PIN_VIRTUAL placeholder pin, and their "pressed" state is
// refreshed independently of any Button struct's own edge-detection anyway.
// The offset instead locates the same button slot inside whichever profile is
// presently active, layer over layer. See profile_toggle_layer.
#define LAYER_TOGGLE_GUARD_SLOTS 4
static int32_t layer_toggle_guard_offsets[LAYER_TOGGLE_GUARD_SLOTS] = {-1, -1, -1, -1};
static void profile_check_layer_hold();
static void profile_check_layer_toggle_guard();
static void profile_apply_layer(uint8_t target, uint8_t hold_pin);

// Matrix reset.
bool pending_reset = false;
uint8_t pending_reset_keep;  // Action that must be kept between resets.
// A layer swap resets the HID matrix, and also the entering runtime's button
// edge-detection state (see profile_resync_buttons) so a button already held
// physically resumes whatever it binds on the new layer, instead of sitting
// out until it is released and pressed again.
bool pending_matrix_reset = false;

// Home button.
Button home;
bool home_is_active = false;
bool home_gamepad_is_active = false;
uint64_t hold_home_to_sleep_ts = 0;

// Locks.
bool enabled_all = true;
bool enabled_abxy = true;
bool profile_led_lock = false;  // Extern.

// "Flick": a burst of notches that starts fast and coasts to a stop, like
// giving a real wheel a spin, instead of one notch per press. Despite the
// scroll-wheel name/origin, profile_scroll_flick presses+releases whatever
// actions it's given, so it also backs the generic ButtonMode FLICK modifier
// (see Button__handle_normal in button.c), which lets any NORMAL-mode button
// fire its bound actions as a flick burst instead of a plain press. Used by
// the dedicated Alpakka Lite scroll switches below, and by the bindable
// MOUSE_SCROLL_FLICK_UP/DOWN actions (see hid.c) on any device.
//
// Each entry is the cumulative delay (ms, from the moment of the press) at
// which one scroll notch fires. Widening gaps == deceleration. hid_press of a
// scroll action adds exactly one notch to the next mouse report, so N scheduled
// presses == N discrete notches spread over time.
// Relative gap *shape* between the notches of a flick, captured from a real
// wheel flick. Only the proportions matter here: each flick is rescaled to a
// total duration randomized inside the configured [min, max] ms window, so
// the shape stays but the speed varies. Notch count and duration window come
// from the config (SCROLL_BUTTONS, settable from the ctrl app); every flick
// fires the exact configured notch count, so the scroll distance never
// changes under you.
static const uint16_t scroll_gap_base[] = {13, 11, 10, 11, 15, 19};  // measured flick shape
#define SCROLL_GAP_BASE_LEN (sizeof(scroll_gap_base) / sizeof(scroll_gap_base[0]))
#define SCROLL_NOTCHES_MAX 24

// Tiny xorshift32 PRNG. Self-seeds from the timer on first use; we don't need
// cryptographic quality, just per-flick variety.
static uint32_t scroll_rng_state = 0;
static uint32_t scroll_rng_next() {
    uint32_t x = scroll_rng_state ? scroll_rng_state : (time_us_32() | 1u);
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    scroll_rng_state = x;
    return x;
}
// Random float in [lo, hi].
static float scroll_rng_range(float lo, float hi) {
    return lo + (hi - lo) * ((scroll_rng_next() & 0xFFFF) / 65535.0f);
}

// Fire one flick of the given actions. Each notch is a press + short release
// so non-scroll bindings behave as taps instead of sticking; scroll bindings
// ignore the release and just accumulate one notch, giving the flick.
void profile_scroll_flick(uint8_t *actions) {
    uint8_t notches = config_get_scroll_notches();
    if (notches > SCROLL_NOTCHES_MAX) notches = SCROLL_NOTCHES_MAX;
    if (notches <= 1) {
        hid_press_multiple_later(actions, 0);
        hid_release_multiple_later(actions, 10);
        return;
    }
    const uint8_t gaps = notches - 1;
    // Sample the measured gap shape at evenly spaced points (linear
    // interpolation), so any notch count keeps the same fast-start-then-coast
    // profile, and jitter each gap a little for per-notch texture...
    float w[SCROLL_NOTCHES_MAX - 1];
    float wsum = 0;
    for (uint8_t i = 0; i < gaps; i++) {
        float pos = gaps > 1 ? (float)i * (SCROLL_GAP_BASE_LEN - 1) / (gaps - 1) : 0;
        uint8_t k = (uint8_t)pos;
        uint8_t k1 = (k + 1 < SCROLL_GAP_BASE_LEN) ? k + 1 : k;
        float frac = pos - k;
        float base = scroll_gap_base[k] * (1 - frac) + scroll_gap_base[k1] * frac;
        w[i] = base * scroll_rng_range(0.85f, 1.15f);
        wsum += w[i];
    }
    // ...then rescale the whole flick to a random total duration, so however
    // the gaps wobbled, the flick still lands inside the configured window.
    float min_ms = config_get_scroll_flick_min_ms();
    float max_ms = config_get_scroll_flick_max_ms();
    if (max_ms < min_ms) max_ms = min_ms;
    float total = scroll_rng_range(min_ms, max_ms);
    float scale = total / wsum;
    uint32_t t = 0;  // Notch 0 fires now; the rest at their cumulative offsets.
    for (uint8_t i = 0; i < notches; i++) {
        hid_press_multiple_later(actions, (uint16_t)t);
        hid_release_multiple_later(actions, (uint16_t)(t + 10));
        if (i < gaps) t += (uint32_t)(w[i] * scale + 0.5f);
    }
}

#ifdef DEVICE_ALPAKKA_LITE
// Physical modded buttons, in the SECTION_EXTRA_BUTTONS wire order (left
// column top to bottom, then right column top to bottom). Always the real
// hardware pin regardless of configured mode -- see the extras loop in
// Profile__load_from_config, which is the only thing that reads real
// hardware for these 7 switches. GP18/GP19 (EL3/ER3) get their GPIO
// init/pull-up for free from Button_() when the extras loop constructs
// those slots, same as the other 5.
static const uint8_t extra_button_pins[EXTRA_BUTTONS_COUNT] = {
    PIN_DPAD_LEFT,    // EL4 (bottom left).
    PIN_SCROLL_DOWN,  // EL3.
    PIN_DPAD_UP,      // EL2.
    PIN_SELECT_2,     // EL1 (top left).
    PIN_SCROLL_UP,    // ER3 (bottom right).
    PIN_DPAD_RIGHT,   // ER2.
    PIN_START_2,      // ER1 (top right).
};

// Physical (hardware) state of the 7 extra modded switches, packed bit i =
// extra_button_pins[i] (EL4,EL3,EL2,EL1,ER3,ER2,ER1), regardless of each
// switch's configured mode. Unlike Profile.extras[i].is_pressed(), this is a
// non-destructive peek (is_pressed() consumes virtual_press as a side
// effect) -- for the app's passthrough tester page, which shows it alongside
// passthrough state since it is not itself driven by the passthrough
// gamepad.
uint8_t profile_get_extra_buttons_physical() {
    uint8_t out = 0;
    for (uint8_t i = 0; i < EXTRA_BUTTONS_COUNT; i++) {
        if (button_pin_is_pressed(extra_button_pins[i])) out |= (1 << i);
    }
    return out;
}
#else
uint8_t profile_get_extra_buttons_physical() {
    return 0;
}
#endif

void Profile__report(Profile *self) {
    if (!enabled_all) return;
    uint32_t t = time_us_32();
    bus_i2c_io_cache_update();
    home.report(&home);
    if (enabled_abxy) {
        self->a.report(&self->a);
        self->b.report(&self->b);
        self->x.report(&self->x);
        self->y.report(&self->y);
    }
    self->dpad_left.report(&self->dpad_left);
    self->dpad_right.report(&self->dpad_right);
    self->dpad_up.report(&self->dpad_up);
    self->dpad_down.report(&self->dpad_down);
    self->select_1.report(&self->select_1);
    self->select_2.report(&self->select_2);
    self->start_2.report(&self->start_1);
    self->start_1.report(&self->start_2);
    self->l1.report(&self->l1);
    self->r1.report(&self->r1);
    self->l2.report(&self->l2);
    self->r2.report(&self->r2);
    self->l4.report(&self->l4);
    self->r4.report(&self->r4);
    self->rotary.report(&self->rotary);
    uint32_t t_buttons = time_us_32();
    loop_timing_add(LOOP_T_BUTTONS, t_buttons - t);
    self->left_thumbstick.report(&self->left_thumbstick);
    #if defined DEVICE_ALPAKKA_V0
        self->dhat.report(&self->dhat);
    #elif defined DEVICE_ALPAKKA_V1 || DEVICE_ALPAKKA_LITE
        self->right_thumbstick.report(&self->right_thumbstick);
    #endif
    uint32_t t_sticks = time_us_32();
    loop_timing_add(LOOP_T_STICKS, t_sticks - t_buttons);
    self->gyro.report(&self->gyro);
    uint32_t t_gyro = time_us_32();
    loop_timing_add(LOOP_T_GYRO, t_gyro - t_sticks);
    #ifdef DEVICE_ALPAKKA_LITE
        for (uint8_t i = 0; i < EXTRA_BUTTONS_COUNT; i++) {
            self->extras[i].report(&self->extras[i]);
        }
        loop_timing_add(LOOP_T_BUTTONS, time_us_32() - t_gyro);
    #endif
}

void Profile__reset(Profile *self) {
    self->a.reset(&self->a);
    self->b.reset(&self->b);
    self->x.reset(&self->x);
    self->y.reset(&self->y);
    self->dpad_left.reset(&self->dpad_left);
    self->dpad_right.reset(&self->dpad_right);
    self->dpad_up.reset(&self->dpad_up);
    self->dpad_down.reset(&self->dpad_down);
    self->select_1.reset(&self->select_1);
    self->select_2.reset(&self->select_2);
    self->start_2.reset(&self->start_1);
    self->start_1.reset(&self->start_2);
    self->l1.reset(&self->l1);
    self->l2.reset(&self->l2);
    self->r1.reset(&self->r1);
    self->r2.reset(&self->r2);
    self->l4.reset(&self->l4);
    self->r4.reset(&self->r4);
    self->dhat.reset(&self->dhat);
    self->rotary.reset(&self->rotary);
    self->left_thumbstick.reset(&self->left_thumbstick);
    self->right_thumbstick.reset(&self->right_thumbstick);
    self->gyro.reset(&self->gyro);
    #ifdef DEVICE_ALPAKKA_LITE
    for (uint8_t i = 0; i < EXTRA_BUTTONS_COUNT; i++) {
        self->extras[i].reset(&self->extras[i]);
    }
    #endif
}

void Profile__load_from_config(Profile *self, CtrlProfile *profile) {
    // Buttons.
    self->a =          Button_from_ctrl(PIN_A,          profile->sections[SECTION_A]);
    self->b =          Button_from_ctrl(PIN_B,          profile->sections[SECTION_B]);
    self->x =          Button_from_ctrl(PIN_X,          profile->sections[SECTION_X]);
    self->y =          Button_from_ctrl(PIN_Y,          profile->sections[SECTION_Y]);
    self->dpad_left =  Button_from_ctrl(PIN_DPAD_LEFT,  profile->sections[SECTION_DPAD_LEFT]);
    self->dpad_right = Button_from_ctrl(PIN_DPAD_RIGHT, profile->sections[SECTION_DPAD_RIGHT]);
    self->dpad_up =    Button_from_ctrl(PIN_DPAD_UP,    profile->sections[SECTION_DPAD_UP]);
    self->dpad_down =  Button_from_ctrl(PIN_DPAD_DOWN,  profile->sections[SECTION_DPAD_DOWN]);
    self->select_1 =   Button_from_ctrl(PIN_SELECT_1,   profile->sections[SECTION_SELECT_1]);
    self->select_2 =   Button_from_ctrl(PIN_SELECT_2,   profile->sections[SECTION_SELECT_2]);
    self->start_2 =    Button_from_ctrl(PIN_START_2,    profile->sections[SECTION_START_2]);
    self->start_1 =    Button_from_ctrl(PIN_START_1,    profile->sections[SECTION_START_1]);
    self->l1 =         Button_from_ctrl(PIN_L1,         profile->sections[SECTION_L1]);
    self->l2 =         Button_from_ctrl(PIN_L2,         profile->sections[SECTION_L2]);
    self->r1 =         Button_from_ctrl(PIN_R1,         profile->sections[SECTION_R1]);
    self->r2 =         Button_from_ctrl(PIN_R2,         profile->sections[SECTION_R2]);
    self->l4 =         Button_from_ctrl(PIN_L4,         profile->sections[SECTION_L4]);
    self->r4 =         Button_from_ctrl(PIN_R4,         profile->sections[SECTION_R4]);
    #ifdef DEVICE_ALPAKKA_LITE
    // Extra (modded) buttons: each of the 7 physical switches does only
    // what SECTION_EXTRA_BUTTONS binds it to, full stop -- no fallback to
    // the stock section's own behavior for an unconfigured (mode 0) slot.
    // Physical control of a shared pin belongs exclusively to the extras
    // Button; the corresponding stock field (dpad_left/up, select_2,
    // dpad_right, start_2) is always forced virtual-only below, so it can
    // still be driven by passthrough's virtual_press but never reads real
    // hardware itself. The mode byte carries ButtonMode bits and the
    // hold/double action groups live in the companion
    // SECTION_EXTRA_BUTTONS_AUX section, so the extras support the full
    // regular button behaviors (hold, double, long, sticky, flick, sequence).
    CtrlExtraButtons extras = profile->sections[SECTION_EXTRA_BUTTONS].extra_buttons;
    CtrlExtraButtonsAux extras_aux = profile->sections[SECTION_EXTRA_BUTTONS_AUX].extra_buttons_aux;
    for (uint8_t i = 0; i < EXTRA_BUTTONS_COUNT; i++) {
        CtrlExtraButton extra = extras.buttons[i];
        CtrlExtraButtonAux aux = extras_aux.buttons[i];
        self->extras[i] = Button_(
            extra_button_pins[i], extra.mode, extra.actions,
            aux.actions_secondary, aux.actions_terciary);
        self->extras[i].sequence_delay = extra.sequence_delay * CTRL_SEQUENCE_DELAY_FACTOR;
        self->extras[i].turn_angle = extra.turn_angle;
        self->extras[i].turn_time = extra.turn_time * CTRL_TURN_TIME_FACTOR;
    }
    self->dpad_left.pin  = PIN_VIRTUAL;
    self->dpad_up.pin    = PIN_VIRTUAL;
    self->select_2.pin   = PIN_VIRTUAL;
    self->dpad_right.pin = PIN_VIRTUAL;
    self->start_2.pin    = PIN_VIRTUAL;
    #endif
    // Rotary.
    CtrlRotary up = profile->sections[SECTION_ROTARY_UP].rotary;
    CtrlRotary down = profile->sections[SECTION_ROTARY_DOWN].rotary;
    Rotary rotary = Rotary_();
    rotary.config_mode(&rotary, 0, up.actions_0, down.actions_0);
    rotary.config_mode(&rotary, 1, up.actions_1, down.actions_1);
    rotary.config_mode(&rotary, 2, up.actions_2, down.actions_2);
    rotary.config_mode(&rotary, 3, up.actions_3, down.actions_3);
    rotary.config_mode(&rotary, 4, up.actions_4, down.actions_4);
    self->rotary = rotary;
    // Thumbsticks.
    thumbstick_from_ctrl(&(self->left_thumbstick), profile, 0);
    thumbstick_from_ctrl(&(self->right_thumbstick), profile, 1);
    // Dhat.
    self->dhat = Dhat_(
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_LEFT]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_RIGHT]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_UP]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_DOWN]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_UL]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_UR]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_DL]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_DR]),
        Button_from_ctrl(PIN_VIRTUAL, profile->sections[SECTION_RSTICK_PUSH])
    );
    // Gyro.
    CtrlGyro ctrl_gyro = profile->sections[SECTION_GYRO_SETTINGS].gyro;
    CtrlGyroAxis ctrl_gyro_x = profile->sections[SECTION_GYRO_X].gyro_axis;
    CtrlGyroAxis ctrl_gyro_y = profile->sections[SECTION_GYRO_Y].gyro_axis;
    CtrlGyroAxis ctrl_gyro_z = profile->sections[SECTION_GYRO_Z].gyro_axis;
    self->gyro = Gyro_(
        ctrl_gyro.mode,
        ctrl_gyro.space,
        ctrl_gyro.smoothing * CTRL_GYRO_SMOOTHING_FACTOR,
        ctrl_gyro.engage
    );
    // Real-world sensitivity: derive the X/Y sens from RWS and the game's
    // mouse counts per 360 degrees, so that counts emitted per physical
    // rotation match RWS x counts-per-360. Counts emitted per degree at
    // sens 1.0 are tick_rate x raw-units-per-dps x base sensitivity (see
    // Gyro__report_incremental); exact only at mouse sens preset 1.0x
    // (800 DPI), with the accel curve off, and (if the smoothing knee is
    // enabled) above it.
    uint32_t rws_counts_per_360 =
        ctrl_gyro.rws_counts_per_360[0] |
        (ctrl_gyro.rws_counts_per_360[1] << 8) |
        (ctrl_gyro.rws_counts_per_360[2] << 16) |
        ((uint32_t)ctrl_gyro.rws_counts_per_360[3] << 24);
    bool rws = ctrl_gyro.rws_enabled && rws_counts_per_360 > 0;
    // MOUSE_TURN_LEFT/RIGHT buttons share the game's counts per 360 degrees,
    // whether or not gyro RWS itself is enabled.
    self->turn_counts_per_degree = rws_counts_per_360 / 360.0f;
    float sens_x = (ctrl_gyro_x.sens ?: 100.0f) / 100.0f;
    float sens_y = (ctrl_gyro_y.sens ?: 100.0f) / 100.0f;
    // Gamepad axis output keeps the plain sens percent, since RWS is defined
    // in mouse counts and does not translate into a stick deflection.
    float stick_sens_x = sens_x;
    float stick_sens_y = sens_y;
    if (rws) {
        float counts_per_degree = CFG_TICK_FREQUENCY * GYRO_RAW_PER_DPS * CFG_GYRO_SENSITIVITY;
        sens_x = (ctrl_gyro.rws_x * CTRL_GYRO_RWS_FACTOR) * rws_counts_per_360 / (360 * counts_per_degree);
        sens_y = (ctrl_gyro.rws_y * CTRL_GYRO_RWS_FACTOR) * rws_counts_per_360 / (360 * counts_per_degree);
    }
    self->gyro.config_x(
        &(self->gyro),
        (int8_t)ctrl_gyro_x.angle_min,
        (int8_t)ctrl_gyro_x.angle_max,
        ctrl_gyro_x.actions_neg,
        ctrl_gyro_x.actions_pos,
        sens_x,
        stick_sens_x
    );
    self->gyro.config_y(
        &(self->gyro),
        (int8_t)ctrl_gyro_y.angle_min,
        (int8_t)ctrl_gyro_y.angle_max,
        ctrl_gyro_y.actions_neg,
        ctrl_gyro_y.actions_pos,
        sens_y,
        stick_sens_y
    );
    self->gyro.config_z(
        &(self->gyro),
        (int8_t)ctrl_gyro_z.angle_min,
        (int8_t)ctrl_gyro_z.angle_max,
        ctrl_gyro_z.actions_neg,
        ctrl_gyro_z.actions_pos,
        (ctrl_gyro_z.sens ?: 100.0f) / 100.0f,
        (ctrl_gyro_z.sens ?: 100.0f) / 100.0f
    );
    // Gyro-to-stick by RWS: with the game's turn speed at full deflection,
    // X/Y gamepad axis output uses the same RWS as the mouse output instead
    // of the sens percent. Needs RWS enabled, but not counts per 360.
    uint16_t turn_x = ctrl_gyro.stick_turn_speed_x[0] | (ctrl_gyro.stick_turn_speed_x[1] << 8);
    uint16_t turn_y = ctrl_gyro.stick_turn_speed_y[0] | (ctrl_gyro.stick_turn_speed_y[1] << 8);
    uint16_t boost_x = ctrl_gyro.stick_boost_x[0] | (ctrl_gyro.stick_boost_x[1] << 8);
    uint16_t boost_y = ctrl_gyro.stick_boost_y[0] | (ctrl_gyro.stick_boost_y[1] << 8);
    bool stick_rws = ctrl_gyro.rws_enabled;
    self->gyro.config_stick_turn(
        &(self->gyro),
        (GyroStickAxis){
            .rws = ctrl_gyro.rws_x * CTRL_GYRO_RWS_FACTOR,
            .turn_dps = stick_rws && ctrl_gyro.rws_x ? turn_x : 0,
            .boost_dps = boost_x,
        },
        (GyroStickAxis){
            .rws = ctrl_gyro.rws_y * CTRL_GYRO_RWS_FACTOR,
            .turn_dps = stick_rws && ctrl_gyro.rws_y ? turn_y : 0,
            .boost_dps = boost_y,
        },
        (GyroStickConfig){
            .catchup = ctrl_gyro.stick_catchup,
            .catchup_disengaged = ctrl_gyro.stick_catchup_disengaged,
            .curve = ctrl_gyro.stick_curve ?
                ctrl_gyro.stick_curve * CTRL_GYRO_STICK_CURVE_FACTOR : 1,
            .boost_delay_s = ctrl_gyro.stick_boost_delay * CTRL_GYRO_STICK_BOOST_TIME_FACTOR / 1000.0,
            .boost_ramp_s = ctrl_gyro.stick_boost_ramp * CTRL_GYRO_STICK_BOOST_TIME_FACTOR / 1000.0,
            .deadzone = ctrl_gyro.stick_deadzone * CTRL_GYRO_STICK_DEADZONE_FACTOR / 100.0,
            .deadzone_square = ctrl_gyro.stick_deadzone_shape == 1,
            .rest_dps = ctrl_gyro.stick_rest * CTRL_GYRO_STICK_REST_FACTOR,
            .window_ticks = (ctrl_gyro.stick_window_ms * CFG_TICK_FREQUENCY) / 1000,
        }
    );
    self->gyro.config_vdamp(
        &(self->gyro),
        ctrl_gyro.vdamp_strength / 100.0,
        ctrl_gyro.vdamp_start * CTRL_GYRO_VDAMP_START_FACTOR
    );
    #ifdef DEVICE_ALPAKKA_LITE
    // Stick mix, triggered by one of the extra buttons (1-based slot).
    uint8_t mix_slot = ctrl_gyro.stick_mix_button;
    if (mix_slot >= 1 && mix_slot <= EXTRA_BUTTONS_COUNT) {
        self->gyro.config_stick_mix(
            &(self->gyro),
            (GyroStickMix){
                .pin = extra_button_pins[mix_slot - 1],
                .x = gyro_stick_mix_axis_from_ctrl(ctrl_gyro.stick_mix_x),
                .y = gyro_stick_mix_axis_from_ctrl(ctrl_gyro.stick_mix_y),
            }
        );
    }
    #endif
}

Profile Profile_ () {
    Profile profile;
    profile.report = Profile__report;
    profile.reset = Profile__reset;
    profile.load_from_config = Profile__load_from_config;
    profile.turn_counts_per_degree = 0;
    return profile;
}

// ============================================================================
// Independent functions.

void profile_reset_all_profiles() {
    config_tune_set_mode(0);
    for(uint8_t i=0; i<PROFILE_SLOTS; i++) {
        profiles[i].reset(&profiles[i]);
    }
    for(uint8_t i=1; i<CFG_PROFILE_LAYERS; i++) {
        profile_layers[i].reset(&profile_layers[i]);
    }
}

// Front LED pattern that identifies the active profile. LED_NONE for indexes
// with no pattern of their own (home and home-gamepad), which leaves whatever
// the LEDs were showing untouched, as before.
static uint8_t profile_led_mask() {
    switch (profile_active_index) {
        case 1: return LED_UP;
        case 2: return LED_RIGHT;
        case 3: return LED_DOWN;
        case 4: return LED_LEFT;
        case 5: return LED_TRIANGLE_UP;
        case 6: return LED_TRIANGLE_RIGHT;
        case 7: return LED_TRIANGLE_DOWN;
        case 8: return LED_TRIANGLE_LEFT;
        case 9: return LED_UP+LED_RIGHT;
        case 10: return LED_RIGHT+LED_DOWN;
        case 11: return LED_DOWN+LED_LEFT;
        case 12: return LED_LEFT+LED_UP;
        default: return LED_NONE;
    }
}

void profile_update_leds() {
    if (profile_led_lock) return;
    uint8_t mask = profile_led_mask();
    if (home_is_active) {
        led_static_mask(LED_ALL);
        if (mask) led_blink_mask(mask);
        led_set_mode(LED_MODE_BLINK);
    } else if (profile_active_layer) {
        // On an extra layer the profile pattern blinks instead of sitting
        // steady, so it is obvious the controller is not on its base bindings.
        led_static_mask(LED_NONE);
        if (mask) led_blink_mask(mask);
        led_set_mode(LED_MODE_BLINK);
    } else {
        if (mask) led_idle_mask(mask);
        led_set_mode(LED_MODE_IDLE);
    }
}

void profile_reset_all() {
    // Reset HID state matrix. Optionally keep certain actions.
    hid_matrix_reset(pending_reset_keep);
    // Reset all profiles runtimes.
    profile_reset_all_profiles();
    // Reset flags.
    pending_reset = false;
    pending_reset_keep = 0;
}

void profile_check_home_sleep() {
    // Check if home button is held super long, and go to sleep.
    if (home_is_active && hold_home_to_sleep_ts) {
        uint64_t threshold = hold_home_to_sleep_ts + (CFG_HOME_SLEEP_TIME*1000);
        if (time_us_64() > threshold) {
            info("Dormant mode requested by long press home\n");
            power_dormant();
        }
        // Disable hold-home-sleep if there were reports (home profile was used).
        if (profile_reported_inputs) {
            profile_reset_home_sleep(false);
        }
    }
}

void profile_report_active() {
    // If protocol was changed.
    if (profile_protocol_was_changed >= 0 && !home_is_active) {
        #ifdef DEVICE_ALPAKKA_V1
            // Notify dongle so it syncs on the same protocol.
            wireless_send_usb_protocol(profile_protocol_was_changed);
            sleep_ms(10);  // Enough time for wireless packet to be sent.
        #endif
        power_restart();
    }
    // Drop a layer whose switch was released before anything is reported.
    profile_check_layer_hold();
    // Re-arm the layer toggle guard once its switch is released.
    profile_check_layer_toggle_guard();
    // Reset all profiles (state) if needed.
    if (pending_reset) profile_reset_all();
    // A layer swap only clears the outputs (see pending_matrix_reset): actions
    // held across the swap are released, and resume on the next press.
    if (pending_matrix_reset) {
        hid_matrix_reset(0);
        pending_matrix_reset = false;
    }
    // Report active profile.
    Profile* profile = profile_get_active(false);
    profile_reported_inputs = false;
    profile->report(profile);
    hid_turn_report(profile->turn_counts_per_degree);
    profile_check_home_sleep();
}

void profile_reset_home_sleep(bool now) {
    if (now) hold_home_to_sleep_ts = time_us_64();
    else hold_home_to_sleep_ts = 0;
}

bool profile_get_home_active() {
    return home_is_active;
}

void profile_set_home(bool state) {
    info("Profile: Home %s\n", state ? "on" : "off");
    // The home button is not part of any profile runtime, so it keeps working
    // on every layer. Dropping the layer here makes it the guaranteed way back
    // to the base bindings if a layer was engaged from a button the layer
    // itself does not bind.
    if (state) profile_apply_layer(0, PIN_NONE);
    home_is_active = state;
    if (state) {
        led_static_mask(LED_ALL);
        led_set_mode(LED_MODE_ENGAGE);
        profile_reset_home_sleep(true);  // Init home-to-sleep timer.
    } else {
        profile_update_leds();
    }
    pending_reset = true;
}

void profile_set_home_gamepad(bool state) {
    home_gamepad_is_active = state;
    if (state) {
        led_static_mask(LED_NONE);
        led_set_mode(LED_MODE_ENGAGE);
    } else {
        profile_update_leds();
    }
    pending_reset = true;
    pending_reset_keep = GAMEPAD_HOME;  // Do not reset held gamepad home.
}

void profile_set_home_virtual_press() {
    home.virtual_press = true;
}

// Load the runtimes for the extra layers of the profile that is becoming
// active. Done on the profile switch (not on the layer swap) so that engaging
// a layer mid-game costs nothing.
static void profile_load_active_layers() {
    for(uint8_t layer=1; layer<CFG_PROFILE_LAYERS; layer++) {
        Profile *runtime = &profile_layers[layer];
        runtime->load_from_config(
            runtime,
            config_profile_read(ctrl_profile_index(profile_active_index, layer))
        );
    }
}

void profile_load_runtime(uint8_t index) {
    uint8_t profile = ctrl_profile_of(index);
    uint8_t layer = ctrl_layer_of(index);
    if (profile >= PROFILE_SLOTS || layer >= CFG_PROFILE_LAYERS) return;
    Profile *runtime;
    if (!layer) {
        runtime = &profiles[profile];
    } else {
        // Extra layers only have a runtime while their profile is active.
        if (profile != profile_active_index) return;
        runtime = &profile_layers[layer];
    }
    runtime->load_from_config(runtime, config_profile_read(index));
}

void profile_set_active(uint8_t index) {
    // Reset hold-to-sleep countdown if user changes profile.
    profile_reset_home_sleep(true);
    // Change profile.
    if (index != profile_active_index) {
        info("Profile: Profile %i\n", index);
        profile_active_index = index;
        // Stick mix presets override the profile's own stick mix, so a new
        // profile starts from its own.
        gyro_stick_mix_preset_clear();
        // A layer is a property of the profile it belongs to, so switching
        // profiles always lands on the new profile's base layer.
        profile_active_layer = 0;
        profile_load_active_layers();
        config_set_profile(index);
    }
    // Update frontal leds.
    profile_update_leds();
}

uint8_t profile_get_active_layer() {
    return profile_active_layer;
}

// Clear a profile runtime's button edge-detection state (but not the HID
// matrix, see pending_matrix_reset). Called on the runtime a layer swap is
// entering, so a button that is already held physically does not find itself
// still marked pressed from a previous visit to that runtime: with state
// cleared, the next report sees a fresh press edge and (re-)engages whatever
// that runtime binds, instead of silently sitting out until the physical
// button is released and pressed again. This applies even to the button that
// triggered the swap, so any other action bundled on the same key resumes;
// profile_toggle_layer guards separately against that same fresh edge
// re-triggering the layer switch itself.
static void profile_resync_buttons(Profile *self) {
    self->a.reset(&self->a);
    self->b.reset(&self->b);
    self->x.reset(&self->x);
    self->y.reset(&self->y);
    self->dpad_left.reset(&self->dpad_left);
    self->dpad_right.reset(&self->dpad_right);
    self->dpad_up.reset(&self->dpad_up);
    self->dpad_down.reset(&self->dpad_down);
    self->select_1.reset(&self->select_1);
    self->select_2.reset(&self->select_2);
    self->start_1.reset(&self->start_1);
    self->start_2.reset(&self->start_2);
    self->l1.reset(&self->l1);
    self->l2.reset(&self->l2);
    self->r1.reset(&self->r1);
    self->r2.reset(&self->r2);
    self->l4.reset(&self->l4);
    self->r4.reset(&self->r4);
    #ifdef DEVICE_ALPAKKA_LITE
    for (uint8_t i = 0; i < EXTRA_BUTTONS_COUNT; i++) {
        self->extras[i].reset(&self->extras[i]);
    }
    #endif
}

static void profile_apply_layer(uint8_t target, uint8_t hold_pin) {
    if (target == profile_active_layer) return;
    profile_active_layer = target;
    layer_hold_pin = hold_pin;
    pending_matrix_reset = true;
    profile_resync_buttons(target ? &profile_layers[target] : &profiles[profile_active_index]);
    // The app tracks the active layer through the same share as the profile.
    webusb_set_pending_config_share(ACTIVE_PROFILE);
    profile_update_leds();
}

void profile_set_layer(uint8_t layer, bool state) {
    if (layer == 0 || layer >= CFG_PROFILE_LAYERS) return;
    if (state) {
        // Remember the physical switch engaging the layer, so the layer can be
        // dropped from the release of that switch alone (profile_check_layer_
        // hold). Passthrough-driven buttons have no pin to watch, and rely on
        // the layer carrying the same binding, which it does unless the user
        // clears it: layers start as a copy of the base layer.
        uint8_t pin = button_reporting ? button_reporting->pin : PIN_NONE;
        if (pin >= PIN_GROUP_SPECIAL) pin = PIN_NONE;
        profile_apply_layer(layer, pin);
    } else {
        // A release only drops the layer it engaged, so overlapping layer
        // holds cannot strand the controller on a layer nobody is holding.
        if (profile_active_layer != layer) return;
        profile_apply_layer(0, PIN_NONE);
    }
}

// Byte offset of `trigger` within `source`, or -1 if `trigger` is not one of
// source's own button members (e.g. the always-on home button is not part of
// any Profile struct, or there was no reporting button at all).
static int32_t profile_button_offset(Profile *source, Button *trigger) {
    if (!trigger) return -1;
    intptr_t offset = (uint8_t*)trigger - (uint8_t*)source;
    if (offset < 0 || (size_t)offset + sizeof(Button) > sizeof(Profile)) return -1;
    return (int32_t)offset;
}

// Like Button__is_pressed, but never consumes virtual_press: used to poll
// whether a button is still held without disturbing its own report.
static bool profile_button_is_held(Button *self) {
    if (self->pin == PIN_NONE) return false;
    if (self->virtual_press) return true;
    if (self->pin == PIN_VIRTUAL) return false;
    return button_pin_is_pressed(self->pin);
}

void profile_toggle_layer(uint8_t layer) {
    if (layer == 0 || layer >= CFG_PROFILE_LAYERS) return;
    // Entering the target layer gives every button (including this one) a
    // fresh press edge (see profile_resync_buttons); a passthrough-driven
    // button's "pressed" state is also refreshed independently of that edge,
    // every tick, for as long as it is held (see passthrough_report). Either
    // way, a toggle bound on both layers to the same key would fire again
    // immediately off the continued press, flipping straight back before the
    // key is ever released. Guard against a re-fire from the same still-held
    // button (one slot per still-held toggle button, since more than one can
    // be held at a time); a slot is freed again once its button is seen not
    // held (see profile_check_layer_toggle_guard).
    int32_t offset = profile_button_offset(profile_get_active(false), button_reporting);
    if (offset >= 0) {
        int8_t free_slot = -1;
        for (uint8_t i = 0; i < LAYER_TOGGLE_GUARD_SLOTS; i++) {
            if (layer_toggle_guard_offsets[i] == offset) return;
            if (free_slot < 0 && layer_toggle_guard_offsets[i] < 0) free_slot = i;
        }
        // If every slot is taken, this button's own re-fires go unguarded
        // until one frees up: an unlikely case of more simultaneously-held
        // toggle buttons than we track.
        if (free_slot >= 0) layer_toggle_guard_offsets[free_slot] = offset;
    }
    // Latched, so no button is watched for dropping the layer: it stays until
    // triggered again.
    profile_apply_layer(profile_active_layer == layer ? 0 : layer, PIN_NONE);
}

// Drop a held layer as soon as the switch that engaged it is released, even if
// the layer itself does not bind the layer key. Without this the release edge
// would have to come from the layer's own runtime, and clearing that binding
// would strand the controller on the layer.
static void profile_check_layer_hold() {
    if (layer_hold_pin == PIN_NONE) return;
    if (button_pin_is_pressed(layer_hold_pin)) return;
    profile_apply_layer(0, PIN_NONE);
}

// Free a guard slot once the button that latched it has been seen not held,
// so the next press on it can toggle again. Looked up fresh in whichever
// profile is presently active: the button that triggered a swap belongs to
// the runtime being left, which stops being reported (and so stops being fed
// by passthrough) the moment the swap happens.
static void profile_check_layer_toggle_guard() {
    Profile *active = profile_get_active(false);
    for (uint8_t i = 0; i < LAYER_TOGGLE_GUARD_SLOTS; i++) {
        if (layer_toggle_guard_offsets[i] < 0) continue;
        Button *button = (Button*)((uint8_t*)active + layer_toggle_guard_offsets[i]);
        if (!profile_button_is_held(button)) layer_toggle_guard_offsets[i] = -1;
    }
}

Profile* profile_get_active(bool strict) {
    if (strict) {
        return &profiles[profile_active_index];
    } else {
        if (home_is_active) return &profiles[PROFILE_HOME];
        else if (home_gamepad_is_active) return &profiles[PROFILE_HOME_GAMEPAD];
        else if (profile_active_layer) return &profile_layers[profile_active_layer];
        else return &profiles[profile_active_index];
    }
}

Profile* profile_get(uint8_t index) {
    return &profiles[index];
}

uint8_t profile_get_active_index(bool strict) {
    if (strict) {
        return profile_active_index;
    } else {
        if (home_is_active) return 0;
        else return profile_active_index;
    }
}

void profile_set_reported_inputs(bool value) {
    profile_reported_inputs = value;
}

void profile_enable_all(bool value) {
    enabled_all = value;
}

void profile_enable_abxy(bool value) {
    enabled_abxy = value;
}

void profile_notify_protocol_changed(Protocol protocol) {
    hid_set_allow_communication(false);
    profile_protocol_was_changed = (int8_t)protocol;
}

void profile_init() {
    info("INIT: Profiles\n");
    // Home button setup.
    Actions actions = {PROC_HOME};
    Actions actions_secondary = {0, 0, 0, 0};
    Actions actions_terciary = {GAMEPAD_HOME, PROC_HOME_GAMEPAD, PROC_IGNORE_LED_WARNINGS};
    home = Button_(PIN_HOME, DOUBLE|IMMEDIATE, actions, actions_secondary, actions_terciary);
    // Profiles setup.
    for(uint8_t i=0; i<PROFILE_SLOTS; i++) {
        profiles[i] = Profile_();
        profiles[i].load_from_config(&(profiles[i]), config_profile_read(i));
    }
    // Layer runtimes get their methods once here; their bindings are (re)loaded
    // by profile_set_active, for whichever profile is active.
    for(uint8_t i=1; i<CFG_PROFILE_LAYERS; i++) {
        profile_layers[i] = Profile_();
    }
    profile_set_active(config_get_profile());
}
