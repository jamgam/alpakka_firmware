// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

/*
HID layer is responsible for managing all the outputs that are sent to the
operating system (via USB or wireless), by keeping a register of all the active
actions (requested by the current profile) and syncing its state with the
available interfaces (keyboard, mouse, gamepad...).

Physical controller --> Profile --> [HID layer] --> HID keyboard
                    --> Profile -->             --> HID mouse
                    --> Profile -->             --> XInput gamepad
                    --> Profile -->             --> Internal procedures

At the end of each cycle (determined by the polling rate) the HID layer checks
if the potential new report is different from the last report sent to the
interfaces (USB keyboard, USB mouse, gamepad...), and sends the report if
required.

The state matrix is a representation of all the actions that could be sent
(output) and internal operations (procedures) requested by the user. It keep
track of how many references to these actions are active.
As a simplification: Button presses increase the counter by one, and button
releases decrease the counter by one.

To avoid orphan references, the state matrix is usually re-initialized (reset)
to zeros when the user changes the active profile, otherwise the disabled
profile won't ever trigger the corresponding counter decrease of held buttons
during the profile change.

The replay feature was introduced as a simple mechanism to prevent stuck inputs
if the last wireless report is lost (since the protocol does not have
packet-received confirmation nor any resend logic yet).
It works by re-sending (replaying) the last report of an specific report type
several times, and therefore reducing the chances that all these packets are
lost. To determine what is considered "last" it keeps counters of how many
polling cycles passed since the last report (per report type), then after
HID_REPLAY_THRESHOLD is excedeed the last report is replayed a fixed amount of
times determined by HID_REPLAY_N_TIMES. When HID_REPLAY_N_TIMES is excedeed
nothing will happen anymore until new inputs are sent, which will reset the
replay counters.
Flow diagram: docs/replay.md
*/

#include <tusb.h>
#include <device/usbd_pvt.h>
#include "button.h"
#include "config.h"
#include "ctrl.h"
#include "gyro.h"
#include "hid.h"
#include "imu.h"
#include "wireless.h"
#include "profile.h"
#include "xinput.h"
#include "common.h"
#include "webusb.h"
#include "logging.h"
#include "thanks.h"
#include "power.h"

// Toggle to prevent any further communication. Main use case being turning it
// off while the protocol is being changed to avoid incoherent outputs.
static bool hid_allow_communication = true;

bool synced_keyboard = false;
bool synced_mouse = false;
bool synced_gamepad = false;
uint8_t priority_mouse = 0;
uint8_t priority_gamepad = 0;

uint16_t alarms = 0;
alarm_pool_t *alarm_pool;

uint8_t state_matrix[256] = {0,};
double mouse_x = 0;
double mouse_y = 0;
double mouse_scroll_x = 0;
double mouse_scroll_y = 0;
double gamepad_axis[6] = {0,};
double gamepad_axis_last[6] = {0,};

// Replay reports.
static KeyboardReport last_report_keyboard;
static MouseReport last_report_mouse;
// Wired HID report timing, read by the USB frame lock stats (loop.c).
static uint32_t wired_arm_us = 0;  // When the last report was armed.
static bool wired_busy = false;  // A report was due but the endpoint was busy.
static GamepadReport last_report_gamepad;
static XInputReport last_report_xinput;

// Replay state (array to support multiple report types), using ReportType as index.
// 0=unused, 1=keyboard, 2=mouse, 3=gamepad/xinput.
static bool report_was_sent[4] = {false,};  // Prevent replay if no report was ever sent.
static uint8_t cycles_without_reporting[4] = {0,};  // Cycles since the last report.
static uint8_t replayed_ntimes[4] = {0,};  // How many times the last report was replayed.

void hid_set_allow_communication(bool value) {
    hid_allow_communication = value;
}

void hid_matrix_reset(uint8_t keep) {
    for(uint8_t action=0; action<255; action++) {
        if (action == keep) continue;  // Optionally do not reset specific actions.
        state_matrix[action] = 0;
    }
    synced_keyboard = false;
    synced_mouse = false;
    synced_gamepad = false;
}

void hid_procedure_press(uint8_t procedure){
    if (procedure == PROC_HOME) profile_set_home(true);                  // Hold home.
    if (procedure == PROC_HOME_GAMEPAD) profile_set_home_gamepad(true);  // Double-click-hold home.
    if (procedure == PROC_PROFILE_1) profile_set_active(1);
    if (procedure == PROC_PROFILE_2) profile_set_active(2);
    if (procedure == PROC_PROFILE_3) profile_set_active(3);
    if (procedure == PROC_PROFILE_4) profile_set_active(4);
    if (procedure == PROC_PROFILE_5) profile_set_active(5);
    if (procedure == PROC_PROFILE_6) profile_set_active(6);
    if (procedure == PROC_PROFILE_7) profile_set_active(7);
    if (procedure == PROC_PROFILE_8) profile_set_active(8);
    if (procedure == PROC_PROFILE_9) profile_set_active(9);
    if (procedure == PROC_PROFILE_10) profile_set_active(10);
    if (procedure == PROC_PROFILE_11) profile_set_active(11);
    if (procedure == PROC_PROFILE_12) profile_set_active(12);
    if (procedure == PROC_TUNE_UP) config_tune(1);
    if (procedure == PROC_TUNE_DOWN) config_tune(0);
    if (procedure == PROC_TUNE_OS) config_tune_set_mode(procedure);
    if (procedure == PROC_TUNE_MOUSE_SENS) config_tune_set_mode(procedure);
    if (procedure == PROC_TUNE_TOUCH_SENS) config_tune_set_mode(procedure);
    if (procedure == PROC_TUNE_DEADZONE) config_tune_set_mode(procedure);
    if (procedure == PROC_CALIBRATE) config_calibrate();
    if (procedure == PROC_CALIBRATE_QUICK) config_calibrate_quick();
    if (procedure == PROC_RESTART) power_restart();
    if (procedure == PROC_BOOTSEL) power_bootsel();  // TODO: BOORSEL_OR_PAIR
    if (procedure == PROC_THANKS) hid_thanks();
    if (procedure == PROC_IGNORE_LED_WARNINGS) config_ignore_problems();
    if (procedure == PROC_SLEEP) power_dormant();
    if (procedure == PROC_GYRO_RECORD) webusb_gyro_record_toggle();
    if (procedure == PROC_GYRO_INVERT_X) gyro_invert_x_set(true);  // Hold to invert.
    if (procedure == MOUSE_SCROLL_FLICK_DOWN) {
        // Static: profile_scroll_flick schedules delayed alarms that read this
        // array later, so it must outlive this call, not live on the stack.
        static Actions actions = {MOUSE_SCROLL_DOWN, 0, 0, 0};
        profile_scroll_flick(actions);
    }
    // Profile layers. Hold engages while pressed (released below), toggle
    // latches on the press edge.
    if (procedure == PROC_LAYER_HOLD_1) profile_set_layer(1, true);
    if (procedure == PROC_LAYER_HOLD_2) profile_set_layer(2, true);
    if (procedure == PROC_LAYER_TOGGLE_1) profile_toggle_layer(1);
    if (procedure == PROC_LAYER_TOGGLE_2) profile_toggle_layer(2);
    // Scrollwheel alternative modes. (Used for example in Racing profile).
    if (procedure == PROC_ROTARY_MODE_0) rotary_set_mode(0);
    if (procedure == PROC_ROTARY_MODE_1) rotary_set_mode(1);
    if (procedure == PROC_ROTARY_MODE_2) rotary_set_mode(2);
    if (procedure == PROC_ROTARY_MODE_3) rotary_set_mode(3);
    if (procedure == PROC_ROTARY_MODE_4) rotary_set_mode(4);
    if (procedure == PROC_ROTARY_MODE_5) rotary_set_mode(5);
    // Macros.
    if (procedure == PROC_MACRO_1) hid_macro(1);
    if (procedure == PROC_MACRO_2) hid_macro(2);
    if (procedure == PROC_MACRO_3) hid_macro(3);
    if (procedure == PROC_MACRO_4) hid_macro(4);
    if (procedure == PROC_MACRO_5) hid_macro(5);
    if (procedure == PROC_MACRO_6) hid_macro(6);
    if (procedure == PROC_MACRO_7) hid_macro(7);
    if (procedure == PROC_MACRO_8) hid_macro(8);
}

void hid_procedure_release(uint8_t procedure) {
    if (procedure == PROC_HOME) profile_set_home(false);
    if (procedure == PROC_HOME_GAMEPAD) profile_set_home_gamepad(false);
    if (procedure == PROC_GYRO_INVERT_X) gyro_invert_x_set(false);
    if (procedure == PROC_LAYER_HOLD_1) profile_set_layer(1, false);
    if (procedure == PROC_LAYER_HOLD_2) profile_set_layer(2, false);
}

// 0-based stick mix preset selected by an action, or -1 if it is not one.
static int8_t hid_stick_mix_preset_index(uint8_t key) {
    if (is_between(key, STICK_MIX_PRESET_1, STICK_MIX_PRESET_11)) {
        return key - STICK_MIX_PRESET_1;
    }
    if (is_between(key, STICK_MIX_PRESET_12, STICK_MIX_PRESET_16)) {
        return key - STICK_MIX_PRESET_12 + 11;
    }
    return -1;
}

// Queued MOUSE_TURN_LEFT/RIGHT turn not yet emitted, in degrees (positive =
// right), and the fraction of it emitted per tick.
static float turn_pending = 0;
static float turn_factor = 1;

void hid_turn(float degrees, uint16_t time_ms) {
    turn_pending += degrees;
    // Not time_ms / CFG_TICK_INTERVAL_IN_MS: that interval rounds to 0 above
    // 1000 Hz.
    float ticks = (float)time_ms * CFG_TICK_FREQUENCY / 1000;
    if (ticks <= 1) {
        turn_factor = 1;
    } else {
        // Same decay as the thumbstick flick stick (see calc_flick_time in
        // thumbstick/rotation.c): a 180 degree turn decays to under one
        // degree in time_ms, fast at first and coasting to a stop.
        turn_factor = 1 - powf(1.0f / 180.0f, 1.0f / ticks);
    }
}

void hid_turn_report(float counts_per_degree) {
    if (turn_pending == 0) return;
    if (counts_per_degree <= 0) {
        turn_pending = 0;
        return;
    }
    float delta = turn_pending * turn_factor;
    // Flush the tail once less than one count is left, so the total turn
    // is exact instead of decaying forever.
    if (fabsf((turn_pending - delta) * counts_per_degree) < 1) delta = turn_pending;
    // Keep each report within the int16 mouse delta, leaving the rest for
    // the next ticks.
    float max_delta = 30000 / counts_per_degree;
    delta = constrain(delta, -max_delta, max_delta);
    turn_pending -= delta;
    hid_mouse_move(delta * counts_per_degree, 0);
}

static void hid_turn_press(uint8_t key) {
    // Angle and smoothing come from the button the action is bound on.
    // Actions fired from anywhere else (rotary, macros, delayed alarms such
    // as a SEQUENCE second click) turn by the default angle, instantly.
    uint8_t angle = button_reporting ? button_reporting->turn_angle : 0;
    uint16_t time = button_reporting ? button_reporting->turn_time : 0;
    if (angle == 0) angle = CFG_TURN_DEFAULT_ANGLE;
    hid_turn(key == MOUSE_TURN_LEFT ? -angle : angle, time);
}

void hid_press(uint8_t key) {
    if (key == KEY_NONE) return;
    else if (key == MOUSE_TURN_LEFT || key == MOUSE_TURN_RIGHT) hid_turn_press(key);
    else if (key == MOUSE_SCROLL_FLICK_UP) {
        // Static: profile_scroll_flick schedules delayed alarms that read this
        // array later, so it must outlive this call, not live on the stack.
        static Actions actions = {MOUSE_SCROLL_UP, 0, 0, 0};
        profile_scroll_flick(actions);
    }
    else if (key >= PROC_INDEX) hid_procedure_press(key);
    else if (hid_stick_mix_preset_index(key) >= 0) {
        gyro_stick_mix_preset_select(hid_stick_mix_preset_index(key));
    }
    else if (key == IMU_FUSION_CYCLE) {
        config_set_imu_fusion((config_get_imu_fusion() + 1) % IMU_FUSION_COUNT, true);
    }
    else {
        state_matrix[key] += 1;
        if (key >= GAMEPAD_INDEX) synced_gamepad = false;
        else if (key >= MOUSE_INDEX) synced_mouse = false;
        else synced_keyboard = false;
    }
}

void hid_release(uint8_t key) {
    if (key == KEY_NONE) return;
    else if (key == MOUSE_SCROLL_UP) return;
    else if (key == MOUSE_SCROLL_DOWN) return;
    else if (key == MOUSE_SCROLL_FLICK_UP) return;
    else if (key == MOUSE_TURN_LEFT || key == MOUSE_TURN_RIGHT) return;
    else if (key >= PROC_INDEX) hid_procedure_release(key);
    else if (hid_stick_mix_preset_index(key) >= 0) return;
    else if (key == IMU_FUSION_CYCLE) return;
    else {
        if (state_matrix[key] > 0) {  // Do not allow to wrap / go negative.
            state_matrix[key] -= 1;
            if (key >= GAMEPAD_INDEX) synced_gamepad = false;
            else if (key >= MOUSE_INDEX) synced_mouse = false;
            else synced_keyboard = false;
        }
    }
}

void hid_press_multiple(uint8_t *keys) {
    for(uint8_t i=0; i<ACTIONS_LEN; i++) {
        if (keys[i] == 0) break;
        hid_press(keys[i]);
    }
    if (keys[0] == PROC_HOME) return; // Home does not count as input.
    profile_set_reported_inputs(true);

}

void hid_release_multiple(uint8_t *keys) {
    for(uint8_t i=0; i<ACTIONS_LEN; i++) {
        if (keys[i] == 0) return;
        hid_release(keys[i]);
    }
}

void hid_press_later(uint8_t key, uint16_t delay) {
    alarm_pool_add_alarm_in_ms(
        alarm_pool,
        delay,
        (alarm_callback_t)hid_press_later_callback,
        (void*)(uint32_t)key,
        true
    );
    alarms++;
}

void hid_release_later(uint8_t key, uint16_t delay) {
    alarm_pool_add_alarm_in_ms(
        alarm_pool,
        delay,
        (alarm_callback_t)hid_release_later_callback,
        (void*)(uint32_t)key,
        true
    );
    alarms++;
}

void hid_press_multiple_later(uint8_t *keys, uint16_t delay) {
    alarm_pool_add_alarm_in_ms(
        alarm_pool,
        delay,
        (alarm_callback_t)hid_press_multiple_later_callback,
        keys,
        true
    );
    alarms++;
}

void hid_release_multiple_later(uint8_t *keys, uint16_t delay) {
    alarm_pool_add_alarm_in_ms(
        alarm_pool,
        delay,
        (alarm_callback_t)hid_release_multiple_later_callback,
        keys,
        true
    );
    alarms++;
}

void hid_press_later_callback(alarm_id_t alarm, uint8_t key) {
    alarm_pool_cancel_alarm(alarm_pool, alarm);
    hid_press(key);
    alarms--;
}

void hid_release_later_callback(alarm_id_t alarm, uint8_t key) {
    alarm_pool_cancel_alarm(alarm_pool, alarm);
    hid_release(key);
    alarms--;
}

void hid_press_multiple_later_callback(alarm_id_t alarm, uint8_t *keys) {
    alarm_pool_cancel_alarm(alarm_pool, alarm);
    hid_press_multiple(keys);
    alarms--;
}

void hid_release_multiple_later_callback(alarm_id_t alarm, uint8_t *keys) {
    alarm_pool_cancel_alarm(alarm_pool, alarm);
    hid_release_multiple(keys);
    alarms--;
}

void hid_macro(uint8_t index) {
    uint8_t section = SECTION_MACRO_1 + ((index - 1) / 2);
    uint8_t subindex = (index - 1) % 2;
    CtrlProfile *profile = config_profile_read(profile_get_active_index(false));
    uint8_t *macro = profile->sections[section].macro.macro[subindex];
    if (alarms > 0) return;  // Disallows parallel macros. TODO fix.
    uint16_t time = 10;
    for(uint8_t i=0; i<28; i++) {
        if (macro[i] == 0) break;
        hid_press_later(macro[i], time);
        time += 10;
        hid_release_later(macro[i], time);
        time += 10;
    }
}

bool hid_is_axis(uint8_t action) {
    return (
        hid_is_gamepad_axis(action) ||
        hid_is_mouse_axis(action) ||
        hid_is_scroll_axis(action)
    );
}

bool hid_is_mouse_axis(uint8_t action) {
    return is_between(action, MOUSE_X, MOUSE_Y_NEG);
}

bool hid_is_scroll_axis(uint8_t action) {
    return is_between(action, MOUSE_SCROLL_UP, MOUSE_SCROLL_DOWN);
}

bool hid_is_gamepad_axis(uint8_t action) {
    return is_between(action, GAMEPAD_AXIS_INDEX, PROC_INDEX-1);
}

void hid_mouse_move(double x, double y) {
    mouse_x += x;
    mouse_y += y;
    synced_mouse = false;
    profile_set_reported_inputs(true);
}

void hid_mouse_scroll(double x, double y) {
    mouse_scroll_x += x;
    mouse_scroll_y += y;
    synced_mouse = false;
    profile_set_reported_inputs(true);
}

void hid_gamepad_axis(GamepadAxis axis, double value) {
    gamepad_axis[axis] += value;  // Multiple inputs can be combined.
    if (value != 0) profile_set_reported_inputs(true);
}

MouseReport hid_get_mouse_report() {
    // Create button bitmask.
    int8_t buttons = 0;
    for(int i=0; i<5; i++) {
        buttons += state_matrix[MOUSE_INDEX + i] << i;
    }
    mouse_scroll_y += state_matrix[MOUSE_SCROLL_UP] - state_matrix[MOUSE_SCROLL_DOWN];
    // Manage remainders.
    double mod_x = 0;
    double mod_y = 0;
    double mod_scroll_y = 0;
    mouse_x = modf(mouse_x, &mod_x);
    mouse_y = modf(mouse_y, &mod_y);
    mouse_scroll_y = modf(mouse_scroll_y, &mod_scroll_y);
    // Reset.
    state_matrix[MOUSE_SCROLL_UP] = 0;
    state_matrix[MOUSE_SCROLL_DOWN] = 0;
    // Create report.
    MouseReport report = {buttons, (int16_t)mod_x, (int16_t)mod_y, (int8_t)mod_scroll_y, 0};
    return report;
}

KeyboardReport hid_get_keyboard_report() {
    // Keys.
    uint8_t keys[6] = {0};
    uint8_t keys_available = 6;
    for(int i=0; i<=115; i++) {
        if (state_matrix[i] >= 1) {
            keys[keys_available - 1] = (uint8_t)i;
            keys_available--;
            if (keys_available == 0) {
                break;
            }
        }
    }
    // Modifiers.
    uint8_t modifiers = 0;
    for(int i=0; i<8; i++) {
        // Any value bigger than 1 consolidates to 1 (with !!).
        modifiers += !!state_matrix[MODIFIER_INDEX + i] << i;
    }
    // Create report.
    KeyboardReport report = {modifiers};
    memcpy(report.keycode, keys, 6);
    return report;
}

double hid_axis(
    double value,
    uint8_t matrix_index_pos,
    uint8_t matrix_index_neg
) {
    if (matrix_index_neg) {
        if (state_matrix[matrix_index_neg]) return -1;
        else if (state_matrix[matrix_index_pos]) return 1;
        else return constrain(value, -1, 1);
    } else {
        if (state_matrix[matrix_index_pos]) return 1;
        else return constrain(fabs(value), 0, 1);
    }
}

GamepadReport hid_get_gamepad_report() {
    // Sorted so the most common assigned buttons are lower and easier to
    // identify in-game.
    int32_t buttons = (
        // Any value bigger than 1 consolidates to 1 (with !!).
        ((!!state_matrix[GAMEPAD_A])      <<  0) +
        ((!!state_matrix[GAMEPAD_B])      <<  1) +
        ((!!state_matrix[GAMEPAD_X])      <<  2) +
        ((!!state_matrix[GAMEPAD_Y])      <<  3) +
        ((!!state_matrix[GAMEPAD_L1])     <<  4) +
        ((!!state_matrix[GAMEPAD_R1])     <<  5) +
        ((!!state_matrix[GAMEPAD_L3])     <<  6) +
        ((!!state_matrix[GAMEPAD_R3])     <<  7) +
        ((!!state_matrix[GAMEPAD_LEFT])   <<  8) +
        ((!!state_matrix[GAMEPAD_RIGHT])  <<  9) +
        ((!!state_matrix[GAMEPAD_UP])     << 10) +
        ((!!state_matrix[GAMEPAD_DOWN])   << 11) +
        ((!!state_matrix[GAMEPAD_SELECT]) << 12) +
        ((!!state_matrix[GAMEPAD_START])  << 13) +
        ((!!state_matrix[GAMEPAD_HOME])   << 14)
    );
    // Adjust range from [-1,1] to [-32767,32767].
    int16_t lx_report = hid_axis(gamepad_axis[LX], GAMEPAD_AXIS_LX, GAMEPAD_AXIS_LX_NEG) * BIT_15;
    int16_t ly_report = hid_axis(gamepad_axis[LY], GAMEPAD_AXIS_LY, GAMEPAD_AXIS_LY_NEG) * BIT_15;
    int16_t rx_report = hid_axis(gamepad_axis[RX], GAMEPAD_AXIS_RX, GAMEPAD_AXIS_RX_NEG) * BIT_15;
    int16_t ry_report = hid_axis(gamepad_axis[RY], GAMEPAD_AXIS_RY, GAMEPAD_AXIS_RY_NEG) * BIT_15;
    // HID triggers must be also defined as unsigned in the USB descriptor, and has to be manually
    // value-shifted from signed to unsigned here, otherwise Windows is having erratic behavior and
    // inconsistencies between games (not sure if a bug in Windows' DirectInput or TinyUSB).
    int16_t lz_report = ((hid_axis(gamepad_axis[LZ], GAMEPAD_AXIS_LZ, 0) * 2) - 1) * BIT_15;
    int16_t rz_report = ((hid_axis(gamepad_axis[RZ], GAMEPAD_AXIS_RZ, 0) * 2) - 1) * BIT_15;
    GamepadReport report = {
        lx_report,
        ly_report,
        rx_report,
        ry_report,
        lz_report,
        rz_report,
        buttons,
    };
    return report;
}

XInputReport hid_get_xinput_report() {
    int8_t buttons_0 = 0;
    int8_t buttons_1 = 0;
    // Button bitmask.
    // Any value bigger than 1 consolidates to 1 (with !!).
    for(int i=0; i<8; i++) {
        buttons_0 += (!!state_matrix[GAMEPAD_INDEX + i]) << i;
    }
    for(int i=0; i<8; i++) {
        buttons_1 += (!!state_matrix[GAMEPAD_INDEX + i + 8]) << i;
    }
    // Adjust range from [-1,1] to [-32767,32767].
    int16_t lx_report = hid_axis(gamepad_axis[LX], GAMEPAD_AXIS_LX, GAMEPAD_AXIS_LX_NEG) * BIT_15;
    int16_t ly_report = hid_axis(gamepad_axis[LY], GAMEPAD_AXIS_LY, GAMEPAD_AXIS_LY_NEG) * BIT_15;
    int16_t rx_report = hid_axis(gamepad_axis[RX], GAMEPAD_AXIS_RX, GAMEPAD_AXIS_RX_NEG) * BIT_15;
    int16_t ry_report = hid_axis(gamepad_axis[RY], GAMEPAD_AXIS_RY, GAMEPAD_AXIS_RY_NEG) * BIT_15;
    // Adjust range from [0,1] to [0,255].
    uint16_t lz_report = hid_axis(gamepad_axis[LZ], GAMEPAD_AXIS_LZ, 0) * BIT_8;
    uint16_t rz_report = hid_axis(gamepad_axis[RZ], GAMEPAD_AXIS_RZ, 0) * BIT_8;
    XInputReport report = {
        .report_id   = 0,
        .report_size = XINPUT_REPORT_SIZE,
        .buttons_0   = buttons_0,
        .buttons_1   = buttons_1,
        .lz          = lz_report,
        .rz          = rz_report,
        .lx          = lx_report,
        .ly          = -ly_report,
        .rx          = rx_report,
        .ry          = -ry_report,
        .reserved    = {0, 0, 0, 0, 0, 0}
    };
    return report;
}

void hid_reset_gamepad_axis() {
    // Gamepad axis values being reset so potentially unsent values are not
    // aggregated with the next cycle.
    for(uint8_t i=0; i<6; i++) gamepad_axis[i] = 0;
}

void hid_set_gamepad_synced() {
    for(uint8_t i=0; i<6; i++) gamepad_axis_last[i] = gamepad_axis[i];
    synced_gamepad = true;
    priority_gamepad = 0;
}

void hid_evaluate_gamepad_synced() {
    // Only evaluate if wasn't already marked as unsynced (by buttons).
    if (!synced_gamepad) return;
    // Evaluate axis.
    for(uint8_t i=0; i<6; i++) {
        if (gamepad_axis[i] != gamepad_axis_last[i]) {
            synced_gamepad = false;
        }
    }
}

void hid_report_keyboard(bool wired) {
    KeyboardReport report = hid_get_keyboard_report();
    if (wired) tud_hid_report(REPORT_KEYBOARD, &report, sizeof(report));
    else wireless_send_hid(REPORT_KEYBOARD, &report, sizeof(report));
    synced_keyboard = true;
    last_report_keyboard = report;
}

// Mouse on its own HID interface and endpoint (config usb_mouse_endpoint),
// read once: the USB descriptors are fixed until the next restart.
bool hid_mouse_split() {
    #ifdef DEVICE_IS_ALPAKKA
        static int8_t split = -1;
        if (split < 0) split = (config_get_usb_mouse_endpoint() == 1);
        return split;
    #else
        return false;
    #endif
}

void hid_report_mouse(bool wired) {
    MouseReport report = hid_get_mouse_report();
    uint8_t instance = hid_mouse_split() ? HID_INSTANCE_MOUSE : HID_INSTANCE_SHARED;
    if (wired) tud_hid_n_report(instance, REPORT_MOUSE, &report, sizeof(report));
    else wireless_send_hid(REPORT_MOUSE, &report, sizeof(report));
    bool under_one = (
        fabs(mouse_x) < 1 &&
        fabs(mouse_y) < 1 &&
        fabs(mouse_scroll_y) < 1
    );
    if (under_one) synced_mouse = true;
    priority_mouse = 0;
    last_report_mouse = report;
}

void hid_report_gamepad(bool wired) {
    GamepadReport report = hid_get_gamepad_report();
    if (wired) tud_hid_report(REPORT_GAMEPAD, &report, sizeof(report));
    else wireless_send_hid(REPORT_GAMEPAD, &report, sizeof(report));
    hid_set_gamepad_synced();
    last_report_gamepad = report;
}

void hid_report_xinput(bool wired) {
    XInputReport report = hid_get_xinput_report();
    if (wired) xinput_send_report(&report);
    else wireless_send_hid(REPORT_XINPUT, &report, sizeof(report));
    hid_set_gamepad_synced();
    last_report_xinput = report;
}

void hid_replay_keyboard() {
    wireless_send_hid(REPORT_KEYBOARD, &last_report_keyboard, sizeof(last_report_keyboard));
    replayed_ntimes[REPORT_KEYBOARD] += 1;
    cycles_without_reporting[REPORT_KEYBOARD] = 0;
}

void hid_replay_mouse() {
    // Strip incremental data (replay only buttons).
    last_report_mouse.x = 0;
    last_report_mouse.y = 0;
    last_report_mouse.scroll = 0;
    last_report_mouse.pan = 0;
    // Replay.
    wireless_send_hid(REPORT_MOUSE, &last_report_mouse, sizeof(last_report_mouse));
    replayed_ntimes[REPORT_MOUSE] += 1;
    cycles_without_reporting[REPORT_MOUSE] = 0;
}

void hid_replay_gamepad() {
    wireless_send_hid(REPORT_GAMEPAD, &last_report_gamepad, sizeof(last_report_gamepad));
    replayed_ntimes[REPORT_GAMEPAD] += 1;
    cycles_without_reporting[REPORT_GAMEPAD] = 0;
}

void hid_replay_xinput() {
    wireless_send_hid(REPORT_XINPUT, &last_report_xinput, sizeof(last_report_xinput));
    replayed_ntimes[REPORT_GAMEPAD] += 1;
    cycles_without_reporting[REPORT_GAMEPAD] = 0;
}

void hid_update_replay_state(ReportType type) {
    if (type == REPORT_XINPUT) type = REPORT_GAMEPAD; // Gamepad and Xinput counter is shared.
    nowrap_u8_increment(cycles_without_reporting[REPORT_KEYBOARD]);
    nowrap_u8_increment(cycles_without_reporting[REPORT_MOUSE]);
    nowrap_u8_increment(cycles_without_reporting[REPORT_GAMEPAD]);
    if (type == 0) return;
    cycles_without_reporting[type] = 0;
    replayed_ntimes[type] = 0;
    report_was_sent[type] = true;
}

bool hid_should_replay(ReportType type) {
    if (
        report_was_sent[type] == true &&
        cycles_without_reporting[type] > HID_REPLAY_THRESHOLD &&
        replayed_ntimes[type] < HID_REPLAY_N_TIMES
    ) {
        return true;
    }
    return false;
}

// With include_mouse false (mouse on its own endpoint), the mouse is left out
// of the shared endpoint's priority.
ReportType hid_get_priority(bool include_mouse) {
    // Not all events are sent everytime, they are delivered based on their
    // priority ratio and how long they have been queueing.
    // For example thumbstick movement may be queued for some cycles if there
    // is a lot of mouse data being sent.
    //
    // Calculate priority ratios.
    hid_evaluate_gamepad_synced(); // Special case because accumulative absolute axis.
    if (include_mouse && !synced_mouse) priority_mouse += 1 * HID_REPORT_PRIORITY_RATIO;
    if (!synced_gamepad) priority_gamepad += 1;
    // Replay.
    if (synced_keyboard && hid_should_replay(REPORT_KEYBOARD)) return REPORT_REPLAY_KEYBOARD;
    if (include_mouse && synced_mouse && hid_should_replay(REPORT_MOUSE)) return REPORT_REPLAY_MOUSE;
    if (synced_gamepad && hid_should_replay(REPORT_GAMEPAD)) {
        if (config_get_protocol() == PROTOCOL_GENERIC) return REPORT_REPLAY_GAMEPAD;
        else return REPORT_REPLAY_XINPUT;
    }
    // Evaluate keyboard / mouse / gamepad.
    if (!synced_keyboard) return REPORT_KEYBOARD;
    if (include_mouse && !synced_mouse && (priority_mouse > priority_gamepad)) return REPORT_MOUSE;
    if (!synced_gamepad) {
        if (config_get_protocol() == PROTOCOL_GENERIC) return REPORT_GAMEPAD;
        else return REPORT_XINPUT;
    }
    return 0;
}

bool hid_report_wired() {
    if (!hid_allow_communication) return true;
    uint8_t protocol = config_get_protocol();
    bool split = hid_mouse_split();
    ReportType device_to_report = hid_get_priority(!split);
    tud_task();
    if (tud_ready()) {
        // Own mouse endpoint: the frame lock stats follow the mouse.
        if (split && !synced_mouse) {
            if (tud_hid_n_ready(HID_INSTANCE_MOUSE)) {
                hid_report_mouse(true);
                wired_arm_us = time_us_32();
                wired_busy = false;
            } else {
                wired_busy = true;
            }
        }
        if (tud_hid_n_ready(HID_INSTANCE_SHARED)) {
            // Arm the report first, so WebUSB traffic (eg log lines) does not
            // delay it.
            if (device_to_report == REPORT_KEYBOARD) hid_report_keyboard(true);
            if (device_to_report == REPORT_MOUSE) hid_report_mouse(true);
            if (device_to_report == REPORT_GAMEPAD) hid_report_gamepad(true);
            if (!split) {
                if (device_to_report) wired_arm_us = time_us_32();
                wired_busy = false;
            }
            webusb_read();
            webusb_flush();
        } else if (!split) {
            wired_busy = device_to_report != 0;
        }
        // Report XInput every loop instead of throttling it by priority like the HID keyboard/mouse/gamepad
        // It uses a separate endpoint so it will be fine
        if (protocol == PROTOCOL_XINPUT_WIN || protocol == PROTOCOL_XINPUT_UNIX) {
            if (tud_suspended()) tud_remote_wakeup();
            hid_report_xinput(true);
        }
        hid_reset_gamepad_axis();
        return true;
    } else {
        return false;
    }
}

uint32_t hid_get_wired_arm_us() {
    return wired_arm_us;
}

bool hid_get_wired_busy() {
    return wired_busy;
}

bool hid_report_wireless() {
    if (!hid_allow_communication) return true;
    ReportType device_to_report = hid_get_priority(true);
    if (device_to_report == REPORT_KEYBOARD) hid_report_keyboard(false);
    if (device_to_report == REPORT_MOUSE) hid_report_mouse(false);
    if (device_to_report == REPORT_GAMEPAD) hid_report_gamepad(false);
    if (device_to_report == REPORT_XINPUT) hid_report_xinput(false);
    // Replay.
    if (device_to_report == REPORT_REPLAY_KEYBOARD) hid_replay_keyboard();
    if (device_to_report == REPORT_REPLAY_MOUSE) hid_replay_mouse();
    if (device_to_report == REPORT_REPLAY_GAMEPAD) hid_replay_gamepad();
    if (device_to_report == REPORT_REPLAY_XINPUT) hid_replay_xinput();
    // Update replay state.
    if (device_to_report <= REPORT_XINPUT) {  // Skip update when a report is being replayed.
        hid_update_replay_state(device_to_report);
    }
    // Post-process.
    hid_reset_gamepad_axis();
    // webusb_read();
    webusb_flush();
    return true;
}

void hid_report_dongle(uint8_t report_id, uint8_t* payload) {
    tud_task();
    if (tud_ready()) {
        if (report_id == REPORT_KEYBOARD) {
            if (tud_hid_ready()) {
                tud_hid_report(REPORT_KEYBOARD, payload, sizeof(KeyboardReport));
            }
        }
        if (report_id == REPORT_MOUSE) {
            if (tud_hid_ready()) {
                tud_hid_report(REPORT_MOUSE, payload, sizeof(MouseReport));
            }
        }
        if (report_id == REPORT_GAMEPAD) {
            if (tud_hid_ready()) {
                tud_hid_report(REPORT_GAMEPAD, payload, sizeof(GamepadReport));
            }
        }
        if (report_id == REPORT_XINPUT) {
            xinput_send_report((XInputReport*)payload);
        }
    }
}

// A not-so-secret easter egg.
void hid_thanks_(alarm_id_t alarm) {
    cancel_alarm(alarm);
    static uint8_t x = 0;
    static bool p = 0;
    static uint8_t r;
    if (x == 0 && p == false) {
        r = random8() % thanks_len;
    }
    if (thanks_list[r][x] == 0) {
        x = 0;
        p = 0;
        return;
    }
    if (!p) {
        hid_press(thanks_list[r][x]);
        p = true;
    } else if (p) {
        hid_release(thanks_list[r][x]);
        p = false;
        x += 1;
    }
    add_alarm_in_ms(5, (alarm_callback_t)hid_thanks_, NULL, true);
}

void hid_thanks() {
    add_alarm_in_ms(5, (alarm_callback_t)hid_thanks_, NULL, true);
}

void hid_init() {
    info("INIT: HID\n");
    alarm_pool = alarm_pool_create(2, 255);
}
