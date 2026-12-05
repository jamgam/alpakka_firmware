// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include <stdint.h>
#include <math.h>
#include <stdbool.h>
#include "ctrl.h"
#include "logging.h"

#define MAJOR 1000 * 1000
#define MINOR 1000
#define PATCH 1

#define NVM_CONTROL_BYTE 0b01010101
#define NVM_CONFIG_ADDR 0x001D0000
#define NVM_CONFIG_SIZE 768

#define NVM_PROFILE_SIZE 4096
#define NVM_PROFILE_SLOTS 14

// Profile layers: each profile has CFG_PROFILE_LAYERS full copies of its
// sections, and a bindable action swaps between them on the fly (see
// docs/ctrl_protocol.md). Layer 0 is the base layer and keeps the original NVM
// slots, so raising this never disturbs profiles already stored. Each extra
// layer costs 14 more flash sectors and ~52 KB of the RAM profile cache, which
// is why the default is the minimum that makes the feature useful. The RP2040
// (264 KB SRAM) overflows its RAM by ~13 KB with 2 layers, so it defaults to
// 1 (no layer switching); the RP2350 fits 3 (BOARD=pico2).
#ifndef CFG_PROFILE_LAYERS
    #if PICO_RP2040
        #define CFG_PROFILE_LAYERS 1
    #else
        #define CFG_PROFILE_LAYERS 2
    #endif
#endif
#define NVM_PROFILE_TOTAL_SLOTS (NVM_PROFILE_SLOTS * CFG_PROFILE_LAYERS)

#define NVM_CONFIG_VERSION        ((MAJOR * 1) + (MINOR * 1) + (PATCH * 1))
#define NVM_HOME_PROFILE_VERSION  ((MAJOR * 1) + (MINOR * 1) + (PATCH * 0))
#define NVM_PROFILE_VERSION       ((MAJOR * 1) + (MINOR * 0) + (PATCH * 0))

#define CFG_LED_BRIGHTNESS 0.2

#ifndef CFG_TICK_FREQUENCY
    #ifdef DEVICE_DONGLE
        #define CFG_TICK_FREQUENCY 1000  // Hz.
    #else
        #define CFG_TICK_FREQUENCY 250  // Hz.
    #endif
#endif

#ifndef CFG_IMU_TICK_SAMPLES
    #define CFG_IMU_TICK_SAMPLES 128  // Multi-sampling per pooling cycle.
#endif

#define CFG_TICK_INTERVAL_IN_MS  (1000 / CFG_TICK_FREQUENCY)
#define CFG_TICK_INTERVAL_IN_US  (1000000 / CFG_TICK_FREQUENCY)

#define NVM_SYNC_FREQUENCY  (CFG_TICK_FREQUENCY / 2)

#define CFG_CALIBRATION_SAMPLES_THUMBSTICK 100000  // Samples.
#define CFG_CALIBRATION_SAMPLES_GYRO 500000  // Samples.
#define CFG_CALIBRATION_SAMPLES_ACCEL 100000  // Samples.
#define CFG_CALIBRATION_LONG_FACTOR 4
#define CFG_CALIBRATION_PROGRESS_BAR 40
#define CFG_CALIBRATION_QUICK_ALERT_MS 800  // Refusal blink after a quick calibration.

// Per-tick gyro constants (mouse counts per tick, world rotation and gravity
// correction per tick) were tuned at 1000 Hz. Above it they are scaled by this
// so the result per second stays the same; at 1000 Hz and below it is 1, which
// keeps those builds exactly as they were.
#define CFG_TICK_SCALE_1K  (CFG_TICK_FREQUENCY > 1000 ? 1000.0 / CFG_TICK_FREQUENCY : 1.0)

#define CFG_GYRO_SENSITIVITY  (pow(2, -9) * 1.45 * CFG_TICK_SCALE_1K)
#define CFG_GYRO_SENSITIVITY_X  (CFG_GYRO_SENSITIVITY * 1)
#define CFG_GYRO_SENSITIVITY_Y  (CFG_GYRO_SENSITIVITY * 1)
#define CFG_GYRO_SENSITIVITY_Z  (CFG_GYRO_SENSITIVITY * 1)

// Angular speed (in dps) that deflects a gamepad axis to full scale when a
// gyro axis is mapped to one in an incremental mode, at 100% axis sens.
#define CFG_GYRO_STICK_FULL_SCALE_DPS 180.0
// Largest pending in-game turn (degrees) that gyro-to-stick angle catch-up
// banks, so a wild flick cannot keep the stick pinned for seconds.
#define CFG_GYRO_STICK_CATCHUP_MAX_DEG 360.0
// How long vertical dampening takes to ease off once the horizontal rotation
// slows, so the wobble as a flick stops is damped too.
#define CFG_GYRO_VDAMP_RELEASE_MS 100.0

#define CFG_MOUSE_WHEEL_DEBOUNCE 1000
#define CFG_ACCEL_CORRECTION_SMOOTH ((int)(50 / CFG_TICK_SCALE_1K))  // Number of averaged samples for the correction vector (50 ms).
#define CFG_ACCEL_CORRECTION_RATE (0.0007 * CFG_TICK_SCALE_1K)  // How fast the correction is applied (per tick).

#define CFG_PRESS_DEBOUNCE 50  // Milliseconds.
#define CFG_HOLD_TIME 200  // Milliseconds.
#define CFG_HOLD_LONG_TIME 2000  // Milliseconds.
#define CFG_DOUBLE_PRESS_TIME 300  // Milliseconds.
#define CFG_HOME_SLEEP_TIME 5000  // Milliseconds.
#define CFG_TURN_DEFAULT_ANGLE 90  // Degrees, MOUSE_TURN_LEFT/RIGHT without a button angle.

#define CFG_DHAT_DEBOUNCE_TIME 100  // Milliseconds.

typedef enum _Protocol {
    PROTOCOL_UNDEFINED = -1,
    PROTOCOL_XINPUT_WIN = 0,
    PROTOCOL_XINPUT_UNIX,
    PROTOCOL_GENERIC,
} Protocol;

typedef enum _Problem {
    PROBLEM_CALIBRATION = 1,
    PROBLEM_GYRO = 2,
    PROBLEM_LOW_BATTERY = 4,
} Problem;

typedef struct __packed _Config {
    uint8_t header;
    uint32_t config_version;
    uint8_t profile;
    int8_t protocol;
    int8_t sens_mouse;
    int8_t sens_touch;
    int8_t deadzone;
    int8_t vibration;
    double sens_mouse_values[3];
    int8_t sens_touch_values[5];
    float deadzone_values[3];
    float offset_ts_lx;
    float offset_ts_ly;
    float offset_ts_rx;
    float offset_ts_ry;
    double offset_gyro_0_x;
    double offset_gyro_0_y;
    double offset_gyro_0_z;
    double offset_gyro_1_x;
    double offset_gyro_1_y;
    double offset_gyro_1_z;
    double offset_accel_0_x;
    double offset_accel_0_y;
    double offset_accel_0_z;
    double offset_accel_1_x;
    double offset_accel_1_y;
    double offset_accel_1_z;
    // Per-chip alignment: row-major 3x3 matrices mapping raw gyro chip axes
    // to body axes. Defaults encode the nominal mounting; calibration can
    // overwrite them with measured values (absorbing mount misalignment,
    // internal cross-axis coupling, and scale error).
    float align_gyro_0[9];
    float align_gyro_1[9];
    int8_t offset_gyro_user_x;
    int8_t offset_gyro_user_y;
    int8_t offset_gyro_user_z;
    uint8_t log_level;
    uint8_t log_mask;
    bool long_calibration;
    bool swap_gyros;
    bool touch_invert_polarity;
    uint8_t thumbstick_smooth_samples;
    // Gyro acceleration curve. Zero mode (as read from configs saved before
    // the field existed, when these bytes were padding) means disabled.
    uint8_t gyro_accel_mode;  // 0=off, 1=linear ramp.
    // Slow/fast multiplier x10 (1 byte each), then slow/fast threshold as
    // uint16 little-endian in dps x100 (0.01 dps resolution, max 655.35).
    uint8_t gyro_accel_values[6];
    // Scroll buttons global behavior. Zero values (as read from configs saved
    // before these fields existed) mean built-in defaults.
    uint8_t scroll_mode;          // 0=flick, 1=single trigger.
    uint8_t scroll_notches;       // Notches per flick (0 = default 7).
    uint8_t scroll_flick_min_ms;  // Flick total duration min (0 = default 50).
    uint8_t scroll_flick_max_ms;  // Flick total duration max (0 = default 70).
    // Global stick mix presets. The header is NVM_CONTROL_BYTE once they are
    // initialized: configs saved before they existed (when NVM_CONFIG_SIZE was
    // 256) read 0xFF erased flash here, and start with empty presets. Slots
    // added by a larger STICK_MIX_PRESETS read 0xFF too, and are emptied one
    // by one (see config_init_stick_mix_presets).
    uint8_t stick_mix_presets_header;
    CtrlStickMixPreset stick_mix_presets[STICK_MIX_PRESETS];
    // Gyro range / fusion mode (ImuFusion in imu.h). Configs saved before the
    // field existed read padding here (0, or 0xFF from erased flash); anything
    // out of range falls back to the original split mode.
    uint8_t imu_fusion;
    // USB frame lock (loop.c): 0 = free-running tick, 1 = ticks locked to the
    // USB start-of-frame. Same fallback rules as imu_fusion (out of range = 0).
    uint8_t usb_sof_lock;
    // Mouse on its own USB HID interface/endpoint: 0 = shared with keyboard
    // (and the HID gamepad), 1 = own. Applies after the automatic restart.
    uint8_t usb_mouse_endpoint;
    uint8_t padding[256]; // Guarantee block is at least 256 bytes or more.
} Config;

void config_init();
void config_init_profiles();
void config_sync();
Config* config_read();
void config_delete();
CtrlStickMixPreset* config_get_stick_mix_preset(uint8_t index);
void config_set_stick_mix_preset(uint8_t index, uint8_t *data);

void config_set_thumbstick_offset(float lx, float ly, float rx, float ry);
void config_set_gyro_offset(double ax, double ay, double az, double bx, double by, double bz);
void config_set_gyro_align(uint8_t index, const float matrix[9]);
void config_set_accel_offset(double ax, double ay, double az, double bx, double by, double bz);
uint8_t config_get_protocol();
void config_tune_set_mode(uint8_t mode);
void config_tune(bool direction);
void config_calibrate();
void config_calibrate_quick();
void config_reset_config();
void config_reset_profiles();
void config_reset_factory();
void config_write_init();
void config_print();
void config_set_pcb_gen(uint8_t gen);
uint8_t config_get_pcb_gen();

uint8_t config_get_protocol();
uint8_t config_get_touch_sens_preset();
uint8_t config_get_mouse_sens_preset();
uint8_t config_get_deadzone_preset();

void config_set_protocol(uint8_t preset);
void config_set_touch_sens_preset(uint8_t preset, bool notify_webusb);
void config_set_mouse_sens_preset(uint8_t preset, bool notify_webusb);
void config_set_deadzone_preset(uint8_t preset, bool notify_webusb);

uint8_t config_get_touch_sens_value(uint8_t index);
double config_get_mouse_sens_value(uint8_t index);
float config_get_deadzone_value(uint8_t index);

void config_set_touch_sens_values(uint8_t* values);
void config_set_mouse_sens_values(double* values);
void config_set_deadzone_values(float* values);

void config_set_log_level(LogLevel log_level);
void config_set_log_mask(LogMask log_mask);
void config_set_long_calibration(bool value);
void config_set_swap_gyros(bool value);
void config_set_touch_invert_polarity(bool value);
void config_set_gyro_user_offset(int8_t x, int8_t y, int8_t z);
void config_set_thumbstick_smooth_samples(uint8_t value);
void config_set_gyro_accel(uint8_t mode, uint8_t values[6]);
uint8_t config_get_gyro_accel_mode();
void config_set_imu_fusion(uint8_t mode, bool notify_webusb);
uint8_t config_get_imu_fusion();
void config_set_usb_sof_lock(uint8_t value);
uint8_t config_get_usb_sof_lock();
void config_set_usb_mouse_endpoint(uint8_t value);
uint8_t config_get_usb_mouse_endpoint();
uint8_t config_get_gyro_accel_value(uint8_t index);
void config_set_scroll(uint8_t mode, uint8_t notches, uint8_t min_ms, uint8_t max_ms);
uint8_t config_get_scroll_mode();
uint8_t config_get_scroll_notches();
uint8_t config_get_scroll_flick_min_ms();
uint8_t config_get_scroll_flick_max_ms();

// Profiles. The index is a wire profile index: the profile in the low nibble
// and the layer in the high one (see ctrl.h), so plain 0-13 indexes keep
// addressing the base layer.
uint8_t config_get_profile();
void config_set_profile(uint8_t profile);
CtrlProfile* config_profile_read(uint8_t index);
void config_profile_write(uint8_t index);
void config_profile_set_sync(uint8_t index, bool state);
void config_profile_default_all();
void config_profile_default(uint8_t indexTo, int8_t indexFrom);
void config_profile_default_layer(uint8_t index);
uint8_t config_profile_slot(uint8_t index);
bool config_profile_index_valid(uint8_t index);
void config_profile_default_home(CtrlProfile *profile);
void config_profile_default_fps_fusion(CtrlProfile *profile);
void config_profile_default_fps_wasd(CtrlProfile *profile);
void config_profile_default_racing(CtrlProfile *profile);
void config_profile_default_flight(CtrlProfile *profile);
void config_profile_default_console(CtrlProfile *profile);
void config_profile_default_console_legacy(CtrlProfile *profile);
void config_profile_default_desktop(CtrlProfile *profile);
void config_profile_default_rts(CtrlProfile *profile);
void config_profile_default_custom(CtrlProfile *profile);
void config_profile_overwrite(uint8_t indexTo, int8_t indexFrom);

// Problems.
void config_set_problem(uint8_t flag, bool state);
void config_ignore_problems();
uint8_t config_get_problems();

