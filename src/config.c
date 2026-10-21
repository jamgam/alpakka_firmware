// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <hardware/sync.h>
#include <pico/unique_id.h>
#include "config.h"
#include "nvm.h"
#include "led.h"
#include "hid.h"
#include "imu.h"
#include "thumbstick.h"
#include "touch.h"
#include "profile.h"
#include "webusb.h"
#include "common.h"
#include "logging.h"
#include "power.h"
#include "loop.h"

// The NVM read/write paths transfer exactly NVM_CONFIG_SIZE bytes, so the
// meaningful payload (everything before the padding) must fit within it.
_Static_assert(
    sizeof(Config) - 256 <= NVM_CONFIG_SIZE,
    "Config payload does not fit in NVM_CONFIG_SIZE"
);

// Config values.
Config config_cache;
bool config_cache_synced = true;

// The layered profile slots must still land inside the flash chip. Slot 0 sits
// one profile-sized block after the config block, so the region spans
// NVM_PROFILE_TOTAL_SLOTS + 1 blocks.
_Static_assert(
    NVM_CONFIG_ADDR + (NVM_PROFILE_SIZE * (NVM_PROFILE_TOTAL_SLOTS + 1)) <= PICO_FLASH_SIZE_BYTES,
    "Profile NVM region does not fit in flash, lower CFG_PROFILE_LAYERS"
);
// The layer travels in the high nibble of the wire profile index, so a profile
// index has to stay inside the low nibble.
_Static_assert(
    NVM_PROFILE_SLOTS <= (CTRL_PROFILE_MASK + 1),
    "Profile slots do not fit in the profile-index nibble"
);

// Profiles. Cache and NVM are addressed by linear slot (see
// config_profile_slot): layer 0 occupies slots 0..NVM_PROFILE_SLOTS-1, so the
// base layer keeps the addresses it had before layers existed.
CtrlProfile config_profile_cache[NVM_PROFILE_TOTAL_SLOTS];
bool config_profile_cache_synced[NVM_PROFILE_TOTAL_SLOTS] = {0,};

// Misc.
uint8_t config_tune_mode = 0;
uint8_t pcb_gen = 255;

// Problems.
uint8_t problems_state = 0;  // Bitmask with Problem enum.


void config_load() {
    // Load main config from NVM into the cache.
    nvm_read(NVM_CONFIG_ADDR, (uint8_t*)&config_cache, NVM_CONFIG_SIZE);
}

// Does this wire profile index address a profile and a layer this build has?
// Messages carrying anything else are dropped at the WebUSB boundary rather
// than folded onto a valid slot, which would silently write the wrong profile.
bool config_profile_index_valid(uint8_t index) {
    return ctrl_profile_of(index) < NVM_PROFILE_SLOTS
        && ctrl_layer_of(index) < CFG_PROFILE_LAYERS;
}

// Wire profile index (profile in the low nibble, layer in the high one) to the
// linear cache / NVM slot. Layers are stored as whole extra banks of profiles
// after the base one, so layer 0 maps to the pre-layers slot numbering. The
// clamp is a memory-safety backstop only; callers validate first.
uint8_t config_profile_slot(uint8_t index) {
    uint8_t profile = ctrl_profile_of(index);
    uint8_t layer = ctrl_layer_of(index);
    if (profile >= NVM_PROFILE_SLOTS) profile = 0;
    if (layer >= CFG_PROFILE_LAYERS) layer = 0;
    return (layer * NVM_PROFILE_SLOTS) + profile;
}

void config_profile_clear_cache(uint8_t index) {
    uint8_t slot = config_profile_slot(index);
    debug("Config: Clear profile %i cache\n", index);
    memset(&config_profile_cache[slot], 0, sizeof(CtrlProfile));
}

void config_profile_load(uint8_t index) {
    uint8_t slot = config_profile_slot(index);
    uint8_t layer = ctrl_layer_of(index);
    debug("Config: Profile %i load from NVM\n", index);
    // Nuke cache.
    config_profile_clear_cache(index);
    // Load NVM into cache.
    uint32_t addr = NVM_CONFIG_ADDR + (NVM_PROFILE_SIZE * (slot+1));
    nvm_read(addr, (uint8_t*)&config_profile_cache[slot], sizeof(CtrlProfile));
    // Check if loaded profile is valid, otherwise load default.
    CtrlProfileMeta meta = config_profile_cache[slot].sections[SECTION_META].meta;
    if (meta.control_byte != NVM_CONTROL_BYTE) {
        debug("Config: Profile %i not found\n", index);
        if (layer) config_profile_default_layer(index);
        else config_profile_default(index, ctrl_profile_of(index));
    }
    uint32_t version = (
        (meta.version_major * 1000000) +
        (meta.version_minor * 1000) +
        (meta.version_patch)
    );
    bool profileIsHome = ctrl_profile_of(index) == 0;
    uint32_t min_version = profileIsHome ? NVM_HOME_PROFILE_VERSION : NVM_PROFILE_VERSION;
    if (version < min_version) {
        debug("Config: Profile %i incompatible version (%lu)\n", index, version);
        // Layers are reloaded after their base layer, so by now the base is
        // already at the running version and is the right thing to copy.
        if (layer) config_profile_default_layer(index);
        else config_profile_default(index, ctrl_profile_of(index));
    }
    // Tag as synced.
    config_profile_cache_synced[slot] = true;
}

Config* config_read() {
    // Access the raw config cache.
    // (Specific setting get/set are prefered than using this).
    return &config_cache;
}

CtrlProfile* config_profile_read(uint8_t index) {
    // Get a profile from cache.
    return &(config_profile_cache[config_profile_slot(index)]);
}

void config_write() {
    // Write main config from cache to NVM.
    info("NVM: Config write\n");
    nvm_write(NVM_CONFIG_ADDR, (uint8_t*)&config_cache, NVM_CONFIG_SIZE);
    config_cache_synced = true;
}

void config_profile_write(uint8_t index) {
    // Write a profile from cache to NVM.
    uint8_t slot = config_profile_slot(index);
    info("NVM: Profile %i write\n", index);
    uint32_t addr = NVM_CONFIG_ADDR + (NVM_PROFILE_SIZE * (slot+1));
    nvm_write(addr, (uint8_t*)&config_profile_cache[slot], NVM_PROFILE_SIZE);
    config_profile_cache_synced[slot] = true;
}

void config_profile_set_sync(uint8_t index, bool state) {
    // Flag a profile as synced or unsynced.
    config_profile_cache_synced[config_profile_slot(index)] = state;
}

// Linear slot back to the wire profile index, for the loops that walk every
// stored profile.
static uint8_t config_profile_index_of_slot(uint8_t slot) {
    return ctrl_profile_index(slot % NVM_PROFILE_SLOTS, slot / NVM_PROFILE_SLOTS);
}

void config_sync() {
    // Do not check in every cycle.
    static uint16_t i = 0;
    i++;
    if (i != NVM_SYNC_FREQUENCY) return;
    else i = 0;
    // Sync main config.
    if (!config_cache_synced) {
        config_write();
    }
    // Sync profiles.
    #ifdef DEVICE_IS_ALPAKKA
        for(uint8_t i=0; i<NVM_PROFILE_TOTAL_SLOTS; i++) {
            if (!config_profile_cache_synced[i]) {
                config_profile_write(config_profile_index_of_slot(i));
            }
        }
    #endif
}

void config_write_init() {
    // Default values when the config is created for first time.
    config_cache = (Config){
        .header = NVM_CONTROL_BYTE,
        .config_version = NVM_CONFIG_VERSION,
        .align_gyro_0 = IMU_ALIGN_DEFAULT,
        .align_gyro_1 = IMU_ALIGN_DEFAULT,
        .profile = 1,
        .protocol = 0,
        .sens_mouse = 0,
        .sens_touch = 1,
        .deadzone = 1,
        .vibration = 0,
        .offset_ts_lx = 0,
        .offset_ts_ly = 0,
        .offset_ts_rx = 0,
        .offset_ts_ry = 0,
        .offset_gyro_0_x = 0,
        .offset_gyro_0_y = 0,
        .offset_gyro_0_z = 0,
        .offset_gyro_1_x = 0,
        .offset_gyro_1_y = 0,
        .offset_gyro_1_z = 0,
        .offset_accel_0_x = 0,
        .offset_accel_0_y = 0,
        .offset_accel_0_z = 0,
        .offset_accel_1_x = 0,
        .offset_accel_1_y = 0,
        .offset_accel_1_z = 0,
        .log_level = 0,
        .log_mask = 0,
        .long_calibration = 0,
        .swap_gyros = 0,
        .touch_invert_polarity = 0,
        .thumbstick_smooth_samples = 0,
        .gyro_accel_mode = 0,
        .scroll_mode = 0,           // Flick.
        .scroll_notches = 7,
        .scroll_flick_min_ms = 50,
        .scroll_flick_max_ms = 70,
    };
    config_cache.gyro_accel_values[0] = 10;  // Slow multiplier 1.0x.
    config_cache.gyro_accel_values[1] = 20;  // Fast multiplier 2.0x.
    config_cache.gyro_accel_values[2] = 0;   // Slow threshold 0 dps (uint16 LE, dps x100).
    config_cache.gyro_accel_values[3] = 0;
    config_cache.gyro_accel_values[4] = 30000 & 0xFF;  // Fast threshold 300 dps.
    config_cache.gyro_accel_values[5] = 30000 >> 8;
    config_cache.sens_mouse_values[0] = 1.0,
    config_cache.sens_mouse_values[1] = 1.5,
    config_cache.sens_mouse_values[2] = 2.0,
    config_cache.deadzone_values[0] = 0.08,
    config_cache.deadzone_values[1] = 0.12,
    config_cache.deadzone_values[2] = 0.20,
    config_cache.sens_touch_values[0] = -1;  // Auto preset 1.
    config_cache.sens_touch_values[1] = -2;  // Auto preset 2.
    config_cache.sens_touch_values[2] = -3;  // Auto preset 3.
    config_cache.sens_touch_values[3] = 120;  // 12.0
    config_cache.sens_touch_values[4] = 60;  // 6.0
    config_cache.stick_mix_presets_header = NVM_CONTROL_BYTE;  // Empty presets.
    config_write();
}

// Start with empty stick mix presets if the config predates them, and empty
// any preset slot still reading erased flash, which is what slots added by a
// larger STICK_MIX_PRESETS read. Names are UTF-8, which never contains 0xFF.
static void config_init_stick_mix_presets() {
    if (config_cache.stick_mix_presets_header != NVM_CONTROL_BYTE) {
        memset(config_cache.stick_mix_presets, 0, sizeof(config_cache.stick_mix_presets));
        config_cache.stick_mix_presets_header = NVM_CONTROL_BYTE;
        return;
    }
    for (uint8_t i = 0; i < STICK_MIX_PRESETS; i++) {
        CtrlStickMixPreset *preset = &(config_cache.stick_mix_presets[i]);
        if ((uint8_t)preset->name[0] == 0xFF) memset(preset, 0, sizeof(CtrlStickMixPreset));
    }
}

// A stick mix preset, or NULL if the index is out of range.
CtrlStickMixPreset* config_get_stick_mix_preset(uint8_t index) {
    if (index >= STICK_MIX_PRESETS) return NULL;
    return &(config_cache.stick_mix_presets[index]);
}

// Overwrite a stick mix preset from its wire bytes.
void config_set_stick_mix_preset(uint8_t index, uint8_t *data) {
    CtrlStickMixPreset *preset = config_get_stick_mix_preset(index);
    if (preset == NULL) return;
    memcpy(preset, data, sizeof(CtrlStickMixPreset));
    config_cache_synced = false;
    gyro_stick_mix_preset_reload();
}

void config_delete() {
    debug("Config: Delete config header sector\n");
    config_cache = (Config){
        .header = 0,
        .config_version = 0,
    };
    config_write();
}

void config_print() {
    info("NVM: dump\n");
    info("  config_version=%i\n", config_cache.config_version);
    info("  protocol=%i\n", config_cache.protocol);
    info("  sens_mouse: preset=%i (%.1f, %.1f, %.1f)\n",
        config_cache.sens_mouse,
        config_cache.sens_mouse_values[0],
        config_cache.sens_mouse_values[1],
        config_cache.sens_mouse_values[2]
    );
    info("  sens_touch: preset=%i (%i, %i, %i, %.1f, %.1f) \n",
        config_cache.sens_touch,
        config_cache.sens_touch_values[0],
        config_cache.sens_touch_values[1],
        config_cache.sens_touch_values[2],
        config_cache.sens_touch_values[3] / 10.0,
        config_cache.sens_touch_values[4] / 10.0
    );
    info("  deadzone: preset=%i (%.2f, %.2f, %.2f)\n",
        config_cache.deadzone,
        config_cache.deadzone_values[0],
        config_cache.deadzone_values[1],
        config_cache.deadzone_values[2]
    );
    info("  profile=%i\n", config_cache.profile);
    info("  log_modes level=%i mask=%i\n", config_cache.log_level, config_cache.log_mask);
    info("  long_calibration=%i\n", config_cache.long_calibration);
    info("  swap_gyros=%i\n", config_cache.swap_gyros);
    info("  imu_fusion=%i\n", config_cache.imu_fusion);
    info("  usb_sof_lock=%i\n", config_cache.usb_sof_lock);
    info("  usb_mouse_endpoint=%i\n", config_cache.usb_mouse_endpoint);
    info("  touch_invert_polarity=%i\n", config_cache.touch_invert_polarity);
    info("  offset_thumbstick_0 x=%.4f y=%.4f\n",
        config_cache.offset_ts_lx,
        config_cache.offset_ts_ly
    );
    info("  offset_thumbstick_1 x=%.4f y=%.4f\n",
        config_cache.offset_ts_rx,
        config_cache.offset_ts_ry
    );
    info("  offset_gyro_0  x=%8.2f y=%8.2f z=%8.2f\n",
        config_cache.offset_gyro_0_x,
        config_cache.offset_gyro_0_y,
        config_cache.offset_gyro_0_z
    );
    info("  offset_gyro_1  x=%8.2f y=%8.2f z=%8.2f\n",
        config_cache.offset_gyro_1_x,
        config_cache.offset_gyro_1_y,
        config_cache.offset_gyro_1_z
    );
    info("  offset_accel_0 x=%8.2f y=%8.2f z=%8.2f\n",
        config_cache.offset_accel_0_x,
        config_cache.offset_accel_0_y,
        config_cache.offset_accel_0_z
    );
    info("  offset_accel_1 x=%8.2f y=%8.2f z=%8.2f\n",
        config_cache.offset_accel_1_x,
        config_cache.offset_accel_1_y,
        config_cache.offset_accel_1_z
    );
}

void config_print_minimal() {
    info("NVM: dump\n");
    info("  config_version=%i\n", config_cache.config_version);
    info("  protocol=%i\n", config_cache.protocol);
    info("  log_modes level=%i mask=%i\n", config_cache.log_level, config_cache.log_mask);
}

void config_set_profile(uint8_t profile) {
    if (profile == config_cache.profile) return;
    config_cache.profile = profile;
    config_cache_synced = false;
    webusb_set_pending_config_share(ACTIVE_PROFILE);
}

uint8_t config_get_profile() {
    return config_cache.profile;
}

void config_set_thumbstick_offset(float lx, float ly, float rx, float ry) {
    config_cache.offset_ts_lx = lx;
    config_cache.offset_ts_ly = ly;
    config_cache.offset_ts_rx = rx;
    config_cache.offset_ts_ry = ry;
    config_cache_synced = false;
}

void config_set_gyro_offset(double ax, double ay, double az, double bx, double by, double bz) {
    config_cache.offset_gyro_0_x = ax,
    config_cache.offset_gyro_0_y = ay,
    config_cache.offset_gyro_0_z = az,
    config_cache.offset_gyro_1_x = bx,
    config_cache.offset_gyro_1_y = by,
    config_cache.offset_gyro_1_z = bz,
    config_cache_synced = false;
}

void config_set_gyro_align(uint8_t index, const float matrix[9]) {
    if (index) memcpy(config_cache.align_gyro_1, matrix, sizeof(config_cache.align_gyro_1));
    else memcpy(config_cache.align_gyro_0, matrix, sizeof(config_cache.align_gyro_0));
    config_cache_synced = false;
}

void config_set_accel_offset(double ax, double ay, double az, double bx, double by, double bz) {
    config_cache.offset_accel_0_x = ax,
    config_cache.offset_accel_0_y = ay,
    config_cache.offset_accel_0_z = az,
    config_cache.offset_accel_1_x = bx,
    config_cache.offset_accel_1_y = by,
    config_cache.offset_accel_1_z = bz,
    config_cache_synced = false;
}

void config_tune_update_leds() {
    if (config_tune_mode == PROC_TUNE_OS) {
        led_static_mask(LED_UP);
        if (config_cache.protocol == 0) led_blink_mask(LED_LEFT);
        if (config_cache.protocol == 1) led_blink_mask(LED_DOWN);
        if (config_cache.protocol == 2) led_blink_mask(LED_RIGHT);
        led_set_mode(LED_MODE_BLINK);

    }
    if (config_tune_mode == PROC_TUNE_MOUSE_SENS) {
        led_static_mask(LED_DOWN);
        if (config_cache.sens_mouse == 0) led_blink_mask(LED_LEFT);
        if (config_cache.sens_mouse == 1) led_blink_mask(LED_UP);
        if (config_cache.sens_mouse == 2) led_blink_mask(LED_RIGHT);
        led_set_mode(LED_MODE_BLINK);
    }
    if (config_tune_mode == PROC_TUNE_DEADZONE) {
        led_static_mask(LED_LEFT);
        if (config_cache.deadzone == 0) led_blink_mask(LED_DOWN);
        if (config_cache.deadzone == 1) led_blink_mask(LED_RIGHT);
        if (config_cache.deadzone == 2) led_blink_mask(LED_UP);
        led_set_mode(LED_MODE_BLINK);
    }
    if (config_tune_mode == PROC_TUNE_TOUCH_SENS) {
        led_static_mask(LED_RIGHT);
        if (config_cache.sens_touch == 0) led_blink_mask(LED_DOWN);
        if (config_cache.sens_touch == 1) led_blink_mask(LED_LEFT);
        if (config_cache.sens_touch == 2) led_blink_mask(LED_UP);
        if (config_cache.sens_touch == 3) led_blink_mask(LED_LEFT + LED_DOWN);
        if (config_cache.sens_touch == 4) led_blink_mask(LED_LEFT + LED_UP);
        led_set_mode(LED_MODE_BLINK);
    }
}

void config_tune_set_mode(uint8_t mode) {
    // info("Tune: mode %i\n", mode);
    config_tune_mode = mode;
    config_tune_update_leds();
}

void config_tune(bool direction) {
    int8_t value = direction ? 1 : -1;
    if (config_tune_mode == PROC_TUNE_OS) {
        config_set_protocol(constrain(config_cache.protocol + value, 0, 2));
    }
    else if (config_tune_mode == PROC_TUNE_MOUSE_SENS) {
        config_set_mouse_sens_preset(constrain(config_cache.sens_mouse + value, 0, 2), true);
    }
    else if (config_tune_mode == PROC_TUNE_DEADZONE) {
        config_set_deadzone_preset(constrain(config_cache.deadzone + value, 0, 2), true);
    }
    else if (config_tune_mode == PROC_TUNE_TOUCH_SENS) {
        config_set_touch_sens_preset(constrain(config_cache.sens_touch + value, 0, 4), true);
    }
    config_cache_synced = false;
    config_tune_update_leds();
}

void config_reset_factory() {
    info("NVM: Reset to factory defaults\n");
    config_profile_default_all();
    config_delete();
    power_restart();
}

void config_reset_config() {
    info("NVM: Reset config\n");
    config_delete();
    power_restart();
}

void config_reset_profiles() {
    info("NVM: Reset profiles\n");
    config_profile_default_all();
    power_restart();
}

void config_calibrate_execute() {
    profile_reset_home_sleep(false);  // Ignore if home button is never released.
    led_set_mode(LED_MODE_CYCLE);
    thumbstick_calibrate();
    imu_calibrate();
    profile_led_lock = false;
    led_set_mode(LED_MODE_IDLE);
}

void config_calibrate() {
    logging_set_onloop(false);
    info("Calibration about to start, leave the controller on a flat surface\n");
    profile_led_lock = true;
    led_static_mask(LED_NONE);
    led_blink_mask(LED_LEFT | LED_RIGHT);
    led_set_mode(LED_MODE_BLINK);
    for(uint8_t i=0; i<5; i++) {
        info("%i... ", 5-i);
        sleep_ms(1000);
    }
    info("\n");
    config_calibrate_execute();
    config_set_problem(PROBLEM_CALIBRATION, false);
    led_set_mode(LED_MODE_IDLE);
    info("Calibration completed\n");
    logging_set_onloop(true);
}

// Bindable sub-second recalibration of the gyro bias and accel offsets, for
// the drift that creeps in as the board warms up over a session. Deliberately
// does not clear PROBLEM_CALIBRATION: it never touches the thumbstick offsets,
// so it cannot stand in for a device that was never fully calibrated.
void config_calibrate_quick() {
    info("Quick calibration, keep the controller flat and still\n");
    profile_led_lock = true;
    led_set_mode(LED_MODE_CYCLE);
    bool done = imu_calibrate_quick();
    profile_led_lock = false;
    if (done) {
        info("Quick calibration completed\n");
    } else {
        // Nothing was stored, so the only feedback owed is that it was refused.
        led_blink_mask(LED_ALL);
        led_set_mode(LED_MODE_BLINK);
        sleep_ms(CFG_CALIBRATION_QUICK_ALERT_MS);
        warn("Quick calibration refused, calibration left unchanged\n");
    }
    led_set_mode(LED_MODE_IDLE);
}

void config_set_pcb_gen(uint8_t gen) {
    pcb_gen = gen;
}

uint8_t config_get_pcb_gen() {
    if (pcb_gen == 255) {
        error("PCB gen could not be determined\n");
        exit(1);
    }
    return pcb_gen;
}

uint8_t config_get_protocol() {
    return config_cache.protocol;
}

uint8_t config_get_touch_sens_preset() {
    return config_cache.sens_touch;
}

uint8_t config_get_mouse_sens_preset() {
    return config_cache.sens_mouse;
}

uint8_t config_get_deadzone_preset() {
    return config_cache.deadzone;
}

void config_set_protocol(uint8_t preset) {
    if (preset == config_cache.protocol) return;
    config_cache.protocol = preset;
    config_write();
    info("Config: Protocol preset %i\n", preset);
    #ifdef DEVICE_DONGLE
        // On dongle: Restart directly.
        power_restart();
    #else
        // On controllers: Schedule restart.
        profile_notify_protocol_changed(preset);
    #endif
}

void config_set_touch_sens_preset(uint8_t preset, bool notify_webusb) {
    config_cache.sens_touch = preset;
    touch_load_from_config();
    if (notify_webusb) webusb_set_pending_config_share(SENS_TOUCH);
    info("Config: Touch sensitivity preset %i\n", preset);
}

void config_set_mouse_sens_preset(uint8_t preset, bool notify_webusb) {
    config_cache.sens_mouse = preset;
    gyro_update_sensitivity();
    if (notify_webusb) webusb_set_pending_config_share(SENS_MOUSE);
    info("Config: Mouse sensitivity preset %i\n", preset);
}

void config_set_deadzone_preset(uint8_t preset, bool notify_webusb) {
    config_cache.deadzone = preset;
    thumbstick_update_deadzone();
    if (notify_webusb) webusb_set_pending_config_share(DEADZONE);
    info("Config: Deadzone preset %i\n", preset);
}

uint8_t config_get_touch_sens_value(uint8_t index) {
    return config_cache.sens_touch_values[index];
}

double config_get_mouse_sens_value(uint8_t index) {
    return config_cache.sens_mouse_values[index];
}

float config_get_deadzone_value(uint8_t index) {
    return config_cache.deadzone_values[index];
}

void config_set_touch_sens_values(uint8_t* values) {
    config_cache.sens_touch_values[1] = values[1];
    config_cache.sens_touch_values[2] = values[2];
    config_cache.sens_touch_values[3] = values[3];
    config_cache.sens_touch_values[4] = values[4];
    config_cache_synced = false;
}

void config_set_mouse_sens_values(double* values) {
    config_cache.sens_mouse_values[0] = values[0];
    config_cache.sens_mouse_values[1] = values[1];
    config_cache.sens_mouse_values[2] = values[2];
    config_cache_synced = false;
}

void config_set_deadzone_values(float* values) {
    config_cache.deadzone_values[0] = values[0];
    config_cache.deadzone_values[1] = values[1];
    config_cache.deadzone_values[2] = values[2];
    config_cache_synced = false;
}

void config_set_log_level(LogLevel log_level) {
    info("Config: log_level=%i\n", log_level);
    config_cache.log_level = log_level;
    config_cache_synced = false;
}

void config_set_log_mask(LogMask log_mask) {
    info("Config: log_mask=%i\n", log_mask);
    config_cache.log_mask = log_mask;
    config_cache_synced = false;
}

void config_set_long_calibration(bool value) {
    info("Config: long_calibration=%i\n", value);
    config_cache.long_calibration = value;
    config_cache_synced = false;
}

void config_set_swap_gyros(bool value) {
    info("Config: swap_gyros=%i\n", value);
    config_cache.swap_gyros = value;
    config_cache_synced = false;
    imu_init();
}

// Applied live: the gyro ranges switch and a noise measurement starts (see
// imu_set_fusion). Notifies the app when changed from the controller.
void config_set_imu_fusion(uint8_t mode, bool notify_webusb) {
    if (mode >= IMU_FUSION_COUNT) mode = IMU_FUSION_SPLIT;
    info("Config: imu_fusion=%i\n", mode);
    config_cache.imu_fusion = mode;
    config_cache_synced = false;
    imu_set_fusion(mode);
    if (notify_webusb) webusb_set_pending_config_share(IMU_FUSION);
}

uint8_t config_get_imu_fusion() {
    return config_cache.imu_fusion;
}

// Applied live by the main loop (see loop_set_sof_lock).
void config_set_usb_sof_lock(uint8_t value) {
    value = (value == 1);
    info("Config: usb_sof_lock=%i\n", value);
    config_cache.usb_sof_lock = value;
    config_cache_synced = false;
    loop_set_sof_lock(value);
}

uint8_t config_get_usb_sof_lock() {
    return config_cache.usb_sof_lock;
}

// Changes the USB descriptors, so it is written right away and the controller
// restarts (same path as a protocol change).
void config_set_usb_mouse_endpoint(uint8_t value) {
    value = (value == 1);
    if (value == config_cache.usb_mouse_endpoint) return;
    info("Config: usb_mouse_endpoint=%i (restarting)\n", value);
    config_cache.usb_mouse_endpoint = value;
    config_write();
    #ifdef DEVICE_IS_ALPAKKA
        profile_notify_protocol_changed(config_cache.protocol);
    #endif
}

uint8_t config_get_usb_mouse_endpoint() {
    return config_cache.usb_mouse_endpoint;
}

void config_set_touch_invert_polarity(bool value) {
    info("Config: touch_invert_polarity=%i\n", value);
    config_cache.touch_invert_polarity = value;
    config_cache_synced = false;
    touch_load_from_config();
}

void config_set_gyro_user_offset(int8_t x, int8_t y, int8_t z) {
    float f = 0.01;
    info("Config: offset_gyro_user x=%.2f y=%.2f z=%.2f\n", x*f, y*f, z*f);
    config_cache.offset_gyro_user_x = x;
    config_cache.offset_gyro_user_y = y;
    config_cache.offset_gyro_user_z = z;
    config_cache_synced = false;
    imu_load_calibration();
}

void config_set_thumbstick_smooth_samples(uint8_t value) {
    info("Config: thumbstick_smooth_samples=%i\n", value);
    config_cache.thumbstick_smooth_samples = value;
    config_cache_synced = false;
    thumbstick_update_smooth_samples();
}

void config_set_gyro_accel(uint8_t mode, uint8_t values[6]) {
    info("Config: gyro_accel mode=%i slow=%.1f fast=%.1f thresholds=%.2f,%.2f dps\n",
        mode,
        values[0] / 10.0,
        values[1] / 10.0,
        (values[2] | (values[3] << 8)) / 100.0,
        (values[4] | (values[5] << 8)) / 100.0
    );
    config_cache.gyro_accel_mode = mode;
    memcpy(config_cache.gyro_accel_values, values, 6);
    config_cache_synced = false;
    gyro_update_sensitivity();
}

uint8_t config_get_gyro_accel_mode() {
    return config_cache.gyro_accel_mode;
}

uint8_t config_get_gyro_accel_value(uint8_t index) {
    return config_cache.gyro_accel_values[index];
}

void config_set_scroll(uint8_t mode, uint8_t notches, uint8_t min_ms, uint8_t max_ms) {
    info("Config: scroll mode=%i notches=%i flick=%i-%ims\n", mode, notches, min_ms, max_ms);
    config_cache.scroll_mode = mode;
    config_cache.scroll_notches = notches;
    config_cache.scroll_flick_min_ms = min_ms;
    config_cache.scroll_flick_max_ms = max_ms;
    config_cache_synced = false;
}

// Zero values mean "built-in default" so configs saved before the fields
// existed (when these bytes were padding) keep the original behavior.
uint8_t config_get_scroll_mode() {
    return config_cache.scroll_mode;
}

uint8_t config_get_scroll_notches() {
    return config_cache.scroll_notches ? config_cache.scroll_notches : 7;
}

uint8_t config_get_scroll_flick_min_ms() {
    return config_cache.scroll_flick_min_ms ? config_cache.scroll_flick_min_ms : 50;
}

uint8_t config_get_scroll_flick_max_ms() {
    return config_cache.scroll_flick_max_ms ? config_cache.scroll_flick_max_ms : 70;
}

void config_set_problem(uint8_t flag, bool state) {
    problems_state = bitmask_set(problems_state, flag, state);
    led_show();
}

void config_ignore_problems() {
    if (!config_get_problems()) return;
    warn("User requested to ignore problems\n");
    problems_state = 0;
    led_show();
}

uint8_t config_get_problems() {
    return problems_state;
}

void config_alert_if_not_calibrated() {
    if (config_cache.offset_ts_lx == 0 &&
        config_cache.offset_ts_ly == 0 &&
        config_cache.offset_gyro_0_x == 0 &&
        config_cache.offset_gyro_0_y == 0) {
        warn("The controller is not calibrated\n");
        warn("Please run calibration\n");
        config_set_problem(PROBLEM_CALIBRATION, true);
    }
}

// A layer that has never been written comes up as a copy of the profile's base
// layer, so engaging it before it has been edited behaves exactly like the base
// layer instead of leaving the controller dead. The app's copy-from-layer
// control does the same thing on demand.
void config_profile_default_layer(uint8_t index) {
    uint8_t profile = ctrl_profile_of(index);
    info("Config: Profile %i layer %i init from base layer\n", profile, ctrl_layer_of(index));
    memcpy(
        config_profile_read(index),
        config_profile_read(ctrl_profile_index(profile, 0)),
        sizeof(CtrlProfile)
    );
    config_profile_write(index);
}

void config_profile_default(uint8_t indexTo, int8_t indexFrom) {
    info("Config: Profile %i init from default %i\n", indexTo, indexFrom);
    config_profile_clear_cache(indexTo);
    if (indexFrom ==  0) config_profile_default_home(           &(config_profile_cache[indexTo]));
    if (indexFrom ==  1) config_profile_default_fps_fusion(     &(config_profile_cache[indexTo]));
    if (indexFrom ==  2) config_profile_default_racing(         &(config_profile_cache[indexTo]));
    if (indexFrom ==  3) config_profile_default_console(        &(config_profile_cache[indexTo]));
    if (indexFrom ==  4) config_profile_default_desktop(        &(config_profile_cache[indexTo]));
    if (indexFrom ==  5) config_profile_default_fps_wasd(       &(config_profile_cache[indexTo]));
    if (indexFrom ==  6) config_profile_default_flight(         &(config_profile_cache[indexTo]));
    if (indexFrom ==  7) config_profile_default_console_legacy( &(config_profile_cache[indexTo]));
    if (indexFrom ==  8) config_profile_default_rts(            &(config_profile_cache[indexTo]));
    if (indexFrom ==  9) config_profile_default_custom(         &(config_profile_cache[indexTo]));
    if (indexFrom == 10) config_profile_default_custom(         &(config_profile_cache[indexTo]));
    if (indexFrom == 11) config_profile_default_custom(         &(config_profile_cache[indexTo]));
    if (indexFrom == 12) config_profile_default_custom(         &(config_profile_cache[indexTo]));
    if (indexFrom == 13) config_profile_default_console_legacy( &(config_profile_cache[indexTo]));
    // Add number to the name of the default custom profiles.
    uint8_t profileTo = ctrl_profile_of(indexTo);
    if (profileTo >= 9 && profileTo<=12) {
        char *name = config_profile_read(indexTo)->sections[SECTION_META].meta.name;
        char custom_name[9];  // Custom=6 +space +digit +nullterm.
        snprintf(custom_name, 9, "Custom %i", profileTo-8);
        memcpy(name, custom_name, sizeof(custom_name));
    }
    // Save in NVM.
    config_profile_write(indexTo);
}

void config_profile_default_all() {
    debug("Config: Init all profiles from defaults\n");
    // Base layer first: the extra layers are seeded from it.
    for(uint8_t i=0; i<NVM_PROFILE_SLOTS; i++) {
        config_profile_default(i, i);
    }
    for(uint8_t layer=1; layer<CFG_PROFILE_LAYERS; layer++) {
        for(uint8_t i=0; i<NVM_PROFILE_SLOTS; i++) {
            config_profile_default_layer(ctrl_profile_index(i, layer));
        }
    }
}

// Both indexes are wire profile indexes, so this doubles as the copy-between-
// layers operation: overwriting (profile 3, layer 1) from (profile 3, layer 0)
// reseeds a layer from the base one. Negative indexFrom still means "built-in
// default number -indexFrom", which is why the layer nibble must stay small
// enough to keep a copy source positive (CFG_PROFILE_LAYERS <= 8).
void config_profile_overwrite(uint8_t indexTo, int8_t indexFrom) {
    debug("Config: Profile overwrite %i -> %i\n", indexFrom, indexTo);
    // Remember name.
    char name[24];
    CtrlProfileMeta *meta = &config_profile_read(indexTo)->sections[SECTION_META].meta;
    memcpy(name, meta->name, 24);
    // From default.
    if (indexFrom < 0) {
        config_profile_default(indexTo, -indexFrom);
    }
    // From other profile slot.
    if (indexFrom > 0) {
        memcpy(
            config_profile_read(indexTo),
            config_profile_read(indexFrom),
            sizeof(CtrlProfile)
        );
    }
    // Restore name.
    memcpy(meta->name, name, 24);
    // Persist and take the copy into use: without this the overwritten profile
    // only lived in the cache until something else marked it dirty, and the
    // controller kept reporting the pre-overwrite bindings until a reboot.
    config_profile_set_sync(indexTo, false);
    profile_load_runtime(indexTo);
}

void config_init_profiles_from_nvm() {
    info("NVM: Loading profiles\n");
    // Base layer first, since a missing extra layer is seeded from it.
    for(uint8_t layer=0; layer<CFG_PROFILE_LAYERS; layer++) {
        for(uint8_t i=0; i<NVM_PROFILE_SLOTS; i++) {
            config_profile_load(ctrl_profile_index(i, layer));
        }
    }
}

void config_init() {
    char board_id[64];
    pico_get_unique_board_id_string(board_id, 64);
    info("Board UID: %s\n", board_id);
    info("INIT: Config\n");
    config_load();
    if (
        config_cache.header != NVM_CONTROL_BYTE ||
        config_cache.config_version != NVM_CONFIG_VERSION
    ) {
        warn("NVM config not found or incompatible, writing default instead\n");
        config_write_init();
    }
    config_init_stick_mix_presets();
    if (config_cache.imu_fusion >= IMU_FUSION_COUNT) config_cache.imu_fusion = IMU_FUSION_SPLIT;
    if (config_cache.usb_sof_lock > 1) config_cache.usb_sof_lock = 0;
    if (config_cache.usb_mouse_endpoint > 1) config_cache.usb_mouse_endpoint = 0;
    #ifdef DEVICE_IS_ALPAKKA
        config_init_profiles_from_nvm();
        config_print();
        config_alert_if_not_calibrated();
    #else
        config_print_minimal();
    #endif
    logging_load_from_config();
}


