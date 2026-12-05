// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <stdbool.h>
#include <pico/time.h>
#include <tusb.h>
#include <device/usbd_pvt.h>
#include "webusb.h"
#include "ctrl.h"
#include "config.h"
#include "profile.h"
#include "hid.h"
#include "rotary.h"
#include "tusb_config.h"
#include "common.h"
#include "logging.h"
#include "power.h"
#include "loop.h"
#include "wireless.h"

uint8_t webusb_buffer[WEBUSB_BUFFER_SIZE] = {0,};
uint16_t webusb_ptr_in = 0;
uint16_t webusb_ptr_out = 0;
bool webusb_timedout = false;

static bool webusb_pending_empty = false;
static bool webusb_pending_status_share = false;
// Config shares waiting to be sent, one bit per Ctrl_cfg_type. A bitmask
// rather than a single index, so a CONFIG_GET answer and an unsolicited push
// (ACTIVE_PROFILE, STICK_MIX_PRESET_ACTIVE...), or two quick CONFIG_GETs, do
// not overwrite each other: every pending key is sent, lowest first.
static uint32_t webusb_pending_config_shares = 0;
static uint8_t webusb_pending_profile_share = 0;
static uint8_t webusb_pending_section_share = 0;
static uint8_t webusb_pending_gyro_record_marker = 0;  // GYRO_RECORD_MARKER_* or 0.
// Stick mix preset to share, as index + 1 (0 = none).
static uint8_t webusb_pending_stick_mix_preset_share = 0;
static uint32_t gyro_record_deadline = 0;  // time_us_32 to auto-stop, 0 = no timed recording.

void webusb_flush_force() {
    uint16_t i = 0;
    while(true) {
        tud_task();
        if (webusb_flush()) break;
        else {
            sleep_ms(1);
            i++;
            if (i>500) {
                // printf("USB: WebUSB timed out\n");
                webusb_timedout = true;
                return;
            }
        }
    }
}

bool webusb_transfer_wired(Ctrl ctrl) {
    // Check if TinyUSB device is ready (connected).
    if (!tud_ready()) return false;
    // Check if USB endpoint is free.
    if (usbd_edpt_busy(0, ADDR_WEBUSB_IN)) return false;
    // Claim USB endpoint.
    if (!usbd_edpt_claim(0, ADDR_WEBUSB_IN)) return false;
    // Transfer from a buffer that outlives this call, never from `ctrl` (a
    // copy on this function's stack): TinyUSB's RP2040-E15 workaround defers
    // copying a bulk IN packet to the next SOF when the transfer starts in the
    // last 200 us of a frame, and by then the stack has been reused, so the
    // app received garbage (corrupt logs, profiles that failed to load). One
    // buffer is enough: the endpoint is not busy, so the last packet is done.
    static Ctrl tx;
    tx = ctrl;
    // Transfer data.
    bool success = usbd_edpt_xfer(0, ADDR_WEBUSB_IN, (uint8_t*)&tx, ctrl.len+4);
    // Release USB endpoint.
    usbd_edpt_release(0, ADDR_WEBUSB_IN);
    return success;
}

bool webusb_transfer(Ctrl ctrl) {
    #if defined DEVICE_IS_ALPAKKA
        if (loop_get_device_mode() == WIRED) {
            return webusb_transfer_wired(ctrl);
        }
        if (loop_get_device_mode() == WIRELESS) {
            wireless_send_webusb(ctrl);
            return true;
        }
    #elif defined DEVICE_DONGLE
        return webusb_transfer_wired(ctrl);
    #endif
    return false;  // Prevent undefined behavior.
}

bool webusb_flush() {
    // Auto-stop timed gyro recordings (see webusb_gyro_record_toggle).
    if (gyro_record_deadline && (int32_t)(time_us_32() - gyro_record_deadline) >= 0) {
        webusb_gyro_record_toggle();
    }
    // Check if there is anything to flush.
    if (
        webusb_ptr_in == 0 &&
        !webusb_pending_status_share &&
        !webusb_pending_config_shares &&
        !webusb_pending_profile_share &&
        !webusb_pending_section_share &&
        !webusb_pending_gyro_record_marker &&
        !webusb_pending_stick_mix_preset_share
    ) {
        return true;
    }
    // Using static to ensure the variable lives long enough in memory to be
    // referenced by the transfer underlying mechanisms.
    static Ctrl ctrl;
    // Generate message.
    if (webusb_pending_empty) {
        ctrl = ctrl_empty();
        bool sent = webusb_transfer(ctrl);
        if (sent) webusb_pending_empty = false;
    } else if (webusb_pending_status_share) {
        ctrl = ctrl_status_share();
        bool sent = webusb_transfer(ctrl);
        if (sent) webusb_pending_status_share = false;
    } else if (webusb_pending_config_shares) {
        uint8_t index = __builtin_ctz(webusb_pending_config_shares);
        ctrl = ctrl_config_share(index);
        bool sent = webusb_transfer(ctrl);
        if (sent) webusb_pending_config_shares &= ~(1u << index);
    } else if (webusb_pending_profile_share || webusb_pending_section_share) {
        ctrl = ctrl_section_share(webusb_pending_profile_share, webusb_pending_section_share);
        bool sent = webusb_transfer(ctrl);
        if (sent) {
            webusb_pending_profile_share = 0;
            webusb_pending_section_share = 0;
        }
    } else if (webusb_pending_stick_mix_preset_share) {
        ctrl = ctrl_stick_mix_preset_share(webusb_pending_stick_mix_preset_share - 1);
        bool sent = webusb_transfer(ctrl);
        if (sent) webusb_pending_stick_mix_preset_share = 0;
    } else if (webusb_pending_gyro_record_marker) {
        ctrl = (Ctrl){
            .protocol_flags = CTRL_FLAG_NONE,
            .device_id = ALPAKKA,
            .message_type = GYRO_STREAM,
            .len = 6,
        };
        uint32_t now = time_us_32();
        memcpy(ctrl.payload, &now, 4);
        ctrl.payload[4] = webusb_pending_gyro_record_marker;
        ctrl.payload[5] = GYRO_RECORD_SECONDS;
        bool sent = webusb_transfer(ctrl);
        if (sent) webusb_pending_gyro_record_marker = 0;
    } else {
        // Pace log packets: at full 1000hz tick rate the tail bytes of
        // back-to-back log transfers get corrupted (observed on RP2350), and
        // logs are not latency sensitive anyway.
        static uint32_t last_log_send = 0;
        if (time_us_32() - last_log_send < WEBUSB_LOG_INTERVAL_US) return true;
        uint8_t len = constrain(webusb_ptr_in-webusb_ptr_out, 0, CTRL_MAX_PAYLOAD_SIZE);
        uint8_t *offset_ptr = webusb_buffer + webusb_ptr_out;
        ctrl = ctrl_log(offset_ptr, len);
        bool sent = webusb_transfer(ctrl);
        if (sent) {
            last_log_send = time_us_32();
            webusb_ptr_out += len;
            if (webusb_ptr_out >= webusb_ptr_in) {
                webusb_ptr_in = 0;
                webusb_ptr_out = 0;
            }
        }
    }
    return true;
}

// Queue data to be sent (flushed) to the app later.
void webusb_write(char *msg) {
    uint16_t len = strlen(msg);
    // If the buffer is full, ignore the latest messages.
    if (webusb_ptr_in + len >= WEBUSB_BUFFER_SIZE-64-1) {
        return;
    }
    // Add message to the buffer.
    memcpy(webusb_buffer + webusb_ptr_in, msg, len);
    webusb_ptr_in += len;
    // If the configuration is still running (still not in the main loop), and
    // the webusb connection has not been flagged as timed out, then force
    // flush directly.
    if (!logging_get_onloop()) {
        if (!webusb_timedout) {
            webusb_flush_force();
        }
    } else {
        webusb_timedout = false;
    }
}

void webusb_handle_status_get() {
    debug("WebUSB: Received status GET from app\n");
    webusb_pending_empty = true;
    webusb_pending_status_share = true;
}

void webusb_handle_status_set(uint8_t time[8]) {
    debug("WebUSB: Received status SET from app\n");
    // set_system_clock(*(uint64_t*)time);  // TODO: Backport from other branch.
}

void webusb_handle_proc(uint8_t proc) {
    if (proc == PROC_RESTART) power_restart();
    else if (proc == PROC_BOOTSEL) power_bootsel();
    else if (proc == PROC_CALIBRATE) config_calibrate();
    else if (proc == PROC_CALIBRATE_QUICK) config_calibrate_quick();
    else if (proc == PROC_RESET_FACTORY) config_reset_factory();
    else if (proc == PROC_RESET_CONFIG) config_reset_config();
    else if (proc == PROC_RESET_PROFILES) config_reset_profiles();
    else if (proc == PROC_GYRO_STREAM_START) webusb_set_gyro_stream(true);
    else if (proc == PROC_GYRO_STREAM_STOP) webusb_set_gyro_stream(false);
    else if (proc == PROC_GYRO_RECORD) webusb_gyro_record_toggle();
}

void webusb_handle_config_get(Ctrl_cfg_type key) {
    webusb_set_pending_config_share(key);
}

// Both indexes come straight off the wire, so they are checked before they are
// used to address the profile cache: the profile index has to name a profile
// and a layer this build stores, and the section index has to be inside the
// section table.
static bool webusb_section_addr_valid(uint8_t profileIndex, uint8_t sectionIndex) {
    if (!config_profile_index_valid(profileIndex)) {
        warn("WebUSB: Profile index %i out of range\n", profileIndex);
        return false;
    }
    if (sectionIndex >= CTRL_SECTIONS_LEN) {
        warn("WebUSB: Section index %i out of range\n", sectionIndex);
        return false;
    }
    return true;
}

void webusb_handle_section_get(uint8_t profile, uint8_t section) {
    if (!webusb_section_addr_valid(profile, section)) return;
    webusb_pending_profile_share = profile;
    webusb_pending_section_share = section;
}

void webusb_handle_section_set(uint8_t profileIndex, uint8_t sectionIndex, uint8_t section[58]) {
    debug("WebUSB: Handle profile SET %i %i\n", profileIndex, sectionIndex);
    if (!webusb_section_addr_valid(profileIndex, sectionIndex)) return;
    // Update profile in config. The index carries the layer in its high
    // nibble, so this addresses the right layer of the right profile.
    CtrlProfile *profile_cfg = config_profile_read(profileIndex);
    memcpy(&profile_cfg->sections[sectionIndex], section, sizeof(CtrlSection));
    // Update profile runtime.
    profile_load_runtime(profileIndex);
    config_profile_set_sync(profileIndex, false);
    // Send back data as confirmation.
    webusb_pending_profile_share = profileIndex;
    webusb_pending_section_share = sectionIndex;
}

// Handle incomming message.
void webusb_handle(Ctrl ctrl) {
    if (ctrl.message_type == PROC) webusb_handle_proc(ctrl.payload[0]);
    if (ctrl.message_type == STATUS_GET) webusb_handle_status_get();
    if (ctrl.message_type == STATUS_SET) webusb_handle_status_set(ctrl.payload);
    if (ctrl.message_type == CONFIG_GET) webusb_handle_config_get(ctrl.payload[0]);
    if (ctrl.message_type == CONFIG_SET) {
        webusb_set_pending_config_share(ctrl.payload[0]);  // Echo / confirmation.
        ctrl_config_set(
            ctrl.payload[0],  // Config index.
            ctrl.payload[1],  // Preset index.
            &ctrl.payload[2]  // Preset values. (Reference to sub-array).
        );
    }
    if (ctrl.message_type == SECTION_GET) {
        webusb_handle_section_get(ctrl.payload[0], ctrl.payload[1]);
    }
    if (ctrl.message_type == SECTION_SET) {
        webusb_handle_section_set(
            ctrl.payload[0],
            ctrl.payload[1],
            &ctrl.payload[2]
        );
    }
    if (ctrl.message_type == PASSTHROUGH_SET) {
        webusb_set_passthrough_stream(ctrl.payload[0]);
    }
    if (ctrl.message_type == STICK_MIX_PRESET_GET || ctrl.message_type == STICK_MIX_PRESET_SET) {
        uint8_t index = ctrl.payload[0];
        if (index >= STICK_MIX_PRESETS) {
            warn("WebUSB: Stick mix preset %i out of range\n", index);
        } else {
            if (ctrl.message_type == STICK_MIX_PRESET_SET) {
                config_set_stick_mix_preset(index, &ctrl.payload[1]);
            }
            // Share back, also as the SET confirmation.
            webusb_pending_stick_mix_preset_share = index + 1;
        }
    }
    if (ctrl.message_type == PROFILE_OVERWRITE) {
        int8_t indexFrom = (int8_t)ctrl.payload[1];
        bool valid = config_profile_index_valid(ctrl.payload[0]) && (
            // Negative sources are built-in default numbers, not slots.
            indexFrom < 0 || config_profile_index_valid(indexFrom)
        );
        if (valid) config_profile_overwrite(ctrl.payload[0], indexFrom);
        else warn("WebUSB: Profile overwrite %i -> %i out of range\n",
            indexFrom, ctrl.payload[0]);
    }
}

void webusb_read() {
    // Parse data coming from the app.
    if (!tud_ready() || usbd_edpt_busy(0, ADDR_WEBUSB_OUT)) return;
    // Using static to ensure the variable lives long enough in memory to be
    // referenced by the transfer underlying mechanisms.
    static Ctrl ctrl;
    usbd_edpt_claim(0, ADDR_WEBUSB_OUT);
    usbd_edpt_xfer(0, ADDR_WEBUSB_OUT, (uint8_t*)&ctrl, 64);
    usbd_edpt_release(0, ADDR_WEBUSB_OUT);
    // Wireless switch.
    if (ctrl.protocol_flags == CTRL_FLAG_WIRELESS) {
        // Redirect to wireless controller.
        wireless_send_webusb(ctrl);
    } else {
        // Handle locally.
        webusb_handle(ctrl);
    }
}

// Takes the config index to share (was bool, which collapsed every index to
// 1 = PROTOCOL, so controller-side tuning echoed the wrong config).
void webusb_set_pending_config_share(uint8_t index) {
    // Zero is not a config key; indexes come off the wire, so bound them.
    if (index == 0 || index >= 32) return;
    webusb_pending_config_shares |= (1u << index);
}

// Gyro data stream for the local web tool (tools/ctrl-local).
// Samples are batched into a packet and sent directly (best effort, dropped
// if the endpoint is busy) so they never clog the log/share flush queue.
// Packet payload: uint32 timestamp (us, at first sample), uint8 sample count,
// then per sample: uint16 speed (dps x10), uint8 curve multiplier (x10),
// int16 out x (x100), int16 out y (x100). All little-endian.
#define GYRO_STREAM_SAMPLE_SIZE 7
#define GYRO_STREAM_MAX_SAMPLES 7
static bool gyro_stream_enabled = false;
static Ctrl gyro_stream_ctrl;
static uint8_t gyro_stream_samples = 0;

void webusb_set_gyro_stream(bool enabled) {
    gyro_stream_enabled = enabled;
    gyro_stream_samples = 0;
    gyro_record_deadline = 0;
    info("WebUSB: Gyro stream %s\n", enabled ? "started" : "stopped");
}

// Timed gyro recording, bindable to a button (PROC_GYRO_RECORD): streams gyro
// samples like PROC_GYRO_STREAM_START, but auto-stops after
// GYRO_RECORD_SECONDS (or when triggered again), and brackets the session
// with start/stop marker packets so the app can capture it unattended.
void webusb_gyro_record_toggle() {
    if (gyro_stream_enabled) {
        // Send out samples still batched, so the recording is complete.
        if (gyro_stream_samples > 0) {
            gyro_stream_ctrl.payload[4] = gyro_stream_samples;
            gyro_stream_ctrl.len = 5 + (gyro_stream_samples * GYRO_STREAM_SAMPLE_SIZE);
            webusb_transfer(gyro_stream_ctrl);
        }
        webusb_set_gyro_stream(false);
        webusb_pending_gyro_record_marker = GYRO_RECORD_MARKER_STOP;
    } else {
        webusb_set_gyro_stream(true);
        gyro_record_deadline = time_us_32() + (GYRO_RECORD_SECONDS * 1000000);
        if (gyro_record_deadline == 0) gyro_record_deadline = 1;  // Avoid the sentinel.
        webusb_pending_gyro_record_marker = GYRO_RECORD_MARKER_START;
    }
}

void webusb_stream_gyro(float speed_dps, float accel_mult, double out_x, double out_y) {
    if (!gyro_stream_enabled) return;
    if (gyro_stream_samples == 0) {
        gyro_stream_ctrl = (Ctrl){
            .protocol_flags = CTRL_FLAG_NONE,
            .device_id = ALPAKKA,
            .message_type = GYRO_STREAM,
        };
        uint32_t now = time_us_32();
        memcpy(gyro_stream_ctrl.payload, &now, 4);
    }
    uint8_t *sample = (
        gyro_stream_ctrl.payload + 5 +
        (gyro_stream_samples * GYRO_STREAM_SAMPLE_SIZE)
    );
    uint16_t speed = constrain(speed_dps * 10, 0, 65535);
    int16_t x = constrain(out_x * 100, -32767, 32767);
    int16_t y = constrain(out_y * 100, -32767, 32767);
    memcpy(sample, &speed, 2);
    sample[2] = constrain(accel_mult * 10, 0, 255);
    memcpy(sample + 3, &x, 2);
    memcpy(sample + 5, &y, 2);
    gyro_stream_samples++;
    if (gyro_stream_samples >= GYRO_STREAM_MAX_SAMPLES) {
        gyro_stream_ctrl.payload[4] = gyro_stream_samples;
        gyro_stream_ctrl.len = 5 + (gyro_stream_samples * GYRO_STREAM_SAMPLE_SIZE);
        webusb_transfer(gyro_stream_ctrl);
        gyro_stream_samples = 0;
    }
}

// Live snapshot of an external passthrough gamepad (e.g. Tegenaria) and how
// it currently resolves onto the active profile's virtual button/stick
// state, for the app's passthrough tester page. Enabled/disabled with
// PASSTHROUGH_SET -- unlike the gyro stream this has no on-controller use,
// so it is not bindable to a physical button. Sent directly (best effort,
// dropped if the endpoint is busy); no batching, since only the latest live
// state matters here. Throttled to PASSTHROUGH_STREAM_INTERVAL_US instead of
// firing every report tick (up to 1000Hz): a browser's WebUSB stack and JS
// event loop can't sustain that, and pushing it anyway saturated the link
// badly enough to disrupt the rest of the WebUSB session (observed on
// hardware: repeated reconnects and unrelated config traffic replaying).
// 60Hz is still smooth for a live UI and cuts the packet rate ~16x.
#define PASSTHROUGH_STREAM_INTERVAL_US 16667
// Packet payload: 12 bytes, the raw passthrough_input_t verbatim (see
// passthrough.h) -- the "input" half -- followed by the "output" half, 11
// bytes: uint16 output buttons 1, uint8 output buttons 2, then int16 output
// thumbstick lx/ly/rx/ry (same +-32767 scale as the input axes), then 1 more
// byte of extra (modded) button state, not part of either half since these
// switches are not driven by the passthrough gamepad. All little-endian.
//
// Output buttons 1 mirrors passthrough_input_t.bits' first 16 bits
// bit-for-bit (dpad_up/down/left/right, start, back, l3, r3, l1, r1, guide,
// share, a, b, x, y), except bit 10 (guide) is always 0: the passthrough
// guide press does not set a per-profile virtual_press field, it calls
// profile_set_home_virtual_press() directly (see passthrough_report()).
// Output buttons 2 mirrors the vendor byte's first 4 bits (mode, capture,
// paddle_l, paddle_r), with bits 4-6 repurposed: bits 4-5 are l2/r2 (unused
// in the input byte), bit 6 is Home -- not a per-profile virtual_press field
// like the rest (see profile_set_home_virtual_press(), above), read
// separately via profile_get_home_active() instead of off `profile`. Bit 1
// (capture) duplicates output buttons 1's bit 11 (share): passthrough_report()
// ORs capture and share into the same select_2 field before it reaches the
// profile, so they cannot be told apart downstream of that point.
//
// Extra buttons byte (Alpakka Lite only, 0 elsewhere): bit i = physical
// hardware state of extra switch i (EL4,EL3,EL2,EL1,ER3,ER2,ER1 -- see
// profile_get_extra_buttons_physical() in profile.c), bit 7 unused. This is
// the raw switch state regardless of its configured mode, so it stays
// meaningful even when a switch is left in "inherit" mode and driven only
// through the stock section above.
//
// Rotary steps (int16, last 2 bytes): running count of scroll wheel steps
// decoded by rotary.c (+1 up, -1 down), wrapping. A
// counter rather than a per-packet delta so steps between the throttled
// packets are not lost; the app diffs consecutive values. Not passthrough
// related either -- tester page convenience, like the extra buttons byte.
//
// Rotary diagnostics (5 bytes, see rotary_get_diagnostics): live raw and
// debounced A/B pin levels plus per-pin change counters, so the tester can
// show what the encoder physically does per notch.
static bool passthrough_stream_enabled = false;

void webusb_set_passthrough_stream(bool enabled) {
    passthrough_stream_enabled = enabled;
    info("WebUSB: Passthrough stream %s\n", enabled ? "started" : "stopped");
}

void webusb_stream_passthrough(passthrough_input_t input, Profile *profile) {
    if (!passthrough_stream_enabled) return;
    static uint32_t last_send = 0;
    uint32_t now = time_us_32();
    if ((int32_t)(now - last_send) < PASSTHROUGH_STREAM_INTERVAL_US) return;
    last_send = now;
    Ctrl ctrl = {
        .protocol_flags = CTRL_FLAG_NONE,
        .device_id = ALPAKKA,
        .message_type = PASSTHROUGH_STREAM,
        .len = 31,
    };
    memcpy(ctrl.payload, &input, sizeof(passthrough_input_t));
    uint16_t out_btns_1 =
        ((uint16_t)profile->dpad_up.virtual_press    << 0)  |
        ((uint16_t)profile->dpad_down.virtual_press  << 1)  |
        ((uint16_t)profile->dpad_left.virtual_press  << 2)  |
        ((uint16_t)profile->dpad_right.virtual_press << 3)  |
        ((uint16_t)profile->start_1.virtual_press    << 4)  |
        ((uint16_t)profile->select_1.virtual_press   << 5)  |
        ((uint16_t)profile->left_thumbstick.push.virtual_press  << 6) |
        ((uint16_t)profile->right_thumbstick.push.virtual_press << 7) |
        ((uint16_t)profile->l1.virtual_press         << 8)  |
        ((uint16_t)profile->r1.virtual_press         << 9)  |
        // Bit 10 (guide): see comment above -- left 0.
        ((uint16_t)profile->select_2.virtual_press   << 11) |
        ((uint16_t)profile->a.virtual_press          << 12) |
        ((uint16_t)profile->b.virtual_press          << 13) |
        ((uint16_t)profile->x.virtual_press           << 14) |
        ((uint16_t)profile->y.virtual_press           << 15);
    uint8_t out_btns_2 =
        (profile->start_2.virtual_press  << 0) |
        (profile->select_2.virtual_press << 1) |  // Duplicate, see comment above.
        (profile->l4.virtual_press       << 2) |
        (profile->r4.virtual_press       << 3) |
        (profile->l2.virtual_press       << 4) |
        (profile->r2.virtual_press       << 5) |
        // Home isn't a per-profile virtual_press field (see the guide
        // comment above), so it's read separately here instead of off
        // `profile`.
        (profile_get_home_active()       << 6);
    memcpy(ctrl.payload + 12, &out_btns_1, 2);
    ctrl.payload[14] = out_btns_2;
    int16_t lx = constrain(profile->left_thumbstick.virtual_x  * 32767, -32767, 32767);
    int16_t ly = constrain(profile->left_thumbstick.virtual_y  * 32767, -32767, 32767);
    int16_t rx = constrain(profile->right_thumbstick.virtual_x * 32767, -32767, 32767);
    int16_t ry = constrain(profile->right_thumbstick.virtual_y * 32767, -32767, 32767);
    memcpy(ctrl.payload + 15, &lx, 2);
    memcpy(ctrl.payload + 17, &ly, 2);
    memcpy(ctrl.payload + 19, &rx, 2);
    memcpy(ctrl.payload + 21, &ry, 2);
    ctrl.payload[23] = profile_get_extra_buttons_physical();
    int16_t rotary_steps = rotary_get_steps();
    memcpy(ctrl.payload + 24, &rotary_steps, 2);
    rotary_get_diagnostics(ctrl.payload + 26);
    webusb_transfer(ctrl);
}
