// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <hardware/clocks.h>

#define LABEL_CONTROLLER "Alpakka controller"
#define LABEL_DONGLE     "Wireless dongle   "
#define USB_WAIT_FOR_INIT_MS 1000  // 1 second.
#define USB_DONGLE_CHECK_US 2000000  // 2 seconds.

#if defined DEVICE_ALPAKKA_V1
    #define REPORT_TIMEOUT_US 500000  // 0.5 seconds.
#else
    #define REPORT_TIMEOUT_US 10000000  // 10 seconds.
#endif

#if defined DEVICE_ALPAKKA_LITE
    #define DEVICE_SYS_CLOCK  204000
#else
    #define DEVICE_SYS_CLOCK  125000
#endif

// USB frame lock (config usb_sof_lock): Full Speed frames are 1 ms, so the
// lock needs a 1000 Hz tick. The lead (how long before the next frame start a
// tick begins) adapts to cover the time a tick takes to arm its report.
#define USB_FRAME_US 1000
#define SOF_LEAD_MARGIN_US 100
#define SOF_LEAD_MIN_US 150
#define SOF_LEAD_MAX_US 800

typedef enum {
    WIRED,
    WIRELESS,
    INACTIVE,
} DeviceMode;

uint64_t has_system_clock();
uint64_t get_system_clock();
void set_system_clock(uint64_t time);

DeviceMode loop_get_device_mode();
void loop_set_battery_low(bool state);

void loop_controller_init();
void loop_dongle_init();
void loop_llama_init();
void loop_run();
void loop_usb_sof(uint8_t rhport, uint32_t frame_count);
void loop_set_sof_lock(bool enabled);

// Sections of the profile part of a tick, timed for the LOG_USB stats line.
// Touch and IMU are inside gyro (the gyro engage check and the gyro read).
typedef enum {
    LOOP_T_BUTTONS,
    LOOP_T_STICKS,
    LOOP_T_GYRO,
    LOOP_T_TOUCH,
    LOOP_T_IMU,
    LOOP_T_COUNT,
} LoopTiming;

void loop_timing_add(LoopTiming section, uint32_t us);
