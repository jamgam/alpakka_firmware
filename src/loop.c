// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <pico/stdlib.h>
#include <pico/time.h>
#include <tusb.h>
#include <device/dcd.h>
#include <hardware/structs/usb.h>
#if PICO_RP2350
    #include <hardware/structs/qmi.h>
#endif
#include "loop.h"
#include "config.h"
#include "wireless.h"
#include "esp.h"
#include "led.h"
#include "bus.h"
#include "profile.h"
#include "touch.h"
#include "imu.h"
#include "hid.h"
#include "uart.h"
#include "logging.h"
#include "version.h"
#include "common.h"
#include "pin.h"
#include "power.h"
#include "webusb.h"
#if defined DEVICE_ALPAKKA_LITE
    #include "passthrough.h"
#endif

static DeviceMode device_mode = WIRED;
static bool battery_low = false;
static uint64_t system_clock = 0;

// USB frame lock. The host collects a report once per USB frame (1 ms at Full
// Speed). A free-running tick drifts against the host's frames, so a report
// waits anywhere from 0 to 1 ms to be collected, and when two ticks land in
// the same frame the second finds the endpoint busy and its movement goes out
// with the next report. Locked, each tick starts a fixed lead before the next
// frame start, so its report is armed just before every frame.
static volatile uint32_t sof_us = 0;  // Last start-of-frame, from the USB IRQ.
static bool sof_lock = false;
static uint32_t sof_lead_us = SOF_LEAD_MAX_US;
// Section end timestamps of the current tick, for the per-section maximums
// in the USB stats line (to find what delays the report).
static uint32_t mark_sync = 0;
static uint32_t mark_passthrough = 0;
static uint32_t mark_profile = 0;
// Profile section times of the current tick (summed, a section can run more
// than once) and their maximums over the current second.
static uint32_t timing_tick[LOOP_T_COUNT] = {0};
static uint32_t timing_max[LOOP_T_COUNT] = {0};
// Whole tick (task start to end) maximum and sum over the current second,
// and ticks that ended past the next tick's deadline.
static uint32_t tick_max = 0;
static uint64_t tick_sum = 0;
static uint16_t tick_overruns = 0;
// Start of the current stats window (CFG_TICK_FREQUENCY ticks), to tell the
// rate the loop really ran at when ticks overrun.
static uint32_t window_start = 0;

void loop_timing_add(LoopTiming section, uint32_t us) {
    timing_tick[section] += us;
}

DeviceMode loop_get_device_mode() {
    return device_mode;
}

void loop_set_battery_low(bool state) {
    battery_low = state;
}

uint64_t has_system_clock() {
    return !!system_clock;
}

uint64_t get_system_clock() {
    return system_clock + (time_us_64() / 1000);
}

void set_system_clock(uint64_t time) {
    system_clock = time - (time_us_32() / 1000);
    info("LOOP: System_clock=%llu\n", system_clock);
}

void wait_for_system_clock() {
    info("Waiting for system clock\n");
    while (!has_system_clock()) {
        tud_task();
        if (tud_ready()) {
            webusb_read();
            webusb_flush();
        }
        sleep_ms(1);
    }
}

// Called from the USB interrupt via the XInput class driver (xinput.c).
void __not_in_flash_func(loop_usb_sof)(uint8_t rhport, uint32_t frame_count) {
    sof_us = time_us_32();
}

void loop_set_sof_lock(bool enabled) {
    info("LOOP: USB frame lock=%i\n", enabled);
    sof_lock = enabled;
}

// Keep the SOF interrupt enabled, checked every tick since TinyUSB disables
// it when the host reconfigures the device. Enabled whether or not the lock
// is on, so the stats compare both modes. No SOF consumer is registered with
// usbd, so SOF events are not queued for tud_task.
static void sof_keep_enabled() {
    if (!(usb_hw->inte & USB_INTS_DEV_SOF_BITS)) dcd_sof_enable(0, true);
}

// Next tick start when locked: the lead before a frame start, and at least
// half a frame after this tick started so no frame gets two ticks. False when
// not locked or without recent frames (unplugged, suspended), then the regular
// schedule applies.
static bool sof_deadline(uint32_t start, absolute_time_t *deadline) {
    if (CFG_TICK_INTERVAL_IN_US != USB_FRAME_US) return false;
    if (!sof_lock || device_mode != WIRED) return false;
    uint32_t sof = sof_us;
    uint32_t now = time_us_32();
    if (now - sof > 2 * USB_FRAME_US) return false;
    uint32_t slot = sof + USB_FRAME_US - sof_lead_us;
    while ((int32_t)(slot - (start + USB_FRAME_US / 2)) < 0) slot += USB_FRAME_US;
    int32_t wait = (int32_t)(slot - now);
    *deadline = delayed_by_us(get_absolute_time(), wait > 0 ? wait : 0);
    return true;
}

// Per tick: track when the report was armed relative to the frames, adapt the
// lead to the slowest tick-to-arm time (raised at once, lowered to the last
// second's slowest at the end of each second), and log once per
// second with LOG_USB. "before frame" is how long the armed report waited for
// the next frame start: steady and small when locked, spread over 0-1000 us
// when free-running. "busy" counts ticks whose report had to wait a tick.
static void sof_stats(uint32_t start) {
    static uint16_t ticks = 0;
    static uint16_t armed = 0;
    static uint16_t busy = 0;
    static int16_t busy_first = -1;  // Tick of the second with the first busy.
    static uint32_t arm_max = 0;
    static uint32_t wait_min = USB_FRAME_US;
    static uint32_t wait_max = 0;
    static uint32_t sync_max = 0;
    static uint32_t passthrough_max = 0;
    static uint32_t profile_max = 0;
    static uint32_t hid_max = 0;
    uint32_t arm = hid_get_wired_arm_us();
    sync_max = max(sync_max, mark_sync - start);
    passthrough_max = max(passthrough_max, mark_passthrough - mark_sync);
    profile_max = max(profile_max, mark_profile - mark_passthrough);
    for (uint8_t s = 0; s < LOOP_T_COUNT; s++) {
        timing_max[s] = max(timing_max[s], timing_tick[s]);
        timing_tick[s] = 0;
    }
    uint32_t sof = sof_us;
    // Frame the report was armed in (the SOF may have come after it).
    if ((int32_t)(sof - arm) > 0) sof -= USB_FRAME_US;
    if ((int32_t)(arm - start) >= 0 && (arm - sof) < 2 * USB_FRAME_US) {
        uint32_t wait = USB_FRAME_US - ((arm - sof) % USB_FRAME_US);
        if (wait < wait_min) wait_min = wait;
        if (wait > wait_max) wait_max = wait;
        if (arm - start > arm_max) arm_max = arm - start;
        // Raise the lead right away when a tick runs long (eg the gyro gets
        // engaged), lower it only at the end of the second.
        if (arm - start + SOF_LEAD_MARGIN_US > sof_lead_us) {
            sof_lead_us = min(arm - start + SOF_LEAD_MARGIN_US, SOF_LEAD_MAX_US);
        }
        hid_max = max(hid_max, arm - mark_profile);
        armed++;
    }
    if (hid_get_wired_busy()) {
        if (busy == 0) busy_first = ticks;
        busy++;
    }
    ticks++;
    if (ticks < CFG_TICK_FREQUENCY) return;
    if (armed) {
        sof_lead_us = constrain(arm_max + SOF_LEAD_MARGIN_US, SOF_LEAD_MIN_US, SOF_LEAD_MAX_US);
    }
    if (logging_has_mask(LOG_USB)) {
        sof = sof_us;
        bool locked = sof_lock && (time_us_32() - sof) < 2 * USB_FRAME_US;
        info(
"USB: frame lock=%i lead=%lu reports=%u busy=%u (first at tick %i) before frame=%lu-%lu us, tick-to-arm max=%lu us "
            "(sync=%lu passthrough=%lu profile=%lu hid=%lu)\n",
            locked,
            sof_lead_us,
            armed,
            busy,
            busy_first,
            armed ? wait_min : 0,
            wait_max,
            arm_max,
            sync_max,
            passthrough_max,
            profile_max,
            hid_max
        );
        // Separate line: info() truncates at 255 characters.
        uint32_t window_us = time_us_32() - window_start;
        info(
            "LOOP: buttons=%lu sticks=%lu gyro=%lu touch=%lu imu_read=%lu | "
            "tick %u Hz (ran %lu Hz): avg=%lu max=%lu us overruns=%u\n",
            timing_max[LOOP_T_BUTTONS],
            timing_max[LOOP_T_STICKS],
            timing_max[LOOP_T_GYRO],
            timing_max[LOOP_T_TOUCH],
            timing_max[LOOP_T_IMU],
            (unsigned)CFG_TICK_FREQUENCY,
            window_us ? (uint32_t)((uint64_t)ticks * 1000000 / window_us) : 0,
            (uint32_t)(tick_sum / ticks),
            tick_max,
            tick_overruns
        );
    }
    window_start = time_us_32();
    for (uint8_t s = 0; s < LOOP_T_COUNT; s++) timing_max[s] = 0;
    tick_max = 0;
    tick_sum = 0;
    tick_overruns = 0;
    ticks = armed = busy = 0;
    busy_first = -1;
    arm_max = wait_max = 0;
    sync_max = passthrough_max = profile_max = hid_max = 0;
    wait_min = USB_FRAME_US;
}

static void title(char *label) {
    info("╔====================╗\n");
    info("║ Input Labs Oy.     ║\n");
    info("║ %s ║\n"         , label);
    info("╚====================╝\n");
    info("Firmware version: %s\n", VERSION);
    #if defined DEVICE_ALPAKKA_V0
        info("Compilation target: Alpakka v0\n");
    #elif defined DEVICE_ALPAKKA_V1
        info("Compilation target: Alpakka v1\n");
    #elif defined DEVICE_ALPAKKA_LITE
        info("Compilation target: Alpakka Lite\n");
    #elif defined DEVICE_DONGLE
        info("Compilation target: Dongle\n");
    #elif defined DEVICE_LLAMA
        info("Compilation target: LLAMA\n");
    #endif
}

static void set_wired() {
    info("LOOP: Wired\n");
    if (device_mode != WIRED) power_restart();
    device_mode = WIRED;
}

static void set_wireless() {
    #ifdef DEVICE_HAS_MARMOTA
        info("LOOP: Wireless\n");
        device_mode = WIRELESS;
        // Show the animation for a fixed time (in lack of a proper pairing system).
        led_show_cycle2();
        sleep_ms(FAKE_PAIR_TIME_MS);
        led_show();
        // Prepare UART.
        wireless_set_uart_data_mode(true);
    #endif
}

static void set_inactive() {
    info("LOOP: Inactive\n");
    device_mode = INACTIVE;
    led_board_set(false);
    esp_enable(false);
}

static void board_led() {
    #ifdef DEVICE_ALPAKKA_V1
        static uint8_t i = 0;
        static bool blink = false;
        i++;
        if (i == 100) {
            i = 0;
            if (!gpio_get(PIN_BATT_STAT_1)) {
                led_board_set(true);  // Led on indicates battery is charging.
            } else {
                if (battery_low) {
                    blink = !blink;
                    led_board_set(blink);  // Blinking led if battery is low.
                } else {
                    led_board_set(false);
                }
            }
        }
    #endif
}

#if PICO_RP2350
// The RP2350 bootrom tunes the QSPI flash timing for the nominal 150 MHz
// system clock. Slow the flash clock down and add rx sampling margin so XIP
// reads stay in spec at the overclocked DEVICE_SYS_CLOCK, otherwise reads
// (eg log format strings) get silently corrupted. Must run from RAM since it
// changes the timing of the flash the code is executed from.
static void __no_inline_not_in_flash_func(flash_timing_init)() {
    hw_write_masked(
        &qmi_hw->m[0].timing,
        (3 << QMI_M0_TIMING_CLKDIV_LSB) | (2 << QMI_M0_TIMING_RXDELAY_LSB),
        QMI_M0_TIMING_CLKDIV_BITS | QMI_M0_TIMING_RXDELAY_BITS
    );
}
#endif

void loop_controller_init() {
    #if PICO_RP2350
        flash_timing_init();  // Before overclocking.
    #endif
    set_sys_clock_khz(DEVICE_SYS_CLOCK , true);
    led_init();
    stdio_uart_init();
    stdio_init_all();
    logging_init();
    #if PICO_RP2350
        info("INIT: QMI flash timing=0x%08lx\n", (unsigned long)qmi_hw->m[0].timing);
    #endif
    title(LABEL_CONTROLLER);
    config_init();
    tusb_init();
    bool usb = usb_wait_for_init(USB_WAIT_FOR_INIT_MS);
    // wait_for_system_clock();
    bus_init();
    hid_init();
    thumbstick_init();
    touch_init();
    rotary_init();
    imu_init();
    profile_init();
    power_gpio_init();
    wireless_init();
    set_wired();
    if (!usb) {  // Variable out of the #if block so it is always used.
        #if defined DEVICE_ALPAKKA_V1
            set_wireless();
        #endif
    }
    #if defined DEVICE_ALPAKKA_LITE
        passthrough_start();
    #endif
    loop_run();
}

void loop_dongle_init() {
    led_init();
    stdio_uart_init();
    stdio_init_all();
    logging_init();
    title(LABEL_DONGLE);
    config_init();
    tusb_init();
    usb_wait_for_init(-1);  // Negative number = no timeout.
    // wait_for_system_clock();
    // bus_init();
    hid_init();
    wireless_init();
    set_wireless();  // Dongle is always in wireless mode.
    led_board_set(true);
    loop_run();
}

void loop_controller_task() {
    // Write flash if needed.
    config_sync();
    mark_sync = time_us_32();
    // Gather values for input sources.
    #ifdef DEVICE_ALPAKKA_LITE
        passthrough_report();
    #endif
    mark_passthrough = time_us_32();
    profile_report_active();
    mark_profile = time_us_32();
    // Report to the correct channel.
    if (device_mode == WIRED) {
        static uint64_t last_report_ts = 0;
        uint64_t now = time_us_64();
        // Report to USB.
        sof_keep_enabled();
        bool reported = hid_report_wired();
        if (reported) {
            last_report_ts = now;
        } else {
            // If report fails repeatedly.
            if (last_report_ts && (now - last_report_ts) > REPORT_TIMEOUT_US) {
                #if defined DEVICE_ALPAKKA_V0
                    info("Dormant mode requested by loop task (no usb data)\n");
                    power_dormant();  // In v0, go sleep.
                #elif defined DEVICE_ALPAKKA_V1
                    set_wireless();  // In v1, go wireless.
                #endif
            }
        }
    }
    if (device_mode == WIRELESS) {
        wireless_controller_task();
        // Switch to wired if USB is connected (check once per second).
        static uint16_t i = 0;
        i++;
        if ((!(i % CFG_TICK_FREQUENCY)) && usb_is_connected()) set_wired();
    }
    // Listen to UART commands.
    uart_listen_serial();
    // Update state of board LED.
    board_led();
}

void loop_dongle_task() {
    static uint32_t last = 0;
    uint32_t now = time_us_32();
    if (device_mode == WIRELESS) {
        config_sync();
        wireless_dongle_task();
        tud_task();
        if (tud_ready()) {
            webusb_read();
            webusb_flush();
        }
        uart_listen_serial();
        if (now > (last + USB_DONGLE_CHECK_US)) {
            last = time_us_32();
            if (!usb_is_connected()) set_inactive();
        }
    }
    if (device_mode == INACTIVE) {
        if (now > (last + USB_DONGLE_CHECK_US)) {
            last = time_us_32();
            if (usb_is_connected()) power_restart();
        }
    }
}

void loop_llama_init() {
    stdio_uart_init();
    stdio_init_all();
    wireless_init();
    led_init();
    esp_flash();
}

void loop_run() {
    info("LOOP: Main loop start\n");
    uint16_t i = 0;
    logging_set_onloop(true);
    sof_lock = config_get_usb_sof_lock();
    // Absolute tick schedule, so per-tick overhead does not accumulate and
    // the loop (and USB reports) run at a true CFG_TICK_FREQUENCY rate.
    absolute_time_t deadline = get_absolute_time();
    while (true) {
        i++;
        // Start timer.
        uint32_t start = time_us_32();
        // Task.
        #if defined DEVICE_IS_ALPAKKA
            loop_controller_task();
        #endif
        #ifdef DEVICE_DONGLE
            loop_dongle_task();
        #endif
        // Calculate used time.
        uint32_t used = time_us_32() - start;
        tick_max = max(tick_max, used);
        tick_sum += used;
        #if defined DEVICE_IS_ALPAKKA
            if (device_mode == WIRED) sof_stats(start);
        #endif
        // Timing stats.
        if (logging_get_level() >= LOG_DEBUG) {
            static float average = 0;
            static float max = 0;
            average += used;
            if (used > max) max = used;
            if (!(i % CFG_TICK_FREQUENCY)) {
                info("Loop: avg=%.0f max=%.0f\n", average/CFG_TICK_FREQUENCY, max);
                average = max = 0;
            }
        }
        // Idling control.
        if (!sof_deadline(start, &deadline)) {
            deadline = delayed_by_us(deadline, CFG_TICK_INTERVAL_IN_US);
        }
        if (!time_reached(deadline)) sleep_until(deadline);
        else {
            tick_overruns++;
            // Deadline missed: rush the next ticks to catch up, unless the
            // stall was too long (eg calibration), then restart the schedule.
            if (absolute_time_diff_us(deadline, get_absolute_time()) > 2 * CFG_TICK_INTERVAL_IN_US) {
                deadline = get_absolute_time();
            }
            sleep_us(0);  // Allow IRQ to take over even if the controller is overwhelmed.
        };
    }
}
