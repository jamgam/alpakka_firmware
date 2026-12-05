// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

/*
The touch logic determines if the touch surface is considered engaged (being
touched) or disengaged (not being touched).

The external interface and main function for this feature is "touch_status()",
which returns either true or false (engaged or not) and it is usually called
from the profile(s) layer.

To determine if the surface is touched, the circuit arrangement is composed by
three main elements:
- A GPIO used as pull up or pull down, driving the circuit.
- A GPIO used as input, reading the if the circuit is up (3.3v) or down (GND).
- A "monopole capacitor" consisting in the trace, the touch surface, and
  optionally the body of the user, so the total parasitic capacitance can be
  measured.

The system measures how long it takes for the circuit to change state, so how
many microseconds passed from the moment the first GPIO was set as pull up/down
to the moment it was confirmed by the other GPIO the circuit was effectively
driven up/down.

The more parasitic capacitance the circuit has, the slower this process is,
therefore when the user touch the surface, their whole body capacitance makes
the measurement result to increase significantly, and can be determined as
touched.

The surface is considered touched if the measurement (in microseconds) is bigger
than the defined threshold (also in microseconds). If the measurement reaches
the defined timeout, the surface is also considered touched.

There are 2 modes of operation:
- Fixed: The threshold is a fixed number of microseconds defined by
  the controller configuration (touch sensitivity preset).
- Dynamic (automatic): The threshold changes dynamically based on recursive
  self-assessment of the system, with a relatively simple logic / algorithm.
*/

#include <stdio.h>
#include <math.h>
#include <pico/stdlib.h>
#include "config.h"
#include "touch.h"
#include "loop.h"
#include "pin.h"
#include "common.h"
#include "logging.h"
#ifdef TOUCH_PIO
    #include <hardware/clocks.h>
    #include <hardware/pio.h>
    #include "touch.pio.h"
#endif

uint8_t polarity_mode = 0;
int8_t sens_from_config = 0;
float baseline = 0;

#ifdef TOUCH_PIO
// Background measurement (touch.pio): when running, touch_status() averages
// the samples queued since the previous call instead of busy-waiting on the
// pins (touch_get_elapsed_multisample), which took most of a tick.
static bool pio_running = false;
static PIO touch_pio = TOUCH_PIO;
static uint touch_sm = 0;
static float cycles_per_us = 1;

// The program always settles high and times the fall: the other polarity
// inverts both pins at the pad.
static void touch_pio_apply_polarity() {
    bool invert = !polarity_mode;
    gpio_set_outover(PIN_TOUCH_OUT, invert ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
    gpio_set_inover(PIN_TOUCH_IN, invert ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL);
}

static void touch_pio_start() {
    touch_sm = pio_claim_unused_sm(touch_pio, true);
    uint offset = pio_add_program(touch_pio, &touch_program);
    pio_sm_config c = touch_program_get_default_config(offset);
    sm_config_set_set_pins(&c, PIN_TOUCH_OUT, 1);
    sm_config_set_in_pins(&c, PIN_TOUCH_IN);
    sm_config_set_jmp_pin(&c, PIN_TOUCH_IN);
    sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv(&c, 1);
    pio_gpio_init(touch_pio, PIN_TOUCH_OUT);
    pio_sm_set_consecutive_pindirs(touch_pio, touch_sm, PIN_TOUCH_OUT, 1, true);
    touch_pio_apply_polarity();
    pio_sm_init(touch_pio, touch_sm, offset, &c);
    pio_sm_set_enabled(touch_pio, touch_sm, true);
    cycles_per_us = clock_get_hz(clk_sys) / 1000000.0;
    pio_running = true;
    info("  Touch: PIO measurement (pio%u sm%u)\n", pio_get_index(touch_pio), touch_sm);
}

// Average of the samples queued since the last call, in microseconds like
// touch_get_elapsed_multisample(). No samples means the pad did not settle or
// flip at all, read as a timeout like the CPU measurement does.
static float touch_pio_read() {
    float total = 0;
    uint32_t samples = 0;
    while (!pio_sm_is_rx_fifo_empty(touch_pio, touch_sm)) {
        uint32_t iterations = pio_sm_get(touch_pio, touch_sm);
        float us = (iterations * 2) / cycles_per_us;
        total += min(us, (float)TOUCH_TIMEOUT);
        samples++;
    }
    if (samples == 0) return TOUCH_TIMEOUT;
    return total / samples;
}
#endif

void touch_load_from_config() {
    // Load sensitivity presets.
    uint8_t preset = config_get_touch_sens_preset();
    sens_from_config = config_get_touch_sens_value(preset);
    // Load polarity.
    Config *config = config_read();
    polarity_mode = !config->touch_invert_polarity;
    #ifdef TOUCH_PIO
        if (pio_running) touch_pio_apply_polarity();
    #endif
    // Reset to initial baseline.
    baseline = TOUCH_AUTO_START_V1_GEN0;
    #ifdef DEVICE_ALPAKKA_V0
        baseline = (
            config_get_pcb_gen() == 0 ?
            TOUCH_AUTO_START_V0_GEN0 :
            TOUCH_AUTO_START_V0_GEN1
        );
    #endif
}

// Perform the time measurement (charge / discharge).
uint8_t touch_get_elapsed() {
    bool timedout = false;
    // Make sure it is settled.
    uint32_t timer_start = time_us_32();
    gpio_put(PIN_TOUCH_OUT, polarity_mode);
    while(gpio_get(PIN_TOUCH_IN) != polarity_mode) {
        if ((time_us_32() - timer_start) > TOUCH_TIMEOUT) {
            return TOUCH_TIMEOUT;
        }
    }
    // Request change and measure.
    uint32_t timer_settled = time_us_32();
    gpio_put(PIN_TOUCH_OUT, !polarity_mode);
    while(gpio_get(PIN_TOUCH_IN) == polarity_mode) {
        if ((time_us_32() - timer_start) > TOUCH_TIMEOUT) {
            timedout = true;
            break;
        }
    };
    // Request settle for next cycle.
    gpio_put(PIN_TOUCH_OUT, polarity_mode);
    // Calculate elapsed (ignore settling time).
    if (timedout) return TOUCH_TIMEOUT;
    else return time_us_32() - timer_settled;
}

// Take as many samples as possible within the available time (timeout).
// A sample often measures 0 us when the code runs fast (from RAM), so the
// sum alone could take hundreds of samples to reach the timeout, or never
// reach it: the sample count is 32-bit, and wall time is capped too.
float touch_get_elapsed_multisample() {
    uint32_t start = time_us_32();
    float total = 0;
    float expected_next = 0;
    uint32_t samples = 0;
    while (expected_next < TOUCH_TIMEOUT) {
        uint8_t elapsed = touch_get_elapsed();
        total += elapsed;
        expected_next = total + elapsed;
        samples++;
        if ((time_us_32() - start) >= TOUCH_MULTISAMPLE_MAX_US) break;
    }
    return total / samples;
}

float touch_get_threshold_ratio() {
    // When the touch sensitivity is negative it means the touch detection is
    // in "dynamic" mode.
    // When the controller is in wireless mode (working on battery) the return
    // path is much sorter and the timing is different; so the ratio has to be
    // adjusted when the mode changes from wired to wireless (and viceversa).
    if (loop_get_device_mode() == WIRED) {
        if (sens_from_config == -1) return TOUCH_AUTO_RATIO_WIRED_PRESET1;
        if (sens_from_config == -2) return TOUCH_AUTO_RATIO_WIRED_PRESET2;
        if (sens_from_config == -3) return TOUCH_AUTO_RATIO_WIRED_PRESET3;
    }
    if (loop_get_device_mode() == WIRELESS) {
        if (sens_from_config == -1) return TOUCH_AUTO_RATIO_WIRELESS_PRESET1;
        if (sens_from_config == -2) return TOUCH_AUTO_RATIO_WIRELESS_PRESET2;
        if (sens_from_config == -3) return TOUCH_AUTO_RATIO_WIRELESS_PRESET3;
    }
    return 0.0f;  // Prevent undefined behavior.
}

// Calculate dynamic threshold.
float touch_get_auto_threshold(float elapsed, float ratio) {
    // Calculate threshold based on current baseline and factor.
    float threshold = baseline * ratio;
    // Update baseline (with smoothing) if the surface is considered disengaged.
    bool engaged = elapsed >= threshold;
    if (!engaged) {
        baseline = smooth(baseline, elapsed, TOUCH_AUTO_SMOOTH);
    }
    // Return.
    return threshold;
}

// Determine if the surface is touched or not.
bool touch_status() {
    static bool engaged_prev = false;
    static uint32_t disengaged_last_ts = 0;
    static float elapsed_prev = 0;
    // Measure and smooth.
    #ifdef TOUCH_PIO
        float elapsed = pio_running ? touch_pio_read() : touch_get_elapsed_multisample();
    #else
        float elapsed = touch_get_elapsed_multisample();
    #endif
    float smoothed = (elapsed + elapsed_prev) / 2;
    elapsed_prev = elapsed;
    // Determine threshold.
    float threshold_ratio = touch_get_threshold_ratio();
    float threshold = (
        sens_from_config > 0 ?
        sens_from_config / 10.0 :
        touch_get_auto_threshold(smoothed, threshold_ratio)
    );
    // Determine if the surface is considered engaged.
    bool engaged = smoothed >= threshold;
    // Periodic debug log.
    if (logging_has_mask(LOG_TOUCH_SENS)) {
        static uint32_t log_last_ts = 0;
        if (time_us_32() > (log_last_ts + (TOUCH_DEBUG_FREQ * 1000))) {
            log_last_ts = time_us_32();
            float ratio = sens_from_config < 0 ? threshold_ratio : 0;
            info("e=%.1f t=%.1f r=%.2f\n", elapsed, threshold, ratio);
        }
    }
    // Debounce check (prioritize stay up to avoid microcuts).
    bool from_engaged_to_disengaged = !engaged && engaged_prev;
    if (from_engaged_to_disengaged) {
        bool debounce = (time_us_32() - disengaged_last_ts) < (TOUCH_DEBOUNCE * 1000);
        if (debounce) {
            return engaged_prev;
        }
    }
    if (!engaged) {
        disengaged_last_ts = time_us_32();
    }
    // Debug log triggered by state change.
    if (engaged != engaged_prev) {
        if (logging_has_mask(LOG_TOUCH_SENS)) {
            float ratio = sens_from_config < 0 ? threshold_ratio : 0;
            info("e=%.1f t=%.1f r=%.2f", elapsed, threshold, ratio);
            if (engaged) info(" TOUCH\n");
            else info(" LIFT\n");
        }
    }
    // Report.
    engaged_prev = engaged;
    return engaged;
}

// Probe timings and show them in the startup log.
void touch_log_probe() {
    uint8_t t0 = touch_get_elapsed();
    sleep_us(CFG_TICK_INTERVAL_IN_US);
    uint8_t t1 = touch_get_elapsed();
    sleep_us(CFG_TICK_INTERVAL_IN_US);
    uint8_t t2 = touch_get_elapsed();
    sleep_us(CFG_TICK_INTERVAL_IN_US);
    uint8_t t3 = touch_get_elapsed();
    info("  Touch readings: %ius %ius %ius %ius\n", t0, t1, t2, t3);
}

void touch_init() {
    info("INIT: Touch\n");
    gpio_init(PIN_TOUCH_OUT);
    gpio_set_dir(PIN_TOUCH_OUT, GPIO_OUT);
    gpio_init(PIN_TOUCH_IN);
    gpio_set_dir(PIN_TOUCH_IN, GPIO_IN);
    gpio_set_pulls(PIN_TOUCH_IN, false, false);
    touch_load_from_config();
    touch_log_probe();  // CPU measurement, before the PIO takes the out pin.
    #ifdef TOUCH_PIO
        touch_pio_start();
    #endif
}
