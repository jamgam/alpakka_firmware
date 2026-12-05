// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "button.h"
#include "config.h"
#include "gyro.h"
#include "common.h"
#include "hid.h"
#include "imu.h"
#include "logging.h"
#include "loop.h"
#include "pin.h"
#include "touch.h"
#include "vector.h"
#include "webusb.h"

float sensitivity_multiplier;

// Runtime X (yaw) inversion, active while a PROC_GYRO_INVERT_X bind is held.
// Lets the user keep tracking in the same direction by reversing the
// controller once they run out of range of motion. Cleared on profile reset
// in case the release is swallowed by a matrix reset.
static bool invert_x = false;

void gyro_invert_x_set(bool inverted) {
    invert_x = inverted;
}

// Decode one stick mix axis from its wire format. Percent values are scaled
// to a deflection in [-1,1] (clamped, since more would only saturate the
// stick); dps values are kept as they are.
GyroStickMixAxis gyro_stick_mix_axis_from_ctrl(CtrlGyroStickMixAxis ctrl) {
    GyroStickMixUnit unit = ctrl.unit == GYRO_STICK_MIX_DPS ?
        GYRO_STICK_MIX_DPS : GYRO_STICK_MIX_PERCENT;
    bool percent = unit == GYRO_STICK_MIX_PERCENT;
    float scale = CTRL_GYRO_STICK_MIX_FACTOR / (percent ? 100.0 : 1.0);
    float start = (int16_t)(ctrl.start[0] | (ctrl.start[1] << 8)) * scale;
    float end = (int16_t)(ctrl.end[0] | (ctrl.end[1] << 8)) * scale;
    uint16_t ramp_ms = ctrl.ramp_ms[0] | (ctrl.ramp_ms[1] << 8);
    return (GyroStickMixAxis){
        .unit = unit,
        .start = percent ? constrain(start, -1, 1) : start,
        .end = percent ? constrain(end, -1, 1) : end,
        .ramp_s = ramp_ms / 1000.0,
        .curve = ctrl.curve,
    };
}

// Active global stick mix preset (see CtrlStickMixPreset), replacing the
// profile's own stick mix axes, or -1 for the profile's own. Global rather
// than per Gyro, so it carries over profile layers; cleared on profile switch.
static int8_t stick_mix_preset = -1;
static GyroStickMixAxis stick_mix_preset_x;
static GyroStickMixAxis stick_mix_preset_y;

// Active preset (0-based), or -1 for the profile's own stick mix.
int8_t gyro_stick_mix_preset_get() {
    return stick_mix_preset;
}

void gyro_stick_mix_preset_reload() {
    if (stick_mix_preset < 0) return;
    CtrlStickMixPreset *preset = config_get_stick_mix_preset(stick_mix_preset);
    stick_mix_preset_x = gyro_stick_mix_axis_from_ctrl(preset->x);
    stick_mix_preset_y = gyro_stick_mix_axis_from_ctrl(preset->y);
}

// Select a preset (0-based). Not a toggle: selecting the active one again
// does nothing (nor restarts a ramp in progress). Only a profile switch goes
// back to the profile's own stick mix.
void gyro_stick_mix_preset_select(uint8_t index) {
    if (index >= STICK_MIX_PRESETS || stick_mix_preset == index) return;
    stick_mix_preset = index;
    gyro_stick_mix_preset_reload();
    info("Gyro: Stick mix preset %i\n", index + 1);
    webusb_set_pending_config_share(STICK_MIX_PRESET_ACTIVE);
}

void gyro_stick_mix_preset_clear() {
    if (stick_mix_preset < 0) return;
    info("Gyro: Stick mix preset off\n");
    stick_mix_preset = -1;
    webusb_set_pending_config_share(STICK_MIX_PRESET_ACTIVE);
}

// Gyro acceleration curve (speed-dependent sensitivity).
static bool accel_curve_enabled = false;
static float accel_curve_slow = 1;  // Multiplier at/below the slow threshold.
static float accel_curve_fast = 1;  // Multiplier at/above the fast threshold.
static float accel_curve_threshold_slow = 0;  // Raw gyro units.
static float accel_curve_threshold_fast = 0;  // Raw gyro units.

uint16_t world_init = 0;  // Up to CFG_ACCEL_CORRECTION_SMOOTH (400 at 8 kHz).
Vector world_top;
Vector world_fw;
Vector world_right;
Vector accel_smooth;

static float vector_dot_product(Vector a, Vector b) {
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

// Return the controller's gravity-derived up direction in body space. This is
// deliberately only used by the world/player incremental modes; local mode
// remains the exact direct-axis mapping it has always been.
static Vector gyro_read_up() {
    Vector accel = imu_read_accel();
    accel.x /= -BIT_14;
    accel.y /= -BIT_14;
    accel.z /= -BIT_14;
    // imu_read_accel() retains its historical accelerometer convention. Map
    // that convention into the calibrated gyro body axes (X=yaw, Y=pitch,
    // Z=roll) before using gravity to project gyro angular velocity.
    accel = (Vector){-accel.z, accel.x, accel.y};
    accel_smooth = vector_smooth(accel_smooth, accel, CFG_ACCEL_CORRECTION_SMOOTH);
    return vector_invert(vector_normalize(accel_smooth));
}

void gyro_update_sensitivity() {
    uint8_t preset = config_get_mouse_sens_preset();
    sensitivity_multiplier = config_get_mouse_sens_value(preset);
    accel_curve_enabled = config_get_gyro_accel_mode() > 0;
    accel_curve_slow = config_get_gyro_accel_value(0) / 10.0;
    accel_curve_fast = config_get_gyro_accel_value(1) / 10.0;
    // Thresholds are uint16 little-endian, dps x100.
    uint16_t tslow = config_get_gyro_accel_value(2) | (config_get_gyro_accel_value(3) << 8);
    uint16_t tfast = config_get_gyro_accel_value(4) | (config_get_gyro_accel_value(5) << 8);
    accel_curve_threshold_slow = (tslow / 100.0) * GYRO_RAW_PER_DPS;
    accel_curve_threshold_fast = (tfast / 100.0) * GYRO_RAW_PER_DPS;
}

// Sensitivity multiplier interpolated from the current angular speed (in raw
// gyro units): accel_curve_slow at/below the slow threshold, accel_curve_fast
// at/above the fast threshold, linear in-between.
float gyro_accel_curve(float speed) {
    if (!accel_curve_enabled) return 1;
    float t;
    if (accel_curve_threshold_fast <= accel_curve_threshold_slow) {
        // Degenerate thresholds: step function at the slow threshold.
        t = speed >= accel_curve_threshold_slow ? 1 : 0;
    } else {
        t = constrain(
            (speed - accel_curve_threshold_slow) /
            (accel_curve_threshold_fast - accel_curve_threshold_slow),
            0,
            1
        );
    }
    return accel_curve_slow + ((accel_curve_fast - accel_curve_slow) * t);
}

void gyro_accel_correction() {
    Vector accel = imu_read_accel();
    // Convert to inverted unit value.
    accel.x /= -BIT_14;
    accel.y /= -BIT_14;
    accel.z /= -BIT_14;
    // Get a smoothed gravity vector.
    accel_smooth = vector_smooth(accel_smooth, accel, CFG_ACCEL_CORRECTION_SMOOTH);
    if (world_init < CFG_ACCEL_CORRECTION_SMOOTH) {
        // It the world space orientation is not fully initialized.
        world_top = vector_normalize(vector_invert(accel_smooth));
        world_fw = vector_cross_product(world_top, (Vector){1, 0, 0});
        world_right = vector_cross_product(world_fw, world_top);
        world_init++;
    } else {
        // Correction.
        float rate_fw = (world_right.z - accel_smooth.x) * CFG_ACCEL_CORRECTION_RATE;
        float rate_r = (world_fw.z - accel_smooth.y) * CFG_ACCEL_CORRECTION_RATE;
        Vector4 correction_fw = quaternion(world_fw, rate_fw);
        Vector4 correction_r = quaternion(world_right, -rate_r);
        Vector4 correction = qmultiply(correction_fw, correction_r);
        world_top = qrotate(correction, world_top);
        world_right = qrotate(correction, world_right);
        world_fw = vector_cross_product(world_top, world_right);
    }
}

void gyro_absolute_output(float value, uint8_t *actions, bool *pressed) {
    for(uint8_t i=0; i<4; i++) {
        uint8_t action = actions[i];
        if (hid_is_gamepad_axis(action)) {
            value = fabs(value);
            if      (action == GAMEPAD_AXIS_LX)     hid_gamepad_axis(LX,  value);
            else if (action == GAMEPAD_AXIS_LY)     hid_gamepad_axis(LY,  value);
            else if (action == GAMEPAD_AXIS_LZ)     hid_gamepad_axis(LZ,  value);
            else if (action == GAMEPAD_AXIS_RX)     hid_gamepad_axis(RX,  value);
            else if (action == GAMEPAD_AXIS_RY)     hid_gamepad_axis(RY,  value);
            else if (action == GAMEPAD_AXIS_RZ)     hid_gamepad_axis(RZ,  value);
            else if (action == GAMEPAD_AXIS_LX_NEG) hid_gamepad_axis(LX, -value);
            else if (action == GAMEPAD_AXIS_LY_NEG) hid_gamepad_axis(LY, -value);
            else if (action == GAMEPAD_AXIS_LZ_NEG) hid_gamepad_axis(LZ, -value);
            else if (action == GAMEPAD_AXIS_RX_NEG) hid_gamepad_axis(RX, -value);
            else if (action == GAMEPAD_AXIS_RY_NEG) hid_gamepad_axis(RY, -value);
            else if (action == GAMEPAD_AXIS_RZ_NEG) hid_gamepad_axis(RZ, -value);
        } else {
            if (!(*pressed) && value >= 0.5) {
                hid_press(action);
                if (i==3) *pressed = true;
            }
            else if (*pressed && value < 0.5) {
                hid_release(action);
                if (i==3) *pressed = false;
            }
        }
    }
}

// Emit the mouse actions of one direction of an incremental gyro axis, from
// the per-tick mouse delta. The value is positive; the caller picks the
// positive or negative action set, and _NEG actions flip the sign.
void gyro_mouse_output(float value, uint8_t *actions) {
    for(uint8_t i=0; i<4; i++) {
        uint8_t action = actions[i];
        if      (action == MOUSE_X)     hid_mouse_move(value, 0);
        else if (action == MOUSE_Y)     hid_mouse_move(0, value);
        else if (action == MOUSE_X_NEG) hid_mouse_move(-value, 0);
        else if (action == MOUSE_Y_NEG) hid_mouse_move(0, -value);
    }
}

// Emit the gamepad axis actions of one direction of an incremental gyro axis,
// from a stick deflection in [0,1] (see gyro_stick_deflection). Picked apart
// from the mouse direction, since with angle catch-up the stick can keep
// turning one way after the controller has stopped or reversed.
void gyro_stick_output(float deflection, uint8_t *actions) {
    for(uint8_t i=0; i<4; i++) {
        uint8_t action = actions[i];
        if (hid_is_gamepad_axis(action)) {
            float d = constrain(deflection, 0, 1);
            if      (action == GAMEPAD_AXIS_LX)     hid_gamepad_axis(LX,  d);
            else if (action == GAMEPAD_AXIS_LY)     hid_gamepad_axis(LY,  d);
            else if (action == GAMEPAD_AXIS_LZ)     hid_gamepad_axis(LZ,  d);
            else if (action == GAMEPAD_AXIS_RX)     hid_gamepad_axis(RX,  d);
            else if (action == GAMEPAD_AXIS_RY)     hid_gamepad_axis(RY,  d);
            else if (action == GAMEPAD_AXIS_RZ)     hid_gamepad_axis(RZ,  d);
            else if (action == GAMEPAD_AXIS_LX_NEG) hid_gamepad_axis(LX, -d);
            else if (action == GAMEPAD_AXIS_LY_NEG) hid_gamepad_axis(LY, -d);
            else if (action == GAMEPAD_AXIS_LZ_NEG) hid_gamepad_axis(LZ, -d);
            else if (action == GAMEPAD_AXIS_RX_NEG) hid_gamepad_axis(RX, -d);
            else if (action == GAMEPAD_AXIS_RY_NEG) hid_gamepad_axis(RY, -d);
            else if (action == GAMEPAD_AXIS_RZ_NEG) hid_gamepad_axis(RZ, -d);
        }
    }
}

// Low-speed smoothing knee: below the threshold t, scales the output down so
// slow rotations (and gyro noise) translate into less mouse movement.
float hssnf(float t, float k, float x) {
    float a = x - (x * k);
    float b = 1 - (x * k * (1/t));
    return a / b;
}

// Apply the smoothing knee to a signed mouse delta, with the knee at t.
static float gyro_smoothing(float x, float t) {
    float k = 0.5;
    if      (x > 0 && x <  t) return  hssnf(t, k,  x);
    else if (x < 0 && x > -t) return -hssnf(t, k, -x);
    return x;
}

// Stick deflection for a gyro axis mapped to a gamepad axis: the angular speed
// as a fraction of the full-scale speed, scaled by the axis sens percent. This
// deliberately starts from the angular speed instead of the mouse delta, so
// the deflection does not depend on the mouse DPI preset or the tick rate.
static float gyro_stick_deflection(float gyro_raw, float stick_sens) {
    float dps = gyro_raw / GYRO_RAW_PER_DPS;
    return (dps / CFG_GYRO_STICK_FULL_SCALE_DPS) * stick_sens;
}

// Soft rest threshold for gyro-to-stick: the factor that scales the rotation
// below rest_dps by its speed over rest_dps, so the turn grows with the square
// of the speed there and meets the unscaled turn at the threshold. Keeps gyro
// noise and calibration drift at rest from turning the camera, which matters
// once the anti-deadzone puts any non-zero output past the game's deadzone.
static float gyro_stick_rest(float x_dps, float y_dps, float rest_dps) {
    if (rest_dps <= 0) return 1;
    float speed = sqrtf((x_dps * x_dps) + (y_dps * y_dps));
    return min(speed / rest_dps, 1);
}

// Gyro-to-stick averaging window. The game samples the stick once per frame,
// so a 1-tick snapshot of the gyro turns every frame by whatever that tick
// happened to read: right on average, but noisy. Averaging the wanted turn
// over about a frame gives the game the mean instead, for half a window of
// latency. Static rather than in Gyro, which Gyro_ returns by value (too big
// for the stack); only the active profile's gyro reports, and every profile
// load or disengage clears it.
static float stick_window_x[GYRO_STICK_WINDOW_MAX_TICKS];
static float stick_window_y[GYRO_STICK_WINDOW_MAX_TICKS];
static uint16_t stick_window_index = 0;
static bool stick_window_empty = true;

static void gyro_stick_window_clear() {
    if (stick_window_empty) return;
    memset(stick_window_x, 0, sizeof(stick_window_x));
    memset(stick_window_y, 0, sizeof(stick_window_y));
    stick_window_index = 0;
    stick_window_empty = true;
}

// Replace the wanted turn (dps) with its box average over the last
// window_ticks ticks. Ticks before the window filled count as no turn, as a
// stick that was centered.
static void gyro_stick_window(GyroStickConfig *config, float *x, float *y) {
    uint16_t n = config->window_ticks;
    if (n <= 1) return;
    if (stick_window_index >= n) stick_window_index = 0;
    stick_window_x[stick_window_index] = *x;
    stick_window_y[stick_window_index] = *y;
    stick_window_index = (stick_window_index + 1) % n;
    stick_window_empty = false;
    float sum_x = 0;
    float sum_y = 0;
    for (uint16_t i = 0; i < n; i++) {
        sum_x += stick_window_x[i];
        sum_y += stick_window_y[i];
    }
    *x = sum_x / n;
    *y = sum_y / n;
}

// LOG_GYRO flick trace, for the horizontal axis of gyro-to-stick by RWS: from
// a rotation of at least TRACE_START_DPS until the stick has settled (slow
// and no catch-up pending for TRACE_QUIET_MS), add up the physical rotation,
// the in-game turn it asked for, and where that turn went: credited to the
// game (what the firmware believes the game turned), still banked, or dropped
// and why. A flick that comes up short in-game with the full turn credited
// points at the game model (turn speed, a turn ramp-up in the game); one
// with a short credit points at what dropped it. In-game degrees throughout.
#define TRACE_START_DPS 30
#define TRACE_QUIET_DPS 10
#define TRACE_QUIET_MS 200

static struct {
    bool on;  // LOG_GYRO set, sampled once per report.
    bool active;
    uint32_t ticks;
    uint32_t edge_ticks;  // Ticks with the stick at full deflection.
    uint32_t disengaged_ticks;
    uint32_t quiet_ticks;
    float dps;  // Physical rotation speed this tick.
    float peak_dps;
    float physical;  // Physical degrees.
    float wanted;  // Physical × RWS.
    float shaped;  // After the rest threshold and the averaging window.
    float credited;  // Counted as turned by the game.
    float capped;  // Dropped: catch-up past CFG_GYRO_STICK_CATCHUP_MAX_DEG.
    float uncaught;  // Dropped: surplus with catch-up off.
    float overshoot;  // Boost overshoot (the game turned more than wanted).
    float disengaged;  // Dropped: catch-up pending on disengage.
} trace;

static void gyro_trace_input(float rate_dps, float wanted_dps, float shaped_dps) {
    if (!trace.on) return;
    trace.dps = rate_dps;
    trace.peak_dps = max(trace.peak_dps, fabsf(rate_dps));
    trace.physical += rate_dps / CFG_TICK_FREQUENCY;
    trace.wanted += wanted_dps / CFG_TICK_FREQUENCY;
    trace.shaped += shaped_dps / CFG_TICK_FREQUENCY;
}

// One axis of a gyro_stick_turn tick: what the game turned, the residual it
// could not, and the part of that kept as catch-up; the rest was dropped.
static void gyro_trace_turn(float out, float residual, float kept, bool edge, bool catchup) {
    if (!trace.on) return;
    trace.credited += out;
    if (edge) trace.edge_ticks++;
    float dropped = residual - kept;
    if (residual * out < 0) trace.overshoot -= dropped;
    else if (catchup) trace.capped += dropped;
    else trace.uncaught += dropped;
}

static void gyro_trace_tick(Gyro *self) {
    if (!trace.on) return;
    if (!trace.active) {
        if (fabsf(trace.dps) < TRACE_START_DPS) {
            memset(&trace, 0, sizeof(trace));
            trace.on = true;
            return;
        }
        trace.active = true;
    }
    trace.ticks++;
    bool quiet = fabsf(trace.dps) < TRACE_QUIET_DPS && self->stick_x.debt == 0;
    trace.quiet_ticks = quiet ? trace.quiet_ticks + 1 : 0;
    trace.dps = 0;  // Disengaged ticks do not report a rate.
    if (trace.quiet_ticks < TRACE_QUIET_MS * CFG_TICK_FREQUENCY / 1000) return;
    float ms = 1000.0 / CFG_TICK_FREQUENCY;
    // Short lines: the log transport loses bytes now and then, and short
    // lines keep the rest readable when it does.
    info("GYRO: flick phys=%.1f peak=%.0fdps\n", trace.physical, trace.peak_dps);
    info("GYRO:  want=%.1f shaped=%.1f credit=%.1f\n", trace.wanted, trace.shaped, trace.credited);
    info("GYRO:  drop cap=%.1f nocatch=%.1f diseng=%.1f over=%.1f\n",
        trace.capped, trace.uncaught, trace.disengaged, trace.overshoot);
    info("GYRO:  edge=%.0fms diseng=%.0fms total=%.0fms\n",
        trace.edge_ticks * ms, trace.disengaged_ticks * ms,
        (trace.ticks - trace.quiet_ticks) * ms);
    info("GYRO:  rws=%.2f turn=%.0f boost=%.0f delay=%.0fms ramp=%.0fms\n",
        self->stick_x.rws, self->stick_x.turn_dps, self->stick_x.boost_dps,
        self->stick.boost_delay_s * 1000, self->stick.boost_ramp_s * 1000);
    info("GYRO:  curve=%.1f dz=%.1f%% rest=%.1f win=%u catchup=%i\n",
        self->stick.curve, self->stick.deadzone * 100, self->stick.rest_dps,
        self->stick.window_ticks, self->stick.catchup);
    memset(&trace, 0, sizeof(trace));
    trace.on = true;
}

// Gyro-to-stick by RWS (Steam Input style), for both stick axes together:
// want_dps is the in-game turn speed wanted per axis (the physical rotation
// times RWS, plus the stick mix), and the turn this tick as a fraction of
// what the game turns in one tick at full deflection (turn_dps) is the turn
// speed asked of the stick. Games treat the stick as a circle: the deadzone,
// the response curve and the clamp at full deflection all act on the length
// of the deflection, and the direction picks how it splits between the axes
// (each at its own turn speed). So the speed vector keeps its direction, and
// only its length goes through the inverse of the game's response curve (a
// power curve with the given exponent, 1 = linear). Axes without a turn speed
// are left out (zero), they keep the percent deflection.
//
// Turning faster than the game can follow saturates the stick (length 1); with
// catch-up the surplus is banked in debt (in-game degrees, signed, per axis)
// and paid out on the following ticks, so the camera still ends up at the full
// angle. Reversing the controller eats into the debt first, as it would with
// any other surplus movement.
//
// Edge boost: some games add extra turn speed once the stick has been held at
// full deflection for a delay, ramping in over a ramp time. The firmware keeps
// its own copy of that timer, so a saturated tick is credited with the turn
// the game actually makes, boost included, and catch-up pays out faster. The
// timer restarts when the stick leaves the edge or reverses direction. A turn
// between the base and boosted speed cannot be matched: the game only offers
// the base speed below the edge and the boosted one at it. The stick stays at
// the edge anyway and the overshoot is dropped (the camera runs ahead of RWS
// until the turn slows below the base speed). Paying it back instead means
// dropping off the edge on alternate ticks, which the game, sampling once per
// frame, sees as random full/partial deflection: jitter, and a boost timer
// that keeps restarting.
//
// Anti-deadzone: the game ignores deflections inside its inner deadzone and
// rescales the rest to start from zero there, so a non-zero deflection
// starts at the deadzone edge instead. A circular deadzone acts on the
// deflection length; a square (axial) one on each axis on its own.
static void gyro_stick_turn(Gyro *self, float want_dps_x, float want_dps_y, float *out_x, float *out_y) {
    GyroStickConfig *config = &(self->stick);
    GyroStickAxis *axes[2] = {&(self->stick_x), &(self->stick_y)};
    float want_dps[2] = {want_dps_x, want_dps_y};
    float full_step[2] = {0, 0};
    float want[2] = {0, 0};  // In-game degrees wanted this tick.
    float speed[2] = {0, 0};  // As a fraction of the full deflection turn.
    for (uint8_t i = 0; i < 2; i++) {
        if (axes[i]->turn_dps <= 0) continue;
        full_step[i] = axes[i]->turn_dps / CFG_TICK_FREQUENCY;
        want[i] = (want_dps[i] / CFG_TICK_FREQUENCY) + axes[i]->debt;
        speed[i] = want[i] / full_step[i];
    }
    float length = sqrtf((speed[0] * speed[0]) + (speed[1] * speed[1]));
    float dir[2] = {0, 0};
    if (length > 0) {
        dir[0] = speed[0] / length;
        dir[1] = speed[1] / length;
    }
    float out[2];  // In-game degrees the game turns this tick.
    float deflection;  // Stick deflection length, before the anti-deadzone.
    if (length >= 1) {
        // At the edge: the game turns at the base speed plus whatever part of
        // the boost its edge timer has reached.
        float same_dir = (dir[0] * self->stick_edge_dir_x) + (dir[1] * self->stick_edge_dir_y);
        if (same_dir <= 0) self->stick_edge_ticks = 0;
        self->stick_edge_dir_x = dir[0];
        self->stick_edge_dir_y = dir[1];
        float held_s = (float)self->stick_edge_ticks / CFG_TICK_FREQUENCY;
        float boost;
        if (held_s < config->boost_delay_s) boost = 0;
        else if (config->boost_ramp_s <= 0) boost = 1;
        else boost = min((held_s - config->boost_delay_s) / config->boost_ramp_s, 1);
        self->stick_edge_ticks++;
        for (uint8_t i = 0; i < 2; i++) {
            float boost_step = boost * axes[i]->boost_dps / CFG_TICK_FREQUENCY;
            out[i] = dir[i] * (full_step[i] + boost_step);
        }
        deflection = 1;
    } else {
        self->stick_edge_ticks = 0;
        self->stick_edge_dir_x = 0;
        self->stick_edge_dir_y = 0;
        out[0] = want[0];
        out[1] = want[1];
        deflection = config->curve == 1 ? length : powf(length, 1 / config->curve);
    }
    for (uint8_t i = 0; i < 2; i++) {
        float residual = want[i] - out[i];
        // Surplus the game could not follow is kept only with catch-up; boost
        // overshoot (residual against the turn direction) is dropped.
        bool surplus = residual * out[i] > 0;
        axes[i]->debt = (config->catchup && surplus) ? constrain(
            residual,
            -CFG_GYRO_STICK_CATCHUP_MAX_DEG,
            CFG_GYRO_STICK_CATCHUP_MAX_DEG
        ) : 0;
        if (i == 0) gyro_trace_turn(out[0], residual, axes[0]->debt, length >= 1, config->catchup);
    }
    float dz = config->deadzone;
    if (config->deadzone_square) {
        // Each axis has its own deadzone, and the game rescales each axis on
        // its own, so each non-zero axis starts at the edge.
        float d[2] = {dir[0] * deflection, dir[1] * deflection};
        for (uint8_t i = 0; i < 2; i++) {
            if (d[i] != 0) d[i] = sign(d[i]) * (dz + ((1 - dz) * fabsf(d[i])));
        }
        *out_x = d[0];
        *out_y = d[1];
        return;
    }
    if (length > 0) deflection = dz + ((1 - dz) * deflection);
    *out_x = dir[0] * deflection;
    *out_y = dir[1] * deflection;
}

// Vertical dampening: gain for the vertical axis, lowered while the horizontal
// rotation is fast, since wrist wobble during a horizontal flick otherwise
// leaks into the vertical aim. Ramps in from start_dps to full strength at
// twice that speed, engages instantly and eases off over
// CFG_GYRO_VDAMP_RELEASE_MS, so the wobble as the flick stops is caught too.
static float gyro_vertical_damping(Gyro *self, float x_raw) {
    if (self->vdamp_strength <= 0) return 1;
    float x_dps = fabsf(x_raw) / GYRO_RAW_PER_DPS;
    float start = self->vdamp_start_dps;
    float target = constrain((x_dps - start) / start, 0, 1);
    float release = 1000.0 / (CFG_GYRO_VDAMP_RELEASE_MS * CFG_TICK_FREQUENCY);
    if (target >= self->vdamp_level) self->vdamp_level = target;
    else self->vdamp_level = max(target, self->vdamp_level - release);
    return 1 - (self->vdamp_strength * self->vdamp_level);
}

void Gyro__report_absolute(Gyro *self) {
    // Accel-based correction.
    gyro_accel_correction();
    // Get data from gyros.
    Vector gyro = imu_read_gyro();
    static float sens = -BIT_18 * M_PI / CFG_TICK_SCALE_1K;  // Rotation per tick.
    // Rotate world space orientation.
    Vector4 rx = quaternion(world_right, gyro.y / sens);
    Vector4 ry = quaternion(world_fw, gyro.z / sens);
    Vector4 rz = quaternion(world_top, gyro.x / sens);
    static uint8_t i = 0;
    Vector4 r;
    if      (i==0) r = qmultiply(qmultiply(rx, ry), rz);
    else if (i==1) r = qmultiply(qmultiply(rz, rx), ry);
    else if (i==2) r = qmultiply(qmultiply(ry, rz), rx);
    else if (i==3) r = qmultiply(qmultiply(rx, rz), ry);
    else if (i==4) r = qmultiply(qmultiply(ry, rx), rz);
    else if (i==5) r = qmultiply(qmultiply(rz, ry), rx);
    i++;
    if (i>5) i = 0;
    world_top = qrotate(r, world_top);
    world_fw = qrotate(r, world_fw);
    world_right = vector_cross_product(world_fw, world_top);
    // Debug.
    bool debug = 0;
    if (debug) {
        hid_gamepad_axis(LX, world_top.x);
        hid_gamepad_axis(LY, -world_top.y);
        hid_gamepad_axis(RX, world_fw.x);
        hid_gamepad_axis(RY, -world_fw.y);
        return;
    }
    // Output calculation.
    float x = degrees(asinf(-world_right.z)) / 90;
    float y = degrees(asinf(-world_top.z)) / 90;
    float z = degrees(asinf(world_fw.z)) / 90;
    if (fabsf(x) > 0.5 && z < 0) x += -z * 2 * sign(x); // Steering lock.
    x = constrain(x * 1.1, -1, 1); // Additional saturation.
    x = ramp(x, self->absolute_x_min/90, self->absolute_x_max/90); // Adjust range.
    y = ramp(y, self->absolute_y_min/90, self->absolute_y_max/90); // Adjust range.
    // Output mapping.
    if (x >= 0) gyro_absolute_output( x, self->actions_x_pos, &(self->pressed_x_pos));
    else        gyro_absolute_output(-x, self->actions_x_neg, &(self->pressed_x_neg));
    if (y >= 0) gyro_absolute_output( y, self->actions_y_pos, &(self->pressed_y_pos));
    else        gyro_absolute_output(-y, self->actions_y_neg, &(self->pressed_y_neg));
    // printf("\r%6.1f %6.1f %6.1f", x*100, y*100, z*100);
}

// Track the stick mix button. Done on every report, whatever the gyro mode or
// engagement, so the ramp follows the time since the press even if the gyro
// only engages partway through it.
static void gyro_stick_mix_update(GyroStickMix *mix) {
    bool held = mix->pin != PIN_NONE && button_pin_is_pressed(mix->pin);
    if (held && !mix->held) mix->press_us = time_us_64();
    mix->held = held;
}

// Current value of one stick mix axis, in its unit: the ramp progress since
// the press (shaped by the curve) between start and end. Zero while the
// button is not held, or when the axis is not in the given unit.
static float gyro_stick_mix_value(GyroStickMix *mix, GyroStickMixAxis *axis, GyroStickMixUnit unit) {
    if (!mix->held || axis->unit != unit) return 0;
    if (axis->ramp_s <= 0) return axis->start;
    float elapsed_s = (time_us_64() - mix->press_us) / 1000000.0;
    float t = min(elapsed_s / axis->ramp_s, 1);
    if (axis->curve == GYRO_STICK_MIX_ACCELERATING) t = t * t;
    else if (axis->curve == GYRO_STICK_MIX_DECELERATING) t = 1 - ((1 - t) * (1 - t));
    return axis->start + ((axis->end - axis->start) * t);
}

void Gyro__report_incremental(Gyro *self) {
     // Read gyro values.
    Vector imu_gyro = imu_read_gyro();
    // Acceleration is based on the physical angular-speed magnitude, before
    // a coordinate-space transform intentionally discards or combines axes.
    float speed = sqrtf(
        (imu_gyro.x * imu_gyro.x) +
        (imu_gyro.y * imu_gyro.y) +
        (imu_gyro.z * imu_gyro.z)
    );
    if (self->space == GYRO_SPACE_WORLD_TURN || self->space == GYRO_SPACE_PLAYER_TURN) {
        Vector up = gyro_read_up();
        // The calibrated body axes are X=yaw, Y=pitch, Z=roll.
        float world_yaw =
            -((imu_gyro.x * up.x) +
            (imu_gyro.z * up.z));
        if (self->space == GYRO_SPACE_WORLD_TURN) {
            // Project the local pitch axis onto the gravity-horizontal plane.
            // Fade it out near the singularity where the controller is on its
            // side, as recommended by GyroWiki's world-space implementation.
            float side_reduction = constrain((max(fabsf(up.x), fabsf(up.z)) - 0.125) / 0.125, 0, 1);
            Vector pitch = (Vector){-up.x * up.y, 1 - (up.y * up.y), -up.z * up.y};
            float pitch_length = sqrtf(vector_dot_product(pitch, pitch));
            // Both projections take the local rotation, so keep it before
            // overwriting x (otherwise world yaw leaks into the pitch).
            Vector local = imu_gyro;
            imu_gyro.x = -vector_dot_product(local, up);
            imu_gyro.y = pitch_length > 0 ?
                side_reduction * vector_dot_product(local, pitch) / pitch_length : 0;
        } else {
            // Player space keeps local pitch, while combining local yaw and
            // roll. Gravity chooses the turn direction and smoothly limits
            // it near the inversion boundary.
            float yaw_roll_length = sqrtf(
                (imu_gyro.x * imu_gyro.x) + (imu_gyro.z * imu_gyro.z)
            );
            imu_gyro.x = sign(world_yaw) * min(fabsf(world_yaw) * 1.41, yaw_roll_length);
        }
    }
    if (invert_x) imu_gyro.x = -imu_gyro.x;
    imu_gyro.y *= gyro_vertical_damping(self, imu_gyro.x);
    float accel_mult = gyro_accel_curve(speed);
    float x = imu_gyro.x * CFG_GYRO_SENSITIVITY_X * sensitivity_multiplier * accel_mult;
    float y = imu_gyro.y * CFG_GYRO_SENSITIVITY_Y * sensitivity_multiplier * accel_mult;
    float z = imu_gyro.z * CFG_GYRO_SENSITIVITY_Z * sensitivity_multiplier * accel_mult;
    // Optional low-speed smoothing knee (mouse output only). The configured
    // threshold is an angular speed, so it is scaled through the same factors
    // that produced x/y/z: the knee then sits at the same physical rotation
    // speed no matter the mouse sens preset or the acceleration curve.
    float knee = self->smoothing_dps * GYRO_RAW_PER_DPS
        * CFG_GYRO_SENSITIVITY * sensitivity_multiplier * accel_mult;
    if (knee > 0) {
        x = gyro_smoothing(x, knee);
        y = gyro_smoothing(y, knee);
        z = gyro_smoothing(z, knee);
    }
    // Stick mix in-game turn speed (dps unit), fed into gyro-to-stick by RWS.
    // Without a turn speed on the axis there is no RWS turn to add it to, so
    // it does nothing.
    GyroStickMix *mix = &(self->stick_mix);
    bool preset = stick_mix_preset >= 0;
    GyroStickMixAxis *mix_axis_x = preset ? &stick_mix_preset_x : &(mix->x);
    GyroStickMixAxis *mix_axis_y = preset ? &stick_mix_preset_y : &(mix->y);
    float mix_dps_x = gyro_stick_mix_value(mix, mix_axis_x, GYRO_STICK_MIX_DPS);
    float mix_dps_y = gyro_stick_mix_value(mix, mix_axis_y, GYRO_STICK_MIX_DPS);
    // Stick deflections, for axes mapped to a gamepad axis instead of a mouse
    // axis. Not affected by the acceleration curve, which shapes mouse speed.
    float dx = 0;
    float dy = 0;
    if (self->stick_x.turn_dps > 0 || self->stick_y.turn_dps > 0) {
        float rate_x = imu_gyro.x / GYRO_RAW_PER_DPS;
        float rate_y = imu_gyro.y / GYRO_RAW_PER_DPS;
        float rest = gyro_stick_rest(rate_x, rate_y, self->stick.rest_dps);
        float want_x = rate_x * rest * self->stick_x.rws;
        float want_y = rate_y * rest * self->stick_y.rws;
        float wanted_x = rate_x * self->stick_x.rws;
        gyro_stick_window(&(self->stick), &want_x, &want_y);
        if (self->stick_x.turn_dps > 0) gyro_trace_input(rate_x, wanted_x, want_x);
        gyro_stick_turn(self, want_x + mix_dps_x, want_y + mix_dps_y, &dx, &dy);
    }
    if (self->stick_x.turn_dps <= 0) dx = gyro_stick_deflection(imu_gyro.x, self->stick_sens_x);
    if (self->stick_y.turn_dps <= 0) dy = gyro_stick_deflection(imu_gyro.y, self->stick_sens_y);
    float dz = gyro_stick_deflection(imu_gyro.z, self->stick_sens_z);
    // Stream to the local web tool (no-op unless recording is active).
    webusb_stream_gyro(
        speed / GYRO_RAW_PER_DPS,
        accel_mult,
        x * self->sens_x,
        y * self->sens_y
    );
    // Report.
    if (x >= 0) gyro_mouse_output( x * self->sens_x, self->actions_x_pos);
    else        gyro_mouse_output(-x * self->sens_x, self->actions_x_neg);
    if (y >= 0) gyro_mouse_output( y * self->sens_y, self->actions_y_pos);
    else        gyro_mouse_output(-y * self->sens_y, self->actions_y_neg);
    if (z >= 0) gyro_mouse_output( z * self->sens_z, self->actions_z_pos);
    else        gyro_mouse_output(-z * self->sens_z, self->actions_z_neg);
    if (dx >= 0) gyro_stick_output( dx, self->actions_x_pos);
    else         gyro_stick_output(-dx, self->actions_x_neg);
    if (dy >= 0) gyro_stick_output( dy, self->actions_y_pos);
    else         gyro_stick_output(-dy, self->actions_y_neg);
    if (dz >= 0) gyro_stick_output( dz, self->actions_z_pos);
    else         gyro_stick_output(-dz, self->actions_z_neg);
    // Stick mix deflection (percent unit). Gamepad axis inputs are summed per
    // report, so this lands on top of whatever the gyro (or the thumbstick)
    // put on the right stick. Added after the RWS turn, so it is not banked
    // as catch-up debt.
    float mix_x = gyro_stick_mix_value(mix, mix_axis_x, GYRO_STICK_MIX_PERCENT);
    float mix_y = gyro_stick_mix_value(mix, mix_axis_y, GYRO_STICK_MIX_PERCENT);
    if (mix_x != 0) hid_gamepad_axis(RX, mix_x);
    if (mix_y != 0) hid_gamepad_axis(RY, mix_y);
}

bool Gyro__is_engaged(Gyro *self) {
    if (self->engage == PIN_NONE) return false;
    if (self->engage == PIN_TOUCH_IN) {
        uint32_t t = time_us_32();
        bool touched = touch_status();
        loop_timing_add(LOOP_T_TOUCH, time_us_32() - t);
        return touched;
    }
    return self->engage_button.is_pressed(&(self->engage_button));
}

// Drop any pending catch-up turn while the gyro is disengaged, so that
// ratcheting (lifting off to reposition) does not leave the stick deflected.
// The stick returns to center then, so the game's edge boost resets too.
static void gyro_stick_debt_clear(Gyro *self) {
    self->stick_x.debt = 0;
    self->stick_y.debt = 0;
    self->stick_edge_ticks = 0;
    self->stick_edge_dir_x = 0;
    self->stick_edge_dir_y = 0;
}

// While the gyro is disengaged, either drop the pending catch-up turn or, if
// the profile asks for it, keep paying it out through the stick with no new
// rotation, so a flick followed by lifting off still lands on the full angle.
// The averaging window is dropped either way: it would be stale on engage.
static void gyro_disengaged(Gyro *self) {
    gyro_stick_window_clear();
    if (trace.on && trace.active) trace.disengaged_ticks++;
    if (!self->stick.catchup || !self->stick.catchup_disengaged) {
        if (trace.on) trace.disengaged += self->stick_x.debt;
        gyro_stick_debt_clear(self);
        return;
    }
    if (self->stick_x.debt == 0 && self->stick_y.debt == 0) return;
    float dx;
    float dy;
    gyro_stick_turn(self, 0, 0, &dx, &dy);
    if (self->stick_x.turn_dps > 0) {
        if (dx >= 0) gyro_stick_output( dx, self->actions_x_pos);
        else         gyro_stick_output(-dx, self->actions_x_neg);
    }
    if (self->stick_y.turn_dps > 0) {
        if (dy >= 0) gyro_stick_output( dy, self->actions_y_pos);
        else         gyro_stick_output(-dy, self->actions_y_neg);
    }
}

void Gyro__report(Gyro *self) {
    trace.on = logging_has_mask(LOG_GYRO);
    gyro_stick_mix_update(&(self->stick_mix));
    if (self->mode == GYRO_MODE_TOUCH_ON) {
        if (self->is_engaged(self)) self->report_incremental(self);
        else gyro_disengaged(self);
    }
    else if (self->mode == GYRO_MODE_TOUCH_OFF) {
        if (!self->is_engaged(self)) self->report_incremental(self);
        else gyro_disengaged(self);
    }
    else if (self->mode == GYRO_MODE_ALWAYS_ON) {
        self->report_incremental(self);
    }
    else if (self->mode == GYRO_MODE_AXIS_ABSOLUTE) {
        self->report_absolute(self);
    }
    else if (self->mode == GYRO_MODE_OFF) {
        return;
    }
    gyro_trace_tick(self);
}

void Gyro__reset(Gyro *self) {
    world_init = 0;
    // The two consumers of accel_smooth store it in different axis
    // conventions (gyro_read_up remaps into gyro body axes, the absolute-mode
    // correction does not), so a profile switch must not inherit the previous
    // profile's value while the smoothing reconverges.
    accel_smooth = (Vector){0, 0, 0};
    invert_x = false;
    self->stick_mix.held = false;
    gyro_stick_debt_clear(self);
    gyro_stick_window_clear();
    self->vdamp_level = 0;
    self->pressed_x_pos = false;
    self->pressed_y_pos = false;
    self->pressed_z_pos = false;
    self->pressed_x_neg = false;
    self->pressed_y_neg = false;
    self->pressed_z_neg = false;
}

void Gyro__config_x(Gyro *self, float min, float max, Actions neg, Actions pos, float sens, float stick_sens) {
    self->absolute_x_min = min;
    self->absolute_x_max = max;
    memcpy(self->actions_x_neg, neg, ACTIONS_LEN);
    memcpy(self->actions_x_pos, pos, ACTIONS_LEN);
    self->sens_x = sens;
    self->stick_sens_x = stick_sens;
}

void Gyro__config_y(Gyro *self, float min, float max, Actions neg, Actions pos, float sens, float stick_sens) {
    self->absolute_y_min = min;
    self->absolute_y_max = max;
    memcpy(self->actions_y_neg, neg, ACTIONS_LEN);
    memcpy(self->actions_y_pos, pos, ACTIONS_LEN);
    self->sens_y = sens;
    self->stick_sens_y = stick_sens;
}

void Gyro__config_z(Gyro *self, float min, float max, Actions neg, Actions pos, float sens, float stick_sens) {
    self->absolute_z_min = min;
    self->absolute_z_max = max;
    memcpy(self->actions_z_neg, neg, ACTIONS_LEN);
    memcpy(self->actions_z_pos, pos, ACTIONS_LEN);
    self->sens_z = sens;
    self->stick_sens_z = stick_sens;
}

void Gyro__config_stick_turn(
    Gyro *self,
    GyroStickAxis x,
    GyroStickAxis y,
    GyroStickConfig config
) {
    self->stick_x = x;
    self->stick_y = y;
    self->stick = config;
    if (self->stick.curve <= 0) self->stick.curve = 1;
    self->stick.deadzone = constrain(self->stick.deadzone, 0, 0.99);
    self->stick.window_ticks = constrain(self->stick.window_ticks, 1, GYRO_STICK_WINDOW_MAX_TICKS);
    gyro_stick_debt_clear(self);
    gyro_stick_window_clear();
}

void Gyro__config_vdamp(Gyro *self, float strength, float start_dps) {
    self->vdamp_strength = constrain(strength, 0, 1);
    // A zero start would divide by zero; the protocol's smallest step is 5.
    self->vdamp_start_dps = max(start_dps, 5);
    self->vdamp_level = 0;
}

void Gyro__config_stick_mix(Gyro *self, GyroStickMix mix) {
    mix.held = false;
    mix.press_us = 0;
    self->stick_mix = mix;
}

#ifdef DEVICE_ALPAKKA_LITE
    #include "lite_compat.h"
#endif

Gyro Gyro_ (
    GyroMode mode,
    GyroSpace space,
    float smoothing_dps,
    uint8_t engage
) {
    Gyro gyro;
    gyro.is_engaged = Gyro__is_engaged;
    gyro.report = Gyro__report;
    gyro.report_incremental = Gyro__report_incremental;
    gyro.report_absolute = Gyro__report_absolute;
    gyro.reset = Gyro__reset;
    gyro.config_x = Gyro__config_x;
    gyro.config_y = Gyro__config_y;
    gyro.config_z = Gyro__config_z;
    gyro.config_stick_turn = Gyro__config_stick_turn;
    gyro.config_vdamp = Gyro__config_vdamp;
    gyro.config_stick_mix = Gyro__config_stick_mix;
    gyro.mode = mode;
    gyro.space = space <= GYRO_SPACE_PLAYER_TURN ? space : GYRO_SPACE_LOCAL;
    gyro.smoothing_dps = smoothing_dps;
    #ifdef DEVICE_ALPAKKA_LITE
        if (engage == ALPAKKA_V1_CTRL_PIN_HEXAGON) engage = PIN_TOUCH_IN;
    #endif
    gyro.engage = engage;
    if (engage != PIN_NONE && engage != PIN_TOUCH_IN) {
        Actions none = {0,};
        #ifdef DEVICE_ALPAKKA_LITE
            gyro.engage_button = Button_(PIN_VIRTUAL, NORMAL, none, none, none);
        #else
            gyro.engage_button = Button_(engage, NORMAL, none, none, none);
        #endif
    }
    memset(gyro.actions_x_pos, 0, ACTIONS_LEN);
    memset(gyro.actions_y_pos, 0, ACTIONS_LEN);
    memset(gyro.actions_z_pos, 0, ACTIONS_LEN);
    memset(gyro.actions_x_neg, 0, ACTIONS_LEN);
    memset(gyro.actions_y_neg, 0, ACTIONS_LEN);
    memset(gyro.actions_z_neg, 0, ACTIONS_LEN);
    gyro.config_stick_turn(
        &gyro,
        (GyroStickAxis){0},
        (GyroStickAxis){0},
        (GyroStickConfig){.curve = 1}
    );
    gyro.config_vdamp(&gyro, 0, 0);
    gyro.config_stick_mix(&gyro, (GyroStickMix){.pin = PIN_NONE});
    gyro_update_sensitivity();
    gyro.reset(&gyro);
    return gyro;
}
