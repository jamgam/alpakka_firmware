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
#include "pin.h"
#include "touch.h"
#include "vector.h"
#include "webusb.h"

double sensitivity_multiplier;

// Runtime X (yaw) inversion, active while a PROC_GYRO_INVERT_X bind is held.
// Lets the user keep tracking in the same direction by reversing the
// controller once they run out of range of motion. Cleared on profile reset
// in case the release is swallowed by a matrix reset.
static bool invert_x = false;

void gyro_invert_x_set(bool inverted) {
    invert_x = inverted;
}

// Gyro acceleration curve (speed-dependent sensitivity).
static bool accel_curve_enabled = false;
static double accel_curve_slow = 1;  // Multiplier at/below the slow threshold.
static double accel_curve_fast = 1;  // Multiplier at/above the fast threshold.
static double accel_curve_threshold_slow = 0;  // Raw gyro units.
static double accel_curve_threshold_fast = 0;  // Raw gyro units.

uint8_t world_init = 0;
Vector world_top;
Vector world_fw;
Vector world_right;
Vector accel_smooth;

static double vector_dot_product(Vector a, Vector b) {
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
double gyro_accel_curve(double speed) {
    if (!accel_curve_enabled) return 1;
    double t;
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

// Emit one direction of an incremental gyro axis. Mouse actions consume the
// per-tick mouse delta, while gamepad axis actions consume a stick deflection
// in [0,1] derived from the angular speed (see gyro_stick_deflection). Both
// magnitudes are positive; the caller picks the positive or negative action
// set, and _NEG actions flip the sign.
void gyro_incremental_output(double value, double deflection, uint8_t *actions) {
    for(uint8_t i=0; i<4; i++) {
        uint8_t action = actions[i];
        if      (action == MOUSE_X)     hid_mouse_move(value, 0);
        else if (action == MOUSE_Y)     hid_mouse_move(0, value);
        else if (action == MOUSE_X_NEG) hid_mouse_move(-value, 0);
        else if (action == MOUSE_Y_NEG) hid_mouse_move(0, -value);
        else if (hid_is_gamepad_axis(action)) {
            double d = constrain(deflection, 0, 1);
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
double hssnf(double t, double k, double x) {
    double a = x - (x * k);
    double b = 1 - (x * k * (1/t));
    return a / b;
}

// Apply the smoothing knee to a signed mouse delta, with the knee at t.
static double gyro_smoothing(double x, double t) {
    double k = 0.5;
    if      (x > 0 && x <  t) return  hssnf(t, k,  x);
    else if (x < 0 && x > -t) return -hssnf(t, k, -x);
    return x;
}

// Stick deflection for a gyro axis mapped to a gamepad axis: the angular speed
// as a fraction of the full-scale speed, scaled by the axis sens percent. This
// deliberately starts from the angular speed instead of the mouse delta, so
// the deflection does not depend on the mouse DPI preset or the tick rate.
static double gyro_stick_deflection(double gyro_raw, float stick_sens) {
    double dps = gyro_raw / GYRO_RAW_PER_DPS;
    return (dps / CFG_GYRO_STICK_FULL_SCALE_DPS) * stick_sens;
}

void Gyro__report_absolute(Gyro *self) {
    // Accel-based correction.
    gyro_accel_correction();
    // Get data from gyros.
    Vector gyro = imu_read_gyro();
    static float sens = -BIT_18 * M_PI;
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
    float x = degrees(asin(-world_right.z)) / 90;
    float y = degrees(asin(-world_top.z)) / 90;
    float z = degrees(asin(world_fw.z)) / 90;
    if (fabs(x) > 0.5 && z < 0) x += -z * 2 * sign(x); // Steering lock.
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

void Gyro__report_incremental(Gyro *self) {
     // Read gyro values.
    Vector imu_gyro = imu_read_gyro();
    // Acceleration is based on the physical angular-speed magnitude, before
    // a coordinate-space transform intentionally discards or combines axes.
    double speed = sqrt(
        (imu_gyro.x * imu_gyro.x) +
        (imu_gyro.y * imu_gyro.y) +
        (imu_gyro.z * imu_gyro.z)
    );
    if (self->space == GYRO_SPACE_WORLD_TURN || self->space == GYRO_SPACE_PLAYER_TURN) {
        Vector up = gyro_read_up();
        // The calibrated body axes are X=yaw, Y=pitch, Z=roll.
        double world_yaw =
            -((imu_gyro.x * up.x) +
            (imu_gyro.z * up.z));
        if (self->space == GYRO_SPACE_WORLD_TURN) {
            // Project the local pitch axis onto the gravity-horizontal plane.
            // Fade it out near the singularity where the controller is on its
            // side, as recommended by GyroWiki's world-space implementation.
            double side_reduction = constrain((max(fabs(up.x), fabs(up.z)) - 0.125) / 0.125, 0, 1);
            Vector pitch = (Vector){-up.x * up.y, 1 - (up.y * up.y), -up.z * up.y};
            double pitch_length = sqrt(vector_dot_product(pitch, pitch));
            imu_gyro.x = -vector_dot_product(imu_gyro, up);
            imu_gyro.y = pitch_length > 0 ?
                side_reduction * vector_dot_product(imu_gyro, pitch) / pitch_length : 0;
        } else {
            // Player space keeps local pitch, while combining local yaw and
            // roll. Gravity chooses the turn direction and smoothly limits
            // it near the inversion boundary.
            double yaw_roll_length = sqrt(
                (imu_gyro.x * imu_gyro.x) + (imu_gyro.z * imu_gyro.z)
            );
            imu_gyro.x = sign(world_yaw) * min(fabs(world_yaw) * 1.41, yaw_roll_length);
        }
    }
    if (invert_x) imu_gyro.x = -imu_gyro.x;
    double accel_mult = gyro_accel_curve(speed);
    double x = imu_gyro.x * CFG_GYRO_SENSITIVITY_X * sensitivity_multiplier * accel_mult;
    double y = imu_gyro.y * CFG_GYRO_SENSITIVITY_Y * sensitivity_multiplier * accel_mult;
    double z = imu_gyro.z * CFG_GYRO_SENSITIVITY_Z * sensitivity_multiplier * accel_mult;
    // Optional low-speed smoothing knee (mouse output only). The configured
    // threshold is an angular speed, so it is scaled through the same factors
    // that produced x/y/z: the knee then sits at the same physical rotation
    // speed no matter the mouse sens preset or the acceleration curve.
    double knee = self->smoothing_dps * GYRO_RAW_PER_DPS
        * CFG_GYRO_SENSITIVITY * sensitivity_multiplier * accel_mult;
    if (knee > 0) {
        x = gyro_smoothing(x, knee);
        y = gyro_smoothing(y, knee);
        z = gyro_smoothing(z, knee);
    }
    // Stick deflections, for axes mapped to a gamepad axis instead of a mouse
    // axis. Not affected by the acceleration curve, which shapes mouse speed.
    double dx = gyro_stick_deflection(imu_gyro.x, self->stick_sens_x);
    double dy = gyro_stick_deflection(imu_gyro.y, self->stick_sens_y);
    double dz = gyro_stick_deflection(imu_gyro.z, self->stick_sens_z);
    // Stream to the local web tool (no-op unless recording is active).
    webusb_stream_gyro(
        speed / GYRO_RAW_PER_DPS,
        accel_mult,
        x * self->sens_x,
        y * self->sens_y
    );
    // Report.
    if (x >= 0) gyro_incremental_output( x * self->sens_x,  dx, self->actions_x_pos);
    else        gyro_incremental_output(-x * self->sens_x, -dx, self->actions_x_neg);
    if (y >= 0) gyro_incremental_output( y * self->sens_y,  dy, self->actions_y_pos);
    else        gyro_incremental_output(-y * self->sens_y, -dy, self->actions_y_neg);
    if (z >= 0) gyro_incremental_output( z * self->sens_z,  dz, self->actions_z_pos);
    else        gyro_incremental_output(-z * self->sens_z, -dz, self->actions_z_neg);
}

bool Gyro__is_engaged(Gyro *self) {
    if (self->engage == PIN_NONE) return false;
    if (self->engage == PIN_TOUCH_IN) return touch_status();
    return self->engage_button.is_pressed(&(self->engage_button));
}

void Gyro__report(Gyro *self) {
    if (self->mode == GYRO_MODE_TOUCH_ON) {
        if (self->is_engaged(self)) self->report_incremental(self);
    }
    else if (self->mode == GYRO_MODE_TOUCH_OFF) {
        if (!self->is_engaged(self)) self->report_incremental(self);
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
}

void Gyro__reset(Gyro *self) {
    world_init = 0;
    // The two consumers of accel_smooth store it in different axis
    // conventions (gyro_read_up remaps into gyro body axes, the absolute-mode
    // correction does not), so a profile switch must not inherit the previous
    // profile's value while the smoothing reconverges.
    accel_smooth = (Vector){0, 0, 0};
    invert_x = false;
    self->pressed_x_pos = false;
    self->pressed_y_pos = false;
    self->pressed_z_pos = false;
    self->pressed_x_neg = false;
    self->pressed_y_neg = false;
    self->pressed_z_neg = false;
}

void Gyro__config_x(Gyro *self, double min, double max, Actions neg, Actions pos, float sens, float stick_sens) {
    self->absolute_x_min = min;
    self->absolute_x_max = max;
    memcpy(self->actions_x_neg, neg, ACTIONS_LEN);
    memcpy(self->actions_x_pos, pos, ACTIONS_LEN);
    self->sens_x = sens;
    self->stick_sens_x = stick_sens;
}

void Gyro__config_y(Gyro *self, double min, double max, Actions neg, Actions pos, float sens, float stick_sens) {
    self->absolute_y_min = min;
    self->absolute_y_max = max;
    memcpy(self->actions_y_neg, neg, ACTIONS_LEN);
    memcpy(self->actions_y_pos, pos, ACTIONS_LEN);
    self->sens_y = sens;
    self->stick_sens_y = stick_sens;
}

void Gyro__config_z(Gyro *self, double min, double max, Actions neg, Actions pos, float sens, float stick_sens) {
    self->absolute_z_min = min;
    self->absolute_z_max = max;
    memcpy(self->actions_z_neg, neg, ACTIONS_LEN);
    memcpy(self->actions_z_pos, pos, ACTIONS_LEN);
    self->sens_z = sens;
    self->stick_sens_z = stick_sens;
}

#ifdef DEVICE_ALPAKKA_LITE
    #include "lite_compat.h"
#endif

Gyro Gyro_ (
    GyroMode mode,
    GyroSpace space,
    double smoothing_dps,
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
    gyro_update_sensitivity();
    gyro.reset(&gyro);
    return gyro;
}
