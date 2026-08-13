// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once

// Raw gyro readings are normalized to the IMU0 scale. ST gyros (LSM6DSV,
// LSM6DS3TR-C) at FS=±500 dps have a sensitivity of 17.50 mdps/LSB — not
// 500/32768 — so raw full scale reaches ~573 dps. The ±125 dps chip is
// 4.375 mdps/LSB, exactly 4x, which the fusion divides out.
#define GYRO_RAW_PER_DPS (1000.0 / 17.5)

typedef enum GyroMode_enum {
    GYRO_MODE_OFF,
    GYRO_MODE_ALWAYS_ON,
    GYRO_MODE_TOUCH_OFF,
    GYRO_MODE_TOUCH_ON,
    GYRO_MODE_AXIS_ABSOLUTE,
} GyroMode;

// Coordinate space used to turn angular velocity into incremental mouse input.
typedef enum GyroSpace_enum {
    GYRO_SPACE_LOCAL,
    GYRO_SPACE_WORLD_TURN,
    GYRO_SPACE_PLAYER_TURN,
} GyroSpace;

typedef struct Gyro_struct Gyro;
struct Gyro_struct {
    bool (*is_engaged) (Gyro *self);
    void (*report) (Gyro *self);
    void (*report_incremental) (Gyro *self);
    void (*report_absolute) (Gyro *self);
    void (*reset) (Gyro *self);
    void (*config_x) (Gyro *self, double min, double max, Actions neg, Actions pos, float sens, float stick_sens);
    void (*config_y) (Gyro *self, double min, double max, Actions neg, Actions pos, float sens, float stick_sens);
    void (*config_z) (Gyro *self, double min, double max, Actions neg, Actions pos, float sens, float stick_sens);
    GyroMode mode;
    GyroSpace space;
    // Low-speed smoothing knee (hssnf) on the incremental mouse output: the
    // angular speed (dps) below which the output is scaled down. Zero is off.
    double smoothing_dps;
    uint8_t engage;
    Button engage_button;
    double absolute_x_min;
    double absolute_y_min;
    double absolute_z_min;
    double absolute_x_max;
    double absolute_y_max;
    double absolute_z_max;
    bool pressed_x_pos;
    bool pressed_y_pos;
    bool pressed_z_pos;
    bool pressed_x_neg;
    bool pressed_y_neg;
    bool pressed_z_neg;
    Actions actions_x_pos;
    Actions actions_y_pos;
    Actions actions_z_pos;
    Actions actions_x_neg;
    Actions actions_y_neg;
    Actions actions_z_neg;
    float sens_x;
    float sens_y;
    float sens_z;
    // Gamepad axis (stick) output scale. Kept separate from sens_* because
    // those may be derived from RWS, which is a mouse-counts quantity.
    float stick_sens_x;
    float stick_sens_y;
    float stick_sens_z;
};

Gyro Gyro_ (
    GyroMode mode,
    GyroSpace space,
    double smoothing_dps,
    uint8_t engage
);

void gyro_update_sensitivity();
void gyro_invert_x_set(bool inverted);
