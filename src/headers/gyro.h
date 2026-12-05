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

// Stick mix ramp shape, from the start to the end deflection.
typedef enum GyroStickMixCurve_enum {
    GYRO_STICK_MIX_LINEAR,
    GYRO_STICK_MIX_ACCELERATING,  // Slow start, fast finish (ease-in).
    GYRO_STICK_MIX_DECELERATING,  // Fast start, slow finish (ease-out).
} GyroStickMixCurve;

// Stick mix value unit.
typedef enum GyroStickMixUnit_enum {
    // Right stick deflection in [-1,1], added on top of the gyro output.
    GYRO_STICK_MIX_PERCENT,
    // In-game turn speed (dps), added to the gyro turn in gyro-to-stick by
    // RWS before the game curve inversion. Needs the axis's turn speed.
    GYRO_STICK_MIX_DPS,
} GyroStickMixUnit;

// One axis of the stick mix, + = right (horizontal) / down (vertical): ramps
// from start to end over ramp_s from the press, then holds at end.
typedef struct GyroStickMixAxis_struct {
    GyroStickMixUnit unit;
    float start;
    float end;
    float ramp_s;  // Zero is no ramp: constant start value.
    GyroStickMixCurve curve;
} GyroStickMixAxis;

// Stick mix: mixed into the gyro output while the pin is held and the gyro
// reports incrementally.
typedef struct GyroStickMix_struct {
    uint8_t pin;  // PIN_NONE is off.
    GyroStickMixAxis x;
    GyroStickMixAxis y;
    // Runtime: whether the pin was held last report, and when it was pressed.
    bool held;
    uint64_t press_us;
} GyroStickMix;

// Gyro-to-stick by RWS, per axis (horizontal / vertical).
typedef struct GyroStickAxis_struct {
    float rws;  // In-game degrees per physical degree.
    float turn_dps;  // Game's turn speed at full deflection. Zero is off.
    float boost_dps;  // Game's extra turn speed once held at the edge.
    // In-game degrees still owed because the gyro turned faster than the
    // stick can make the game turn (angle catch-up).
    float debt;
} GyroStickAxis;

// Longest gyro-to-stick averaging window, in ticks (255 ms, the protocol's
// largest value).
#define GYRO_STICK_WINDOW_MAX_TICKS ((255 * CFG_TICK_FREQUENCY / 1000) + 1)

// Settings shared by both GyroStickAxis.
typedef struct GyroStickConfig_struct {
    bool catchup;
    // Keep paying out the catch-up turn while the gyro is disengaged (touch
    // modes), instead of dropping it.
    bool catchup_disengaged;
    // Exponent of the game's stick response curve (1 = linear), inverted so
    // the turn speed the game produces is the one RWS asks for.
    float curve;
    // Edge boost: how long the stick must be at full deflection before the
    // game starts adding boost_dps, and how long it takes to reach all of it.
    float boost_delay_s;
    float boost_ramp_s;
    // The game's inner stick deadzone, as a deflection in [0,1): non-zero
    // output starts at its edge (anti-deadzone). Zero is off.
    float deadzone;
    // Square (axial, per axis) deadzone instead of a circular (radial) one.
    bool deadzone_square;
    // Physical rotation speed (dps) below which the stick turn is softly
    // scaled down, so gyro noise and drift at rest do not move the camera
    // past the anti-deadzone. Zero is off.
    float rest_dps;
    // Box average of the wanted turn over this many ticks (about one game
    // frame), since the game samples the stick once per frame. 1 is off.
    uint16_t window_ticks;
} GyroStickConfig;

typedef struct Gyro_struct Gyro;
struct Gyro_struct {
    bool (*is_engaged) (Gyro *self);
    void (*report) (Gyro *self);
    void (*report_incremental) (Gyro *self);
    void (*report_absolute) (Gyro *self);
    void (*reset) (Gyro *self);
    void (*config_x) (Gyro *self, float min, float max, Actions neg, Actions pos, float sens, float stick_sens);
    void (*config_y) (Gyro *self, float min, float max, Actions neg, Actions pos, float sens, float stick_sens);
    void (*config_z) (Gyro *self, float min, float max, Actions neg, Actions pos, float sens, float stick_sens);
    void (*config_stick_turn) (Gyro *self, GyroStickAxis x, GyroStickAxis y, GyroStickConfig config);
    void (*config_vdamp) (Gyro *self, float strength, float start_dps);
    void (*config_stick_mix) (Gyro *self, GyroStickMix mix);
    GyroMode mode;
    GyroSpace space;
    // Low-speed smoothing knee (hssnf) on the incremental mouse output: the
    // angular speed (dps) below which the output is scaled down. Zero is off.
    float smoothing_dps;
    uint8_t engage;
    Button engage_button;
    float absolute_x_min;
    float absolute_y_min;
    float absolute_z_min;
    float absolute_x_max;
    float absolute_y_max;
    float absolute_z_max;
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
    // Gyro-to-stick by RWS. An axis with a zero turn speed keeps the
    // stick_sens_* percent deflection.
    GyroStickAxis stick_x;
    GyroStickAxis stick_y;
    GyroStickConfig stick;
    // Model of the game's edge boost timer: ticks the stick has been held at
    // full deflection, and the direction it was held in (unit vector).
    uint32_t stick_edge_ticks;
    float stick_edge_dir_x;
    float stick_edge_dir_y;
    // Vertical dampening during fast horizontal rotation: strength in [0,1]
    // (zero is off), the horizontal speed (dps) where it starts, and the
    // current dampening level in [0,1].
    float vdamp_strength;
    float vdamp_start_dps;
    float vdamp_level;
    GyroStickMix stick_mix;
};

Gyro Gyro_ (
    GyroMode mode,
    GyroSpace space,
    float smoothing_dps,
    uint8_t engage
);

void gyro_update_sensitivity();
void gyro_invert_x_set(bool inverted);
GyroStickMixAxis gyro_stick_mix_axis_from_ctrl(CtrlGyroStickMixAxis ctrl);
void gyro_stick_mix_preset_select(uint8_t index);
void gyro_stick_mix_preset_clear();
void gyro_stick_mix_preset_reload();
int8_t gyro_stick_mix_preset_get();
