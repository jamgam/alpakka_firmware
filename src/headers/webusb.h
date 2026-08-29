// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include <stdbool.h>
#include "ctrl.h"
#include "passthrough.h"

// Forward-declared instead of #include "profile.h": profile.h already
// includes this header, and Profile is only used here as a pointer type.
typedef struct Profile_struct Profile;

#define WEBUSB_BUFFER_SIZE 2048
#define WEBUSB_LOG_INTERVAL_US 4000  // Min time between log packets (see webusb_flush).

// Timed gyro recording (PROC_GYRO_RECORD). Start/stop markers are sent as
// GYRO_STREAM packets with these values in the sample count byte.
#define GYRO_RECORD_SECONDS 60
#define GYRO_RECORD_MARKER_START 0xFF
#define GYRO_RECORD_MARKER_STOP  0xFE

void webusb_read();
void webusb_write(char *msg);
bool webusb_flush();
void webusb_flush_force();
void webusb_set_pending_config_share(uint8_t index);
bool webusb_transfer_wired(Ctrl ctrl);
void webusb_handle(Ctrl ctrl);
void webusb_set_gyro_stream(bool enabled);
void webusb_gyro_record_toggle();
void webusb_stream_gyro(float speed_dps, float accel_mult, double out_x, double out_y);
void webusb_set_passthrough_stream(bool enabled);
void webusb_stream_passthrough(passthrough_input_t input, Profile *profile);
