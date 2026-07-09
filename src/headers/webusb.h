// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#pragma once
#include <stdbool.h>
#include "ctrl.h"

#define WEBUSB_BUFFER_SIZE 2048
#define WEBUSB_LOG_INTERVAL_US 4000  // Min time between log packets (see webusb_flush).

void webusb_read();
void webusb_write(char *msg);
bool webusb_flush();
void webusb_flush_force();
void webusb_set_pending_config_share(uint8_t index);
bool webusb_transfer_wired(Ctrl ctrl);
void webusb_handle(Ctrl ctrl);
void webusb_set_gyro_stream(bool enabled);
void webusb_stream_gyro(float speed_dps, float accel_mult, double out_x, double out_y);
