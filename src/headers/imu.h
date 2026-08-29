// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.
// Copyright (C) 2026, Stevie Galluscio

#pragma once
#include <stdbool.h>
#include "vector.h"

// LSM6DSR & LMS6DSV & LSM6DS3
#define IMU_WHO_AM_I 0x0f  // Identifier address.
#define IMU_CTRL1_XL 0x10  // Accelerometer config address.
#define IMU_CTRL2_G 0x11  // Gyroscope config address.
#define IMU_CTRL3_C 0x12  // IMU config address.
#define IMU_CTRL8_XL 0x17  // Accelerometer filter config address.
#define IMU_OUTX_L_G 0x22  // Gyroscope read X address.
#define IMU_OUTX_L_XL 0x28  // Accelerometer read X address.

#define IMU_READ 0b10000000  // Read byte.
#define IMU_CTRL1_XL_OFF 0b00000000  // Accelerometer value power off.
#define IMU_CTRL2_G_OFF  0b00000000  // Gyroscope value power off.
#define IMU_CTRL3_C_BDU  0b01000100  // Block data update (no torn reads) + register auto-increment. // [BOOT][BDU][0][0][0][IF_INC][0][SW_RESET]

#if defined DEVICE_HAS_LSM6DSV
    // LSM6DSV
    #define IMU_CTRL6_G 0x15  // Gyroscope filter config address.
    #define IMU_CTRL9_XL 0x18  // Accelerometer filter config address 2.
    #define IMU_CTRL1_XL_2G  0b00001100  // Accelerometer value for 2G range. // [0][OP_MODE2][OP_MODE1][OP_MODE0][ODR3][ODR2][ODR1][ODR0]
    #define IMU_CTRL8_XL_LP  0b00000000  // Accelerometer value for low pass filter.
    #define IMU_CTRL9_XL_LP  0b00001000  // Accelerometer value for low pass filter. // [0][HP_MODE][FASTSETTL][HP_SLOPE][LPF2_EN][0][OFF_W][OFF_ON]
    #define IMU_CTRL2_G_ODR  0b00001100  // Gyroscope value for 7.68 kHz ODR. // [0][OP_MODE2][OP_MODE1][OP_MODE0][ODR3][ODR2][ODR1][ODR0]
    #define IMU_CTRL6_G_125  0b00000000  // Gyroscope value for 125 dps. // [0][LPF1_BW2][LPF1_BW1][LPF1_BW0][FS3][FS2][FS1][FS0]
    #define IMU_CTRL6_G_500  0b00000010  // Gyroscope value for 500 dps.
    // FIFO: gyro samples are batched at full ODR and read once per tick.
    #define IMU_FIFO_CTRL3 0x09  // FIFO batching rates address.
    #define IMU_FIFO_CTRL4 0x0A  // FIFO mode address.
    #define IMU_FIFO_STATUS1 0x1B  // FIFO unread record count address (bits 7:0, bit 8 in STATUS2).
    #define IMU_FIFO_DATA_OUT_TAG 0x78  // FIFO record read address (tag byte + 6 data bytes, auto-rollback).
    #define IMU_FIFO_CTRL3_G_7680 0b11000000  // Batch gyro at 7.68 kHz, accel not batched. // [BDR_GY3][BDR_GY2][BDR_GY1][BDR_GY0][BDR_XL3][BDR_XL2][BDR_XL1][BDR_XL0]
    #define IMU_FIFO_CTRL4_BYPASS 0b00000000  // FIFO disabled (entering bypass also flushes it).
    #define IMU_FIFO_CTRL4_STREAM 0b00000110  // Continuous mode, oldest records discarded when full.
    #define IMU_FIFO_TAG_GYRO 0x01  // Sensor id (tag byte bits 7:3) of gyro records.
    #define IMU_FIFO_MAX_RECORDS 36  // Max records read per tick, limited by the 255 byte SPI read (~8 expected at 7.68 kHz / 1 kHz tick, ~31 at 250 Hz tick).
#elif defined DEVICE_HAS_LSM6DS3
    // LSM6DS3
    #define IMU_CTRL1_XL_2G 0b10100000 // Accelerometer value for 2G range at 6.66 kHz ODR
    // Enables LPF2 at ODR/9=6664/9=~740 Hz cutoff. LSM6DSR uses ODR/4=6667/4=~1666 Hz cutoff. (close enough, feels fine)
    #define IMU_CTRL8_XL_LP 0b11000000 // [LPF2_EN][HPCF1][HPCF0][0][0][HP_SL_EN][0][LP_6D]
    #define IMU_CTRL2_G_125 0b10000010 // Gyroscope value for 125 dps at 1.66 kHz ODR
    #define IMU_CTRL2_G_500 0b10000100 // Gyroscope value for 500 dps at 1.66 kHz ODR
#else
    // LSM6DSR
    #define IMU_CTRL1_XL_2G 0b10100010  // Accelerometer value for 2G range. // [ODR3][ODR2][ODR1][ODR0][FS1][FS0][LPF2_EN][0]
    #define IMU_CTRL8_XL_LP 0b00000000  // Accelerometer value for low pass filter.
    #define IMU_CTRL2_G_125 0b10100010  // Gyroscope value for 125 dps at 6.66 kHz ODR
    #define IMU_CTRL2_G_500 0b10100100  // Gyroscope value for 500 dps at 6.66 kHz ODR
#endif

#define GYRO_USER_OFFSET_FACTOR 1.5

// Default per-chip alignment matrices (row-major, body = M * raw chip axes),
// encoding the nominal mounting orientation of each device. These fold in the
// axis swaps and sign flips that were previously hardcoded in the read path.
#if defined DEVICE_ALPAKKA_V0
    #define IMU_ALIGN_DEFAULT {0,0,-1,  1,0,0,  0,1,0}
#elif defined DEVICE_ALPAKKA_LITE
    #define IMU_ALIGN_DEFAULT {0,0,1,  -1,0,0,  0,1,0}
#else /* DEVICE_ALPAKKA_V1 */
    #define IMU_ALIGN_DEFAULT {0,0,-1,  -1,0,0,  0,-1,0}
#endif

// Per-tick FIFO SPI-read timing and record backlog, per chip (index 0/1),
// used to tell apart SPI-bound reads from math cost when a tick overruns.
extern uint32_t imu_debug_fifo_spi_us[2];
extern uint16_t imu_debug_fifo_count[2];

void imu_init();
void imu_power_off();
Vector imu_read_gyro();
Vector imu_read_accel();
void imu_load_calibration();
void imu_calibrate();
// Sub-second re-measure of the gyro bias and accel offsets, keeping the stored
// alignment matrices. False if the controller was not flat and still, in which
// case nothing is changed.
bool imu_calibrate_quick();

