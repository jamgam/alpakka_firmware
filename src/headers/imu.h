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
    #define IMU_CTRL6_G_1000 0b00000011  // Gyroscope value for 1000 dps.
    #define IMU_CTRL6_G_2000 0b00000100  // Gyroscope value for 2000 dps.
    // FIFO: gyro samples are batched at full ODR and read once per tick.
    #define IMU_FIFO_CTRL3 0x09  // FIFO batching rates address.
    #define IMU_FIFO_CTRL4 0x0A  // FIFO mode address.
    #define IMU_FIFO_STATUS1 0x1B  // FIFO unread record count address (bits 7:0, bit 8 in STATUS2).
    #define IMU_FIFO_DATA_OUT_TAG 0x78  // FIFO record read address (tag byte + 6 data bytes, auto-rollback).
    #define IMU_FIFO_CTRL3_G_7680 0b11000000  // Batch gyro at 7.68 kHz, accel not batched. // [BDR_GY3][BDR_GY2][BDR_GY1][BDR_GY0][BDR_XL3][BDR_XL2][BDR_XL1][BDR_XL0]
    #define IMU_FIFO_CTRL4_BYPASS 0b00000000  // FIFO disabled (entering bypass also flushes it).
    #define IMU_FIFO_CTRL4_STREAM 0b00000110  // Continuous mode, oldest records discarded when full.
    // More than two ticks' worth of records: the gyro was not read for a while
    // (disengaged), so the backlog is stale and slow to read; it is dropped.
    #define IMU_FIFO_STALE_RECORDS min(IMU_FIFO_MAX_RECORDS, (2 * 7680 / CFG_TICK_FREQUENCY) + 2)
    #define IMU_FIFO_TAG_GYRO 0x01  // Sensor id (tag byte bits 7:3) of gyro records.
    #define IMU_FIFO_MAX_RECORDS 36  // Max records read per tick, limited by the 255 byte SPI read (~8 expected at 7.68 kHz / 1 kHz tick, ~31 at 250 Hz tick).
    // At a tick at or above the ODR there is at most one new sample per tick,
    // so the FIFO (status read + burst, ~23 us per chip) buys nothing: read the
    // output registers of both chips at once instead (bus_spi_read_pair).
    #if CFG_TICK_FREQUENCY >= 7680
        #define IMU_DIRECT_READ 1
    #endif
#elif defined DEVICE_HAS_LSM6DS3
    // LSM6DS3
    #define IMU_CTRL1_XL_2G 0b10100000 // Accelerometer value for 2G range at 6.66 kHz ODR
    // Enables LPF2 at ODR/9=6664/9=~740 Hz cutoff. LSM6DSR uses ODR/4=6667/4=~1666 Hz cutoff. (close enough, feels fine)
    #define IMU_CTRL8_XL_LP 0b11000000 // [LPF2_EN][HPCF1][HPCF0][0][0][HP_SL_EN][0][LP_6D]
    #define IMU_CTRL2_G_125 0b10000010 // Gyroscope value for 125 dps at 1.66 kHz ODR
    #define IMU_CTRL2_G_500 0b10000100 // Gyroscope value for 500 dps at 1.66 kHz ODR
    #define IMU_CTRL2_G_1000 0b10001000 // Gyroscope value for 1000 dps at 1.66 kHz ODR
    #define IMU_CTRL2_G_2000 0b10001100 // Gyroscope value for 2000 dps at 1.66 kHz ODR
#else
    // LSM6DSR
    #define IMU_CTRL1_XL_2G 0b10100010  // Accelerometer value for 2G range. // [ODR3][ODR2][ODR1][ODR0][FS1][FS0][LPF2_EN][0]
    #define IMU_CTRL8_XL_LP 0b00000000  // Accelerometer value for low pass filter.
    #define IMU_CTRL2_G_125 0b10100010  // Gyroscope value for 125 dps at 6.66 kHz ODR
    #define IMU_CTRL2_G_500 0b10100100  // Gyroscope value for 500 dps at 6.66 kHz ODR
    #define IMU_CTRL2_G_1000 0b10101000  // Gyroscope value for 1000 dps at 6.66 kHz ODR
    #define IMU_CTRL2_G_2000 0b10101100  // Gyroscope value for 2000 dps at 6.66 kHz ODR
#endif

#define GYRO_USER_OFFSET_FACTOR 1.5

// Gyro range / fusion mode (config imu_fusion, Ctrl IMU_FUSION). SPLIT is the
// original dual gyro setup: IMU0 at 500 dps for range and IMU1 at 125 dps for
// resolution, crossfaded on speed. The AVG modes run both chips at the same
// range and average them on every axis, trading the 125 dps resolution for
// lower random noise and no crossfade. Calibration is always measured in SPLIT
// (its stored offsets are in those units) and rescaled for the other modes.
typedef enum _ImuFusion {
    IMU_FUSION_SPLIT = 0,
    IMU_FUSION_AVG_500,
    IMU_FUSION_AVG_1000,
    IMU_FUSION_AVG_2000,
    IMU_FUSION_COUNT,
} ImuFusion;

#define IMU_RANGE_SETTLE_MS 20  // Discarded after a range change.
#define IMU_NOISE_SETTLE_US 500000  // Ignored after a mode change before measuring.
#define IMU_NOISE_WINDOW_US 2000000  // Measured after a mode change.
#define IMU_NOISE_GAP_US 50000  // Longer without samples restarts the window.
#define IMU_NOISE_MAX_DPS 1.5  // Std deviation above this means it was moving.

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
// Reconfigure the gyro ranges for an ImuFusion mode, rescale the calibration to it,
// and start a noise measurement (logged once the controller has been still).
void imu_set_fusion(uint8_t mode);
const char* imu_fusion_name(uint8_t mode);

