// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pico/stdlib.h>
#include "imu.h"
#include "config.h"
#include "common.h"
#include "pin.h"
#include "bus.h"
#include "vector.h"
#include "logging.h"

uint8_t IMU0 = 0;
uint8_t IMU1 = 0;
float align_gyro_0[9] = IMU_ALIGN_DEFAULT;
float align_gyro_1[9] = IMU_ALIGN_DEFAULT;
double offset_gyro_0_x;
double offset_gyro_0_y;
double offset_gyro_0_z;
double offset_gyro_1_x;
double offset_gyro_1_y;
double offset_gyro_1_z;
double offset_accel_0_x;
double offset_accel_0_y;
double offset_accel_0_z;
double offset_accel_1_x;
double offset_accel_1_y;
double offset_accel_1_z;

void imu_channel_select() {
    Config *config = config_read();
    IMU0 = config->swap_gyros ? PIN_SPI_CS1 : PIN_SPI_CS0;
    IMU1 = config->swap_gyros ? PIN_SPI_CS0 : PIN_SPI_CS1;
}

#ifdef DEVICE_HAS_LSM6DSV
void imu_fifo_flush(uint8_t cs) {
    bus_spi_write(cs, IMU_FIFO_CTRL4, IMU_FIFO_CTRL4_BYPASS);
    bus_spi_write(cs, IMU_FIFO_CTRL4, IMU_FIFO_CTRL4_STREAM);
}
#endif

void imu_init_single(uint8_t cs, uint8_t gyro_conf) {
    uint8_t id = bus_spi_read_one(cs, IMU_READ | IMU_WHO_AM_I);
    bus_spi_write(cs, IMU_CTRL3_C, IMU_CTRL3_C_BDU);
    bus_spi_write(cs, IMU_CTRL1_XL, IMU_CTRL1_XL_2G);
    bus_spi_write(cs, IMU_CTRL8_XL, IMU_CTRL8_XL_LP);
    #ifdef DEVICE_HAS_LSM6DSV
        bus_spi_write(cs, IMU_CTRL9_XL, IMU_CTRL9_XL_LP);
        bus_spi_write(cs, IMU_CTRL2_G, IMU_CTRL2_G_ODR);
        bus_spi_write(cs, IMU_CTRL6_G, gyro_conf);
        bus_spi_write(cs, IMU_FIFO_CTRL4, IMU_FIFO_CTRL4_BYPASS);
        bus_spi_write(cs, IMU_FIFO_CTRL3, IMU_FIFO_CTRL3_G_7680);
        bus_spi_write(cs, IMU_FIFO_CTRL4, IMU_FIFO_CTRL4_STREAM);
    #else
        bus_spi_write(cs, IMU_CTRL2_G, gyro_conf);
    #endif
    uint8_t xl = bus_spi_read_one(cs, IMU_READ | IMU_CTRL1_XL);
    uint8_t g = bus_spi_read_one(cs, IMU_READ | IMU_CTRL2_G);
    info("  IMU cs=%i id=0x%02x xl=0b%08i g=0b%08i\n", cs, id, bin(xl), bin(g));
    #ifdef DEVICE_HAS_LSM6DSV
        uint8_t fifo = bus_spi_read_one(cs, IMU_READ | IMU_FIFO_CTRL4);
        info("  IMU cs=%i fifo=0b%08i\n", cs, bin(fifo));
    #endif
    if (id == 0x00) {
        warn("Gyro was not able to initialize\n");
        config_set_problem(PROBLEM_GYRO, true);
    }
}

void imu_init() {
    info("INIT: IMU\n");
    imu_channel_select();
    imu_load_calibration();
    #ifdef DEVICE_HAS_LSM6DSV
        imu_init_single(IMU0, IMU_CTRL6_G_500);
        imu_init_single(IMU1, IMU_CTRL6_G_125);
    #else
        imu_init_single(IMU0, IMU_CTRL2_G_500);
        imu_init_single(IMU1, IMU_CTRL2_G_125);
    #endif
}

void imu_power_off_single(uint8_t cs) {
    bus_spi_write(cs, IMU_CTRL1_XL, IMU_CTRL1_XL_OFF);
    bus_spi_write(cs, IMU_CTRL2_G, IMU_CTRL2_G_OFF);
    uint8_t xl = bus_spi_read_one(cs, IMU_READ | IMU_CTRL1_XL);
    uint8_t g = bus_spi_read_one(cs, IMU_READ | IMU_CTRL2_G);
    info("IMU cs=%i xl=0b%08i g=0b%08i\n", cs, bin(xl), bin(g));
}

void imu_power_off() {
    imu_power_off_single(IMU0);
    imu_power_off_single(IMU1);
}

// Map raw gyro chip axes to calibrated body axes: apply the per-chip
// alignment matrix, then subtract the (body-space) bias offsets.
Vector imu_gyro_vector(uint8_t cs, double x, double y, double z) {
    const float *m = (cs==PIN_SPI_CS0) ? align_gyro_0 : align_gyro_1;
    double offset_x = (cs==PIN_SPI_CS0) ? offset_gyro_0_x : offset_gyro_1_x;
    double offset_y = (cs==PIN_SPI_CS0) ? offset_gyro_0_y : offset_gyro_1_y;
    double offset_z = (cs==PIN_SPI_CS0) ? offset_gyro_0_z : offset_gyro_1_z;
    return (Vector){
        (m[0]*x + m[1]*y + m[2]*z) - offset_x,
        (m[3]*x + m[4]*y + m[5]*z) - offset_y,
        (m[6]*x + m[7]*y + m[8]*z) - offset_z,
    };
}

Vector imu_read_gyro_bits(uint8_t cs) {
    uint8_t buf[6];
    bus_spi_read(cs, IMU_READ | IMU_OUTX_L_G, buf, 6);
    int16_t x = (((int16_t)buf[1] << 8) | (int16_t)buf[0]);
    int16_t y = (((int16_t)buf[3] << 8) | (int16_t)buf[2]);
    int16_t z = (((int16_t)buf[5] << 8) | (int16_t)buf[4]);
    return imu_gyro_vector(cs, x, y, z);
}

// NOTE: The accel keeps the historical hardcoded axis mapping for now; it only
// feeds the slow gravity correction, where residual misalignment is harmless.
// Unify with the per-chip alignment matrices when calibration estimates them.
Vector imu_read_accel_bits(uint8_t cs) {
    uint8_t buf[6];
    bus_spi_read(cs, IMU_READ | IMU_OUTX_L_XL, buf, 6);
    int16_t x = (((int16_t)buf[1] << 8) | (int16_t)buf[0]);
    int16_t y = (((int16_t)buf[3] << 8) | (int16_t)buf[2]);
    int16_t z = (((int16_t)buf[5] << 8) | (int16_t)buf[4]);
    double offset_x = (cs==PIN_SPI_CS0) ? offset_accel_0_x : offset_accel_1_x;
    double offset_y = (cs==PIN_SPI_CS0) ? offset_accel_0_y : offset_accel_1_y;
    double offset_z = (cs==PIN_SPI_CS0) ? offset_accel_0_z : offset_accel_1_z;
    #if defined DEVICE_ALPAKKA_V0
        return (Vector){
            (double)x - offset_x,
            (double)y - offset_y,
            (double)z - offset_z,
        };
    #elif defined DEVICE_ALPAKKA_LITE
        return (Vector){
            -(double)x - offset_x,
            (double)y - offset_y,
            -(double)z - offset_z,
        };
    #else /* DEVICE_ALPAKKA_V1 */
        return (Vector){
            -(double)x - offset_x,
            -(double)y - offset_y,
            (double)z - offset_z,
        };
    #endif
}

#ifdef DEVICE_HAS_LSM6DSV
// Read and average every unread gyro sample batched in the FIFO since the
// previous tick (~8 samples at 7.68 kHz ODR and 1 kHz tick).
Vector imu_read_gyro_fifo(uint8_t cs) {
    // Unread record count (9 bits across both status registers).
    uint8_t status[2];
    bus_spi_read(cs, IMU_READ | IMU_FIFO_STATUS1, status, 2);
    uint16_t count = status[0] | ((status[1] & 0b1) << 8);
    if (count == 0) return imu_read_gyro_bits(cs);
    if (count > IMU_FIFO_MAX_RECORDS) {
        // Stale backlog (stalled tick): discard it and take a fresh sample.
        imu_fifo_flush(cs);
        return imu_read_gyro_bits(cs);
    }
    // Each record is a tag byte followed by 6 data bytes; the read address
    // rolls back to the tag register automatically during burst reads.
    uint8_t buf[IMU_FIFO_MAX_RECORDS * 7];
    bus_spi_read(cs, IMU_READ | IMU_FIFO_DATA_OUT_TAG, buf, count * 7);
    double x = 0;
    double y = 0;
    double z = 0;
    uint16_t valid = 0;
    for(uint16_t i=0; i<count; i++) {
        uint8_t *record = &buf[i * 7];
        if ((record[0] >> 3) != IMU_FIFO_TAG_GYRO) continue;
        x += (int16_t)(((int16_t)record[2] << 8) | (int16_t)record[1]);
        y += (int16_t)(((int16_t)record[4] << 8) | (int16_t)record[3]);
        z += (int16_t)(((int16_t)record[6] << 8) | (int16_t)record[5]);
        valid++;
    }
    if (valid == 0) return imu_read_gyro_bits(cs);
    return imu_gyro_vector(cs, x/valid, y/valid, z/valid);
}
#endif

Vector imu_read_gyro_burst(uint8_t cs, uint8_t samples) {
    double x = 0;
    double y = 0;
    double z = 0;
    for(uint8_t i=0; i<samples; i++) {
        Vector sample = imu_read_gyro_bits(cs);
        x += sample.x;
        y += sample.y;
        z += sample.z;
    }
    x /= samples;
    y /= samples;
    z /= samples;
    return (Vector){x, y, z};
}

Vector imu_read_gyro() {
    #ifdef DEVICE_HAS_LSM6DSV
        Vector gyro0 = imu_read_gyro_fifo(IMU0);
        Vector gyro1 = imu_read_gyro_fifo(IMU1);
    #else
        Vector gyro0 = imu_read_gyro_burst(IMU0, CFG_IMU_TICK_SAMPLES/8*1);
        Vector gyro1 = imu_read_gyro_burst(IMU1, CFG_IMU_TICK_SAMPLES/8*7);
    #endif
    double weight = max(abs(gyro1.x), abs(gyro1.y)) / 32768.0;
    double weight_0 = ramp_mid(weight, 0.2);
    double weight_1 = 1 - weight_0;
    double x = (gyro0.x * weight_0) + (gyro1.x * weight_1 / 4);
    double y = (gyro0.y * weight_0) + (gyro1.y * weight_1 / 4);
    double z = (gyro0.z * weight_0) + (gyro1.z * weight_1 / 4);
    return (Vector){x, y, z};
}

Vector imu_read_accel() {
    Vector accel0 = imu_read_accel_bits(IMU0);
    Vector accel1 = imu_read_accel_bits(IMU1);
    return (Vector){
        (accel0.x + accel1.x) / 2,
        (accel0.y + accel1.y) / 2,
        (accel0.z + accel1.z) / 2
    };
}

void imu_calibrate_single(uint8_t cs, bool mode, double* x, double* y, double* z) {
    char *mode_str = mode ? "accel" : "gyro";
    info("IMU: cs=%i calibrating %s...\n", cs, mode_str);
    double sum_x = 0;
    double sum_y = 0;
    double sum_z = 0;
    // Determine number of samples.
    uint32_t nsamples;
    if (mode==1) {
        nsamples = CFG_CALIBRATION_SAMPLES_ACCEL;
    } else {
        nsamples = CFG_CALIBRATION_SAMPLES_GYRO;
        Config *config = config_read();
        if (config->long_calibration) {
            nsamples *= CFG_CALIBRATION_LONG_FACTOR;
        }
    }
    // Sampling.
    uint32_t i = 0;
    info("| 0%%%*s100%% |\n", CFG_CALIBRATION_PROGRESS_BAR - 10, "");
    while(i < nsamples) {
        Vector sample = mode ? imu_read_accel_bits(cs) : imu_read_gyro_bits(cs);
        sum_x += sample.x;
        sum_y += sample.y;
        sum_z += sample.z;
        i++;
        if (!(i % (nsamples / CFG_CALIBRATION_PROGRESS_BAR))) info("=");
    }
    // Average.
    *x = sum_x / nsamples;
    *y = sum_y / nsamples;
    *z = sum_z / nsamples;
    // Assuming the resting state of the controller is having a vector of 1G
    // pointing down. (Newton's fault for inventing the gravity /jk).
    if (mode==1) *z -= BIT_14;
    info("\nIMU: cs=%i %s calibrated x=%.02f y=%.02f z=%.02f\n", cs, mode_str, *x, *y, *z);
}

void imu_load_calibration() {
    Config *config = config_read();
    memcpy(align_gyro_0, config->align_gyro_0, sizeof(align_gyro_0));
    memcpy(align_gyro_1, config->align_gyro_1, sizeof(align_gyro_1));
    offset_gyro_0_x = config->offset_gyro_0_x - (config->offset_gyro_user_x * GYRO_USER_OFFSET_FACTOR);
    offset_gyro_0_y = config->offset_gyro_0_y - (config->offset_gyro_user_y * GYRO_USER_OFFSET_FACTOR);
    offset_gyro_0_z = config->offset_gyro_0_z - (config->offset_gyro_user_z * GYRO_USER_OFFSET_FACTOR);
    offset_gyro_1_x = config->offset_gyro_1_x - (config->offset_gyro_user_x * GYRO_USER_OFFSET_FACTOR);
    offset_gyro_1_y = config->offset_gyro_1_y - (config->offset_gyro_user_y * GYRO_USER_OFFSET_FACTOR);
    offset_gyro_1_z = config->offset_gyro_1_z - (config->offset_gyro_user_z * GYRO_USER_OFFSET_FACTOR);
    offset_accel_0_x = config->offset_accel_0_x;
    offset_accel_0_y = config->offset_accel_0_y;
    offset_accel_0_z = config->offset_accel_0_z;
    offset_accel_1_x = config->offset_accel_1_x;
    offset_accel_1_y = config->offset_accel_1_y;
    offset_accel_1_z = config->offset_accel_1_z;
}

void imu_reset_calibration() {
    offset_gyro_0_x = 0;
    offset_gyro_0_y = 0;
    offset_gyro_0_z = 0;
    offset_gyro_1_x = 0;
    offset_gyro_1_y = 0;
    offset_gyro_1_z = 0;
    offset_accel_0_x = 0;
    offset_accel_0_y = 0;
    offset_accel_0_z = 0;
    offset_accel_1_x = 0;
    offset_accel_1_y = 0;
    offset_accel_1_z = 0;
}

void imu_calibrate() {
    config_set_gyro_user_offset(0, 0, 0);
    imu_reset_calibration();
    imu_calibrate_single(PIN_SPI_CS0, 0, &offset_gyro_0_x, &offset_gyro_0_y, &offset_gyro_0_z);
    imu_calibrate_single(PIN_SPI_CS1, 0, &offset_gyro_1_x, &offset_gyro_1_y, &offset_gyro_1_z);
    imu_calibrate_single(PIN_SPI_CS0, 1, &offset_accel_0_x, &offset_accel_0_y, &offset_accel_0_z);
    imu_calibrate_single(PIN_SPI_CS1, 1, &offset_accel_1_x, &offset_accel_1_y, &offset_accel_1_z);
    config_set_gyro_offset(
        offset_gyro_0_x,
        offset_gyro_0_y,
        offset_gyro_0_z,
        offset_gyro_1_x,
        offset_gyro_1_y,
        offset_gyro_1_z
    );
    config_set_accel_offset(
        offset_accel_0_x,
        offset_accel_0_y,
        offset_accel_0_z,
        offset_accel_1_x,
        offset_accel_1_y,
        offset_accel_1_z
    );
    imu_load_calibration();
    #ifdef DEVICE_HAS_LSM6DSV
        // Discard samples batched while calibrating.
        imu_fifo_flush(PIN_SPI_CS0);
        imu_fifo_flush(PIN_SPI_CS1);
    #endif
}
