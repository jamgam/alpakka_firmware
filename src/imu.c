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

// Raw chip-frame readings (no alignment, no offsets), used by calibration.
Vector imu_read_gyro_raw(uint8_t cs) {
    uint8_t buf[6];
    bus_spi_read(cs, IMU_READ | IMU_OUTX_L_G, buf, 6);
    int16_t x = (((int16_t)buf[1] << 8) | (int16_t)buf[0]);
    int16_t y = (((int16_t)buf[3] << 8) | (int16_t)buf[2]);
    int16_t z = (((int16_t)buf[5] << 8) | (int16_t)buf[4]);
    return (Vector){x, y, z};
}

Vector imu_read_accel_raw(uint8_t cs) {
    uint8_t buf[6];
    bus_spi_read(cs, IMU_READ | IMU_OUTX_L_XL, buf, 6);
    int16_t x = (((int16_t)buf[1] << 8) | (int16_t)buf[0]);
    int16_t y = (((int16_t)buf[3] << 8) | (int16_t)buf[2]);
    int16_t z = (((int16_t)buf[5] << 8) | (int16_t)buf[4]);
    return (Vector){x, y, z};
}

Vector imu_read_gyro_bits(uint8_t cs) {
    Vector raw = imu_read_gyro_raw(cs);
    return imu_gyro_vector(cs, raw.x, raw.y, raw.z);
}

// NOTE: The accel keeps the historical hardcoded axis mapping for now; it only
// feeds the slow gravity correction, where residual misalignment is harmless.
// Unify with the per-chip alignment matrices when calibration estimates them.
Vector imu_read_accel_bits(uint8_t cs) {
    Vector raw = imu_read_accel_raw(cs);
    double offset_x = (cs==PIN_SPI_CS0) ? offset_accel_0_x : offset_accel_1_x;
    double offset_y = (cs==PIN_SPI_CS0) ? offset_accel_0_y : offset_accel_1_y;
    double offset_z = (cs==PIN_SPI_CS0) ? offset_accel_0_z : offset_accel_1_z;
    #if defined DEVICE_ALPAKKA_V0
        return (Vector){
            raw.x - offset_x,
            raw.y - offset_y,
            raw.z - offset_z,
        };
    #elif defined DEVICE_ALPAKKA_LITE
        return (Vector){
            -raw.x - offset_x,
            raw.y - offset_y,
            -raw.z - offset_z,
        };
    #else /* DEVICE_ALPAKKA_V1 */
        return (Vector){
            -raw.x - offset_x,
            -raw.y - offset_y,
            raw.z - offset_z,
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
    // fabs, not abs: these are doubles, and the integer abs() truncates them
    // (and would discard everything below one raw unit).
    double mag_x = fabs(gyro1.x);
    double mag_y = fabs(gyro1.y);
    double weight = max(mag_x, mag_y) / 32768.0;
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

// Average of raw chip-frame readings (used by calibration).
Vector imu_calibrate_raw_mean(uint8_t cs, bool accel_mode, uint32_t nsamples) {
    info("IMU: cs=%i measuring %s rest average...\n", cs, accel_mode ? "accel" : "gyro");
    double sum_x = 0;
    double sum_y = 0;
    double sum_z = 0;
    info("| 0%%%*s100%% |\n", CFG_CALIBRATION_PROGRESS_BAR - 10, "");
    for(uint32_t i=1; i<=nsamples; i++) {
        Vector sample = accel_mode ? imu_read_accel_raw(cs) : imu_read_gyro_raw(cs);
        sum_x += sample.x;
        sum_y += sample.y;
        sum_z += sample.z;
        if (!(i % (nsamples / CFG_CALIBRATION_PROGRESS_BAR))) info("=");
    }
    info("\n");
    return (Vector){sum_x/nsamples, sum_y/nsamples, sum_z/nsamples};
}

// Row-major 3x3 double matrix helpers (calibration math).
static Vector mat3_apply(const double m[9], Vector v) {
    return (Vector){
        m[0]*v.x + m[1]*v.y + m[2]*v.z,
        m[3]*v.x + m[4]*v.y + m[5]*v.z,
        m[6]*v.x + m[7]*v.y + m[8]*v.z,
    };
}

#ifdef DEVICE_ALPAKKA_LITE
static void mat3_multiply(const double a[9], const double b[9], double out[9]) {
    for(uint8_t r=0; r<3; r++) {
        for(uint8_t c=0; c<3; c++) {
            out[r*3+c] = a[r*3+0]*b[c] + a[r*3+1]*b[3+c] + a[r*3+2]*b[6+c];
        }
    }
}

static double mat3_det(const double m[9]) {
    return (
        m[0] * (m[4]*m[8] - m[5]*m[7]) -
        m[1] * (m[3]*m[8] - m[5]*m[6]) +
        m[2] * (m[3]*m[7] - m[4]*m[6])
    );
}

static bool mat3_invert(const double m[9], double out[9]) {
    double det = mat3_det(m);
    if (fabs(det) < 1e-20) return false;
    double inv_det = 1.0 / det;
    out[0] =  (m[4]*m[8] - m[5]*m[7]) * inv_det;
    out[1] = -(m[1]*m[8] - m[2]*m[7]) * inv_det;
    out[2] =  (m[1]*m[5] - m[2]*m[4]) * inv_det;
    out[3] = -(m[3]*m[8] - m[5]*m[6]) * inv_det;
    out[4] =  (m[0]*m[8] - m[2]*m[6]) * inv_det;
    out[5] = -(m[0]*m[5] - m[2]*m[3]) * inv_det;
    out[6] =  (m[3]*m[7] - m[4]*m[6]) * inv_det;
    out[7] = -(m[0]*m[7] - m[1]*m[6]) * inv_det;
    out[8] =  (m[0]*m[4] - m[1]*m[3]) * inv_det;
    return true;
}

// Replace a matrix with its nearest rotation matrix (polar decomposition by
// Newton iteration), removing scale and shear.
static bool mat3_to_rotation(double m[9]) {
    if (mat3_det(m) <= 0) return false;
    for(uint8_t i=0; i<8; i++) {
        double inv[9];
        if (!mat3_invert(m, inv)) return false;
        for(uint8_t r=0; r<3; r++) {
            for(uint8_t c=0; c<3; c++) {
                m[r*3+c] = (m[r*3+c] + inv[c*3+r]) / 2;
            }
        }
    }
    return true;
}

#define CAL_ALIGN_CLIP 30000  // Reject sample pairs with any axis near gyro full scale.
#define CAL_ALIGN_MIN_SAMPLES 8000  // Valid sample pairs required.
#define CAL_ALIGN_MIN_RMS 1000  // Required excitation per chip-0 axis (~15 dps).
#define CAL_ALIGN_TIMEOUT_US 60000000  // One minute.
#define CAL_ALIGN_MAX_TILT_COS 0.9063  // Max 25 degrees between measured and nominal vertical.
#define CAL_ALIGN_MAX_RELATIVE_TRACE (1 + 2 * 0.8660)  // Max 30 degrees between the two chips.

// Estimate per-chip alignment matrices (chip frame -> body frame):
// - The user waves the controller; a least-squares fit over simultaneous
//   samples gives the rotation between the two chips (sub-degree accuracy).
// - Gravity measured at rest (up_0, chip frame) is rotated onto the nearest
//   nominal body axis, removing mount tilt while preserving the axis
//   conventions encoded in the nominal (default) matrix.
static bool imu_calibrate_alignment(Vector bias_0, Vector bias_1, Vector up_0, double m0[9], double m1[9]) {
    info("CALIBRATION: Alignment: wave the controller in slow wide figure-eights\n");
    double sxx[9] = {0,};
    double syx[9] = {0,};
    uint32_t nvalid = 0;
    uint32_t nclipped = 0;
    uint32_t start = time_us_32();
    uint32_t last_report = start;
    while(true) {
        uint32_t now = time_us_32();
        if ((now - start) > CAL_ALIGN_TIMEOUT_US) {
            warn("IMU: alignment sampling timed out\n");
            return false;
        }
        Vector raw_0 = imu_read_gyro_raw(PIN_SPI_CS0);
        Vector raw_1 = imu_read_gyro_raw(PIN_SPI_CS1);
        if (
            fabs(raw_0.x) > CAL_ALIGN_CLIP || fabs(raw_0.y) > CAL_ALIGN_CLIP || fabs(raw_0.z) > CAL_ALIGN_CLIP ||
            fabs(raw_1.x) > CAL_ALIGN_CLIP || fabs(raw_1.y) > CAL_ALIGN_CLIP || fabs(raw_1.z) > CAL_ALIGN_CLIP
        ) {
            nclipped++;
        } else {
            double xs[3] = {raw_0.x - bias_0.x, raw_0.y - bias_0.y, raw_0.z - bias_0.z};
            double ys[3] = {raw_1.x - bias_1.x, raw_1.y - bias_1.y, raw_1.z - bias_1.z};
            for(uint8_t r=0; r<3; r++) {
                for(uint8_t c=0; c<3; c++) {
                    sxx[r*3+c] += xs[r] * xs[c];
                    syx[r*3+c] += ys[r] * xs[c];
                }
            }
            nvalid++;
        }
        // Report progress and check completion once per second.
        if ((now - last_report) > 1000000) {
            last_report = now;
            uint32_t n = nvalid ? nvalid : 1;
            double rms_x = sqrt(sxx[0] / n);
            double rms_y = sqrt(sxx[4] / n);
            double rms_z = sqrt(sxx[8] / n);
            double px = rms_x / CAL_ALIGN_MIN_RMS * 100;
            double py = rms_y / CAL_ALIGN_MIN_RMS * 100;
            double pz = rms_z / CAL_ALIGN_MIN_RMS * 100;
            if (px > 100) px = 100;
            if (py > 100) py = 100;
            if (pz > 100) pz = 100;
            info("  motion x=%.0f%% y=%.0f%% z=%.0f%% (too fast: %lu%%)\n",
                px, py, pz,
                (unsigned long)(nclipped * 100 / (nvalid + nclipped + 1))
            );
            if (
                nvalid >= CAL_ALIGN_MIN_SAMPLES &&
                px >= 100 && py >= 100 && pz >= 100
            ) break;
        }
        sleep_us(500);
    }
    // Relative rotation chip0 -> chip1: least squares fit, then nearest
    // rotation (drops the 500/125 dps range ratio and noise).
    double sxx_inv[9];
    if (!mat3_invert(sxx, sxx_inv)) return false;
    double relative[9];
    mat3_multiply(syx, sxx_inv, relative);
    if (!mat3_to_rotation(relative)) return false;
    double trace = relative[0] + relative[4] + relative[8];
    if (trace < CAL_ALIGN_MAX_RELATIVE_TRACE) {
        warn("IMU: alignment relative rotation out of range\n");
        return false;
    }
    // Tilt correction for chip 0: rotate the measured vertical onto the
    // nearest nominal body axis.
    double m_nom[9] = IMU_ALIGN_DEFAULT;
    Vector w = vector_normalize(mat3_apply(m_nom, up_0));
    double wv[3] = {w.x, w.y, w.z};
    uint8_t major = 0;
    if (fabs(wv[1]) > fabs(wv[major])) major = 1;
    if (fabs(wv[2]) > fabs(wv[major])) major = 2;
    double cos_tilt = fabs(wv[major]);
    if (cos_tilt < CAL_ALIGN_MAX_TILT_COS) {
        warn("IMU: alignment tilt out of range\n");
        return false;
    }
    Vector e = {0, 0, 0};
    if (major == 0) e.x = wv[0] > 0 ? 1 : -1;
    if (major == 1) e.y = wv[1] > 0 ? 1 : -1;
    if (major == 2) e.z = wv[2] > 0 ? 1 : -1;
    Vector axis = vector_cross_product(w, e);
    double sin_tilt = vector_lenght(axis);
    double rcorr[9] = {1,0,0, 0,1,0, 0,0,1};
    if (sin_tilt > 1e-9) {
        double kx = axis.x / sin_tilt;
        double ky = axis.y / sin_tilt;
        double kz = axis.z / sin_tilt;
        double c = cos_tilt;
        double s = sin_tilt;
        double t = 1 - c;
        rcorr[0] = c + t*kx*kx;    rcorr[1] = t*kx*ky - s*kz; rcorr[2] = t*kx*kz + s*ky;
        rcorr[3] = t*ky*kx + s*kz; rcorr[4] = c + t*ky*ky;    rcorr[5] = t*ky*kz - s*kx;
        rcorr[6] = t*kz*kx - s*ky; rcorr[7] = t*kz*ky + s*kx; rcorr[8] = c + t*kz*kz;
    }
    mat3_multiply(rcorr, m_nom, m0);
    // Chip 1 alignment: chip 0 alignment composed with the transposed
    // (inverted) relative rotation.
    double relative_t[9] = {
        relative[0], relative[3], relative[6],
        relative[1], relative[4], relative[7],
        relative[2], relative[5], relative[8],
    };
    mat3_multiply(m0, relative_t, m1);
    info("IMU: alignment tilt=%.2fdeg relative=%.2fdeg\n",
        degrees(acos(cos_tilt)),
        degrees(acos((trace - 1) / 2))
    );
    info("IMU: align cs0 [%.3f %.3f %.3f | %.3f %.3f %.3f | %.3f %.3f %.3f]\n",
        m0[0], m0[1], m0[2], m0[3], m0[4], m0[5], m0[6], m0[7], m0[8]);
    info("IMU: align cs1 [%.3f %.3f %.3f | %.3f %.3f %.3f | %.3f %.3f %.3f]\n",
        m1[0], m1[1], m1[2], m1[3], m1[4], m1[5], m1[6], m1[7], m1[8]);
    return true;
}

#define CAL_WAVE_PROMPT_US 6000000  // Window to opt into alignment by picking the controller up.
#define CAL_WAVE_TRIGGER 2000  // Raw units on the 500 dps chip (~35 dps) counts as deliberate motion.

// Alignment encodes mounting geometry and does not drift, so it is opt-in:
// after the bias phase the user either keeps the controller still (quick
// calibration, stored matrices kept) or picks it up to redo alignment.
static bool imu_wait_for_wave(Vector bias_0) {
    info("CALIBRATION: Keep still for quick calibration, or wave now to recalibrate alignment\n");
    uint32_t start = time_us_32();
    uint8_t moving = 0;
    while((time_us_32() - start) < CAL_WAVE_PROMPT_US) {
        Vector raw = imu_read_gyro_raw(PIN_SPI_CS0);
        bool motion = (
            fabs(raw.x - bias_0.x) > CAL_WAVE_TRIGGER ||
            fabs(raw.y - bias_0.y) > CAL_WAVE_TRIGGER ||
            fabs(raw.z - bias_0.z) > CAL_WAVE_TRIGGER
        );
        moving = motion ? moving + 1 : 0;
        if (moving >= 3) return true;
        sleep_us(1000);
    }
    info("IMU: quick calibration, keeping stored alignment matrices\n");
    return false;
}

#define CAL_REST_GYRO_THRESHOLD 150  // Raw units on the 500 dps chip (~2.6 dps).
#define CAL_REST_HOLD_US 1500000  // Quiet time required to count as at rest.
#define CAL_REST_TIMEOUT_US 30000000  // Give up waiting after this long.

// Wait until the controller is back at rest (gyro quiet for a sustained
// window) so the accel offsets are measured flat on the table, not in hand.
static bool imu_wait_for_rest(Vector bias_0) {
    info("CALIBRATION: Alignment done, place the controller flat on the table\n");
    uint32_t start = time_us_32();
    uint32_t still_since = 0;
    bool still = false;
    while(true) {
        uint32_t now = time_us_32();
        if ((now - start) > CAL_REST_TIMEOUT_US) return false;
        Vector raw = imu_read_gyro_raw(PIN_SPI_CS0);
        bool quiet = (
            fabs(raw.x - bias_0.x) < CAL_REST_GYRO_THRESHOLD &&
            fabs(raw.y - bias_0.y) < CAL_REST_GYRO_THRESHOLD &&
            fabs(raw.z - bias_0.z) < CAL_REST_GYRO_THRESHOLD
        );
        if (!quiet) {
            still = false;
        } else if (!still) {
            still = true;
            still_since = now;
        } else if ((now - still_since) > CAL_REST_HOLD_US) {
            info("IMU: rest detected\n");
            return true;
        }
        sleep_us(1000);
    }
}
#endif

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
    // Gyro bias in chip frame (also feeds the alignment fit).
    uint32_t nsamples = CFG_CALIBRATION_SAMPLES_GYRO;
    if (config_read()->long_calibration) {
        nsamples *= CFG_CALIBRATION_LONG_FACTOR;
    }
    Vector bias_0 = imu_calibrate_raw_mean(PIN_SPI_CS0, false, nsamples);
    Vector bias_1 = imu_calibrate_raw_mean(PIN_SPI_CS1, false, nsamples);
    #ifdef DEVICE_ALPAKKA_LITE
        // Gravity direction in chip frame (pose reference for alignment).
        Vector up_0 = vector_normalize(
            imu_calibrate_raw_mean(PIN_SPI_CS0, true, CFG_CALIBRATION_SAMPLES_ACCEL / 4)
        );
        // Alignment is opt-in (it does not drift): the user picks the
        // controller up to redo it, or keeps still for a quick calibration.
        bool waved = imu_wait_for_wave(bias_0);
        if (waved) {
            double m0[9];
            double m1[9];
            if (imu_calibrate_alignment(bias_0, bias_1, up_0, m0, m1)) {
                float f0[9];
                float f1[9];
                for(uint8_t i=0; i<9; i++) {
                    f0[i] = m0[i];
                    f1[i] = m1[i];
                }
                config_set_gyro_align(0, f0);
                config_set_gyro_align(1, f1);
            } else {
                warn("IMU: alignment not updated, keeping stored matrices\n");
            }
        }
    #endif
    // Convert the chip-frame bias into body-frame offsets using the
    // (possibly just updated) alignment matrices. Only the matrices are
    // refreshed here: offsets must stay zeroed until re-measured.
    Config *config = config_read();
    memcpy(align_gyro_0, config->align_gyro_0, sizeof(align_gyro_0));
    memcpy(align_gyro_1, config->align_gyro_1, sizeof(align_gyro_1));
    double a0[9];
    double a1[9];
    for(uint8_t i=0; i<9; i++) {
        a0[i] = align_gyro_0[i];
        a1[i] = align_gyro_1[i];
    }
    Vector offset_0 = mat3_apply(a0, bias_0);
    Vector offset_1 = mat3_apply(a1, bias_1);
    info("IMU: cs=%i gyro calibrated x=%.02f y=%.02f z=%.02f\n", PIN_SPI_CS0, offset_0.x, offset_0.y, offset_0.z);
    info("IMU: cs=%i gyro calibrated x=%.02f y=%.02f z=%.02f\n", PIN_SPI_CS1, offset_1.x, offset_1.y, offset_1.z);
    config_set_gyro_offset(
        offset_0.x,
        offset_0.y,
        offset_0.z,
        offset_1.x,
        offset_1.y,
        offset_1.z
    );
    // Accel offsets must be measured at rest. After the wave phase the
    // controller is in hand, so wait until it is back on the table. In the
    // quick path it never left the table.
    #ifdef DEVICE_ALPAKKA_LITE
        bool at_rest = waved ? imu_wait_for_rest(bias_0) : true;
    #else
        bool at_rest = true;
    #endif
    if (at_rest) {
        imu_calibrate_single(PIN_SPI_CS0, 1, &offset_accel_0_x, &offset_accel_0_y, &offset_accel_0_z);
        imu_calibrate_single(PIN_SPI_CS1, 1, &offset_accel_1_x, &offset_accel_1_y, &offset_accel_1_z);
        config_set_accel_offset(
            offset_accel_0_x,
            offset_accel_0_y,
            offset_accel_0_z,
            offset_accel_1_x,
            offset_accel_1_y,
            offset_accel_1_z
        );
    } else {
        warn("IMU: rest not detected, keeping stored accel offsets\n");
    }
    imu_load_calibration();
    #ifdef DEVICE_HAS_LSM6DSV
        // Discard samples batched while calibrating.
        imu_fifo_flush(PIN_SPI_CS0);
        imu_fifo_flush(PIN_SPI_CS1);
    #endif
}
