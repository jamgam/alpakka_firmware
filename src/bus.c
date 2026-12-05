// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <hardware/gpio.h>
#include <hardware/i2c.h>
#include <hardware/spi.h>
#include "bus.h"
#include "config.h"
#include "pin.h"
#include "common.h"
#include "logging.h"

uint16_t io_cache_0;
uint16_t io_cache_1;

int8_t bus_i2c_acknowledge(uint8_t device) {
    uint8_t buf = 0;
    return i2c_read_blocking(I2C_CHANNEL, device, &buf, 1, false);
}

void bus_i2c_read(uint8_t device, uint8_t reg, uint8_t *buf, uint8_t len) {
    i2c_write_blocking(I2C_CHANNEL, device, &reg, 1, true);
    i2c_read_blocking(I2C_CHANNEL, device, buf, len, false);
}

uint8_t bus_i2c_read_one(uint8_t device, uint8_t reg) {
    uint8_t buf[1] = {0};
    bus_i2c_read(device, reg, buf, 1);
    return buf[0];
}

uint16_t bus_i2c_read_two(uint8_t device, uint8_t reg) {
    uint16_t buf[1] = {0};
    bus_i2c_read(device, reg, (uint8_t*)&buf, 2);
    return buf[0];
}

void bus_i2c_write(uint8_t device, uint8_t reg, uint8_t value) {
    uint8_t data[] = {reg, value};
    i2c_write_blocking(I2C_CHANNEL, device, data, 2, false);
}

Tristate bus_i2c_io_tristate(uint8_t index) {
    bus_i2c_write(I2C_IO_0, I2C_IO_REG_PULL_DIR+1, 0b00000000);
    bool down = bus_i2c_io_read(I2C_IO_0, index);
    bus_i2c_write(I2C_IO_0, I2C_IO_REG_PULL_DIR+1, 0b11111111);
    bool up = bus_i2c_io_read(I2C_IO_0, index);
    if ( up !=  down) return TRIESTATE_FLOAT;
    if (!up && !down) return TRIESTATE_DOWN;
    if ( up &&  down) return TRIESTATE_UP;
    return TRIESTATE_FLOAT;  // Prevent undefined behavior.
}

void bus_i2c_io_pcb_gen_determine() {
    printf("Bus: I2C determine PCB gen\n");
    #if defined DEVICE_DONGLE || defined DEVICE_LLAMA
        config_set_pcb_gen(0);
    #elif defined DEVICE_ALPAKKA_V0
        bus_i2c_write(I2C_IO_0, I2C_IO_REG_POLARITY+1, 0b00000000);
        bus_i2c_write(I2C_IO_0, I2C_IO_REG_PULL+1,     0b11111111);
        Tristate value_0 = bus_i2c_io_tristate(PIN_PCBGEN_0 - PIN_GROUP_IO_0);
        // NOTE: Use a ternary mask if versions go over 3.
        // See https://github.com/inputlabs/alpakka_pcb/blob/main/generations.md
        config_set_pcb_gen(value_0);
    #elif defined DEVICE_ALPAKKA_V1
        config_set_pcb_gen(0);
    #endif
}

void bus_i2c_io_cache_update() {
    #ifndef DEVICE_ALPAKKA_LITE
        io_cache_0 = bus_i2c_read_two(I2C_IO_0, I2C_IO_REG_INPUT);
        io_cache_1 = bus_i2c_read_two(I2C_IO_1, I2C_IO_REG_INPUT);
    #endif
}

bool bus_i2c_io_cache_read(uint8_t device_index, uint8_t bit_index) {
    return (device_index ? io_cache_1 : io_cache_0) & (1 << bit_index);
}

bool bus_i2c_io_read(uint8_t device_id, uint8_t bit_index) {
    uint16_t value = bus_i2c_read_two(device_id, I2C_IO_REG_INPUT);
    return value & (1 << bit_index);
}

void bus_spi_write_32(uint8_t cs, uint8_t reg, uint8_t buf[32]) {
    gpio_put(cs, false);
    uint8_t regbuf[33] = {reg};
    memcpy(&regbuf[1], buf, 32);
    spi_write_blocking(GET_SPI_CHANNEL(cs), regbuf, 33);
    gpio_put(cs, true);
}

void bus_spi_write(uint8_t cs, uint8_t reg, uint8_t value) {
    gpio_put(cs, false);
    uint8_t tuple[2] = {reg, value};
    spi_write_blocking(GET_SPI_CHANNEL(cs), tuple, 2);
    gpio_put(cs, true);
}

void bus_spi_read(uint8_t cs, uint8_t reg, uint8_t *buf, uint8_t size) {
    gpio_put(cs, false);
    // reg |= 0b10000000;  // Read byte.  // TODO fix IO expander read/write byte
    spi_write_blocking(GET_SPI_CHANNEL(cs), &reg, 1);
    spi_read_blocking(GET_SPI_CHANNEL(cs), 0, buf, size);
    gpio_put(cs, true);
}

// Two reads of the same size on chips on different SPI peripherals, clocked
// out at the same time, so both take as long as one. Feeds both FIFOs by hand
// (never more than a FIFO's worth in flight, like spi_write_read_blocking).
// Chips sharing a peripheral are read one after the other.
void bus_spi_read_pair(
    uint8_t cs_a, uint8_t reg_a, uint8_t *buf_a,
    uint8_t cs_b, uint8_t reg_b, uint8_t *buf_b,
    uint8_t size
) {
    spi_inst_t *spi_a = GET_SPI_CHANNEL(cs_a);
    spi_inst_t *spi_b = GET_SPI_CHANNEL(cs_b);
    if (spi_a == spi_b) {
        bus_spi_read(cs_a, reg_a, buf_a, size);
        bus_spi_read(cs_b, reg_b, buf_b, size);
        return;
    }
    spi_hw_t *hw[2] = {spi_get_hw(spi_a), spi_get_hw(spi_b)};
    uint8_t reg[2] = {reg_a, reg_b};
    uint8_t *buf[2] = {buf_a, buf_b};
    uint16_t len = size + 1;  // Register byte, then the data.
    uint16_t tx[2] = {0, 0};
    uint16_t rx[2] = {0, 0};
    gpio_put(cs_a, false);
    gpio_put(cs_b, false);
    while (rx[0] < len || rx[1] < len) {
        for(uint8_t i=0; i<2; i++) {
            bool can_tx = (
                tx[i] < len &&
                (tx[i] - rx[i]) < 8 &&
                (hw[i]->sr & SPI_SSPSR_TNF_BITS)
            );
            if (can_tx) {
                hw[i]->dr = (tx[i] == 0) ? reg[i] : 0;
                tx[i]++;
            }
            if (rx[i] < len && (hw[i]->sr & SPI_SSPSR_RNE_BITS)) {
                uint8_t value = (uint8_t)hw[i]->dr;
                if (rx[i] > 0) buf[i][rx[i] - 1] = value;
                rx[i]++;
            }
        }
    }
    gpio_put(cs_a, true);
    gpio_put(cs_b, true);
}

uint8_t bus_spi_read_one(uint8_t cs, uint8_t reg) {
    uint8_t buf[1] = {0};
    bus_spi_read(cs, reg, buf, 1);
    return buf[0];
}

void bus_i2c_init() {
    info("INIT: I2C bus\n");
    i2c_init(I2C_CHANNEL, I2C_FREQ);
    gpio_set_function(PIN_I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(PIN_I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(PIN_I2C_SDA);
    gpio_pull_up(PIN_I2C_SCL);
    if (!gpio_get(PIN_I2C_SDA) || !gpio_get(PIN_I2C_SCL)) {
        error("I2C bus is not clean, unplug the controller\n");
        exit(1);
    }
}

void bus_i2c_io_init_single(uint8_t id) {
    bus_i2c_write(id, I2C_IO_REG_POLARITY,   0b11111111);
    bus_i2c_write(id, I2C_IO_REG_POLARITY+1, 0b11111111);
    bus_i2c_write(id, I2C_IO_REG_PULL,   0b11111111);
    bus_i2c_write(id, I2C_IO_REG_PULL+1, 0b11111111);
    info("  IO id=%i ", id);
    info("ack=%i ", bus_i2c_acknowledge(id));
    info("polarity=0b%i ", bin(bus_i2c_read_one(id, I2C_IO_REG_POLARITY)));
    info("pull=0b%i\n", bin(bus_i2c_read_one(id, I2C_IO_REG_PULL)));
}

void bus_i2c_io_init() {
    info("INIT: I2C IO\n");
    bus_i2c_io_pcb_gen_determine();
    info("  PCB GEN: gen-%i\n", config_get_pcb_gen());
    bus_i2c_io_init_single(I2C_IO_0);
    bus_i2c_io_init_single(I2C_IO_1);
}

void bus_spi_init() {
    info("INIT: SPI bus\n");
    spi_init(SPI_CHANNEL, SPI_FREQ);
    gpio_set_function(PIN_SPI_CK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SPI_TX, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SPI_RX, GPIO_FUNC_SPI);
    #ifdef SPI_EXT
        info("INIT: EXT SPI bus\n");
        spi_init(SPI_EXT_CHANNEL, SPI_FREQ);
        gpio_set_function(PIN_SPI_EXT_CK, GPIO_FUNC_SPI);
        gpio_set_function(PIN_SPI_EXT_TX, GPIO_FUNC_SPI);
        gpio_set_function(PIN_SPI_EXT_RX, GPIO_FUNC_SPI);
    #endif
    // IMUs.
    gpio_init(PIN_SPI_CS0);
    gpio_init(PIN_SPI_CS1);
    gpio_set_dir(PIN_SPI_CS0, GPIO_OUT);
    gpio_set_dir(PIN_SPI_CS1, GPIO_OUT);
    gpio_put(PIN_SPI_CS0, true);
    gpio_put(PIN_SPI_CS1, true);
}

void bus_init() {
    #ifndef DEVICE_ALPAKKA_LITE
        bus_i2c_init();
        bus_i2c_io_init();
    #endif
    bus_spi_init();
}
