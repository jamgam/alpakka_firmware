// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2022, Input Labs Oy.

/*
Pin numbers from 0 to 29 are RP2040 GPIOs.
Pin numbers from 100 to 115 are IO Expander 1, from pin 0 to pin 15.
Pin numbers from 200 to 215 are IO Expander 2, from pin 0 to pin 15.
*/

#pragma once

// Groups.
#define PIN_GROUP_BOARD 1
#define PIN_GROUP_BOARD_END 99
#define PIN_GROUP_IO_0 100
#define PIN_GROUP_IO_0_END 199
#define PIN_GROUP_IO_1 200
#define PIN_GROUP_IO_1_END 249
#define PIN_ADC_FIRST 26

// Pico.
#ifdef DEVICE_ALPAKKA_V0
    #define PIN_FUNC 0
    #define PIN_LED_UP 2
    #define PIN_LED_LEFT 3
    #define PIN_LED_DOWN 4
    #define PIN_LED_RIGHT 5
    #define PIN_TOUCH_OUT 6
    #define PIN_TOUCH_IN 7
    #define PIN_ROTARY_B 8
    #define PIN_ROTARY_A 9
    #define PIN_SPI_CK 10
    #define PIN_SPI_TX 11
    #define PIN_SPI_RX 12
    #define PIN_I2C_SDA 14
    #define PIN_I2C_SCL 15
    #define PIN_SPI_CS0 18
    #define PIN_SPI_CS1 19
    #define PIN_HOME 20
    #define PIN_LED_BOARD 25
    #define PIN_THUMBSTICK_LY 26
    #define PIN_THUMBSTICK_LX 27
    #define PIN_THUMBSTICK_RY 0
    #define PIN_THUMBSTICK_RX 0
    // Expanders.
    #define PIN_SELECT_1 114
    #define PIN_SELECT_2 113
    #define PIN_DPAD_LEFT 104
    #define PIN_DPAD_RIGHT 101
    #define PIN_DPAD_UP 103
    #define PIN_DPAD_DOWN 100
    #define PIN_L1 102
    #define PIN_L2 115
    #define PIN_L3 112
    #define PIN_L4 109
    #define PIN_PCBGEN_0 111
    #define PIN_PCBGEN_1 110
    #define PIN_START_1 200
    #define PIN_START_2 201
    #define PIN_A 215
    #define PIN_B 210
    #define PIN_X 213
    #define PIN_Y 211
    #define PIN_DHAT_LEFT 203
    #define PIN_DHAT_RIGHT 205
    #define PIN_DHAT_UP 206
    #define PIN_DHAT_DOWN 202
    #define PIN_R1 212
    #define PIN_R2 214
    #define PIN_R3 204
    #define PIN_R4 207
#endif

// Pico w/ usb gamepad.
#ifdef DEVICE_ALPAKKA_LITE
    #define PIN_USB_DP 21  // PIO USB host D+
    #define PIN_USB_PINOUT 1 // 0 for DM=DP+1, 1 for DM=DP-1
    #define PIN_FUNC 0
    #define PIN_LED_UP PIN_NONE
    #define PIN_LED_LEFT PIN_NONE
    #define PIN_LED_DOWN PIN_NONE
    #define PIN_LED_RIGHT PIN_NONE
    #define PIN_TOUCH_OUT 8
    #define PIN_TOUCH_IN 7
    #ifdef _BOARDS_WAVESHARE_RP2350_ZERO_H
        // No free GPIOs on the Zero (26/27 are face buttons there).
        #define PIN_ROTARY_B PIN_NONE
        #define PIN_ROTARY_A PIN_NONE
    #else
        // Mouse-wheel encoder: A/B outer pins here, common pin to GND.
        #define PIN_ROTARY_A 26
        #define PIN_ROTARY_B 27
    #endif
    // SPI config.
    #define PIN_SPI_CK 2
    #define PIN_SPI_TX 3
    #define PIN_SPI_RX 4
    #define PIN_SPI_CS0 5
    #define PIN_SPI_CS1 13
    #define SPI_EXT 1 // optional dual channel
    #ifdef SPI_EXT
        #define PIN_SPI_EXT_CK 10
        #define PIN_SPI_EXT_TX 11
        #define PIN_SPI_EXT_RX 12
    #endif
    #define PIN_I2C_SDA PIN_NONE
    #define PIN_I2C_SCL PIN_NONE
    #define PIN_HOME PIN_VIRTUAL
    #define PIN_LED_BOARD 25
    #define PIN_THUMBSTICK_LY PIN_VIRTUAL
    #define PIN_THUMBSTICK_LX PIN_VIRTUAL
    #define PIN_THUMBSTICK_RY PIN_VIRTUAL
    #define PIN_THUMBSTICK_RX PIN_VIRTUAL
    #define PIN_SELECT_1 PIN_VIRTUAL
    #define PIN_SELECT_2 15  // Physical microswitch; also driven by passthrough (share/capture).
    #define PIN_DPAD_LEFT 22  // Physical microswitch; also driven by passthrough (dpad left).
    #define PIN_DPAD_RIGHT 17  // Physical microswitch; also driven by passthrough (dpad right).
    #ifdef _BOARDS_WAVESHARE_RP2350_ZERO_H
        // GPIO16 is hardwired to the Zero's onboard WS2812 and not broken
        // out, so dpad-up moves to a free edge (castellated) GPIO instead.
        #define PIN_DPAD_UP 1  // Physical microswitch; also driven by passthrough (dpad up).
    #else
        #define PIN_DPAD_UP 16     // Physical microswitch; also driven by passthrough (dpad up).
    #endif
    #define PIN_DPAD_DOWN PIN_VIRTUAL
    // Two extra dedicated microswitches that emit a decelerating scroll-wheel
    // "flick" (see profile.c). Not passthrough/ctrl-app bound; scroll only.
    #define PIN_SCROLL_UP 18
    #define PIN_SCROLL_DOWN 19
    #define PIN_L1 PIN_VIRTUAL
    #define PIN_L2 PIN_VIRTUAL
    #define PIN_L3 PIN_VIRTUAL
    #define PIN_L4 PIN_VIRTUAL
    #define PIN_START_1 PIN_VIRTUAL
    // Physical microswitch; also driven by passthrough (mode). GPIO14 stays
    // wired unconditionally (not PIN_NONE'd on the Zero board) because
    // profile.c's extra_button_pins[] reuses this same macro for ER1 --
    // nulling it here would also null ER1's pin regardless of that switch's
    // configured mode, breaking it for modders who wire ER1 there. The
    // Zero board ships with no dedicated "M" microswitch, so out of the box
    // (EXTRA_BUTTONS slot 6 left at mode 0, "inherit stock behavior") this
    // pin is simply unwired and reads idle; binding it to ER1 (any non-zero
    // mode) hands the physical switch to ER1's own actions and drops the
    // stock section to passthrough-only (see the extras loop below), which
    // no longer forwards "M" either (see gamepad.bits.mode in
    // passthrough.c) -- so there is no stock M path left to collide with.
    #define PIN_START_2 14
    #ifdef _BOARDS_WAVESHARE_RP2350_ZERO_H
        // Face buttons: silicone domes replaced with physical microswitches.
        // GPIO 6 and 9 stay reserved for a future 3rd/4th IMU's chip-select
        // lines (one CS per IMU, sharing SPI0/SPI1 with IMU0/IMU1) — that's
        // the only part of the front-edge reserve pool actually needed for
        // that plan, so 26-29 are free for these instead. Also still driven
        // by passthrough (button_pin_is_pressed ORs with virtual_press, same
        // as dpad/mode).
        #define PIN_A 26 // Physical microswitch; also driven by passthrough.
        #define PIN_B 27 // Physical microswitch; also driven by passthrough.
        #define PIN_X 28 // Physical microswitch; also driven by passthrough.
        #define PIN_Y 29 // Physical microswitch; also driven by passthrough.
    #else
        // Not wired on the pico2 build; sourced from passthrough only.
        #define PIN_A PIN_VIRTUAL
        #define PIN_B PIN_VIRTUAL
        #define PIN_X PIN_VIRTUAL
        #define PIN_Y PIN_VIRTUAL
    #endif
    #define PIN_DHAT_LEFT PIN_NONE
    #define PIN_DHAT_RIGHT PIN_NONE
    #define PIN_DHAT_UP PIN_NONE
    #define PIN_DHAT_DOWN PIN_NONE
    #define PIN_R1 PIN_VIRTUAL
    #define PIN_R2 PIN_VIRTUAL
    #define PIN_R3 PIN_VIRTUAL
    #define PIN_R4 PIN_VIRTUAL
#endif

// Marmota.
#ifdef DEVICE_HAS_MARMOTA
    #define PIN_FUNC 2
    #define PIN_LED_BOARD 3
    #define PIN_SPI_CS1 4       //  5 (rc1)
    #define PIN_SPI_CS0 5       //  6 (rc1)
    #define PIN_LED_LEFT 6      //  7 (rc1)
    #define PIN_LED_DOWN 7      //  8 (rc1)
    #define PIN_LED_RIGHT 8     //  9 (rc1)
    #define PIN_LED_UP 9        // 10 (rc1)
    #define PIN_ROTARY_B 10     // 11 (rc1)
    #define PIN_ROTARY_A 11     // 12 (rc1)
    #define PIN_TOUCH_IN 12     // 13 (rc1)
    #define PIN_TOUCH_OUT 13    //  4 (rc1)
    #define PIN_BATT_STAT_1 14  // 15 (rc1)
    #define PIN_DC_POWER_SAVE 15
    #define PIN_SPI_RX 16
    #define PIN_ESP_BOOT 17
    #define PIN_SPI_CK 18
    #define PIN_SPI_TX 19
    #define PIN_UART1_TX 20
    #define PIN_UART1_RX 21
    #define PIN_I2C_SDA 22
    #define PIN_I2C_SCL 23
    #define PIN_HOME 24
    #define PIN_ESP_ENABLE 25
    #define PIN_THUMBSTICK_RY 26
    #define PIN_THUMBSTICK_RX 27
    #define PIN_THUMBSTICK_LX 29
    #define PIN_THUMBSTICK_LY 28
    // Expanders.
    #define PIN_SELECT_1 114
    #define PIN_SELECT_2 110
    #define PIN_DPAD_LEFT 104
    #define PIN_DPAD_RIGHT 101
    #define PIN_DPAD_UP 103
    #define PIN_DPAD_DOWN 100
    #define PIN_L1 102
    #define PIN_L2 115
    #define PIN_L3 109
    #define PIN_L4 108
    #define PIN_PCBGEN_0 111
    #define PIN_PCBGEN_1 113
    #define PIN_START_1 200
    #define PIN_START_2 201
    #define PIN_A 215
    #define PIN_B 210
    #define PIN_X 213
    #define PIN_Y 211
    #define PIN_DHAT_LEFT 203
    #define PIN_DHAT_RIGHT 205
    #define PIN_DHAT_UP 206
    #define PIN_DHAT_DOWN 204
    #define PIN_R1 212
    #define PIN_R2 214
    #define PIN_R3 202
    #define PIN_R4 207
#endif

// SPECIAL PINS.
#define PIN_GROUP_SPECIAL 250
#define PIN_NONE 255
#define PIN_VIRTUAL 254  // Buttons without any hardware associated to them.
