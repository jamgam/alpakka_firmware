# SPDX-License-Identifier: GPL-2.0-only
# Copyright (C) 2022, Input Labs Oy.

cmake_minimum_required(VERSION 3.16)

if (EXISTS ./deps/pico-sdk AND EXISTS ./deps/arm-toolchain)
    # If the dependencies are local.
    message("Using local dependencies")
    set(PICO_SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/deps/pico-sdk)
    set(PICO_SDK_EXTRAS ${CMAKE_CURRENT_SOURCE_DIR}/deps/pico-extras)
    set(picotool_DIR ${CMAKE_CURRENT_SOURCE_DIR}/deps/picotool/build/bin/picotool)
    set(PICO_TOOLCHAIN_PATH ${CMAKE_CURRENT_SOURCE_DIR}/deps/arm-toolchain)
    include(${PICO_SDK_PATH}/pico_sdk_init.cmake)
    include(${PICO_SDK_EXTRAS}/external/pico_extras_import.cmake)
else()
    # If the dependencies are global.
    message("Using global dependencies")
    include(scripts/pico_sdk_import.cmake)
endif()

set(PROJECT alpakka)

# Target board / chip selection.
# Defaults to the RP2040 Raspberry Pi Pico. Pass -DPICO_BOARD=pico2 (or
# BOARD=pico2 through the Makefile) to build for the RP2350 Raspberry Pi
# Pico 2; the Pico SDK then selects the rp2350 platform automatically.
if(NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pico)
endif()
message(STATUS "PICO_BOARD=${PICO_BOARD}")

project(${PROJECT} C CXX ASM)
pico_sdk_init()

add_executable(${PROJECT}
    src/main.c
)

if(DEFINED DEVICE)
    if(DEVICE MATCHES "alpakka_v0")
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_ALPAKKA_V0=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_IS_ALPAKKA=1)
    elseif(DEVICE MATCHES "alpakka_v1")
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_ALPAKKA_V1=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_IS_ALPAKKA=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_HAS_MARMOTA=1)
    elseif(DEVICE MATCHES "^(alpakka_lite|alpakka_lite_dsv)$")
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_ALPAKKA_LITE=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_IS_ALPAKKA=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_HAS_LSM6DSV=1)
    elseif(DEVICE MATCHES "^alpakka_lite_ds3$")
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_ALPAKKA_LITE=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_IS_ALPAKKA=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_HAS_LSM6DS3=1)
    elseif(DEVICE MATCHES "dongle")
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_DONGLE=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_HAS_MARMOTA=1)
    elseif(DEVICE MATCHES "llama")
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_LLAMA=1)
        target_compile_definitions(${PROJECT} PUBLIC DEVICE_HAS_MARMOTA=1)
    else()
        message(FATAL_ERROR "Target device unknown")
    endif()
else()
    message(FATAL_ERROR "Target device not defined")
endif()

# Enable all warnings and promote them to errors.
target_compile_options(${PROJECT} PRIVATE -Wall -Werror)

# The pico-extras pico_sleep helper (pulled in via hardware_sleep) compiles
# into this target and therefore inherits -Werror above. Its RP2350 code path
# trips a false-positive -Wmaybe-uninitialized, so relax just that warning for
# that one dependency file, without weakening -Werror for the firmware's own
# sources. Harmless on RP2040, where the warning does not fire.
set_source_files_properties(
    ${PICO_SDK_EXTRAS}/src/rp2_common/pico_sleep/sleep.c
    ${PICO_EXTRAS_PATH}/src/rp2_common/pico_sleep/sleep.c
    ${CMAKE_CURRENT_SOURCE_DIR}/deps/pico-extras/src/rp2_common/pico_sleep/sleep.c
    PROPERTIES COMPILE_OPTIONS "-Wno-error=maybe-uninitialized"
)

if(DEFINED CFG_TICK_FREQUENCY)
    message(STATUS "CFG_TICK_FREQUENCY=${CFG_TICK_FREQUENCY}")
    target_compile_definitions(${PROJECT} PUBLIC CFG_TICK_FREQUENCY=${CFG_TICK_FREQUENCY})
endif()

if(DEFINED CFG_IMU_TICK_SAMPLES)
    message(STATUS "CFG_IMU_TICK_SAMPLES=${CFG_IMU_TICK_SAMPLES}")
    target_compile_definitions(${PROJECT} PUBLIC CFG_IMU_TICK_SAMPLES=${CFG_IMU_TICK_SAMPLES})
endif()

if(DEFINED CFG_PROFILE_LAYERS)
    message(STATUS "CFG_PROFILE_LAYERS=${CFG_PROFILE_LAYERS}")
    target_compile_definitions(${PROJECT} PUBLIC CFG_PROFILE_LAYERS=${CFG_PROFILE_LAYERS})
endif()

target_link_libraries(${PROJECT} PRIVATE
    pico_stdlib
    pico_time
    pico_unique_id
    pico_bootrom
    pico_bootsel_via_double_reset
    pico_rand
    hardware_adc
    hardware_flash
    hardware_i2c
    hardware_pwm
    hardware_spi
    hardware_sync
    hardware_timer
    hardware_sleep
    hardware_pio
    tinyusb_device
)

# Background touch measurement (src/touch.pio, used where touch.h defines
# TOUCH_PIO).
pico_generate_pio_header(${PROJECT} ${CMAKE_CURRENT_LIST_DIR}/src/touch.pio)

target_include_directories(${PROJECT} PUBLIC
    src
    src/headers
    deps
)

target_sources(${PROJECT} PUBLIC
    src/bus.c
    src/button.c
    src/common.c
    src/config.c
    src/ctrl.c
    src/dhat.c
    src/esp.c
    src/glyph.c
    src/gyro.c
    src/hid.c
    src/imu.c
    src/led.c
    src/logging.c
    src/loop.c
    src/nvm.c
    src/power.c
    src/profile.c
    src/profiles/console_legacy.c
    src/profiles/console.c
    src/profiles/custom.c
    src/profiles/desktop.c
    src/profiles/flight.c
    src/profiles/fps_fusion.c
    src/profiles/fps_wasd.c
    src/profiles/home.c
    src/profiles/racing.c
    src/profiles/rts.c
    src/rotary.c
    src/self_test.c
    src/thanks.c
    src/thumbstick/dir4.c
    src/thumbstick/dir8.c
    src/thumbstick/glyphstick.c
    src/thumbstick/rotation.c
    src/thumbstick.c
    src/touch.c
    src/tusb_config.c
    src/uart.c
    src/vector.c
    src/webusb.c
    src/wireless.c
    src/xinput.c
)

if(DEVICE MATCHES "llama")
    set(PORT PI_PICO)
    set(MD5_ENABLED 1)  # For after-flashing hash verification.
    add_subdirectory("deps/esp-serial-flasher" ${CMAKE_BINARY_DIR}/flasher)
    target_link_libraries(${PROJECT} PRIVATE flasher)
    target_sources(${PROJECT} PUBLIC deps/esp-serial-flasher/examples/common/example_common.c)
endif()

if(DEVICE MATCHES "alpakka_lite")
    target_sources(${PROJECT} PRIVATE
        src/passthrough.c
        ${PICO_TINYUSB_PATH}/src/portable/raspberrypi/pio_usb/dcd_pio_usb.c
        ${PICO_TINYUSB_PATH}/src/portable/raspberrypi/pio_usb/hcd_pio_usb.c
    )
    add_subdirectory(deps/Pico-PIO-USB)
    add_subdirectory(deps/tusb_xinput)
    set_target_properties(pico_pio_usb PROPERTIES INTERFACE_COMPILE_OPTIONS "")
    target_link_libraries(${PROJECT} PRIVATE
        tinyusb_host
        pico_pio_usb
        pico_multicore
        xinput_host
    )
endif()


# On RP2350 run the whole program from SRAM (copied from flash at boot): the
# tick otherwise spends much of its time on XIP cache misses, with the flash
# clock slowed for the overclock (see flash_timing_init) and both cores
# sharing the cache. Fits with room to spare (~430 KB of 520 KB).
if(PICO_PLATFORM MATCHES "rp2350")
    pico_set_binary_type(${PROJECT} copy_to_ram)
endif()

pico_enable_stdio_uart(${PROJECT} 1)
pico_add_extra_outputs(${PROJECT})
