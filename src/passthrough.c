// SPDX-License-Identifier: GPL-2.0-only
// Copyright (C) 2026, Stevie Galluscio

#include <stdint.h>
#include <stdbool.h>
#include <pico/multicore.h>
#include <pio_usb.h>
#include <tusb.h>
#include "passthrough.h"
#include "lite_compat.h"
#include "pin.h"
#include "xinput_host.h"
#include "profile.h"
#include "logging.h"
#include "webusb.h"

auto_init_mutex(passthrough_mutex);
static passthrough_input_t gamepad;
static volatile bool core1_started = false;
static volatile bool host_initialized = false;
static volatile bool host_failed = false;
static volatile bool pause_requested = false;
static volatile bool pause_request_ack = false;
static uint32_t passthrough_core1_stack[2048 / sizeof(uint32_t)] __attribute__((aligned(8)));

// Mounted DS4 HID device, so a pause/resume cycle (see passthrough_pause_loop)
// can re-arm its report request: the in-flight request from before the pause
// depends on an interrupt that was masked out for the whole pause window, so
// it never completes on its own and nothing re-issues it (the only other
// place that does is the report-received callback, which needs a completion
// to fire in the first place). Both set (mount) and read (resume) happen on
// core1, so no synchronization is needed.
static bool ds4_mounted = false;
static uint8_t ds4_dev_addr = 0;
static uint8_t ds4_instance = 0;


void __no_inline_not_in_flash_func(passthrough_pause_start)() {
    if (!core1_started) return;
    uint32_t timeout = time_us_32() + 2000000;
    // Core1 executes code from flash all the way through tuh_init and cannot
    // acknowledge a pause yet: erasing flash during that window crashes it.
    // Wait for init to finish before the pause handshake (bounded, in case
    // core1 died for unrelated reasons).
    while (!host_initialized) {
        if ((int32_t)(time_us_32() - timeout) > 0) return;
        tight_loop_contents();
    }
    pause_requested = true;
    while (!pause_request_ack) {
        if ((int32_t)(time_us_32() - timeout) > 0) {
            pause_requested = false;
            return;
        }
        tight_loop_contents();
    }
}

void __no_inline_not_in_flash_func(passthrough_pause_end)() {
    if (!core1_started) return;
    pause_requested = false;
    while (pause_request_ack) {
        tight_loop_contents();
    }
}

static void __no_inline_not_in_flash_func(passthrough_pause_loop)() {
    uint32_t interrupts = save_and_disable_interrupts();
    uint32_t next_frame = time_us_32();
    pause_request_ack = true;
    while (pause_requested) {
        uint32_t now = time_us_32();
        if (!host_failed && (int32_t)(now - next_frame) >= 0) {
            pio_usb_host_frame_keepalive();
            next_frame += 1000;
        }
        tight_loop_contents();
    }
    pause_request_ack = false;
    restore_interrupts(interrupts);
}

void __no_inline_not_in_flash_func(passthrough_core1)() {
    sleep_ms(50);
    info("INIT: USB host passthrough\n");
    gamepad = (passthrough_input_t){0};
    pio_usb_configuration_t pio_cfg = PIO_USB_DEFAULT_CONFIG;
    pio_cfg.pin_dp = PIN_USB_DP;
    pio_cfg.pinout = PIN_USB_PINOUT;
    pio_cfg.alarm_pool = alarm_pool_create_with_unused_hardware_alarm(1);
    tuh_configure(1, TUH_CFGID_RPI_PIO_USB_CONFIGURATION, &pio_cfg);
    info("  tuh_init start\n");
    if (!tuh_init(1)) {
        error("  tuh_init failed\n");
        host_failed = true;
    }
    // Set even on failure so core0's pause handshake (flash writes) works.
    host_initialized = true;
    if (!host_failed) info("  tuh_init done\n");
    while (true) {
        if (pause_requested) {
            passthrough_pause_loop();
            info("PASSTHROUGH: resume\n");
            // The report request pending before the pause depended on an
            // interrupt masked out for the whole pause window (see
            // ds4_mounted's comment above), so it never completes and
            // nothing else re-issues it. Re-arm explicitly; this is a no-op
            // if a request actually is still outstanding (tuh_hid_receive_report
            // fails safely on an already-claimed endpoint), so it can't
            // double-queue a transfer or add steady-state latency -- it only
            // ever runs on this rare, already-latency-affecting path.
            if (ds4_mounted) tuh_hid_receive_report(ds4_dev_addr, ds4_instance);
        }
        if (!host_failed) tuh_task();
    }
}

void passthrough_start() {
    core1_started = true;  // Before launch: core1 runs flash code from the very start.
    multicore_launch_core1_with_stack(
        passthrough_core1,
        passthrough_core1_stack,
        sizeof(passthrough_core1_stack)
    );
}

bool passthrough_get_input(passthrough_input_t *output) {
    // Block briefly for the mutex instead of skipping on contention. core0 must
    // re-assert every held button every tick (Button__is_pressed consumes
    // virtual_press), so a dropped snapshot momentarily releases held buttons
    // (bumpers/triggers/ADS "letting go"). core1 holds this mutex only for a few
    // field writes in the report callback, so the wait is a handful of us. This
    // reads the full, fresh state every tick, so paddles are unaffected.
    mutex_enter_blocking(&passthrough_mutex);
    *output = gamepad;
    mutex_exit(&passthrough_mutex);
    return true;
}

static bool passthrough_gyro_engage_pressed(uint8_t engage, passthrough_input_t *input) {
    switch (engage) {
        case ALPAKKA_V1_CTRL_PIN_SELECT_1:   return input->bits.back;
        case ALPAKKA_V1_CTRL_PIN_SELECT_2:   return input->bits.capture || input->bits.share;
        case ALPAKKA_V1_CTRL_PIN_START_1:    return input->bits.start;
        case ALPAKKA_V1_CTRL_PIN_START_2:    return input->bits.mode;
        case ALPAKKA_V1_CTRL_PIN_DPAD_DOWN:  return input->bits.dpad_down;
        case ALPAKKA_V1_CTRL_PIN_DPAD_RIGHT: return input->bits.dpad_right;
        case ALPAKKA_V1_CTRL_PIN_DPAD_LEFT:  return input->bits.dpad_left;
        case ALPAKKA_V1_CTRL_PIN_DPAD_UP:    return input->bits.dpad_up;
        case ALPAKKA_V1_CTRL_PIN_A:          return input->bits.a;
        case ALPAKKA_V1_CTRL_PIN_B:          return input->bits.b;
        case ALPAKKA_V1_CTRL_PIN_X:          return input->bits.x;
        case ALPAKKA_V1_CTRL_PIN_Y:          return input->bits.y;
        case ALPAKKA_V1_CTRL_PIN_L1:         return input->bits.l1;
        case ALPAKKA_V1_CTRL_PIN_L2:         return input->bits.l2;
        case ALPAKKA_V1_CTRL_PIN_L3:         return input->bits.l3;
        case ALPAKKA_V1_CTRL_PIN_L4:         return input->bits.paddle_l;
        case ALPAKKA_V1_CTRL_PIN_R1:         return input->bits.r1;
        case ALPAKKA_V1_CTRL_PIN_R2:         return input->bits.r2;
        case ALPAKKA_V1_CTRL_PIN_R4:         return input->bits.paddle_r;
        case ALPAKKA_V1_CTRL_PIN_R3:         return input->bits.r3;
        default:                             return false;
    }
}

// core0
void passthrough_report() {
    Profile *profile = profile_get_active(false);
    passthrough_input_t input;
    if (passthrough_get_input(&input)) {
        if(input.bits.guide) profile_set_home_virtual_press();
        profile->select_1.virtual_press = input.bits.back;
        profile->select_2.virtual_press = input.bits.capture || input.bits.share;
        profile->start_1.virtual_press = input.bits.start;
        profile->start_2.virtual_press = input.bits.mode; // TEGENARIA only
        profile->dpad_down.virtual_press = input.bits.dpad_down;
        profile->dpad_right.virtual_press = input.bits.dpad_right;
        profile->dpad_left.virtual_press = input.bits.dpad_left;
        profile->dpad_up.virtual_press = input.bits.dpad_up;
        profile->a.virtual_press = input.bits.a;
        profile->b.virtual_press = input.bits.b;
        profile->x.virtual_press = input.bits.x;
        profile->y.virtual_press = input.bits.y;
        profile->l1.virtual_press = input.bits.l1;
        profile->l2.virtual_press = input.bits.l2;
        profile->l3.virtual_press = input.bits.l3; // We use thumbstick.push for this
        profile->l4.virtual_press = input.bits.paddle_l;
        profile->r1.virtual_press = input.bits.r1;
        profile->r2.virtual_press = input.bits.r2;
        profile->r4.virtual_press = input.bits.paddle_r;

        profile->left_thumbstick.push.virtual_press = input.bits.l3;
        profile->left_thumbstick.virtual_x  = input.thumbstick_lx / 32767.0f;
        profile->left_thumbstick.virtual_y  = input.thumbstick_ly / 32767.0f;
        profile->left_thumbstick.saturation = 1.0f;
        profile->left_thumbstick.invert_x = false;
        profile->left_thumbstick.invert_y = true;

        profile->right_thumbstick.push.virtual_press = input.bits.r3;
        profile->right_thumbstick.virtual_x  = input.thumbstick_rx / 32767.0f;
        profile->right_thumbstick.virtual_y  = input.thumbstick_ry / 32767.0f;
        profile->right_thumbstick.saturation = 1.0f;
        profile->right_thumbstick.invert_x = false;
        profile->right_thumbstick.invert_y = true;

        if (profile->gyro.engage != PIN_NONE && profile->gyro.engage != PIN_TOUCH_IN) {
            profile->gyro.engage_button.virtual_press =
                passthrough_gyro_engage_pressed(profile->gyro.engage, &input);
        }

        webusb_stream_passthrough(input, profile);
        /*
        if (input.thumbstick_lx) info("Thumbstick LX: %d\n", input.thumbstick_lx);
        if (input.thumbstick_ly) info("Thumbstick LY: %d\n", input.thumbstick_ly);
        if (input.thumbstick_rx) info("Thumbstick RX: %d\n", input.thumbstick_rx);
        if (input.thumbstick_ry) info("Thumbstick RY: %d\n", input.thumbstick_ry);
        if (input.bits.dpad_up) info("DPAD_UP\n");
        if (input.bits.dpad_down) info("DPAD_DOWN\n");
        if (input.bits.dpad_left) info("DPAD_LEFT\n");
        if (input.bits.dpad_right) info("DPAD_RIGHT\n");
        if (input.bits.start) info("START\n");
        if (input.bits.back) info("BACK\n");
        if (input.bits.l3) info("LEFT_THUMB\n");
        if (input.bits.r3) info("RIGHT_THUMB\n");
        if (input.bits.l1) info("LEFT_SHOULDER\n");
        if (input.bits.r1) info("RIGHT_SHOULDER\n");
        if (input.bits.l2) info("LEFT_TRIGGER\n");
        if (input.bits.r2) info("RIGHT_TRIGGER\n");
        //if (input.bits.guide) info("GUIDE\n"); // Home
        if (input.bits.share) info("SHARE\n");
        if (input.bits.a) info("A\n");
        if (input.bits.b) info("B\n");
        if (input.bits.x) info("X\n");
        if (input.bits.y) info("Y\n");
        if (input.bits.mode) info("MODE\n");
        if (input.bits.capture) info("CAPTURE\n");
        if (input.bits.paddle_l) info("PADDLE_L\n");
        if (input.bits.paddle_r) info("PADDLE_R\n");
        */
    }
}

usbh_class_driver_t const* usbh_app_driver_get_cb(uint8_t* driver_count){
    *driver_count = 1;
    return &usbh_xinput_driver;
}

// Tegenaria in "DS4" mode enumerates as a Sony DualShock 4 (CUH-ZCT2) clone:
// one HID interface, one 64-byte report (id 0x01) carrying sticks, buttons,
// and touchpad together, refreshed at a genuine 1000Hz -- unlike xinput mode,
// where the vendor interface carrying mode/capture/paddles only refreshes
// internally around 100Hz despite its endpoint also polling at 1ms. Layout
// from the upstream Linux hid-playstation.c DS4 report structs. Several
// buttons have no standard DS4 report bits of their own and are faked
// through other fields, confirmed against hardware capture and the
// controller's own button labels, each faking a touchpad touch at one of
// three fixed, distinct X values -- confirmed against a hardware capture
// (LOG_PASSTHROUGH): the paddles at DS4_PADDLE_L_X/R_X below, no click; and
// Back/Select at its own fixed X (unused here, see gamepad.bits.back)
// *with* the click bit set. Since there are only two touch points but three
// possible fake touches, any two of {Back, paddle L, paddle R} can be
// reported at once (one per point) but never all three -- an inherent
// limit of this fake-touchpad encoding, not a bug. Paddle detection matches
// each point's X exactly against the known constants rather than trusting
// any active touch left/right of center, since an unrelated point can read
// active with a stray X while another point carries a real button (e.g.
// Back's own point sits far left of paddle L's, so a naive left/right split
// misreads Back as paddle L). Capture fakes DS4's Share bit, unrelated to
// the touchpad. "M" has no known encoding here (a prior guess -- the
// otherwise-unused L2-digital bit, inverted -- didn't hold on hardware
// capture, stuck reading idle regardless of M state) so it is not decoded
// from this report at all; see gamepad.bits.mode below.
#define DS4_VID 0x054C
#define DS4_PID 0x09CC
#define DS4_PADDLE_L_X 455
#define DS4_PADDLE_R_X 1455

static void ds4_apply_dpad(uint8_t hat) {
    gamepad.bits.dpad_up    = (hat == 0 || hat == 1 || hat == 7);
    gamepad.bits.dpad_right = (hat == 1 || hat == 2 || hat == 3);
    gamepad.bits.dpad_down  = (hat == 3 || hat == 4 || hat == 5);
    gamepad.bits.dpad_left  = (hat == 5 || hat == 6 || hat == 7);
}

static void ds4_report_parse(uint8_t const *r, uint16_t len) {
    // Report id (1) + common (32) + touch reports; we only read both touch
    // points of the first touch report, offset 34-42 (point 0: 35-38, point
    // 1: 39-42). Both points are read (not just point 0) because Tegenaria
    // reports each paddle as its own touch point, so pressing both paddles
    // at once needs both slots to register both presses.
    if (len < 43 || r[0] != 0x01) return;

    mutex_enter_blocking(&passthrough_mutex);

    // DS4's raw Y axis increases downward; XInput's sThumbLY/RY (what the
    // shared invert_y=true in passthrough_report() was calibrated against)
    // increases upward. Flip the sign here, at the source, instead of
    // touching the shared downstream code the xinput path also relies on.
    // Inverted axes (ly, ry): unlike (r-128)*256, (128-r)*256 overflows
    // int16_t at the extreme (r=0 -> 128*256=32768), wrapping to -32768 and
    // flipping the sign right at the top of the stick's travel. Clamp before
    // the narrowing cast.
    gamepad.thumbstick_lx = (int16_t)((r[1] - 128) * 256);
    gamepad.thumbstick_ly = (int16_t)constrain((128 - r[2]) * 256, -32768, 32767);
    gamepad.thumbstick_rx = (int16_t)((r[3] - 128) * 256);
    gamepad.thumbstick_ry = (int16_t)constrain((128 - r[4]) * 256, -32768, 32767);

    ds4_apply_dpad(r[5] & 0x0F);
    gamepad.bits.x = (r[5] >> 4) & 1;  // Square
    gamepad.bits.a = (r[5] >> 5) & 1;  // Cross
    gamepad.bits.b = (r[5] >> 6) & 1;  // Circle
    gamepad.bits.y = (r[5] >> 7) & 1;  // Triangle

    gamepad.bits.l1    = (r[6] >> 0) & 1;
    gamepad.bits.r1    = (r[6] >> 1) & 1;
    gamepad.bits.start = (r[6] >> 5) & 1;  // Options
    gamepad.bits.l3    = (r[6] >> 6) & 1;
    gamepad.bits.r3    = (r[6] >> 7) & 1;
    bool ds4_share = (r[6] >> 4) & 1;  // Capture, see comment above.

    gamepad.bits.guide = r[7] & 1;  // PS button
    bool touchpad_click = (r[7] >> 1) & 1;

    gamepad.bits.l2 = r[8] > TRIGGER_THRESHOLD;
    gamepad.bits.r2 = r[9] > TRIGGER_THRESHOLD;

    bool touch0_active = !(r[35] & 0x80);
    uint16_t touch0_x = ((r[37] & 0x0F) << 8) | r[36];
    bool touch1_active = !(r[39] & 0x80);
    uint16_t touch1_x = ((r[41] & 0x0F) << 8) | r[40];

    gamepad.bits.share = false;  // No distinct output bit; folded into "capture" below.
    // "M" has no reliable DS4 report bit on this hardware: the previous
    // L2-digital-bit reuse (idle=1, held=0) never actually moved on capture
    // (stuck at idle regardless of M state), so instead of chasing where
    // else it might be encoded, "M" is just not decoded from passthrough at
    // all -- always reads as released, both on Zero (where it's PIN_NONE
    // anyway) and elsewhere.
    gamepad.bits.mode = false;
    gamepad.bits.back = touchpad_click;
    gamepad.bits.capture = ds4_share;
    gamepad.bits.paddle_l =
        (touch0_active && touch0_x == DS4_PADDLE_L_X) ||
        (touch1_active && touch1_x == DS4_PADDLE_L_X);
    gamepad.bits.paddle_r =
        (touch0_active && touch0_x == DS4_PADDLE_R_X) ||
        (touch1_active && touch1_x == DS4_PADDLE_R_X);

    if (logging_has_mask(LOG_PASSTHROUGH)) {
        info(
            "DS4 raw: click=%d t0=%d,%d t1=%d,%d\n",
            touchpad_click, touch0_active, touch0_x, touch1_active, touch1_x
        );
    }

    mutex_exit(&passthrough_mutex);
}

void tuh_hid_mount_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* desc_report, uint16_t desc_len) {
    uint16_t vid, pid;
    tuh_vid_pid_get(dev_addr, &vid, &pid);
    if (vid != DS4_VID || pid != DS4_PID) return;
    info("PASSTHROUGH: DS4 (Tegenaria) mounted addr=%02x instance=%d\n", dev_addr, instance);
    ds4_mounted = true;
    ds4_dev_addr = dev_addr;
    ds4_instance = instance;
    if (!tuh_hid_receive_report(dev_addr, instance)) {
        error("  DS4 receive report request failed\n");
    }
}

void tuh_hid_umount_cb(uint8_t dev_addr, uint8_t instance) {
    info("PASSTHROUGH: HID device unmounted addr=%02x instance=%d\n", dev_addr, instance);
    if (ds4_mounted && dev_addr == ds4_dev_addr && instance == ds4_instance) {
        ds4_mounted = false;
    }
}

void tuh_hid_report_received_cb(uint8_t dev_addr, uint8_t instance, uint8_t const* report, uint16_t len) {
    uint16_t vid, pid;
    tuh_vid_pid_get(dev_addr, &vid, &pid);
    if (vid == DS4_VID && pid == DS4_PID) {
        ds4_report_parse(report, len);
    }
    tuh_hid_receive_report(dev_addr, instance);
}

void tuh_xinput_report_received_cb(uint8_t dev_addr, uint8_t instance, xinputh_interface_t const* xid_itf, uint16_t len)
{
    const xinput_gamepad_t *p = &xid_itf->pad;

    if (xid_itf->last_xfer_result == XFER_RESULT_SUCCESS)
    {
        if (xid_itf->connected && xid_itf->new_pad_data)
        {
            debug("[%02x, %02x], Type %s, Buttons %04x, LT: %02x RT: %02x, LX: %d, LY: %d, RX: %d, RY: %d\n",
                dev_addr, instance, xinput_type_to_str(xid_itf->type), p->wButtons, p->bLeftTrigger, p->bRightTrigger, p->sThumbLX, p->sThumbLY, p->sThumbRX, p->sThumbRY);
            mutex_enter_blocking(&passthrough_mutex);
            if (xid_itf->type == TEGENARIA) {
                gamepad.raw.vendor_btns = p->bVendorButtons;
            } else {
                gamepad.raw.standard_btns = p->wButtons;
                gamepad.bits.l2 = p->bLeftTrigger > TRIGGER_THRESHOLD;
                gamepad.bits.r2 = p->bRightTrigger > TRIGGER_THRESHOLD;
                gamepad.thumbstick_lx = p->sThumbLX;
                gamepad.thumbstick_ly = p->sThumbLY;
                gamepad.thumbstick_rx = p->sThumbRX;
                gamepad.thumbstick_ry = p->sThumbRY;
            }
            mutex_exit(&passthrough_mutex);
        }
    }
    tuh_xinput_receive_report(dev_addr, instance);
}

void tuh_xinput_mount_cb(uint8_t dev_addr, uint8_t instance, const xinputh_interface_t *xinput_itf)
{
    const char *gamepad_type = xinput_type_to_str(xinput_itf->type);
    info("PASSTHROUGH: %s mounted addr=%02x instance=%d\n", gamepad_type, dev_addr, instance);
    bool received = tuh_xinput_receive_report(dev_addr, instance);
    if(received) info("PASSTHROUGH: %s controller report received\n", gamepad_type);
}

void tuh_xinput_umount_cb(uint8_t dev_addr, uint8_t instance)
{
    info("PASSTHROUGH: unmounted addr=%02x instance=%d\n", dev_addr, instance);
}
