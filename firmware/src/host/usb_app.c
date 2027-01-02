// SPDX-License-Identifier: MIT
/* USB stack glue (docs/m3-design.md §7.1; M3-S5). See usb_app.h. core1 thread only, flash.
 *
 * §7.1 start gate (usb_msc_flash_allowed): rf_flash_allow.h fed from the TinyUSB bus callbacks with
 * rf_fa_ms(time_us_64()) (the 2^32-ms clock, D-S2.8): rf_fa_init at tusb_init, rf_fa_mount / _umount at
 * tud_mount_cb / tud_umount_cb, rf_fa_suspend at tud_suspend_cb / tud_resume_cb. The VBUS row stays
 * inactive: the board table has no VBUS-sense pin (the Pico's GP24 is not routed to rf_board, the Zero
 * has none), so rf_fa_vbus is never called (as built, D-S5.6).
 *
 * The predicate is evaluated with a clock read fresh here (usb_now_ms), never with the ms the regmap
 * backend passes (rf_hook_flash_allowed's now_ms, core1's step clock): an event stamped by a callback in
 * this step's tud_task can be up to one step newer than the step clock, and the wrap-safe "(uint32_t)(now
 * - t) >= 1000" would read that negative difference as ~49 days, opening the gate at once (review-style
 * finding of this slice, D-S5.6; fwtest_usb_msc "gate_clock").
 *
 * Review fix (D-S5.13): TinyUSB 0.18 on the RP2040 reports a bus reset to no callback (usbd.c
 * DCD_EVENT_BUS_RESET -> usbd_reset clears connected / cfg_num / suspended silently; dcd_rp2040.c forces
 * VBUS detect, so the UNPLUGGED path with its tud_umount_cb is compiled out). A replug of a board that
 * kept power (VSYS), or any host reset, therefore left the copies stale: "suspended" stuck true
 * (the gate open for good, through every later enumeration) or "mounted" with the old stamp (open while
 * the host re-enumerates). fa_sync reconciles them with TinyUSB's live state after every tud_task and in
 * every gate evaluation: suspended && !tud_suspended() -> not suspended; mounted && !tud_mounted() -> an
 * unmount now (the 2 s / 1 s rules apply again). Residual window: a reset the dcd ISR has queued but
 * tud_task has not processed yet (at most one core1 step). */
#include "usb_app.h"
#include "hal/rf_status_led.h"
#include "hal/rf_leds.h"

#include <stddef.h>

#include "tusb.h"
#include "usb_desc.h"
#include "rf_app_cfg.h"
#include "rf_app_hooks.h"
#include "rf_core1.h"
#include "rf_flash_allow.h"
#include "pico/stdlib.h"

#if defined(RF_FIRMWARE)
#include "hardware/irq.h"
#endif

#define USB_REENUM_REPLY_MS  50u   /* let the host read the console reply before the pull-up drops */
#define USB_REENUM_GAP_MS    50u   /* pull-up low time: the host sees the disconnect */
#define USB_REENUM_MAX_MS   500u   /* a host that stops reading CDC cannot hold the re-enumeration forever */

static rf_fa_t s_fa;
enum { REENUM_NONE = 0, REENUM_WAIT, REENUM_GAP };
static uint8_t s_reenum;
static uint32_t s_reenum_ms;
static bool s_save_posted, s_save_done, s_save_ok;
static uint8_t s_save_mode;
static rf_settings_t s_save_rgb;   /* lent until the response, even after a timeout */
static uint16_t s_save_seq;

static void fa_sync(uint32_t now_ms)
{
    if (s_fa.suspended && !tud_suspended()) rf_fa_suspend(&s_fa, false);
    if (s_fa.mounted && !tud_mounted()) {                /* a bus reset: no tud_umount_cb in 0.18 */
        rf_fa_umount(&s_fa, now_ms);
        usb_msc_mount_event(false);
        usb_msc_bus_idle();
    }
}

uint32_t usb_now_ms(void) { return rf_fa_ms(time_us_64()); }

void usb_app_init(void)
{
    const bool msc_on = rf_settings_usb_msc_on(rf_core1_boot_args.settings);
    usb_desc_set_serial(rf_core1_boot_args.usb_serial);
    usb_desc_set_msc(msc_on);
    s_reenum = REENUM_NONE;
    s_save_posted = s_save_done = s_save_ok = false;
    usb_msc_init();
    usb_msc_set_enabled(msc_on);
    usb_cdc_init();
    rf_fa_init(&s_fa, usb_now_ms());
    (void)tusb_init();
#if defined(RF_FIRMWARE)
    irq_set_priority(USBCTRL_IRQ, RF_APP_USB_IRQ_PRIO);   /* dcd_init enabled it in this core's (core1) NVIC */
#endif
}

void usb_app_task(void)
{
    if (tud_task_event_ready()) tud_task();   /* §7.1: no XIP walk through tud_task with an empty queue */
    uint32_t now = usb_now_ms();
    fa_sync(now);
    rf_status_led_usb(s_fa.mounted && s_reenum != REENUM_GAP, s_fa.suspended);
    usb_cdc_task();
    usb_msc_task(usb_now_ms());
    now = usb_now_ms();
    /* console /msc: drop the pull-up after the reply left the chip, keep it low, re-attach: the host
     * reads the configuration descriptor again (CDC only when MSC is off). */
    /* Measure both limits from the switch. Subtracting the grace period
     * twice used to disconnect a blocked host immediately at 50 ms. */
    const uint32_t elapsed = now - s_reenum_ms;
    if (s_reenum == REENUM_WAIT && elapsed >= USB_REENUM_REPLY_MS &&
        (usb_cdc_tx_idle() || elapsed >= USB_REENUM_MAX_MS)) {
        (void)tud_disconnect();
        s_reenum = REENUM_GAP;
        s_reenum_ms = now;
    } else if (s_reenum == REENUM_GAP && elapsed >= USB_REENUM_GAP_MS) {
        (void)tud_connect();
        s_reenum = REENUM_NONE;
    }
}

/* rf_core1_wait callback of the settings save: post once the flash gate allows, then wait for the
 * response (RF_SRC_BOOT -> usb_app_rsp, handled inside rf_core1_wait). */
static bool save_post_wait(void *ctx)
{
    (void)ctx;
    if (!s_save_posted) {
        if (!usb_msc_flash_allowed()) return false;
        rf_req_t rq;
        rq.op = (uint8_t)RF_OP_SETTINGS_SAVE;
        rq.src = (uint8_t)RF_SRC_BOOT;
        rq.seq = rf_mb_next_seq(RF_SRC_BOOT);
        rq.a[0] = s_save_mode;
        rq.a[1] = rq.a[2] = 0u;
        rq.p = s_save_mode == RF_SET_SAVE_RGB ? &s_save_rgb : NULL;
        if (!rf_mb_req_push(RF_LANE_FLASH, &rq)) return false;
        s_save_seq = rq.seq;
        s_save_posted = true;
        return false;
    }
    return s_save_done;
}

bool usb_msc_switch_pending(void) { return s_save_posted && !s_save_done; }

usb_rgb_result_t usb_rgb_save(void)
{
    if (usb_msc_pending()) return USB_RGB_BUSY;
    s_save_rgb.led_mode = (uint8_t)(rf_leds_get_effect(s_save_rgb.led_rgb) + 1u);
    s_save_rgb.led_speed = rf_leds_speed();
    s_save_rgb.led_level = rf_leds_level();
    s_save_posted = s_save_done = s_save_ok = false;
    s_save_mode = RF_SET_SAVE_RGB;
    if (!rf_core1_wait(save_post_wait, NULL, USB_MSC_SYNC_TICKS))
        return s_save_posted ? USB_RGB_PENDING : USB_RGB_FAILED;
    return s_save_ok ? USB_RGB_SAVED : USB_RGB_FAILED;
}

int usb_msc_switch(bool on)
{
    if (usb_msc_switch_pending()) return USB_MSC_SWITCH_PENDING;
    if (usb_msc_format_status() == USB_FORMAT_PENDING) return 2;
    if (on == usb_desc_msc_enabled()) return 1;
    if (!on && !usb_msc_sync(USB_MSC_SYNC_TICKS)) return 2;   /* never hide unflushed host writes */
    /* persist first (core0 reads the active record and changes only the MSC flag); a failed save
     * leaves the running function and the host session as they were */
    s_save_posted = s_save_done = s_save_ok = false;
    s_save_mode = on ? (uint8_t)RF_SET_SAVE_USB_MSC_ON : (uint8_t)RF_SET_SAVE_USB_MSC_OFF;
    if (!rf_core1_wait(save_post_wait, (void *)0, USB_MSC_SYNC_TICKS)) {
        if (!s_save_posted) return 2;
        /* No new host writes may slip in between the last sync and a
         * late switch-off. The flash request cannot be withdrawn. */
        usb_msc_set_enabled(false);
        return USB_MSC_SWITCH_PENDING;
    }
    return s_save_ok ? 0 : 2;
}

/* Apply the result even when the wait has expired. A failed late save
 * re-opens the old function for I/O. */
static void settings_saved(bool ok)
{
    s_save_done = true;
    s_save_ok = ok;
    if (s_save_mode == RF_SET_SAVE_RGB) {
        if (ok) rm_settings_rgb_set(rf_core1_rm(), &s_save_rgb);
        return;
    }
    if (!ok) {
        usb_msc_set_enabled(usb_desc_msc_enabled());
        return;
    }
    const bool on = s_save_mode == RF_SET_SAVE_USB_MSC_ON;
    rm_settings_byte_set(rf_core1_rm(), (uint32_t)offsetof(rf_settings_t, usb_flags),
                         on ? 0u : (uint8_t)RF_SET_USB_MSC_OFF);
    usb_desc_set_msc(on);
    usb_msc_set_enabled(on);
    if (tud_mounted() && s_reenum != REENUM_GAP) {   /* enumerated: host must read the new descriptor */
        s_reenum = REENUM_WAIT;
        s_reenum_ms = usb_now_ms();
    }
}

bool usb_msc_flash_allowed(void)
{
    const uint32_t now = usb_now_ms();
    fa_sync(now);
    return rf_fa_allowed(&s_fa, now);
}

bool usb_app_rsp(const rf_rsp_t *rs)
{
    if (rs->src == (uint8_t)RF_SRC_BOOT && rs->op == (uint8_t)RF_OP_SETTINGS_SAVE) {
        if (usb_msc_switch_pending() && rs->seq == s_save_seq)
            settings_saved(rs->rc == (int32_t)RF_RC_OK);
        return true;
    }
    if (rs->src == (uint8_t)RF_SRC_CDC) return usb_cdc_rsp(rs);
    return usb_msc_rsp(rs);
}

/* ---------------------------------------------------------------- TinyUSB bus callbacks (tud_task) */
void tud_mount_cb(void)
{
    rf_fa_mount(&s_fa, usb_now_ms());
    if (usb_desc_msc_enabled()) usb_msc_mount_event(true);
}

void tud_umount_cb(void)
{
    rf_fa_umount(&s_fa, usb_now_ms());
    usb_msc_mount_event(false);
    usb_msc_bus_idle();                   /* D-S5.12: flush once the gate allows, not after the idle time */
}

void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    rf_fa_suspend(&s_fa, true);
    usb_msc_bus_idle();                   /* D-S5.12: the gate is open while suspended: flush now */
}

void tud_resume_cb(void)
{
    rf_fa_suspend(&s_fa, false);
}

/* ---------------------------------------------------------------- rf_core1 hooks (rf_app_hooks.h) */
void rf_hook_usb_init(void) { usb_app_init(); }
void rf_hook_usb_task(void) { usb_app_task(); }
bool rf_hook_flash_allowed(uint32_t now_ms)
{
    (void)now_ms;                         /* see the header: the fresh clock, never behind an event */
    return usb_msc_flash_allowed();
}
bool rf_hook_cdc_rsp(const rf_rsp_t *rs) { return usb_app_rsp(rs); }
