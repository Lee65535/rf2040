// SPDX-License-Identifier: MIT
/* USB composite CDC + MSC of the app image (docs/m3-design.md §6.4, §7; M3-S5). core1 only, flash.
 *
 * Files: usb_app.c (stack init, the core1 task, bus events -> the §7.1 flash start gate, the rf_core1
 * hooks), usb_desc.c (descriptors, strings, INQUIRY), usb_msc.c (the FAT12 volume: reads from flash
 * through the no-alloc alias, the double-buffered write-back cache, flushes posted to core0),
 * usb_cdc.c (the CDC PN532 session and the console), tusb_config.h (TinyUSB, OPT_OS_NONE).
 *
 * Contexts. TinyUSB runs on core1 only: tusb_init in rf_core1_init (rf_hook_usb_init), tud_task in
 * every rf_core1_step (rf_hook_usb_task), USBCTRL_IRQ in core1's NVIC at RF_APP_USB_IRQ_PRIO 0x80
 * (§1.2). All TinyUSB callbacks run inside tud_task (core1 thread). The dcd ISR only queues events.
 *
 * Flash park (§4.1). While core0 writes flash, core1 sits in its SRAM park loop with PRIMASK set, so the
 * USBCTRL IRQ stays pending and no TinyUSB code (all of it flash-resident except the dcd ISR) runs
 * during a park: the controller NAKs the host meanwhile (a park is <= one flash op, <= ~0.45 s,
 * inside every host's bulk / control timeouts). No USB function is an SRAM root (check_ramfunc).
 *
 * Responses. usb_msc posts RF_OP_FAT_FLUSH / RF_OP_FAT_FORMAT on RF_SRC_BOOT (D-S5.1); the CDC session
 * posts on RF_SRC_CDC. rf_core1 routes both to rf_hook_cdc_rsp -> usb_app_rsp. */
#ifndef USB_APP_H
#define USB_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_mailbox.h"

/* ---- §7.1 API ---- */
void usb_app_init(void);                 /* core1: descriptors, class state, start gate, tusb_init */
void usb_app_task(void);                 /* core1 loop: tud_task, CDC pump, MSC flush policy */
bool usb_msc_flash_allowed(void);        /* core1: the §7.1 start gate (rf_flash_allow.h over bus events) */
bool usb_app_rsp(const rf_rsp_t *rs);    /* a popped RF_SRC_CDC / non-boot RF_SRC_BOOT response */
uint32_t usb_now_ms(void);               /* rf_fa_ms(time_us_64()): read fresh, never behind an event stamp */

/* ---- usb_msc.c ---- */
#define USB_MSC_BLK       4096u          /* one flash erase sector = one cache buffer */
#define USB_MSC_NBUF      2u
#define USB_MSC_IDLE_MS   200u           /* a dirty buffer untouched this long is flushed (D-S5.12; §7.1: 1 s) */
/* SYNC / eject / stop wait bound in core1 ticks (D-S5.5): a tick is counted only while core1 runs, never
 * during a park (PRIMASK holds the tick IRQ; after the park one tick is seen, rf_core1_tick_isr), so flash
 * op time does not count: <= 200 ms tag chunk + <= 1 s of the start gate after a mount + core0's
 * un-parked work between flash ops, plus margin. Wall time can be longer (two journalled block-0 flushes
 * at D-S2.3's worst add up to 2.7 s; review finding "2500 too small" checked, fwtest_usb_msc sync). */
#define USB_MSC_SYNC_TICKS 2500u
#define USB_MSC_FLUSH_TRIES 3u           /* a failing flush is retried this often, then dropped (write error) */
void usb_msc_init(void);
void usb_msc_task(uint32_t now_ms);
bool usb_msc_rsp(const rf_rsp_t *rs);    /* true: one of usb_msc's flush / format responses */
/* Post every dirty buffer and wait (rf_core1_wait) until none is dirty or lent. False: timeout, a flush
 * failed, or the gate stayed closed (a write error is reported once). */
bool usb_msc_sync(uint32_t max_ticks);
void usb_msc_rebooting(bool on);         /* refuse new I/O while draining a reboot acknowledgement */
bool usb_msc_ejected(void);              /* host ejected this medium since the last mount */
bool usb_msc_dirty(void);                /* a buffer holds host writes not yet answered by core0 */
/* Console /format (§7.1). Only with no mounted disk or >= 1 s after
 * eject. A posted request may outlive the bounded console wait. */
typedef enum {
    USB_FORMAT_OK = 0, USB_FORMAT_REFUSED, USB_FORMAT_FAILED, USB_FORMAT_PENDING, USB_FORMAT_NONE
} usb_format_result_t;
usb_format_result_t usb_msc_format(void);
usb_format_result_t usb_msc_format_status(void);  /* last non-refused format since boot */
/* RGB and MSC share the single outstanding settings save. */
typedef enum { USB_RGB_SAVED, USB_RGB_FAILED, USB_RGB_PENDING, USB_RGB_BUSY } usb_rgb_result_t;
usb_rgb_result_t usb_rgb_save(void);
/* console /msc toggle / on / off: expose or hide the MSC function. Turning it off first flushes the
 * write-back cache (usb_msc_sync); the new state is then saved to the settings record (core0
 * RF_OP_SETTINGS_SAVE mode 1 / 2, so it survives a reboot) and the USB host is re-enumerated by
 * usb_app_task, with the CDC function kept. Returns 0 switched, 1 already in that state, 2 refused
 * (flush or settings save failed; state unchanged), or PENDING if the
 * settings save outlived the wait. Its response completes the switch. */
#define USB_MSC_SWITCH_PENDING 3
int  usb_msc_switch(bool on);
bool usb_msc_switch_pending(void);
static inline bool usb_msc_pending(void)
{
    return usb_msc_switch_pending() || usb_msc_format_status() == USB_FORMAT_PENDING;
}
void usb_msc_set_enabled(bool on);       /* internal: reject MSC callbacks while switched off */
void usb_msc_mount_event(bool mounted);  /* tud_mount_cb / tud_umount_cb: a new session reloads the medium */
void usb_msc_bus_idle(void);             /* suspend / unmount / bus reset: post every dirty buffer now */

typedef struct {
    uint32_t reads, writes, write_waits, flush_posts, flush_ok, flush_err, flush_drop, idle_flushes;
    uint32_t syncs, sync_fail, ejects, ua, not_ready, formats, post_full;
    uint32_t fenced;                     /* a fill refused while a FAT op was in flight (D-S5.10) */
} usb_msc_stats_t;
const usb_msc_stats_t *usb_msc_stats(void);

/* ---- usb_cdc.c ---- */
void usb_cdc_init(void);
void usb_cdc_task(void);
bool usb_cdc_rsp(const rf_rsp_t *rs);
bool usb_cdc_log_on(void);               /* /log mirror on (and allowed: not under an I2C lock, D-S4.12) */
uint32_t usb_cdc_log_sink(const uint8_t *b, uint32_t n, bool all);   /* see usb_cdc.c */
bool usb_cdc_tx_idle(void);              /* TX ring and TinyUSB FIFO empty: a reply left the chip */

typedef struct {
    uint32_t rx_bytes, tx_bytes, tx_dropped, lines, cmds, errs, disconnects, log_bytes, log_dropped;
} usb_cdc_stats_t;
const usb_cdc_stats_t *usb_cdc_stats(void);

#endif /* USB_APP_H */
