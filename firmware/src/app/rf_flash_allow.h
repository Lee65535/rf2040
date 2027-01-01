// SPDX-License-Identifier: MIT
/* Flash-lane start gate predicate (docs/m3-design.md §4.1 rule 6, §7.1 usb_msc_flash_allowed; M3-S2,
 * pure). core1 posts a flash-lane request (EpWrite 1, SettingsCtl 1, an MSC flush) only while this is
 * true; until then the trigger waits in the regmap's committed-transaction ring with BUSY set. Built from
 * USB bus events only ("USB attached" cannot be sensed reliably, §7.1). True if any of:
 *   - configured (mount) for >= RF_FA_MOUNTED_MS (1000 ms): enumeration and the first host reads are done;
 *   - no mount within RF_FA_NOHOST_MS (2000 ms) of the USB stack init (no host, a charger, a power bank, a
 *     host that never configures);
 *   - unmounted for >= RF_FA_NOHOST_MS, or suspended;
 *   - VBUS sensed low (Pico GP24 when the board table provides it).
 * Every path becomes true within <= 2 s of the last bus event, so EpWrite / settings saves never wait
 * forever. M3-S5 feeds the events from the TinyUSB callbacks (tud_mount_cb, tud_umount_cb,
 * tud_suspend_cb / tud_resume_cb); until then the app's default hook (rf_app_hooks.c) runs it with only
 * the init event, i.e. the "no host" row: true 2 s after core1 init. All times in ms, wrap-safe. */
#ifndef RF_FLASH_ALLOW_H
#define RF_FLASH_ALLOW_H

#include <stdbool.h>
#include <stdint.h>

#define RF_FA_MOUNTED_MS 1000u
#define RF_FA_NOHOST_MS  2000u

typedef struct {
    uint32_t t_init, t_mount, t_umount;
    bool inited, mounted, ever_mounted, umounted, suspended, vbus_low;
} rf_fa_t;

void rf_fa_init(rf_fa_t *f, uint32_t now_ms);      /* tusb_init */
void rf_fa_mount(rf_fa_t *f, uint32_t now_ms);     /* tud_mount_cb */
void rf_fa_umount(rf_fa_t *f, uint32_t now_ms);    /* tud_umount_cb */
void rf_fa_suspend(rf_fa_t *f, bool suspended);    /* tud_suspend_cb (true) / tud_resume_cb (false) */
void rf_fa_vbus(rf_fa_t *f, bool low);             /* VBUS sense, when the board has one */
bool rf_fa_allowed(const rf_fa_t *f, uint32_t now_ms);

/* The ms clock every caller feeds (review fix, M3-S2 review finding "ms clock wraps at 4294967"): the
 * "(uint32_t)(now_ms - t) >= limit" arithmetic above is wrap-safe only for a clock that wraps at 2^32
 * ms. time_us_32() / 1000 wraps at 4294967 ms (each 71.6 min, with the 32-bit us timer), which closed
 * the gate for 2 s after every wrap. Callers pass time_us_64() (rf_app_hooks.c, rf_core1.c; S5's
 * tud_*_cb feeds too). 64-bit division: flash code, core1 thread / core0 only (never an ISR root). */
static inline uint32_t rf_fa_ms(uint64_t now_us) { return (uint32_t)(now_us / 1000u); }

#endif /* RF_FLASH_ALLOW_H */
