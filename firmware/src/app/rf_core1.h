// SPDX-License-Identifier: MIT
/* core1 host loop (docs/m3-design.md §3.4; M3-S1b). core1, flash (its ISRs and the tick callback are
 * SRAM). core1 never calls an RF API, never a default-pool time API (sleep_*, add_alarm_*,
 * best_effort_wfe_or_timeout: their IRQ would fire on core0), never printf from an ISR; gate
 * tools/check_core1_calls.py (§12.3).
 *
 * rf_core1_main (launched by core0 with an RF_APP_CORE1_STACK_BYTES stack):
 *   once:  rf_hook_core1_park_init (M3-S2: rf_flash_park_init, the cooperative park, or with
 *          RF_APP_FLASH_PARK = 0 flash_safe_execute_core_init);
 *          SCR.SEVONPEND; the 1 ms tick on hardware alarm RF_APP_CORE1_ALARM_NUM (TIMER_IRQ_2, IRQ on
 *          core1, priority RF_APP_CORE1_TICK_PRIO 0xC0): rf_core1_tick_isr, an SRAM handler that re-arms
 *          the alarm every RF_APP_TICK_US and only sets a flag (no SDK alarm pool: its handler is flash);
 *          rf_core1_init (regmap + backend wiring, I2C tunnel instance, settings shadow, hooks, LED
 *          self-test start, the boot STORE_BOOT request).
 *   loop:  rf_core1_step, then __wfe while nothing is pending (an IRQ via SEVONPEND, the tick, or a
 *          core0 __sev wakes it).
 *
 * rf_core1_step (one iteration): usb task hook; rm_thread_poll; host_link poll hook; every popped
 * response (first those rf_core1_wait deferred) -> rm_thread_complete (I2C) / host hook (UART) / boot
 * sequence (its STORE_BOOT) / rf_hook_cdc_rsp (CDC, and M3-S5's other RF_SRC_BOOT ones); LED step; log
 * service + drain into the sink (RF_APP_LOG_DRAIN_MAX per iteration); on a tick: the watchdog feed rule.
 *
 * Watchdog (NFR-4, §3.4): fed only here, at most once per tick, while core0 is live (rf_wd_live):
 *   c0_idle && both lanes empty && no request outstanding for more than RF_APP_WDT_LIVE_MS, or
 *   heartbeat0 changed within the last RF_APP_WDT_LIVE_MS.
 *
 * Boot Mode (settings boot_mode != 0, §2.5): written into the regmap through its own cursor (TagAddr,
 * RFConfig, then Mode) once the STORE_BOOT response is back, so it runs as an I2C-source TAG_START with
 * the staging window lent the regmap way [§15.7 S1b deviation: not a separate RF_SRC_BOOT request]. */
#ifndef RF_CORE1_H
#define RF_CORE1_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_mailbox.h"
#include "rf_settings.h"
#include "regmap.h"

typedef struct {
    const rf_settings_t *settings;
    const char *usb_serial;
    uint32_t sys_hz, peri_hz;     /* SDK clock settings after the PLL switch */
    uint32_t met_elapsed_us;     /* timer measurement of RF_MET_CHECK_TICKS */
} rf_core1_boot_args_t;
extern rf_core1_boot_args_t rf_core1_boot_args;   /* written by core0 before launch, read-only afterwards */

void rf_core1_main(void);                 /* the core1 entry (never returns on the target) */
void rf_core1_init(void);                 /* the "once" part after the SDK setup (host tests call it) */
bool rf_core1_step(uint32_t now_us);      /* one loop iteration; true = it did work */
void rf_core1_tick(void);                 /* the tick callback body (SRAM on the target): flag only */
#if defined(RF_FIRMWARE)
void rf_core1_tick_isr(void);             /* the TIMER_IRQ_2 handler (SRAM): re-arm + rf_core1_tick */
#endif
rm_t *rf_core1_rm(void);                  /* the regmap instance (S3's I2C slave driver binds to it) */
bool rf_core1_storage_ready(void);        /* STORE_BOOT answered OK (M3-S2) */
/* ---- M3-S5 (USB, §7.1) ---- */
/* Wait inside a TinyUSB callback (usb_msc: write10 with both cache buffers busy, SYNCHRONIZE CACHE,
 * eject) until done(ctx) or max_ticks 1 ms ticks: WFE, responses popped (usb ones handled at once, the
 * rest deferred to the next step), the tick's watchdog rule kept. */
bool rf_core1_wait(bool (*done)(void *ctx), void *ctx, uint32_t max_ticks);
/* True once after the regmap backend held a FAT-reading request (FILE-mode TAG_START / SLOT_LOAD,
 * FILE_PROGRAM, FAT_FORMAT) because msc_dirty was set: usb_msc posts its dirty buffers now. */
bool rf_core1_fat_sync_take(void);
/* Count of I2C FILE_PROGRAM responses with rc OK (usb_msc: UNIT ATTENTION 06/28/00 once, §7.3 step 4). */
uint32_t rf_core1_fat_gen(void);
/* True while a FAT op the regmap backend posted (FILE-mode TAG_START / SLOT_LOAD, FILE_PROGRAM,
 * FAT_FORMAT) is not completed by core0 yet (seq_done[I2C] behind it): usb_msc fills no cache buffer from
 * flash meanwhile (review fix, D-S5.10). */
bool rf_core1_fat_busy(void);
/* final-review fix 5 (§15.20): the idle test of the core1 loop, after a step that returned false: no tick
 * pending, no response to pop or route, no MSC flush request pending, and the regmap quiet (rm_quiet: a
 * trigger held behind core0 work, the flash start gate or the MSC cache no longer keeps core1 spinning).
 * Every event that can end a hold latches the event register (core0's __sev; an IRQ via SEVONPEND and its
 * exception return; the 1 ms tick bounds the time-based ones), so a __wfe after a true result is never a
 * lost wake-up. */
bool rf_core1_may_sleep(void);
/* docs/reader-console.md §3: re-run the boot auto-start (settings boot_mode != 0, written into the regmap as at
 * boot: an I2C-source TAG_START) after the USB console closed its reader session. core1 thread only. False
 * (nothing done) while the boot sequence's STORE_BOOT is outstanding, without settings or with boot_mode 0;
 * true: the auto-start runs at the end of this (or the next) rf_core1_step's response handling, never inside
 * the caller (a response hook, also reachable from rf_core1_wait). The caller checks that no host link is
 * locked (usb_cdc.c). */
#if RF2040_READER_CMD
bool rf_core1_boot_restart(void);
#endif
/* final-review finding 6 (§15.20): time_us_32() of core1's last watchdog feed (rf_core1_init counts as
 * one); read by core0's flash pacing (rf_store.c) */
uint32_t rf_core1_fed_us(void);

/* ---- watchdog liveness rule (pure; host-tested) ---- */
typedef struct {
    uint32_t hb;            /* last heartbeat0 seen */
    uint32_t hb_ms;         /* when it last changed */
    uint32_t out_ms;        /* since when a request has been outstanding (valid while out) */
    bool     out;
} rf_wd_t;
void rf_wd_init(rf_wd_t *w, uint32_t heartbeat0, uint32_t now_ms);
/* lanes_empty: both request lanes empty; outstanding: core1 has requests without a popped response
 * (rf_mb_inflight() != 0). */
bool rf_wd_live(rf_wd_t *w, const rf_status_slot_t *s, bool lanes_empty, bool outstanding, uint32_t now_ms);

typedef struct { uint32_t steps, ticks, feeds, starve, rsp, log_bytes, fat_holds, waits, deferred; } rf_core1_stats_t;
const rf_core1_stats_t *rf_core1_stats(void);

#endif /* RF_CORE1_H */
