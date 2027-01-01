// SPDX-License-Identifier: MIT
/* Slice hooks of the app image (docs/m3-design.md §11; M3-S1b). The S1 runtime (rf_dispatch, rf_core1,
 * main.c) calls the work that later slices own only through these functions, so the app builds and runs
 * now. src/app/rf_app_hooks.c holds the S1 defaults: everything a later slice owns answers
 * RF_RC_REJECTED / "unsupported" (NFCStatus 0x0040 on I2C, PN532 status 0x27) or does nothing, each
 * default marked "TODO M3-Sx" with the slice that replaces it. A slice that lands replaces the matching
 * default (deletes it from rf_app_hooks.c and defines the hook in its own file): one definition per
 * hook, no weak symbols, so a forgotten default is a duplicate-symbol link error, never a silent stub.
 * Host fwtests define the hooks themselves (fwtest_dispatch).
 *
 * Contexts: core0 hooks run in the dispatcher (flash, outside timed regions); core1 hooks run on
 * core1's thread (never in an ISR) unless noted. */
#ifndef RF_APP_HOOKS_H
#define RF_APP_HOOKS_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_mailbox.h"   /* rf_req_t, rf_rsp_t, rf_mf1_job_t */
#include "rf_pers.h"      /* rf_pers_desc_t */


/* ---------------------------------------------------------------- core0 (dispatcher) */
/* M3-S2 storage (src/store/rf_store.c): every flash-lane op (SLOT_PROGRAM, FILE_PROGRAM, FAT_FLUSH,
 * FAT_FORMAT, SETTINGS_SAVE, STORE_BOOT). Returns the response rc: rf_fl_err_t (>= 0) once it ran,
 * RF_RC_REJECTED for an op not built (none since M3-S5: FILE_PROGRAM runs, §7.3). *nfc_status = the NFCStatus to publish for an
 * I2C request (0 = unchanged). */
int32_t rf_hook_flash_op(const rf_req_t *rq, uint16_t *nfc_status);
/* Slot read for TAG_START / SLOT_LOAD (flash slot n at RF_FLASH_SLOTS_OFF + TagAddr, §1.6). M3-S2
 * (rf_store.c): rf_slot_load with the commit-record check; *torn = RF_SLOT_TORN (§4.3: the data is
 * delivered, TAG_START / EpWrite 2 answer 0x0040). False: not readable (misaligned / out of range). */
bool    rf_hook_slot_read(uint32_t tag_addr, uint8_t *dst, uint32_t len, bool *torn);
/* M3-S5 FILE_TAG record read (Mode 0x04tt, §7.3) into dst. False: not built / no record. */
bool    rf_hook_file_read(const rf_pers_desc_t *d, uint32_t tag_addr, uint8_t *dst, uint32_t len);
/* M3-S3 rf_mf1_exec (§5.9; regmap Mode 0x0300 data port). Returns the rc (RF_RC_OK when it ran), with
 * *nfc_status / *rx_len for the I2C slot. */
int32_t rf_hook_mf1_exec(rf_mf1_job_t *j, uint16_t *nfc_status, uint16_t *rx_len);
/* M3-S4 rf_pn532_be: the core0 PN532 backend (a const pn532_be_t *) and its context; NULL = not built
 * (RF_OP_PN532 answers RF_RC_REJECTED). The backend's abort / beat use rf_dispatch_cur_aborted /
 * rf_dispatch_beat (rf_dispatch.h). */
const void *rf_hook_pn532_be(void **ctx);
/* M3-S6 sniffer: SNIFF_START (a[0] 0x0005 | 0x0006, a[1] TagAddr) returns the rc (RF_RC_OK = session
 * running; S6 then owns rf_status_hold and the record ring, rf_dispatch_sniff_ring; RF_RC_REJECTED =
 * refused, NFCStatus 0x0040; RF_HOOK_SNIFF_UNSUPPORTED = mode not built in this image, e.g. tag-on at
 * ratio 10, D-S6.7: NFCStatus 0x0041 as the other unsupported Shortcuts); SNIFF_STOP / a stop for another
 * request; one bounded chunk while a session runs. */
#define RF_HOOK_SNIFF_UNSUPPORTED 1
int32_t rf_hook_sniff_start(const rf_req_t *rq);
void    rf_hook_sniff_stop(void);
bool    rf_hook_sniff_active(void);
void    rf_hook_sniff_step(uint32_t chunk_us);
/* M3-S7c /stats (RF_OP_STATS, rf_stats.h): copy core0's counters into dst (an rf_stats_c0_t, lent by the CDC
 * console); returns the bytes written, 0 = dst NULL or max too small (the op is rejected). Defined in
 * src/app/rf_stats_c0.c. */
uint32_t rf_hook_stats_c0(void *dst, uint32_t max);

/* ---------------------------------------------------------------- core1 */
/* M3-S2 (src/store/rf_flash_park.c): rf_flash_park_init (cooperative park, §4.1; with
 * RF_APP_FLASH_PARK = 0 the SDK multicore_lockout victim). */
void     rf_hook_core1_park_init(void);
/* §4.1 rule 6 start gate, the regmap backend's flash_allowed: M3-S5's usb_msc_flash_allowed (§7.1,
 * src/host/usb_app.c; it reads its own fresh ms clock, now_ms is unused there, D-S5.6). */
bool     rf_hook_flash_allowed(uint32_t now_ms);
/* SettingsCtl 2 (§4.2, regmap settings_ctl): the active settings record as on flash now (core1 reads
 * flash only through the XIP no-alloc alias, §1.2). S1: rf_settings_load_dev over a read-only XIP
 * device; false: none valid (defaults are not a reload). */
bool     rf_hook_settings_read(void *out_settings);
/* M3-S3: the I2C slave driver over the regmap instance (pins, IRQ on core1). S1: none (no I2C slave). */
void     rf_hook_i2c_init(void *rm);
/* M3-S3: every core1 thread iteration, before rm_thread_poll: the driver's deferred STOP commit
 * (i2c_slave.h, rf_i2c_slave_poll). */
void     rf_hook_i2c_poll(void);
/* M3-S3 rf_i2c_slave_disable (§5.10): host_link (M3-S4) calls it when the lock is not I2C (UART lock, a
 * fixed UART setting or strap, USB-only); idempotent. Defined in i2c_slave.c since the S3 + S4 merge
 * (§15.12; = rf_i2c_slave_disable). The
 * I2C slave reports each committed trigger transaction with host_link_i2c_note() (host_link.h, ISR-safe)
 * so that auto mode can lock I2C (§6.5). */
void     rf_hook_i2c_disable(void);
/* M3-S4 host_link (§6.5): init with the settings snapshot, poll (UART ring -> PN532 sessions, detection)
 * every iteration / tick, a popped response of the UART / CDC sources (true = consumed). */
void     rf_hook_host_init(const void *settings);
void     rf_hook_host_poll(uint32_t now_us);
bool     rf_hook_host_rsp(const rf_rsp_t *rs);
/* M3-S4 §6.6: the log sink (the diagnostics policy after host lock). Returns how many of b[0, n) it
 * took (the rest is offered again). S1: the diagnostics UART, non-blocking (FIFO space only). */
uint32_t rf_hook_log_sink(const uint8_t *b, uint32_t n);
/* M3-S4 §6.6: whether core1 drains rf_log into rf_hook_log_sink now. False: the text stays in the log
 * rings for the I2C LogPort (0x2080) and CDC /log (draining would consume it). */
bool     rf_hook_log_sink_on(void);
/* M3-S5 USB (src/host/usb_app.c): a popped response of RF_SRC_CDC (host_link's rf_hook_host_rsp routes it
 * here; the CDC pn532_sess_t is S5's, a second instance of pn532_sess_* with src RF_SRC_CDC, hsu false), or
 * of RF_SRC_BOOT that is not the boot sequence's STORE_BOOT (rf_core1 routes usb_msc's FAT_FLUSH /
 * FAT_FORMAT here, D-S5.1). True = consumed. */
bool     rf_hook_cdc_rsp(const rf_rsp_t *rs);
/* M3-S5 USB (§7.1): usb_app_init / usb_app_task (src/host/usb_app.c). */
void     rf_hook_usb_init(void);
void     rf_hook_usb_task(void);
/* M3-S5 CDC /log mirror (§6.4, §6.6; src/host/usb_cdc.c), used by host_link's rf_hook_log_sink / _on:
 * whether the console asked for the mirror (host_link adds the D-S4.12 rule: never under an I2C lock),
 * and the mirror sink (all: the UART drain already took b[0, n), mirror what fits and return n; else
 * return how many bytes it took). */
bool     rf_hook_cdc_log_on(void);
uint32_t rf_hook_cdc_log_sink(const uint8_t *b, uint32_t n, bool all);
/* M3-S7c /stats (src/host/usb_cdc.c; rf_stats.h): further groups after core0's and core1's own, one line each:
 * fill *out with group i (i = 0, 1, ...: out->g = a static rf_stats_grp_t, out->v[0, g->n) its values, at most
 * RF_STATS_N_MAX, line <= RF_STATS_LINE_MAX) and return true; false past the last group. core1 thread, read at
 * print time; must not block. The interface M3-S7b fills with the painted-stack high-water marks. S7
 * integration (D-S7.1): defined in src/app/rf_stats_stack.c, one group "stack" (c0_used c0_size c0_painted
 * c1_used c1_size c1_painted, bytes, rf_stack_stats); the S1-style default in rf_app_hooks.c is gone. */
struct rf_stats_vals;
bool     rf_hook_stats_more(uint32_t i, struct rf_stats_vals *out);

#endif /* RF_APP_HOOKS_H */
