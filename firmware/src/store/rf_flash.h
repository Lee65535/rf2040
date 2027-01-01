// SPDX-License-Identifier: MIT
/* Flash access, core0 backend (docs/m3-design.md §4.1, flash map §1.6; M3-S2). The pure half (layout,
 * record logs, FAT block-0 journal, slot commit log) is rf_flash_log.[ch]; this module is the device
 * under it: rf_flash_dev implements rf_fl_dev_t with the XIP no-alloc alias for reads and
 * flash_safe_execute(rf_flash_op_cb) for erase / page program.
 *
 * Rules (§4.1 "what runs from RAM during a flash op", enforced here):
 *   1. rf_flash_op_cb is an SRAM function (RF_FLASH_RAMFUNC) that calls only flash_range_erase and
 *      flash_range_program (SDK RAM functions): no libc, no printf. check_ramfunc host root (build.sh)
 *      whose only allowed flash boundary is the SDK's own dead hard_assert path in those two functions
 *      (--flash-ok hard_assertion_failure; offs + count <= 2 MB is guaranteed by the gate below;
 *      docs/m3-design.md §15.9 D-S2.1).
 *   2. The source buffer is in SRAM: any src in [0x10000000, 0x20000000) (XIP, every alias) is refused
 *      with RF_FL_RANGE (host builds: any src inside the flash model).
 *   3. core1 is parked (rf_flash_park.h) for the whole callback: one flash_safe_execute per sector op.
 *   4. Writes run only while the dispatcher's flash lane is open (rf_flash_lane(true), set by the store
 *      backend around one RF_OP_* flash op, never during a session chunk: the dispatcher stops / pauses
 *      the session first, §3.3) and never with IRQs masked (PRIMASK set = inside an RF timed region):
 *      otherwise RF_FL_NOT_READY, nothing written.
 *   6. Start gate: rf_flash_core1_ready() (rf_flash_park.c) must be true, else RF_FL_NOT_READY.
 *   Retries: flash_safe_execute failing BEFORE the callback ran (core1 did not park within
 *   RF_APP_FLASH_LOCK_TIMEOUT_MS) is retried up to RF_FLASH_LOCK_RETRIES (2) times, then RF_FL_LOCKOUT.
 *   A failure after the callback ran (an exit timeout: SDK lockout fallback only) is not retried: the
 *   result is verified like a success.
 *   Verify: every write is read back through rf_flash_ptr (no-alloc alias: reads never evict the XIP
 *   cache): [0, len) == src and, after an erase, [len, 4096) all 0xFF; else RF_FL_VERIFY.
 *
 * As built (§15.9): the §4.1 rf_flash_write_sector(off, src) is the 4 KB case of rf_flash_write(off,
 * src, len) (erase + program len bytes, len a multiple of 256, 0 = erase only), and rf_flash_program
 * (page program without erase) exists for the log appends; both run ONE flash_safe_execute each. */
#ifndef RF_FLASH_H
#define RF_FLASH_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_flash_log.h"   /* layout constants, rf_fl_err_t, rf_fl_rec_t, rf_fl_dev_t */

/* SRAM placement of the flash-op callback and the park (§4.1 rules 1 and 3): the SDK's
 * __not_in_flash_func section on the target; on host builds a named section, so fwtest_flash_park can
 * check by address that no function outside it runs while core1 is parked or a flash op is open. */
#if defined(RF_FIRMWARE)
#define RF_FLASH_RAMFUNC(name) __attribute__((noinline, section(".time_critical." #name))) name
#else
#define RF_FLASH_RAMFUNC(name) __attribute__((noinline, section("rf_ramtext"))) name
#endif

#define RF_FLASH_LOCK_RETRIES 2u

/* No-alloc XIP alias: reads never allocate in (or evict from) the XIP cache. */
#if defined(RF_FIRMWARE)
#include "hardware/regs/addressmap.h"
static inline const uint8_t *rf_flash_ptr(uint32_t off)
{
    return (const uint8_t *)(XIP_NOCACHE_NOALLOC_BASE + off);
}
#else
extern uint8_t *rf_flash_host_mem;     /* host fwtests: the flash model (RF_FLASH_SIZE_MIN bytes) */
static inline const uint8_t *rf_flash_ptr(uint32_t off)
{
    return rf_flash_host_mem + off;
}
#endif

/* One flash-op description, the argument of rf_flash_op_cb (SRAM). */
typedef struct {
    uint32_t off;            /* flash offset (sector-aligned for an erase, page-aligned otherwise) */
    const uint8_t *src;      /* SRAM */
    uint32_t len;            /* bytes to program (multiple of 256), 0 = none */
    uint8_t erase;           /* 1: erase the 4 KB sector at off first */
    volatile uint8_t ran;    /* set by the callback */
} rf_flash_op_t;

void rf_flash_op_cb(void *op);         /* SRAM; only flash_range_erase / flash_range_program */

/* core0 only (dispatcher flash lane). */
void        rf_flash_lane(bool open);  /* the store backend brackets each flash-lane op with it (rule 4) */
rf_fl_err_t rf_flash_write(uint32_t off, const uint8_t *src, uint32_t len);   /* erase + program len */
rf_fl_err_t rf_flash_write_sector(uint32_t off, const uint8_t *src);          /* §4.1: 4 KB */
rf_fl_err_t rf_flash_program(uint32_t off, const uint8_t *src, uint32_t len); /* no erase; one sector */
/* §4.1 wrappers over the pure logs: log_off = RF_FLASH_JLOG_OFF or RF_FLASH_SLOTLOG_OFF (else
 * RF_FL_RANGE / false). The append takes r->target and r->crc_data (magic, seq, crc_rec are the log's). */
rf_fl_err_t rf_flash_log_append(uint32_t log_off, const rf_fl_rec_t *r);
bool        rf_flash_log_last(uint32_t log_off, uint16_t target, rf_fl_rec_t *out);

bool        rf_flash_core1_ready(void);   /* rf_flash_park.c: core1 ran rf_flash_park_init */

extern const rf_fl_dev_t rf_flash_dev;    /* the device for the pure layer (rf_flash_log.h) */

typedef struct {
    uint32_t ops;          /* flash_safe_execute callbacks run */
    uint32_t lockouts;     /* flash_safe_execute failures before the callback (each retried or final) */
    uint32_t verify_fail;
    uint32_t refused;      /* RANGE / NOT_READY / SRAM-source refusals */
} rf_flash_stats_t;
const rf_flash_stats_t *rf_flash_stats(void);

#endif /* RF_FLASH_H */
