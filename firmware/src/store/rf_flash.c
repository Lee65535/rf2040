// SPDX-License-Identifier: MIT
/* Flash access, core0 backend (docs/m3-design.md §4.1; M3-S2). See rf_flash.h for the rules. core0,
 * flash code, except rf_flash_op_cb (SRAM). */
#include "rf_flash.h"

#include <string.h>

#include "rf_app_cfg.h"     /* RF_APP_FLASH_LOCK_TIMEOUT_MS */
#include "pico/flash.h"     /* flash_safe_execute (target: pico_flash; host: tests/host/mock) */
#include "hardware/flash.h" /* flash_range_erase / flash_range_program (SDK RAM functions; host: mock) */

#if defined(RF_FIRMWARE)
static inline bool irqs_masked(void)
{
    uint32_t v;
    __asm volatile("mrs %0, primask" : "=r"(v));
    return (v & 1u) != 0u;
}
static inline bool src_in_flash(const uint8_t *src)
{
    const uint32_t a = (uint32_t)src;
    return a >= 0x10000000u && a < 0x20000000u;     /* XIP and all its aliases (§4.1 rule 2) */
}
#else
bool rf_flash_host_masked(void);       /* fwtests: "IRQs masked" model */
static inline bool irqs_masked(void) { return rf_flash_host_masked(); }
static inline bool src_in_flash(const uint8_t *src)
{
    return src >= rf_flash_host_mem && src < rf_flash_host_mem + RF_FLASH_SIZE_MIN;
}
#endif

static bool s_lane;
static rf_flash_stats_t S;

const rf_flash_stats_t *rf_flash_stats(void) { return &S; }

void rf_flash_lane(bool open)
{
    s_lane = open;
}

/* §4.1 rule 1: SRAM, only the two SDK RAM functions (they run the cloned boot2 again at the end, rule 5). */
void RF_FLASH_RAMFUNC(rf_flash_op_cb)(void *p)
{
    rf_flash_op_t *o = (rf_flash_op_t *)p;
    if (o->erase) flash_range_erase(o->off, RF_FLASH_SECTOR);
    if (o->len != 0u) flash_range_program(o->off, o->src, o->len);
    o->ran = 1u;
}

static rf_fl_err_t gate(uint32_t off, const uint8_t *src, uint32_t len)
{
    if (!s_lane || irqs_masked() || !rf_flash_core1_ready()) {
        S.refused++;
        return RF_FL_NOT_READY;
    }
    if (off < RF_FLASH_SLOTS_OFF || off >= RF_FLASH_SIZE_MIN || len > RF_FLASH_SECTOR ||
        (len % RF_FLASH_PAGE) != 0u || (len != 0u && (src == (const uint8_t *)0 || src_in_flash(src)))) {
        S.refused++;
        return RF_FL_RANGE;
    }
    return RF_FL_OK;
}

/* One flash_safe_execute (+ retries while the park could not be entered). */
static rf_fl_err_t run(rf_flash_op_t *op)
{
    for (uint32_t t = 0; t <= RF_FLASH_LOCK_RETRIES; t++) {
        op->ran = 0u;
        const int rc = flash_safe_execute(rf_flash_op_cb, op, RF_APP_FLASH_LOCK_TIMEOUT_MS);
        if (op->ran) {
            S.ops++;
            return RF_FL_OK;           /* an exit-side failure is judged by the verify */
        }
        (void)rc;
        S.lockouts++;
    }
    return RF_FL_LOCKOUT;
}

static bool all_ff(const uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (p[i] != 0xFFu) return false;
    }
    return true;
}

rf_fl_err_t rf_flash_write(uint32_t off, const uint8_t *src, uint32_t len)
{
    rf_fl_err_t e = gate(off, src, len);
    if (e == RF_FL_OK && (off % RF_FLASH_SECTOR) != 0u) e = RF_FL_RANGE;
    if (e != RF_FL_OK) return e;
    rf_flash_op_t op = { off, src, len, 1u, 0u };
    e = run(&op);
    if (e != RF_FL_OK) return e;
    const uint8_t *f = rf_flash_ptr(off);
    if ((len != 0u && memcmp(f, src, len) != 0) || !all_ff(f + len, RF_FLASH_SECTOR - len)) {
        S.verify_fail++;
        return RF_FL_VERIFY;
    }
    return RF_FL_OK;
}

rf_fl_err_t rf_flash_write_sector(uint32_t off, const uint8_t *src)
{
    return rf_flash_write(off, src, RF_FLASH_SECTOR);
}

rf_fl_err_t rf_flash_program(uint32_t off, const uint8_t *src, uint32_t len)
{
    rf_fl_err_t e = gate(off, src, len);
    if (e == RF_FL_OK && (len == 0u || (off % RF_FLASH_PAGE) != 0u ||
                          (off / RF_FLASH_SECTOR) != ((off + len - 1u) / RF_FLASH_SECTOR))) {
        S.refused++;
        e = RF_FL_RANGE;
    }
    if (e != RF_FL_OK) return e;
    rf_flash_op_t op = { off, src, len, 0u, 0u };
    e = run(&op);
    if (e != RF_FL_OK) return e;
    /* NOR AND semantics: a 0xFF source byte leaves flash unchanged, so only the programmed (non-0xFF)
     * bytes are checked; the pure layer checks the records it appended byte for byte. */
    const uint8_t *f = rf_flash_ptr(off);
    for (uint32_t i = 0; i < len; i++) {
        if (src[i] != 0xFFu && f[i] != src[i]) {
            S.verify_fail++;
            return RF_FL_VERIFY;
        }
    }
    return RF_FL_OK;
}

/* ---------------------------------------------------------------- rf_fl_dev_t */
static const uint8_t *dev_ptr(void *ctx, uint32_t off)
{
    (void)ctx;
    return rf_flash_ptr(off);
}
static rf_fl_err_t dev_write_sector(void *ctx, uint32_t off, const uint8_t *src, uint32_t len)
{
    (void)ctx;
    return rf_flash_write(off, src, len);
}
static rf_fl_err_t dev_program(void *ctx, uint32_t off, const uint8_t *src, uint32_t len)
{
    (void)ctx;
    return rf_flash_program(off, src, len);
}
const rf_fl_dev_t rf_flash_dev = { dev_ptr, dev_write_sector, dev_program, (void *)0 };

/* ---------------------------------------------------------------- §4.1 log wrappers */
static const rf_fl_log_t *log_of(uint32_t log_off)
{
    if (log_off == RF_FLASH_JLOG_OFF) return &rf_fl_jlog;
    if (log_off == RF_FLASH_SLOTLOG_OFF) return &rf_fl_slog;
    return (const rf_fl_log_t *)0;
}

rf_fl_err_t rf_flash_log_append(uint32_t log_off, const rf_fl_rec_t *r)
{
    const rf_fl_log_t *l = log_of(log_off);
    if (l == (const rf_fl_log_t *)0 || r == (const rf_fl_rec_t *)0) return RF_FL_RANGE;
    return rf_fl_log_append(&rf_flash_dev, l, r->target, r->crc_data, (rf_fl_rec_t *)0);
}

bool rf_flash_log_last(uint32_t log_off, uint16_t target, rf_fl_rec_t *out)
{
    const rf_fl_log_t *l = log_of(log_off);
    if (l == (const rf_fl_log_t *)0) return false;
    return rf_fl_log_last(rf_fl_log_view(&rf_flash_dev, l), l, target, out);   /* spare while committed */
}
