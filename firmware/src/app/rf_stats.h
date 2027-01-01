// SPDX-License-Identifier: MIT
/* Host-visible counters: the CDC console's "/stats" (docs/m3-design.md §15.17, M3-S7c; D-S7c.2 .. D-S7c.6).
 *
 * Every slice counts its events in a stats struct of its own (rf_dispatch_stats, rf_flash_stats,
 * rf_store_stats, rf_sniff_stats, rf_i2c_slave_stats, rf_uart_host_stats, host_link_stats, usb_cdc_stats,
 * usb_msc_stats, rf_core1_stats, rf_flash_park_stats, rf_log_dropped). Until M3-S7 nothing showed them to
 * a host (§15.9, D-S4.7: no UART console). "/stats" on the CDC console prints them, one group per line:
 *     /stats <group> <key>=<decimal> <key>=<decimal> ...\r\n
 * ending with "/stats end\r\n". Keys are the struct field names, so a line reads against the header that
 * declares the value. Values are unsigned decimals (no reset on read).
 *
 * Ownership (L1, §1.2): each core reads only its own counters.
 *  - core0's (dispatcher, flash, store, sniffer, sniff decoder, reader and tag) are copied by core0 into an
 *    rf_stats_c0_t that core1 lends with RF_OP_STATS (request lane, no RF effect: a running tag / sniff
 *    session or PN532 continuation keeps running; a flash op ahead of it delays it <= 448 ms, §2.2). The
 *    copy is consistent (one dispatcher step), and the answer itself shows the dispatcher is serving.
 *    rf_hook_stats_c0 (src/app/rf_stats_c0.c) is the core0 side.
 *  - core1's are read on core1 while the line is printed (rf_stats_c1_group, src/app/rf_stats_c1.c).
 *  - Further groups come from rf_hook_stats_more (rf_app_hooks.h): the interface M3-S7b fills with the
 *    painted-stack high-water marks; its default (rf_app_hooks.c) adds nothing.
 *
 * Pure part (this header's rf_stats_fmt*, rf_stats_c0_group; src/app/rf_stats.c): no SDK, host-tested
 * (tests/host/test_stats.c: every key of every group against its struct field, the line bound). */
#ifndef RF_STATS_H
#define RF_STATS_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_dispatch.h"
#include "rf_flash.h"
#include "rf_pers.h"
#include "rf_reader.h"
#include "rf_store.h"
#include "sniff14a.h"
#include "sniff14a_dec.h"

#define RF_STATS_N_MAX    21u     /* values in one group (one line) */
#define RF_STATS_LINE_MAX 512u    /* longest line of any group, rf_stats_fmt_max (test_stats checks it) */

/* one group: "/stats <name>" and n keys */
typedef struct {
    const char *name;
    const char *const *key;
    uint32_t n;
} rf_stats_grp_t;

/* one group's values (v[0 .. g->n)) */
typedef struct rf_stats_vals {
    const rf_stats_grp_t *g;
    uint32_t v[RF_STATS_N_MAX];
} rf_stats_vals_t;

/* core0's counters and diagnostics, copied into the buffer RF_OP_STATS lends (a[0] = its size). */
#define RF_STATS_C0_MAGIC 0x30435453u   /* "STC0" */
typedef struct {
    uint32_t magic;                   /* RF_STATS_C0_MAGIC once filled */
    rf_dispatch_stats_t disp;
    rf_flash_stats_t flash;
    rf_store_stats_t store;
    rf_sniff_stats_t sniff;
    rf_sniff_dec_stats_t sdec;        /* the tag-on decoder of the last session (sniff14a.c) */
    rf_reader_diag_t reader;
    rf_pers_diag_t tag;
    rf_pers_stats_t tag_stats;
} rf_stats_c0_t;

/* The tag-on decoder's counters of the current / last sniff session (src/sniff/sniff14a.c; core0). */
const rf_sniff_dec_stats_t *rf_sniff_dec_stats(void);

/* Worst-case bytes of g's line ("/stats " + name + per key " key=" + 10 digits + "\r\n"). */
uint32_t rf_stats_fmt_max(const rf_stats_grp_t *g);
/* The line of s into out[0, max); returns its length, 0 if rf_stats_fmt_max(s->g) > max (nothing written). */
uint32_t rf_stats_fmt(char *out, uint32_t max, const rf_stats_vals_t *s);
/* Group i (0 ..) of core0's snapshot c0: disp, flash, store, sniff, sdec, reader, tag, tagrssi.
 * False past the last. Pure. */
bool     rf_stats_c0_group(const rf_stats_c0_t *c0, uint32_t i, rf_stats_vals_t *out);
/* Group i (0 ..) of core1's counters, read now: sys, core1, i2c, regmap, uart, hlink, cdc, msc, park, log.
 * False past the last. core1 thread (src/app/rf_stats_c1.c, app image). */
bool     rf_stats_c1_group(uint32_t i, rf_stats_vals_t *out);
/* Latch the reset cause for "/stats sys" wd_reboot / wd_any (D-S7c.7). core0, main.c, BEFORE
 * watchdog_enable() (which rewrites the scratch register the SDK's watchdog_enable_caused_reboot reads)
 * and before core1's launch. src/app/rf_stats_c1.c. */
void     rf_stats_boot_latch(void);

#endif /* RF_STATS_H */
