// SPDX-License-Identifier: MIT
/* Tag-RX decode, pure C (docs/m2a-design.md §4; BEH-CAP-2, behaviors.md
 * §6.1, BEH-14A-1): qualified-pause timestamps from rf_rx_pause.pio ->
 * ISO/IEC 14443-2 Type A PCD->PICC modified-Miller framed bits.
 * No SDK includes: host-testable (tests/host/test_tag_rx_decode.c).
 *
 * Time unit: PIO1 ticks of the pause meter, clk_sys / RF_SYS_PER_TAG_TICK
 * (rf_ratio.h: ÷5 at 339 MHz, ÷2 at 135.6 MHz) = 67.8 MHz = 5 ticks per
 * 1/fc at BOTH clock ratios (docs/clk-ratio-design.md §1). Timestamps are
 * uint32 and compared MODULO 2^32 (unsigned differences), so the 63 s wrap
 * of the pause-meter time base is harmless.
 *
 * Thresholds are PROVISIONAL until oracle captures (test-plan T3/T4); they
 * live in rf_tag14a_cfg_t (0 = documented default). */
#ifndef TAG_RX_DECODE_H
#define TAG_RX_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"

/* Pause-meter ticks per 1/fc: 5 at every clock ratio (rf_rx_pause.pio runs
 * at clk_sys / RF_SYS_PER_TAG_TICK = 5 fc). NOT clk_sys per tick: convert
 * clk_sys cycles to ticks with RF_SYS_PER_TAG_TICK (rf_ratio.h). */
#define RF_TAG_TICKS_PER_FC 5u

/* rf_rx_pause.pio word -> interval in ticks (RF_RX_PAUSE_COUNT_CYCLES = 2,
 * RF_RX_PAUSE_COUNT_OFFSET = 5; tests/host/test_pio_sim.py). Word 0 after
 * SM enable is enable -> first qualified pause, so pause k is at
 * sum(interval[0..k]) ticks after enable. */
static inline uint32_t rf_tag_interval_ticks(uint32_t word)
{
    return 2u * word + 5u;
}

/* A frame is complete once no pause followed the last one for this long:
 * the largest gap inside a Miller frame is 256/fc ("1 0 1": X, Y, X), so
 * 256/fc + 32/fc margin (docs/m2a-design.md §4.2). */
#define RF_TAG14A_EOF_SILENCE_NFC 288u

/* Default merge distance (rf_tag14a_cfg_t.merge_ticks = 0), 1/fc: a pause
 * report closer than this to the previous accepted pause is a split
 * re-report of it. Shared with the tag engine's pause-width tracker
 * (rf_tag_pw_pause() in rf_tag_engine.h), which must merge identically. */
#define RF_TAG14A_MERGE_NFC 48u

/* rf_tag14a_cfg_t.flags */
#define RF_TAG14A_LENIENT 1u   /* decode through Miller coding-rule violations */

typedef struct {
    uint32_t ticks_per_fc;  /* 0 -> RF_TAG_TICKS_PER_FC */
    uint32_t merge_ticks;   /* a pause closer than this to the previous ACCEPTED
                               pause is the same pause (high spike inside it,
                               rf_rx_pause.pio header) and is dropped;
                               0 -> RF_TAG14A_MERGE_NFC = 48/fc (legal pauses are >= 128/fc
                               apart; a split pause re-fires <= 32/fc + ~26
                               ticks after its start) */
    uint32_t tol_ticks;     /* max |deviation| of a pause from the half-bit
                               (64/fc) lattice, measured from the previous
                               accepted pause (drift-tracking);
                               0 -> 16/fc */
    uint32_t flags;         /* RF_TAG14A_* */
} rf_tag14a_cfg_t;

typedef struct {
    uint32_t nbits;          /* framed data bits decoded (excl. SOF/EOF) */
    bool     last_bit_one;   /* value of the last framed bit (FDT rule) */
    uint32_t sof_tick;       /* timestamp of the SOF pause (start) */
    uint32_t last_pause_tick;/* timestamp of the frame's last pause (start):
                                the FDT reference is the END of this pause */
    uint32_t npauses;        /* pauses used (after merging) */
    uint32_t violations;     /* Miller coding-rule violations seen */
} rf_tag14a_info_t;

/* Decode ONE frame from pause timestamps t[0..n) (pause starts, modular
 * uint32, non-decreasing modulo 2^32 within the frame). t[0] must be the
 * SOF pause; the caller (tag engine) has already established that the frame
 * is complete (RF_TAG14A_EOF_SILENCE_NFC of silence after t[n-1]).
 *
 * Model (m2a-design §4.1): SOF = Z at half-bit 0. Bit slot s >= 1 spans
 * half-bits 2s, 2s+1. Pause at half 2s = Z (logic 0), at 2s+1 = X
 * (logic 1), none = Y (logic 0). The last pause decides the end:
 *   - at an odd half (X in slot S): data = slots 1..S, last bit 1
 *     (EOF = Y Y follows, no pause);
 *   - at an even half (Z in slot S): that Z is the EOF's logic 0,
 *     data = slots 1..S-1, last bit 0 (it must be 0 by the coding rules).
 * Coding-rule checks (each counts in info->violations; without
 * RF_TAG14A_LENIENT the first one returns RF_FRAMEERR): first data bit 0
 * must be Z; 0 after 0 must be Z; 0 after 1 must be Y; a pause off the
 * lattice (> tol_ticks) or two pauses in one slot are always RF_FRAMEERR.
 *
 * Returns RF_OK, RF_NORESP (n == 0, or SOF+EOF with no data bit),
 * RF_FRAMEERR, RF_PARAM (NULL t/bits_out, more than max_bits bits).
 * info (may be NULL) is filled on every return. RF_RAMFUNC (firmware: SRAM),
 * no division by non-powers of 2. */
rf_status_t rf_tag14a_decode(const uint32_t *t, uint32_t n, const rf_tag14a_cfg_t *c,
                             uint8_t *bits_out, uint32_t max_bits, rf_tag14a_info_t *info);

/* ---- streaming form (docs/clk-ratio-design.md §3.1) ----
 * The same decode, one pause at a time, so the tag engine does the work
 * while the frame is still arriving (each step in the idle time after a
 * pause's end probe) and only rf_tag14a_dec_finish() remains after the
 * EOF silence:
 *     rf_tag14a_dec_start(&d, c, words, max_bits, t[0]);
 *     for (i = 1; i < n; i++) rf_tag14a_dec_step(&d, t[i]);
 *     st = rf_tag14a_dec_finish(&d, &info);
 * gives exactly rf_tag14a_decode(t, n, c, bits, max_bits, &info)'s status
 * and *info for every input with t != NULL and n >= 1 (host-tested on the
 * whole decoder corpus plus random frames), and the same framed bits:
 * bits [0, min(info.nbits, max_bits)) for RF_OK / RF_PARAM (too long) /
 * RF_FRAMEERR. Output differences: the bits go to uint32 WORDS (bit i =
 * words[i >> 5] >> (i & 31); on the little-endian targets that is the
 * byte layout of rf_tag14a_decode's bits_out, so (const uint8_t *)words
 * can be handed to iso14a_picc_*), and dec_start zeroes words[0 ..
 * ceil(max_bits / 32)) so every bit past the decoded ones reads 0.
 * words == NULL (or a ticks_per_fc above the supported range) makes
 * dec_finish return RF_PARAM with an all-zero *info, like the batch call.
 * After the first error, steps only return (the batch call stops there).
 * All three are RF_RAMFUNC, no division, no libc; dec_start's loop is
 * bounded by max_bits / 32, a step costs a few compares (a slow general
 * path only for gaps >= 4.5 half-bits, i.e. violations in lenient mode);
 * dec_start zeroes the words, so call it while there is slack (after the
 * SOF pause's end probe). */
typedef struct {
    uint32_t *words;     /* output (NULL: parameter error) */
    uint32_t max_bits;
    uint32_t h;          /* half-bit, ticks */
    uint32_t merge, tol;
    uint32_t hq[4];      /* q-rounding thresholds 0.5, 1.5, 2.5, 3.5 half-bits */
    uint32_t h45;        /* 4.5 half-bits: fast lattice path below */
    uint32_t t_prev;     /* previous accepted pause */
    uint32_t k;          /* its half index (SOF = 0) */
    uint32_t slot;       /* its bit slot (k >> 1) */
    uint32_t viol;
    uint32_t sof_tick, last_pause_tick, npauses;
    uint8_t  cur_one, pen_one, lenient;
    uint8_t  st;         /* rf_status_t: RF_OK while decoding */
    uint8_t  early;      /* parameter error at start: *info all zero */
} rf_tag14a_dec_t;

void rf_tag14a_dec_start(rf_tag14a_dec_t *d, const rf_tag14a_cfg_t *c, uint32_t *words,
                         uint32_t max_bits, uint32_t t0);
void rf_tag14a_dec_step(rf_tag14a_dec_t *d, uint32_t t);
rf_status_t rf_tag14a_dec_finish(const rf_tag14a_dec_t *d, rf_tag14a_info_t *info);

#endif /* TAG_RX_DECODE_H */
