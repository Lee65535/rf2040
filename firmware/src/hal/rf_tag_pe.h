// SPDX-License-Identifier: MIT
/* Pause-end probe (docs/m2a-design.md §2.2; contract: rf_tag_rx_pause_end()
 * in rf_tag.h). SDK-free on purpose: src/hal/tag.c and the host tag-HAL
 * mock (tests/host/fwtest_tag_engine.c) compile THIS loop, each with its
 * own register accessors, so the host tests exercise the firmware's
 * qualification logic, not a copy of it.
 *
 * The includer defines, before including this header:
 *   RF_TAG_PE_QUEUED()  nonzero if a pause word is queued (RX FIFO not empty)
 *   RF_TAG_PE_HIGH()    nonzero if the tag-RX pin (rf_board.tag_rx) reads high
 *                       (ONE pin sample)
 *   RF_TAG_PE_CTR()     the 16-bit time-base counter (one read)
 *   RF_TAG_PE_ARM()     clear the pin's falling-edge latch; in effect before
 *                       anything after it is sampled
 *   RF_TAG_PE_DIPPED()  nonzero if the pin is low now or fell since the last
 *                       RF_TAG_PE_ARM() (one read of the latch + level)
 * and optionally RF_TAG_PE_ON_SPIKE() (a rejected rise; default: nothing),
 * RF_TAG_PE_DECL (declarations at the top of the probe, e.g. register
 * pointers the accessors use; default: nothing) and
 * RF_TAG_PE_POLL_A(k, c0w): phase A plus the c0 read as ONE unit, so the
 * firmware can fix its instruction order (src/hal/tag.c: inline asm; the
 * end latency RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC is derived from that code,
 * not from whatever the compiler schedules). Contract: repeat { --k; if k
 * reached 0 stop (k == 0, c0w unspecified); one pin sample; if high: one
 * counter read into c0w, stop } -- i.e. exactly the default below.
 *
 * Rise qualification (RF_TAG_PAUSE_END_QUAL_TICKS = 30/fc, rf_tag_engine.h
 * has the derivation: at least the meter's 16-tick glitch rule, and long
 * enough that no rise inside a plausible pause other than its final rise
 * can give a plausible width). Each round first ARMs the falling-edge
 * latch with the pin low: clear, sample the pin, and if it is low but the
 * latch already caught a fall (the pin was high at the clear: the probe
 * started inside a spike) clear again. Then phase A polls the pin (pin
 * only: shortest period, shortest latency); the first high sample ends A
 * and the counter is read at once (c0, the candidate end). Phase B accepts
 * the candidate only if no DIPPED read shows a low level or a fall until a
 * counter read >= c0 + QUAL (the counter every 4th poll, read BEFORE that
 * poll's DIPPED read). The latch sees every transition of the synchronised
 * input, so on acceptance the pin, low and with no fall pending at the
 * ARM, did not fall again until a moment later than c0 + QUAL - 1 ticks:
 * it rose exactly once, at or before the first high sample, and stayed
 * high for the whole window. No dip, however short, is missed between
 * samples; c0 follows that single rise by the latency (never early). A
 * dip rejects the candidate (a spike: the end is the last rise followed by
 * the whole window of carrier) and a new round starts; if the pin is
 * already high again at its ARM (the dip ended), the round's candidate is
 * taken at once and c0 follows the rise by more (late, never early). A
 * candidate whose high sample was NOT preceded by a low phase-A sample of
 * the same round (the pin high at the ARM, or high at phase A's first
 * poll: the rise fell between the ARM's sample and that poll, ~17+ clk_sys)
 * has no tight bracket: if it qualifies, the probe returns
 * RF_TAG_PE_OK_LATE (late by up to ~59 / 65 clk_sys = 2.4/fc at 25x, 6.5/fc
 * at 10x, host model) instead of RF_TAG_PE_OK; the width tracker prefers an earlier
 * pause's borrowed width to it and uses it only before the nominal width
 * (RF_TAG_PW_FLAGGED, rf_tag_engine.h; docs/clk-ratio-design.md §3.4). Only
 * RF_TAG_PE_OK ends have the steady latency RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC. A
 * fall latched during phase A from a spike narrower than one A poll
 * (missed by the samples) also rejects the next candidate: a later end,
 * never an earlier one. Every iteration of A and B, every re-ARM and every
 * rejected round decrements one shared bound (RF_TAG_PAUSE_END_SPIN_MAX),
 * and every rejected round also checks a wall-clock bound
 * (RF_TAG_PAUSE_END_TMAX_TICKS from the probe start): hard worst case
 * SPIN_MAX x the costliest decrement (~44 us at both ratios: SPIN_MAX
 * is scaled with the clock, rf_tag_engine.h), no
 * unbounded wait (NFR-4), no division, no calls. Latency of c0 behind the rise:
 * RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC in rf_tag_engine.h.
 *
 * Clean-room: fresh implementation. */
#ifndef RF_TAG_PE_H
#define RF_TAG_PE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_tag_engine.h"   /* RF_TAG_PAUSE_END_SPIN_MAX, _QUAL_TICKS */

#if !defined(RF_TAG_PE_QUEUED) || !defined(RF_TAG_PE_HIGH) || !defined(RF_TAG_PE_CTR) || \
    !defined(RF_TAG_PE_ARM) || !defined(RF_TAG_PE_FELL) || !defined(RF_TAG_PE_DIPPED)
#error "define RF_TAG_PE_QUEUED/HIGH/CTR/ARM/FELL/DIPPED() before rf_tag_pe.h"
#endif
#ifndef RF_TAG_PE_ON_SPIKE
#define RF_TAG_PE_ON_SPIKE() ((void)0)
#endif
#ifndef RF_TAG_PE_DECL
#define RF_TAG_PE_DECL
#endif
#ifndef RF_TAG_PE_POLL_A
#define RF_TAG_PE_POLL_A(k, c0w)                    \
    do {                                            \
        for (;;) {                                  \
            if (--(k) == 0u) {                      \
                break;                              \
            }                                       \
            if (RF_TAG_PE_HIGH()) {                 \
                (c0w) = (uint32_t)RF_TAG_PE_CTR();  \
                break;                              \
            }                                       \
        }                                           \
    } while (0)
#endif

/* rf_tag_pe_probe() results; only RF_TAG_PE_OK and RF_TAG_PE_OK_LATE write
 * *end16. A caller that wants a bool takes "== RF_TAG_PE_OK" (src/hal/tag.c):
 * *end16 is then still written for a flagged end, which the engine detects
 * with a sentinel (tag_engine.c pause_seen()). */
#define RF_TAG_PE_OK      0u   /* qualified rise: *end16 = counter at its first high sample */
#define RF_TAG_PE_BUSY    1u   /* a pause word is queued: CPU behind, pin may show a later pause */
#define RF_TAG_PE_LATE    2u   /* pin already high at the first sample: pause over */
#define RF_TAG_PE_TIMEOUT 3u   /* bound hit (stuck low, or spikes until the bound) */
#define RF_TAG_PE_OK_LATE 4u   /* qualified rise, but its high sample was not preceded by a
                                  low phase-A sample of the round (pin high at the ARM, or at
                                  A's first poll): *end16 written, late by an unknown amount
                                  up to ~65 clk_sys, never early: NOT a measurement */

static inline __attribute__((always_inline)) uint32_t rf_tag_pe_probe(uint16_t *end16)
{
    RF_TAG_PE_DECL
    if (RF_TAG_PE_QUEUED()) {
        return RF_TAG_PE_BUSY;
    }
    uint32_t k = RF_TAG_PAUSE_END_SPIN_MAX;
    const uint16_t cs = (uint16_t)RF_TAG_PE_CTR();   /* wall-clock bound origin */
    bool first = true;
    for (;;) {
        /* ARM with the pin low and no fall pending (or the pin high) */
        bool high;
        for (;;) {
            RF_TAG_PE_ARM();
            high = RF_TAG_PE_HIGH();
            if (high || !RF_TAG_PE_FELL()) {
                break;
            }
            if (--k == 0u) {
                return RF_TAG_PE_TIMEOUT;
            }
        }
        if (first && high) {
            return RF_TAG_PE_LATE;   /* pause over before the first look */
        }
        first = false;
        /* A: pin-only poll until a high sample, the counter read right
         * after it (RF_TAG_PE_POLL_A). k counts the polls, so "ka - k <= 1"
         * afterwards means no low A sample came first (pin high at the ARM,
         * or at A's first poll); computed after c0, from values the loop
         * keeps anyway (no extra work or live register in the loop). */
        const uint32_t ka = k;
        uint32_t c0w;
        if (!high) {
            RF_TAG_PE_POLL_A(k, c0w);
            if (k == 0u) {
                return RF_TAG_PE_TIMEOUT;
            }
        } else {
            c0w = (uint32_t)RF_TAG_PE_CTR();
        }
        const uint16_t c0 = (uint16_t)c0w;
        const bool loose = ka - k <= 1u;
        /* B: no low level and no fall until the counter is QUAL past c0 */
        for (;;) {
            if ((k & 3u) == 0u) {
                const uint16_t c = (uint16_t)RF_TAG_PE_CTR();
                if (RF_TAG_PE_DIPPED()) {
                    break;   /* low again: a spike, not the end */
                }
                if ((uint16_t)(c - c0) >= (uint16_t)RF_TAG_PAUSE_END_QUAL_TICKS) {
                    *end16 = c0;
                    return loose ? RF_TAG_PE_OK_LATE : RF_TAG_PE_OK;
                }
            } else if (RF_TAG_PE_DIPPED()) {
                break;
            }
            if (--k == 0u) {
                return RF_TAG_PE_TIMEOUT;
            }
        }
        RF_TAG_PE_ON_SPIKE();
        /* A rejected round always costs one decrement AND checks the
         * wall-clock bound: a round can break at its first phase-B poll
         * with no other decrement (pin high at the ARM, dip before the
         * next latch read), so chatter synchronised with the loop must not
         * keep it spinning (NFR-4). */
        if (--k == 0u ||
            (uint16_t)((uint16_t)RF_TAG_PE_CTR() - cs) >= (uint16_t)RF_TAG_PAUSE_END_TMAX_TICKS) {
            return RF_TAG_PE_TIMEOUT;
        }
    }
}

#endif /* RF_TAG_PE_H */
