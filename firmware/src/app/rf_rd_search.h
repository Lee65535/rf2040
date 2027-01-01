// SPDX-License-Identifier: MIT
/* Reader receive-threshold search planner (docs/c2-fix-contract.md §1 R1). Pure C: no SDK headers; host-tested
 * by tests/host/test_rd_search.c; rf_reader.c drives it on core0 (flash) with real probe frames.
 *
 * The planner only orders DAC duties and keeps the evidence; the caller applies each duty, sends its probe
 * frame and reports hit / miss. Two phases:
 *  - scan: start, then outward alternately start + k*step, start - k*step (k = 1, 2, ...), each clamped to
 *    [lo, hi]; a side that reaches its bound probes the bound once and stops, the other side continues;
 *  - edges: from the first hit, step outward by estep (max(1, step / RF_RD_EDGE_DIV)) first up, then down,
 *    until the first miss, the bound, or RF_RD_EDGE_MAX steps per side. The window is [w_lo, w_hi], the
 *    outermost hits; the centre is the rounded midpoint (w_lo + w_hi + 1) / 2.
 * max_steps bounds every rf_rd_search_next() call, edge probes included. The time budget is the caller's.
 *
 * Why (bench): the working reader windows are only 6-12 DAC counts wide at x10 and sit anywhere from 80 % to
 * 158 % of the idle peak (docs/c2-physical-2026-12-21.md, docs/c2-auto-v4-enclosure-2026-12-21.md: at ~5 mm
 * the v4 percentage list jumped from DAC 243 to 287 at peak 255, across the only hit at 242). */
#ifndef RF_RD_SEARCH_H
#define RF_RD_SEARCH_H

#include <stdbool.h>
#include <stdint.h>

/* ---- tunables (bench-fitted; docs/c2-fix-contract.md §1, sources above) ---- */
/* Search range in percent of the idle peak: the bench saw working windows from 80 % (FeliCa Lite-S) to 158 %
 * (original Ultralight) of the peak (docs/c2-physical-2026-12-21.md), so 70 .. 170 % keeps a margin. */
#ifndef RF_RD_LO_PCT
#define RF_RD_LO_PCT 70u
#endif
#ifndef RF_RD_HI_PCT
#define RF_RD_HI_PCT 170u
#endif
/* Scan step in per mille of the peak (20 = 2 %: 5 counts at peak 255, against 6-12-count windows at x10;
 * docs/c2-auto-v4-enclosure-2026-12-21.md). At least 1 count. */
#ifndef RF_RD_STEP_PERMILLE
#define RF_RD_STEP_PERMILLE 20u
#endif
/* Edge probes per side after the first hit (contract R1). */
#ifndef RF_RD_EDGE_MAX
#define RF_RD_EDGE_MAX 8u
#endif
/* Edge step = max(1, scan step / RF_RD_EDGE_DIV): finer than the scan so a 6-count window gets a centre
 * within about one count of the middle (as built, docs/c2-fix-contract.md §8). */
#ifndef RF_RD_EDGE_DIV
#define RF_RD_EDGE_DIV 2u
#endif
/* FeliCa fine fallback: the normal 2 % scan (5 counts at x10, 10 at x25) can skip a window narrower than the
 * step. If it exhausts without a hit, a second pass covers the same range at one DAC count per probe
 * (docs/c2-fix-bench.md, 5 mm: the manual sweep used step 2 / 4 and the NFC-A window is only ~6 counts wide). */
#ifndef RF_RD_FELICA_FINE_STEP
#define RF_RD_FELICA_FINE_STEP 1u
#endif
#ifndef RF_RD_FELICA_FINE_MAX_STEPS
#define RF_RD_FELICA_FINE_MAX_STEPS 0xFFFFu
#endif

/* Search budgets used by rf_reader.c (contract R3). A full search: at most RF_RD_SEARCH_MAX_STEPS probes and
 * RF_RD_SEARCH_MS on the clock (time_us_32) per poll. A deferred poll (a PN532 retry, rf_reader_defer_probes):
 * at most RF_RD_LOCAL_STEPS probes and RF_RD_LOCAL_MS of the same full-range scan, no peak probe. RF_RD_LOCAL_MS is an as-built addition
 * (docs/c2-fix-contract.md §8): a continuation step stays near the dispatcher's one-attempt bound
 * (docs/m3-design.md §2.2: <= 60 ms) when the DAC filter settle of six probes (~31 ms at x10) adds up. */
#ifndef RF_RD_SEARCH_MS
#define RF_RD_SEARCH_MS 250u
#endif
#ifndef RF_RD_SEARCH_MAX_STEPS
#define RF_RD_SEARCH_MAX_STEPS 64u
#endif
#ifndef RF_RD_LOCAL_STEPS
#define RF_RD_LOCAL_STEPS 6u
#endif
#ifndef RF_RD_LOCAL_MS
#define RF_RD_LOCAL_MS 20u
#endif

typedef struct {
    uint16_t peak, start, lo, hi, step, estep, max_steps;
    uint16_t n;             /* rf_rd_search_next() calls that returned a duty */
    uint16_t k_up, k_dn;    /* scan: the next multiple of step on each side */
    uint16_t last;          /* duty last returned */
    uint16_t w_lo, w_hi;    /* the window found so far (valid with RD_S_HIT) */
    uint16_t d_min, d_max;  /* lowest / highest duty returned (diagnostics) */
    uint8_t  phase;         /* RD_PH_* (rf_rd_search.c) */
    uint8_t  edge_i;        /* edge probes taken in the current direction */
    uint8_t  flags;         /* RD_S_* (rf_rd_search.c) */
} rf_rd_search_t;

/* Start a search. lo / hi: the probe range (lo > hi: nothing to probe); start is clamped into it; step 0 counts
 * as 1. peak is recorded only (rf_rd_search_peak, the caller's resume check). */
void     rf_rd_search_begin(rf_rd_search_t *s, uint16_t peak, uint16_t start, uint16_t lo, uint16_t hi,
                            uint16_t step, uint16_t max_steps);
/* The next duty to probe; false when the search is over (window edges found, range or max_steps spent).
 * A duty that was not reported counts as a miss. */
bool     rf_rd_search_next(rf_rd_search_t *s, uint16_t *duty);
/* The probe result for the duty last returned by rf_rd_search_next (ignored when none is outstanding). */
void     rf_rd_search_report(rf_rd_search_t *s, bool hit);
/* True once a duty hit: centre (rounded midpoint) and the window found so far (any pointer may be NULL). */
bool     rf_rd_search_result(const rf_rd_search_t *s, uint16_t *centre, uint16_t *w_lo, uint16_t *w_hi);
/* rf_rd_search_next() calls that returned a duty. */
uint16_t rf_rd_search_steps(const rf_rd_search_t *s);
/* True when rf_rd_search_next() has returned false (nothing more to probe). */
bool     rf_rd_search_done(const rf_rd_search_t *s);
/* The peak given to rf_rd_search_begin. */
uint16_t rf_rd_search_peak(const rf_rd_search_t *s);
/* Lowest / highest duty returned so far (0 / 0 before the first). */
void     rf_rd_search_span(const rf_rd_search_t *s, uint16_t *d_min, uint16_t *d_max);

/* The contract's range and step for a peak (R1): lo = round(peak * lo_pct / 100), hi = round(peak * hi_pct / 100),
 * both clamped to [1, top]; step = max(1, round(peak * step_permille / 1000)). */
void     rf_rd_search_bounds(uint16_t peak, uint16_t top, uint32_t lo_pct, uint32_t hi_pct, uint32_t step_permille,
                             uint16_t *lo, uint16_t *hi, uint16_t *step);

#endif /* RF_RD_SEARCH_H */
