// SPDX-License-Identifier: MIT
/* Host test of the reader threshold search planner (src/app/rf_rd_search.[ch]; docs/c2-fix-contract.md §1 R1, R6):
 *  - order: start, then start + k*step / start - k*step alternately, clamped to [lo, hi]; a side that reaches its
 *    bound probes it once and stops while the other side continues; start outside the range is clamped;
 *  - edges: from the first hit up then down by estep until a miss, the bound or RF_RD_EDGE_MAX per side; the
 *    rounded-midpoint centre; a window at either bound; a one-count window;
 *  - max_steps bounds every next() call including edge probes; an unreported duty counts as a miss;
 *  - rf_rd_search_bounds (70 / 170 %, 2 % step, clamps);
 *  - a mock-window target (answers only for duty in [w_lo, w_hi]): cold searches from 100 % find windows at
 *    80, 87, 95, 104-108, 121-126, 140 and 158 % of peaks 63, 127, 255 and 656 within the contract's
 *    RF_RD_SEARCH_MAX_STEPS 64, and the hypothetical 5 mm window (DAC 244-260 at peak 255);
 *  - informational: the DAC settle time (rf_thresh_settle_us, x10 and x25 scales) such a cold search costs, the
 *    reason rf_reader.c resumes a search cut by its time budget (docs/c2-fix-contract.md §8). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf_rd_search.h"
#include "rf_thresh_search.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* every duty the planner returns, with no hit anywhere */
static unsigned seq_all(rf_rd_search_t *s, uint16_t *out, unsigned max)
{
    unsigned n = 0;
    uint16_t d;
    while (rf_rd_search_next(s, &d)) {
        if (n < max) out[n] = d;
        n++;
        rf_rd_search_report(s, false);
        if (n > 1000u) break;
    }
    return n;
}

static void test_order(void)
{
    rf_rd_search_t s;
    uint16_t got[64];
    static const uint16_t e1[] = { 100, 110, 90, 120, 80, 130, 70, 140, 60, 150, 50 };
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    unsigned n = seq_all(&s, got, 64);
    CHECK(n == sizeof e1 / sizeof e1[0] && memcmp(got, e1, sizeof e1) == 0, "symmetric order (n %u)", n);
    CHECK(rf_rd_search_done(&s) && rf_rd_search_steps(&s) == n, "done after the range, steps %u",
          rf_rd_search_steps(&s));
    uint16_t d;
    CHECK(!rf_rd_search_next(&s, &d), "stays done");
    CHECK(!rf_rd_search_result(&s, NULL, NULL, NULL), "no result without a hit");
    uint16_t mn, mx;
    rf_rd_search_span(&s, &mn, &mx);
    CHECK(mn == 50u && mx == 150u, "span %u..%u", mn, mx);

    /* clamping: the lower side hits lo first (probed once, clamped), the upper side continues */
    static const uint16_t e2[] = { 100, 110, 90, 120, 85, 130 };
    rf_rd_search_begin(&s, 100, 100, 85, 130, 10, 64);
    n = seq_all(&s, got, 64);
    CHECK(n == 6u && memcmp(got, e2, sizeof e2) == 0, "clamped to [85, 130] (n %u: %u %u %u %u %u %u)", n,
          got[0], got[1], got[2], got[3], got[4], got[5]);
    static const uint16_t e3[] = { 100, 110, 90, 120, 80, 125, 70, 60, 55 };
    rf_rd_search_begin(&s, 100, 100, 55, 125, 10, 64);
    n = seq_all(&s, got, 64);
    CHECK(n == sizeof e3 / sizeof e3[0] && memcmp(got, e3, sizeof e3) == 0, "upper side stops at 125, lower goes on");

    /* start outside the range is clamped; a start on a bound has only one side */
    rf_rd_search_begin(&s, 100, 200, 50, 150, 30, 64);
    n = seq_all(&s, got, 64);
    static const uint16_t e4[] = { 150, 120, 90, 60, 50 };
    CHECK(n == 5u && memcmp(got, e4, sizeof e4) == 0, "start above hi (n %u)", n);
    rf_rd_search_begin(&s, 100, 0, 50, 150, 30, 64);
    n = seq_all(&s, got, 64);
    static const uint16_t e5[] = { 50, 80, 110, 140, 150 };
    CHECK(n == 5u && memcmp(got, e5, sizeof e5) == 0, "start below lo (n %u)", n);

    /* step 0 counts as 1; lo > hi: nothing to probe; lo == hi: one probe */
    rf_rd_search_begin(&s, 3, 3, 2, 4, 0, 64);
    n = seq_all(&s, got, 64);
    CHECK(n == 3u && got[0] == 3u && got[1] == 4u && got[2] == 2u, "step 0 -> 1");
    rf_rd_search_begin(&s, 3, 3, 9, 4, 1, 64);
    CHECK(!rf_rd_search_next(&s, &d) && rf_rd_search_done(&s), "empty range");
    rf_rd_search_begin(&s, 7, 3, 7, 7, 1, 64);
    n = seq_all(&s, got, 64);
    CHECK(n == 1u && got[0] == 7u, "single-duty range");

    /* max_steps bounds the calls; max_steps 0: nothing */
    rf_rd_search_begin(&s, 100, 100, 1, 1000, 1, 7);
    n = seq_all(&s, got, 64);
    CHECK(n == 7u && rf_rd_search_steps(&s) == 7u && rf_rd_search_done(&s), "max_steps 7 (n %u)", n);
    rf_rd_search_begin(&s, 100, 100, 1, 1000, 1, 0);
    CHECK(!rf_rd_search_next(&s, &d), "max_steps 0");

    /* an unreported duty counts as a miss */
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    CHECK(rf_rd_search_next(&s, &d) && d == 100u, "first");
    CHECK(rf_rd_search_next(&s, &d) && d == 110u && !rf_rd_search_result(&s, NULL, NULL, NULL), "unreported = miss");
    rf_rd_search_report(&s, false);
    rf_rd_search_report(&s, true);   /* nothing outstanding: ignored */
    CHECK(!rf_rd_search_result(&s, NULL, NULL, NULL), "a report without an outstanding duty is ignored");
}

/* drive the planner against a target that answers only in [w_lo, w_hi]; returns the steps taken */
typedef struct { uint16_t lo, hi; } win_t;
static unsigned run_win(rf_rd_search_t *s, win_t w, uint16_t *centre, uint16_t *rlo, uint16_t *rhi, bool *found,
                        unsigned *first_hit)
{
    unsigned n = 0;
    uint16_t d;
    *first_hit = 0;
    while (rf_rd_search_next(s, &d)) {
        n++;
        const bool hit = d >= w.lo && d <= w.hi;
        if (hit && !*first_hit) *first_hit = n;
        rf_rd_search_report(s, hit);
        if (n > 1000u) break;
    }
    *found = rf_rd_search_result(s, centre, rlo, rhi);
    return n;
}

static void test_edges(void)
{
    rf_rd_search_t s;
    uint16_t c, lo, hi;
    bool f;
    unsigned fh;
    /* window [96, 112]: hit at 100, up 105 110 (115 miss), down 95 miss -> [100, 110], centre 105 */
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    unsigned n = run_win(&s, (win_t){ 96, 112 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && lo == 100u && hi == 110u && c == 105u && n == 5u && fh == 1u, "edges up first (n %u, %u..%u c %u)", n, lo,
          hi, c);
    /* the rounded midpoint: [100, 105] -> 103 */
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    n = run_win(&s, (win_t){ 100, 108 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && lo == 100u && hi == 105u && c == 103u, "rounded midpoint (%u..%u c %u)", lo, hi, c);
    /* a one-count window found by a 1-count scan */
    rf_rd_search_begin(&s, 63, 63, 44, 107, 1, 64);
    n = run_win(&s, (win_t){ 57, 57 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && lo == 57u && hi == 57u && c == 57u && fh == 13u && n == 15u, "one-count window (n %u fh %u)", n, fh);
    /* a window at the upper bound (the scan's clamped probe at hi hits): no edge probe above hi */
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    uint16_t d, mx = 0;
    unsigned k = 0;
    while (rf_rd_search_next(&s, &d)) {
        if (d > mx) mx = d;
        rf_rd_search_report(&s, d >= 147u);
        k++;
    }
    CHECK(rf_rd_search_result(&s, &c, &lo, &hi) && lo == 150u && hi == 150u && c == 150u && mx == 150u && k == 11u,
          "window at hi: %u..%u c %u max %u", lo, hi, c, mx);
    /* ... and at lo */
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    n = run_win(&s, (win_t){ 0, 52 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && lo == 50u && hi == 50u && c == 50u, "window at lo: %u..%u", lo, hi);
    /* RF_RD_EDGE_MAX per side: a wide window ends RF_RD_EDGE_MAX estep from the hit on each side */
    rf_rd_search_begin(&s, 100, 100, 1, 1000, 10, 64);
    n = run_win(&s, (win_t){ 1, 1000 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && n == 1u + 2u * RF_RD_EDGE_MAX && lo == 100u - 5u * RF_RD_EDGE_MAX && hi == 100u + 5u * RF_RD_EDGE_MAX &&
          c == 100u, "edge cap (n %u, %u..%u)", n, lo, hi);
    /* max_steps cuts the edges: the partial window stands */
    rf_rd_search_begin(&s, 100, 100, 1, 1000, 10, 3);
    n = run_win(&s, (win_t){ 1, 1000 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && n == 3u && lo == 100u && hi == 110u && c == 105u, "max_steps during the edges (n %u %u..%u)", n, lo, hi);
    /* the first hit on the lower side of the scan */
    rf_rd_search_begin(&s, 100, 100, 50, 150, 10, 64);
    n = run_win(&s, (win_t){ 68, 74 }, &c, &lo, &hi, &f, &fh);
    CHECK(f && fh == 7u && lo == 70u && hi == 70u && c == 70u, "lower-side window (%u..%u fh %u)", lo, hi, fh);
}

static void test_bounds(void)
{
    uint16_t lo, hi, st;
    rf_rd_search_bounds(255, 4095, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
    CHECK(lo == 179u && hi == 434u && st == 5u, "peak 255: %u..%u step %u", lo, hi, st);
    rf_rd_search_bounds(63, 4095, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
    CHECK(lo == 44u && hi == 107u && st == 1u, "peak 63: %u..%u step %u", lo, hi, st);
    rf_rd_search_bounds(656, 8191, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
    CHECK(lo == 459u && hi == 1115u && st == 13u, "peak 656: %u..%u step %u", lo, hi, st);
    rf_rd_search_bounds(4000, 4095, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
    CHECK(lo == 2800u && hi == 4095u && st == 80u, "clamped to top");
    rf_rd_search_bounds(1, 4095, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
    CHECK(lo == 1u && hi == 2u && st == 1u, "clamped to 1, step >= 1");
}

static uint16_t pct_of(uint16_t peak, uint32_t pct)
{
    return (uint16_t)(((uint32_t)peak * pct + 50u) / 100u);
}

/* settle cost of a probe sequence (the real DAC filter model, rf_thresh_settle_us) plus per-probe air time */
static uint32_t cost_us(const uint16_t *d, unsigned n, uint16_t from, uint32_t fs, uint32_t air_us, unsigned *within,
                        uint32_t budget_us)
{
    uint32_t t = 0;
    uint16_t prev = from;
    *within = 0;
    for (unsigned i = 0; i < n; i++) {
        const uint32_t step = d[i] > prev ? d[i] - prev : prev - d[i];
        t += rf_thresh_settle_us(step, fs) + air_us;
        prev = d[i];
        if (t <= budget_us) (*within)++;
    }
    return t;
}

static void test_mock_windows(void)
{
    static const uint16_t peaks[] = { 63, 127, 255, 656 };
    static const struct { uint8_t a, b; } pcts[] = { { 80, 80 }, { 87, 87 }, { 95, 95 }, { 104, 108 }, { 121, 126 },
                                                     { 140, 140 }, { 158, 158 } };
    unsigned worst_n = 0, worst_fh = 0;
    for (unsigned pi = 0; pi < sizeof peaks / sizeof peaks[0]; pi++) {
        const uint16_t peak = peaks[pi];
        const uint16_t top = peak > 500u ? 8191u : 4095u;   /* 656: the x25 scale */
        uint16_t lo, hi, st;
        rf_rd_search_bounds(peak, top, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
        for (unsigned wi = 0; wi < sizeof pcts / sizeof pcts[0]; wi++) {
            /* narrowest window the 2 % scan must catch: one step wide (6-12 counts at x10 on the bench) */
            win_t w;
            if (pcts[wi].a == pcts[wi].b) {
                const uint16_t c0 = pct_of(peak, pcts[wi].a);
                w.lo = (uint16_t)(c0 - (st - 1u) / 2u);
                w.hi = (uint16_t)(w.lo + st - 1u);
            } else {
                w.lo = pct_of(peak, pcts[wi].a);
                w.hi = pct_of(peak, pcts[wi].b);
                if ((unsigned)(w.hi - w.lo + 1u) < st) w.hi = (uint16_t)(w.lo + st - 1u);
            }
            rf_rd_search_t s;
            rf_rd_search_begin(&s, peak, peak, lo, hi, st, RF_RD_SEARCH_MAX_STEPS);
            uint16_t c, rlo, rhi;
            bool f;
            unsigned fh;
            const unsigned n = run_win(&s, w, &c, &rlo, &rhi, &f, &fh);
            CHECK(f && c >= w.lo && c <= w.hi && rlo >= w.lo && rhi <= w.hi,
                  "peak %u window %u-%u%% [%u, %u]: found %d centre %u (%u..%u) in %u steps", peak, pcts[wi].a,
                  pcts[wi].b, w.lo, w.hi, f, c, rlo, rhi, n);
            CHECK(n <= RF_RD_SEARCH_MAX_STEPS, "max_steps");
            if (n > worst_n) worst_n = n;
            if (fh > worst_fh) worst_fh = fh;
        }
    }
    printf("test_rd_search: cold windows: worst first hit at step %u, worst total %u of %u\n", worst_fh, worst_n,
           (unsigned)RF_RD_SEARCH_MAX_STEPS);

    /* the hypothetical 5 mm window (DAC 244-260 at peak 255, x10): the cold start at 100 % is inside it; the edges
     * (estep 2) bracket it to 245..259 */
    rf_rd_search_t s;
    uint16_t lo, hi, st, c, rlo, rhi;
    bool f;
    unsigned fh;
    rf_rd_search_bounds(255, 4095, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
    rf_rd_search_begin(&s, 255, 255, lo, hi, st, RF_RD_SEARCH_MAX_STEPS);
    const unsigned n = run_win(&s, (win_t){ 244, 260 }, &c, &rlo, &rhi, &f, &fh);
    CHECK(f && fh == 1u && rlo == 245u && rhi == 259u && c == 252u && n == 10u,
          "5 mm window: hit at step %u, %u..%u centre %u, %u steps", fh, rlo, rhi, c, n);

    /* informational: DAC settle cost of the cold scan to 158 % (no hit before it), x10 peak 255 and x25 peak 510 */
    for (unsigned r = 0; r < 2u; r++) {
        const uint16_t peak = r ? 510u : 255u;
        const uint32_t fs = r ? 8192u : 4096u;
        rf_rd_search_bounds(peak, (uint16_t)(fs - 1u), RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi, &st);
        rf_rd_search_begin(&s, peak, peak, lo, hi, st, RF_RD_SEARCH_MAX_STEPS);
        uint16_t seq[80];
        unsigned k = 0;
        uint16_t d;
        const uint16_t target = pct_of(peak, 158);
        while (k < 80u && rf_rd_search_next(&s, &d)) {
            seq[k++] = d;
            const bool hit = d + st / 2u >= target && d <= target + st / 2u;
            rf_rd_search_report(&s, hit);
            if (hit) break;
        }
        unsigned within;
        const uint32_t t = cost_us(seq, k, peak, fs, 1000u, &within, 250000u);
        printf("test_rd_search: x%u peak %u: 158%% reached at step %u after %lu ms of settle + air; %u steps fit 250 ms\n",
               r ? 25u : 10u, peak, k, (unsigned long)(t / 1000u), within);
        CHECK(k > 0u, "reached");
    }
}

int main(void)
{
    test_order();
    test_edges();
    test_bounds();
    test_mock_windows();
    printf("test_rd_search: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
