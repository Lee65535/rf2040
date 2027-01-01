// SPDX-License-Identifier: MIT
/* Host test of the FeliCa threshold search (docs/m2c-felica-design.md §8)
 * against src/engine/rf_thresh_search.h:
 *
 *  - rf_thresh_search on a monotone probe (true below a boundary b): returns
 *    b - 1 for every b in [lo, hi + 1] over small ranges exhaustively and
 *    over the full DAC range (1..RF_DAC_TOP) at sampled boundaries;
 *    floor..ceil(log2(hi - lo + 2)) probes (<= 14 on 1..8192), each in [lo, hi],
 *    each duty at most once; no signal -> lo - 1 (RF_THRESH_NONE for lo 0);
 *    hi < lo -> no probe; NULL probe -> lo - 1, no call; lo/hi at the
 *    uint16 ends; a non-monotone probe returns a duty d with probe(d) true
 *    and probe(d + 1) false (or a range end);
 *  - rf_thresh_below: floor(peak * (100 - pct) / 100), at least floor;
 *    pct > 100 -> 100; peak NONE -> floor; the FeliCa defaults 6 % / 3 %.
 *
 *  - rf_thresh_settle_us (review fix, §15.5) against a model of the DAC
 *    filter (two passive 10k/100n sections in cascade, the second loading
 *    the first; RC4 integration): the whole calibration as rf_thresh.c runs
 *    it (search from RF_DAC_DEFAULT with the step-scaled settle before each
 *    probe, sample in the middle of RF_THRESH_SAMPLE_US, then the working
 *    threshold and its settle) finds the peak within 2 e counts of the true
 *    boundary (e = full scale / 2048) and leaves the filter within 2 e of the
 *    working threshold; a fixed 5 ms settle (the old RF_THRESH_SETTLE_US)
 *    misses by hundreds of counts in the same model.
 *
 * Pure: links src/engine/rf_thresh_search.c (run.sh PURE). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf2040_pins.h"
#include "rf_thresh_search.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

typedef struct {
    uint32_t b;            /* probe(d) true iff d < b */
    uint32_t lo, hi;
    unsigned calls;
    int out_of_range, repeated;
    uint8_t seen[65536];
    const uint8_t *table;  /* non-monotone: probe(d) = table[d] */
} probe_ctx_t;

static bool probe_fn(void *vctx, uint16_t duty)
{
    probe_ctx_t *c = vctx;
    c->calls++;
    if (duty < c->lo || duty > c->hi) {
        c->out_of_range = 1;
    }
    if (c->seen[duty]) {
        c->repeated = 1;
    }
    c->seen[duty] = 1;
    return c->table ? c->table[duty] != 0 : duty < c->b;
}

static unsigned ceil_log2(uint32_t n)   /* n >= 1 */
{
    unsigned k = 0;
    while ((1u << k) < n) {
        k++;
    }
    return k;
}

static unsigned floor_log2(uint32_t n)   /* n >= 1 */
{
    unsigned k = 0;
    while ((2u << k) <= n) {
        k++;
    }
    return k;
}

static int calls_ok(unsigned calls, uint32_t lo, uint32_t hi)
{
    return calls >= floor_log2(hi - lo + 2u) && calls <= ceil_log2(hi - lo + 2u);
}

static probe_ctx_t g_ctx;

static void run_one(uint32_t lo, uint32_t hi, uint32_t b)
{
    memset(&g_ctx, 0, sizeof g_ctx);
    g_ctx.b = b;
    g_ctx.lo = lo;
    g_ctx.hi = hi;
    const uint16_t r = rf_thresh_search(probe_fn, &g_ctx, (uint16_t)lo, (uint16_t)hi);
    const uint16_t want = (uint16_t)(b - 1u);
    CHECK(r == want, "lo %u hi %u b %u: got %u want %u", lo, hi, b, r, want);
    CHECK(calls_ok(g_ctx.calls, lo, hi), "lo %u hi %u b %u: %u probes, want %u..%u", lo, hi, b,
          g_ctx.calls, floor_log2(hi - lo + 2u), ceil_log2(hi - lo + 2u));
    CHECK(!g_ctx.out_of_range, "lo %u hi %u b %u: probe outside [lo, hi]", lo, hi, b);
    CHECK(!g_ctx.repeated, "lo %u hi %u b %u: a duty probed twice", lo, hi, b);
}

static void test_search_monotone(void)
{
    /* exhaustive over small ranges */
    for (uint32_t lo = 0; lo <= 6; lo++) {
        for (uint32_t hi = lo; hi <= lo + 40; hi++) {
            for (uint32_t b = lo; b <= hi + 1; b++) {
                run_one(lo, hi, b);
            }
        }
    }
    /* the DAC range the HAL searches (src/hal/rf_thresh.c: 1..RF_DAC_TOP) */
    const uint32_t top = RF_DAC_TOP;
    unsigned max_calls = 0;
    for (uint32_t b = 1; b <= top + 1; b += (b < 64 || b > top - 64) ? 1u : 37u) {
        run_one(1, top, b);
        if (g_ctx.calls > max_calls) {
            max_calls = g_ctx.calls;
        }
    }
    CHECK(max_calls <= 14, "DAC range 1..%u: %u probes (> 14)", top, max_calls);
    /* the 8192 and 4096 step DACs both fit the documented <= 14 */
    run_one(1, 8192, 4000);
    CHECK(g_ctx.calls <= 14, "1..8192: %u probes", g_ctx.calls);
    run_one(1, 4096, 4097);
    CHECK(g_ctx.calls <= 13, "1..4096: %u probes", g_ctx.calls);
    /* uint16 ends */
    run_one(65000, 65535, 65200);
    run_one(65000, 65535, 65536);   /* all true -> 65535 */
    run_one(0, 65535, 0);           /* none -> RF_THRESH_NONE */
    CHECK((uint16_t)(0u - 1u) == RF_THRESH_NONE, "NONE is lo - 1 for lo 0");
    run_one(0, 0, 0);
    run_one(0, 0, 1);
    run_one(65535, 65535, 65535);
    run_one(65535, 65535, 65536);
}

static void test_search_edges(void)
{
    /* no signal at all, lo 1 -> 0 (= lo - 1, the HAL maps it to "none") */
    run_one(1, 1000, 1);
    CHECK(calls_ok(g_ctx.calls, 1, 1000), "no-signal probe count");
    /* hi < lo -> no probe, lo - 1 */
    memset(&g_ctx, 0, sizeof g_ctx);
    g_ctx.b = 100000;
    uint16_t r = rf_thresh_search(probe_fn, &g_ctx, 10, 9);
    CHECK(r == 9 && g_ctx.calls == 0, "hi < lo: got %u, %u calls", r, g_ctx.calls);
    r = rf_thresh_search(probe_fn, &g_ctx, 0, 0);   /* b huge: 0 true */
    CHECK(r == 0 && g_ctx.calls == 1, "single duty true: got %u, %u calls", r, g_ctx.calls);
    /* NULL probe -> lo - 1, nothing called */
    r = rf_thresh_search(NULL, NULL, 5, 100);
    CHECK(r == 4, "NULL probe: got %u", r);
    r = rf_thresh_search(NULL, NULL, 0, 100);
    CHECK(r == RF_THRESH_NONE, "NULL probe lo 0: got %u", r);
}

static void test_search_nonmonotone(void)
{
    static uint8_t table[65536];
    uint32_t rng = 0x5eedu;
    for (int trial = 0; trial < 400; trial++) {
        const uint32_t lo = trial % 7, hi = lo + 1 + (trial * 13) % 200;
        for (uint32_t d = lo; d <= hi; d++) {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            table[d] = (uint8_t)(rng & 1u);
        }
        memset(&g_ctx, 0, sizeof g_ctx);
        g_ctx.lo = lo;
        g_ctx.hi = hi;
        g_ctx.table = table;
        const uint16_t r = rf_thresh_search(probe_fn, &g_ctx, (uint16_t)lo, (uint16_t)hi);
        const uint32_t d = (uint16_t)(r + 1u) == lo ? lo - 1u : r;   /* r = lo - 1: "none" */
        const int left_ok = (r == (uint16_t)(lo - 1u)) || (r >= lo && r <= hi && table[r]);
        const int right_ok = (d == hi) || (d + 1 <= hi && !table[d + 1]) ||
                             (r == (uint16_t)(lo - 1u) && !table[lo]);
        CHECK(left_ok && right_ok, "non-monotone trial %d lo %u hi %u: r %u", trial, lo, hi, r);
        CHECK(!g_ctx.out_of_range && !g_ctx.repeated, "non-monotone trial %d: probe range", trial);
        CHECK(calls_ok(g_ctx.calls, lo, hi), "non-monotone trial %d: %u probes", trial,
              g_ctx.calls);
    }
}

static void test_below(void)
{
    CHECK(rf_thresh_below(RF_THRESH_NONE, 6, 1) == 1, "NONE -> floor");
    CHECK(rf_thresh_below(RF_THRESH_NONE, 0, 77) == 77, "NONE -> floor 77");
    CHECK(rf_thresh_below(1000, 6, 1) == 940, "1000 - 6 %%");
    CHECK(rf_thresh_below(1000, 3, 1) == 970, "1000 - 3 %%");
    CHECK(rf_thresh_below(1000, 0, 1) == 1000, "0 %%");
    CHECK(rf_thresh_below(1000, 100, 1) == 1, "100 %% -> floor");
    CHECK(rf_thresh_below(1000, 250, 5) == 5, "pct > 100 counts as 100");
    CHECK(rf_thresh_below(1000, 0xFFFFFFFFu, 0) == 0, "pct huge, floor 0");
    CHECK(rf_thresh_below(10, 6, 1) == 9, "floor(10 * 94 / 100) = 9");
    CHECK(rf_thresh_below(1, 6, 1) == 1, "0 -> floor 1");
    CHECK(rf_thresh_below(0, 6, 0) == 0, "peak 0 floor 0");
    CHECK(rf_thresh_below(65534, 6, 1) == (uint16_t)((65534u * 94u) / 100u), "large peak");
    for (uint32_t peak = 0; peak < 70000; peak += 7) {
        if (peak == RF_THRESH_NONE) {
            continue;
        }
        for (uint32_t pct = 0; pct <= 101; pct += 3) {
            const uint32_t p = pct > 100 ? 100 : pct;
            uint32_t w = (uint32_t)(uint16_t)peak * (100u - p) / 100u;
            if (w < 2) {
                w = 2;
            }
            const uint16_t got = rf_thresh_below((uint16_t)peak, pct, 2);
            CHECK(got == w, "peak %u pct %u: got %u want %u", peak, pct, got, w);
            CHECK(got <= (uint16_t)peak || got == 2, "never above the peak");
        }
    }
}


/* ---- DAC filter model (review fix, §15.5) ---- */
typedef struct {
    double v1, v2;     /* the two capacitor voltages, in duty counts */
    double u;          /* PWM average (the duty last set) */
} filt_t;

static void filt_deriv(const filt_t *f, double v1, double v2, double *d1, double *d2)
{
    const double rc = 1000.0;   /* us: 10k * 100n */
    *d1 = ((f->u - v1) - (v1 - v2)) / rc;
    *d2 = (v1 - v2) / rc;
}

static void filt_run(filt_t *f, double us)
{
    const double h = 2.0;
    for (double t = 0; t < us; t += h) {
        const double dt = (us - t) < h ? (us - t) : h;
        double a1, a2, b1, b2, c1, c2, d1, d2;
        filt_deriv(f, f->v1, f->v2, &a1, &a2);
        filt_deriv(f, f->v1 + dt / 2 * a1, f->v2 + dt / 2 * a2, &b1, &b2);
        filt_deriv(f, f->v1 + dt / 2 * b1, f->v2 + dt / 2 * b2, &c1, &c2);
        filt_deriv(f, f->v1 + dt * c1, f->v2 + dt * c2, &d1, &d2);
        f->v1 += dt / 6 * (a1 + 2 * b1 + 2 * c1 + d1);
        f->v2 += dt / 6 * (a2 + 2 * b2 + 2 * c2 + d2);
    }
}

typedef struct {
    filt_t f;
    uint32_t b;            /* the comparator reports "signal" while the filtered threshold < b */
    uint32_t last;         /* duty last set; UINT32_MAX = unknown */
    uint32_t fixed_us;     /* != 0: a fixed settle (the old behaviour) */
    double total_us;
} cal_ctx_t;

static uint32_t settle_for(cal_ctx_t *c, uint32_t duty)
{
    if (c->fixed_us)
        return c->fixed_us;
    const uint32_t fs = RF_DAC_TOP + 1u;
    const uint32_t step = c->last == UINT32_MAX ? fs : (duty > c->last ? duty - c->last : c->last - duty);
    return rf_thresh_settle_us(step, fs);
}

static bool cal_probe(void *vctx, uint16_t duty)
{
    cal_ctx_t *c = vctx;
    const uint32_t w = settle_for(c, duty);
    c->f.u = duty;
    c->last = duty;
    filt_run(&c->f, w);
    filt_run(&c->f, 150.0);               /* the middle of the 300 us sample window */
    const bool sig = c->f.v2 < (double)c->b;
    filt_run(&c->f, 150.0);
    c->total_us += w + 300.0;
    return sig;
}

/* one calibration as rf_thresh.c calibrate() runs it; returns the peak, *th_err = |filter - th| after the
 * final settle */
static uint32_t cal_run(uint32_t b, uint32_t fixed_us, double *th_err, double *total_us)
{
    cal_ctx_t c;
    memset(&c, 0, sizeof c);
    c.f.v1 = c.f.v2 = c.f.u = RF_DAC_DEFAULT;
    c.b = b;
    c.last = UINT32_MAX;     /* rf_thresh.c does not know the level before the first probe */
    c.fixed_us = fixed_us;
    const uint16_t peak = rf_thresh_search(cal_probe, &c, 1u, (uint16_t)RF_DAC_TOP);
    const uint16_t th = rf_thresh_below(peak, 3u, 1u);
    const uint32_t w = settle_for(&c, th);
    c.f.u = th;
    c.last = th;
    filt_run(&c.f, w);
    c.total_us += w;
    *th_err = fabs(c.f.v2 - (double)th);
    *total_us = c.total_us;
    return peak;
}

static void test_settle(void)
{
    const uint32_t fs = RF_DAC_TOP + 1u, e = fs >> 11;
    /* the helper itself: monotone in the step, the full step ~21.8 ms, small steps the minimum */
    uint32_t prev = 0;
    for (uint32_t st = 0; st <= fs; st += 7u) {
        const uint32_t t = rf_thresh_settle_us(st, fs);
        CHECK(t >= prev && t >= RF_THRESH_SETTLE_MIN_US, "settle monotone at step %u", (unsigned)st);
        /* the residual bound it promises: 1.171 * step * exp(-t / tau) <= e */
        CHECK(1.171 * st * exp(-(double)t / RF_THRESH_TAU_US) <= (double)e + 1e-9 || t == RF_THRESH_SETTLE_MIN_US,
              "settle bound at step %u: %u us", (unsigned)st, (unsigned)t);
        prev = t;
    }
    CHECK(rf_thresh_settle_us(fs, fs) == rf_thresh_settle_us(10u * fs, fs) && rf_thresh_settle_us(fs, fs) <= 22000u,
          "full step capped: %u us", (unsigned)rf_thresh_settle_us(fs, fs));
    CHECK(rf_thresh_settle_us(1u, fs) == RF_THRESH_SETTLE_MIN_US, "one count: the minimum");

    /* the calibration in the filter model */
    uint32_t worst = 0, worst_fixed = 0;
    double worst_th = 0, worst_total = 0;
    srand(4242);
    for (int i = 0; i < 120; i++) {
        const uint32_t b = (uint32_t)(fs * 0.1) + (uint32_t)rand() % (uint32_t)(fs * 0.8);
        double th_err, total;
        const uint32_t peak = cal_run(b, 0, &th_err, &total);
        const uint32_t err = peak + 1u > b ? peak + 1u - b : b - peak - 1u;
        worst = err > worst ? err : worst;
        worst_th = th_err > worst_th ? th_err : worst_th;
        worst_total = total > worst_total ? total : worst_total;
        CHECK(err <= 2u * e, "b %u: peak %u (err %u > 2e = %u)", (unsigned)b, (unsigned)peak, (unsigned)err,
              (unsigned)(2u * e));
        CHECK(th_err <= 2.0 * e, "b %u: filter %.1f counts off the working threshold", (unsigned)b, th_err);
        double t2, tt2;
        const uint32_t p2 = cal_run(b, 5000u, &t2, &tt2);
        const uint32_t e2 = p2 + 1u > b ? p2 + 1u - b : b - p2 - 1u;
        worst_fixed = e2 > worst_fixed ? e2 : worst_fixed;
    }
    CHECK(worst_total <= 200000.0, "calibration time %.1f ms", worst_total / 1000.0);
    CHECK(worst_fixed > 8u * e, "the model is sensitive: a fixed 5 ms settle misses by %u counts", (unsigned)worst_fixed);
    printf("  settle model: peak error <= %u counts (e %u), working threshold within %.2f counts, "
           "calibration <= %.1f ms; fixed 5 ms: %u counts\n",
           (unsigned)worst, (unsigned)e, worst_th, worst_total / 1000.0, (unsigned)worst_fixed);
}

int main(void)
{
    test_search_monotone();
    test_search_edges();
    test_search_nonmonotone();
    test_below();
    test_settle();
    printf("test_rf_thresh_search: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
