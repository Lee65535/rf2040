// SPDX-License-Identifier: MIT
/* Threshold calibration probes (docs/m2c-felica-design.md §8; rf_thresh.h).
 * Written fresh for rf2040. Flash (not time-critical); pins from rf_board. */
#include "pico/stdlib.h"
#include "hardware/structs/sio.h"
#include "hardware/timer.h"

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_dac.h"
#include "rf_thresh.h"

typedef struct {
    uint32_t mask;   /* SIO GPIO_IN bit of the sampled pin */
    uint32_t last;   /* duty last set by this calibration; UINT32_MAX = unknown */
    uint32_t rng;    /* probe_edges' phase dither (xorshift32) */
} probe_ctx_t;

/* Last settled duty (UINT32_MAX = unknown): rf_thresh_apply's settle reference. */
static uint32_t s_applied = UINT32_MAX;

/* M3-S1 review fix (rf_thresh.h rf_thresh_set_cancel): optional cancel predicate, polled while a
 * calibration settles; NULL (the demos) keeps the plain busy waits. */
static bool (*s_cancel)(void);
static bool s_cancelled;

static void settle_wait(uint32_t us)
{
    if (s_cancel == 0) {
        busy_wait_us_32(us);
        return;
    }
    const uint32_t t0 = time_us_32();
    while (time_us_32() - t0 < us) {
        if (s_cancel()) {
            s_cancelled = true;
            return;
        }
    }
}

/* Set the threshold and wait until the DAC filter has followed it (rf_thresh_settle_us: scaled with
 * the step, worst-case loaded 2-pole filter; review fix §15.5). */
static void set_and_settle(probe_ctx_t *c, uint16_t duty)
{
    const uint32_t fs = RF_DAC_TOP + 1u;
    const uint32_t step = c->last == UINT32_MAX ? fs : (duty > c->last ? duty - c->last : c->last - duty);
    if (s_cancelled) {
        return;   /* cancelled: the remaining probes return at once */
    }
    rf_threshold_set(duty);
    c->last = duty;
    s_applied = duty;
    settle_wait(rf_thresh_settle_us(step, fs));
}

/* 3 * n + 2 clk_sys (subs 1 + taken bcs 2 per pass, the last bcs not taken): a step of 3 clk is
 * coprime to RF_SYS_PER_FC (25 | 10), so random n spread the SIO samples over every carrier phase. */
static inline void delay_3n(uint32_t n)
{
#if defined(__arm__)
    __asm__ volatile(".syntax unified\n"
                     "1: subs %0, #1\n"
                     "   bcs 1b\n"
                     : "+l"(n)
                     :
                     : "cc");
#else
    (void)n;   /* host fwtest (fwtest_thresh_cancel): no clk_sys to dither against */
#endif
}
_Static_assert(RF_SYS_PER_FC % 3u != 0u, "a 3-clk dither step reaches every carrier phase");

/* Tag ENV comparator: high in >= 50 % of the samples. */
static bool probe_level(void *ctx, uint16_t duty)
{
    probe_ctx_t *c = (probe_ctx_t *)ctx;
    set_and_settle(c, duty);
    if (s_cancelled) {
        return false;
    }
    uint32_t hi = 0, n = 0;
    const uint32_t t0 = time_us_32();
    while (time_us_32() - t0 < RF_THRESH_SAMPLE_US) {
        hi += (sio_hw->gpio_in & c->mask) ? 1u : 0u;
        n++;
    }
    return n != 0u && 2u * hi >= n;
}

/* 14B tag ENV comparator: high in >= 1/RF_THRESH_14B_MIN_HIGH_DIV (1/32) of the samples
 * (docs/m2c-iso14b-design.md §8). */
static bool probe_level_14b(void *ctx, uint16_t duty)
{
    probe_ctx_t *c = (probe_ctx_t *)ctx;
    set_and_settle(c, duty);
    if (s_cancelled) {
        return false;
    }
    uint32_t hi = 0, n = 0;
    const uint32_t t0 = time_us_32();
    while (time_us_32() - t0 < RF_THRESH_SAMPLE_US) {
        hi += (sio_hw->gpio_in & c->mask) ? 1u : 0u;
        n++;
    }
    return n != 0u && RF_THRESH_14B_MIN_HIGH_DIV * hi >= n;
}
_Static_assert(RF_THRESH_14B_MIN_HIGH_DIV >= 2u && RF_THRESH_14B_MIN_HIGH_DIV <= 1024u,
               "14B probe: a fraction of the samples, no overflow");

/* Reader tap comparator: >= RF_THRESH_TAP_MIN_EDGES rising edges. The carrier and this loop both
 * run from clk_sys, so a fixed loop period P would sample only the carrier phases that are multiples
 * of gcd(P, RF_SYS_PER_FC) (none of a narrow near-peak pulse, or one constant level when P is a
 * multiple of it). A pseudo-random 3n-clk delay per sample (n = 0..31) makes the sampled phase
 * uniform over the carrier period, whatever P the compiler produced (review fix §15.5). */
static bool probe_edges(void *ctx, uint16_t duty)
{
    probe_ctx_t *c = (probe_ctx_t *)ctx;
    set_and_settle(c, duty);
    if (s_cancelled) {
        return false;
    }
    uint32_t edges = 0;
    uint32_t x = c->rng;
    bool prev = (sio_hw->gpio_in & c->mask) != 0u;
    const uint32_t t0 = time_us_32();
    while (time_us_32() - t0 < RF_THRESH_SAMPLE_US && edges < RF_THRESH_TAP_MIN_EDGES) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        delay_3n(x & 31u);
        const bool now = (sio_hw->gpio_in & c->mask) != 0u;
        edges += (now && !prev) ? 1u : 0u;
        prev = now;
    }
    c->rng = x;
    return edges >= RF_THRESH_TAP_MIN_EDGES;
}

static uint16_t calibrate(bool (*probe)(void *, uint16_t), uint32_t pin, uint32_t pct)
{
    if (pin >= 30u) {
        return RF_THRESH_NONE;   /* rf_board_init() first */
    }
    probe_ctx_t c = { .mask = 1u << pin, .last = UINT32_MAX, .rng = 0x2545F491u };
    s_cancelled = false;
    const uint16_t peak = rf_thresh_search(probe, &c, 1u, (uint16_t)RF_DAC_TOP);
    if (s_cancelled) {
        s_applied = UINT32_MAX;   /* a settle was cut short: the next apply settles full scale */
        return RF_THRESH_NONE;    /* DAC left at a probe duty: the caller re-applies (rf_thresh.h) */
    }
    if (peak == 0u || peak == RF_THRESH_NONE) {   /* lo - 1 = 0: no duty showed a signal */
        set_and_settle(&c, (uint16_t)RF_DAC_DEFAULT);
        return RF_THRESH_NONE;
    }
    const uint16_t th = rf_thresh_below(peak, pct, 1u);
    /* settled before returning: the caller starts RF work at once (review fix §15.5) */
    set_and_settle(&c, th);
    return th;
}

uint16_t rf_thresh_cal_tag_env(void)
{
    return calibrate(probe_level, rf_board.tag_rx, FELICA_TAG_TH_PCT);
}

uint16_t rf_thresh_cal_tag_env_14b(void)
{
    return calibrate(probe_level_14b, rf_board.tag_rx, ISO14B_TAG_TH_PCT);
}

uint16_t rf_thresh_cal_reader_tap(void)
{
    return calibrate(probe_edges, rf_board.reader_rx, FELICA_RD_TH_PCT);
}

uint16_t rf_thresh_cal_reader_peak(void)
{
    return calibrate(probe_edges, rf_board.reader_rx, 0u);
}

void rf_thresh_apply_async(uint16_t duty)
{
    /* A mode switch can follow immediately, before the filter has moved. */
    s_applied = UINT32_MAX;
    rf_threshold_set(duty);
}

uint32_t rf_thresh_apply(uint16_t duty)
{
    const uint32_t fs = RF_DAC_TOP + 1u;
    const uint32_t step = s_applied == UINT32_MAX ? fs : (duty > s_applied ? duty - s_applied : s_applied - duty);
    const uint32_t us = rf_thresh_settle_us(step, fs);
    rf_threshold_set(duty);
    s_applied = duty;
    busy_wait_us_32(us);
    return us;
}

void rf_thresh_default(void)
{
    probe_ctx_t c = { .mask = 0u, .last = UINT32_MAX, .rng = 0u };
    set_and_settle(&c, (uint16_t)RF_DAC_DEFAULT);
}

void rf_thresh_set_cancel(bool (*cancel)(void))
{
    s_cancel = cancel;
}

bool rf_thresh_cancelled(void)
{
    return s_cancelled;
}
