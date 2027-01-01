// SPDX-License-Identifier: MIT
/* fwtest_thresh_cancel (docs/m3-design.md §15.7 S1 review fixes): the REAL src/hal/rf_thresh.c against a
 * model of the tag ENV comparator (pin high while the settled DAC threshold is below the field level) and
 * the us timer. Proves:
 *   1. no cancel predicate (every demo): the calibration runs to its end, finds the field's threshold,
 *      rf_thresh_cancelled() false; no field: RF_THRESH_NONE, RF_DAC_DEFAULT applied;
 *   2. a cancel predicate that turns true during the search: the call returns RF_THRESH_NONE within one
 *      sample window (RF_THRESH_SAMPLE_US) of the predicate turning true, rf_thresh_cancelled() true;
 *      the next rf_thresh_apply settles full scale (the cut-short settle is not trusted);
 *   3. a predicate that never fires changes nothing (same result as 1), and NULL restores the plain path. */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "pico/stdlib.h"
#include "hardware/structs/sio.h"
#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_dac.h"
#include "hal/rf_thresh.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t g_now = 1000u;
static uint32_t g_level = 3000u;     /* field level in DAC duty units (0: no field) */
static uint16_t g_duty;              /* the DAC duty last set */
static unsigned g_sets;
static uint32_t g_cancel_at;         /* the predicate turns true at this time (0: never) */
static uint32_t g_cancel_seen;       /* time it first returned true */

uint32_t time_us_32(void) { return g_now++; }          /* every read advances 1 us: loops terminate */
void busy_wait_us_32(uint32_t us) { g_now += us; }
void rf_threshold_set(uint16_t duty) { g_duty = duty; g_sets++; }
void rf_threshold_set_mv(uint16_t mv) { (void)mv; }
static sim_sio_t g_sio;
sim_sio_t *sim_sio(void)
{
    g_sio.gpio_in = (g_level > g_duty) ? (1u << rf_board.tag_rx) : 0u;
    return &g_sio;
}
static bool pred(void)
{
    if (g_cancel_at != 0u && (int32_t)(g_now - g_cancel_at) >= 0) {
        if (g_cancel_seen == 0u) g_cancel_seen = g_now;
        return true;
    }
    return false;
}

int main(void)
{
    /* 1. plain */
    rf_thresh_set_cancel(NULL);
    uint32_t t0 = g_now;
    const uint16_t d1 = rf_thresh_cal_tag_env();
    const uint32_t full_us = g_now - t0;
    CHECK(d1 != RF_THRESH_NONE && !rf_thresh_cancelled() && g_duty == d1, "plain calibration (%u)", d1);
    CHECK(d1 == rf_thresh_below((uint16_t)(g_level - 1u), FELICA_TAG_TH_PCT, 1u), "threshold below the peak (%u)", d1);
    g_level = 0u;
    CHECK(rf_thresh_cal_tag_env() == RF_THRESH_NONE && !rf_thresh_cancelled() && g_duty == RF_DAC_DEFAULT,
          "no field: NONE, the default applied");
    g_level = 3000u;

    /* 2. cancelled mid-search, at several points */
    for (uint32_t frac = 1u; frac < 8u; frac++) {
        rf_thresh_set_cancel(pred);
        g_cancel_seen = 0u;
        t0 = g_now;
        g_cancel_at = t0 + full_us * frac / 8u;
        const uint16_t d = rf_thresh_cal_tag_env();
        const uint32_t end = g_now;
        rf_thresh_set_cancel(NULL);
        CHECK(d == RF_THRESH_NONE && rf_thresh_cancelled(), "cancel at %u/8: NONE, cancelled", frac);
        CHECK(g_cancel_seen != 0u && end - g_cancel_seen <= RF_THRESH_SAMPLE_US + 50u,
              "cancel at %u/8: returned %u us after the predicate fired (want <= %u)", frac,
              (unsigned)(end - g_cancel_seen), RF_THRESH_SAMPLE_US + 50u);
        const uint32_t a = rf_thresh_apply(700u);
        CHECK(a == rf_thresh_settle_us(RF_DAC_TOP + 1u, RF_DAC_TOP + 1u), "after a cancel: full-scale settle (%u us)", a);
    }
    /* 2b. the 14B and reader-tap variants honour it too */
    rf_thresh_set_cancel(pred);
    g_cancel_at = g_now + 5000u;
    CHECK(rf_thresh_cal_tag_env_14b() == RF_THRESH_NONE && rf_thresh_cancelled(), "14B variant cancelled");
    g_cancel_at = g_now + 5000u;
    CHECK(rf_thresh_cal_reader_tap() == RF_THRESH_NONE && rf_thresh_cancelled(), "reader-tap variant cancelled");

    /* 3. a predicate that never fires; then NULL again */
    g_cancel_at = 0u;
    CHECK(rf_thresh_cal_tag_env() == d1 && !rf_thresh_cancelled(), "a silent predicate changes nothing");
    rf_thresh_set_cancel(NULL);
    CHECK(rf_thresh_cal_tag_env() == d1 && !rf_thresh_cancelled(), "NULL: the plain path");

    /* A/V step while listening. A following mode switch cannot assume that
     * either the old duty or the PWM target represents the analogue voltage. */
    t0 = g_now;
    const unsigned before = g_sets;
    rf_thresh_apply_async(RF_DAC_DEFAULT);
    CHECK(g_now == t0 && g_sets == before + 1 && g_duty == RF_DAC_DEFAULT,
          "idle step writes the DAC once without waiting");
    const uint32_t full = rf_thresh_settle_us(RF_DAC_TOP + 1u, RF_DAC_TOP + 1u);
    CHECK(rf_thresh_apply(RF_DAC_DEFAULT) == full && g_now - t0 == full,
          "even the same target needs a full settle after an async step");
    CHECK(rf_thresh_apply(RF_DAC_DEFAULT) == rf_thresh_settle_us(0u, RF_DAC_TOP + 1u),
          "blocking apply restores the settle reference");
    rf_thresh_apply_async(950u);
    CHECK(rf_thresh_apply(RF_DAC_DEFAULT) == full, "returning to the previous duty also settles full scale");

    printf("fwtest_thresh_cancel: full calibration %u us; %d checks, %d failures\n", (unsigned)full_us, g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
