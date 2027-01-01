// SPDX-License-Identifier: MIT
/* Private to rf_reader.c. B6/C2/C3 use the shared reader/tag DAC.
 * The low-level probes use the same buffers and protocol bindings as
 * the host exchange path. They never go through its poll hooks. */
#ifndef RF_READER_DAC_H
#define RF_READER_DAC_H

#include "hal/rf_thresh.h"
#include "app/rf_rd_search.h"

#ifndef RF_RD_TAP_RECAL_MS
#define RF_RD_TAP_RECAL_MS 2000u   /* 14B only: a cached tap threshold older than this is recalibrated at FIELD on */
#endif

/* Per protocol (contract R3): the idle peak, the last good duty (0 = none), proven (the last discovery at the
 * applied duty answered), search_failed (the last search ended without a hit: the peak is probed again at the
 * next field on or non-deferred poll), done (as built, docs/c2-fix-contract.md §8: the steps already scanned
 * without a hit by a search that its budget or an abort cut; the next poll replays the planner past them and
 * goes on; 0 = start over). A cut search never has a hit, so peak, start duty and done are its whole state.
 */
typedef struct {
    uint16_t peak, duty;
    bool proven, search_failed;
    bool fresh;   /* the peak was measured since the last search (a field on): the poll does not probe again */
    uint16_t done;
    uint8_t phase; /* 0: normal scan; 1: FeliCa 1-count fallback (after the normal scan exhausted) */
} tap_t;
static tap_t s_tap[TAP_COUNT];
/* Type B can sit unused for more than one 32-bit microsecond timer wrap. */
static uint64_t s_b_measured_us;
static bool s_defer_probes;
static uint16_t s_override;                   /* contract R4: 0 = none */
static bool (*s_cancel)(void);                /* the dispatcher's abort of the running request (NULL: none) */
static bool s_dac_dirty;                      /* a cancelled peak probe left the DAC unsettled */
static uint16_t s_applied;                    /* the duty apply() set last */
static bool s_ov_new;                         /* the override changed and no duty was applied since */

static void tap_defer_probes(bool defer)
{
    s_defer_probes = defer;
}

static void tap_set_cancel(bool (*cancel)(void))
{
    s_cancel = cancel;
}

static void tap_set_override(uint16_t duty)
{
    if (duty == 0u) {
        if (s_override != 0u) {
            /* the DAC holds the override duty, not the taps' own: every searched tap proves itself again */
            for (unsigned i = 0; i < TAP_SEARCHED; i++) {
                s_tap[i].proven = false;
                s_tap[i].done = 0u;
                s_tap[i].phase = 0u;
            }
        }
        s_override = 0u;
    } else {
        s_override = duty > RF_DAC_TOP ? (uint16_t)RF_DAC_TOP : duty;
    }
    s_diag.override = s_override;
    /* not applied here: a tag session may own the DAC now (it does not reset s_active) */
    s_ov_new = true;
}

static uint16_t tap_override(void)
{
    return s_override;
}

static bool cancelled(void)
{
    return s_cancel != NULL && s_cancel();
}

/* apply a working duty (a full-scale settle after a cancelled peak probe: its DAC state is unknown) */
static void apply(uint16_t duty)
{
    if (s_dac_dirty) {
        rf_thresh_apply_async(duty);   /* forgets the settle reference: the apply below settles full scale */
        s_dac_dirty = false;
    }
    (void)rf_thresh_apply(duty);
    s_applied = duty;
    s_ov_new = false;
    s_diag.duty = duty;
}

/* The idle peak (rf_thresh_cal_reader_peak, ~140 ms, cancellable by the request's abort). False: cancelled
 * (the tap keeps its old peak). A probe that finds no signal leaves peak 0. */
static bool measure_peak(tap_t *t)
{
    rf_thresh_set_cancel(s_cancel);
    const uint16_t peak = rf_thresh_cal_reader_peak();
    const bool cut = s_cancel != NULL && rf_thresh_cancelled();
    rf_thresh_set_cancel(NULL);
    if (cut) {
        s_dac_dirty = true;
        return false;
    }
    t->peak = peak == RF_THRESH_NONE ? 0u : peak;
    t->search_failed = false;
    t->done = 0u;        /* a new peak starts a new search */
    t->phase = 0u;
    t->fresh = true;
    return true;
}

/* last good duty, else the peak (100 %, the cold search start), else the default */
static uint16_t work_duty(const tap_t *t)
{
    return t->duty != 0u ? t->duty : t->peak != 0u ? t->peak : (uint16_t)RF_DAC_DEFAULT;
}

static void diag_tap(rf_rd_proto_t p, const tap_t *t)
{
    s_diag.proto = (uint8_t)p;
    s_diag.peak = t->peak;
}

/* A stable, unique caller name for the s_cancel call in tools/stack_depth_app.cfg (reader_cmd.c's rule). */
#if defined(RF_FIRMWARE) && defined(__GNUC__) && !defined(__clang__)
#define RD_STACK_NAME __attribute__((noinline, noclone))
#else
#define RD_STACK_NAME
#endif

typedef enum { PROBE_MISS, PROBE_HIT, PROBE_COLL } probe_t;   /* COLL: several cards answered, not decoded */
static probe_t probe(unsigned i, bool wupa);
static void probe_a_reset(void);

/* contract R3: search the receive window of tap i before a discovery (p == s_active, A / F / V). wupa: the
 * activation's own 14A command (the probe repeats it; REQA unless the caller's activation wakes HALT cards). */
static RD_STACK_NAME void rd_tap_search(rf_rd_proto_t p, unsigned i, bool wupa)
{
    tap_t *const t = &s_tap[i];
    const uint32_t t0 = time_us_32();
    const bool deferred = s_defer_probes;
    uint8_t end = RF_RD_END_CUT;
    uint16_t steps = 0u;
    uint16_t coll = 0u;   /* the first duty where several tags answered at once */
    rf_rd_search_t srch, *const s = &srch;
    s_diag.search_n++;
    /* a field-on measurement just before counts: even a failed one gets one attempt at the fallback duty before
     * the next explicit poll probes again (as the S1 rule did) */
    const bool probe_peak = !deferred && (t->peak == 0u || t->search_failed) && !t->fresh;
    if (probe_peak && !measure_peak(t)) {
        end = RF_RD_END_ABORT;
    } else if (t->peak == 0u) {
        t->search_failed = true;   /* no peak (no carrier on the tap): probe again at the next explicit poll */
        t->phase = 0u;
        end = RF_RD_END_NO_PEAK;
    } else {
        const bool fine = rf_rd_is_felica(p) && t->phase != 0u;
        uint16_t lo, hi, step;
        rf_rd_search_bounds(t->peak, (uint16_t)RF_DAC_TOP, RF_RD_LO_PCT, RF_RD_HI_PCT, RF_RD_STEP_PERMILLE, &lo, &hi,
                            &step);
        if (fine) step = RF_RD_FELICA_FINE_STEP;
        uint32_t budget_us = RF_RD_SEARCH_MS * 1000u;
        uint16_t cap = fine ? RF_RD_FELICA_FINE_MAX_STEPS : RF_RD_SEARCH_MAX_STEPS;
        if (deferred) {
            /* a PN532 retry: no peak probe and a small slice, but the same full-range scan; an endless
             * InListPassiveTarget is one command, so its retries must cover the range, over and over */
            budget_us = RF_RD_LOCAL_MS * 1000u;
            cap = RF_RD_LOCAL_STEPS;
        }
        uint16_t d = 0u;
        rf_rd_search_begin(s, t->peak, work_duty(t), lo, hi, step,
                           fine ? (uint16_t)RF_RD_FELICA_FINE_MAX_STEPS : (uint16_t)0xFFu);
        const uint16_t resumed = t->done;
        for (unsigned k = 0; k < resumed; k++) (void)rf_rd_search_next(s, &d);   /* unreported = a miss */
        t->done = 0u;
        for (;;) {
            /* Only include a candidate in the span after it went on air. */
            rf_rd_search_span(s, &s_diag.search_min, &s_diag.search_max);
            if (cancelled()) {
                end = RF_RD_END_ABORT;
                break;
            }
            if (steps >= cap || time_us_32() - t0 >= budget_us) {
                end = RF_RD_END_CUT;
                break;
            }
            if (!rf_rd_search_next(s, &d)) {
                end = RF_RD_END_EXHAUSTED;
                break;
            }
            apply(d);
            /* A large DAC step may take over 20 ms to settle. Do not send
             * another probe for a request aborted during that wait. */
            if (cancelled()) {
                end = RF_RD_END_ABORT;
                break;
            }
            steps++;
            const probe_t r = probe(i, wupa);
            if (r == PROBE_COLL && coll == 0u) coll = d;
            rf_rd_search_report(s, r == PROBE_HIT);
        }
        uint16_t c = 0u, wlo = 0u, whi = 0u;
        if (rf_rd_search_result(s, &c, &wlo, &whi)) {
            end = RF_RD_END_HIT;
            t->duty = c;
            t->proven = true;
            t->search_failed = false;
            t->phase = 0u;
        } else if (end == RF_RD_END_EXHAUSTED) {
            if (rf_rd_is_felica(p) && t->phase == 0u && step > RF_RD_FELICA_FINE_STEP) {
                /* A weak tap can already be scanning every DAC count.
                 * Only defer re-measurement if a finer pass adds coverage. */
                t->phase = 1u;
                t->done = 0u;
                end = RF_RD_END_CUT;   /* still searching: the next poll runs the fine pass */
            } else {
                t->phase = 0u;
                t->search_failed = true;   /* contract R3: keep the last good duty, probe the peak again */
            }
        } else {
            /* An abort during the settle leaves the current duty unprobed.
             * Retry it, even though the planner already returned it. */
            t->done = (uint16_t)(resumed + steps);
        }
        s_diag.search_lo = wlo;
        s_diag.search_hi = whi;
        s_diag.search_centre = c;
    }
    /* no hit but several tags answered at one duty (V: a single slot cannot separate them): this poll's own
     * 16-slot inventory runs there; only its success makes that duty the last good one (poll_end) */
    apply(end != RF_RD_END_HIT && coll != 0u ? coll : work_duty(t));
    /* R2: a card that answered a probe unheard (or heard) may be READY; a READY card resets to IDLE on a
     * transmission error and an IDLE one ignores it, so the activation that follows starts from IDLE */
    if (i == TAP_A && steps != 0u) probe_a_reset();
    if (end == RF_RD_END_NO_PEAK || (end == RF_RD_END_ABORT && steps == 0u)) {
        s_diag.search_lo = s_diag.search_hi = s_diag.search_centre = 0u;
        s_diag.search_min = s_diag.search_max = 0u;
    }
    s_diag.search_steps = steps;
    const uint32_t ms = (time_us_32() - t0 + 500u) / 1000u;
    s_diag.search_ms = (uint16_t)(ms > 0xFFFFu ? 0xFFFFu : ms);
    s_diag.search_end = end;
    t->fresh = false;
    diag_tap(p, t);
}

/* FIELD must always restore the DAC (tag mode shares it). A / F / V: the override, else the last good duty (or
 * the peak, measured once when there is none or after a failed search; never while probes are deferred). B: the
 * original below-peak setting, recalibrated at FIELD on when older than RF_RD_TAP_RECAL_MS. */
static void tap_prepare(rf_rd_proto_t p)
{
    const unsigned i = tap_idx(p);
    tap_t *const t = &s_tap[i];
    if (i == TAP_B) {
        if (!s_defer_probes && (!t->peak || time_us_64() - s_b_measured_us >= RF_RD_TAP_RECAL_MS * 1000u)) {
            /* A cancelled measurement keeps both the previous peak and
             * its age. The next field-on will retry the calibration. */
            if (measure_peak(t)) s_b_measured_us = time_us_64();
        }
        if (t->peak != 0u) {
            t->duty = rf_thresh_below(t->peak, FELICA_RD_TH_PCT, 1u);
        } else if (t->duty == 0u) {
            t->duty = RF_DAC_DEFAULT;
        }
        apply(t->duty);
    } else if (s_override != 0u) {
        apply(s_override);
    } else {
        if ((t->peak == 0u || t->search_failed) && !s_defer_probes) (void)measure_peak(t);
        apply(work_duty(t));
    }
    diag_tap(p, t);
}

static void tap_begin(rf_rd_proto_t p, bool wupa)
{
    const unsigned i = tap_idx(p);
    if (s_override != 0u) {
        apply(s_override);   /* R4: every poll applies the override; no search, no peak probe */
        diag_tap(p, &s_tap[i]);
        return;
    }
    if (!s_tap[i].proven) rd_tap_search(p, i, wupa);
}

static void tap_result(rf_rd_proto_t p, bool hit)
{
    tap_t *const t = &s_tap[tap_idx(p)];
    if (hit) {
        if (s_override == 0u) {
            t->duty = s_applied;   /* remember the duty that actually answered */
            t->proven = true;
            t->search_failed = false;
            t->done = 0u;
            t->phase = 0u;
        }
    } else {
        t->proven = false;   /* the next poll searches from the last good duty */
    }
}

static void tap_exchange(rf_rd_proto_t p)
{
    /* `reader dac` during a field applies to other exchanges too (R4). */
    if (s_ov_new) apply(s_override != 0u ? s_override : work_duty(&s_tap[tap_idx(p)]));
}

static bool tap_hold(void) { return true; }
static bool tap_ready(rf_rd_proto_t p) { (void)p; return true; }

#endif /* RF_READER_DAC_H */
