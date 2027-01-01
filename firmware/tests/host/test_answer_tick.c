// SPDX-License-Identifier: MIT
/* Host test: rf_tag14a_answer_tick() (src/engine/rf_tag_engine.h,
 * docs/m2a-design.md §2.2, §9) against an int64 reference, exhaustive over
 * "now" offsets for several fdt_n / last bit / fixed_n / lead / pause-width
 * values and 2^32 wrap positions of the tag time base; plus the pause-width
 * tracker rf_tag_pw_* (merge rule, plausibility window, a re-report voids
 * every end at or before it, borrowed / flagged / nominal fallbacks, wrap). Pure:
 * generic run.sh loop. */
#include <stdio.h>
#include <stdint.h>
#include "rf_tag_engine.h"
static int fails; static long checks;
#define CHK(c) do { checks++; if (!(c)) { if (fails++ < 20) printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

/* ISO/IEC 14443-3 written out: answer = last pause END + n*128 + (84 | 20) /fc */
static int64_t base(int64_t lp, int64_t w, uint32_t n, bool lb)
{
    return lp + w + (int64_t)(n * 128u + (lb ? 84u : 20u)) * 5;
}

static void test_answer_tick(void)
{
    const uint32_t lps[] = { 0u, 1000u, 0x7FFFFF00u, 0xFFFFF000u, 0xFFFFFFFFu, 123456789u };
    const uint32_t ns[] = { 9u, 10u, 17u };
    const uint32_t leads[] = { 15u, 0u };
    /* widths, ticks: nominal 32/fc, ISO 28 and 40.5/fc, window ends, 0,
     * a borrowed width with margin, and one that crosses 2^32 with lp */
    const uint32_t ws[] = { 160u, 140u, 203u, RF_TAG_PAUSE_W_MIN_TICKS, RF_TAG_PAUSE_W_MAX_TICKS,
                            0u, 175u + RF_TAG_PAUSE_BORROW_MARGIN_TICKS };
    for (unsigned a = 0; a < sizeof lps / sizeof lps[0]; a++)
    for (unsigned wi = 0; wi < sizeof ws / sizeof ws[0]; wi++)
    for (unsigned b = 0; b < 3; b++)
    for (int lb = 0; lb < 2; lb++)
    for (int fx = 0; fx < 2; fx++)
    for (unsigned l = 0; l < 2; l++) {
        const int64_t lp = lps[a], w = ws[wi];
        const uint32_t n0 = ns[b], lead = leads[l];
        const int64_t e0 = base(lp, w, n0, lb) - lead;
        /* fine steps around the fixed_n window, coarse elsewhere; fewer
         * width variants get the full sweep to keep the run short */
        const int64_t coarse = wi < 2 ? 37 : 211;
        for (int64_t d = -700000; d <= 40000; d += (d > -2000 && d < 32000) ? (wi < 2 ? 1 : 7) : coarse) {
            int64_t now = e0 - d;              /* d = enable instant - now for n0 */
            uint32_t t = 0xDEADBEEFu, n = 0xDEADBEEFu;
            bool ok = rf_tag14a_answer_tick((uint32_t)lp, (uint32_t)w, lb, n0, fx, (uint32_t)now, lead,
                                            &t, &n);
            bool rok; int64_t rn = n0;
            if (fx) {
                rok = d >= 0 && d < (int64_t)RF_TAG_TX_MAX_AHEAD_TICKS;
            } else if (d >= (int64_t)RF_TAG_TX_MAX_AHEAD_TICKS) {
                rok = false;
            } else {
                while (base(lp, w, (uint32_t)rn, lb) - lead - now < (int64_t)RF_TAG_TX_MIN_AHEAD_TICKS) rn++;
                rok = rn - n0 <= 1040;
            }
            checks++;
            if (ok != rok || (ok && (n != rn || t != (uint32_t)base(lp, w, (uint32_t)rn, lb)))) {
                if (fails++ < 10) printf("FAIL lp=%lld w=%lld n0=%u lb=%d fx=%d lead=%u d=%lld: ok=%d/%d n=%u/%lld t=%u/%u\n",
                    (long long)lp, (long long)w, n0, lb, fx, lead, (long long)d, ok, rok, n, (long long)rn, t,
                    (uint32_t)base(lp, w, (uint32_t)rn, lb));
            }
            if (!ok && (t != 0xDEADBEEFu || n != 0xDEADBEEFu)) { fails++; }
        }
    }
    /* the width shifts the answer 1:1 (fixed_n, now far before) */
    for (uint32_t w = 0; w < 400u; w++) {
        uint32_t t = 0, t0 = 0;
        CHK(rf_tag14a_answer_tick(5000u, w, true, 9u, true, 0u, 15u, &t, NULL));
        CHK(rf_tag14a_answer_tick(5000u + w, 0u, true, 9u, true, 0u, 15u, &t0, NULL));
        CHK(t == t0 && t == 5000u + w + (9u * 128u + 84u) * 5u);
    }
    /* NULL out-params */
    CHK(rf_tag14a_answer_tick(0, 160u, false, 9, true, 0, 15, NULL, NULL));
}

/* reference for rf_tag_pw_width() from the raw event list */
#define CAL ((int64_t)(RF_TAG_PAUSE_END_CAL_TICKS))
static void test_pw(void)
{
    const uint32_t M = RF_TAG14A_MERGE_NFC * RF_TAG_TICKS_PER_FC;
    const uint32_t NOM = RF_TAG14A_PAUSE_NFC * RF_TAG_TICKS_PER_FC;
    uint32_t k;
    rf_tag_pw_t p;

    /* nothing reported: nominal */
    rf_tag_pw_reset(&p);
    CHK(rf_tag_pw_width(&p, 0u, &k) == NOM && k == RF_TAG_PW_NOMINAL);

    /* window edges on a single pause, across the 2^32 wrap */
    const uint32_t origins[] = { 0u, 0xFFFFFF80u, 0x80000000u };
    for (unsigned o = 0; o < 3; o++) {
        for (uint32_t w = 0; w < 400u; w++) {
            const uint32_t s0 = origins[o];
            rf_tag_pw_reset(&p);
            rf_tag_pw_pause(&p, s0, M);
            rf_tag_pw_end(&p, s0 + w);
            const uint32_t got = rf_tag_pw_width(&p, s0, &k);
            const bool plaus = w >= RF_TAG_PAUSE_W_MIN_MEAS_TICKS && w <= RF_TAG_PAUSE_W_MAX_TICKS;
            if (plaus) CHK(k == RF_TAG_PW_MEASURED && got == (uint32_t)((int64_t)w - CAL));
            else CHK(k == RF_TAG_PW_NOMINAL && got == NOM);
            /* decoder's last pause is a different one: never "measured" */
            (void)rf_tag_pw_width(&p, s0 + 640u, &k);
            CHK(k == RF_TAG_PW_NOMINAL);
        }
    }

    /* frame of pauses 640 ticks apart with widths w[i]; last invalid ->
     * borrowed from the most recent plausible earlier one */
    {
        const uint32_t w[] = { 170u, 180u, 500u /* implausible */, 0u /* not measured */ };
        rf_tag_pw_reset(&p);
        uint32_t t = 0xFFFFFE00u;   /* crosses the wrap */
        for (unsigned i = 0; i < 4; i++, t += 640u) {
            rf_tag_pw_pause(&p, t, M);
            if (w[i]) rf_tag_pw_end(&p, t + w[i]);
        }
        const uint32_t got = rf_tag_pw_width(&p, t - 640u, &k);
        CHK(k == RF_TAG_PW_BORROWED && got == (uint32_t)(180 - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS));
    }

    /* split pause: re-report 20..(M-1) ticks after the first: one pause;
     * width from the FIRST report's start to an end measured AFTER the
     * latest report; a re-report voids every end at or before it */
    const uint32_t BW = (uint32_t)(165 - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS);   /* borrowed */
    for (uint32_t gap = 20; gap < M; gap += 3u) {
        const uint32_t fin = gap + 20u;   /* final rise, ticks after the first report */
        const bool fin_ok = fin >= RF_TAG_PAUSE_W_MIN_MEAS_TICKS && fin <= RF_TAG_PAUSE_W_MAX_TICKS;
        uint32_t got;
        /* (a) the first probe saw a rise before the re-report (a spike),
         * the re-report's probe the final rise */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, 1000u, M);           /* earlier pause, width 165 */
        rf_tag_pw_end(&p, 1165u);
        rf_tag_pw_pause(&p, 1640u, M);           /* last pause, first report */
        rf_tag_pw_end(&p, 1640u + gap - 17u);    /* rise seen at the spike */
        rf_tag_pw_pause(&p, 1640u + gap, M);     /* re-report */
        rf_tag_pw_end(&p, 1640u + fin);          /* final rise */
        got = rf_tag_pw_width(&p, 1640u, &k);
        CHK(fin_ok ? (k == RF_TAG_PW_MEASURED && got == (uint32_t)((int64_t)fin - CAL))
                   : (k == RF_TAG_PW_BORROWED && got == BW));
        /* (b) the re-report's probe failed: the end seen before the
         * re-report is void, plausible or not (late spike) -> borrowed */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, 1000u, M);
        rf_tag_pw_end(&p, 1165u);
        rf_tag_pw_pause(&p, 1640u, M);
        rf_tag_pw_end(&p, 1640u + gap - 17u);
        rf_tag_pw_pause(&p, 1640u + gap, M);
        got = rf_tag_pw_width(&p, 1640u, &k);
        CHK(k == RF_TAG_PW_BORROWED && got == BW);
        /* (c) same, end exactly at the re-report's tick: void too */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, 1000u, M);
        rf_tag_pw_end(&p, 1165u);
        rf_tag_pw_pause(&p, 1640u, M);
        rf_tag_pw_end(&p, 1640u + gap);
        rf_tag_pw_pause(&p, 1640u + gap, M);
        got = rf_tag_pw_width(&p, 1640u, &k);
        CHK(k == RF_TAG_PW_BORROWED && got == BW);
        /* (d) the first probe ran through to the final rise (after the
         * re-report), the re-report's probe failed: the end is kept */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, 1000u, M);
        rf_tag_pw_end(&p, 1165u);
        rf_tag_pw_pause(&p, 1640u, M);
        rf_tag_pw_end(&p, 1640u + fin);
        rf_tag_pw_pause(&p, 1640u + gap, M);
        got = rf_tag_pw_width(&p, 1640u, &k);
        CHK(fin_ok ? (k == RF_TAG_PW_MEASURED && got == (uint32_t)((int64_t)fin - CAL))
                   : (k == RF_TAG_PW_BORROWED && got == BW));
        /* (e) two re-reports, an end between them: void; the final rise
         * after the second one counts */
        if (gap >= 40u) {
            rf_tag_pw_reset(&p);
            rf_tag_pw_pause(&p, 1000u, M);
            rf_tag_pw_end(&p, 1165u);
            rf_tag_pw_pause(&p, 1640u, M);
            rf_tag_pw_pause(&p, 1640u + gap / 2u, M);
            rf_tag_pw_end(&p, 1640u + gap - 5u);
            rf_tag_pw_pause(&p, 1640u + gap, M);
            got = rf_tag_pw_width(&p, 1640u, &k);
            CHK(k == RF_TAG_PW_BORROWED && got == BW);
            rf_tag_pw_end(&p, 1640u + fin);
            got = rf_tag_pw_width(&p, 1640u, &k);
            CHK(fin_ok ? k == RF_TAG_PW_MEASURED : k == RF_TAG_PW_BORROWED);
        }
    }
    /* same across the 2^32 wrap: an end before the re-report is void */
    rf_tag_pw_reset(&p);
    rf_tag_pw_pause(&p, 0xFFFFFF00u, M);
    rf_tag_pw_end(&p, 0xFFFFFF00u + 170u);
    rf_tag_pw_pause(&p, 0xFFFFFF00u + 200u, M);
    (void)rf_tag_pw_width(&p, 0xFFFFFF00u, &k);
    CHK(k == RF_TAG_PW_NOMINAL);
    rf_tag_pw_end(&p, 0xFFFFFF00u + 230u);
    CHK(rf_tag_pw_width(&p, 0xFFFFFF00u, &k) == (uint32_t)(230 - CAL) && k == RF_TAG_PW_MEASURED);

    /* the plausibility window must reject what the probe can deliver when
     * it is wrong: a pause cut short by a spike-like early rise (15/fc) and
     * the NEXT pause's end (>= 128/fc after the start: CPU late) */
    rf_tag_pw_reset(&p);
    rf_tag_pw_pause(&p, 0u, M);
    rf_tag_pw_end(&p, 15u * 5u);
    (void)rf_tag_pw_width(&p, 0u, &k);
    CHK(k == RF_TAG_PW_NOMINAL);
    rf_tag_pw_reset(&p);
    rf_tag_pw_pause(&p, 0u, M);
    rf_tag_pw_end(&p, 128u * 5u + 28u * 5u);
    (void)rf_tag_pw_width(&p, 0u, &k);
    CHK(k == RF_TAG_PW_NOMINAL);

    /* exactly M apart: a new pause (decoder: d < merge merges) */
    rf_tag_pw_reset(&p);
    rf_tag_pw_pause(&p, 0u, M);
    rf_tag_pw_end(&p, 170u);
    rf_tag_pw_pause(&p, M, M);
    CHK(rf_tag_pw_width(&p, M, &k) == (uint32_t)(170 - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS) &&
        k == RF_TAG_PW_BORROWED);
    /* kind may be NULL */
    CHK(rf_tag_pw_width(&p, M, NULL) == (uint32_t)(170 - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS));
    /* the window covers ISO t1 28..40.5/fc with the documented slack */
    CHK(RF_TAG_PAUSE_W_MIN_TICKS < 28u * 5u && RF_TAG_PAUSE_W_MAX_TICKS > 41u * 5u + 15u);
    /* plausibility bounds the PIN's pause: the measured width carries the
     * probe latency, so the measured minimum is W_MIN + LAT_MAX (ticks) at
     * every ratio -- a 19/fc pin pause plus the worst latency is rejected
     * at 10x too (it was accepted there with the bare W_MIN) */
    CHK(RF_TAG_PAUSE_W_MIN_MEAS_TICKS == RF_TAG_PAUSE_W_MIN_TICKS + RF_TAG_PAUSE_END_LAT_MAX_TICKS);
    CHK(RF_TAG_PAUSE_W_MIN_MEAS_TICKS < 28u * 5u);
    CHK(!rf_tag_pw_plausible(19u * 5u + RF_TAG_PAUSE_END_LAT_MAX_TICKS));
    CHK(rf_tag_pw_plausible(RF_TAG_PAUSE_W_MIN_TICKS + RF_TAG_PAUSE_END_LAT_MAX_TICKS));
}

/* FLAGGED ends (RF_TAG_PE_OK_LATE): never measured, never borrowable,
 * used only when no earlier width exists (before NOMINAL) */
static void test_pw_flagged(void)
{
    const uint32_t M = RF_TAG14A_MERGE_NFC * RF_TAG_TICKS_PER_FC;
    const uint32_t NOM = RF_TAG14A_PAUSE_NFC * RF_TAG_TICKS_PER_FC;
    uint32_t k;
    rf_tag_pw_t p;
    for (uint32_t w = 0; w < 400u; w++) {
        const uint32_t s0 = 0xFFFFFF00u;
        const bool plaus = w >= RF_TAG_PAUSE_W_MIN_MEAS_TICKS && w <= RF_TAG_PAUSE_W_MAX_TICKS;
        /* only a flagged end on the last (only) pause */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, s0, M);
        rf_tag_pw_end_flagged(&p, s0 + w);
        uint32_t got = rf_tag_pw_width(&p, s0, &k);
        if (plaus) CHK(k == RF_TAG_PW_FLAGGED && got == (uint32_t)((int64_t)w - CAL));
        else CHK(k == RF_TAG_PW_NOMINAL && got == NOM);
        (void)rf_tag_pw_width(&p, s0 + 640u, &k);   /* another last pause */
        CHK(k == RF_TAG_PW_NOMINAL);
        /* an unflagged end of the same pause wins */
        rf_tag_pw_end(&p, s0 + 170u);
        got = rf_tag_pw_width(&p, s0, &k);
        CHK(k == RF_TAG_PW_MEASURED && got == (uint32_t)(170 - CAL));
        /* an earlier measured width is borrowed in preference */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, s0 - 640u, M);
        rf_tag_pw_end(&p, s0 - 640u + 175u);
        rf_tag_pw_pause(&p, s0, M);
        rf_tag_pw_end_flagged(&p, s0 + w);
        got = rf_tag_pw_width(&p, s0, &k);
        CHK(k == RF_TAG_PW_BORROWED && got == (uint32_t)(175 - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS));
        /* a flagged width is never borrowed by a later pause */
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, s0 - 640u, M);
        rf_tag_pw_end_flagged(&p, s0 - 640u + w);
        rf_tag_pw_pause(&p, s0, M);
        got = rf_tag_pw_width(&p, s0, &k);
        CHK(k == RF_TAG_PW_NOMINAL && got == NOM);
    }
    /* a split re-report voids a flagged end at or before it, keeps a later one */
    for (uint32_t gap = 20; gap < M; gap += 7u) {
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, 5000u, M);
        rf_tag_pw_end_flagged(&p, 5000u + gap);        /* at the re-report: void */
        rf_tag_pw_pause(&p, 5000u + gap, M);
        (void)rf_tag_pw_width(&p, 5000u, &k);
        CHK(k == RF_TAG_PW_NOMINAL);
        rf_tag_pw_reset(&p);
        rf_tag_pw_pause(&p, 5000u, M);
        rf_tag_pw_end_flagged(&p, 5000u + 170u);       /* after the re-report: kept */
        rf_tag_pw_pause(&p, 5000u + gap, M);
        const uint32_t got = rf_tag_pw_width(&p, 5000u, &k);
        if (gap < 170u) CHK(k == RF_TAG_PW_FLAGGED && got == (uint32_t)(170 - CAL));
        else CHK(k == RF_TAG_PW_NOMINAL);
    }
    /* reset clears it; a NULL kind is fine */
    rf_tag_pw_reset(&p);
    rf_tag_pw_pause(&p, 0u, M);
    rf_tag_pw_end_flagged(&p, 170u);
    CHK(rf_tag_pw_width(&p, 0u, NULL) == (uint32_t)(170 - CAL));
    rf_tag_pw_reset(&p);
    rf_tag_pw_end_flagged(&p, 170u);   /* no pause open: ignored */
    CHK(rf_tag_pw_width(&p, 0u, &k) == NOM && k == RF_TAG_PW_NOMINAL);
}

int main(void)
{
    test_answer_tick();
    test_pw();
    test_pw_flagged();
    printf("%ld checks, %d failures\n", checks, fails);
    return fails != 0;
}
