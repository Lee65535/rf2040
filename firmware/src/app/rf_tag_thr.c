// SPDX-License-Identifier: MIT
/* Tag NFC-A / ISO 15693 receive-threshold policy (rf_tag_thr.h; docs/c2-fix-contract.md §2 T2). Pure C.
 * The v4 part is a transcription of c2-v4-console rf_pers.c thr_idle / rf_pers_run (stepped kinds only);
 * test_tag_thr.c keeps the original as its reference model. */
#include "rf_tag_thr.h"

void rf_tag_thr_reset(rf_tag_thr_t *s, rf_tag_thr_mode_t mode, uint32_t idle_us, uint32_t now_us)
{
    s->idle_us = idle_us;
    s->try_us = now_us;
    s->deaf_us = now_us;
    s->mode = (uint8_t)mode;
    s->level = RF_TAG_THR_LOW;
    s->grace = RF_TAG_THR_GRACE_AVAILABLE;
    s->stalls = 0u;
    s->seen_us = now_us;
    s->field = s->present = false;
    s->heard = s->slow = s->good = false;
    s->dither = s->tries = 0u;
}

void rf_tag_thr_resume(rf_tag_thr_t *s, uint32_t now_us)
{
    s->try_us = now_us;
    s->deaf_us = now_us;   /* the receiver did not listen while the session was stopped */
    s->seen_us = now_us;   /* ... nor was the field watched */
}

static void toggle(rf_tag_thr_t *s, uint32_t now, rf_tag_thr_out_t *out)
{
    s->level ^= 1u;
    s->try_us = now;
    s->deaf_us = now;
    s->slow = s->heard;   /* bad frames there: a reader polls; listen here for longer than its period */
    s->heard = s->good = false;
    out->apply = true;
    out->counted = true;
}

/* With the gate, a level that earned a hold (selection progress; V: a valid frame) is kept RF_TAG_HEARD_MS
 * after the last one, so a reader that polls every few hundred ms finds the level that worked. */
static bool good_dwell(const rf_tag_thr_t *s, const rf_tag_thr_in_t *in)
{
    return in->rssi_valid && s->good && in->now_us - s->try_us < RF_TAG_HEARD_MS * 1000u;
}

/* v4 thr_idle, stepped kinds: a switch is due once the dwell expired, except where A_C2 keeps LOW */
static void v4_idle(rf_tag_thr_t *s, const rf_tag_thr_in_t *in, rf_tag_thr_out_t *out)
{
    if (in->now_us - s->try_us < s->idle_us) return;
    if (s->mode == RF_TAG_THR_A_C2) {
        if (s->grace == RF_TAG_THR_GRACE_PENDING) {
            s->grace = RF_TAG_THR_GRACE_USED;
            return;   /* SELECT may follow the ATQA in the next chunk */
        }
        s->grace = RF_TAG_THR_GRACE_AVAILABLE;
        out->picc_reset = in->ready;   /* an abandoned activation would consume the next REQA */
        if (s->level == RF_TAG_THR_LOW && s->stalls < 2u) return;
        if (good_dwell(s, in)) return;
        s->stalls = 0u;   /* high always returns low unless selection progresses */
    } else if (good_dwell(s, in)) {
        return;
    }
    toggle(s, in->now_us, out);
}

/* v4 rf_pers_run after the engine: the hold evidence and, A_C2, grace and stalls */
static void v4_chunk(rf_tag_thr_t *s, const rf_tag_thr_in_t *in)
{
    bool hold;
    if (s->mode == RF_TAG_THR_A_C2) {
        /* Only a transmitted answer with evidence of selection earns a full dwell. */
        hold = in->answered && in->progressed;
        if (hold) s->grace = RF_TAG_THR_GRACE_AVAILABLE;
        else if (s->grace != RF_TAG_THR_GRACE_USED)
            s->grace = in->answered && in->ready ? RF_TAG_THR_GRACE_PENDING : RF_TAG_THR_GRACE_AVAILABLE;
        /* Failures within one chunk or across adjacent chunks. REQA repeated in READY falls back to IDLE
         * without an answer; a complete exchange can also finish in HALT or IDLE. */
        const bool abandoned = in->was_ready1 && in->frames && in->idle;
        const uint32_t failures = in->rx_errors + in->late + (in->ready ? in->answered : 0u);
        if (s->level != RF_TAG_THR_LOW || hold || in->halted || (in->answered && !in->ready) ||
            (!failures && !abandoned)) {
            s->stalls = 0u;
        } else {
            s->stalls = s->stalls || failures >= 2u ? 2u : 1u;
        }
    } else if (s->mode == RF_TAG_THR_V) {
        hold = in->answered || in->valid;
    } else {
        hold = in->answered || in->late;
    }
    if (hold) {
        s->try_us = in->now_us;
        s->good = true;
    }
}

/* With the gate: a frame since the last level change (or the field's appearance) lets the v4 rules
 * act at this level; a decoded one restarts the deaf timer, with the longer period (RF_TAG_HEARD_MS) */
static void gate_chunk(rf_tag_thr_t *s, const rf_tag_thr_in_t *in)
{
    if (!in->frames) return;
    s->heard = true;
    if (s->mode == RF_TAG_THR_V ? in->valid : in->frames > in->rx_errors) {
        s->slow = true;
        s->tries = 0u;
        s->deaf_us = in->now_us;
    }
}

static void gate_restart(rf_tag_thr_t *s, uint32_t now)
{
    s->try_us = s->deaf_us = now;
    s->heard = s->slow = s->good = false;
    s->grace = RF_TAG_THR_GRACE_AVAILABLE;
    s->stalls = 0u;
}

static void gate_step(rf_tag_thr_t *s, const rf_tag_thr_in_t *in, rf_tag_thr_out_t *out)
{
    const uint32_t now = in->now_us;
    s->field = rf_tag_thr_field_next(s->field, in->rssi);
    if (s->field || (in->chunk_end && in->frames)) {   /* a frame needs a field, whatever this one sample says */
        s->seen_us = now;
        if (!s->present) {
            s->present = true;
            gate_restart(s, now);
        }
    } else if (s->present && now - s->seen_us >= RF_TAG_ABSENT_MS * 1000u) {
        s->present = false;
    }
    if (!s->present) {
        /* no field: LOW, every timer restarts, never a counted switch; a real card lost its state */
        out->apply = s->level != RF_TAG_THR_LOW;
        s->level = RF_TAG_THR_LOW;
        gate_restart(s, now);
        out->picc_reset = s->mode == RF_TAG_THR_A_C2 && !in->chunk_end && in->ready;
        return;
    }
    if (in->chunk_end) {
        v4_chunk(s, in);
        gate_chunk(s, in);
        return;
    }
    /* the v4 timers; at HIGH in A_C2 only after a frame there (else the deaf rule alone bounds the trial) */
    if (s->heard || s->level == RF_TAG_THR_LOW) v4_idle(s, in, out);
    if (out->apply) return;
    /* later silent rounds stay longer at HIGH: a fixed cycle could stay in step with a slow reader */
    const uint32_t deaf_ms = RF_TAG_DEAF_MS + (s->level == RF_TAG_THR_HIGH ? RF_TAG_DEAF_MS / 3u * ((s->tries >> 1) & 3u) : 0u);
    if (now - s->deaf_us >= (s->slow ? RF_TAG_HEARD_MS : deaf_ms) * 1000u) {
        /* present but nothing (more) decoded at this level: try the other one */
        if (s->mode == RF_TAG_THR_A_C2) {
            out->picc_reset = in->ready;
            s->grace = RF_TAG_THR_GRACE_AVAILABLE;
            s->stalls = 0u;
        }
        toggle(s, now, out);
        s->tries++;
        out->deaf = true;
    }
}

bool rf_tag_thr_step(rf_tag_thr_t *s, const rf_tag_thr_in_t *in, rf_tag_thr_out_t *out)
{
    out->apply = out->counted = out->deaf = out->picc_reset = false;
    if (in->rssi_valid) gate_step(s, in, out);
    else if (in->chunk_end) v4_chunk(s, in);
    else v4_idle(s, in, out);
    out->level = s->level;
    return out->apply;
}

uint32_t rf_tag_thr_chunk_us(rf_tag_thr_t *s, uint32_t chunk_us, bool rssi_valid)
{
    if (!rssi_valid || s->heard) return chunk_us;
    s->dither = (uint8_t)(s->dither * 37u + 91u);   /* full-period LCG: an even spread (0, 5, 10, ...) would keep
                                                      * the sum of a few chunks, i.e. the alternation, constant */
    return chunk_us - (chunk_us / 64u) * ((unsigned)s->dither >> 4);
}
