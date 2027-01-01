// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 tag engine (docs/m2c-iso15693-design.md §11; iso15693_tag_engine.h has the contract and the
 * as-built decisions). The loop and every function it calls on the timed path are SRAM code (this file's
 * __time_critical_func functions, the rf_tag_* HAL and the RF_RAMFUNC codec / VICC), except the card's
 * on_custom hook (own-mfg custom commands), which iso15693_vicc_prepare calls through a pointer and which may
 * live in flash (a late answer is dropped, never sent early). NFR-4: every loop is bounded (timer
 * deadlines). NFR-5: static buffers only. No libc, no division, no struct copy in the SRAM code
 * (tools/check_ramfunc.py proves it on the ELF).
 *
 * Written fresh for rf2040 from ISO/IEC 15693 and the contract (§0: no donor; nothing from GPL code or any
 * lib/rfal). Structure as src/engine/iso14b_tag_engine.c (same tag env RX on PIO0 SM2, chip TX on PIO1 SM2). */
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"

#include "iso15693_tag_engine.h"
#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_vicc.h"
#include "rf_env_acc.h"
#include "rf_engine.h"
#include "hal/rf_tag.h"
#include "hal/rf_carrier.h"
#include "hal/rf_capture.h"
#if defined(RF2040_APP) && RF2040_APP
#include "app/rf_arena.h"
#endif

/* S1 <-> S2 <-> S3 units (§7.1, §15 Integration item 8): rf_tag.h needs pico.h, so these live here */
_Static_assert(RF_TAG_CHIP16_TICKS == 16u * RF_TAG_TICKS_PER_FC, "chip16 = 16/fc in ticks");
_Static_assert(ISO15693_VICC_CHIP_NFC * RF_TAG_TICKS_PER_FC_RATIO == RF_TAG_CHIP16_TICKS,
               "codec chip (16/fc) = TX SM chip (80 ticks)");
_Static_assert(RF_TAG_CHIP_LEAD_TICKS == 0u, "t_tx is the enable instant of chip 0 (lead 0)");
_Static_assert(ISO15693_VICC_WIRE_MAX == ISO15693_VICC_TX_MAX + 2u &&
                   ISO15693_VICC_WIRE_MAX_LOW == ISO15693_VICC_TX_MAX_LOW + 2u,
               "S1 VICC wire caps = S2 answer caps + CRC (§7.1)");
_Static_assert(sizeof(((iso15693_ans_t *)0)->buf) == ISO15693_VICC_WIRE_MAX, "answer + CRC in place");
_Static_assert(ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX, 0) <= 65535u &&
                   ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) <= 65535u,
               "rf_tag_tx_chip16_at chip limit");
_Static_assert(ISO15693_VICC_WORDS(ISO15693_VICC_WIRE_MAX, 0) <= ISO15693_VICC_WORDS_MAX &&
                   ISO15693_VICC_WORDS(ISO15693_VICC_WIRE_MAX_LOW, 1) <= ISO15693_VICC_WORDS_MAX &&
                   ISO15693_VICC_WORDS_MAX == 1307u,
               "TX word arena (§1: 1307 words)");
_Static_assert(ISO15693_VICC_RX_MAX >= 3u && ISO15693_VICC_RX_MAX <= ISO15693_WIRE_MAX, "RX buffer");
_Static_assert(ISO15693_TAG_ENV_GAP_TICKS >= 12u && ISO15693_TAG_ENV_GAP_TICKS <= 0xFFFFu, "env gap");

/* SRAM (.bss) */
static iso15693_tag_dec_t s_dec;
static uint8_t s_rx[ISO15693_VICC_RX_MAX];      /* decoded VCD frame, CRC included */
static iso15693_ans_t s_ans;                     /* answer; CRC appended in place */
#if defined(RF2040_APP) && RF2040_APP
#define s_words rf_arena.tag_reply
#else
static uint32_t s_words[ISO15693_VICC_WORDS_MAX];
#endif
/* env word formula, cached by iso15693_tag_engine_init() (rf_capture_* are flash) */
static uint32_t s_env_cc, s_env_os, s_env_oe;
static bool s_ready;

typedef struct {
    uint32_t clk;        /* 32-bit counter-frame clock (rf_tag_now32 state) */
    uint32_t clk_us;     /* timer at the last clock read */
    uint32_t e32;        /* counter-frame value of env tick 0 */
    uint32_t irq;        /* saved IRQ state while masked */
    uint32_t mask_us;    /* timer when the IRQs were masked */
    rf_env_acc_t acc;
    bool masked;
    bool clk_bad;        /* gap > ISO15693_TAG_CLOCK_MAX_US: restart the session */
} vsess_t;

#define V_INLINE static inline __attribute__((always_inline))

V_INLINE uint32_t tmr_us(void)
{
    return timer_hw->timerawl;
}

V_INLINE void irq_mask(vsess_t *s)
{
    if (!s->masked) {
        s->irq = save_and_disable_interrupts();
        s->masked = true;
        s->mask_us = tmr_us();
    }
}

V_INLINE void irq_unmask(vsess_t *s)
{
    if (s->masked) {
        s->masked = false;
        restore_interrupts(s->irq);
    }
}

/* Current counter-frame tick (as the FeliCa / 14B engines): the timer and the counter are read back to back
 * with IRQs masked (around the read only), so the timer tells how old the previous read is. */
V_INLINE uint32_t now_tick(vsess_t *s, iso15693_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t u = tmr_us();
    const uint32_t el = u - s->clk_us;
    if (el <= ISO15693_TAG_CLOCK_STALE_US) {
        (void)rf_tag_now32(&s->clk);
    } else {
        const uint16_t c16 = rf_tag_now16();
        if (el > ISO15693_TAG_CLOCK_MAX_US) {
            s->clk_bad = true;
        }
        const uint32_t est = s->clk + ((el * ISO15693_TAG_TICKS_PER_US_Q8) >> 8);
        s->clk = est + (uint32_t)(int32_t)(int16_t)(uint16_t)(c16 - (uint16_t)est);
        st->clock_catchups++;
    }
    restore_interrupts(irq);
    s->clk_us = u;
    return s->clk;
}

/* "now" in the env frame */
V_INLINE uint32_t env_now(vsess_t *s, iso15693_tag_stats_t *st)
{
    return now_tick(s, st) - s->e32;
}

/* (Re)start the env meter and re-anchor: e32 = the counter-frame value of env tick 0 (e16 is a few ticks
 * before or after the fresh read: sign-extended difference). New accumulator (origin = enable). */
V_INLINE void env_restart(vsess_t *s, iso15693_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    const uint16_t e16 = rf_tag_env_rx_start(ISO15693_TAG_ENV_GAP_TICKS);
    const uint32_t c = now_tick(s, st);
    restore_interrupts(irq);
    s->e32 = c - (uint32_t)(int32_t)(int16_t)(uint16_t)((uint16_t)c - e16);
    rf_env_acc_init(&s->acc, s_env_cc, s_env_os, s_env_oe);
}

/* (Re)start the whole session: time base (counter 0), MOD -> PIO1, chip SM re-armed, then the env meter. */
V_INLINE void sess_restart(vsess_t *s, iso15693_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    rf_tag_chip_session_start();
    s->clk_us = tmr_us();
    s->clk = rf_tag_now16();
    restore_interrupts(irq);
    s->clk_bad = false;
    env_restart(s, st);
}

/* A new decoder (no call yet). */
V_INLINE void dec_start(void)
{
    iso15693_tag_dec_start(&s_dec, NULL, s_rx, ISO15693_VICC_RX_MAX);
}

/* A new decoder and its first call _idle(now) (D-S1.3: the carrier count starts there). */
V_INLINE void dec_fresh(vsess_t *s, iso15693_tag_stats_t *st)
{
    dec_start();
    (void)iso15693_tag_dec_idle(&s_dec, env_now(s, st));
}

/* A new decoder fed the edges the old one did not use [O-S1.11]: the fall behind an ERR (if any), then the
 * final _edge call's own edge (if the result came from an edge); with neither, _idle(now) as dec_fresh. A
 * re-fed result is sticky (a final result is returned again by the next call), so it is not looked at here. */
V_INLINE void dec_refeed(vsess_t *s, iso15693_tag_stats_t *st, bool has_ef, uint32_t ef, bool from_edge,
                         uint32_t te, bool rise)
{
    if (!has_ef && !from_edge) {
        dec_fresh(s, st);
        return;
    }
    dec_start();
    if (has_ef) {
        (void)iso15693_tag_dec_edge(&s_dec, ef, false);
    }
    if (from_edge) {
        (void)iso15693_tag_dec_edge(&s_dec, te, rise);
    }
}

/* the card geometry rule of iso15693_card_ok() (flash), inline [D-S2.3] */
V_INLINE bool card_valid(const iso15693_card_t *c)
{
    return c != NULL && (uint32_t)c->nblocks - 1u < ISO15693_VICC_BLOCKS_MAX &&
           (uint32_t)c->bsize - 1u < ISO15693_VICC_BSIZE_MAX && c->mem != NULL;
}

/* zero the stats without a memset (volatile word stores) */
V_INLINE void stats_zero(iso15693_tag_stats_t *st)
{
    volatile uint32_t *p = (volatile uint32_t *)st;
    for (uint32_t i = 0; i < sizeof(*st) / 4u; i++) {
        p[i] = 0u;
    }
}

/* CRC + chips of the prepared answer s_ans (high or low rate). Returns nchips (0: cannot happen, the
 * answer fits by construction). */
V_INLINE uint32_t ans_chips(void)
{
    const uint32_t al = s_ans.len;
    iso14b_crc_append(s_ans.buf, al);
    return iso15693_vicc_chips(s_ans.buf, al + 2u, s_ans.low_rate != 0u, s_words, ISO15693_VICC_WORDS_MAX);
}

/* Transmit the prepared chips at t_eof_rise + t1 (dropped if late). Returns true if sent. */
V_INLINE bool ans_send(vsess_t *s, iso15693_tag_stats_t *st, uint32_t t_rise, uint32_t nchips)
{
    const uint32_t tn = env_now(s, st);
    uint32_t t_tx = 0;
    rf_status_t ts = RF_TIMEOUT;
    if (!s->clk_bad && nchips != 0u && iso15693_tag_schedule(t_rise, tn, &t_tx)) {
        ts = rf_tag_tx_chip16_at((uint16_t)(s->e32 + t_tx), s_words, nchips);
    }
    if (ts == RF_OK) {
        st->answered++;
        if (s_ans.low_rate != 0u) {
            st->low_rate++;
        }
        return true;
    }
    st->late++;
    return false;
}

/* ---------------- flash ---------------- */

bool iso15693_tag_engine_init(void)
{
    if (s_ready) {
        return true;
    }
    if (!(rf_engine_init() && rf_tag_init() && rf_tag_chip_init_ex(ISO15693_VICC_CHIP_NFC) &&
          rf_tag_env_rx_init())) {
        return false;
    }
    s_env_cc = rf_capture_env_count_cycles();
    s_env_os = rf_capture_env_offset_start();
    s_env_oe = rf_capture_env_offset_end();
    s_ready = true;
    return true;
}

/* M3-S1 (docs/m3-design.md §3.6): the personality switch gives PIO1 SM2 (chip16 TX) and PIO0 SM2 (env RX)
 * back. Flash. */
bool iso15693_tag_engine_deinit(void)
{
    if (!s_ready) {
        return false;
    }
    s_ready = false;
    if (rf_tag_sm2_owner() == RF_TAG_SM2_CHIP16) {
        rf_tag_sm2_release();
    }
    rf_tag_env_rx_release();
    return true;
}

/* ---------------- SRAM ---------------- */

rf_status_t __time_critical_func(iso15693_tag_engine_run)(iso15693_vicc_t *v, uint32_t duration_us,
                                                          iso15693_tag_stats_t *st)
{
    iso15693_tag_stats_t dummy;
    if (st == NULL) {
        st = &dummy;
    }
    stats_zero(st);
    if (!s_ready || v == NULL || !card_valid(v->card)) {
        return RF_PARAM;
    }
    /* [R-1] No 16-slot round or pending option-1 answer survives the time between two runs (the demo
     * recalibrates there, the tag does not listen): lone EOFs sent then were never counted, so the slot count
     * would be behind and the card would answer in a later slot than its UID gives (ISO/IEC 15693-3
     * anticollision). Ending the round is ISO-safe (the VCD finds the card in its next round); READY / QUIET /
     * SELECTED stay. */
    iso15693_vicc_frame_error(v);

    /* A tag never drives the field (the coil pads must be driven low for the tank to resonate). */
    rf_field_off();

    vsess_t s;
    s.clk = 0;
    s.clk_us = 0;
    s.e32 = 0;
    s.irq = 0;
    s.mask_us = 0;
    s.masked = false;
    s.clk_bad = false;
    sess_restart(&s, st);
    dec_fresh(&s, st);

    const uint32_t t0 = tmr_us();
    uint32_t last_frame_us = t0, low_us = t0;
    bool field = true;     /* assume present: a gap from here on resets the session */
    bool low = false;      /* the pin read low at low_us and at every idle sample since */
    bool have_ans = false; /* EOF seen, a NOW answer prepared (chips in s_words), waiting for DONE */
    uint32_t in_len = 0;   /* the prepared frame's length (CRC included) */
    uint32_t nchips = 0;

    for (;;) {
        const uint32_t u = tmr_us();
        if (!s.masked) {
            /* [O-S4.5] not in the middle of a frame; [R-1] nor of a 16-slot round or before a pending option-1
             * answer's EOF (both end at the next run start). Either way at most ISO15693_TAG_RUN_GRACE_US late. */
            if (u - t0 >= duration_us &&
                ((iso15693_tag_dec_idle_hunt(&s_dec) && v->inv_slot == ISO15693_INV_NONE && v->pend_len == 0u) ||
                 u - t0 - duration_us >= ISO15693_TAG_RUN_GRACE_US)) {
                break;
            }
            /* Field gap = the pin low at every idle (unmasked) sample for > ISO15693_FIELD_GAP_US, measured
             * from the first low sample (masked time is not sampled). */
            if (rf_tag_rx_level()) {
                low = false;
                field = true;
            } else if (!low) {
                low = true;
                low_us = u;
            } else if (field && u - low_us > ISO15693_FIELD_GAP_US) {
                field = false;
                iso15693_vicc_reset(v);
                st->field_resets++;
                sess_restart(&s, st);
                dec_fresh(&s, st);
                last_frame_us = u;
                continue;
            }
            if (u - last_frame_us >= ISO15693_TAG_IDLE_RESET_MS * 1000u && iso15693_tag_dec_idle_hunt(&s_dec)) {
                env_restart(&s, st);   /* re-anchor: 32-bit sums, 16-bit TX start */
                dec_fresh(&s, st);
                last_frame_us = u;
                continue;
            }
        } else if (have_ans && u - s.mask_us > ISO15693_TAG_EOF_WAIT_US) {
            /* [O-S4.6] the EOF's rise never came (dead meter): drop the answer */
            iso15693_vicc_commit(v, s_rx, in_len - 2u, &s_ans, false);
            have_ans = false;
            st->frame_err++;
            dec_fresh(&s, st);
            irq_unmask(&s);
            low = false;
            last_frame_us = tmr_us();
            continue;
        }

        /* now BEFORE the pop: every word older than now - lag is queued (env frame) */
        const uint32_t now = env_now(&s, st);
        if (s.clk_bad || rf_tag_env_rx_overrun()) {
            if (have_ans) {
                iso15693_vicc_commit(v, s_rx, in_len - 2u, &s_ans, false);   /* good frame, answer not sent */
                have_ans = false;
                st->late++;
            } else if (iso15693_tag_dec_in_frame(&s_dec)) {
                iso15693_vicc_frame_error(v);   /* a frame was lost (§11 step 2) */
                st->frames++;
                st->frame_err++;
            }
            if (s.clk_bad) {
                st->clock_gaps++;
                sess_restart(&s, st);
            } else {
                st->rx_overrun++;
                env_restart(&s, st);
            }
            dec_fresh(&s, st);
            irq_unmask(&s);
            low = false;
            continue;
        }

        uint32_t w;
        iso15693_dec_res_t r;
        bool from_edge = false, rise = false;
        uint32_t te = 0;
        if (rf_tag_env_rx_pop(&w)) {
            const uint32_t t = rf_env_acc_step(&s.acc, w, &rise);
            te = rise ? t : t - ISO15693_TAG_ENV_GAP_TICKS;   /* END = fall + G_eff */
            from_edge = true;
            r = iso15693_tag_dec_edge(&s_dec, te, rise);
        } else {
            r = iso15693_tag_dec_idle(&s_dec, now);
        }

        if (r == ISO15693_DEC_MORE) {
            continue;
        }

        if (r == ISO15693_DEC_EOF) {
            /* bytes final (the EOF pause is still low): CRC, VICC, chips; the TX waits for the rise */
            irq_mask(&s);
            st->frames++;
            uint32_t len = 0;
            uint8_t coding = 4u;
            (void)iso15693_tag_dec_result(&s_dec, &len, NULL, &coding);
            if (coding == 0u) {
                st->coding256++;
            }
            if (len < 3u || !iso14b_crc_ok(s_rx, len)) {
                st->crc_err++;                             /* ISO: no answer to a bad CRC */
                iso15693_vicc_frame_error(v);
            } else {
                iso15693_vicc_prepare(v, s_rx, len - 2u, &s_ans);
                if (s_ans.ign == ISO15693_IGN_DUAL_SUB) {
                    st->dual_sub++;
                }
                if (s_ans.kind == ISO15693_ANS_NOW) {
                    nchips = ans_chips();
                    if (nchips != 0u) {
                        have_ans = true;
                        in_len = len;
                        continue;                          /* IRQs stay masked through the TX */
                    }
                    iso15693_vicc_commit(v, s_rx, len - 2u, &s_ans, false);   /* cannot happen: it fits */
                    st->late++;
                } else {
                    /* NONE / ON_EOF: no TX; effects (and a pending option-1 answer) apply now */
                    iso15693_vicc_commit(v, s_rx, len - 2u, &s_ans, false);
                    if (s_ans.kind == ISO15693_ANS_NONE) {
                        st->ignored++;
                    }
                }
            }
            /* no answer: hunt for the next frame; the pending EOF rise starts the new decoder's carrier */
            dec_refeed(&s, st, false, 0u, from_edge, te, rise);
            irq_unmask(&s);
            low = false;
            last_frame_us = tmr_us();
            continue;
        }

        if (r == ISO15693_DEC_DONE && have_ans) {
            uint32_t t_rise = 0;
            (void)iso15693_tag_dec_result(&s_dec, NULL, &t_rise, NULL);
            const bool sent = ans_send(&s, st, t_rise, nchips);
            iso15693_vicc_commit(v, s_rx, in_len - 2u, &s_ans, sent);
            have_ans = false;
            /* own load modulation may have pushed words: restart (re-anchor) the env RX */
            if (s.clk_bad) {
                st->clock_gaps++;
                sess_restart(&s, st);
            } else {
                env_restart(&s, st);
            }
            dec_fresh(&s, st);
            irq_unmask(&s);
            low = false;
            last_frame_us = tmr_us();
            continue;
        }

        if (r == ISO15693_DEC_LONE_EOF) {
            st->lone_eofs++;
            iso15693_vicc_prepare_eof(v, &s_ans);
            last_frame_us = tmr_us();
            if (s_ans.kind == ISO15693_ANS_NOW) {
                irq_mask(&s);
                uint32_t t_rise = 0;
                (void)iso15693_tag_dec_result(&s_dec, NULL, &t_rise, NULL);
                const bool sent = ans_send(&s, st, t_rise, ans_chips());
                iso15693_vicc_commit_eof(v, &s_ans, sent);
                if (s.clk_bad) {
                    st->clock_gaps++;
                    sess_restart(&s, st);
                } else {
                    env_restart(&s, st);
                }
                dec_fresh(&s, st);
                irq_unmask(&s);
                low = false;
                last_frame_us = tmr_us();
                continue;
            }
            iso15693_vicc_commit_eof(v, &s_ans, false);
            dec_refeed(&s, st, false, 0u, from_edge, te, rise);
            continue;
        }

        /* ISO15693_DEC_ERR (always after an SOF), or a DONE nothing waits for (defensive) */
        if (r == ISO15693_DEC_ERR) {
            uint32_t len = 0;
            const rf_status_t es = iso15693_tag_dec_result(&s_dec, &len, NULL, NULL);
            st->frame_err++;
            if (es == RF_OVERFLOW) {
                st->too_long++;
            }
            if (have_ans) {
                iso15693_vicc_commit(v, s_rx, in_len - 2u, &s_ans, false);   /* EOF, but no rise in time */
                have_ans = false;
            } else {
                st->frames++;
                iso15693_vicc_frame_error(v);
            }
        }
        uint32_t ef = 0;
        const bool has_ef = iso15693_tag_dec_err_fall(&s_dec, &ef);
        dec_refeed(&s, st, has_ef, ef, from_edge, te, rise);
        irq_unmask(&s);
        low = false;
        last_frame_us = tmr_us();
    }
    irq_unmask(&s);
    rf_tag_env_rx_stop();
    rf_tag_rx_stop();
    return RF_OK;
}
