// SPDX-License-Identifier: MIT
/* ISO 14443B tag engine (docs/m2c-iso14b-design.md §11; iso14b_tag_engine.h has the contract and the
 * as-built decisions). From the first fall of a frame to the TX end only SRAM code runs (this file's
 * __time_critical_func functions, the rf_tag_* HAL and the RF_RAMFUNC codec / PICC), except the
 * card's on_frame personality hook, which iso14b_picc_prepare calls through a pointer for ACTIVE-state
 * frames and which may live in flash (it runs after the PCD EOF with TR0 = 85 us ahead, and a late
 * answer is dropped, not sent early: §12 --flash-ok). NFR-4: every loop is bounded (timer
 * deadlines). NFR-5: static buffers only. No libc, no division, no struct copy in the SRAM code
 * (tools/check_ramfunc.py proves it on the ELF).
 *
 * Written fresh for rf2040 (contract §0: no donor; nothing from GPL code or any lib/rfal). */
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"

#include "iso14b_tag_engine.h"
#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_cmd.h"
#include "iso14b_picc.h"
#include "rf_engine.h"
#include "hal/rf_tag.h"
#include "hal/rf_carrier.h"
#include "hal/rf_capture.h"
#if defined(RF2040_APP) && RF2040_APP
#include "app/rf_arena.h"
#endif

/* S3 <-> S1 units (§15 Integration "S4 API"): rf_tag.h needs pico.h, so these live here */
_Static_assert(ISO14B_CHIP_TICKS == RF_TAG_CHIP_TICKS, "codec chip = TX SM chip (40 ticks)");
_Static_assert(RF_TAG_CHIP_LEAD_TICKS == 0u, "t_tx is the enable instant of chip 0 (lead 0)");
_Static_assert(ISO14B_PICC_CHIPS_MAX(ISO14B_PICC_TX_MAX + 2u) <= 65535u, "rf_tag_tx_chip_at chip limit");
_Static_assert(ISO14B_TAG_TX_AHEAD_TICKS < 0x8000u, "16-bit TX start");
_Static_assert(ISO14B_PICC_RX_MAX >= 3u && ISO14B_PICC_RX_MAX <= ISO14B_WIRE_MAX, "RX buffer");

#define ATQB_WORDS ISO14B_PICC_WORDS_MAX(ISO14B_ATQB_MAX + 2u)   /* 117 */
#define ANS_WORDS  ISO14B_PICC_WORDS_MAX(ISO14B_PICC_TX_MAX + 2u) /* 423 */

/* SRAM (.bss / .data) */
static iso14b_tag_dec_t s_dec;
static iso14b_tag_dec_cfg_t s_cfg;              /* zero = documented defaults (G_eff 80) */
static uint8_t s_rx[ISO14B_PICC_RX_MAX];        /* decoded PCD frame, CRC included */
static iso14b_ans_t s_ans;
static uint8_t s_txb[ISO14B_PICC_TX_MAX + 2u];  /* answer + CRC_B */
#if defined(RF2040_APP) && RF2040_APP
_Static_assert(sizeof rf_arena.tag_reply >= (ANS_WORDS + 2u * ATQB_WORDS) * sizeof(uint32_t), "Type B reply must fit");
#define s_words rf_arena.tag_reply
#else
static uint32_t s_words[ANS_WORDS + 2u * ATQB_WORDS];
#endif
/* Both variants are rebuilt on entry to every Type B run. */
#define ATQB_BUF(i) (s_words + ANS_WORDS + (i) * ATQB_WORDS)
/* cached ATQB chips [O-S4.4]: form 0 = 12 bytes (3-byte ProtInfo), form 1 = 13 bytes (4-byte) */
static uint8_t s_ab[2][ISO14B_ATQB_MAX];
static uint32_t s_an[2];                        /* nchips, 0 = form not cached */
/* env word formula, cached by iso14b_tag_engine_init() (rf_capture_* are flash) */
static uint32_t s_env_cc, s_env_os, s_env_oe;
static bool s_ready;

typedef struct {
    uint32_t clk;        /* 32-bit counter-frame clock (rf_tag_now32 state) */
    uint32_t clk_us;     /* timer at the last clock read */
    uint32_t e32;        /* counter-frame value of env tick 0 */
    uint32_t irq;        /* saved IRQ state while masked */
    uint32_t frame_us;   /* timer when the IRQs were masked for a frame */
    iso14b_env_acc_t acc;
    bool masked;
    bool clk_bad;        /* gap > ISO14B_TAG_CLOCK_MAX_US: restart the session */
} bsess_t;

#define B_INLINE static inline __attribute__((always_inline))

B_INLINE uint32_t tmr_us(void)
{
    return timer_hw->timerawl;
}

B_INLINE void irq_mask(bsess_t *s)
{
    if (!s->masked) {
        s->irq = save_and_disable_interrupts();
        s->masked = true;
        s->frame_us = tmr_us();
    }
}

B_INLINE void irq_unmask(bsess_t *s)
{
    if (s->masked) {
        s->masked = false;
        restore_interrupts(s->irq);
    }
}

/* Current counter-frame tick (felica_tag_engine.c now_tick, D-S4.2 there): the timer and the counter
 * are read back to back with IRQs masked, so the timer tells how old the previous read is. */
B_INLINE uint32_t now_tick(bsess_t *s, iso14b_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t u = tmr_us();
    const uint32_t el = u - s->clk_us;
    if (el <= ISO14B_TAG_CLOCK_STALE_US) {
        (void)rf_tag_now32(&s->clk);
    } else {
        const uint16_t c16 = rf_tag_now16();
        if (el > ISO14B_TAG_CLOCK_MAX_US) {
            s->clk_bad = true;
        }
        const uint32_t est = s->clk + ((el * ISO14B_TAG_TICKS_PER_US_Q8) >> 8);
        s->clk = est + (uint32_t)(int32_t)(int16_t)(uint16_t)(c16 - (uint16_t)est);
        st->clock_catchups++;
    }
    restore_interrupts(irq);
    s->clk_us = u;
    return s->clk;
}

/* (Re)start the env meter and re-anchor: e32 = the counter-frame value of env tick 0 (e16 is a few
 * ticks before or after the fresh read: sign-extended difference). New accumulator (origin = enable). */
B_INLINE void env_restart(bsess_t *s, iso14b_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    const uint16_t e16 = rf_tag_env_rx_start(ISO14B_TAG_ENV_GAP_TICKS);
    const uint32_t c = now_tick(s, st);
    restore_interrupts(irq);
    s->e32 = c - (uint32_t)(int32_t)(int16_t)(uint16_t)((uint16_t)c - e16);
    iso14b_env_acc_init(&s->acc, s_env_cc, s_env_os, s_env_oe);
}

/* (Re)start the whole session: time base (counter 0), MOD -> PIO1, chip SM re-armed, then the env
 * meter. The timer and the counter are read back to back with IRQs masked (D-S4.2). */
B_INLINE void sess_restart(bsess_t *s, iso14b_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    rf_tag_chip_session_start();
    s->clk_us = tmr_us();
    s->clk = rf_tag_now16();
    restore_interrupts(irq);
    s->clk_bad = false;
    env_restart(s, st);
}

B_INLINE void dec_restart(void)
{
    iso14b_tag_dec_start(&s_dec, &s_cfg, s_rx, ISO14B_PICC_RX_MAX);
}

/* Byte copy for SRAM code: volatile stores keep GCC from turning the loop into memcpy(). */
B_INLINE void copy_bytes(volatile uint8_t *d, const uint8_t *a, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        d[i] = a[i];
    }
}

B_INLINE bool same_bytes(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

/* The ATQB of card c with plen ProtInfo bytes (as iso14b_picc_prepare builds it: 50 PUPI AppData
 * ProtInfo) into b, its chips into w. Returns nchips (0 on error). */
B_INLINE uint32_t atqb_form(const iso14b_card_t *c, uint32_t plen, uint8_t *b, uint32_t *w)
{
    volatile uint8_t *t = s_txb;
    t[0] = ISO14B_CMD_ATQB;
    copy_bytes(t + 1, c->pupi, 4u);
    copy_bytes(t + 5, c->app, 4u);
    copy_bytes(t + 9, c->proto, plen);
    const uint32_t n = 9u + plen;
    copy_bytes(b, s_txb, n);
    iso14b_crc_append(s_txb, n);
    return iso14b_picc_chips(s_txb, n + 2u, NULL, w, ATQB_WORDS);
}

/* ---------------- flash ---------------- */

bool iso14b_tag_engine_init(void)
{
    if (s_ready) {
        return true;
    }
    if (!(rf_engine_init() && rf_tag_init() && rf_tag_chip_init() && rf_tag_env_rx_init())) {
        return false;
    }
    s_env_cc = rf_capture_env_count_cycles();
    s_env_os = rf_capture_env_offset_start();
    s_env_oe = rf_capture_env_offset_end();
    s_ready = true;
    return true;
}

/* M3-S1 (docs/m3-design.md §3.6): the personality switch gives PIO1 SM2 (chip8 TX) and PIO0 SM2 (env RX)
 * back. Flash. */
bool iso14b_tag_engine_deinit(void)
{
    if (!s_ready) {
        return false;
    }
    s_ready = false;
    if (rf_tag_sm2_owner() == RF_TAG_SM2_CHIP8) {
        rf_tag_sm2_release();
    }
    rf_tag_env_rx_release();
    return true;
}

/* ---------------- SRAM ---------------- */

rf_status_t __time_critical_func(iso14b_tag_engine_run)(iso14b_picc_t *picc, uint32_t duration_us,
                                                        iso14b_tag_stats_t *st)
{
    iso14b_tag_stats_t dummy;
    if (st == NULL) {
        st = &dummy;
    }
    st->frames = 0;
    st->crc_err = 0;
    st->frame_err = 0;
    st->answered = 0;
    st->late = 0;
    st->rx_overrun = 0;
    st->field_resets = 0;
    st->atqb = 0;
    st->ignored = 0;
    st->clock_catchups = 0;
    if (!s_ready || picc == NULL || picc->card == NULL) {
        return RF_PARAM;
    }

    /* A tag never drives the field (the coil pads must be driven low for the tank to resonate). */
    rf_field_off();

    /* cached ATQB chips [O-S4.4]: the card image is fixed during a run */
    const iso14b_card_t *card = picc->card;
    s_an[0] = atqb_form(card, 3u, s_ab[0], ATQB_BUF(0u));
    s_an[1] = card->proto_len == 4u ? atqb_form(card, 4u, s_ab[1], ATQB_BUF(1u)) : 0u;
    const uint32_t dl_atqb = iso14b_tag_deadline_ticks(true, 0u);
    const uint32_t dl_other = iso14b_tag_deadline_ticks(false, (uint32_t)(card->proto[2] >> 4));

    bsess_t s;
    s.clk = 0;
    s.clk_us = 0;
    s.e32 = 0;
    s.irq = 0;
    s.frame_us = 0;
    s.masked = false;
    s.clk_bad = false;
    sess_restart(&s, st);
    dec_restart();

    const uint32_t t0 = tmr_us();
    uint32_t last_frame_us = t0, low_us = t0;
    bool field = true;     /* assume present: a gap from here on resets the session */
    bool low = false;      /* the pin read low at low_us and at every idle sample since */
    bool have_ans = false; /* s_ans prepared (kind != NONE), waiting for DONE; commit pending */
    bool eof_seen = false; /* the current frame reached its EOF (frames counted) */
    const uint32_t *aw = s_words;
    uint32_t an = 0;

    for (;;) {
        const uint32_t u = tmr_us();
        if (!s.masked) {
            if (u - t0 >= duration_us) {
                break;
            }
            /* Field gap = the pin low at every idle (unmasked) sample for > ISO14B_FIELD_GAP_US, measured
             * from the first low sample (masked time: frame / answer, no sampling; FeliCa §15.5). */
            if (rf_tag_rx_level()) {
                low = false;
                field = true;
            } else if (!low) {
                low = true;
                low_us = u;
            } else if (field && u - low_us > ISO14B_FIELD_GAP_US) {
                field = false;
                iso14b_picc_reset(picc);
                st->field_resets++;
                sess_restart(&s, st);
                dec_restart();
                last_frame_us = u;
                continue;
            }
            if (u - last_frame_us >= ISO14B_TAG_IDLE_RESET_MS * 1000u) {
                env_restart(&s, st);   /* re-anchor [O-S4.6] */
                dec_restart();
                last_frame_us = u;
                continue;
            }
        } else if (u - s.frame_us > ISO14B_TAG_MAX_FRAME_US) {
            /* a never-ending frame (edge stream / stuck decoder): drop it */
            if (have_ans) {
                iso14b_picc_commit(picc, &s_ans, false);
                have_ans = false;
            }
            if (!eof_seen) {
                st->frames++;
            }
            st->frame_err++;
            eof_seen = false;
            env_restart(&s, st);
            dec_restart();
            irq_unmask(&s);
            low = false;
            last_frame_us = tmr_us();
            continue;
        }

        /* now BEFORE the pop: every event older than now - lag is queued (env frame) */
        const uint32_t now = now_tick(&s, st) - s.e32;
        if (s.clk_bad || rf_tag_env_rx_overrun()) {
            if (!s.clk_bad) {
                st->rx_overrun++;
            }
            if (have_ans) {
                iso14b_picc_commit(picc, &s_ans, false);
                have_ans = false;
                st->late++;
            }
            eof_seen = false;
            if (s.clk_bad) {
                sess_restart(&s, st);
            } else {
                env_restart(&s, st);
            }
            dec_restart();
            irq_unmask(&s);
            low = false;
            continue;
        }

        uint32_t w;
        iso14b_dec_res_t r;
        bool fall = false;
        uint32_t te = 0;
        if (rf_tag_env_rx_pop(&w)) {
            iso14b_env_ev_t ev;
            iso14b_env_acc_step(&s.acc, w, &ev);
            if (ev.start) {
                te = ev.t;
            } else {
                fall = true;
                te = ev.t - ISO14B_TAG_ENV_GAP_TICKS;   /* END = fall + G_eff */
                irq_mask(&s);                           /* maybe an SOF: masked until it is resolved */
            }
            r = iso14b_tag_dec_edge(&s_dec, te, !fall);
        } else {
            r = iso14b_tag_dec_idle(&s_dec, now);
        }

        if (r == ISO14B_DEC_MORE) {
            if (s.masked && !have_ans && !eof_seen && iso14b_tag_dec_hunting(&s_dec)) {
                irq_unmask(&s);   /* noise / an SOF that did not qualify */
                low = false;
            }
            continue;
        }

        if (r == ISO14B_DEC_EOF) {
            /* bytes final (the EOF low is still on): CRC, PICC, chips; TX waits for the rise */
            st->frames++;
            eof_seen = true;
            uint32_t len = 0;
            (void)iso14b_tag_dec_result(&s_dec, &len, NULL);
            bool drop = true;
            if (len < 3u) {
                st->frame_err++;
            } else if (!iso14b_crc_ok(s_rx, len)) {
                st->crc_err++;   /* ISO: no answer to a bad CRC_B */
            } else {
                iso14b_picc_prepare(picc, s_rx, len - 2u, &s_ans);
                if (s_ans.kind == ISO14B_ANS_NONE) {
                    iso14b_picc_commit(picc, &s_ans, false);   /* O-S2.1: NONE transitions apply */
                    st->ignored++;
                } else {
                    const uint32_t al = s_ans.len;
                    const uint32_t k = al == ISO14B_ATQB_MAX ? 1u : 0u;
                    if (s_ans.kind == ISO14B_ANS_ATQB && al == 9u + 3u + k && s_an[k] != 0u &&
                        same_bytes(s_ab[k], s_ans.buf, al)) {
                        aw = ATQB_BUF(k);
                        an = s_an[k];
                    } else {
                        copy_bytes(s_txb, s_ans.buf, al);
                        iso14b_crc_append(s_txb, al);
                        aw = s_words;
                        an = iso14b_picc_chips(s_txb, al + 2u, NULL, s_words, ANS_WORDS);
                    }
                    if (an != 0u) {
                        have_ans = true;
                        drop = false;
                    } else {
                        iso14b_picc_commit(picc, &s_ans, false);   /* cannot happen: the answer fits */
                        st->late++;
                    }
                }
            }
            if (drop) {
                /* no answer: hunt for the next frame (the EOF rise is no change for a new decoder) */
                eof_seen = false;
                dec_restart();
                irq_unmask(&s);
                low = false;
                last_frame_us = tmr_us();
            }
            continue;
        }

        if (r == ISO14B_DEC_DONE) {
            /* only reached with an answer due (every other EOF restarted the decoder) */
            if (have_ans) {
                uint32_t t_rise = 0;
                (void)iso14b_tag_dec_result(&s_dec, NULL, &t_rise);
                const uint32_t tn = now_tick(&s, st) - s.e32;
                const bool atqb = s_ans.kind == ISO14B_ANS_ATQB;
                uint32_t t_tx = 0;
                rf_status_t ts = RF_TIMEOUT;
                if (!s.clk_bad && iso14b_tag_schedule(t_rise, tn, atqb ? dl_atqb : dl_other, &t_tx)) {
                    ts = rf_tag_tx_chip_at((uint16_t)(s.e32 + t_tx), aw, an);
                }
                const bool sent = ts == RF_OK;
                iso14b_picc_commit(picc, &s_ans, sent);
                have_ans = false;
                if (sent) {
                    st->answered++;
                    if (atqb) {
                        st->atqb++;
                    }
                } else {
                    st->late++;
                }
                /* own load modulation may have pushed words: restart (re-anchor) the env RX */
                if (s.clk_bad) {
                    sess_restart(&s, st);
                } else {
                    env_restart(&s, st);
                }
            }
            eof_seen = false;
            dec_restart();
            irq_unmask(&s);
            low = false;
            last_frame_us = tmr_us();
            continue;
        }

        /* ISO14B_DEC_ERR (always after an SOF) */
        if (!eof_seen) {
            st->frames++;
        }
        st->frame_err++;
        if (have_ans) {
            iso14b_picc_commit(picc, &s_ans, false);   /* EOF but no rise in time: not sent */
            have_ans = false;
        }
        eof_seen = false;
        dec_restart();
        last_frame_us = tmr_us();
        if (fall) {
            (void)iso14b_tag_dec_edge(&s_dec, te, false);   /* the ERR fall may start an SOF */
        } else {
            irq_unmask(&s);
            low = false;
        }
    }
    irq_unmask(&s);
    rf_tag_env_rx_stop();
    rf_tag_rx_stop();
    return RF_OK;
}
