// SPDX-License-Identifier: MIT
/* FeliCa tag engine (docs/m2c-felica-design.md §11; felica_tag_engine.h has the contract and
 * the as-built decisions). From "frame complete" to "TX enabled" only SRAM code runs (this file's
 * __time_critical_func functions, the rf_tag_* HAL and the RF_RAMFUNC codec), except the ONE flash
 * call felica_tag_engine_process() (felica_process may run from flash, §2.3: it runs after the
 * command end with >= 2.4 ms / the PMm budget ahead and the reader silent). NFR-4: every loop is
 * bounded (timer deadlines). NFR-5: static buffers only. The SRAM code uses no libc, no division
 * and no struct copy (tools/check_ramfunc.py proves it on the ELF).
 * M3-S8 (docs/m3-design.md §15.21, S7a-2): in the M3 app image felica_tag_engine_process() and the
 * frame path it reaches (felica_process, felica_take_events, felica_poll_tsn) run from SRAM
 * (RF_APP_RAMFUNC, same instruction bodies; only the MAC / DES / block-write callees and the libc
 * wrappers stay in flash), so the IRQ-masked hook no longer stalls on core1's XIP traffic while the
 * next frame's pause FIFO fills. Demo images: unchanged (flash, as above).
 *
 * Written fresh for rf2040 (contract §0: all radio code is new). */
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"

#include "felica_tag_engine.h"
#include "felica_card.h"
#include "felica_codec.h"
#include "rf_engine.h"
#include "hal/rf_tag.h"
#include "hal/rf_carrier.h"
#if RF2040_APP
#include "app/rf_arena.h"
#endif

#define CMD_POLLING        0x00u
/* Polling response LEN: 18, or 20 with request code 1 / 2 (system code / communication performance) */
#define POLL_RESP_MAX      20u
#define POLL_HALVES_MAX    (2u * (FELICA_PICC_PREAMBLE_BITS + 8u * (POLL_RESP_MAX + 4u)) + FELICA_PICC_TAIL_HALVES)
#define POLL_WORDS         ((POLL_HALVES_MAX + 31u) / 32u)
#define HALF_TICKS         FELICA_HALF_TICKS

_Static_assert(FELICA_HALF_TICKS == RF_TAG_FELICA_HALF_TICKS, "codec half = TX SM half (160 ticks)");
_Static_assert(RF_TAG_FELICA_LEAD_TICKS == 0u, "T_tx is the enable instant of half 0 (lead 0)");
_Static_assert(FELICA_RESP_MAX <= FELICA_PKT_MAX, "felica_process output fits a packet");
/* The other direction (s_resp holds every felica_process() output, also for a 255-byte command) is
 * felica_process's contract: LEN <= FELICA_RESP_MAX, the Echo included (felica_card.c, review fix
 * §15.5, test_felica_card). */
_Static_assert(FELICA_TAG_TX_AHEAD_TICKS < 0x8000u, "rf_tag_tx_felica_at 16-bit start");

/* SRAM (.bss / .data) */
static felica_tag_dec_t s_dec;
static felica_tag_dec_cfg_t s_cfg;            /* zero = documented defaults (RAM, not .rodata) */
static uint8_t s_cmd[FELICA_PKT_MAX];         /* decoded command (LEN..data) */
static uint8_t s_resp[FELICA_PKT_MAX];        /* includes the PN532 target callback's full capacity */
#if RF2040_APP
_Static_assert(sizeof rf_arena.tag_reply >= FELICA_PICC_WORDS_MAX * sizeof(uint32_t), "FeliCa reply must fit");
#define s_halves rf_arena.tag_reply
#else
static uint32_t s_halves[FELICA_PICC_WORDS_MAX];
#endif
/* cached Polling answer [O-S4.7] */
static uint32_t s_poll_words[POLL_WORDS];
static uint8_t s_poll_pkt[POLL_RESP_MAX];
static uint32_t s_poll_nh;
static uint8_t s_poll_len;
static bool s_poll_valid;
/* field session (felica_card.h: cleared when a field session starts) */
static felica_session_t s_sess;
static uint8_t s_events;
static uint32_t s_rng = 0x2545F491u;
static bool s_ready;
#if RF2040_APP
static felica_target_fn s_target;
static uint32_t s_rx_us;
static uint32_t s_low_us;
static bool s_low, s_field;
static bool s_fast;
static bool s_dec_fast;
#else
#define s_fast false
#define s_dec_fast false
#endif

/* Session state shared by the run loop and the frame handler. */
typedef struct {
    uint32_t T;              /* absolute tick of the last summed pause word */
    uint32_t clk;            /* 32-bit counter-domain clock (rf_tag_now32 state) */
    uint32_t clk_us;         /* timer at the last clock read */
    uint32_t ignore_until;   /* self-reception guard end (tick) */
    uint32_t irq;            /* saved IRQ state while masked */
    bool     ignoring;
    bool     masked;
    bool     clk_bad;        /* gap > FELICA_TAG_CLOCK_MAX_US: restart the session */
} fsess_t;

/* A PN532 host can take several receive slices to return a reply. Keep
 * the pause FIFO, accumulated intervals and timer running until release. */
static fsess_t s_radio;
#if RF2040_APP
static bool s_listening;
static uint32_t s_last_frame_us;
#endif

#define FEL_INLINE static inline __attribute__((always_inline))

FEL_INLINE uint32_t tmr_us(void)
{
    return timer_hw->timerawl;
}

FEL_INLINE void irq_mask(fsess_t *s)
{
    if (!s->masked) {
        s->irq = save_and_disable_interrupts();
        s->masked = true;
    }
}

FEL_INLINE void irq_unmask(fsess_t *s)
{
    if (s->masked) {
        s->masked = false;
        restore_interrupts(s->irq);
    }
}

/* Current pause-domain tick [D-S4.2, header]. The timer and the counter are read back to back with
 * IRQs masked, so the timer tells how old the previous read is. */
FEL_INLINE uint32_t now_tick(fsess_t *s, felica_tag_stats_t *st)
{
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t u = tmr_us();
    const uint32_t el = u - s->clk_us;
    if (el <= FELICA_TAG_CLOCK_STALE_US) {
        (void)rf_tag_now32(&s->clk);
    } else {
        const uint16_t c16 = rf_tag_now16();
        if (el > FELICA_TAG_CLOCK_MAX_US) {
            s->clk_bad = true;
        }
        const uint32_t est = s->clk + ((el * FELICA_TAG_TICKS_PER_US_Q8) >> 8);
        s->clk = est + (uint32_t)(int32_t)(int16_t)(uint16_t)(c16 - (uint16_t)est);
        st->clock_catchups++;
    }
    restore_interrupts(irq);
    s->clk_us = u;
    return s->clk - (uint32_t)RF_TAG_TB_OFFSET;   /* the counter reads T + OFFSET at tick T */
}

/* The timer and the counter are read back to back with IRQs masked, in now_tick()'s order (D-S4.2):
 * an IRQ between them (this runs from the idle loop with IRQs on) would leave clk_us late, and the
 * next now_tick() would unwrap a counter that moved >= 65536 ticks (review fix, §15.5). */
FEL_INLINE void sess_restart(fsess_t *s)
{
    const uint32_t irq = save_and_disable_interrupts();
    rf_tag_rx_start();   /* pause SM + time base restarted: T = 0 */
    s->T = 0;
    s->clk_us = tmr_us();
    s->clk = rf_tag_now16();
    restore_interrupts(irq);
    s->ignoring = false;
    s->clk_bad = false;
}

FEL_INLINE bool same_bytes(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        if (a[i] != b[i]) {
            return false;
        }
    }
    return true;
}

/* Byte copy for SRAM code: the empty asm keeps GCC from turning the loop into a memcpy() call
 * (flash / ROM wrapper; check_ramfunc caught exactly that). */
FEL_INLINE void copy_bytes(uint8_t *d, const uint8_t *a, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        d[i] = a[i];
        __asm__ volatile("" ::: "memory");
    }
}

/* ---------------- flash ---------------- */

bool felica_tag_engine_init(void)
{
    if (s_ready) {
        return true;
    }
    s_ready = rf_engine_init() && rf_tag_init() && rf_tag_felica_init();
    return s_ready;
}

/* M3-S1 (docs/m3-design.md §3.6): the personality switch gives PIO1 SM2 back. Flash. */
bool felica_tag_engine_deinit(void)
{
    if (!s_ready) {
        return false;
    }
    s_ready = false;
#if RF2040_APP
    felica_tag_engine_target(NULL);
#endif
    if (rf_tag_sm2_owner() == RF_TAG_SM2_FELICA) {
        rf_tag_sm2_release();
    }
    return true;
}

uint8_t felica_tag_engine_take_events(void)
{
    const uint8_t e = s_events;
    s_events = 0;
    return e;
}

void felica_tag_engine_session_reset(void)
{
    s_sess.state = 0;
}

uint8_t __attribute__((noinline)) RF_APP_RAMFUNC(felica_tag_engine_process)(const uint8_t *cmd, uint8_t *resp, uint8_t *tsn)
{
#if RF2040_APP
    if (s_target) {
        s_rx_us = tmr_us();
        *tsn = felica_poll_tsn(cmd);
        /* The callback can also schedule a delayed host answer. Select
         * the outgoing clock on a Polling answer and hold it through
         * subsequent packets, even if an unrelated frame is ignored. */
        const uint8_t len = s_target(cmd, resp, s_dec_fast);
        if (len && s_fast != s_dec_fast) {
            s_fast = s_dec_fast;
            rf_tag_felica_rate(s_fast);
        }
        return len;
    }
#endif
    const uint8_t n = felica_process(cmd, resp, &s_sess);
    const uint8_t ev = felica_take_events();
    s_events |= ev;
    if (ev & FELICA_EV_IDENTITY_CHANGED) {
        s_poll_valid = false;   /* IDm / PMm / system code changed: rebuild the Polling answer */
    }
    *tsn = felica_poll_tsn(cmd);
    return n;
}

/* ---------------- SRAM ---------------- */

#if RF2040_APP
void felica_tag_engine_target(felica_target_fn target)
{
    if (s_listening) rf_tag_rx_stop();
    s_listening = false;
    s_target = target;
    s_low = false;
    s_field = true;
    if (s_fast) rf_tag_felica_rate(false);
    s_fast = s_dec_fast = false;
}

/* Delayed host replies don't go through the Polling slot scheduler.
 * Wait out any remaining turnaround time on the running clock,
 * then reuse the tag codec and the FeliCa TX state machine. */
rf_status_t __time_critical_func(felica_tag_engine_send)(const uint8_t *pkt, uint16_t n)
{
    if (!s_ready || !s_target || !s_listening || !pkt || n < 2u || n != pkt[0]) return RF_PARAM;
    const uint32_t nh = felica_picc_halves(pkt, FELICA_PICC_PREAMBLE_BITS, s_halves, FELICA_PICC_WORDS_MAX);
    if (!nh) return RF_PARAM;
    const uint32_t turn_us = (FELICA_TAG_MIN_TURN_NFC * 1000u + RF_FC_KHZ - 1u) / RF_FC_KHZ;
    while (tmr_us() - s_rx_us <= turn_us) {}
    const uint32_t irq = save_and_disable_interrupts();
    felica_tag_stats_t tmp;
    tmp.clock_catchups = 0;
    const uint32_t start = now_tick(&s_radio, &tmp) + FELICA_TAG_TX_AHEAD_TICKS;
    if (s_radio.clk_bad || rf_tag_rx_overrun()) {
        restore_interrupts(irq);
        return RF_TIMEOUT;
    }
    const rf_status_t rc = rf_tag_tx_felica_at((uint16_t)(start + RF_TAG_TB_OFFSET), s_halves, nh);
    s_radio.T += rf_tag_rx_take_skipped();
    s_radio.ignore_until = start + nh * (HALF_TICKS >> s_fast) + RF_TAG_TX_GUARD_TICKS;
    s_radio.ignoring = true;
    s_low = false;
    restore_interrupts(irq);
    return rc;
}
#endif

/* Answer the decoded command s_cmd whose last CRC bit ended at t_end (IRQs masked).
 * On abandonment return true with s->T at the next frame's first edge. */
static bool __time_critical_func(fel_answer)(fsess_t *s, felica_tag_stats_t *st, uint32_t t_end)
{
    uint8_t tsn = 0;
    const uint8_t rl = felica_tag_engine_process(s_cmd, s_resp, &tsn);
    if (rl == 0u) {
        return false;   /* no response (wrong system code, unsupported command, ...) */
    }
    const bool poll = s_cmd[1] == CMD_POLLING;
    const uint32_t *words;
    uint32_t nh;
    if (poll && rl <= POLL_RESP_MAX) {
        if (s_poll_valid && s_poll_len == rl && same_bytes(s_poll_pkt, s_resp, rl)) {
            st->polls++;
        } else {
            copy_bytes(s_poll_pkt, s_resp, rl);
            s_poll_len = rl;
            s_poll_nh = felica_picc_halves(s_resp, FELICA_PICC_PREAMBLE_BITS, s_poll_words, POLL_WORDS);
            s_poll_valid = s_poll_nh != 0u;
        }
        words = s_poll_words;
        nh = s_poll_nh;
    } else {
        nh = felica_picc_halves(s_resp, FELICA_PICC_PREAMBLE_BITS, s_halves, FELICA_PICC_WORDS_MAX);
        words = s_halves;
    }
    if (nh == 0u) {
        st->late++;   /* cannot happen: the response fits (FELICA_RESP_MAX) */
        return false;
    }

    uint32_t now = now_tick(s, st);
    const uint32_t t_tx = poll ? felica_tag_poll_tick(t_end, felica_tag_slot_pick(tsn, &s_rng))
                               : felica_tag_turn_tick(t_end, now);
    if (s->clk_bad || (int32_t)(t_tx - now) > (int32_t)FELICA_TAG_MAX_AHEAD_TICKS) {
        st->late++;   /* clock confusion: never wait that long */
        if (s->clk_bad) {
            sess_restart(s);
        }
        return false;
    }

    /* ---- slot wait: IRQs on while far, any pause abandons ---- */
    const uint32_t w0 = tmr_us();
    bool waited = false;
    int32_t ahead;
    for (;;) {
        uint32_t w;
        if (rf_tag_rx_pop(&w)) {
            s->T += rf_tag_interval_ticks(w);
            st->abandoned++;
            /* On the first pop after encoding a Polling reply, seven more
             * preamble words can already be queued at r10. A pending timer
             * IRQ (~33 us) would overflow the FIFO. Once we've seen it empty,
             * release the old TX guard so it can't add to the next frame's. */
            if (waited) {
                irq_unmask(s);
            }
            return true;
        }
        waited = true;
        if (rf_tag_rx_overrun()) {
            irq_mask(s);
            st->rx_overrun++;
            st->late++;
            sess_restart(s);
            return false;
        }
        now = now_tick(s, st);
        if (s->clk_bad) {
            irq_mask(s);
            st->late++;
            sess_restart(s);
            return false;
        }
        ahead = (int32_t)(t_tx - now);
        if (ahead <= (int32_t)FELICA_IRQ_GUARD_TICKS) {
            irq_mask(s);
        } else {
            irq_unmask(s);
        }
        if (ahead <= (int32_t)FELICA_TAG_TX_AHEAD_TICKS) {
            break;
        }
        if (tmr_us() - w0 > FELICA_TAG_MAX_WAIT_US) {
            irq_mask(s);
            st->late++;
            return false;
        }
    }
    irq_mask(s);   /* (already: ahead <= TX_AHEAD < GUARD) */
    /* Re-read now with IRQs masked: the loop's last read came before the mask, so an IRQ (or two back
     * to back) between that read and the mask could leave a stale `ahead` (final review nit, §15.5). */
    now = now_tick(s, st);
    if (s->clk_bad) {
        st->late++;
        sess_restart(s);
        return false;
    }
    ahead = (int32_t)(t_tx - now);
    /* Already past T_tx: late here, on the 32-bit clock. The HAL's own check is 16-bit, so a start
     * 32769..65535 ticks past would look ahead to it and go out one counter wrap (0.97 ms) late
     * (review fix, §15.5). */
    if (ahead < -1) {
        st->late++;
        return false;
    }

    /* ---- TX: half 0 at counter value T_tx + OFFSET; late check (> 1 tick) inside ---- */
    const rf_status_t ts = rf_tag_tx_felica_at((uint16_t)(t_tx + (uint32_t)RF_TAG_TB_OFFSET), words, nh);
    s->T += rf_tag_rx_take_skipped();   /* own load-modulation dips: summed, ignored */
    if (ts == RF_OK) {
        st->answered++;
    } else {
        st->late++;
    }
    s->ignore_until = t_tx + nh * (HALF_TICKS >> s_fast) + RF_TAG_TX_GUARD_TICKS;
    s->ignoring = true;
    return false;
}

/* Collect and decode frames starting with the edge at s->T (IRQs masked by the caller), answer
 * them. Returns true with s->T at the first edge of a new frame, false when the engine
 * is back to idle (hunt quiet, frame answered or not, bound, restart). */
static bool __time_critical_func(fel_frame)(fsess_t *s, felica_tag_stats_t *st)
{
    uint32_t t = s->T;
    uint32_t c0 = tmr_us();
#if RF2040_APP
    uint32_t prev = t;
    s_dec_fast = false;
#endif
    felica_tag_dec_start(&s_dec, &s_cfg, s_cmd, FELICA_PKT_MAX);
    bool have = true;   /* edge t not yet fed */
    for (;;) {
        felica_dec_res_t r;
        bool edge = false;
        if (have) {
            have = false;
            edge = true;
#if RF2040_APP
            /* Detect the rate from the preamble. With a single edge
             * in the hunt there is no symbol history yet. Normalize
             * 424 timestamps to the existing 212 decoder's tick scale. */
            if (s_target && s_dec.zeros == 1u) {
                const uint32_t delta = t - prev;
                s_dec_fast = delta >= HALF_TICKS - FELICA_TAG_RX_TOL_TICKS / 2u &&
                             delta <= HALF_TICKS + FELICA_TAG_RX_TOL_TICKS / 2u;
                s_dec.t_first = s_dec.t_prev = prev << s_dec_fast;
            }
            prev = t;
#endif
            r = felica_tag_dec_step(&s_dec, t << s_dec_fast);
        } else {
            /* now BEFORE the pop: every edge older than now - push latency is queued [O-S4.5] */
            const uint32_t now = now_tick(s, st);
            uint32_t w;
            if (rf_tag_rx_pop(&w)) {
                s->T += rf_tag_interval_ticks(w);
                t = s->T;
                have = true;
                continue;
            }
            if (rf_tag_rx_overrun()) {
                st->rx_overrun++;
                sess_restart(s);
                return false;
            }
            if (s->clk_bad) {
                sess_restart(s);
                return false;
            }
            r = felica_tag_dec_idle(&s_dec, (now - RF_TAG_PUSH_LATENCY_TICKS) << s_dec_fast);
            if (r == FELICA_DEC_MORE && s_dec.zeros == 0u) {
                return false;   /* the hunt went quiet: noise / no frame (IRQs back on) */
            }
        }
        if (r == FELICA_DEC_MORE) {
            if (tmr_us() - c0 > FELICA_TAG_MAX_FRAME_US) {
                return false;   /* never-ending edge stream */
            }
            continue;
        }

        /* DONE or ERR */
        uint32_t len = 0, t_end = 0;
        const rf_status_t ds = felica_tag_dec_result(&s_dec, &len, &t_end);
        if (s_dec_fast) t_end = t + (uint32_t)((int32_t)(t_end - (t << 1)) / 2);
        /* O-S1.9: an edge at/after the frame end (or an ERR edge) was not consumed */
        const bool refeed = edge && (r == FELICA_DEC_ERR ||
                                     (int32_t)(t - t_end) >= -(int32_t)((HALF_TICKS >> s_dec_fast) / 2u));
        st->frames++;
        if (ds == RF_CRCERR) {
            st->crc_err++;
        } else if (ds != RF_OK) {
            st->frame_err++;
        }
        if (ds == RF_OK) {
            if (!refeed) {
                return fel_answer(s, st, t_end);
            }
            st->abandoned++;   /* the reader is sending again right at the frame end */
        }
        felica_tag_dec_start(&s_dec, &s_cfg, s_cmd, FELICA_PKT_MAX);
        c0 = tmr_us();
        have = refeed;
    }
}

rf_status_t __time_critical_func(felica_tag_engine_run)(uint32_t duration_us, felica_tag_stats_t *st)
{
    felica_tag_stats_t dummy;
    if (st == NULL) {
        st = &dummy;
    }
    st->frames = 0;
    st->crc_err = 0;
    st->frame_err = 0;
    st->answered = 0;
    st->late = 0;
    st->abandoned = 0;
    st->rx_overrun = 0;
    st->polls = 0;
    st->field_resets = 0;
    st->clock_catchups = 0;
    if (!s_ready) {
        return RF_PARAM;
    }

    /* A tag never drives the field; the coil loop closes only through the carrier pads, which
     * rf_field_off() forces low (driven), so the tank resonates. SRAM function. */
    fsess_t *const s = &s_radio;
#if RF2040_APP
    if (!s_listening)
#endif
    {
        rf_field_off();
        s->masked = false;
        sess_restart(s);
#if RF2040_APP
        s_listening = s_target != NULL;
        s_last_frame_us = tmr_us();
#endif
    }
    const uint32_t t0 = tmr_us();
    uint32_t last_frame_us = t0, low_us = t0;
    bool field = true;   /* assume present: a gap from here on resets the session */
    bool low = false;    /* the pin read low at low_us and at every idle sample since (no word) */
#if RF2040_APP
    /* PN532 slices are shorter than FELICA_FIELD_GAP_US. Carry only an
     * unbroken low interval across them, never across a frame or TX. */
    if (s_target) {
        last_frame_us = s_last_frame_us;
        low = s_low;
        field = s_field;
        low_us = s_low_us;
    }
#endif

    /* Idle: IRQs enabled. Bounded by duration_us (+ one frame and its answer). */
    for (;;) {
        const uint32_t u = tmr_us();
        if (u - t0 >= duration_us) {
            break;
        }
        (void)now_tick(s, st);   /* keep the 32-bit clock fresh */
        if (s->clk_bad || rf_tag_rx_overrun()) {
            if (!s->clk_bad) {
                st->rx_overrun++;
            }
            sess_restart(s);
            continue;
        }
        /* Field gap = the pin low at every idle sample for > FELICA_FIELD_GAP_US. The span is measured
         * from the first low sample, not from the last high one: time spent in fel_frame() (frame +
         * slot wait + TX, up to ~35 ms, IRQs masked, no sampling) or in an IRQ is not "no field", and
         * a single low sample right after our own TX (comparator ring-down) is not a gap (review
         * fix, §15.5). */
        if (rf_tag_rx_level()) {
            low = false;
            field = true;
        } else if (!low) {
            low = true;
            low_us = u;
        } else if (field && u - low_us > FELICA_FIELD_GAP_US) {
            /* field gone: a new field session starts with the next field (MAC state cleared) */
            field = false;
            s_sess.state = 0;
            st->field_resets++;
            sess_restart(s);
            last_frame_us = u;
            continue;
        }
        if (u - last_frame_us >= FELICA_TAG_IDLE_RESET_MS * 1000u) {
            sess_restart(s);   /* time base only (pause meter count wrap) */
            last_frame_us = u;
            continue;
        }
        uint32_t w;
        if (!rf_tag_rx_pop(&w)) {
            continue;
        }
        s->T += rf_tag_interval_ticks(w);
        if (s->ignoring) {
            if ((int32_t)(s->T - s->ignore_until) <= 0) {
                continue;   /* self-reception tail of our answer */
            }
            s->ignoring = false;
        }
        /* A pending edge from fel_answer resumes here, preserving the mask
         * if it arrived while the answer was being prepared. */
        do {
            irq_mask(s);
            if (!fel_frame(s, st)) {
                break;
            }
        } while (tmr_us() - t0 < duration_us);
        irq_unmask(s);
        last_frame_us = tmr_us();
        low = false;
    }
#if RF2040_APP
    if (s_target) {
        s_field = field;
        s_low = low;
        s_low_us = low_us;
        s_last_frame_us = last_frame_us;
        return RF_OK;
    }
#endif
    rf_tag_rx_stop();
    return RF_OK;
}
