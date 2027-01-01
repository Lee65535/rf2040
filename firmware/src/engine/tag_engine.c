// SPDX-License-Identifier: MIT
/* Tag engine (docs/m2a-design.md §2, §9; rf_tag_engine.h has the contract).
 * FR-14A-2, BEH-EMU-2, FR-ARCH-2: from "frame complete" to "TX enabled"
 * only SRAM code runs (this file's __time_critical_func functions, the
 * rf_tag_* HAL and the RF_RAMFUNC pure modules); NFR-4: every loop is
 * bounded (pause count, timer deadlines). NFR-5: static buffers only.
 *
 * n = 9 budget (fixed_n answers: ATQA, anticollision, SAK): silence is
 * detected at T_last + 288/fc + push latency (4.8/fc); the TX SM must be
 * enabled at T_last + (t1 + 1172 or 1236)/fc - 3/fc (t1 = 28..40.5/fc
 * pause width), i.e. (t1 + 1172|1236 - 3 - 288 - 4.8) * RF_SYS_PER_FC =
 * ~900..980/fc later: 22.5k..24.5k clk_sys at 25x (339 MHz), only
 * 8.97k..9.79k at 10x (135.6 MHz). The fixed-n path therefore does almost
 * nothing after the silence (docs/clk-ratio-design.md §3):
 *   - the frame is decoded WHILE it arrives: rf_tag14a_dec_step() per
 *     popped pause, right after its end probe (idle time: the next word
 *     comes >= 128/fc + push latency after the fall, the probe returns
 *     <= ~79/fc after it, leaving >= ~48/fc = 480 clk_sys at 10x for a
 *     ~110 clk_sys step); after the silence only rf_tag14a_dec_finish();
 *   - iso14a_picc_prepare_fast() answers every fixed-n frame (REQA/WUPA,
 *     anticollision incl. bit-oriented, SELECT) by word compares with
 *     PRECOMPUTED Manchester halves: no CRC, framing or encoding;
 *   - rf_tag14a_answer_tick, rf_tag_tx_at (FIFO preload + late check).
 * Measured on the M0+ cycle simulation of the real ELF: silence -> TX
 * enable a few hundred clk_sys for every fixed-n frame, both ratios (the
 * figures are in the slice report; tools/m0sim checks them). Generic
 * answers (personality, MF1) take the old path (iso14a_picc_prepare +
 * iso14a_manchester_halves) and a later n when needed (not fixed-n).
 *
 * Commit after TX: iso14a_picc_commit(picc, ts == RF_OK) applies the
 * prepared answer's state change (READY, level++, ACTIVE + on_select) only
 * when rf_tag_tx_at() sent it; a late answer leaves the PICC unchanged.
 *
 * Pause ends (m2a-design §2.2): after every pause word popped while a frame
 * is collected, rf_tag_rx_pause_end() waits for that pause's qualified
 * rise (it is in progress: the word arrives ~18 ticks after the fall; a
 * rise followed by a dip within RF_TAG_PAUSE_END_QUAL_TICKS is a spike and
 * rejected) and the rf_tag_pw_* tracker keeps the merged pause's end (a
 * split re-report voids an end at or before it); the answer is timed from
 * the measured end of the LAST pause. The probes cost no budget: the last
 * one returns ~30/fc after that pause's rise (<= ~T_last + 79/fc) or at its
 * bound (stuck low: SPIN_MAX x ~7 clk_sys = 10.6 us; chatter: the TMAX
 * wall-clock bound, 94/fc + one round), before silence detection
 * (T_last + 288/fc = 21 us) at both ratios: RF_TAG_PAUSE_END_SPIN_MAX
 * scales with the clock.
 *
 * Clean-room: fresh implementation. */
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "hardware/structs/timer.h"

#include "rf_tag_engine.h"
#include "rf_engine.h"
#include "hal/rf_tag.h"
#include "hal/rf_carrier.h"

/* RF_TAG_PUSH_LATENCY_TICKS, RF_TAG_NOW_VALID_US: rf_tag_engine.h. */
#define SILENCE_TICKS      (RF_TAG14A_EOF_SILENCE_NFC * RF_TAG_TICKS_PER_FC)
#define EOF_TICKS          (SILENCE_TICKS + RF_TAG_PUSH_LATENCY_TICKS)

#define HALF_WORDS ((2u * (ISO14A_PICC_RESP_MAX_BITS + 2u) + 31u) / 32u)

_Static_assert(EOF_TICKS < 0x8000u, "16-bit silence measurement");
_Static_assert(RF_TAG_TX_MAX_AHEAD_TICKS < 0x8000u, "rf_tag_tx_at 16-bit start");

/* SRAM (.bss) */
static uint32_t s_rxw[(ISO14A_PICC_RESP_MAX_BITS + 31u) / 32u];   /* decoded framed bits (words) */
static rf_tag14a_dec_t s_dec;                                 /* streaming decoder */
static iso14a_picc_resp_t s_resp;
static uint32_t s_halves[HALF_WORDS];                         /* Manchester half-bits */
static rf_tag14a_cfg_t s_cfg;                                 /* zero = documented defaults
                                                                 (RAM, not flash .rodata) */
static bool s_ready;

#define MERGE_TICKS (RF_TAG14A_MERGE_NFC * RF_TAG_TICKS_PER_FC)   /* s_cfg.merge_ticks = 0 */

/* Session state shared by the run loop and the frame handler. */
typedef struct {
    uint32_t t;              /* absolute tick of the last summed pause word */
    uint32_t ignore_until;   /* self-reception guard end (tick) */
    bool     ignoring;
} tag_sess_t;

static tag_sess_t s_radio;
#if RF2040_APP
static bool s_target, s_listening, s_have_fdt;
static uint32_t s_min_tx, s_eof_tick, s_eof_us, s_last_us;

void rf_tag_engine_target(bool enabled)
{
    if (s_listening) rf_tag_rx_stop();
    s_listening = s_have_fdt = false;
    s_target = enabled;
}
#endif

bool rf_tag_engine_init(void)
{
    if (s_ready) {
        return true;
    }
    s_ready = rf_engine_init() && rf_tag_init();
    return s_ready;
}

static inline __attribute__((always_inline)) uint32_t tmr_us(void)
{
    return timer_hw->timerawl;
}

/* A pause report at tick t was just popped: track it and measure its end
 * (see the header comment). */
static inline __attribute__((always_inline)) void pause_seen(rf_tag_pw_t *pw, uint32_t t)
{
    rf_tag_pw_pause(pw, t, MERGE_TICKS);
    /* Sentinel = the report tick itself: every probe result lies after the
     * pop (> t + 18 ticks) and within RF_TAG_PAUSE_END_TMAX_TICKS of it, so
     * a value still equal to it after a false return means "not written".
     * A false return WITH *end16 written is the probe's flagged end
     * (RF_TAG_PE_OK_LATE, src/hal/rf_tag_pe.h; tag.c returns true only
     * for RF_TAG_PE_OK). */
    const uint16_t sent16 = (uint16_t)(t + RF_TAG_TB_OFFSET);
    uint16_t e16 = sent16;
    if (rf_tag_rx_pause_end(&e16)) {
        rf_tag_pw_end(pw, t + (uint16_t)(e16 - sent16));
    } else if (e16 != sent16) {
        rf_tag_pw_end_flagged(pw, t + (uint16_t)(e16 - sent16));
    }
}

static inline __attribute__((always_inline)) void sess_restart(tag_sess_t *s)
{
#if RF2040_APP
    s_have_fdt = false;
#endif
    rf_tag_rx_start();
    s->t = 0;
    s->ignoring = false;
}

/* A pause of the frame at tick T (after its end probe): decode it now. */
static inline __attribute__((always_inline)) void frame_pause(uint32_t *n, bool *drop, uint32_t T)
{
    if (*n < RF_TAG_MAX_PAUSES) {
        (*n)++;
        rf_tag14a_dec_step(&s_dec, T);
    } else {
        *drop = true;   /* keep summing, frame is lost */
    }
}

/* Collect, decode and answer one frame whose first pause is s->t. IRQs
 * are masked by the caller. */
static void __time_critical_func(tag_frame)(iso14a_picc_t *picc, rf_tag_stats_t *st,
                                            tag_sess_t *s)
{
    uint32_t T = s->t;
    uint32_t n = 1;
    bool drop = false;
    uint32_t t_last = T;
    const uint32_t c0 = tmr_us();
    rf_tag_pw_t pw;
    rf_tag_pw_reset(&pw);
    pause_seen(&pw, T);   /* popped by the idle loop just before */
    /* zeroes s_rxw: in the slack after the SOF's probe (next word >= 128/fc) */
    rf_tag14a_dec_start(&s_dec, &s_cfg, s_rxw, ISO14A_PICC_RESP_MAX_BITS, T);

    /* ---- collect (and decode) until 288/fc of silence ---- */
    for (;;) {
        uint32_t w;
        if (rf_tag_rx_pop(&w)) {
            T += rf_tag_interval_ticks(w);
            t_last = T;
            pause_seen(&pw, T);
            frame_pause(&n, &drop, T);
            continue;
        }
        if (rf_tag_rx_overrun()) {
            st->overruns++;
            sess_restart(s);
            return;
        }
        const uint16_t since = (uint16_t)(rf_tag_now16() - (uint16_t)(t_last + RF_TAG_TB_OFFSET));
        if (since >= EOF_TICKS) {
            /* A word pushed between the empty pop and the counter read? */
            if (rf_tag_rx_pop(&w)) {
                T += rf_tag_interval_ticks(w);
                if ((uint32_t)(T - t_last) < SILENCE_TICKS) {
                    t_last = T;
                    pause_seen(&pw, T);
                    frame_pause(&n, &drop, T);
                    continue;
                }
                /* else: after the silence, cannot belong to this frame;
                 * summed and ignored */
            }
            break;
        }
        if (tmr_us() - c0 > RF_TAG_MAX_FRAME_US) {
            drop = true;   /* never-ending pause stream (noise) */
            break;
        }
    }
    s->t = T;
    const uint32_t eof_us = tmr_us();

    /* ---- decode (finish) + PICC ---- */
    rf_tag14a_info_t info;
    rf_status_t ds;
    if (drop) {
        ds = RF_OVERFLOW;
        info.nbits = 0;
        info.last_pause_tick = t_last;
        info.last_bit_one = false;
    } else {
        ds = rf_tag14a_dec_finish(&s_dec, &info);
        if (ds == RF_NORESP) {
            return;   /* lone pause / SOF only: noise, not a frame */
        }
    }
    st->frames++;
    if (ds != RF_OK) {
        st->rx_errors++;
    }
#if RF2040_APP
    if (s_target && ds == RF_OK) {
        /* Save the phase, not just the approximate end-of-frame time.
         * A host reply can follow after many wraps of the PWM counter. */
        s_min_tx = info.last_pause_tick + rf_tag_pw_width(&pw, info.last_pause_tick, NULL) +
                   iso14a_fdt_nfc(9u, info.last_bit_one) * RF_TAG_TICKS_PER_FC;
        s_eof_us = tmr_us();
        s_eof_tick = t_last + (uint16_t)(rf_tag_now16() - (uint16_t)(t_last + RF_TAG_TB_OFFSET));
        s_have_fdt = true;
    }
#endif
    const uint32_t *halves;
    uint32_t nh;
    if (ds == RF_OK && iso14a_picc_prepare_fast(picc, s_rxw, info.nbits, &s_resp)) {
        /* fixed-n answer from precomputed halves */
        st->fast++;
        halves = s_resp.halves;
        nh = s_resp.nhalves;
    } else {
        iso14a_picc_prepare(picc, (const uint8_t *)s_rxw, ds == RF_OK ? info.nbits : 0u, ds,
                            &s_resp);
        if (s_resp.nbits == 0u) {
            iso14a_picc_commit(picc, false);   /* nothing pending; keeps the pairing */
            return;
        }
        /* ---- encode ---- */
        nh = iso14a_manchester_halves(s_resp.bits, s_resp.nbits, s_halves, HALF_WORDS);
        halves = s_halves;
        if (nh == 0u) {
            iso14a_picc_commit(picc, false);
            st->late++;   /* cannot happen: resp bits <= ISO14A_PICC_RESP_MAX_BITS */
            return;
        }
    }

    /* ---- schedule ---- */
    if (tmr_us() - eof_us > RF_TAG_NOW_VALID_US) {
        iso14a_picc_commit(picc, false);
        st->late++;   /* 16-bit time base no longer unambiguous */
        return;
    }
    const uint32_t now = t_last +
        (uint16_t)(rf_tag_now16() - (uint16_t)(t_last + RF_TAG_TB_OFFSET));
    uint32_t wkind;
    const uint32_t width = rf_tag_pw_width(&pw, info.last_pause_tick, &wkind);
    if (wkind == RF_TAG_PW_BORROWED) {
        st->width_borrowed++;
    } else if (wkind == RF_TAG_PW_NOMINAL) {
        st->width_nominal++;
    } else if (wkind == RF_TAG_PW_FLAGGED) {
        st->width_flagged++;
    }
    uint32_t t_tx;
    if (!rf_tag14a_answer_tick(info.last_pause_tick, width, info.last_bit_one, s_resp.fdt_n,
                               s_resp.fixed_n, now, RF_TAG_TX_LEAD_TICKS, &t_tx, NULL)) {
        iso14a_picc_commit(picc, false);   /* not sent: no state change */
        st->late++;
        return;
    }
    const rf_status_t ts = rf_tag_tx_at((uint16_t)(t_tx + RF_TAG_TB_OFFSET), halves, nh);
    /* after TX (on_select may run here): only an answer that went out
     * changes the PICC state */
    iso14a_picc_commit(picc, ts == RF_OK);
    s->t += rf_tag_rx_take_skipped();   /* pauses drained during TX: summed, ignored */
    if (ts == RF_OK) {
        st->answered++;
    } else {
        st->late++;
    }
    s->ignore_until = t_tx + nh * RF_TAG_HALF_TICKS + RF_TAG_TX_GUARD_TICKS;
    s->ignoring = true;
}

rf_status_t __time_critical_func(rf_tag_engine_run)(iso14a_picc_t *picc, uint32_t duration_us,
                                                    rf_tag_stats_t *st)
{
    rf_tag_stats_t dummy;
    if (st == NULL) {
        st = &dummy;
    }
    st->frames = 0;
    st->answered = 0;
    st->rx_errors = 0;
    st->late = 0;
    st->overruns = 0;
    st->width_borrowed = 0;
    st->width_nominal = 0;
    st->fast = 0;
    st->width_flagged = 0;
    if (picc == NULL || !s_ready) {
        return RF_PARAM;
    }

    /* A tag never drives the field; on shield Rev A5 the coil loop closes
     * only through CARR_A/CARR_B, which rf_field_off() forces low (driven), so
     * the tank resonates (m2a-design, hardware notes). SRAM function. */
    tag_sess_t *const s = &s_radio;
#if RF2040_APP
    if (!s_listening)
#endif
    {
        rf_field_off();
        sess_restart(s);
#if RF2040_APP
        s_listening = s_target;
        s_last_us = tmr_us();
#endif
    }
    const uint32_t t0 = tmr_us();
    uint32_t last_us = t0;
#if RF2040_APP
    if (s_listening) last_us = s_last_us;
#endif
    const uint32_t idle_us = RF_TAG_IDLE_RESET_MS * 1000u;

    /* Idle: IRQs enabled. Bounded by duration_us (+ one frame). */
    for (;;) {
        const uint32_t now_us = tmr_us();
        if (now_us - t0 >= duration_us) {
            break;
        }
        if (rf_tag_rx_overrun()) {
            st->overruns++;
            sess_restart(s);
            continue;
        }
        if (now_us - last_us >= idle_us) {
            /* No frame for a while: field probably gone (no field detect
             * yet). PICC -> IDLE; restart the session so the pause
             * meter's 2^32-count wrap (127 s) can never skew the time base. */
            iso14a_picc_reset(picc);
            sess_restart(s);
            last_us = now_us;
            continue;
        }
        uint32_t w;
        if (!rf_tag_rx_pop(&w)) {
            continue;
        }
        s->t += rf_tag_interval_ticks(w);
        if (s->ignoring) {
            if ((int32_t)(s->t - s->ignore_until) <= 0) {
                continue;   /* self-reception tail of our answer */
            }
            s->ignoring = false;
        }
        /* First pause of a frame: IRQs masked until its answer is out. */
        const uint32_t irq = save_and_disable_interrupts();
        tag_frame(picc, st, s);
        restore_interrupts(irq);
        last_us = tmr_us();
    }
#if RF2040_APP
    if (s_listening) {
        s_last_us = last_us;
        return RF_OK;
    }
#endif
    rf_tag_rx_stop();
    return RF_OK;
}

#if RF2040_APP
/* Recover the PWM epoch from the timer and snap the start to the next
 * legal FDT slot. 67 + 205/256 ticks/us is within 800 ticks at 1 s.
 * Keep the exact low 16 bits from the running PWM, never the estimate. */
static inline __attribute__((always_inline)) bool delayed_tick(uint32_t *start)
{
    const uint32_t age = tmr_us() - s_eof_us;
    if (age > 1000000u || !s_have_fdt || rf_tag_rx_overrun()) return false;
    const uint32_t est = s_eof_tick + age * 67u + ((age * 205u) >> 8);
    const uint16_t low = (uint16_t)(rf_tag_now16() - RF_TAG_TB_OFFSET);
    const uint32_t now = est + (int16_t)(low - (uint16_t)est);
    const uint32_t period = 128u * RF_TAG_TICKS_PER_FC;
    const uint32_t earliest = now + RF_TAG_TX_LEAD_TICKS + RF_TAG_TX_MIN_AHEAD_TICKS + 2u * period;
    uint32_t t = s_min_tx;
    /* Bounded whole-period advances without division on the M0+. */
    if ((int32_t)(earliest - t) > 0) {
        for (uint32_t step = period << 16; step >= period; step >>= 1)
            if (earliest - t >= step) t += step;
        if (t != earliest) t += period;
    }
    *start = t;
    return true;
}

rf_status_t __time_critical_func(rf_tag_engine_send)(const uint8_t *data, uint16_t n,
                                                   bool crc, uint8_t last_bits)
{
    if (!s_ready || !data || !n || n > ISO14A_PICC_MAX_BYTES - (crc ? 2u : 0u)) return RF_PARAM;
    uint32_t bits;
    if (last_bits) {
        if (last_bits != 4u || n != 1u) return RF_PARAM;
        s_resp.bits[0] = data[0] & 0x0Fu;
        bits = 4u;
    } else {
        uint8_t frame[ISO14A_PICC_MAX_BYTES];
        if (crc) {
            /* Keep the compiler from emitting a call to flash memcpy. */
            volatile uint8_t *const dst = frame;
            for (unsigned i = 0; i < n; ++i) dst[i] = data[i];
            const uint16_t check = iso14a_crc(frame, n);
            frame[n++] = (uint8_t)check;
            frame[n++] = (uint8_t)(check >> 8);
            data = frame;
        }
        bits = iso14a_frame_split(data, 0u, n*8u, s_resp.bits, ISO14A_PICC_RESP_MAX_BITS);
    }
    const uint32_t nh = iso14a_manchester_halves(s_resp.bits, bits, s_halves, HALF_WORDS);
    if (!nh) return RF_PARAM;

    const uint32_t irq = save_and_disable_interrupts();
    uint32_t start;
    if (!s_listening || !delayed_tick(&start)) {
        restore_interrupts(irq);
        return RF_TIMEOUT;
    }
    const rf_status_t st = rf_tag_tx_at((uint16_t)(start + RF_TAG_TB_OFFSET), s_halves, nh);
    s_radio.t += rf_tag_rx_take_skipped();
    s_radio.ignore_until = start + nh * RF_TAG_HALF_TICKS + RF_TAG_TX_GUARD_TICKS;
    s_radio.ignoring = true;
    restore_interrupts(irq);
    return st;
}
#endif
