// SPDX-License-Identifier: MIT
/* ISO 14443B 106 kbps tag engine (docs/m2c-iso14b-design.md §11, §2.4): tag-RX env words (PIO0 SM2,
 * rf_rx_env.pio at ÷RF_TAG_ENV_CLKDIV: one SM cycle = one tag tick) -> iso14b_env_acc events ->
 * streaming iso14b_tag_dec -> CRC_B check -> iso14b_picc_prepare/commit -> TR0-timed BPSK chips on
 * PIO1 SM2 (rf_tag_tx_chip_at). The prototypes carry no SDK attribute (the definitions in
 * iso14b_tag_engine.c are __time_critical_func), so this header also builds on the host; the timing
 * rules are pure static-inline functions (shared with tests/host: air14b, fwtest_iso14b_tag_engine).
 *
 * Time units: tag ticks (5 per 1/fc at both clock ratios, rf_ratio.h), uint32 modulo 2^32. Three
 * frames, all in ticks:
 *   - env frame: ticks since the env meter's enable = the words' prefix sums (iso14b_env_acc); the
 *     decoder, t_eof_rise, t_tx and "now" for iso14b_tag_dec_idle live here;
 *   - counter frame: the 16-bit time base rf_tag_now16() unwrapped to 32 bits (D-S4.2 of the FeliCa
 *     engine: rf_tag_now32 while fresh, re-anchored on the us timer after a gap); e32 = its value at
 *     env tick 0 (from rf_tag_env_rx_start()'s e16, sign-extended against a fresh read), so env tick
 *     T is counter value e32 + T and rf_tag_tx_chip_at's start16 = (uint16_t)(e32 + t_tx).
 *
 * Loop (SRAM; IRQs enabled only while the decoder hunts with no edge pending, iso14b_tag_dec_hunting,
 * masked from the first fall of a possible SOF through the TX end):
 *   1. session: rf_tag_chip_session_start() (time base, MOD -> PIO1, no pause meter; D-S3-1), then
 *      e16 = rf_tag_env_rx_start(ISO14B_TAG_ENV_GAP_TICKS) (re-anchor e32, new accumulator);
 *   2. each iteration reads "now" BEFORE the pop (every edge older than now - lag is queued); a word
 *      -> event -> edge (START = rise at t; END = fall at t - G_eff) -> iso14b_tag_dec_edge; no word
 *      -> iso14b_tag_dec_idle(now);
 *   3. ISO14B_DEC_EOF (bytes final): frames++; < 3 bytes -> frame_err, bad CRC_B -> crc_err (no
 *      answer); else iso14b_picc_prepare(CRC stripped); kind NONE -> commit(sent = false) [O-S2.1]
 *      and ignored++; ATQB -> the chips cached at run start (iso14b_picc_atqb's bytes built inline:
 *      the 12-byte form, and the 13-byte form for a 4-byte-ProtInfo card, picked by ans.len and used
 *      only if the bytes equal ans.buf, else encoded like the others) [O-S4.4]; other -> CRC_B
 *      appended, iso14b_picc_chips into a static word buffer;
 *   4. ISO14B_DEC_DONE (the EOF rise t_eof_rise): t_tx = iso14b_tag_tx_tick(t_eof_rise) (TR0), or
 *      now + ISO14B_TAG_TX_AHEAD_TICKS if that has passed, dropped (late) past the deadline (ATQB:
 *      (4096 - 64)/fc; others FWT(card FWI)); rf_tag_tx_chip_at((uint16_t)(e32 + t_tx)) (its own
 *      late check: > 1 tick past -> RF_TIMEOUT); commit(sent = RF_OK); env RX restarted (re-anchor,
 *      new decoder) after every DONE with an answer due;
 *   5. ISO14B_DEC_ERR: frame_err (frames++ unless the EOF was already seen: then the answer is dropped
 *      with commit(false)); an ERR on a fall re-feeds that fall to the new decoder (it may be an SOF).
 * Housekeeping (IRQs enabled only): the tag-RX pin low at every idle sample for >
 * ISO14B_FIELD_GAP_US -> iso14b_picc_reset + session restart (field_resets); env overrun (RXSTALL)
 * -> env restart (rx_overrun); no frame for ISO14B_TAG_IDLE_RESET_MS -> env restart (re-anchor, keeps
 * the 32-bit sums and the 16-bit start sane); a masked frame longer than ISO14B_TAG_MAX_FRAME_US ->
 * dropped (frame_err). Bounded (NFR-4): duration_us (+ one frame and its answer), every HAL wait
 * bounded. No libc, no division, no struct copy in the SRAM code (tools/check_ramfunc.py).
 *
 * As built (contract §15 "S4"): [D-S4.1] iso14b_tag_dec_hunting() added to iso14b_codec.h;
 * [D-S4.2] iso14b_picc_reset is RF_RAMFUNC; [O-S4.4] ATQB cache; [O-S4.5] stats gain
 * clock_catchups; [O-S4.6] the env restart after TX is also the re-anchor (no separate idle
 * restart of the time base). Review fixes (§15 "Review fixes"): [D-RF.1] ISO14B_FIELD_GAP_US 2000
 * (was 5000: missed a minimum 5 ms ISO reset); [D-RF.2] (codec) the decoder's GAP ERR comes on the
 * fall's own _edge call for any fall past the EGT limit, so the re-feed in step 5 covers it. */
#ifndef ISO14B_TAG_ENGINE_H
#define ISO14B_TAG_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"
#include "rf_ratio.h"
#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_picc.h"
#include "rf_tag_engine.h"   /* RF_TAG_ALWAYS_INLINE, RF_TAG_TX_MIN_AHEAD_TICKS */

/* Field-session reset (§11): tag-RX pin low at every idle sample for longer than this. [D-RF.1] 2000,
 * not FeliCa's 5000: an ISO 14443-3 reset turns the field off for >= 5 ms, and the comparator is low for
 * less than that (it falls after the tank decays; the first fall masks the IRQs for up to 11.5 etu of
 * SOF hunting, which is not sampled), so "> 5000" missed a minimum-length reset and left the PICC in
 * ACTIVE / HALT (deaf to REQB). An in-frame low is at most 11 etu (104 us) and is masked anyway. */
#ifndef ISO14B_FIELD_GAP_US
#define ISO14B_FIELD_GAP_US 2000u
#endif
_Static_assert(ISO14B_FIELD_GAP_US > 1000u && ISO14B_FIELD_GAP_US < 4500u,
               "above any in-frame low, well below the 5 ms reset's visible low");
/* No frame for this long: restart the env meter (re-anchor). */
#ifndef ISO14B_TAG_IDLE_RESET_MS
#define ISO14B_TAG_IDLE_RESET_MS 1000u
#endif
/* IRQ-masked collection bound per frame: a 64-byte frame with the PCD's maximum EGT (6 etu) is
 * 13.5 + 64 * 16 + 11 etu = 9.9 ms; plus margin. */
#ifndef ISO14B_TAG_MAX_FRAME_US
#define ISO14B_TAG_MAX_FRAME_US 12000u
#endif
/* An answer is started no sooner than this ahead of "now" (rf_tag_tx_chip_at's preload + late check:
 * the CPU-work bound of the other tag engines, 272 | 678 ticks). */
#define ISO14B_TAG_TX_AHEAD_TICKS RF_TAG_TX_MIN_AHEAD_TICKS
/* ATQB deadline margin below TR0max (§2.4: (4096 - 64)/fc). */
#define ISO14B_TAG_ATQB_MARGIN_NFC 64u
/* 32-bit clock (as felica_tag_engine.h D-S4.2): rf_tag_now32 while the previous read is at most
 * ISO14B_TAG_CLOCK_STALE_US old, else re-anchored on the us timer (67.8 ticks per us, Q8); a gap
 * beyond ISO14B_TAG_CLOCK_MAX_US is not trusted (session restart). */
#ifndef ISO14B_TAG_CLOCK_STALE_US
#define ISO14B_TAG_CLOCK_STALE_US 400u
#endif
#define ISO14B_TAG_CLOCK_MAX_US 200000u
#define ISO14B_TAG_TICKS_PER_US_Q8 17357u   /* 67.8 * 256 */
_Static_assert(ISO14B_TAG_CLOCK_STALE_US * 68u < 32767u, "a fresh clock read is < 32767 ticks old");
_Static_assert(ISO14B_TAG_CLOCK_MAX_US <= 0xFFFFFFFFu / ISO14B_TAG_TICKS_PER_US_Q8, "no overflow");
_Static_assert(RF_TAG_TICKS_PER_FC_RATIO * RF_FC_KHZ == 67800u, "67.8 ticks per us at every ratio");
/* TR0 and the ATQB deadline fit the 16-bit TX start (< 32768 ticks ahead) */
_Static_assert((ISO14B_PICC_TR0_NFC * RF_TAG_TICKS_PER_FC_RATIO) + ISO14B_TAG_TX_AHEAD_TICKS < 0x8000u,
               "TR0 inside the 16-bit start range");
_Static_assert(ISO14B_PICC_TR0_NFC + ISO14B_TAG_ATQB_MARGIN_NFC <= ISO14B_TR0_ATQB_MAX_NFC,
               "TR0 default before the ATQB deadline");

typedef struct {
    uint32_t frames;       /* frames decoded to an EOF, or ERR after an SOF */
    uint32_t crc_err;      /* ... EOF with a bad CRC_B (no answer) */
    uint32_t frame_err;    /* ... ERR (bad character / EGT / EOF / overflow), < 3 bytes, too long */
    uint32_t answered;     /* answers transmitted (rf_tag_tx_chip_at RF_OK) */
    uint32_t late;         /* answers not sent: deadline passed, TX RF_TIMEOUT, clock lost */
    uint32_t rx_overrun;   /* env words lost -> env restart */
    uint32_t field_resets; /* field gaps > ISO14B_FIELD_GAP_US: PICC reset, session restart */
    uint32_t atqb;         /* ATQBs transmitted (counted in answered too) */
    uint32_t ignored;      /* good-CRC frames that drew no answer */
    /* S4 addition [O-S4.5] */
    uint32_t clock_catchups; /* 32-bit clock re-anchored on the us timer after a gap */
} iso14b_tag_stats_t;

/* Flash, once: rf_engine_init() (capture: rf_rx_env loaded on PIO0) + rf_tag_init() +
 * rf_tag_chip_init() (PIO1 SM2; false if FeliCa claimed it) + rf_tag_env_rx_init() (PIO0 SM2), and
 * caches the env word formula (rf_capture_env_count_cycles / _offset_start / _offset_end) for the
 * SRAM loop. Idempotent. */
bool iso14b_tag_engine_init(void);

/* Flash (M3-S1, docs/m3-design.md §3.6): undo iso14b_tag_engine_init() for a personality switch: not
 * ready any more (run -> RF_PARAM), PIO1 SM2 released if this engine holds it (chip8), PIO0 SM2 (env RX)
 * released (rf_tag_env_rx_release()). Call between sessions only. true if the engine was initialised,
 * false (nothing done) otherwise. */
bool iso14b_tag_engine_deinit(void);

/* SRAM. Run the 14B tag for duration_us (bounded) with the PICC state machine picc (bound to its card
 * image with iso14b_picc_init by the caller; the card image must not change during the run: the ATQB
 * chips are cached at the start). *st is zeroed first (NULL allowed). Returns RF_OK, or RF_PARAM if
 * iso14b_tag_engine_init() has not succeeded or picc / picc->card is NULL. Calls rf_field_off() first
 * (a tag never drives the field). See the header comment. */
rf_status_t iso14b_tag_engine_run(iso14b_picc_t *picc, uint32_t duration_us, iso14b_tag_stats_t *st);

/* ---- timing rules (pure, §2.4) ---- */

/* First TR1 chip of the answer to a PCD frame whose EOF rose at t_eof_rise: + TR0 (ISO14B_PICC_TR0_NFC
 * = 1152/fc, >= TR0min + 128/fc). */
RF_TAG_ALWAYS_INLINE uint32_t iso14b_tag_tx_tick(uint32_t t_eof_rise)
{
    return t_eof_rise + ISO14B_PICC_TR0_NFC * RF_TAG_TICKS_PER_FC_RATIO;
}

/* Latest first-chip tick after t_eof_rise, in ticks: ATQB (4096 - 64)/fc; other answers FWT(fwi)
 * (4096 << fwi /fc, fwi > 14 -> 4 as iso14b_fwt_nfc). */
RF_TAG_ALWAYS_INLINE uint32_t iso14b_tag_deadline_ticks(bool atqb, uint32_t fwi)
{
    if (atqb) {
        return (ISO14B_TR0_ATQB_MAX_NFC - ISO14B_TAG_ATQB_MARGIN_NFC) * RF_TAG_TICKS_PER_FC_RATIO;
    }
    if (fwi > 14u) {
        fwi = 4u;
    }
    return (4096u << fwi) * RF_TAG_TICKS_PER_FC_RATIO;   /* FWI 14: 3.4e8 < 2^31 */
}

/* t_tx = iso14b_tag_tx_tick(t_eof_rise), or now + ISO14B_TAG_TX_AHEAD_TICKS if that is later (never
 * early, never before the CPU can start it). false (drop, "late") if t_tx > t_eof_rise + dl_ticks.
 * Differences modulo 2^32. */
RF_TAG_ALWAYS_INLINE bool iso14b_tag_schedule(uint32_t t_eof_rise, uint32_t now, uint32_t dl_ticks,
                                              uint32_t *t_tx)
{
    uint32_t t = iso14b_tag_tx_tick(t_eof_rise);
    const uint32_t soonest = now + ISO14B_TAG_TX_AHEAD_TICKS;
    if ((int32_t)(soonest - t) > 0) {
        t = soonest;
    }
    *t_tx = t;
    return (int32_t)(t - (t_eof_rise + dl_ticks)) <= 0;
}

#endif /* ISO14B_TAG_ENGINE_H */
