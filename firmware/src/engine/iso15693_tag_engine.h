// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 tag engine (docs/m2c-iso15693-design.md §11, §2.5): tag-RX env words (PIO0 SM2, rf_rx_env.pio
 * at ÷RF_TAG_ENV_CLKDIV: one SM cycle = one tag tick, gap ISO15693_TAG_ENV_GAP_TICKS) -> rf_env_acc edges ->
 * streaming iso15693_tag_dec (1-of-4 and 1-of-256, lone EOFs) -> CRC (iso14b_crc_ok, C2) ->
 * iso15693_vicc_prepare / _commit (+ _prepare_eof / _commit_eof) -> t1-timed 16/fc load-modulation chips on
 * PIO1 SM2 (rf_tag_tx_chip16_at). The prototypes carry no SDK attribute (the definitions in
 * iso15693_tag_engine.c are __time_critical_func), so this header also builds on the host; the timing rules
 * are pure static-inline functions (shared with tests/host: air15693, fwtest_iso15693_tag_engine).
 *
 * Time units: tag ticks (5 per 1/fc at both clock ratios, rf_ratio.h), uint32 modulo 2^32. Frames (as the
 * 14B engine, O-S4.6 there):
 *   - env frame: ticks since the env meter's enable = the words' prefix sums (rf_env_acc); the decoder,
 *     t_eof_rise, t_tx and "now" for iso15693_tag_dec_idle live here;
 *   - counter frame: the 16-bit time base rf_tag_now16() unwrapped to 32 bits (rf_tag_now32 while fresh,
 *     re-anchored on the us timer after a gap); e32 = its value at env tick 0 (rf_tag_env_rx_start()'s e16,
 *     sign-extended against a fresh read), so rf_tag_tx_chip16_at's start16 = (uint16_t)(e32 + t_tx).
 *
 * Loop (SRAM). IRQ policy (C5): IRQs ENABLED while hunting and while a frame is being received (a 1-of-256
 * frame lasts up to 309 ms; event times are PIO prefix sums, so ISR latency does not skew them; the 8-deep
 * FIFO holds >= 75 us); MASKED from the EOF (bytes final) or LONE_EOF result through the TX end (<= 49.7 ms,
 * §7.1), and unmasked at once when no answer is due.
 *   1. session: rf_tag_chip_session_start() (time base, MOD -> PIO1), e16 = rf_tag_env_rx_start(G)
 *      (re-anchor e32, new accumulator), a new decoder and _idle(now) right after it (D-S1.3: the first call
 *      starts the decoder's carrier count);
 *   2. each iteration reads "now" BEFORE the pop (IRQs masked around the clock read only): every word with a
 *      time <= now - lag is then queued, so an ISR between the two cannot make _idle assert a quiet stretch
 *      that holds a queued edge. A word -> edge (START = rise at t; END = fall at t - G_eff) -> _edge; no
 *      word -> _idle(now). rf_tag_env_rx_overrun() -> env restart (rx_overrun); a frame in progress (decoder
 *      in DATA / at the EOF, D-S4.1) is lost: iso15693_vicc_frame_error (or commit(false) if its answer was
 *      prepared); in HUNT / P0 / SOF2 a plain restart (another VICC's answer must not end our round);
 *   3. EOF: IRQs masked; frames++; < 3 bytes or a bad CRC -> crc_err, vicc_frame_error, no answer; else
 *      vicc_prepare(in, n - 2) (dual_sub counted from ign); NOW -> CRC appended in place, iso15693_vicc_chips
 *      (low rate per ans.low_rate) and wait for DONE; NONE / ON_EOF -> commit at once (ignored++ for NONE),
 *      decoder restarted, IRQs unmasked;
 *   4. LONE_EOF: lone_eofs++, vicc_prepare_eof; NOW -> IRQs masked, CRC, chips, TX at r0 + t1; commit_eof
 *      (sent) for every lone EOF;
 *   5. DONE (answer due): t_tx = iso15693_tag_tx_tick(t_eof_rise) = rise + t1 - ISO15693_TAG_RISE_LAG_TICKS,
 *      never moved: iso15693_tag_schedule() drops it ("late") once it is > 1 tick past (32-bit check, so the
 *      16-bit start never aliases); rf_tag_tx_chip16_at((uint16_t)(e32 + t_tx)) (its own late check);
 *      commit(sent = RF_OK); env restart (own load modulation, re-anchor), new decoder, IRQs unmasked;
 *   6. ERR: frames++ (unless the EOF was seen: then commit(false)), frame_err (too_long as well for an
 *      RF_OVERFLOW frame), vicc_frame_error; re-feed (O-S1.11): a new decoder is fed first the fall behind
 *      the ERR (iso15693_tag_dec_err_fall), then the edge of the _edge call that returned the final result
 *      (DONE / LONE_EOF / ERR never use their edge; also after an EOF that drew no answer, whose pending rise
 *      starts the new decoder's carrier).
 * Housekeeping (IRQs enabled only): the tag-RX pin low at every idle sample for > ISO15693_FIELD_GAP_US ->
 * iso15693_vicc_reset + session restart (field_resets); no frame for ISO15693_TAG_IDLE_RESET_MS while the
 * decoder hunts -> env restart (re-anchor); clock read gap > ISO15693_TAG_CLOCK_STALE_US -> catch up on the
 * us timer (clock_catchups), > ISO15693_TAG_CLOCK_MAX_US -> session restart (clock_gaps). No threshold
 * recalibration inside the engine (§8: the demo does it between runs). Bounded (NFR-4): duration_us, then
 * the frame in progress (a run ends while the decoder hunts and no 16-slot round or pending option-1 answer is
 * open [R-1], at most ISO15693_TAG_RUN_GRACE_US later); every HAL wait is bounded. [R-1] Each run starts with
 * iso15693_vicc_frame_error(v): a round / pending answer is never carried over the time between runs (the tag
 * is deaf then, so lone EOFs would go uncounted and the card would answer in a later slot than its UID's).
 * No libc, no division, no struct copy in the SRAM code (tools/check_ramfunc.py proves it on the ELF). The card's on_custom hook may live in flash.
 *
 * As built (contract §15 "S4"): [D-S4.1] decoder-state accessors in iso15693_codec.h; [D-S4.2]
 * ISO15693_FIELD_GAP_US 2000 (§2.3: 5000), as 14B D-RF.1; [O-S4.5] the run ends only while the decoder hunts
 * (+ grace); [O-S4.6] the EOF -> DONE wait is bounded by ISO15693_TAG_EOF_WAIT_US; [O-S4.7] stats
 * semantics (frames, too_long, low_rate). Review fixes (§15 "Review fixes"): [R-1] run boundary vs 16-slot
 * rounds and pending option-1 answers (above). */
#ifndef ISO15693_TAG_ENGINE_H
#define ISO15693_TAG_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"
#include "rf_ratio.h"
#include "iso15693_codec.h"
#include "iso15693_frame.h"
#include "iso15693_vicc.h"
#include "rf_tag_engine.h"   /* RF_TAG_ALWAYS_INLINE, RF_TAG_TX_MIN_AHEAD_TICKS */

/* Comparator rise-lag compensation (§2.3, bench §14.3): t_tx = t_eof_rise + t1 - this. */
#ifndef ISO15693_TAG_RISE_LAG_TICKS
#define ISO15693_TAG_RISE_LAG_TICKS 0u
#endif
_Static_assert(ISO15693_TAG_RISE_LAG_TICKS <= 32u * RF_TAG_TICKS_PER_FC_RATIO,
               "ISO15693_TAG_RISE_LAG_TICKS out of range (0..32/fc: t1 tolerance)");
/* Field-session reset (§11): the tag-RX pin low at every idle sample for longer than this. [D-S4.2] 2000
 * (§2.3: 5000), as the 14B review fix D-RF.1: the comparator is low for less than the reader's field-off
 * time (it falls after the tank decays), so "> 5000" would miss a 5 ms reset. The longest in-frame low is
 * a pause (<= ISO15693_TAG_PAUSE_MAX_TICKS = 19 us), and the masked TX stretch is not sampled. */
#ifndef ISO15693_FIELD_GAP_US
#define ISO15693_FIELD_GAP_US 2000u
#endif
_Static_assert(ISO15693_FIELD_GAP_US > 1000u && ISO15693_FIELD_GAP_US <= 5000u, "field gap 1..5 ms");
/* No frame for this long (decoder hunting): restart the env meter (re-anchor). */
#ifndef ISO15693_TAG_IDLE_RESET_MS
#define ISO15693_TAG_IDLE_RESET_MS 1000u
#endif
/* [O-S4.6] EOF (answer prepared, IRQs masked) -> DONE: the decoder resolves it within pause_max + spike
 * ticks (< 40 us); a dead env meter must not hold the IRQs masked longer than this. */
#ifndef ISO15693_TAG_EOF_WAIT_US
#define ISO15693_TAG_EOF_WAIT_US 500u
#endif
/* [O-S4.5] a run ends after duration_us once the decoder hunts (and [R-1] no 16-slot round / pending option-1
 * answer is open), at most this much later (a 1-of-256 frame lasts up to 309 ms, a 16-slot round of the
 * rf2040 VCD 75 ms, an option-1 EOF follows its write >= 20 ms later). */
#define ISO15693_TAG_RUN_GRACE_US 400000u
/* 32-bit clock (as the FeliCa / 14B engines): rf_tag_now32 while the previous read is at most
 * ISO15693_TAG_CLOCK_STALE_US old, else re-anchored on the us timer (67.8 ticks per us, Q8); a gap beyond
 * ISO15693_TAG_CLOCK_MAX_US is not trusted (session restart, clock_gaps). */
#ifndef ISO15693_TAG_CLOCK_STALE_US
#define ISO15693_TAG_CLOCK_STALE_US 400u
#endif
#define ISO15693_TAG_CLOCK_MAX_US 200000u
#define ISO15693_TAG_TICKS_PER_US_Q8 17357u   /* 67.8 * 256 */
_Static_assert(ISO15693_TAG_CLOCK_STALE_US * 68u < 32767u, "a fresh clock read is < 32767 ticks old");
_Static_assert(ISO15693_TAG_CLOCK_MAX_US <= 0xFFFFFFFFu / ISO15693_TAG_TICKS_PER_US_Q8, "no overflow");
_Static_assert(ISO15693_TAG_CLOCK_MAX_US > 50000u, "a 49.7 ms masked TX is no clock loss");
_Static_assert(RF_TAG_TICKS_PER_FC_RATIO * RF_FC_KHZ == 67800u, "67.8 ticks per us at every ratio");
/* t1 fits the 16-bit TX start (< 32768 ticks ahead) */
#define ISO15693_TAG_T1_TICKS (ISO15693_VICC_T1_NFC * RF_TAG_TICKS_PER_FC_RATIO)   /* 21760 */
_Static_assert(ISO15693_TAG_T1_TICKS + RF_TAG_TX_MIN_AHEAD_TICKS < 0x8000u, "t1 inside the 16-bit start range");

typedef struct {
    uint32_t frames;         /* VCD frames decoded to their EOF, or ERR after an SOF */
    uint32_t lone_eofs;      /* lone VCD EOFs (inventory slots, option-1 answers) */
    uint32_t crc_err;        /* EOF with < 3 bytes or a bad CRC (no answer, frame_error) */
    uint32_t frame_err;      /* decoder ERR after an SOF (bad symbol / position, missing symbol, field gap in
                                a frame, overflow), env overrun inside a frame, EOF without its rise */
    uint32_t answered;       /* answers transmitted (rf_tag_tx_chip16_at RF_OK) */
    uint32_t late;           /* answers not sent: > 1 tick past t1, TX RF_TIMEOUT, clock lost, overrun */
    uint32_t rx_overrun;     /* env words lost -> env restart */
    uint32_t field_resets;   /* field gaps > ISO15693_FIELD_GAP_US: VICC reset, session restart */
    uint32_t dual_sub;       /* good-CRC requests with Sub-carrier_flag 1 (answer suppressed) */
    uint32_t low_rate;       /* answers transmitted at the low data rate (counted in answered too) */
    uint32_t coding256;      /* frames decoded in 1-of-256 */
    uint32_t ignored;        /* good-CRC frames that drew no answer (kind NONE) */
    uint32_t too_long;       /* frames longer than ISO15693_VICC_RX_MAX (counted in frame_err too) */
    uint32_t clock_catchups; /* 32-bit clock re-anchored on the us timer after a gap */
    uint32_t clock_gaps;     /* clock read gap > ISO15693_TAG_CLOCK_MAX_US: session restart */
} iso15693_tag_stats_t;

/* Flash, once: rf_engine_init() (capture: rf_rx_env loaded on PIO0) + rf_tag_init() +
 * rf_tag_chip_init_ex(16) (PIO1 SM2 at 16/fc chips; false if 14B / FeliCa claimed it, or if
 * rf_tag_chip_init() ran before: O-S3.1) + rf_tag_env_rx_init() (PIO0 SM2), and caches the env word formula
 * for the SRAM loop. Idempotent. */
bool iso15693_tag_engine_init(void);

/* Flash (M3-S1, docs/m3-design.md §3.6): undo iso15693_tag_engine_init() for a personality switch: not
 * ready any more (run -> RF_PARAM), PIO1 SM2 released if this engine holds it (chip16), PIO0 SM2 (env RX)
 * released. A later init re-claims SM2 with rf_tag_chip_init_ex(16) (re-selectable after a release, O-7).
 * Call between sessions only. true if the engine was initialised, false (nothing done) otherwise. */
bool iso15693_tag_engine_deinit(void);

/* SRAM. Run the 15693 tag for duration_us (bounded) with the VICC state machine v (bound to its card with
 * iso15693_vicc_init by the caller). *st is zeroed first (NULL allowed). v's state (READY / QUIET / SELECTED)
 * carries over from run to run; its 16-slot round and pending option-1 answer do not [R-1]. Returns RF_OK,
 * or RF_PARAM if iso15693_tag_engine_init() has not succeeded, v / v->card is NULL or the card fails the
 * iso15693_card_ok() geometry rule. Calls rf_field_off() first (a tag never drives the field). */
rf_status_t iso15693_tag_engine_run(iso15693_vicc_t *v, uint32_t duration_us, iso15693_tag_stats_t *st);

/* ---- timing rules (pure, §2.5) ---- */

/* First chip (the start of the unmodulated SOF prefix) of the answer to a VCD EOF that rose at t_eof_rise:
 * + t1 (ISO15693_VICC_T1_NFC = 4352/fc) - ISO15693_TAG_RISE_LAG_TICKS. */
RF_TAG_ALWAYS_INLINE uint32_t iso15693_tag_tx_tick(uint32_t t_eof_rise)
{
    return t_eof_rise + ISO15693_TAG_T1_TICKS - ISO15693_TAG_RISE_LAG_TICKS;
}

/* *t_tx = iso15693_tag_tx_tick(t_eof_rise), never moved (t1 is a +-32/fc window, a later answer is not
 * conformant). false (drop, "late") if it is more than 1 tick before now. Differences modulo 2^32. */
RF_TAG_ALWAYS_INLINE bool iso15693_tag_schedule(uint32_t t_eof_rise, uint32_t now, uint32_t *t_tx)
{
    const uint32_t t = iso15693_tag_tx_tick(t_eof_rise);
    *t_tx = t;
    return (int32_t)(t - now) >= -1;
}

#endif /* ISO15693_TAG_ENGINE_H */
