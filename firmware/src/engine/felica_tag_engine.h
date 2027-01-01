// SPDX-License-Identifier: MIT
/* FeliCa tag engine (212 kbit/s, PN532 target also 424). Pause words of the tag ENV
 * comparator -> streaming tag RX decoder -> felica_process() -> slot-timed direct load
 * modulation on PIO1 SM2. The prototypes carry no SDK attribute (the definitions in
 * felica_tag_engine.c are __time_critical_func), so this header also builds on the host; the
 * timing rules are pure static-inline functions (shared with tests/host).
 *
 * Time unit: tag ticks (5 per 1/fc at both clock ratios, rf_ratio.h), absolute ticks T uint32
 * modulo 2^32 (src/hal/rf_tag.h). Constants that stand for CPU work are in clk_sys (*_CYC) and
 * converted with rf_ratio.h.
 *
 * Loop (SRAM, IRQs enabled while idle):
 *   idle   pop pause words, T += rf_tag_interval_ticks(w) (+ rf_tag_rx_take_skipped() after a
 *          TX: every word is summed, "skipped-word accounting" as tag_engine.c); words up to
 *          the self-reception guard are summed and ignored; the 32-bit clock is read every
 *          iteration (rf_tag_now32, D-S4.2); field-gap and idle session resets (below).
 *   frame  the first non-ignored word masks IRQs; every edge goes to felica_tag_dec_step(), and
 *          while no word is queued felica_tag_dec_idle(now - RF_TAG_PUSH_LATENCY_TICKS) (now is
 *          read BEFORE the empty pop, so every edge older than now - push latency has been fed:
 *          no false "missing edge" [O-S4.5]). DONE / ERR with an edge that was not consumed
 *          (O-S1.9: an edge at/after the frame end, or the edge of an ERR) restarts the decoder
 *          and feeds that edge again. A hunt that went quiet (stall before sync) or a frame
 *          longer than FELICA_TAG_MAX_FRAME_US returns to idle (IRQs on).
 *   answer DONE + RF_OK: felica_tag_engine_process() (flash: felica_process with the field
 *          session's MAC state, the pending card events, felica_poll_tsn) -> response LEN > 0:
 *          halves (felica_picc_halves; the Polling answer's halves are cached and reused while
 *          the response bytes are equal and no FELICA_EV_IDENTITY_CHANGED was seen [O-S4.7]),
 *          T_tx = felica_tag_poll_tick() / felica_tag_turn_tick() (§2.2), slot wait: IRQs enabled while T_tx - now >
 *          FELICA_IRQ_GUARD_TICKS, masked from there through the TX end; any pause word during
 *          the wait ABANDONS the answer (stats.abandoned) and starts a new frame with that edge;
 *          rf_tag_tx_felica_at() is called once T_tx - now <= FELICA_TAG_TX_AHEAD_TICKS; a T_tx
 *          more than 1 tick past on the 32-bit clock is late here (the HAL's own late check is
 *          16-bit and would alias a start 32769..65535 ticks past; §15.5): stats.late; after TX, pauses up to
 *          T_tx + nhalves * half_ticks + RF_TAG_TX_GUARD_TICKS are ignored (own load modulation).
 *   resets a lost pause word (RXSTALL) restarts the session (stats.rx_overrun); the tag-RX pin
 *          low (no field) at every idle sample for > FELICA_FIELD_GAP_US, measured from the first
 *          low sample (a frame / answer in between proves the field: §15.5), clears the field
 *          session's MAC state and restarts the session (stats.field_resets); no frame for FELICA_TAG_IDLE_RESET_MS
 *          restarts the time base only; the 32-bit clock survives gaps between reads (D-S4.2
 *          below), a gap > FELICA_TAG_CLOCK_MAX_US restarts the session (an answer in its slot
 *          wait is then counted late).
 * Bounded (NFR-4): duration_us, FELICA_TAG_MAX_FRAME_US per frame, the slot wait by
 * FELICA_TAG_MAX_WAIT_US, every HAL wait bounded. No libc, no division in the SRAM code. */
#ifndef FELICA_TAG_ENGINE_H
#define FELICA_TAG_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"
#include "rf_ratio.h"
#include "felica_frame.h"
#include "felica_codec.h"
#include "rf_tag_engine.h"   /* RF_TAG_TX_GUARD_TICKS, RF_TAG_PUSH_LATENCY_TICKS, RF_TAG_TX_MIN_AHEAD_TICKS */

/* Field-session reset: tag-RX pin (ENV comparator) low at every idle sample for longer than this
 * (§11, §15.5). */
#ifndef FELICA_FIELD_GAP_US
#define FELICA_FIELD_GAP_US 5000u
#endif
/* IRQs are enabled during the slot wait until T_tx - this (§11; 20000 ticks = 0.295 ms).
 * m0sim (S5, §15.4) measures the masked tail of a Polling answer as this guard + the SM2
 * enable..disable time + the TX epilogue (re-arm, drain, return, unmask: ~0.3 us at ratio 25,
 * ~0.9 us at 10): inside the contract's "frame + 0.3 ms + answer" bound. */
#ifndef FELICA_IRQ_GUARD_TICKS
#define FELICA_IRQ_GUARD_TICKS 20000u
#endif
/* Answer slot: 0 = always slot 0 (default, §2.2); 1 = pseudo-random in 0..TSN. */
#ifndef FELICA_TAG_SLOT_POLICY
#define FELICA_TAG_SLOT_POLICY 0
#endif
/* rf_tag_tx_felica_at() is entered once T_tx - now <= this: covers its FIFO preload and late
 * check (CPU work, the 14A engine's RF_TAG_TX_MIN_AHEAD_TICKS: 272 | 678 ticks), and is the
 * earliest a non-Polling answer can be scheduled from "now". */
#define FELICA_TAG_TX_AHEAD_TICKS RF_TAG_TX_MIN_AHEAD_TICKS
/* Masked frame collection bound: one maximum frame (48 + 16 + 257 * 8 bits of 64/fc = 10.1 ms)
 * plus margin. */
#ifndef FELICA_TAG_MAX_FRAME_US
#define FELICA_TAG_MAX_FRAME_US 12000u
#endif
/* Slot wait bound: slot 15 starts 2.417 + 15 * 1.208 = 20.5 ms after the command end. */
#ifndef FELICA_TAG_MAX_WAIT_US
#define FELICA_TAG_MAX_WAIT_US 25000u
#endif
/* An answer is never scheduled further ahead than this (clock confusion guard): slot 15 + margin. */
#define FELICA_TAG_MAX_AHEAD_TICKS \
    ((FELICA_SLOT0_NFC + 16u * FELICA_SLOT_NFC + FELICA_TAG_SLOT_OFFSET_NFC) * RF_TAG_TICKS_PER_FC_RATIO)
/* 32-bit clock [D-S4.2]: rf_tag_now32() unwraps the 16-bit counter and is valid only if it runs at
 * least every 32767 ticks (0.483 ms). The engine reads the us timer together with the counter (IRQs
 * masked around the two reads) and uses rf_tag_now32() while the previous read is at most
 * FELICA_TAG_CLOCK_STALE_US old; after a longer gap (an IRQ during the IRQ-enabled slot wait, a long
 * TX, slow flash processing) it re-anchors the counter on the timer instead: estimate = previous +
 * elapsed_us * 67.8 ticks (17357 / 256, no division), corrected by the counter's 16-bit difference
 * from it (the estimate is good to ~+-70 ticks + 0.0012 %, far inside +-32767), counted in
 * stats.clock_catchups. A gap beyond FELICA_TAG_CLOCK_MAX_US is not trusted: session restart. */
#ifndef FELICA_TAG_CLOCK_STALE_US
#define FELICA_TAG_CLOCK_STALE_US 400u
#endif
#define FELICA_TAG_CLOCK_MAX_US  200000u
_Static_assert(FELICA_TAG_CLOCK_STALE_US * 68u < 32767u,
               "a fresh 32-bit clock read is < 32767 ticks after the previous one");
#define FELICA_TAG_TICKS_PER_US_Q8 17357u   /* 67.8 * 256 = 17356.8 */
_Static_assert(FELICA_TAG_CLOCK_MAX_US <= 0xFFFFFFFFu / FELICA_TAG_TICKS_PER_US_Q8, "no overflow");
_Static_assert(RF_TAG_TICKS_PER_FC_RATIO * RF_FC_KHZ == 67800u, "67.8 ticks per us at every ratio");
/* No frame for this long: restart the time base (the pause meter's 2^32-count wrap; the field
 * session's MAC state is kept). */
#ifndef FELICA_TAG_IDLE_RESET_MS
#define FELICA_TAG_IDLE_RESET_MS 1000u
#endif

_Static_assert(FELICA_IRQ_GUARD_TICKS < 0x8000u && FELICA_TAG_TX_AHEAD_TICKS < FELICA_IRQ_GUARD_TICKS,
               "the IRQ-masked tail of the slot wait covers the TX call");
_Static_assert(FELICA_TAG_MAX_AHEAD_TICKS < 0x80000000u, "int32 tick differences");

typedef struct {
    uint32_t frames;       /* frames the decoder completed (DONE or ERR after sync) */
    uint32_t crc_err;      /* ... with RF_CRCERR */
    uint32_t frame_err;    /* ... with RF_FRAMEERR / RF_PARAM (LEN > buffer) */
    uint32_t answered;     /* answers transmitted (rf_tag_tx_felica_at RF_OK) */
    uint32_t late;         /* answers not sent / not complete: T_tx missed, TX RF_TIMEOUT, or the
                              clock went stale during the wait */
    uint32_t abandoned;    /* answers dropped because a pause arrived during the slot wait (or
                              right at the frame end) */
    uint32_t rx_overrun;   /* pause words lost -> session restarted */
    /* S4 additions (at the end; §15 O-S4.8) */
    uint32_t polls;        /* Polling commands answered from the cached halves */
    uint32_t field_resets; /* field gaps > FELICA_FIELD_GAP_US: MAC session cleared */
    uint32_t clock_catchups;/* 32-bit clock re-anchored on the us timer after a gap (D-S4.2) */
} felica_tag_stats_t;

/* Flash, once: rf_engine_init() (capture: pause meter loaded) + rf_tag_init() + rf_tag_felica_init()
 * (PIO1 SM2). Idempotent. */
bool felica_tag_engine_init(void);

#if RF2040_APP
/* An installed target callback replaces the file-backed card. Both
 * packets include LEN, exclude CRC. Zero means no immediate answer.
 * RX continues between slices. Pass NULL to release the pause meter. */
typedef uint8_t (*felica_target_fn)(const uint8_t *cmd, uint8_t *resp, bool fast);
void felica_tag_engine_target(felica_target_fn target);
rf_status_t felica_tag_engine_send(const uint8_t *packet, uint16_t len);
#endif

/* Flash (M3-S1, docs/m3-design.md §3.6): undo felica_tag_engine_init() for a personality switch: the
 * engine is not ready any more (felica_tag_engine_run -> RF_PARAM) and PIO1 SM2 is released
 * (rf_tag_sm2_release(), if this engine holds it); the FeliCa TX program stays loaded. A later
 * felica_tag_engine_init() claims SM2 again. Call between sessions only. true if the engine was
 * initialised, false (nothing done) otherwise. */
bool felica_tag_engine_deinit(void);

/* SRAM. Run the FeliCa tag for duration_us (bounded; the card image is bound with felica_init() by
 * the caller). *st is zeroed first (NULL allowed). Returns RF_OK, or RF_PARAM if
 * felica_tag_engine_init() has not succeeded. Calls rf_field_off() first (a tag never drives the
 * field; the coil pads must be driven low for the tank to resonate). See the header comment. */
rf_status_t felica_tag_engine_run(uint32_t duration_us, felica_tag_stats_t *st);

/* FELICA_EV_* flags collected from felica_take_events() since the last call (the engine takes the
 * card's events after every command so it can drop its Polling cache); clears them. Flash. */
uint8_t felica_tag_engine_take_events(void);

/* Clear the field session's MAC state (as a field gap does). Flash. */
void felica_tag_engine_session_reset(void);

/* Flash: THE one call out of SRAM on the tag path (tools/check_ramfunc.py --flash-ok): runs
 * felica_process(cmd, resp, <field session>) and collects felica_take_events() and
 * felica_poll_tsn(cmd) (*tsn). It runs after the command end with the reader silent: >= 2.4 ms
 * (Polling) or the PMm budget (other commands) of time (§2.3). Returns the response LEN or 0. */
uint8_t felica_tag_engine_process(const uint8_t *cmd, uint8_t *resp, uint8_t *tsn);

/* ---- timing rules (pure, §2.2) ---- */

/* First load-on half of a Polling answer in `slot`: T_end + (SLOT0 + SLOT * slot + OFFSET) * 5. */
RF_TAG_ALWAYS_INLINE uint32_t felica_tag_poll_tick(uint32_t t_end, uint32_t slot)
{
    return t_end + (FELICA_SLOT0_NFC + FELICA_SLOT_NFC * slot + FELICA_TAG_SLOT_OFFSET_NFC) *
                       RF_TAG_TICKS_PER_FC_RATIO;
}

/* Other commands: as soon as ready (now + FELICA_TAG_TX_AHEAD_TICKS), never before
 * T_end + FELICA_TAG_MIN_TURN_NFC * 5. Differences modulo 2^32. */
RF_TAG_ALWAYS_INLINE uint32_t felica_tag_turn_tick(uint32_t t_end, uint32_t now)
{
    const uint32_t a = t_end + FELICA_TAG_MIN_TURN_NFC * RF_TAG_TICKS_PER_FC_RATIO;
    const uint32_t b = now + FELICA_TAG_TX_AHEAD_TICKS;
    return (int32_t)(b - a) > 0 ? b : a;
}

/* Pseudo-random slot in 0..tsn (tsn 0..15) from a xorshift32 state *rng (0 is remapped). No
 * division (multiply-shift of the top 16 bits). */
RF_TAG_ALWAYS_INLINE uint32_t felica_tag_slot_rand(uint32_t tsn, uint32_t *rng)
{
    uint32_t x = *rng ? *rng : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *rng = x;
    return ((x >> 16) * ((tsn & 15u) + 1u)) >> 16;
}

/* Answer slot for a Polling with time slot number tsn (0..15) by FELICA_TAG_SLOT_POLICY:
 * 0 -> slot 0, 1 -> felica_tag_slot_rand(). */
RF_TAG_ALWAYS_INLINE uint32_t felica_tag_slot_pick(uint32_t tsn, uint32_t *rng)
{
#if FELICA_TAG_SLOT_POLICY == 1
    return felica_tag_slot_rand(tsn, rng);
#else
    (void)tsn;
    (void)rng;
    return 0u;
#endif
}

#endif /* FELICA_TAG_ENGINE_H */
