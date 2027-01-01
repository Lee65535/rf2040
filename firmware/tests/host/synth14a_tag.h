// SPDX-License-Identifier: MIT
/* Deterministic ISO/IEC 14443-2 Type A PCD->PICC synthesiser for host tests
 * of the tag RX path (src/engine/tag_rx_decode.c, tests/host/test_air14a.c;
 * docs/m2a-design.md §4, §11). Test-only; not firmware.
 *
 * Model: the reader's modified-Miller frame (SOF, framed bits, EOF) comes
 * from iso14a_miller_encode() (src/proto/iso14a.c) as 32/fc actions, level
 * 0 = carrier pause. The tag-RX comparator + rf_rx_pause.pio report one
 * event per pause, timestamped at the pause START. Time unit: pause-meter
 * ticks (clk_sys / RF_RX_PAUSE_CLKDIV = 67.8 MHz at both clock ratios,
 * 5 ticks per 1/fc, rf_ratio.h), so one
 * Miller action tick = 32/fc = 160 ticks and one bit = 640 ticks. All
 * timestamps are uint32 modulo 2^32. */
#ifndef SYNTH14A_TAG_H
#define SYNTH14A_TAG_H

#include <stdint.h>

#include "rf_ratio.h"

#define SYNTH14A_TAG_TICKS_PER_FC  RF_TAG_TICKS_PER_FC_RATIO   /* 5, ratio-invariant */
#define SYNTH14A_TAG_MILLER_TICKS  160u  /* 32/fc in pause-meter ticks */

typedef struct {
    uint32_t start_tick; /* nominal SOF pause start (absolute tick, mod 2^32) */
    uint32_t jitter;     /* each pause start moves by an independent uniform
                            integer in [-jitter, +jitter] ticks */
    int32_t  drift_ppm;  /* reader time scale vs the meter: a pause nominally
                            T ticks after the SOF lands at T * (1 + ppm/1e6)
                            (rounded to the nearest tick) */
    uint32_t split_pm;   /* per-mille probability that a pause is reported
                            twice: second report 20..60 ticks (uniform) after
                            the first (a high spike inside the pause, see the
                            rf_rx_pause.pio header) */
    uint32_t seed;       /* PRNG seed (0 is remapped). Jitter and split use
                            independent streams derived from it, so the same
                            cfg with split_pm = 0 yields exactly the primary
                            (first) reports of a split_pm > 0 run. */
    uint32_t split_late; /* ticks added to every split gap (0: 20..60 ticks);
                            late splits model a spike near the END of the
                            pause. Does not change the PRNG streams. */
} synth14a_tag_cfg_t;

/* Framed bits (LSB-first packed, iso14a.h "framed bits") -> absolute
 * pause-start ticks of the PCD frame SOF + bits + EOF, in time order, split
 * duplicates included (each directly after its primary). Returns the
 * number of ticks written, 0 if max is too small or encoding fails.
 * Without jitter the SOF pause is at start_tick and pause p of the frame is
 * at start_tick + 160 * (Miller tick index of p) (* drift). */
uint32_t synth14a_tag_pauses(const synth14a_tag_cfg_t *c, const uint8_t *bits, uint32_t nbits,
                             uint32_t *ticks, uint32_t max);

/* Absolute ticks (relative to pause-SM enable at tick 0, mod 2^32) ->
 * rf_rx_pause.pio words, the inverse of rf_tag_interval_ticks() (interval =
 * 2 * word + 5; word 0 = enable -> first pause). words[] needs n entries.
 * Quantisation: the PIO can only express odd intervals >= 5. Each event is
 * placed at the latest representable time <= its target, measured from the
 * previous QUANTISED event Q (so the error never accumulates):
 *     iv = ticks[k] - Q   (as signed int32);
 *     word = iv < 5 ? 0 : (iv - 5) / 2;   Q += 2 * word + 5
 * => ticks_quantised[k] = ticks[k] or ticks[k] - 1 when iv >= 5, else Q + 5
 * (an event less than 5 ticks after the previous one, or earlier, is pushed
 * to the minimal interval). The ~22-tick start-up blind window and the
 * >= ~20-tick minimum spacing of real PIO events are NOT modelled.
 * ticks_quantised (may be NULL, n entries) receives the times the words
 * encode, i.e. the prefix sums of rf_tag_interval_ticks(words[i]).
 * Returns n. */
uint32_t synth14a_tag_words(const uint32_t *ticks, uint32_t n, uint32_t *words,
                            uint32_t *ticks_quantised);

#endif /* SYNTH14A_TAG_H */
