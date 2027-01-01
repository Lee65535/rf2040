// SPDX-License-Identifier: MIT
/* Deterministic ISO/IEC 14443-2 Type A PICC->PCD capture synthesiser for
 * host tests of src/engine/rx_decode.c (m1-design §3.3, §4; BEH-CAP-1,
 * BEH-CAP-5, behaviors.md §6.3). Models the reader-RX comparator as one
 * rising edge per subcarrier period (fs = fc/16) during modulated half-bits
 * and converts edges to rf_rx_period.pio words with the "word 0 = enable ->
 * first edge" convention. Test-only; not firmware. */
#ifndef SYNTH14A_H
#define SYNTH14A_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t count_cycles;   /* PIO cycles per count (decoder cfg) */
    uint32_t count_offset;   /* fixed cycles per period word */
    uint32_t cycles_per_fc;  /* clk_sys per 1/fc: RF_SYS_PER_FC (25 | 10) */
    uint32_t start_cycle;    /* SOF modulation start, cycles from enable */
    uint32_t edge_phase;     /* edge position inside each subcarrier period
                                (cycles, 0 .. 16*cycles_per_fc - 1) */
    uint32_t jitter;         /* uniform +-jitter cycles per edge */
    uint32_t drop_pm;        /* per-mille probability an edge is lost */
    uint32_t noise_per_kbit; /* spurious edges per 1000 bit periods over the
                                whole capture (uniform, independent) */
    uint32_t chatter;        /* extra edges at the carrier rate after every
                                subcarrier edge (1/fc apart) */
    int32_t  drift_ppm;      /* PICC time scale error vs sysclk */
    uint32_t tail_cycles;    /* capture continues this long after EOF */
    uint32_t seed;           /* PRNG seed (0 is remapped) */
} synth14a_cfg_t;

/* Half-bit modulation pattern for SOF, bits (LSB-first packed), EOF.
 * coll_bit >= 0 marks that bit as collided (both halves modulated).
 * Returns the number of halves written (2*(nbits+2)), 0 if max too small. */
uint32_t synth14a_halves(const uint8_t *bits, uint32_t nbits, int32_t coll_bit,
                         uint8_t *halves, uint32_t max);

/* Edges -> PIO words. Returns the word count, 0 on overflow of max_words.
 * *end_cycle (may be NULL) = capture end (frame end + tail_cycles).
 * edges_true (may be NULL, max_words entries) receives the quantised edge
 * times the words encode. */
uint32_t synth14a_words(const synth14a_cfg_t *s, const uint8_t *halves, uint32_t nhalves,
                        uint32_t *words, uint32_t max_words, uint32_t *end_cycle,
                        uint32_t *edges_true);

/* Deterministic PRNG shared with the tests (xorshift32). */
uint32_t synth14a_rand(uint32_t *state);

#endif /* SYNTH14A_H */
