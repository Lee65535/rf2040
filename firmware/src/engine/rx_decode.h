// SPDX-License-Identifier: MIT
/* Reader-RX decode, pure C (docs/m1-design.md §3.3; BEH-CAP-1, BEH-CAP-5,
 * behaviors.md §6.3). Turns PIO period-meter words into rising-edge
 * timestamps, then ISO/IEC 14443-2 Type A PICC->PCD Manchester
 * (fs = fc/16, 106 kbit/s) into data bits. No SDK includes: host-testable
 * (tests/host/test_rx_decode.c).
 *
 * All decision thresholds are PROVISIONAL until oracle captures (test-plan
 * T4) characterise the comparator; they live in rf_rx_cfg_t, not in code.
 */
#ifndef RX_DECODE_H
#define RX_DECODE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"

/* rf_rx_cfg_t.flags */
#define RF_RX14A_STRICT 1u /* disable the "weak half" rule (see below) */

/* Decoder configuration. The first four fields are the m1-design §3.3
 * contract; the trailing fields are an rxdecode extension where 0 always
 * selects the documented default, so a positional 4-field initializer keeps
 * working. */
typedef struct {
    uint32_t count_cycles;      /* sysclk cycles per PIO count (2; = 0.08/fc
                                   at ratio 25, 0.2/fc at ratio 10) */
    uint32_t count_offset;      /* fixed cycles per period word (from .pio) */
    uint32_t cycles_per_fc;     /* RF_SYS_PER_FC (25 | 10, rf_ratio.h) */
    uint32_t halfbit_min_edges; /* edges in a 64/fc half-bit to call it modulated (0 -> 2) */
    /* --- extension (0 = default) --- */
    uint32_t deglitch_cycles;   /* edges closer than this to the previously
                                   accepted edge are ignored (carrier-rate
                                   chatter); 0 -> half a subcarrier period
                                   (8/fc) */
    uint32_t end_cycle;         /* capture length in cycles from enable, if
                                   known: a frame still open there ->
                                   RF_FRAMEERR. 0 = unknown: silence after
                                   the last edge reads as EOF. */
    uint32_t flags;             /* RF_RX14A_* */
} rf_rx_cfg_t;

/* Periods -> rising-edge timestamps in sysclk cycles from capture enable
 * (BEH-CAP-1): period[k] = count_cycles*words[k] + count_offset; word 0 is
 * enable -> first edge, so edge k = sum(period[0..k]). Accumulates in 64
 * bits; stops before the first edge that would not fit in 32 bits. Returns
 * the number of edges written (0 on NULL args). edges_out may alias words
 * (in-place conversion). */
uint32_t rf_rx_edges(const uint32_t *words, uint32_t n, const rf_rx_cfg_t *c,
                     uint32_t *edges_out);

typedef struct {
    uint32_t nbits;    /* decoded data bits (excl. SOF/EOF) */
    int32_t  coll_bit; /* first collided bit index, -1 none */
    uint32_t sof_cycle;/* SOF start, sysclk cycles from capture enable
                          (-> 1/fc: divide by cycles_per_fc, never 25) */
} rf_rx14a_info_t;

/* ISO14443A PICC->PCD Manchester (fs = fc/16, 106 kbit/s): SOF = D,
 * 1 = D (1st half modulated), 0 = E (2nd half), EOF = F (none),
 * both halves = collision. bits_out is LSB-first packed.
 *
 * edges: non-decreasing timestamps (rf_rx_edges output). Per half-bit
 * (64/fc) the decoder counts deglitched edges; a half is modulated when the
 * count >= halfbit_min_edges. Unless RF_RX14A_STRICT, a bit with exactly
 * one edge in one half, none in the other, and that edge on the subcarrier
 * lattice is also accepted (Manchester complementarity; recovers halves that
 * lost edges) unless the following bit is silent (a lone edge just before
 * silence is treated as noise in the EOF). A collision needs >=
 * halfbit_min_edges on-lattice edges in both halves, where a half off the
 * frame lattice also counts if >= halfbit_min_edges + 1 of its edges are
 * coherent among themselves (a second PICC answering up to ~0.4 us later);
 * otherwise the half that has them wins. A collided bit is stored as 1 and decoding continues.
 *
 * Returns RF_OK, RF_COLLISION (frame complete, coll_bit >= 0), RF_NORESP
 * (no SOF / no frame with >= 1 data bit), RF_FRAMEERR (end_cycle known and
 * the frame is still open there), RF_PARAM (NULL / zero cycles_per_fc /
 * decreasing edges / more than max_bits bits). info is filled on every
 * return except NULL info. */
rf_status_t rf_rx14a_decode(const uint32_t *edges, uint32_t n, const rf_rx_cfg_t *c,
                            uint8_t *bits_out, uint32_t max_bits, rf_rx14a_info_t *info);

#endif /* RX_DECODE_H */
