// SPDX-License-Identifier: MIT
/* Tag-on 14A sniff decoder (docs/m3-design.md §8.2; M3-S6). Pure C: no SDK, no libc, no division
 * helper, no 64-bit multiply (host-tested in tests/host/test_sniff14a_dec.c, budget-measured in m0sim
 * on the app ELF: tools/m0sim/check_sniff.py).
 *
 * Inputs: the two meter rings the firmware glue (src/sniff/sniff14a.c) arms, both started back to
 * back (rf_sniff_meters_start), so both count from the same enable (cross-block skew a few clk_sys):
 *  - reader->tag: PIO1 SM0 rf_rx_pause words (one per qualified pause; interval_ticks = 2 w + 5, ticks of
 *    1/(5 fc), word 0 = enable -> first pause), moved by a DMA write ring into `pw` (D-S6.1);
 *  - tag->reader: PIO0 SM1 rf_rx_env words (START/END runs, env_edges.h), moved by the existing env DMA
 *    channel in write-ring mode into `env`.
 * Positions are free-running word counters (mod 2^32): the caller passes the DMA's absolute write
 * positions (0xFFFFFFFF - TRANS_COUNT); this module keeps the read positions.
 *
 * Decoding:
 *  - pause starts -> rf_tag14a_dec_start / _step / _finish (tag_rx_decode.h; ticks are exactly its
 *    input); a reader frame ends after RF_TAG14A_EOF_SILENCE_NFC (288/fc) without a pause;
 *  - pause starts (ticks x cycles_per_tick -> clk_sys since the enable) also gate the env channel
 *    (rf_env_edge_pause, RF_ENV_EDGE_WAIT_PAUSES);
 *  - env words -> rf_env_to_edges -> per burst rf_rx14a_decode at ratio 25 or a single-pass
 *    Manchester decoder at ratio 10 (docs/sniff-r10.md), edges in clk_sys;
 *  - one rf_sniff_rec_t per accepted frame (sniff_rec.h): t_nfc = the frame's SOF in 1/fc since the
 *    sniff start (decoder time base + the meter restart time t0), bit0 dir, bit1 CRC_OK (whole bytes,
 *    >= 3, CRC_A right), bit2 PAR_ERR (rf_sniff_pack_14a), bit3 OVERFLOW (ring), bit4 TRUNC, and the
 *    S6 additions [inf] bit5 RF_SNIFF_F_ERR (decoder error: Miller coding / lattice error for a reader
 *    frame, RF_FRAMEERR for a card frame; the bits are those decoded up to the error) and bit6
 *    RF_SNIFF_F_COLL (rf_rx14a_decode RF_COLLISION: a collided bit is stored as 1). A burst or pause run
 *    that holds no frame (RF_NORESP) is not recorded. Ratio 10 additionally limits output to
 *    public polling, selection and test reads, including their matched replies.
 *  - Split anticollision: after a reader SELECT/ANTICOLLISION frame (93 / 95 / 97, NVB) whose NVB names
 *    a partial byte (NVB & 7 = r != 0), the next card frame is packed with first_bits = 8 - r
 *    (rf_sniff_pack_14a; ISO/IEC 14443-3 split byte).
 *
 * Record order. Frames are recorded in time order across the two channels: a reader frame closes at
 * (last pause + 288/fc) and a card burst at (last edge + 384/fc); before a reader frame is recorded
 * the env channel is advanced up to its close time, and the env channel only advances up to the time
 * the pause channel is known to be complete (WAIT_PAUSES horizon, env_edges.h). For legal 14A traffic
 * (frames never overlap) records come out sorted by t_nfc.
 *
 * Time ("now"). rf_sniff_dec_poll takes `now` = clk_sys since the current meter enable up to which both
 * rings are known to be complete (the caller samples the clock BEFORE the DMA positions and subtracts
 * a margin). Only `now` closes a frame that is followed by silence.
 */
#ifndef SNIFF14A_DEC_H
#define SNIFF14A_DEC_H

#include <stdbool.h>
#include <stdint.h>

#include "env_edges.h"
#include "rf_ratio.h"
#include "rx_decode.h"
#include "sniff_rec.h"
#include "tag_rx_decode.h"

/* rf_sniff_rec_t.flags additions [inf] (D-S6.4) */
#define RF_SNIFF_F_ERR    0x20u   /* bit5: decoder error, bits up to the error */
#define RF_SNIFF_F_COLL   0x40u   /* bit6: card frame with a collision (rf_rx14a_decode RF_COLLISION) */

/* rf_sniff_rec_t.proto addition [inf] (tag-off sniff, D-S6.5): one record per reader AUTH attempt */
#define RF_SNIFF_PROTO_MF1_AUTH 2u
/* data of a RF_SNIFF_PROTO_MF1_AUTH record (nbits = 120): */
#define RF_SNIFF_AUTH_BYTES   15u
#define RF_SNIFF_AUTH_OK      0x01u   /* data[2] bit0: the emulated card accepted {ar} ({at} sent) */
#define RF_SNIFF_AUTH_NESTED  0x02u   /* data[2] bit1: nested authentication */
/*   data[0] AUTH command (0x60 key A, 0x61 key B), data[1] block, data[2] RF_SNIFF_AUTH_*,
 *   data[3..6] nt, data[7..10] {nr}, data[11..14] {ar}, each big-endian = on-air byte order. */

typedef struct {
    uint32_t cycles_per_fc;     /* RF_SYS_PER_FC (25 | 10) */
    uint32_t cycles_per_tick;   /* RF_SYS_PER_TAG_TICK (5 | 2): pause-meter tick -> clk_sys */
    uint32_t env_count_cycles;  /* RF_RX_ENV_COUNT_CYCLES (4) */
    uint32_t env_off_start;     /* RF_RX_ENV_OFFSET_START (0) */
    uint32_t env_off_end;       /* RF_RX_ENV_OFFSET_END (9) */
    const uint32_t *env;        /* env write ring, env_words (power of two) */
    uint32_t env_words;
    const uint32_t *pw;         /* pause write ring, pw_words (power of two) */
    uint32_t pw_words;
    uint32_t *edges;            /* one card burst's edges */
    uint32_t edges_max;
    uint8_t *tbits;             /* rf_rx14a_decode output (framed bits) */
    uint32_t tbits_max;         /* bits */
    uint32_t *rwords;           /* rf_tag14a_dec words (framed bits) */
    uint32_t rbits_max;         /* bits (a multiple of 32) */
    uint8_t *pk_data;           /* rf_sniff_pack_14a output: RF_SNIFF_NBITS_MAX / 8 bytes */
    uint8_t *pk_par;            /* RF_SNIFF_NBITS_MAX / 64 bytes */
    rf_sniff_ring_t *ring;      /* record ring */
} rf_sniff_dec_cfg_t;

typedef struct {
    uint32_t r_frames, t_frames;   /* frames decoded, before output filtering and record-ring drops */
    uint32_t r_err, t_err;         /* ... with RF_SNIFF_F_ERR */
    uint32_t t_coll;
    uint32_t t_noframe;            /* bursts without a frame (RF_NORESP): enable START, gated rests, noise */
    uint32_t r_noframe;
    uint32_t restarts;             /* rf_sniff_dec_restart calls (meter restarts, overruns) */
    uint32_t env_words, pw_words;  /* words consumed */
} rf_sniff_dec_stats_t;

typedef struct rf_sniff_dec {
    rf_sniff_dec_cfg_t c;
    rf_env_edge_cfg_t ec;
    rf_env_edge_state_t es;
    rf_tag14a_cfg_t tc;
    rf_tag14a_dec_t td;
    rf_rx_cfg_t rc;
    uint32_t env_rd, pw_rd;        /* absolute read positions */
    uint64_t t0;                   /* clk_sys of the current meter enable since the sniff start */
    uint64_t now;                  /* both rings complete up to here (max of the polls' now) */
    uint64_t p_abs;                /* last fed pause, clk_sys since the enable */
    uint32_t p_tick;               /* pause ticks since the enable (mod 2^32) */
    uint32_t r_last_tick;          /* last pause of the open reader frame (ticks) */
    uint64_t r_last_abs;           /* ... clk_sys */
    uint64_t r_sof_abs;            /* SOF of the open reader frame, clk_sys */
    uint32_t eof_ticks, eof_cyc;   /* RF_TAG14A_EOF_SILENCE_NFC in ticks / clk_sys */
    uint8_t  r_open;               /* a reader frame is being decoded */
    uint8_t  split;                /* first_bits for the next card frame (8: none) */
    uint8_t  ok;                   /* rf_sniff_dec_init succeeded */
#if RF_SYS_PER_FC == 10
    uint8_t  reply_crc;            /* require CRC_A on this public reply */
    uint16_t reply_bits;           /* zero unless a public request is awaiting a response */
    uint64_t request_end;          /* last pause of that request, in clk_sys */
#endif
    rf_sniff_dec_stats_t st;
} rf_sniff_dec_t;

/* Fixed configuration -> decoder; positions 0, time base t0 = 0. false: a bad parameter (no ring, ring
 * sizes not powers of two, edge buffer empty, rbits_max < 32, env_count_cycles not a power of two). */
bool rf_sniff_dec_init(rf_sniff_dec_t *d, const rf_sniff_dec_cfg_t *c);

/* Meter restart (idle restart, re-arm, overrun): the rings start again at position 0, the new enable lies
 * t0 clk_sys after the sniff start. Open frames are dropped (a pending overflow is the caller's: it marks
 * the record ring with rf_sniff_ring_mark_overflow on an overrun). */
void rf_sniff_dec_restart(rf_sniff_dec_t *d, uint64_t t0);

/* Consume words up to the absolute write positions env_wr / pw_wr, about max_words in total (env +
 * pause words), with both rings complete up to `now` (clk_sys since the current enable). Records go to
 * c.ring. Returns the words consumed (0: caught up). The caller detects a ring overrun around the call
 * (positions before the call vs the DMA positions after it, ring size).
 * max_words bounds the words read, not the time (M3-S6 review fix, m3-design.md §15.14): closing a reader
 * frame first consumes every env word up to its close time, and a card burst that closes inside the poll is
 * decoded whole (one rf_rx14a_decode over its edges, ~345 clk per edge at ratio 25 in SRAM), so one poll
 * can last as long as the burst's decode (~5 ms for 130 bytes). */
uint32_t rf_sniff_dec_poll(rf_sniff_dec_t *d, uint32_t env_wr, uint32_t pw_wr, uint64_t now,
                           uint32_t max_words);

/* A frame is still open (a reader frame without its EOF silence yet, or a card burst): a meter restart
 * now would cut it. */
static inline bool rf_sniff_dec_busy(const rf_sniff_dec_t *d)
{
    return d->r_open != 0u || d->es.open != 0u;
}

/* clk_sys (64-bit) / cycles_per_fc, low 32 bits (t_nfc wraps after 2^32 / fc = 316 s). Shift-subtract:
 * no division helper (the RP2040 SDK routes `/` to the SIO divider, which m0sim does not model). */
uint32_t rf_sniff_cyc_to_nfc(uint64_t cyc, uint32_t cycles_per_fc);

/* CRC_A (ISO/IEC 14443-3) over d[0..n): the received last two bytes of a frame equal it (LE). */
uint16_t rf_sniff_crc_a(const uint8_t *d, uint32_t n);

#endif /* SNIFF14A_DEC_H */
