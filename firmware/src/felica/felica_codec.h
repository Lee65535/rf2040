// SPDX-License-Identifier: MIT
/* FeliCa 212/424 kbit/s air codec, pure C (docs/m2c-felica-design.md §4.1, §5.3,
 * §6, §7.1). No SDK includes: built by the firmware and by tests/host
 * (tests/host/test_felica_codec.c, synthfelica.[ch]).
 *
 *   felica_pcd_encode      reader TX: packet -> 10 % ASK actions (32/fc or 16/fc unit)
 *   felica_env_events      reader RX: rf_rx_env.pio words -> absolute events
 *   felica_env_decode      reader RX: events -> packets (multi-frame via *pos)
 *   felica_tag_dec_*       tag RX: falling-edge ticks (rf_rx_pause.pio) ->
 *                          packet, streaming, RF_RAMFUNC
 *   felica_picc_halves     tag TX: packet -> load-modulation halves, RF_RAMFUNC
 *
 * Written fresh (contract §0: all radio code is new). Packets are LEN..data
 * (pkt[0] = LEN counts itself, CRC excluded), as everywhere in src/felica.
 *
 * Time units: reader side in clk_sys cycles (RF_SYS_PER_FC = 25 | 10 per
 * 1/fc, passed as felica_env_cfg_t.cycles_per_fc), tag side in tag ticks
 * (5 per 1/fc at both ratios, rf_ratio.h). Nothing here assumes a ratio.
 *
 * As built (contract §15, "S1"): the decisions this header documents beyond
 * the contract text are marked [O-S1.n] / [D-S1.n] and listed there. */
#ifndef FELICA_CODEC_H
#define FELICA_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "felica_frame.h"
#include "rf_ratio.h"
#include "rf_types.h"

/* ======================= reader TX (§4.1) ======================= */

/* Reader polarity: 0 = level 1 is H (full carrier), level 0 is L (ASK low). */
#ifndef FELICA_PCD_TX_INVERT
#define FELICA_PCD_TX_INVERT 0
#endif
/* [O-S1.3] felica_pcd_encode() rejects preamble_bytes above this (bounds the loop). */
#define FELICA_PCD_PREAMBLE_MAX 64u
/* Worst-case action count for preamble_bytes <= FELICA_PREAMBLE_BYTES: one
 * action per half plus the terminating H half. */
#define FELICA_PCD_ACTIONS_MAX  (2u * 8u * FELICA_WIRE_MAX + 1u)

/* Manchester (behaviors §9.1, MSB first): 1 = H,L; 0 = L,H.
 * H = full carrier (level 1), L = ASK-low (level 0); FELICA_PCD_TX_INVERT
 * swaps H and L inside the frame. Emits the preamble (preamble_bytes x 00),
 * then felica_frame_body(), run-length merged into rf_action_t on a 32/fc
 * or 16/fc unit (ticks = number of halves), terminated by one level-1 half so the
 * last level is 1 (engine rule) [O-S1.3: the terminator is level 1 also when
 * inverted; it merges with a trailing level-1 half]. So the sequence lasts
 * 16 * (preamble_bytes + pkt[0] + 4) + 1 halves; the command end (end of the
 * last CRC bit, §2.1) is ONE half before the end of the actions.
 * Returns the action count, 0 on overflow / bad packet / NULL /
 * preamble_bytes > FELICA_PCD_PREAMBLE_MAX. Flash (reader side). */
size_t felica_pcd_encode(const uint8_t *pkt, uint32_t preamble_bytes,
                         rf_action_t *out, size_t max);

/* ======================= reader RX (§5.3) ======================= */

/* Env-meter gap G default (§5.1): 4/fc. */
#ifndef FELICA_ENV_GAP_NFC
#define FELICA_ENV_GAP_NFC 4u
#endif
/* [O-S1.4] START <-> lattice-point match tolerance, 1/fc (H/4 = 8/fc). */
#ifndef FELICA_ENV_TOL_NFC
#define FELICA_ENV_TOL_NFC 8u
#endif

/* rf_rx_env.pio word (§5.1): bit 31 = kind (1 START, 0 END), bits 30..0 =
 * count since the previous word (or since enable);
 *   cycles = count_cycles * count + (START ? off_start : off_end).
 * Equal to the PIO program's RF_RX_ENV_KIND_START / RF_RX_ENV_COUNT_MASK
 * (checked by tests/host/test_felica_codec.c; this pure header cannot
 * include the generated rf_rx_env.pio.h). The binding fills the formula
 * from rf_capture_env_count_cycles() / _offset_start() / _offset_end()
 * (RF_RX_ENV_COUNT_CYCLES 4, RF_RX_ENV_OFFSET_START 0, _END 9) and gap_cyc
 * with the meter's G_eff = 12 + 4 * rf_rx_env_gap_counts(G) (exact for the
 * 4/fc default at both ratios) [§15 integration I-1]. */
#define FELICA_ENV_WORD_START  0x80000000u
#define FELICA_ENV_COUNT_MASK  0x7FFFFFFFu

typedef struct { uint32_t t_cyc; uint8_t start; } felica_env_ev_t;   /* start: 1 START, 0 END */
typedef struct {
    uint32_t count_cycles, off_start, off_end;  /* meter formula (rf_capture_env_*()) */
    uint32_t gap_cyc;                           /* G used for the capture; 0 -> FELICA_ENV_GAP_NFC/fc */
    uint32_t cycles_per_fc;                     /* RF_SYS_PER_FC; 0 -> RF_SYS_PER_FC */
    uint32_t min_preamble_bits;                 /* 0 -> FELICA_RX_MIN_PREAMBLE_BITS = 16 */
    bool rate424;                               /* 16/fc half instead of 32/fc */
} felica_env_cfg_t;
typedef struct {
    uint32_t first_cyc;     /* first transition of the frame's preamble (slot assignment) [O-S1.5] */
    uint32_t sync_cyc;      /* start of B2 (lattice) */
    uint32_t end_cyc;       /* end of the last CRC bit (lattice) */
    uint32_t preamble_bits; /* zero bits seen before sync */
    uint8_t  inverted;      /* [O-S1.5] 0: "present" (comparator toggling) halves are the
                               tag's load-ON halves ("-"); 1: "present" = load-OFF
                               halves, i.e. the second Manchester half of a 0 bit
                               (the expected case with the threshold just below
                               the idle peak: the unmodulated carrier is present) */
} felica_rx_info_t;

/* words -> absolute events (prefix sums from enable = 0, uint32, no wrap
 * within a capture); returns the event count (min(n, max)). */
uint32_t felica_env_events(const uint32_t *words, uint32_t n, const felica_env_cfg_t *c,
                           felica_env_ev_t *ev_out, uint32_t max);

/* Decode the next frame at or after ev[*pos]. Model [O-S1.4, D-S1.1]:
 *  - a run = START .. END - G (its last rising edge); a lone START (the
 *    capture ended) is a zero-length run. Stray ENDs are ignored. (The
 *    real rf_rx_env counts G from the last HIGH sample, D-S3-1, so END - G
 *    is up to the comparator's high time + 3 clk after the last rising
 *    edge; synthfelica models that and the decoder passes, I-1.)
 *  - half-bit lattice (32/fc) phase from run STARTs: a START within
 *    FELICA_ENV_TOL_NFC of a lattice point is "on" it; the lattice follows
 *    each on-lattice START with gain 1/4. Off-lattice STARTs (noise) are
 *    ignored for phase and presence, and so is a START less than G + H/8
 *    (capped at H/2) after the previous run's last edge: that is a run
 *    split by missed carrier pulses, not a new run.
 *  - a half is "present" if a START is on its start point or runs cover
 *    > 1/2 of it (edge-dense runs).
 *  - Manchester pair (x, y) of a bit: x && y -> error; y -> "second half
 *    present"; x -> "first half present"; neither -> "first half present"
 *    only if the previous bit's second half was present (a run spanning the
 *    bit boundary, whose continuation a sparse comparator cannot show),
 *    else error. So sparse runs (one edge per run) decode from STARTs alone.
 *  - B2 4D searched in both pair alignments and both polarities, with
 *    >= min_preamble_bits zero bits right before it (46-47 accepted, and
 *    fewer). The walk starts at a START (the origin); when both alignments
 *    have failed before sync it restarts at the first START it did not
 *    place on its lattice.
 *  - then LEN, LEN-1 bytes, CRC (MSB first). pkt_out receives LEN..data
 *    (CRC stripped); with max < LEN only max bytes are stored.
 * *pos advances past the frame (first event at/after end_cyc), or past what
 * was examined (first event at/after the failing half; n on RF_NORESP).
 * RF_OK; RF_NORESP (no sync in the remaining events); RF_FRAMEERR (a
 * Manchester pair error after sync, truncated, or LEN < 2); RF_CRCERR;
 * RF_PARAM (max < LEN, NULL arguments, or an unrepresentable half-bit).
 * info (may be NULL) is filled on every return (all zero on RF_NORESP). */
rf_status_t felica_env_decode(const felica_env_ev_t *ev, uint32_t n, uint32_t *pos,
                              const felica_env_cfg_t *c, uint8_t *pkt_out, uint32_t max,
                              felica_rx_info_t *info);

/* ======================= tag RX (§6) ======================= */

#ifndef FELICA_TAG_RX_TOL_TICKS
#define FELICA_TAG_RX_TOL_TICKS 40u    /* 8/fc */
#endif
/* [O-S1.9] _idle: an inter-edge silence longer than 2 bits + tol + this margin
 * is a stall (the margin covers the pause meter's qualification latency). */
#ifndef FELICA_TAG_RX_STALL_MARGIN_TICKS
#define FELICA_TAG_RX_STALL_MARGIN_TICKS FELICA_HALF_TICKS
#endif
#define FELICA_TAG_RX_TOL_MAX   79u    /* < half / 2: lattice classes stay disjoint */

typedef struct {
    uint32_t tol_ticks;            /* FELICA_TAG_RX_TOL_TICKS; 0 -> default, clamped to TOL_MAX */
    uint32_t min_preamble_bits;    /* FELICA_RX_MIN_PREAMBLE_BITS; 0 -> default */
} felica_tag_dec_cfg_t;

/* Streaming state [O-S1.10] (56 B on the RP2040 + the caller's packet buffer). Fields are readable
 * by the caller after DONE / ERR: zeros = preamble zero bits counted before
 * B2, t_first = tick of the first counted preamble edge. */
typedef struct {
    uint8_t  *pkt;
    uint32_t max;
    uint32_t tol, minpre;
    uint32_t t_prev;     /* last accepted edge */
    uint32_t t_first;    /* first edge of the current preamble run */
    uint32_t t_end;      /* end of the last CRC bit (valid once k_end != 0) */
    uint32_t k_prev;     /* half index of t_prev (B2 MSB first half = 0) */
    uint32_t k_end;      /* half index of the frame end, 0 until LEN known */
    uint32_t nb;         /* bits since the B2 MSB */
    uint32_t sreg;       /* received bits, LSB = latest */
    uint32_t zeros;      /* hunt: preamble zeros so far; then: the frame's */
    uint16_t len, crc;
    uint8_t  phase, st, prev_bit, res;
} felica_tag_dec_t;
typedef enum { FELICA_DEC_MORE = 0, FELICA_DEC_DONE, FELICA_DEC_ERR } felica_dec_res_t;

/* Reset for a new frame (hunting for a preamble). c may be NULL (defaults).
 * pkt receives LEN..data (max bytes at most). */
void             felica_tag_dec_start(felica_tag_dec_t *d, const felica_tag_dec_cfg_t *c,
                                      uint8_t *pkt, uint32_t max);
/* t = absolute tick of a qualified falling edge (engine prefix sums, mod
 * 2^32). Rule (§6): bit = 1 iff an edge lies on its mid-bit lattice point
 * (+-tol); a 0's boundary edge must be present iff the previous bit was 0.
 * Lattice: each accepted edge re-anchors it (gain 1), so the tolerance is
 * measured from the previous edge (reader clock drift is tracked) [O-S1.8].
 * Hunt: >= min_preamble_bits edges 320 ticks apart, then a 480-tick gap =
 * the first 1 of B2; B2 4D must follow (else hunt again from that edge).
 * Before B2 4D is complete, any irregularity restarts the hunt (MORE).
 * After it: an off-lattice edge, an interval outside 2..4 halves, or a
 * coding violation -> ERR (status RF_FRAMEERR); so is LEN < 2. The frame
 * completes in _step when its last bit is a 1 (edge at its mid) -> DONE;
 * an edge at/after the frame end lattice point completes it too (DONE or
 * ERR) and is NOT consumed: dec_start again and feed it to the new frame
 * [O-S1.9]. After DONE / ERR, calls return the same result until dec_start.
 * Cost [O-S1.11]: a 6-case lookup, ~206 clk worst on the M0+ (unicorn
 * estimate, -O3), ratio-independent. */
felica_dec_res_t felica_tag_dec_step(felica_tag_dec_t *d, uint32_t t);
/* Called while no edge arrives (now = current tick, from the time base;
 * drain the pause FIFO first): a 0 bit is only known once its mid-bit point
 * + tol has passed without an edge, so the frame's last bits may complete
 * here rather than in _step. Returns DONE once now > t_end + tol, ERR on a
 * stall (> 2 bits + tol + FELICA_TAG_RX_STALL_MARGIN_TICKS since the last
 * edge) inside the frame; before sync a stall just restarts the hunt. */
felica_dec_res_t felica_tag_dec_idle(felica_tag_dec_t *d, uint32_t now);
/* After DONE / ERR: packet length (LEN, 0 if not reached), status (RF_OK /
 * RF_CRCERR / RF_FRAMEERR, RF_PARAM if LEN > max [O-S1.10]; RF_NORESP while
 * still decoding), t_end tick (0 if not reached). Pointers may be NULL.
 * RF_RAMFUNC (S4: called by the tag engine's timed loop, §15 O-S4.6). */
rf_status_t      felica_tag_dec_result(const felica_tag_dec_t *d, uint32_t *len, uint32_t *t_end);

/* ======================= tag TX (§7.1) ======================= */

#ifndef FELICA_PICC_TX_INVERT
#define FELICA_PICC_TX_INVERT 0
#endif
#ifndef FELICA_PICC_PREAMBLE_BITS
#define FELICA_PICC_PREAMBLE_BITS 47u   /* the reference's 46-47 (BEH-FELICA-4) */
#endif
#define FELICA_PICC_PREAMBLE_MAX  48u   /* [O-S1.12] felica_picc_halves() rejects more; fewer accepted */
#define FELICA_PICC_TAIL_HALVES   2u

/* Tag -> reader Manchester (BEH-FELICA-4, MSB first): 0 = "-_" (load on,
 * off), 1 = "_-" ("-" = load on unless FELICA_PICC_TX_INVERT). Emits
 * preamble_bits zero bits (FELICA_PICC_PREAMBLE_BITS default 47, range
 * 40..48 recommended, 0..48 accepted), then felica_frame_body(), then
 * FELICA_PICC_TAIL_HALVES (2) load-off halves (load off also when
 * inverted; the PIO holds its last level on underrun). Halves packed like
 * iso14a_manchester_halves: 32-bit words, bit 0 = first half in time,
 * 1 = load on, unused tail bits 0. Returns nhalves = 2 * (preamble_bits +
 * 8 * (pkt[0] + 4)) + 2, 0 on overflow / bad packet / NULL. RF_RAMFUNC. */
uint32_t felica_picc_halves(const uint8_t *pkt, uint32_t preamble_bits,
                            uint32_t *words, uint32_t max_words);
#define FELICA_PICC_HALVES_MAX  (2u * 8u * FELICA_WIRE_MAX + 2u + 2u*48u)
#define FELICA_PICC_WORDS_MAX   ((FELICA_PICC_HALVES_MAX + 31u) / 32u)

#endif /* FELICA_CODEC_H */
