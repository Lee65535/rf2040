// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 PHY codec, pure C (docs/m2c-iso15693-design.md §2, §4.1,
 * §5.2, §5.3, §6.3, §7.1). No SDK includes: built by the firmware and by
 * tests/host (tests/host/test_iso15693_codec.c, synth15693.[ch]).
 *
 *   iso15693_pcd_encode       reader TX: wire frame -> 100 % ASK OOK actions, 1-of-4 (32/fc unit)
 *   iso15693_pcd_encode_eof   reader TX: a lone EOF (inventory slot / option-flag answer)
 *   iso15693_pcd_encode256    reader TX: 1-of-256 (for the synthesiser / a bench loopback only)
 *   iso15693_rx_starts        reader RX: rf_rx_env words -> START times, in place
 *   iso15693_rx_decode        reader RX: START times (fc/32 single subcarrier, high rate) -> wire bytes
 *   iso15693_tag_dec_*        tag RX: env edges (VCD pauses) -> wire bytes, 1-of-4 and
 *                             1-of-256, streaming, RF_RAMFUNC
 *   iso15693_vicc_chips       tag TX: wire frame -> 16/fc load-modulation chips, high and
 *                             low data rate, RF_RAMFUNC
 *
 * Written fresh from ISO/IEC 15693-2 and the contract (§0: no donor; nothing
 * from GPL readers or any lib/rfal). "Wire" frames are the bytes on the air
 * INCLUDING the CRC (low byte first); this codec never computes or checks a
 * CRC (iso15693_frame.h, slice S2, reuses iso14b_crc*).
 *
 * Time units: 1/fc ("nfc"); reader side in clk_sys cycles (RF_SYS_PER_FC =
 * 25 | 10 per 1/fc, passed as iso15693_rx_cfg_t.cycles_per_fc), tag side in
 * tag ticks (5 per 1/fc at both ratios, rf_ratio.h). Nothing here assumes a
 * ratio.
 *
 * As built (contract §15, "S1"): the decisions this header documents beyond
 * the contract text are marked [O-S1.n] / [D-S1.n] and listed there. S1 does
 * not include iso15693_frame.h (S2): the PHY constants live here under names
 * that do not collide with §3.2's. */
#ifndef ISO15693_CODEC_H
#define ISO15693_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_env_acc.h"
#include "rf_ratio.h"
#include "rf_types.h"

/* ======================= PHY units (§2.1, §2.2) ======================= */

#define ISO15693_PHY_SLOT_NFC      128u     /* VCD pause grid, nominal 100 % pause */
#define ISO15693_PHY_POS_NFC       256u     /* one 1-of-4 / 1-of-256 position */
#define ISO15693_PHY_SYM4_NFC      1024u    /* 1-of-4 symbol (2 bits) */
#define ISO15693_PHY_SYM256_NFC    65536u   /* 1-of-256 symbol (1 byte) */
#define ISO15693_PHY_VCD_SOF_NFC   1024u    /* VCD SOF, both codings */
#define ISO15693_PHY_SOF2_4_NFC    640u     /* second SOF pause after the first, 1-of-4 */
#define ISO15693_PHY_SOF2_256_NFC  896u     /* same, 1-of-256 [std-check] */
#define ISO15693_PHY_FS_NFC        32u      /* VICC subcarrier fc/32 period */
#define ISO15693_PHY_HALF_PERIODS  8u       /* fs periods per half bit, high rate */
#define ISO15693_PHY_VICC_PREFIX_NFC 768u   /* unmodulated SOF prefix, high rate */

/* tag tick grid (5 ticks per 1/fc) */
#define ISO15693_TAG_SLOT_TICKS    (ISO15693_PHY_SLOT_NFC * RF_TAG_TICKS_PER_FC_RATIO)      /* 640 */
#define ISO15693_TAG_SYM4_TICKS    (ISO15693_PHY_SYM4_NFC * RF_TAG_TICKS_PER_FC_RATIO)      /* 5120 */
#define ISO15693_TAG_SYM256_TICKS  (ISO15693_PHY_SYM256_NFC * RF_TAG_TICKS_PER_FC_RATIO)    /* 327680 */
#define ISO15693_TAG_SOF2_4_TICKS  (ISO15693_PHY_SOF2_4_NFC * RF_TAG_TICKS_PER_FC_RATIO)    /* 3200 */
#define ISO15693_TAG_SOF2_256_TICKS (ISO15693_PHY_SOF2_256_NFC * RF_TAG_TICKS_PER_FC_RATIO) /* 4480 */
#define ISO15693_TAG_ORIGIN_TICKS  (ISO15693_PHY_VCD_SOF_NFC * RF_TAG_TICKS_PER_FC_RATIO)   /* 5120 */

/* Codec-local frame bounds (S1). S4 static-asserts ISO15693_WIRE_MAX ==
 * ISO15693_VCD_TX_MAX and ISO15693_VICC_WIRE_MAX(_LOW) == ISO15693_VICC_TX_MAX(_LOW) + 2. */
#define ISO15693_WIRE_MAX          64u      /* VCD frame incl. CRC */
#define ISO15693_VICC_WIRE_MAX     162u     /* VICC answer incl. CRC, high rate */
#define ISO15693_VICC_WIRE_MAX_LOW 40u      /* same, low rate */

/* ======================= rf2040 defaults (§2.3) ======================= */

#define ISO15693_PCD_TX_UNIT_NFC   32u      /* reader TX unit Q; == RF_ENGINE_RX_UNIT_NFC (asserted in S4) */
#define ISO15693_Q_PER_SLOT        (ISO15693_PHY_SLOT_NFC / ISO15693_PCD_TX_UNIT_NFC)   /* 4 */

#ifndef ISO15693_PCD_PAUSE_Q
#define ISO15693_PCD_PAUSE_Q       4u       /* 128/fc; RF2040_ISO15693_TX_PAUSE_CYCLES=96 selects 3 */
#endif
#ifndef ISO15693_PCD_TERM_Q
#define ISO15693_PCD_TERM_Q        4u       /* carrier after the EOF pause slot; fixed */
#endif
#ifndef ISO15693_PCD_EOF_LEAD_Q
#define ISO15693_PCD_EOF_LEAD_Q    131u     /* >= 4192/fc carrier before a lone EOF pause; range 8..1024 */
#endif
#ifndef ISO15693_ENV_GAP_NFC
#define ISO15693_ENV_GAP_NFC       4u       /* reader env gap: G_eff 100 clk @25, 40 clk @10 */
#endif
#ifndef ISO15693_RX_LOCK_PULSES
#define ISO15693_RX_LOCK_PULSES    16u
#endif
#ifndef ISO15693_RX_HALF_MIN
#define ISO15693_RX_HALF_MIN       4u       /* occupied slots of 8 for "modulated" */
#endif
#ifndef ISO15693_TAG_ENV_GAP_TICKS
#define ISO15693_TAG_ENV_GAP_TICKS 200u     /* g 47, G_eff 200: lows < 191 ticks never end a run */
#endif
#ifndef ISO15693_TAG_TOL4_TICKS
#define ISO15693_TAG_TOL4_TICKS    240u     /* 48/fc */
#endif
#ifndef ISO15693_TAG_TOL256_TICKS
#define ISO15693_TAG_TOL256_TICKS  280u     /* 56/fc; 1-of-256, round(pos/640) <= 3 */
#endif
#ifndef ISO15693_TAG_TOL256_FAR_TICKS
#define ISO15693_TAG_TOL256_FAR_TICKS 560u  /* 112/fc; 1-of-256 nearest odd slot, s >= 4 */
#endif
#ifndef ISO15693_TAG_SPIKE_TICKS
#define ISO15693_TAG_SPIKE_TICKS   160u     /* 32/fc */
#endif
#ifndef ISO15693_TAG_PAUSE_MAX_TICKS
#define ISO15693_TAG_PAUSE_MAX_TICKS 1280u  /* 256/fc: a longer low is a field gap */
#endif
#ifndef ISO15693_TAG_DEC_LAG_TICKS
#define ISO15693_TAG_DEC_LAG_TICKS 4u
#endif
/* [D-S1.3] lone EOF qualification. LEAD: carrier the decoder has seen before
 * the pause (the longest carrier inside a 1-of-4 frame is 1664/fc = 8320
 * ticks; ISO puts >= t2 4192/fc before a lone EOF, the rf2040 VCD 131 Q).
 * QUIET: no fall after it for 1920/fc + tol4 (the latest first data fall after
 * an SOF pause, 1-of-4, so a missed SOF pause cannot pass for a lone EOF). */
#ifndef ISO15693_TAG_LONE_LEAD_TICKS
#define ISO15693_TAG_LONE_LEAD_TICKS  10240u  /* 2048/fc */
#endif
#ifndef ISO15693_TAG_LONE_QUIET_TICKS
#define ISO15693_TAG_LONE_QUIET_TICKS 9840u   /* 1968/fc: decided at f0 + 9840 + G_eff + lag = f0 + 10044 */
#endif
#define ISO15693_VICC_CHIP_NFC     16u      /* one chip = half an fs period */
#ifndef ISO15693_VICC_TAIL_CHIPS
#define ISO15693_VICC_TAIL_CHIPS   2u       /* load off; replaces the EOF's trailing 24 nc */
#endif

/* accepted ranges; every §2.3 default is asserted inside its range (an
 * out-of-range -D override fails the build instead of making calls return 0) */
#define ISO15693_PCD_PAUSE_Q_MIN     3u
#define ISO15693_PCD_PAUSE_Q_MAX     4u
#define ISO15693_PCD_EOF_LEAD_Q_MIN  8u
#define ISO15693_PCD_EOF_LEAD_Q_MAX  1024u
_Static_assert(ISO15693_PCD_TX_UNIT_NFC * ISO15693_Q_PER_SLOT == ISO15693_PHY_SLOT_NFC, "Q grid");
_Static_assert(ISO15693_PCD_PAUSE_Q >= ISO15693_PCD_PAUSE_Q_MIN && ISO15693_PCD_PAUSE_Q <= ISO15693_PCD_PAUSE_Q_MAX,
               "ISO15693_PCD_PAUSE_Q out of range (3..4)");
_Static_assert(ISO15693_PCD_TERM_Q == 4u, "ISO15693_PCD_TERM_Q is fixed at 4 (rx_delay counts from it, §2.4)");
_Static_assert(ISO15693_PCD_EOF_LEAD_Q >= ISO15693_PCD_EOF_LEAD_Q_MIN &&
                   ISO15693_PCD_EOF_LEAD_Q <= ISO15693_PCD_EOF_LEAD_Q_MAX,
               "ISO15693_PCD_EOF_LEAD_Q out of range (8..1024)");
_Static_assert(ISO15693_ENV_GAP_NFC >= 2u && ISO15693_ENV_GAP_NFC <= 12u, "ISO15693_ENV_GAP_NFC out of range (2..12)");
_Static_assert(ISO15693_RX_LOCK_PULSES >= 8u && ISO15693_RX_LOCK_PULSES <= 24u,
               "ISO15693_RX_LOCK_PULSES out of range (8..24: the SOF burst has 24)");
_Static_assert(ISO15693_RX_HALF_MIN >= 2u && ISO15693_RX_HALF_MIN <= 8u, "ISO15693_RX_HALF_MIN out of range (2..8)");
_Static_assert(ISO15693_TAG_ENV_GAP_TICKS >= 12u && ISO15693_TAG_ENV_GAP_TICKS < 405u,
               "ISO15693_TAG_ENV_GAP_TICKS out of range (12..404: a 81/fc pause must end a run)");
_Static_assert(ISO15693_TAG_TOL4_TICKS >= 40u && ISO15693_TAG_TOL4_TICKS < 320u,
               "ISO15693_TAG_TOL4_TICKS out of range (40..319: < half a slot)");
_Static_assert(ISO15693_TAG_TOL256_TICKS >= 40u && ISO15693_TAG_TOL256_TICKS < 320u,
               "ISO15693_TAG_TOL256_TICKS out of range (40..319: EOF sits 640 ticks from s = 1, 3)");
_Static_assert(ISO15693_TAG_TOL256_FAR_TICKS >= ISO15693_TAG_TOL256_TICKS &&
                   ISO15693_TAG_TOL256_FAR_TICKS < 640u,
               "ISO15693_TAG_TOL256_FAR_TICKS out of range (tol256..639: odd slots are 1280 apart)");
_Static_assert(ISO15693_TAG_SPIKE_TICKS >= 1u && ISO15693_TAG_SPIKE_TICKS < 405u,
               "ISO15693_TAG_SPIKE_TICKS out of range");
_Static_assert(ISO15693_TAG_PAUSE_MAX_TICKS >= 640u && ISO15693_TAG_PAUSE_MAX_TICKS <= 2560u,
               "ISO15693_TAG_PAUSE_MAX_TICKS out of range (640..2560)");
_Static_assert(ISO15693_TAG_DEC_LAG_TICKS <= 64u, "ISO15693_TAG_DEC_LAG_TICKS out of range");
_Static_assert(ISO15693_TAG_LONE_LEAD_TICKS >= 1664u * RF_TAG_TICKS_PER_FC_RATIO + 640u + ISO15693_TAG_ENV_GAP_TICKS +
                                                   ISO15693_TAG_DEC_LAG_TICKS &&
                   ISO15693_TAG_LONE_LEAD_TICKS <= 16384u,
               "ISO15693_TAG_LONE_LEAD_TICKS out of range (> in-frame carrier + a pause + G + lag; <= 16384 < t2)");
_Static_assert(ISO15693_TAG_LONE_QUIET_TICKS >= 1920u * RF_TAG_TICKS_PER_FC_RATIO + ISO15693_TAG_TOL4_TICKS &&
                   ISO15693_TAG_LONE_QUIET_TICKS >= ISO15693_TAG_SOF2_256_TICKS + ISO15693_TAG_TOL256_TICKS &&
                   ISO15693_TAG_LONE_QUIET_TICKS <= 12800u,
               "ISO15693_TAG_LONE_QUIET_TICKS out of range (1920/fc + tol4 .. 12800: t1 budget, §2.5)");
_Static_assert(ISO15693_VICC_TAIL_CHIPS >= 2u && ISO15693_VICC_TAIL_CHIPS <= 48u &&
                   (ISO15693_VICC_TAIL_CHIPS & 1u) == 0u,
               "ISO15693_VICC_TAIL_CHIPS: even, 2..48 (<= the EOF's 24 nc)");

/* ======================= reader TX (§4.1) ======================= */

typedef struct { uint8_t pause_q; uint16_t lead_q; } iso15693_pcd_tx_t;   /* 0 fields -> defaults */

#define ISO15693_PCD_ACTIONS_MAX (8u * ISO15693_WIRE_MAX + 8u)              /* 520 */

/* 1-of-4, 100 % ASK OOK (level 1 = carrier, level 0 = pause), unit 32/fc
 * (no TOP retarget). Every pause sits in a 4-Q slot on the 128/fc grid and
 * takes its first pause_q units (a 3-Q pause rises 32/fc earlier, the rest
 * of its slot is carrier) [O-S1.1]. Sequence: SOF (pause slots at 0 and 20
 * Q, 32 Q), per byte 4 symbols of 32 Q, least significant pair first,
 * value v -> pause slot at 8 v + 4 Q; EOF: 8 Q carrier, the pause slot,
 * then the ISO15693_PCD_TERM_Q 4-unit carrier terminator. Run-length merged
 * (adjacent actions differ in level). Total 32 + 128 n + 16 units =
 * iso15693_pcd_tx_nfc(n) / 32, whatever pause_q is; the EOF pause rises
 * 4 + (4 - pause_q) units before the action end (4 with the default).
 * 8 n + 6 actions. cfg NULL or 0 fields -> §2.3 defaults (lead_q unused
 * here). Returns the action count; 0 if wire/out is NULL, n == 0, n >
 * ISO15693_WIRE_MAX, pause_q out of 3..4, or max too small. Flash. */
size_t   iso15693_pcd_encode(const uint8_t *wire, size_t n, const iso15693_pcd_tx_t *cfg,
                             rf_action_t *out, size_t max);
/* A lone EOF: lead_q units of carrier, the pause slot, the terminator: 3
 * actions (lead_q + 8 units). lead_q range 8..1024. Same errors. Flash. */
size_t   iso15693_pcd_encode_eof(const iso15693_pcd_tx_t *cfg, rf_action_t *out, size_t max);
/* 1-of-256 [std-check]: SOF pause slots at 0 and 28 Q (32 Q); per byte one
 * symbol of 2048 Q with the pause slot at 8 k + 4 Q; EOF as 1-of-4. Pause
 * width ISO15693_PCD_PAUSE_Q. 2 n + 6 actions, 32 + 2048 n + 16 units. Not
 * bounded by the engine cap (the synthesiser feeds it to the tag decoder).
 * Same errors (n <= ISO15693_WIRE_MAX). Flash. */
size_t   iso15693_pcd_encode256(const uint8_t *wire, size_t n, rf_action_t *out, size_t max);
/* 1024 + 4096 n + 512 (1-of-4 frame); n = 0 -> a lone EOF with the default
 * lead: ISO15693_PCD_EOF_LEAD_Q * 32 + 256. */
uint32_t iso15693_pcd_tx_nfc(size_t n);

/* ======================= reader RX (§5.3) ======================= */

/* In place: raw rf_rx_env words -> START times (clk_sys, prefix sums from
 * the enable = 0, rf_env_acc_step). A START less than merge_cyc after the
 * previous END is a split run and is dropped. Returns the START count
 * (<= nwords); buf[0 .. count) hold the times. NULL buf -> 0. Flash. */
uint32_t iso15693_rx_starts(uint32_t *buf, uint32_t nwords, uint32_t count_cycles,
                            uint32_t off_start, uint32_t off_end, uint32_t merge_cyc);

typedef struct {
    uint32_t cycles_per_fc;  /* RF_SYS_PER_FC; 0 -> default */
    uint32_t half_min;       /* occupied slots of 8 for M; 0 -> ISO15693_RX_HALF_MIN */
    uint32_t lock_pulses;    /* 0 -> ISO15693_RX_LOCK_PULSES */
} iso15693_rx_cfg_t;
typedef struct {
    uint32_t sof_cyc;    /* grid anchor: slot-0 centre of the SOF burst's first half (a START time) */
    uint32_t eof_cyc;    /* end of the EOF's last fs period (last slot centre + P/2) */
    uint32_t viol_bit;   /* first Manchester violation (bit index from the first data bit), UINT32_MAX if none */
    uint32_t starts;     /* STARTs considered (n) */
} iso15693_rx_info_t;

/* Decode one VICC frame (high rate, one subcarrier) from START times t[0..n)
 * (clk_sys, increasing). Contract §5.3 with P = 32/fc, slot j of half h
 * centred at O + P (8 h + j), these as-built choices [O-S1.2..O-S1.5]:
 *  - lock: a chain of >= lock_pulses STARTs with intervals P +- 6/fc, one
 *    missed period (2 P +- 6/fc) counted as two; a START less than
 *    2 P - 6/fc after the chain end and off the grid is skipped (noise, an
 *    unmerged split); a longer pause restarts the chain. Phase = mean
 *    residue (wrapped to +-P/2) against the chain's first START.
 *  - SOF anchor: O = phase - k P, k in -2..+2 (0, 1, -1, 2, -2 on ties),
 *    maximising matched slots of the template M M M U M; it must classify
 *    as M M M U M (else RF_FRAMEERR).
 *  - halves: occupied slots (>= 1 START within +-P/2 of the centre); M if
 *    >= half_min, U if <= 1, weak otherwise. (M, weak) / (weak, M) decode
 *    with the weak half as U; (weak, weak) is (M, M); (U, weak) / (weak, U)
 *    are (U, U).
 *  - bits LSB first; per bit the phase moves by 1/4 of the mean error of
 *    the M half's STARTs within +-P/4 of their slot centres.
 *  - EOF at a byte boundary: halves M U M M M followed by THREE halves with
 *    <= 1 occupied slot (the EOF's 24 nc; a window cut there reads the
 *    same) -> RF_OK (>= 1 byte) or RF_FRAMEERR (no byte).
 *  - a violation, (M, M) or (U, U), followed by a START at or after the end
 *    of its second half -> RF_COLLISION; with no later START -> RF_FRAMEERR
 *    (truncated: a window cut mid-frame or mid-EOF; [D-S1.2] also for
 *    (M, M), which §5.3 always calls a collision). viol_bit = its index.
 *  - > max bytes -> RF_OVERFLOW, *len = max.
 * CRC not checked. RF_NORESP (no lock and no chain of >= 8 STARTs: nothing
 * modulated; *len 0), RF_FRAMEERR also when there is no lock but a chain of
 * >= 8 STARTs [D-S1.1: two VICCs 16/fc apart cancel the SOF and every
 * agreeing bit; their disagreeing bits alternate the START phase by P/2 per
 * half, so no 16-chain exists, but the slot is not empty], RF_PARAM (NULL
 * t/c/wire/len, or clock and input count too large for signed timing).
 * *len = bytes stored also on errors. info may be NULL. */
rf_status_t iso15693_rx_decode(const uint32_t *t, uint32_t n, const iso15693_rx_cfg_t *c,
                               uint8_t *wire, uint32_t max, uint32_t *len, iso15693_rx_info_t *info);

/* ======================= tag RX (§6.3) ======================= */

typedef struct {
    uint32_t gap_ticks;        /* G_eff (200) */
    uint32_t tol4_ticks;       /* 240 */
    uint32_t tol256_ticks;     /* 280: 1-of-256 slots s <= 3 (EOF neighbours) [O-S1.10] */
    uint32_t tol256_far_ticks; /* 560: 1-of-256, nearest odd slot s >= 5 (< 640) */
    uint32_t spike_ticks;      /* 160 */
    uint32_t pause_max_ticks;  /* 1280 */
} iso15693_tag_dec_cfg_t;      /* NULL or 0 fields -> §2.3 defaults */
typedef enum { ISO15693_DEC_MORE = 0, ISO15693_DEC_EOF, ISO15693_DEC_DONE,
               ISO15693_DEC_LONE_EOF, ISO15693_DEC_ERR } iso15693_dec_res_t;

/* Streaming state [O-S1.6]: plain struct, no heap, 64 B on the RP2040 + the
 * caller's buffer; states are one-hot bits tested with '&' (14B O-S1.6). */
typedef struct {
    uint8_t  *buf;
    uint32_t max, n;           /* buffer size, bytes stored */
    uint32_t gap, tol4, tol256, tolfar, spike, pmax;
    uint32_t t_fall;           /* last confirmed fall (P0 / SOF2: f0; ERR: the fall that caused it) */
    uint32_t t_rise;           /* last confirmed rise (SOF2: r0; DONE / LONE_EOF: t_eof_rise) */
    uint32_t g;                /* DATA: origin of the next symbol */
    uint32_t t_pend;           /* pending (unconfirmed) raw edge */
    uint32_t t_hi;             /* HUNT: start of the carrier this decoder has seen [D-S1.3] */
    uint8_t  st, lvl, pend, status, fl, coding, k, acc;   /* fl: internal flag bits */
} iso15693_tag_dec_t;

/* [D-S4.1] Decoder state for the S4 engine (one-hot, == the private TD_* values, static-asserted in
 * iso15693_codec.c): IN_FRAME = an SOF was accepted and the frame is not final yet (DATA or the EOF
 * pause): an env overrun there loses a frame (vicc_frame_error), anywhere else it is a plain restart
 * (§11 step 2); HUNT with no pending edge = idle carrier (the engine may restart the env meter or end
 * a run there). Always inline (no call from the SRAM loop). */
#define ISO15693_TAG_DEC_ST_HUNT     1u
#define ISO15693_TAG_DEC_ST_IN_FRAME (8u | 16u)   /* TD_DATA | TD_EOF */
static inline __attribute__((always_inline)) bool iso15693_tag_dec_in_frame(const iso15693_tag_dec_t *d)
{
    return (d->st & ISO15693_TAG_DEC_ST_IN_FRAME) != 0u;
}
static inline __attribute__((always_inline)) bool iso15693_tag_dec_idle_hunt(const iso15693_tag_dec_t *d)
{
    return d->st == ISO15693_TAG_DEC_ST_HUNT && d->pend == 0u;
}

/* Reset for a new frame (hunting for an SOF). c may be NULL (defaults). buf
 * receives the wire bytes (CRC included), max bytes at most. RF_RAMFUNC. */
void iso15693_tag_dec_start(iso15693_tag_dec_t *d, const iso15693_tag_dec_cfg_t *c, uint8_t *buf,
                            uint32_t max);
/* A raw env edge, in time order: rise = START (t = its time), fall = END
 * (t = T_END - G_eff). Spike filter as 14B O-S1.8: an edge is pending until
 * the opposite edge has not come for spike_ticks; a sooner opposite edge
 * cancels both (a short high inside a pause keeps the earlier fall; a short
 * low is ignored). Confirmed transitions drive §6.3:
 *   HUNT -fall-> P0 -rise-> SOF2 -fall-> DATA (1-of-4: d = 3200 +- tol4;
 *   1-of-256: d = 4480 +- tol256; any other d: P0 := this pause) ... the
 *   s = 2 fall at a byte boundary (>= 1 byte) -> EOF (bytes final, returned
 *   ONCE) -> its rise -> DONE (t_eof_rise = the rise).
 *   LONE_EOF (t_eof_rise = r0) [D-S1.3]: SOF2 with no fall up to f0 +
 *   ISO15693_TAG_LONE_QUIET_TICKS (9840), and the P0 fall came after >=
 *   ISO15693_TAG_LONE_LEAD_TICKS (10240) of carrier seen by THIS decoder:
 *   since its last rise, or since its first call (a fresh decoder knows
 *   nothing before that; _idle(now) counts from now - gap_ticks - LAG). A
 *   P0 with too little carrier before it never becomes LONE_EOF (back to
 *   HUNT at f0 + QUIET); a fall before f0 + QUIET is the new P0. So a
 *   decoder (re)started inside a 1-of-4 frame, or one that missed one or both
 *   SOF pauses, never reports LONE_EOF on a pause of that frame (1-of-256:
 *   see §15 D-S1.3 for the residual). A field gap restarts the carrier.
 * [O-S1.7] A low longer than pause_max_ticks: back to HUNT (silently) while
 * in P0 (no frame started yet), ERR from SOF2 on (a field gap: caught by the
 * timeout once the low lasted pause_max_ticks + 2, by the rise check at
 * exactly + 1). A rise with no prior fall is ignored (in HUNT the carrier
 * starts there: the decoder was started inside a pause).
 * Re-feed rule (S4, §11 step 6) [O-S1.11]: a fall is pending until the next
 * edge or _idle confirms it, so a result can surface one call late. An _edge
 * call that returns DONE / LONE_EOF / ERR (the first final result) has NOT
 * used its edge: feed it to the next decoder. On ERR, first feed the fall
 * that caused it, if iso15693_tag_dec_err_fall() reports one (a bad data
 * position / symbol / EOF; it can be the next request's first SOF pause
 * after a lost EOF), then that edge. After DONE / LONE_EOF / ERR every call
 * returns the same until _start. If one call both recognises the EOF and
 * completes, it returns EOF and the next call DONE. O(1) per call, no
 * division; <= 200 clk per call at 10·fc (m0sim S5; [D-S5.1] a confirmed data
 * fall takes a fast path in _edge and _idle, §15 S5). RF_RAMFUNC. */
iso15693_dec_res_t iso15693_tag_dec_edge(iso15693_tag_dec_t *d, uint32_t t, bool rise);
/* No edge up to `now` (env FIFO drained): every env word with prefix-sum time
 * <= now has been delivered, so a fall is known up to now - gap_ticks -
 * ISO15693_TAG_DEC_LAG_TICKS and a rise up to now - LAG. Confirms a pending
 * edge, runs the timeouts (LONE_EOF not before f0 + LONE_QUIET + gap + LAG =
 * f0 + 10044 ticks with the defaults [D-S1.3]; missing symbol; long pause).
 * [D-S5.1] A call that confirms a data fall returns after the symbol step:
 * the timeouts up to `now` run in the next call (same decode, one call
 * later). RF_RAMFUNC. */
iso15693_dec_res_t iso15693_tag_dec_idle(iso15693_tag_dec_t *d, uint32_t now);
/* After ERR: true and *t = the fall that caused it (a data fall at a bad
 * position, an even slot other than the EOF, an EOF mid-byte or with no
 * byte); false for every other ERR (timeouts: missing symbol, field gap;
 * overflow) and before ERR. S4 feeds that fall to the next decoder first
 * [O-S1.11]. t may be NULL. RF_RAMFUNC. */
bool iso15693_tag_dec_err_fall(const iso15693_tag_dec_t *d, uint32_t *t);
/* RF_OK once the EOF is recognised (len final; t_eof_rise 0 until DONE) and
 * after LONE_EOF (len 0, t_eof_rise = r0); RF_FRAMEERR / RF_OVERFLOW after
 * ERR (len = bytes stored); RF_NORESP while decoding. coding: 4 (1-of-4, also
 * before DATA and for LONE_EOF) or 0 (1-of-256). Pointers may be NULL.
 * RF_RAMFUNC. */
rf_status_t iso15693_tag_dec_result(const iso15693_tag_dec_t *d, uint32_t *len, uint32_t *t_eof_rise,
                                    uint8_t *coding);

/* ======================= tag TX (§7.1) ======================= */

#define ISO15693_VICC_CHIPS(n, low)  ((low) ? (512u + 1024u * (uint32_t)(n) + 320u + ISO15693_VICC_TAIL_CHIPS) \
                                            : (128u + 256u * (uint32_t)(n) + 80u + ISO15693_VICC_TAIL_CHIPS))
#define ISO15693_VICC_WORDS(n, low)  ((ISO15693_VICC_CHIPS(n, low) + 31u) >> 5)
#define ISO15693_VICC_WORDS_MAX      1307u   /* max(WORDS(162,0)=1303, WORDS(40,1)=1307) */
_Static_assert(ISO15693_VICC_WORDS_MAX >= ISO15693_VICC_WORDS(ISO15693_VICC_WIRE_MAX, 0) &&
                   ISO15693_VICC_WORDS_MAX >= ISO15693_VICC_WORDS(ISO15693_VICC_WIRE_MAX_LOW, 1),
               "ISO15693_VICC_WORDS_MAX too small");
_Static_assert(ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX, 0) <= 65535u &&
                   ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) <= 65535u,
               "nchips must fit the HAL's 16-bit chip count");

/* Chip = 16/fc, 1 = load on, one fs period = chips (1, 0). High rate: SOF =
 * 24 nc, 24 fs, 8 nc, 8 fs (chip 0 = the start of the unmodulated prefix =
 * t1); bit 0 = 8 fs + 8 nc, bit 1 = 8 nc + 8 fs, LSB first; EOF = 8 fs, 8 nc,
 * 24 fs, then ISO15693_VICC_TAIL_CHIPS load-off chips instead of the trailing
 * 24 nc. Low rate: every count x 4. Packed LSB first (bit 0 of word 0 =
 * chip 0); tail and unused bits 0; exactly ceil(nchips / 32) words written.
 * Returns nchips = ISO15693_VICC_CHIPS(n, low_rate); 0 if wire/words NULL,
 * n == 0, n > (low_rate ? ISO15693_VICC_WIRE_MAX_LOW : ISO15693_VICC_WIRE_MAX),
 * or max_words < ISO15693_VICC_WORDS(n, low_rate). RF_RAMFUNC. */
uint32_t iso15693_vicc_chips(const uint8_t *wire, size_t n, bool low_rate,
                             uint32_t *words, uint32_t max_words);

#endif /* ISO15693_CODEC_H */
