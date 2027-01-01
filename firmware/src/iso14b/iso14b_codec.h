// SPDX-License-Identifier: MIT
/* ISO/IEC 14443 Type B 106 kbps PHY codec, pure C (docs/m2c-iso14b-design.md
 * §2.3, §4, §5.2, §5.3, §6.3, §7.1). No SDK includes: built by the firmware
 * and by tests/host (tests/host/test_iso14b_codec.c, synth14b.[ch]).
 *
 *   iso14b_pcd_encode      reader TX: wire frame -> 10 % ASK NRZ-L actions (32/fc unit)
 *   iso14b_env_acc_*       rf_rx_env.pio words -> absolute events (reader and tag)
 *   iso14b_rx_decode       reader RX: env events (BPSK subcarrier) -> wire bytes
 *   iso14b_tag_dec_*       tag RX: env edges (reader NRZ) -> wire bytes, streaming, RF_RAMFUNC
 *   iso14b_picc_chips      tag TX: wire frame -> BPSK load-modulation chips, RF_RAMFUNC
 *
 * Written fresh from ISO/IEC 14443-2/-3 Type B and the contract (§0: no
 * donor, nothing from GPL readers or any lib/rfal). "Wire" frames are the
 * bytes on the air INCLUDING the CRC_B (low byte first); this codec never
 * computes or checks a CRC (iso14b_frame.h, slice S2, does).
 *
 * Time units: 1/fc ("nfc"); reader side in clk_sys cycles (RF_SYS_PER_FC =
 * 25 | 10 per 1/fc, passed as iso14b_rx_cfg_t.cycles_per_fc), tag side in
 * tag ticks (5 per 1/fc at both ratios, rf_ratio.h). Nothing here assumes a
 * ratio.
 *
 * As built (contract §15, "S1"): the decisions this header documents beyond
 * the contract text are marked [O-S1.n] / [D-S1.n] and listed there. S1 does
 * not include iso14b_frame.h (written in parallel by S2): the PHY constants
 * live here under names that do not collide with §3's. */
#ifndef ISO14B_CODEC_H
#define ISO14B_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_ratio.h"
#include "rf_types.h"

/* ======================= PHY units (§2.1) ======================= */

#define ISO14B_PHY_ETU_NFC       128u   /* 1 etu = 128/fc (9.44 us) */
#define ISO14B_PHY_FS_NFC        16u    /* subcarrier period 1/fs = 16/fc */
#define ISO14B_CHIP_NFC          8u     /* one BPSK chip = 1/(2 fs) */
#define ISO14B_CHIPS_PER_ETU     (ISO14B_PHY_ETU_NFC / ISO14B_CHIP_NFC)          /* 16 */
#define ISO14B_CHAR_CHIPS        (10u * ISO14B_CHIPS_PER_ETU)                    /* 160 */
#define ISO14B_PCD_TX_UNIT_NFC   32u    /* reader TX unit Q = 1/4 etu; == RF_ENGINE_RX_UNIT_NFC
                                           (static assert in the S4 binding: rf_engine.h is not pure) */
#define ISO14B_Q_PER_ETU         (ISO14B_PHY_ETU_NFC / ISO14B_PCD_TX_UNIT_NFC)   /* 4 */
#define ISO14B_ETU_TICKS         (ISO14B_PHY_ETU_NFC * RF_TAG_TICKS_PER_FC_RATIO) /* 640 */
#define ISO14B_CHIP_TICKS        (ISO14B_CHIP_NFC * RF_TAG_TICKS_PER_FC_RATIO)    /* 40 */

/* Codec-local frame bound (S1; == ISO14B_FRAME_MAX of iso14b_frame.h, asserted in S4). */
#define ISO14B_WIRE_MAX          256u

/* ======================= rf2040 defaults (§2.3) ======================= */

#ifndef ISO14B_PCD_SOF_LOW_Q
#define ISO14B_PCD_SOF_LOW_Q     42u    /* 10.5 etu */
#endif
#ifndef ISO14B_PCD_SOF_HIGH_Q
#define ISO14B_PCD_SOF_HIGH_Q    10u    /* 2.5 etu */
#endif
#ifndef ISO14B_PCD_EOF_Q
#define ISO14B_PCD_EOF_Q         42u    /* 10.5 etu */
#endif
#ifndef ISO14B_PCD_EGT_Q
#define ISO14B_PCD_EGT_Q         0u     /* range 0..24 */
#endif
#ifndef ISO14B_PICC_TR0_NFC
#define ISO14B_PICC_TR0_NFC      1152u  /* 72/fs, PCD EOF rise -> first TR1 chip */
#endif
#ifndef ISO14B_PICC_TR1_CHIPS
#define ISO14B_PICC_TR1_CHIPS    192u   /* 96/fs */
#endif
#ifndef ISO14B_PICC_SOF0_CHIPS
#define ISO14B_PICC_SOF0_CHIPS   168u   /* 10.5 etu */
#endif
#ifndef ISO14B_PICC_SOF1_CHIPS
#define ISO14B_PICC_SOF1_CHIPS   40u    /* 2.5 etu */
#endif
#ifndef ISO14B_PICC_EGT_CHIPS
#define ISO14B_PICC_EGT_CHIPS    0u
#endif
#ifndef ISO14B_PICC_EOF_CHIPS
#define ISO14B_PICC_EOF_CHIPS    168u
#endif
#ifndef ISO14B_PICC_TAIL_CHIPS
#define ISO14B_PICC_TAIL_CHIPS   2u     /* load off */
#endif

/* every chip count is whole fs periods (§2.3) */
_Static_assert((ISO14B_PICC_TR1_CHIPS & 1u) == 0u, "TR1 chips must be even");
_Static_assert((ISO14B_PICC_SOF0_CHIPS & 1u) == 0u, "SOF0 chips must be even");
_Static_assert((ISO14B_PICC_SOF1_CHIPS & 1u) == 0u, "SOF1 chips must be even");
_Static_assert((ISO14B_PICC_EGT_CHIPS & 1u) == 0u, "EGT chips must be even");
_Static_assert((ISO14B_PICC_EOF_CHIPS & 1u) == 0u, "EOF chips must be even");
_Static_assert((ISO14B_PICC_TAIL_CHIPS & 1u) == 0u && ISO14B_PICC_TAIL_CHIPS >= 2u,
               "tail chips must be even and >= 2");
_Static_assert((ISO14B_CHAR_CHIPS & 1u) == 0u, "a character is whole fs periods");

/* ======================= reader TX (§4) ======================= */

typedef struct { uint8_t sof_low_q, sof_high_q, egt_q, eof_q; } iso14b_pcd_tx_t;  /* 0 fields -> defaults */

/* accepted ranges (Q = 1/4 etu) */
#define ISO14B_PCD_SOF_LOW_Q_MIN  40u
#define ISO14B_PCD_SOF_LOW_Q_MAX  44u
#define ISO14B_PCD_SOF_HIGH_Q_MIN 8u
#define ISO14B_PCD_SOF_HIGH_Q_MAX 12u
#define ISO14B_PCD_EGT_Q_MAX      24u
#define ISO14B_PCD_EOF_Q_MIN      40u
#define ISO14B_PCD_EOF_Q_MAX      44u

/* the §2.3 build defaults must lie in the accepted ranges (a NULL / zero cfg
 * field takes them, then the range check applies) */
_Static_assert(ISO14B_PCD_SOF_LOW_Q >= ISO14B_PCD_SOF_LOW_Q_MIN && ISO14B_PCD_SOF_LOW_Q <= ISO14B_PCD_SOF_LOW_Q_MAX,
               "ISO14B_PCD_SOF_LOW_Q out of range");
_Static_assert(ISO14B_PCD_SOF_HIGH_Q >= ISO14B_PCD_SOF_HIGH_Q_MIN &&
                   ISO14B_PCD_SOF_HIGH_Q <= ISO14B_PCD_SOF_HIGH_Q_MAX,
               "ISO14B_PCD_SOF_HIGH_Q out of range");
_Static_assert(ISO14B_PCD_EGT_Q <= ISO14B_PCD_EGT_Q_MAX, "ISO14B_PCD_EGT_Q out of range");
_Static_assert(ISO14B_PCD_EOF_Q >= ISO14B_PCD_EOF_Q_MIN && ISO14B_PCD_EOF_Q <= ISO14B_PCD_EOF_Q_MAX,
               "ISO14B_PCD_EOF_Q out of range");

#define ISO14B_PCD_ACTIONS_MAX (10u * ISO14B_WIRE_MAX + 4u)

/* NRZ-L, 10 % ASK (level 1 = full carrier, level 0 = ASK-low,
 * RF_TX_MOD_ASK), unit 32/fc: SOF low, SOF high, per character [start 0,
 * 8 data bits LSB first, stop 1, EGT of 1s], EOF low, then ONE level-1
 * terminator unit (engine rule: the last level is 1). Run-length merged
 * (adjacent actions differ in level). The EGT follows every character,
 * including the last one (before the EOF), as the §7.1 chip-count formula
 * does on the PICC side [O-S1.1]. cfg NULL or 0 fields -> the §2.3 build
 * defaults: a zero field ALWAYS means "use the build default" (egt_q 0 gives
 * EGT 0 only while ISO14B_PCD_EGT_Q is 0, as shipped). The sequence lasts
 * sof_low + sof_high + n * (40 + egt) + eof + 1 units; the EOF ends (the
 * carrier rises) ONE unit before the end of the actions.
 * Returns the action count; 0 if wire/out is NULL, n == 0, n >
 * ISO14B_WIRE_MAX, a field is out of range, or max is too small. Flash. */
size_t iso14b_pcd_encode(const uint8_t *wire, size_t n, const iso14b_pcd_tx_t *cfg,
                         rf_action_t *out, size_t max);

/* ======================= env words (§5.2) ======================= */

/* rf_rx_env.pio word (m2c-felica-design.md §5.1): bit 31 = kind (1 START,
 * 0 END), bits 30..0 = count since the previous word (or since enable);
 * cycles = count_cycles * count + (START ? off_start : off_end) with
 * RF_RX_ENV_COUNT_CYCLES 4, RF_RX_ENV_OFFSET_START 0, RF_RX_ENV_OFFSET_END 9
 * (the PIO program's c-sdk block; tests/host asserts the kind bit / mask). */
#define ISO14B_ENV_WORD_START  0x80000000u
#define ISO14B_ENV_COUNT_MASK  0x7FFFFFFFu

/* [D-I.1] no `sum` member (§5.2 listed one; it always equals t): 8 bytes, so
 * the §10 parallel event array is ISO14B_RD_RX_WORDS x 8 B as budgeted. */
typedef struct { uint32_t t; uint8_t start; } iso14b_env_ev_t;  /* t in SM cycles */
typedef struct {
    uint32_t sum;            /* prefix sum (SM cycles), modulo 2^32 */
    uint32_t count_cycles, off_start, off_end;  /* RF_RX_ENV_* (4, 0, 9) */
} iso14b_env_acc_t;

/* [D-S1.1] Event time = the prefix sum itself, for both kinds: rf_rx_env.pio
 * documents "the sum after an END is R_E + 1 and after a START R_S - 3" and
 * T_S = R_S - 3, T_E = R_E + 1, i.e. t == sum (test_pio_sim.py: START - rise
 * in 0..3, END - G_eff within +-3 of the last high clk; felica_env_events
 * uses the same). The contract's "T_S = sum - 3, T_E = sum - 1" mixed up
 * the R and sum frames. Origin: enable = 0. */
void iso14b_env_acc_init(iso14b_env_acc_t *a, uint32_t count_cycles, uint32_t off_start,
                         uint32_t off_end);                                  /* RF_RAMFUNC */
void iso14b_env_acc_step(iso14b_env_acc_t *a, uint32_t word, iso14b_env_ev_t *ev);  /* RF_RAMFUNC */

/* Batch equivalent of n steps. Forward expansion may overlap when the
 * input begins at least n words after the start of the output buffer. */
void iso14b_env_events(iso14b_env_acc_t *a, const uint32_t *words, uint32_t n, iso14b_env_ev_t *events);

/* ======================= reader RX (§5.3) ======================= */

#ifndef ISO14B_ENV_GAP_NFC
#define ISO14B_ENV_GAP_NFC      4u     /* reader env-meter gap G (§5.1) */
#endif
#ifndef ISO14B_RX_LOCK_PERIODS
#define ISO14B_RX_LOCK_PERIODS  32u
#endif
#ifndef ISO14B_RX_EGT_MAX_ETU
#define ISO14B_RX_EGT_MAX_ETU   3u     /* PICC EGT accepted */
#endif

typedef struct {
    uint32_t cycles_per_fc;  /* RF_SYS_PER_FC; 0 -> default */
    uint32_t gap_cyc;        /* G_eff used for the capture; 0 -> ISO14B_ENV_GAP_NFC/fc */
    uint32_t lock_periods;   /* ISO14B_RX_LOCK_PERIODS (32); 0 -> default */
    uint32_t egt_max_etu;    /* PICC EGT accepted, default 3; 0 -> default */
} iso14b_rx_cfg_t;
typedef struct {
    uint32_t lock_cyc;   /* first START of the locked TR1 run */
    uint32_t sof_cyc;    /* TR1 -> SOF phase flip (estimated boundary) */
    uint32_t eof_cyc;    /* end of the EOF (last START of the 0 phase + 12/fc) */
    uint32_t sep_cyc;    /* learned A/B class separation (nominal 8/fc), mod 1/fs */
    uint8_t  inverted;   /* [O-S1.5] 1: the STARTs mark load-OFF chips (the comparator is
                            "present" on the unmodulated carrier); 0: load-ON chips, or
                            unknown (sparse comparator) */
} iso14b_rx_info_t;

/* Decode one PICC frame from env events (iso14b_env_acc_step output, in
 * clk_sys). Algorithm (P = 16/fc): §5.3 steps 1..8 with these as-built
 * choices [O-S1.2..O-S1.4]:
 *  - only "sure" STARTs count: kept (dropout merge [D-S1.2]) and within
 *    2.5/fc of their class centre [D-S1.4] (SOF-0 B STARTs while the B
 *    centre is learned are always sure);
 *  - a class change counts as a flip only when the next sure STARTs have
 *    the new class too: 2 in a row everywhere, but 4 for the first TR1 ->
 *    SOF flip (TR1 noise / unmerged splits must not start an SOF), where
 *    one isolated old-class START after >= 2 new ones is skipped as an
 *    outlier [D-S1.5]; the boundary is t_last_old + 12/fc;
 *  - class = the nearer of the two centres (A, B); the B centre starts at
 *    A + P/2, is set to the mean of the SOF-0 STARTs, and from then on both
 *    centres move together (common mode) by 1/32 of each used START's
 *    error (~1/4 per etu);
 *  - EOF: 10 bit windows of class 0 at a character position (>= 1 byte),
 *    then the 0 phase ends with no further START (window end) or a pause
 *    > 2.25 P (subcarrier off); a confirmed flip back to 1 is FRAMEERR.
 *    [O-S1.10] >= 9.5 etu of 0, to one subcarrier period: eof_cyc minus
 *    the EOF's start-bit boundary must be >= 9.5 etu - 1/fs (both are
 *    +-P/2 estimates): 9.5 etu passes, <= 9.25 etu is FRAMEERR, 9.375 etu
 *    depends on the chip parity the STARTs mark (the windows alone took
 *    9.25 etu).
 * Returns RF_OK (*len bytes, CRC not checked), RF_NORESP (no lock; *len 0,
 * info zero), RF_FRAMEERR (SOF/char/EGT/EOF violation, empty or tied bit
 * window, truncated), RF_OVERFLOW (more than max bytes; *len = max),
 * RF_PARAM (NULL ev/c/wire/len or a clock or gap setting outside the signed
 * timing range). *len = bytes stored also on errors. info may be NULL. */
rf_status_t iso14b_rx_decode(const iso14b_env_ev_t *ev, uint32_t n, const iso14b_rx_cfg_t *c,
                             uint8_t *wire, uint32_t max, uint32_t *len, iso14b_rx_info_t *info);

/* ======================= tag RX (§6.3) ======================= */

#ifndef ISO14B_TAG_ENV_GAP_TICKS
#define ISO14B_TAG_ENV_GAP_TICKS 80u   /* 16/fc: g = 17, G_eff = 80 (§6.1) */
#endif
#ifndef ISO14B_TAG_RX_EGT_MAX_ETU
#define ISO14B_TAG_RX_EGT_MAX_ETU 7u   /* PCD EGT accepted (PCD max 6 etu) */
#endif
#ifndef ISO14B_TAG_RX_SPIKE_TICKS
#define ISO14B_TAG_RX_SPIKE_TICKS 160u /* 1/4 etu */
#endif
/* [O-S1.7] _idle: a fall is reported G_eff (+-3) after it happened, a rise
 * 0..3 ticks after it; this margin covers the rest (push latency, time-base
 * anchor error). A level is taken as known up to now - LAG (low) or
 * now - gap - LAG (high). */
#ifndef ISO14B_TAG_DEC_LAG_TICKS
#define ISO14B_TAG_DEC_LAG_TICKS 4u
#endif

typedef struct {
    uint32_t gap_ticks;      /* G_eff (80); 0 -> default */
    uint32_t egt_max_etu;    /* PCD EGT accepted, default 7; 0 -> default */
    uint32_t spike_ticks;    /* default 160 (1/4 etu): highs/lows shorter are merged; 0 -> default */
} iso14b_tag_dec_cfg_t;
typedef enum { ISO14B_DEC_MORE = 0, ISO14B_DEC_EOF, ISO14B_DEC_DONE, ISO14B_DEC_ERR } iso14b_dec_res_t;

/* Streaming state [O-S1.6] (no heap; 44 B on the RP2040 + the caller's buffer). */
typedef struct {
    uint8_t  *buf;
    uint32_t max, n;         /* buffer size, bytes stored */
    uint32_t gap, egt_lim, spike;
    uint32_t t_ref;          /* SOF_LO: fall; SOF_HI: rise; CHAR: start-bit fall;
                                GAP: nominal stop-bit end; EOF: the EOF fall */
    uint32_t t_pend;         /* pending (unconfirmed) raw edge */
    uint32_t t_rise;         /* t_eof_rise (DONE) */
    uint16_t sreg;           /* CHAR: bit i = sample i */
    uint8_t  st, lvl, pend, nsamp, status, eof_ev;
} iso14b_tag_dec_t;

/* Reset for a new frame (hunting for an SOF). c may be NULL (defaults).
 * buf receives the wire bytes (CRC included), max bytes at most. */
void iso14b_tag_dec_start(iso14b_tag_dec_t *d, const iso14b_tag_dec_cfg_t *c, uint8_t *buf,
                          uint32_t max);
/* A raw env edge, in time order: rise = START (t = its time), fall = END
 * (t = T_END - G_eff). Edges first pass a spike filter [O-S1.8]: an edge
 * is pending until the opposite edge has not come for spike_ticks (then it
 * is confirmed at its own time); an opposite edge sooner cancels both (a
 * short high inside a low keeps the earlier fall; a short low is ignored).
 * "Sooner" includes an opposite edge reported up to 16 ticks BEFORE the
 * pending one (15693 S4 / O-S1.8: a one-sample high's fall comes up to 6
 * ticks before its rise).
 * Confirmed transitions drive §6.3: HUNT -> SOF_LO (fall) -> SOF_HI (rise
 * after 9.5..11.5 etu) -> CHAR (fall after 1.5..3.5 etu) -> sample bit i at
 * t_s + (i + 1/2) etu -> GAP (stop = 1; next fall within egt_max + 1/2 etu
 * of the stop end, else ERR) -> CHAR ... ; a character whose 10 samples are
 * all low (>= 1 byte stored) is the EOF: EOF is returned ONCE (bytes
 * final), then DONE at the confirmed rise (t_eof_rise = its time), or ERR
 * if the low lasts > 12 etu. A rise with no prior fall is ignored; SOF
 * errors go back to HUNT (MORE). After DONE / ERR every call returns the
 * same until _start. If one call both recognises the EOF and completes,
 * it returns EOF and the next call DONE. O(1) per call, no division. */
iso14b_dec_res_t iso14b_tag_dec_edge(iso14b_tag_dec_t *d, uint32_t t, bool rise);
/* No edge up to `now` (env FIFO drained): resolves samples, confirms a
 * pending edge, runs the timeouts (see ISO14B_TAG_DEC_LAG_TICKS).
 * [D-S5.1] A call that confirms a pending edge returns right after the
 * transition; the samples and timeouts after it are resolved by the next
 * call (the engine calls _idle continuously while the FIFO is empty).
 * This keeps every call within the §6.3 budget (<= 150 clk at 10·fc). */
iso14b_dec_res_t iso14b_tag_dec_idle(iso14b_tag_dec_t *d, uint32_t now);
/* RF_OK once the EOF is recognised (len final; t_eof_rise 0 until DONE),
 * RF_FRAMEERR / RF_OVERFLOW after ERR (len = bytes stored), RF_NORESP while
 * decoding. Pointers may be NULL. RF_RAMFUNC. */
rf_status_t iso14b_tag_dec_result(const iso14b_tag_dec_t *d, uint32_t *len, uint32_t *t_eof_rise);
/* [D-S4.1] (added by S4) The state value of HUNT (iso14b_codec.c static-asserts it) and a query for
 * the S4 tag engine: true while the decoder hunts for an SOF with no edge pending, i.e. no frame is
 * in progress (the engine enables IRQs only then, §11). Always inlined (SRAM callers). */
#define ISO14B_TAG_DEC_ST_HUNT 1u
static inline __attribute__((always_inline)) bool iso14b_tag_dec_hunting(const iso14b_tag_dec_t *d)
{
    return d->st == ISO14B_TAG_DEC_ST_HUNT && d->pend == 0u;
}

/* ======================= tag TX (§7.1) ======================= */

/* chips; a zero field ALWAYS means the §2.3 build default (egt 0 gives EGT 0
 * only while ISO14B_PICC_EGT_CHIPS is 0, as shipped) */
typedef struct { uint16_t tr1, sof0, sof1, egt, eof, tail; } iso14b_picc_tx_t;

/* [O-S1.9] accepted ranges (chips; all even): TR1 160..400 (80..200/fs),
 * SOF0 160..176, SOF1 32..48, EGT 0..32 (0..2 etu), EOF 160..176, tail 2..64. */
#define ISO14B_PICC_TR1_MIN   160u
#define ISO14B_PICC_TR1_MAX   400u
#define ISO14B_PICC_SOF0_MIN  160u
#define ISO14B_PICC_SOF0_MAX  176u
#define ISO14B_PICC_SOF1_MIN  32u
#define ISO14B_PICC_SOF1_MAX  48u
#define ISO14B_PICC_EGT_MAX   32u
#define ISO14B_PICC_EOF_MIN   160u
#define ISO14B_PICC_EOF_MAX   176u
#define ISO14B_PICC_TAIL_MAX  64u

/* the §2.3 build defaults must lie in these ranges (see iso14b_pcd_tx_t) */
_Static_assert(ISO14B_PICC_TR1_CHIPS >= ISO14B_PICC_TR1_MIN && ISO14B_PICC_TR1_CHIPS <= ISO14B_PICC_TR1_MAX,
               "ISO14B_PICC_TR1_CHIPS out of range");
_Static_assert(ISO14B_PICC_SOF0_CHIPS >= ISO14B_PICC_SOF0_MIN && ISO14B_PICC_SOF0_CHIPS <= ISO14B_PICC_SOF0_MAX,
               "ISO14B_PICC_SOF0_CHIPS out of range");
_Static_assert(ISO14B_PICC_SOF1_CHIPS >= ISO14B_PICC_SOF1_MIN && ISO14B_PICC_SOF1_CHIPS <= ISO14B_PICC_SOF1_MAX,
               "ISO14B_PICC_SOF1_CHIPS out of range");
_Static_assert(ISO14B_PICC_EGT_CHIPS <= ISO14B_PICC_EGT_MAX, "ISO14B_PICC_EGT_CHIPS out of range");
_Static_assert(ISO14B_PICC_EOF_CHIPS >= ISO14B_PICC_EOF_MIN && ISO14B_PICC_EOF_CHIPS <= ISO14B_PICC_EOF_MAX,
               "ISO14B_PICC_EOF_CHIPS out of range");
_Static_assert(ISO14B_PICC_TAIL_CHIPS <= ISO14B_PICC_TAIL_MAX, "ISO14B_PICC_TAIL_CHIPS out of range");

/* Chip k (from the first TR1 chip) = ((k & 1) == 0) ^ (bit == 0), 1 = load
 * on: TR1 (1s), SOF 0s, SOF 1s, per byte [start 0, 8 bits LSB first, stop
 * 1, EGT 1s], EOF 0s, tail (load off). Packed LSB first (bit 0 of word 0 =
 * chip 0); tail and unused bits 0. Returns nchips = tr1 + sof0 + sof1 +
 * n * (160 + egt) + eof + tail; 0 if wire/words NULL, n == 0, n >
 * ISO14B_WIRE_MAX, a field odd or out of range, or max_words too small.
 * Writes exactly ceil(nchips / 32) words. RF_RAMFUNC. */
uint32_t iso14b_picc_chips(const uint8_t *wire, size_t n, const iso14b_picc_tx_t *cfg,
                           uint32_t *words, uint32_t max_words);
/* worst case for n bytes (every field at its maximum) */
#define ISO14B_PICC_CHIPS_MAX(n) (ISO14B_PICC_TR1_MAX + ISO14B_PICC_SOF0_MAX + ISO14B_PICC_SOF1_MAX + \
                                  (uint32_t)(n) * (ISO14B_CHAR_CHIPS + ISO14B_PICC_EGT_MAX) +      \
                                  ISO14B_PICC_EOF_MAX + ISO14B_PICC_TAIL_MAX)
#define ISO14B_PICC_WORDS_MAX(n) ((ISO14B_PICC_CHIPS_MAX(n) + 31u) / 32u)

#endif /* ISO14B_CODEC_H */
