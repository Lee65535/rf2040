// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-3 Type A PICC state machine, pure C (docs/m2a-design.md §5;
 * FR-14A-2, BEH-EMU-2, BEH-14A-3). Input: one decoded PCD frame (framed
 * bits, iso14a.h). Output: the framed response bits plus its FDT class.
 * Personality-specific commands (NTAG21x, later MF1) are delegated through
 * iso14a_pers_ops_t in the ACTIVE state. No SDK includes; host-testable.
 *
 * States (ISO/IEC 14443-3 §6.2): IDLE, READY, ACTIVE, HALT, plus the
 * "from HALT" flag that makes READY* and ACTIVE* return to HALT instead of
 * IDLE. Cascade level (1..3) tracked in READY. */
#ifndef ISO14A_PICC_H
#define ISO14A_PICC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"
#include "iso14a.h"

/* ---- personality interface (architecture.md §6 personality_t) ---- */

enum {
    ISO14A_PERS_STAY = 0,   /* remain ACTIVE */
    ISO14A_PERS_IDLE,       /* -> IDLE (or HALT if the session came from HALT) */
    ISO14A_PERS_HALT,       /* -> HALT */
};

typedef struct {
    size_t  len;      /* response bytes in tx[] (excl. CRC); 0 + !nibble = silent */
    bool    crc;      /* append CRC_A */
    bool    nibble;   /* 4-bit frame: tx[0] & 0x0F, no parity (ACK 0xA / NAK) */
    uint8_t next;     /* ISO14A_PERS_* */
} iso14a_pers_reply_t;

typedef struct {
    /* ACTIVE state, one complete standard frame (whole bytes): rx = data
     * bytes INCLUDING the 2 CRC bytes if the PCD sent them (the personality
     * checks CRC with iso14a_check_crc: some commands have none);
     * parity_ok = every parity bit was right. HLTA is handled by the PICC
     * layer and never reaches here (unless on_raw is set, which replaces
     * on_frame). *r is zeroed (silent, STAY) before the
     * call. tx_max >= ISO14A_MAX_FRAME_BYTES - 2. */
    void (*on_frame)(void *ctx, const uint8_t *rx, size_t len, bool parity_ok,
                     uint8_t *tx, size_t tx_max, iso14a_pers_reply_t *r);
    /* on_select / on_deselect run on the tag path: on_select in
     * iso14a_picc_commit() after the final SAK went out, on_deselect in
     * iso14a_picc_prepare() / _commit() / _reset(): they MUST be
     * SRAM-resident (RF_RAMFUNC: no libc, no division, only RAM callees,
     * bounded). Only on_frame may live in flash. on_raw (below) is also on
     * the tag path. */
    void (*on_select)(void *ctx);   /* entered ACTIVE (may be NULL) */
    void (*on_deselect)(void *ctx); /* left ACTIVE: HLTA, reset, error (may be NULL) */
    /* Optional (M2b, MF1). When non-NULL it REPLACES on_frame: every ACTIVE
     * frame except a 7-bit short frame (REQA/WUPA stay with the PICC) is
     * handed over as raw framed bits (nbits 1..ISO14A_MAX_FRAME_BITS, any
     * value incl. partial bytes; no parity/CRC check by the PICC, and the
     * PICC no longer intercepts HLTA: the personality handles a clear or
     * encrypted HALT and returns ISO14A_PERS_HALT). The personality writes
     * its framed answer directly into tx_bits (capacity tx_max_bits =
     * ISO14A_PICC_RESP_MAX_BITS, copied verbatim, parity not touched) and
     * sets *tx_nbits (0 = silent; preset 0) and *next (preset
     * ISO14A_PERS_STAY; IDLE/HALT applied like on_frame: from_halt honoured,
     * on_deselect called). Answer: fdt_n = 9, fixed_n = false. A *tx_nbits
     * above tx_max_bits is treated as silent. Errors (rx_status != RF_OK)
     * never reach on_raw. RUNS ON THE TAG PATH: must be RF_RAMFUNC with
     * only SRAM callees. */
    void (*on_raw)(void *ctx, const uint8_t *bits, uint32_t nbits,
                   uint8_t *tx_bits, uint32_t tx_max_bits, uint32_t *tx_nbits,
                   uint8_t *next);
    bool dep_frames;               /* reserve F0 and LEN for NFC-DEP */
    bool keep_active_on_error;     /* host target waits for a retransmission */
} iso14a_pers_ops_t;

/* ---- PICC ---- */

typedef enum {
    ISO14A_PICC_IDLE = 0,
    ISO14A_PICC_READY,
    ISO14A_PICC_ACTIVE,
    ISO14A_PICC_HALT,
} iso14a_picc_state_t;

typedef struct {
    uint8_t uid[10];
    uint8_t uid_len;          /* 4, 7 or 10 */
    uint8_t atqa[2];          /* as sent on air: atqa[0] first (e.g. 44 00) */
    uint8_t sak;              /* final SAK; the cascade bit 0x04 is set
                                 automatically on non-final levels and
                                 cleared on the final one */
    const iso14a_pers_ops_t *ops;  /* may be NULL: ACTIVE frames are ignored */
    void *ctx;
} iso14a_picc_cfg_t;

/* Transition of an answer, applied by iso14a_picc_commit() (internal). */
enum {
    ISO14A_PICC_PEND_NONE = 0,
    ISO14A_PICC_PEND_READY,    /* REQA/WUPA: -> READY, level 1, from_halt = pend_fh */
    ISO14A_PICC_PEND_LEVEL,    /* SELECT, cascade SAK: level++ */
    ISO14A_PICC_PEND_ACTIVE,   /* SELECT, final SAK: -> ACTIVE, on_select */
};

typedef struct {
    iso14a_picc_cfg_t   cfg;
    iso14a_picc_state_t state;
    bool                from_halt;   /* READY* / ACTIVE* */
    uint8_t             level;       /* cascade level being resolved, 1..3 */
    uint8_t             levels;      /* 1, 2, 3 for uid_len 4, 7, 10 */
    uint8_t             cl[3][5];    /* per level: 4 UID-CLn bytes (CT 0x88
                                        first where needed) + BCC */
    uint8_t             pend;        /* ISO14A_PICC_PEND_* of the prepared answer */
    bool                pend_fh;     /* from_halt for ISO14A_PICC_PEND_READY */
    /* Fixed-n fast path (iso14a_picc_prepare_fast), built by
     * iso14a_picc_init() for every cascade level, so a level change needs
     * no recomputation. Framed bits / Manchester halves packed LSB-first
     * in words (bit i = w[i >> 5] >> (i & 31)), unused bits 0. */
    uint32_t fx_atqa_h[2];      /* ATQA answer: 20 pairs = 40 halves */
    uint32_t fx_ac20[3];        /* framed SEL 20 (18 bits), per level */
    uint32_t fx_sel[3][3];      /* framed SEL 70 CLn BCC CRC_A (81 bits) */
    uint32_t fx_cl[3][2];       /* framed CLn + BCC (45 bits) */
    uint32_t fx_cl_h[3][3];     /* full CLn answer (NVB 0x20): 47 pairs = 94 halves */
    uint32_t fx_sak_h[3][2];    /* SAK + CRC_A answer: 29 pairs = 58 halves */
    uint32_t fx_bit_h[3];       /* bit-oriented answer, built per frame */
} iso14a_picc_t;

/* Response to transmit. */
#define ISO14A_PICC_MAX_BYTES (ISO14A_MAX_FRAME_BYTES + 2u)
#define ISO14A_PICC_RESP_MAX_BITS (ISO14A_PICC_MAX_BYTES * 9u)
typedef struct {
    uint8_t  bits[(ISO14A_PICC_RESP_MAX_BITS + 7u) / 8u]; /* framed bits */
    uint32_t nbits;     /* 0 = no response */
    uint32_t fdt_n;     /* FDT n (>= 9) */
    bool     fixed_n;   /* true: must start at exactly fdt_n (REQA, WUPA,
                           ANTICOLLISION, SELECT: all PICCs answer bit-
                           synchronously); false: any n >= fdt_n on the
                           128/fc grid is allowed (the tag engine may pick a
                           later n if the encode is not ready in time) */
    /* Fast path only (iso14a_picc_prepare_fast): the answer as ready
     * Manchester halves (iso14a_manchester_halves() format, unused bits 0,
     * pointing into the PICC: valid until its next prepare); bits[] is then
     * NOT filled, nbits is the framed bit count. NULL from
     * iso14a_picc_prepare() / iso14a_picc_rx(): encode bits[]. */
    const uint32_t *halves;
    uint32_t nhalves;
} iso14a_picc_resp_t;

/* Validates cfg (uid_len 4/7/10; uid[0] != 0x88 for the level it starts;
 * returns false otherwise), precomputes cl[][] and the fast-path tables
 * (fx_*) of every level, state IDLE. Flash (not on the tag path). The
 * cfg (uid, atqa, sak) must not be changed afterwards without a new init. */
bool iso14a_picc_init(iso14a_picc_t *p, const iso14a_picc_cfg_t *cfg);

/* Field reset / long silence: -> IDLE, from_halt cleared, on_deselect if
 * the PICC was ACTIVE, pending transition dropped. */
void iso14a_picc_reset(iso14a_picc_t *p);

/* One received PCD frame: framed bits (rf_tag14a_decode output) and the
 * decode status. = iso14a_picc_prepare() + iso14a_picc_commit(p, true):
 * the answer is assumed sent (host models, tests). The tag engine uses the
 * split form below and commits only an answer that went out. Any rx_status != RF_OK is a transmission error: no
 * response, and READY/ACTIVE fall back to IDLE (or HALT, from_halt).
 * Handles (ISO/IEC 14443-3 §6.3-6.4):
 *   - 7-bit short frames REQA 0x26 (IDLE -> READY), WUPA 0x52 (IDLE/HALT
 *     -> READY): ATQA, fixed n = 9; any state other than IDLE/HALT treats
 *     REQA/WUPA as an error -> IDLE/HALT (no answer) except WUPA, which
 *     re-enters READY from every state (common PICC behaviour);
 *   - READY: SEL (0x93/0x95/0x97 for the current level) + NVB:
 *       NVB 0x20 .. 0x67 = bit-oriented ANTICOLLISION: the PCD sent
 *       (NVB >> 4) - 2 bytes + (NVB & 7) bits of UID-CLn+BCC; if they match
 *       ours the PICC answers the REST (split framing from that bit, fixed
 *       n = 9); no match -> silent, stay READY;
 *       NVB 0x70 = SELECT (7 bytes incl. CRC, CRC and BCC checked): SAK +
 *       CRC (n = 9 fixed); level++ while the cascade bit is set, ACTIVE on
 *       the final level (on_select);
 *     wrong SEL code for the level or malformed -> IDLE/HALT, silent;
 *   - ACTIVE: HLTA 50 00 + valid CRC -> HALT (silent, on_deselect); any
 *     other whole-byte frame -> ops->on_frame (fdt_n = 9, fixed_n false);
 *     with ops->on_raw set, every non-short frame (no HLTA intercept,
 *     partial bytes included) -> on_raw instead;
 *     nibble replies are framed as 4 bits, no parity;
 *   - HALT: only WUPA is answered.
 * resp->nbits == 0 means stay silent. RF_RAMFUNC. */
void iso14a_picc_rx(iso14a_picc_t *p, const uint8_t *bits, uint32_t nbits,
                    rf_status_t rx_status, iso14a_picc_resp_t *resp);

/* ---- commit after TX (docs/clk-ratio-design.md §3.3) ----
 * iso14a_picc_prepare(): iso14a_picc_rx's work, except that the state
 * change belonging to a fixed-n ANSWER is only recorded (pending): REQA /
 * WUPA -> READY (from_halt, level 1, on_deselect when leaving ACTIVE),
 * SELECT -> level++ or ACTIVE + on_select. Transitions without an answer
 * (errors, fallbacks, HLTA, personality next) and the personality's own
 * work (on_frame / on_raw) happen at once, as before. resp->halves = NULL.
 * iso14a_picc_commit(p, sent): sent -> apply the pending transition (on_select
 * runs here, after the SAK is out); !sent -> drop it: the PICC stays as if
 * the frame had not been received (a late SAK no longer leaves it ACTIVE /
 * one level up while the PCD never saw the answer). Every prepare clears
 * a pending transition that was never committed; so does reset. RF_RAMFUNC. */
void iso14a_picc_prepare(iso14a_picc_t *p, const uint8_t *bits, uint32_t nbits,
                         rf_status_t rx_status, iso14a_picc_resp_t *resp);
void iso14a_picc_commit(iso14a_picc_t *p, bool sent);

/* Fixed-n fast path (docs/clk-ratio-design.md §3.2), tried by the tag engine
 * BEFORE iso14a_picc_prepare() for a frame decoded RF_OK: words = framed
 * bits as rf_tag14a_dec_* writes them (at least ceil(nbits / 32) words;
 * bits past nbits ignored). Handles exactly the frames whose answer is
 * fixed-n, with word compares against the tables built by init and
 * precomputed Manchester halves:
 *   REQA (IDLE) / WUPA (any state) -> ATQA;
 *   READY: SEL 20 of the current level -> CLn + BCC; bit-oriented
 *   ANTICOLLISION (NVB 0x21..0x67) whose UID part matches ours -> the rest
 *   of CLn (the full halves shifted by the split point); SELECT of the
 *   current level with our CLn and a valid CRC_A -> SAK + CRC_A.
 * Returns true with *resp filled (nbits, fdt_n 9, fixed_n, halves /
 * nhalves) and the same pending transition iso14a_picc_prepare() would
 * record; the answer is identical (host-tested against prepare +
 * iso14a_manchester_halves for every frame of the PICC test corpus).
 * Returns false and changes nothing (p and *resp untouched) for every
 * other frame: the caller then runs iso14a_picc_prepare(), whose answers
 * for those frames are never fixed-n. RF_RAMFUNC, no loops but a 3-word
 * copy. */
bool iso14a_picc_prepare_fast(iso14a_picc_t *p, const uint32_t *words, uint32_t nbits,
                              iso14a_picc_resp_t *resp);

#endif /* ISO14A_PICC_H */
