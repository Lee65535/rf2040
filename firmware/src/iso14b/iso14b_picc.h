// SPDX-License-Identifier: MIT
/* ISO 14443-3 Type B PICC state machine (docs/m2c-iso14b-design.md §9.2). Pure C, no SDK.
 *
 * prepare() / commit() are the tag-path split (like iso14a_picc): prepare() looks at one CRC-checked, CRC-stripped
 * PCD frame and fills an answer; the engine sends it (or not) and then calls commit(). Both are RF_RAMFUNC: no libc,
 * no division (the slot draw is a mask of an xorshift32 value).
 *
 * Decisions beyond the contract (also in §15 "As built"):
 *  - prepare() changes only p->rng (the draw is consumed even if the answer is never sent); every state change is
 *    applied by commit(). iso14b_ans_t gains `slot` (the drawn slot R, applied together with the state);
 *  - commit() MUST be called for every prepared frame, also when kind == NONE (a REQB that drew R > 1 has no answer
 *    but changes state). For kind == NONE the transition is applied whatever `sent` says; for an answer it is
 *    applied only if sent is true (commit(sent = false) keeps the old state and slot);
 *  - REQB/WUPB with a non-matching AFI is ignored in every state (also READY_*: no redraw);
 *  - iso14b_picc_atqb() builds the 12/13-byte ATQB from the card image; prepare() puts it into ans.buf as well
 *    (the engine sends cached chips for kind ATQB). */
#ifndef ISO14B_PICC_H
#define ISO14B_PICC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso14b_cmd.h"
#include "iso14b_frame.h"

/* ACTIVE-state raw frame hook (no ISO-DEP in this slice): in = frame without CRC; returns the answer length (no CRC)
 * written to out (max bytes), 0 = silence. May live in flash. */
typedef uint32_t (*iso14b_raw_fn)(void *ctx, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max);
typedef struct {
    uint8_t pupi[4], app[4], proto[4]; uint8_t proto_len;  /* 3 or 4 (extended) */
    uint8_t afi;                 /* the card's AFI for matching */
    uint8_t attrib_cid_echo;     /* 1: ATTRIB answer = MBLI 0 | CID from Param4 (CHINA_II); 0: CID 0 */
    iso14b_raw_fn on_frame; void *ctx;   /* ACTIVE-state frames (no ISO-DEP in this slice) */
} iso14b_card_t;

typedef enum {
    ISO14B_ST_IDLE, ISO14B_ST_READY_REQ, ISO14B_ST_READY_DECL, ISO14B_ST_ACTIVE, ISO14B_ST_HALT
} iso14b_state_t;
typedef struct { const iso14b_card_t *card; uint8_t state, slot, ext; uint32_t rng; } iso14b_picc_t;  /* ext: last REQB/WUPB b5 */

typedef enum { ISO14B_ANS_NONE, ISO14B_ANS_ATQB, ISO14B_ANS_OTHER } iso14b_ans_kind_t;
typedef struct {
    uint8_t kind, next_state, len;
    uint8_t slot;                /* the slot to hold after commit (READY_REQ: R) */
    uint8_t ext;                 /* the REQB extended-ATQB bit to hold after commit */
    uint8_t buf[ISO14B_PICC_TX_MAX];   /* answer, no CRC */
} iso14b_ans_t;

/* seed 0 is replaced by a fixed non-zero value (xorshift32 must not start at 0). */
void iso14b_picc_init(iso14b_picc_t *p, const iso14b_card_t *card, uint32_t seed);
void iso14b_picc_reset(iso14b_picc_t *p);                     /* field off -> IDLE (the rng keeps running); RF_RAMFUNC (S4) */
size_t iso14b_picc_atqb(const iso14b_picc_t *p, uint8_t *out);/* 12/13 bytes, no CRC */
void iso14b_picc_prepare(iso14b_picc_t *p, const uint8_t *in, uint32_t n, iso14b_ans_t *a); /* in: CRC stripped */
void iso14b_picc_commit(iso14b_picc_t *p, const iso14b_ans_t *a, bool sent);

#endif
