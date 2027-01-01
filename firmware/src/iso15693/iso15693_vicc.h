// SPDX-License-Identifier: MIT
/* ISO/IEC 15693-3 VICC state machine and card image (docs/m2c-iso15693-design.md §9.2). Pure C, no SDK.
 *
 * prepare() / commit() are the tag-path split (as iso14b_picc): prepare() looks at one CRC-checked, CRC-stripped
 * VCD frame and fills an answer without changing anything (it is const); the engine sends it (or not) and then
 * calls commit() with the same frame. A lone VCD EOF (16-slot inventory slot, pending option-1 answer) goes through
 * prepare_eof() / commit_eof(). prepare / commit / prepare_eof / commit_eof / reset / frame_error are RF_RAMFUNC: no
 * libc (copies through volatile stores), no division; on_custom is the one documented flash boundary.
 *
 * Decisions beyond the contract (also in §15 "S2 as built"):
 *  - [D-S2.2] iso15693_ans_t gains the effect record (eff, eff_blk, eff_val, eff_off, eff_cnt) that commit() applies
 *    (memory write / lock, AFI / DSFID write / lock), so commit() never re-parses the frame;
 *  - [O-S2.1] the new-frame rule (16-slot round ends, pending answer dropped) is applied by every commit(), also for a
 *    late NOW answer (sent == false): the frame was received, only its own effects are skipped;
 *  - [O-S2.2] ign = DUAL_SUB whenever the parsed request has Sub-carrier_flag 1 (the engine counts every such
 *    request), also when it was not for us; a request that does not parse (ISO15693_IGN_FORMAT) is silent;
 *  - [O-S2.3] a 16-slot round: commit() keeps our slot s (0..15) with inv_cur = 0; commit_eof() counts the EOF and
 *    ends the round once inv_cur >= our slot (s = 0 answered at the request: the round ends at the first EOF);
 *    inv_slot == 0xFF means no round;
 *  - [O-S2.4] Select (25) and Stay quiet (02) without the Address flag are ignored (silent, IGN_FORMAT); every
 *    command checks its exact parameter length (else error 02 when for us);
 *  - [D-S2.3] iso15693_card_ok(): nblocks 1..ISO15693_VICC_BLOCKS_MAX, bsize 1..ISO15693_VICC_BSIZE_MAX, mem != NULL
 *    (the image loader's check); iso15693_vicc_init() returns it (bool, the contract has void) and always
 *    initialises v. prepare() re-checks the geometry on every frame: an invalid card is silent (IGN_FORMAT,
 *    nothing applied), so lock[] / buf / mem are never indexed out of bounds;
 *  - [O-S2.5] Read single / multiple with Option flag 1 return the block security status byte before each block
 *    (b0 = locked); the answer-size cap (0F) is checked for 23, 2C and on_custom at the request's data rate. */
#ifndef ISO15693_VICC_H
#define ISO15693_VICC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso15693_cmd.h"
#include "iso15693_frame.h"

/* own-mfg custom command (0xA0..0xDF, b3 = 0, for us): returns the answer length (flags byte included, no CRC)
 * written to out (max bytes), 0 = silence. May live in flash (check_ramfunc --flash-ok). */
typedef uint32_t (*iso15693_custom_fn)(void *ctx, const iso15693_req_t *r, uint8_t *out, uint32_t max);
/* [O-S4.8] 80 (was 64): lead ruling from the M3 design (O-17): an ICODE SLIX2 has 80 blocks. lock[] grows to
 * 10 bytes; Read Multiple of more blocks than the answer cap holds is error 0F (§9.2), so no other bound moves. */
#define ISO15693_VICC_BLOCKS_MAX 80u
#define ISO15693_VICC_BSIZE_MAX  32u
_Static_assert(ISO15693_VICC_BLOCKS_MAX % 8u == 0u && ISO15693_VICC_BLOCKS_MAX <= 256u, "lock bitmap, 8-bit block numbers");
typedef struct {
    uint8_t  uid[8];            /* air order */
    uint8_t  dsfid, afi, ic_ref;
    uint8_t  nblocks, bsize;    /* 1..80, 1..32: iso15693_card_ok() [D-S2.3] */
    uint8_t  afi_locked, dsfid_locked;
    uint8_t  lock[ISO15693_VICC_BLOCKS_MAX / 8];
    uint8_t *mem;               /* nblocks * bsize bytes, RAM */
    iso15693_custom_fn on_custom; void *ctx;   /* own-mfg 0xA0..0xDF; NULL -> err 01 (flash ok) */
} iso15693_card_t;

typedef enum { ISO15693_ST_READY, ISO15693_ST_QUIET, ISO15693_ST_SELECTED } iso15693_state_t;
#define ISO15693_INV_NONE 0xFFu
typedef struct {
    iso15693_card_t *card; uint8_t state;
    uint8_t inv_slot, inv_cur;          /* 16-slot round: our slot, EOFs seen; 0xFF = none */
    uint8_t inv_low;                    /* 16-slot round: Data_rate_flag 0 of its request */
    uint8_t pend_len, pend_low;         /* pending option answer (0 = none): 00 or 01 <err> */
    uint8_t pend[4];
} iso15693_vicc_t;

typedef enum { ISO15693_ANS_NONE, ISO15693_ANS_NOW, ISO15693_ANS_ON_EOF } iso15693_ans_kind_t;
typedef enum { ISO15693_IGN_NONE, ISO15693_IGN_NOT_US, ISO15693_IGN_DUAL_SUB, ISO15693_IGN_FORMAT } iso15693_ign_t;
/* one-hot (tested with '&': a dense value chain would become a flash jump table) */
typedef enum {
    ISO15693_EFF_NONE = 0, ISO15693_EFF_WRITE = 1, ISO15693_EFF_LOCK = 2, ISO15693_EFF_WRITE_AFI = 4,
    ISO15693_EFF_LOCK_AFI = 8, ISO15693_EFF_WRITE_DSFID = 16, ISO15693_EFF_LOCK_DSFID = 32
} iso15693_eff_t;
typedef struct {
    uint8_t  kind, low_rate, next_state, ign;
    uint8_t  inv_slot;                  /* set by a 16-slot inventory (0xFF none) */
    uint8_t  eff, eff_blk, eff_val, eff_off;   /* [D-S2.2] effect applied by commit(): kind, first block, value,
                                                  offset of the write data in the frame */
    uint16_t eff_cnt;                   /* blocks written / locked */
    uint16_t len;                       /* answer bytes, no CRC (<= TX_MAX / TX_MAX_LOW) */
    uint8_t  buf[ISO15693_VICC_TX_MAX + 2u];   /* + CRC appended in place by the engine */
} iso15693_ans_t;

bool iso15693_card_ok(const iso15693_card_t *c);              /* flash; geometry + mem [D-S2.3] */
bool iso15693_vicc_init(iso15693_vicc_t *v, iso15693_card_t *card);   /* = iso15693_card_ok(card); v set up anyway */
void iso15693_vicc_reset(iso15693_vicc_t *v);                 /* RF_RAMFUNC; field off -> READY, round/pending cleared */
void iso15693_vicc_prepare(const iso15693_vicc_t *v, const uint8_t *in, uint32_t n, iso15693_ans_t *a);
void iso15693_vicc_commit(iso15693_vicc_t *v, const uint8_t *in, uint32_t n, const iso15693_ans_t *a, bool sent);
void iso15693_vicc_prepare_eof(const iso15693_vicc_t *v, iso15693_ans_t *a);   /* lone EOF; a->low_rate =
                                                         inv_low (slot answer) or pend_low */
void iso15693_vicc_commit_eof(iso15693_vicc_t *v, const iso15693_ans_t *a, bool sent);
void iso15693_vicc_frame_error(iso15693_vicc_t *v);           /* RF_RAMFUNC; bad CRC / decode ERR in DATA:
                                                                 ends round, drops pending */

#endif
