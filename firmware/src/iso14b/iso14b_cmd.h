// SPDX-License-Identifier: MIT
/* ISO 14443-3 Type B command builders and parsers (docs/m2c-iso14b-design.md §9.1). Pure C, no SDK.
 * Frames here are CRC-less: iso14b_crc_append() adds the CRC_B on the way out, the engine strips it on the way in.
 *
 * Decisions beyond the contract (also in §15 "As built"):
 *  - ATTRIB Param2 carries FSDI in b4..b1 and the bit rates in b8..b5 (ISO 14443-3), so the reader sends the
 *    contract's 0x02 (FSD 32, 106 kbps both ways);
 *  - iso14b_parse_reqb() rejects RFU PARAM bits b8..b6 and N > 16 (n_exp 5..7);
 *  - iso14b_build_atqb() is added (the PICC and the tests share it);
 *  - the parsers used on the tag path (parse_reqb, parse_slot_marker, afi_match) are RF_RAMFUNC. */
#ifndef ISO14B_CMD_H
#define ISO14B_CMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso14b_frame.h"

#define ISO14B_CMD_REQB    0x05u   /* APf: REQB / WUPB (and, with a non-zero high nibble, Slot-MARKER) */
#define ISO14B_CMD_ATQB    0x50u   /* ATQB first byte; also HLTB command byte */
#define ISO14B_CMD_HLTB    0x50u
#define ISO14B_CMD_ATTRIB  0x1Du
#define ISO14B_ATQB_MIN    12u     /* no CRC */
#define ISO14B_ATQB_MAX    13u
#define ISO14B_ATTRIB_MIN  9u      /* 1D PUPI[4] P1 P2 P3 P4, no INF */
#define ISO14B_HLTB_LEN    5u

typedef struct {
    uint8_t pupi[4], app[4], proto[4]; uint8_t proto_len;  /* 3 or 4 (extended) */
    /* parsed */
    uint8_t bitrate, fsci, proto_type, fwi, adc, fo, sfgi;
} iso14b_atqb_t;

/* REQB/WUPB: 05 AFI PARAM (3 bytes, no CRC). PARAM = n_exp | wupb<<3 | ext<<4. n_exp > 4 -> 0 (nothing written). */
size_t iso14b_build_reqb(uint8_t *out, uint8_t afi, uint8_t n_exp /*0..4*/, bool wupb, bool ext);
/* Slot-MARKER: ((slot-1) << 4) | 5 (1 byte); slot 2..16, else 0. */
size_t iso14b_build_slot_marker(uint8_t *out, uint8_t slot /*2..16*/);
/* ATTRIB: 1D PUPI P1 P2 P3 P4 [INF]; returns 9 + inf_len, or 0 if max is too small. */
size_t iso14b_build_attrib(uint8_t *out, size_t max, const uint8_t pupi[4], uint8_t p1, uint8_t p2,
                           uint8_t p3, uint8_t p4, const uint8_t *inf, size_t inf_len);
/* HLTB: 50 PUPI (5 bytes). */
size_t iso14b_build_hltb(uint8_t *out, const uint8_t pupi[4]);
/* ATQB: 50 PUPI APP PROTO (12 or 13 bytes by proto_len, 3 or 4; other -> 0). Builds from the raw fields. */
size_t iso14b_build_atqb(uint8_t *out, const iso14b_atqb_t *a);

bool iso14b_parse_atqb(const uint8_t *d, size_t n, iso14b_atqb_t *a);       /* n = 12 or 13 (no CRC) */
bool iso14b_parse_reqb(const uint8_t *d, size_t n, uint8_t *afi, uint8_t *n_exp, bool *wupb, bool *ext);
int  iso14b_parse_slot_marker(const uint8_t *d, size_t n);                   /* slot 2..16 or -1 */
/* AFI rule (request -> card): 00 -> all; X0 -> card family X; otherwise exact (this covers 0Y). */
bool iso14b_afi_match(uint8_t req_afi, uint8_t card_afi);

#endif
