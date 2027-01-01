// SPDX-License-Identifier: MIT
/* ISO 15693 tag personality: a generic "ICODE SLIX-like" card image (docs/m2c-iso15693-design.md §9.3). Pure C.
 *
 * UID (air order) = fid[3..7], 01 (ICODE family [std-check]), 04 (NXP), E0, with uid[4] bits 4..3 forced to the
 * SLIX type value 10b: uid[4] = (fid[7] & 0xE7) | 0x10 [dsheet-check]. 28 blocks x 4 B, IC ref 01 [std-check],
 * DSFID 00, AFI 00, no locks. Block 0 = T5T CC E1 40 0D 01 (MLEN 0x0D: (112 - 4) / 8, the T5T_Area excludes the
 * CC [std-check: NFC Forum T5T]); block 1 = 03 00 FE 00 (empty NDEF TLV + terminator); the rest 0. on_custom NULL
 * (own-mfg custom commands get error 01). The image is "SLIX-like", not a byte copy of any datasheet.
 *
 * The card keeps the POINTER to mem (the caller's array must outlive the card); fid is only read. */
#ifndef ISO15693_GENERIC_H
#define ISO15693_GENERIC_H

#include <stdint.h>

#include "iso15693_vicc.h"

#define ISO15693_GENERIC_BLOCKS 28u
#define ISO15693_GENERIC_BSIZE   4u
#define ISO15693_GENERIC_IC_REF  0x01u
#define ISO15693_GENERIC_MEM    (ISO15693_GENERIC_BLOCKS * ISO15693_GENERIC_BSIZE)
_Static_assert(ISO15693_GENERIC_BLOCKS <= ISO15693_VICC_BLOCKS_MAX, "generic card fits the lock bitmap");

/* fid: the 8-byte flash unique ID (fid[3..7] are used). mem: 112 bytes, (re)initialised here. */
void iso15693_generic_card(iso15693_card_t *c, uint8_t mem[28 * 4], const uint8_t fid[8]);

#endif
