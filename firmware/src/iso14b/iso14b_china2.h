// SPDX-License-Identifier: MIT
/* CHINA_II personality and a generic Type B card (docs/m2c-iso14b-design.md §9.3). Pure C, no SDK.
 *
 * CHINA_II frames are the commonly published behaviour of the Chinese 2nd-generation ID card (ATQB, the ATTRIB answer
 * and the `00 36 00 00 08` UID command). They are facts, not code, and are UNVERIFIED on real cards (§14.5).
 *
 * iso14b_china2_card() keeps the POINTER to uid[8] in card->ctx: the caller's array must outlive the card. */
#ifndef ISO14B_CHINA2_H
#define ISO14B_CHINA2_H

#include <stdint.h>

#include "iso14b_picc.h"

#define ISO14B_CHINA2_UID_LEN 8u

/* PUPI 00000000, AppData D1 03 86 0C, ProtInfo 00 80 80 (FSCI 8, Protocol_Type 0, FWI 8, no CID), AFI 00,
 * attrib_cid_echo 1, on_frame = iso14b_china2_frame. */
void iso14b_china2_card(iso14b_card_t *c, const uint8_t uid[ISO14B_CHINA2_UID_LEN]);
/* The raw handler: ctx = uid[8]; `00 36 00 00 08` -> UID[8] 90 00 (10 bytes), everything else -> silence (0). */
uint32_t iso14b_china2_frame(void *ctx, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max);
/* A plain Type B card: given PUPI, AppData 0, ProtInfo 00 50 40 (FSCI 5 = 64 B, Protocol_Type 0, FWI 4), AFI 00,
 * CID 0 in the ATTRIB answer, on_frame NULL (silence). */
void iso14b_generic_card(iso14b_card_t *c, const uint8_t pupi[4]);

#endif
