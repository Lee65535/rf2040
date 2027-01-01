// SPDX-License-Identifier: MIT
/* ISO 14443-3 Type B reader transactions over an injected transport (docs/m2c-iso14b-design.md §9.4). Pure C, no SDK.
 *
 * The transport (iso14b_reader_rf.[ch] on the engine in firmware, fake cards in tests, air14b through the real codecs
 * in S4) sends `wire` (CRC_B included) and returns the received frame, CRC included. All waits are in 1/fc.
 *
 * Decisions beyond the contract (also in §15 "As built"):
 *  - ATTRIB Param2 = 0x02 (FSDI 2 in b4..b1, rate bits 00 = 106 kbps both ways), as in the contract;
 *  - the CID sent is 0 unless the card's ProtInfo FO b1 (mask 0x01) announces CID support; the ATTRIB answer must be
 *    1 byte + CRC with that CID in its low nibble (else RF_FRAMEERR); the answer byte goes to *mbli_cid;
 *  - HLTB: the answer must be `00` + CRC, else RF_NAK (any other byte) / RF_FRAMEERR (shape);
 *  - raw frames: the whole frame incl. CRC is capped at ISO14B_PCD_FSD (32) bytes, so the payload is at most 30; a
 *    longer received payload than rx_max gives RF_OVERFLOW; tx incl. CRC must fit ISO14B_FRAME_MAX, else RF_PARAM;
 *  - detect() slot numbers are 1-based (slot 1 = the REQB/WUPB itself) and slots are always run to the end;
 *    RF_OVERFLOW / RF_COLLISION from the transport also count as collisions; any other transport error aborts. */
#ifndef ISO14B_PCD_H
#define ISO14B_PCD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso14b_cmd.h"
#include "iso14b_frame.h"
#include "rf_types.h"

#define ISO14B_PCD_FSDI 2u   /* ATTRIB Param2 b4..b1 (b8..b5 = 0: 106 kbps both ways) */
#define ISO14B_PCD_FSD 32u   /* FSD declared in ATTRIB (FSDI 2), bytes incl. CRC */

typedef rf_status_t (*iso14b_pcd_xfer_fn)(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc,
                                           uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);  /* wire incl. CRC both ways */
typedef struct { iso14b_pcd_xfer_fn xfer; void *ctx; } iso14b_pcd_t;
#define ISO14B_WAIT_ATQB 0u   /* wait_nfc sentinel: the ATQB window */
typedef struct { iso14b_atqb_t atqb; uint8_t slot; } iso14b_found_t;

/* REQB/WUPB (slot 1) then Slot-MARKERs 2..2^n_exp. In each slot a valid ATQB is recorded (at most max entries,
 * *n = how many); a damaged frame counts in *collisions; no answer = empty slot. n_exp 0..4, else RF_PARAM.
 * RF_OK if n > 0, else RF_CRCERR if there were only collisions, else RF_NORESP. */
rf_status_t iso14b_pcd_detect(const iso14b_pcd_t *p, uint8_t afi, uint8_t n_exp, bool wupb,
                              iso14b_found_t *out, uint32_t max, uint32_t *n, uint32_t *collisions);
rf_status_t iso14b_pcd_attrib(const iso14b_pcd_t *p, const iso14b_atqb_t *a, uint8_t cid, uint8_t *mbli_cid);
rf_status_t iso14b_pcd_hltb(const iso14b_pcd_t *p, const iso14b_atqb_t *a);
rf_status_t iso14b_pcd_raw(const iso14b_pcd_t *p, const iso14b_atqb_t *a, const uint8_t *tx, uint32_t n,
                           uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);   /* CRC appended / checked + stripped */

#endif
