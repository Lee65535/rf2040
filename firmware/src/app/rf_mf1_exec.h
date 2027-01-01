// SPDX-License-Identifier: MIT
/* MF1 reader mode executor (docs/m3-design.md §5.9, Mode 0x0300; M3-S3). core0 (the dispatcher's
 * RF_OP_MF1, via the slice hook rf_hook_mf1_exec; shared with PN532 InDataExchange, §6.2). Flash code.
 *
 * Standard authenticated MIFARE Classic operations with a KNOWN key over the existing 14A reader
 * transport (iso14a_reader_pcd) and mf1_reader (crypto1): activation, AUTH 60/61, READ, WRITE, value
 * operations, TRANSFER, HALT. Nothing else: no key search, no nonce collection, no attack of any kind.
 *
 * Data-port byte 0 = command, PN532 MIFARE layout [UM0701]:
 *   26 | 52                  REQA / WUPA + anticollision + select (iso14a_pcd_activate). out = ATQA[2]
 *                            (air order) SAK uid_len UID[uid_len]; the card is kept for AUTH.
 *   60 | 61 blk key[6] [uid4] mf1_reader_auth (key A / B). uid4 (4 bytes, the cipher UID big-endian as on
 *                            the air) is optional; default = the last four UID bytes of the selected
 *                            card (0 if none was selected since boot).
 *   30 blk                   mf1_reader_read -> out = 16 B
 *   A0 blk d[16]             mf1_reader_write
 *   C0 | C1 | C2 blk v[4]    mf1_reader_value (decrement / increment / restore), v little-endian
 *   B0 blk                   mf1_reader_transfer
 *   50                       authenticated: mf1_reader_halt (the encrypted HALT); otherwise a plain HLTA
 *                            (iso14a_pcd_hlta). The session ends either way (review fix: mf1_reader_halt
 *                            alone sent nothing without an AUTH, yet answered DONE)
 * NFCStatus / RxLen per nfcstatus_from_mf1 (§5.5): DONE / AUTHOK / AUTHERR / WRITEOK / WRITEERR /
 * TIMEOUT / BITERR; any other command byte 0x0040. Decisions beyond §5.9 (§15.10):
 *   - a known command shorter than its layout (30/B0 < 2 bytes, A0 < 18, C0-C2 < 6), 60/61 with other
 *     than 8 or 12 bytes, or an out buffer too small for its answer is not sent: RF_PARAM, NFCStatus
 *     RM_ST_PARAM (0x4040, the rf2040 parameter-error value, D5), RxLen 0; longer writes ignore the
 *     extra bytes;
 *   - the field state is the transport's: with the field off every exchange returns RF_FIELD_OFF and
 *     the result is TIMEOUT (§5.9 "the field must be on"), HALT included (nfcstatus_from_mf1);
 *   - activation re-initialises the MF1 session (authed = false): a new card starts clean.
 * Return value: the raw mf1_reader / activation status (the PN532 mapping, §6.2); *out_n = answer bytes
 * written to j->out (= RxLen); *nfc_status = the S10 NFCStatus value. */
#ifndef RF_MF1_EXEC_H
#define RF_MF1_EXEC_H

#include <stdint.h>

#include "rf_types.h"
#include "rf_mailbox.h"     /* rf_mf1_job_t */
#include "iso14a_pcd.h"     /* iso14a_card_t */

rf_status_t rf_mf1_exec(const rf_mf1_job_t *j, uint16_t *out_n, uint16_t *nfc_status);

/* The card AUTH defaults to (PN532 InListPassiveTarget, M3-S4, activates through its own path); NULL
 * forgets it. Also ends any MF1 session. */
void rf_mf1_exec_set_card(const iso14a_card_t *card);

/* Host tests: the transport (default iso14a_reader_pcd()). */
void rf_mf1_exec_set_pcd(iso14a_pcd_t *pcd);

#endif /* RF_MF1_EXEC_H */
