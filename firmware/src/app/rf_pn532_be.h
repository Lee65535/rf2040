// SPDX-License-Identifier: MIT
/* The core0 PN532 backend (docs/m3-design.md §6.2 "pn532_be_t", §3.3; M3-S4): the pn532_be_t vtable the
 * dispatcher's RF_OP_PN532 hands to pn532_job_step (rf_hook_pn532_be). core0 only, flash.
 *
 *  field      rf_reader_field(proto, on); an on after this backend's off waits until the field has been off
 *             RF_PN532_FIELD_RESET_US (t_RESET, review fix §15.11), so every field cycle resets the PICCs
 *  xfer       rf_reader_xfer_pn532 (PN532 result units: CRC stripped, ParityDisable raw bytes; rf_reader.h)
 *  a_activate the §5.9 data-port command 52 (WUPA) / 26 (REQA) through rf_hook_mf1_exec, so the MF1 reader
 *             (M3-S3 rf_mf1_exec) owns the selected card for a following InDataExchange auth / read;
 *             a supplied UID goes directly to iso14a_pcd_reselect, with the result registered by
 *             rf_mf1_exec_set_card. ats != NULL and SAK bit5: RATS E0 50 (FSDI 5 = 64 B, CID 0; TX + RX
 *             CRC, window FWT_activation 71680/fc); a failed RATS keeps the activation (ats_len 0)
 *  mf1        rf_hook_mf1_exec with the PN532 MIFARE layout (= the §5.9 data-port layout); its NFCStatus is
 *             mapped back to an rf_status_t (rf_pn532_mf1_status)
 *  f_poll     FeliCa Polling 06 00 SC RC TSN (TX + RX CRC, slot window TSN); answer LEN 01 IDm PMm [RD]
 *  b_reqb     REQB 05 AFI 00 (TX + RX CRC, window FWT_ATQB 7680/fc); answer the ATQB 50 PUPI ...
 *  abort      rf_dispatch_cur_aborted (the job's own seq, §3.3)
 *  beat       rf_dispatch_beat
 * [§15.11 D-S4.4: the file lives in src/app (§1.1 places the core0 binding beside rf_reader / rf_dispatch;
 *  the S4 task text said src/host); the MF1 path goes through rf_hook_mf1_exec (S1's hook, NFCStatus
 *  out) rather than §5.9's rf_mf1_exec(…, *out_n, *nfc_status) raw-status signature, which does not exist
 *  until M3-S3 merges.] */
#ifndef RF_PN532_BE_H
#define RF_PN532_BE_H

#include <stdint.h>

#include "pn532_cmd.h"

const pn532_be_t *rf_pn532_be(void);

/* rf_hook_mf1_exec's (rc, NFCStatus) as the rf_status_t pn532_cmd maps to a PN532 status:
 * rc != RF_RC_OK or NOTEXEC (0x0040 family) -> RF_PARAM; AUTHERR -> RF_AUTHERR; WRITEERR -> RF_NAK;
 * CRCERR -> RF_CRCERR; BITERR -> RF_PARITYERR; TIMEOUT -> RF_TIMEOUT; NORESP -> RF_NORESP;
 * DONE / AUTHOK / WRITEOK -> RF_OK; anything else RF_PARAM. Pure (no SDK). */
rf_status_t rf_pn532_mf1_status(int32_t rc, uint16_t nfc_status);

#define RF_PN532_RATS_WAIT_NFC 71680u   /* ISO/IEC 14443-4 FWT_activation (the RATS answer window) */
/* the shortest field-off time of a field cycle: ISO/IEC 14443-3 t_RESET (5 ms), NFC Forum Activity
 * t_FIELD_OFF (5.1 ms); a powered PICC returns to IDLE (POWER-OFF) only after it */
#define RF_PN532_FIELD_RESET_US 5100u

#endif /* RF_PN532_BE_H */
