// SPDX-License-Identifier: MIT
/* ISO/IEC 15693 wire constants, timing, frame caps and UID / AFI helpers, pure C (docs/m2c-iso15693-design.md
 * §2.3, §3). No SDK includes: built by the firmware and by tests/host.
 *
 * Written fresh from ISO/IEC 15693-2/-3. CRC (C2): ISO/IEC 13239 = CRC-16/X-25 = CRC_B, so the 14B functions
 * iso14b_crc / iso14b_crc_append / iso14b_crc_ok (iso14b_frame.h, RF_RAMFUNC) are used directly; frames passed
 * around the protocol layer carry the CRC LOW byte first, as on the air.
 *
 * UID order: arrays hold the UID in AIR order (LSB first): uid[0] .. uid[5], uid[6] = IC manufacturer code,
 * uid[7] = 0xE0. iso15693_uid_to_msb() gives the print order.
 *
 * Time units: "nfc" = 1/fc (fc = 13.56 MHz); convert with rf_ratio.h only. */
#ifndef ISO15693_FRAME_H
#define ISO15693_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso14b_frame.h"   /* iso14b_crc* (C2) */
#include "rf_ratio.h"
#include "rf_types.h"

/* request flags (b1 = LSB) */
#define ISO15693_REQ_SUBCARRIER 0x01u   /* 1 = two subcarriers (unsupported: silence) */
#define ISO15693_REQ_DATA_RATE  0x02u   /* 1 = high */
#define ISO15693_REQ_INVENTORY  0x04u
#define ISO15693_REQ_PROTO_EXT  0x08u
#define ISO15693_REQ_SELECT     0x10u   /* b3 = 0: Select flag */
#define ISO15693_REQ_AFI        0x10u   /* b3 = 1: AFI present */
#define ISO15693_REQ_ADDRESS    0x20u   /* b3 = 0: Address flag */
#define ISO15693_REQ_NB_SLOTS_1 0x20u   /* b3 = 1: Nb_slots (1 = one slot) */
#define ISO15693_REQ_OPTION     0x40u
#define ISO15693_REQ_RFU        0x80u
#define ISO15693_VCD_FLAGS_BASE 0x02u   /* reader: high rate, one subcarrier */
#define ISO15693_RSP_ERROR      0x01u   /* response flags b1 */

/* commands */
#define ISO15693_CMD_INVENTORY   0x01u
#define ISO15693_CMD_STAY_QUIET  0x02u
#define ISO15693_CMD_READ1       0x20u
#define ISO15693_CMD_WRITE1      0x21u
#define ISO15693_CMD_LOCK        0x22u
#define ISO15693_CMD_READN       0x23u
#define ISO15693_CMD_WRITEN      0x24u
#define ISO15693_CMD_SELECT      0x25u
#define ISO15693_CMD_RESET_RDY   0x26u
#define ISO15693_CMD_WRITE_AFI   0x27u
#define ISO15693_CMD_LOCK_AFI    0x28u
#define ISO15693_CMD_WRITE_DSFID 0x29u
#define ISO15693_CMD_LOCK_DSFID  0x2Au
#define ISO15693_CMD_SYSINFO     0x2Bu
#define ISO15693_CMD_SECSTAT     0x2Cu
#define ISO15693_CMD_CUSTOM_LO   0xA0u   /* custom / proprietary: 0xA0..0xDF carry the IC mfg code */
#define ISO15693_CMD_CUSTOM_HI   0xDFu
#define ISO15693_IS_CUSTOM(c)    ((uint8_t)((c) - ISO15693_CMD_CUSTOM_LO) <= (uint8_t)(ISO15693_CMD_CUSTOM_HI - ISO15693_CMD_CUSTOM_LO))

/* error codes [std-check: 15693-3 table] */
#define ISO15693_ERR_NOT_SUPP   0x01u
#define ISO15693_ERR_FORMAT     0x02u
#define ISO15693_ERR_OPTION     0x03u
#define ISO15693_ERR_UNKNOWN    0x0Fu
#define ISO15693_ERR_BLK_NA     0x10u
#define ISO15693_ERR_LOCKED_ALR 0x11u
#define ISO15693_ERR_LOCKED     0x12u
#define ISO15693_ERR_PROG       0x13u
#define ISO15693_ERR_LOCK_FAIL  0x14u

/* timing (1/fc) */
#define ISO15693_T1_NOM_NFC     4352u
#define ISO15693_T1_MIN_NFC     4320u
#define ISO15693_T1_MAX_NFC     4384u
#define ISO15693_T2_MIN_NFC     4192u    /* [std-check] end of the VICC EOF -> next VCD SOF/EOF */
#define ISO15693_T3_MIN_NFC     6432u    /* [std-check] empty slot: t1max + VICC SOF (high rate) */
#define ISO15693_T3_MIN_LOW_NFC 12576u   /* same at the low data rate */
#define ISO15693_WRITE_MAX_NFC  271200u  /* [std-check] option 0 write answer within 20 ms */
#ifndef ISO15693_VICC_T1_NFC
#define ISO15693_VICC_T1_NFC    ISO15693_T1_NOM_NFC   /* the tag's t1 (§2.3) */
#endif
_Static_assert(ISO15693_VICC_T1_NFC >= ISO15693_T1_MIN_NFC && ISO15693_VICC_T1_NFC <= ISO15693_T1_MAX_NFC,
               "ISO15693_VICC_T1_NFC inside t1 min..max");
_Static_assert(ISO15693_T3_MIN_NFC == ISO15693_T1_MAX_NFC + 2048u &&
               ISO15693_T3_MIN_LOW_NFC == ISO15693_T1_MAX_NFC + 8192u, "t3 = t1max + VICC SOF");

/* frame caps (bytes) */
#define ISO15693_VICC_RX_MAX     64u    /* tag: request incl. CRC */
#define ISO15693_VICC_TX_MAX    160u    /* tag answer at high rate, flags incl., CRC excl. */
#define ISO15693_VICC_TX_MAX_LOW 38u    /* same at low rate */
#define ISO15693_VCD_TX_MAX      64u    /* reader request incl. CRC */
#define ISO15693_UID_LEN          8u
#define ISO15693_UID_MSB       0xE0u    /* uid[7] (air order) */

/* AFI rule (request -> card) [std-check, as ISO 14443-3]: 00 -> all; X0 -> card family X, any sub-family;
 * 0Y -> exactly 0Y; XY -> exactly XY. RF_RAMFUNC. */
bool iso15693_afi_match(uint8_t req_afi, uint8_t card_afi);
/* air order (uid[0] = LSB) -> print order (msb[0] = 0xE0); the same function converts back. */
void iso15693_uid_to_msb(const uint8_t air[8], uint8_t msb[8]);

#endif
