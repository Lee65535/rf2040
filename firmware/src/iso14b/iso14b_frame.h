// SPDX-License-Identifier: MIT
/* ISO/IEC 14443 Type B wire constants, CRC_B and timing helpers, pure C
 * (docs/m2c-iso14b-design.md §2, §3). No SDK includes: built by the firmware
 * and by tests/host.
 *
 * Written fresh from ISO/IEC 14443-3 (CRC_B = CRC-16/X-25: reflected 0x8408,
 * init 0xFFFF, final xor 0xFFFF). Frames passed around the protocol layer carry
 * the CRC_B LOW byte first, as on the air.
 *
 * Time units: "nfc" = 1/fc (fc = 13.56 MHz); convert with rf_ratio.h only. */
#ifndef ISO14B_FRAME_H
#define ISO14B_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_ratio.h"
#include "rf_types.h"

#define ISO14B_ETU_NFC           128u    /* 1 etu = 128/fc (106 kbps) */
#define ISO14B_FS_NFC             16u    /* subcarrier period 1/fs = 16/fc */
#define ISO14B_TR0_MIN_NFC      1024u    /* 64/fs */
#define ISO14B_TR0_ATQB_MAX_NFC 4096u    /* 256/fs */
#define ISO14B_TR1_MIN_NFC      1280u    /* 80/fs */
#define ISO14B_TR1_MAX_NFC      3200u    /* 200/fs */
#define ISO14B_FWT_ATQB_NFC     7680u    /* [std-check] */
#define ISO14B_FRAME_MAX         256u    /* bytes incl. CRC (FSC/FSD 256) */
#define ISO14B_PICC_RX_MAX        64u    /* tag: advertised FSCI 5, incl. CRC */
#define ISO14B_PICC_TX_MAX        64u    /* tag: longest answer, no CRC */

/* CRC_B over d[0..n-1]. RF_RAMFUNC: loop-free per byte, no libc, no division. */
uint16_t iso14b_crc(const uint8_t *d, size_t n);
/* d[n] = low byte, d[n+1] = high byte (d must have room for n + 2). */
void iso14b_crc_append(uint8_t *d, size_t n);
/* n >= 3; the trailing two bytes are the CRC (low byte first). */
bool iso14b_crc_ok(const uint8_t *d, size_t n);
/* FWT in 1/fc: 4096 << fwi for fwi 0..14; anything above 14 (15 is RFU) -> FWI 4 (ISO default, 4.83 ms). */
uint32_t iso14b_fwt_nfc(uint8_t fwi);
/* FSCI/FSDI -> bytes: 16,24,32,40,48,64,96,128,256; above 8 -> 256. */
uint16_t iso14b_fsc_bytes(uint8_t fsci);

#endif
