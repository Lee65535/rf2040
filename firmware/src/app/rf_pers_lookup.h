// SPDX-License-Identifier: MIT
/* Personality table (docs/m3-design.md §3.7; M3-S1): rf_pers_lookup (declared in rf_pers.h) and the
 * image-dependent refinement rf_pers_resolve. Pure C: no SDK headers (core1's regmap thread and core0
 * call them; never from an ISR).
 *
 * rf_pers_lookup(mode, rfconfig, d) knows only the registers, so d carries the NOMINAL geometry of the
 * Mode (S10 X_RegPara.h:22-27 counts for 15693, the NTAG variant of Mode 0x0001-0x0003 / 0x0201-0x0203,
 * the largest NTAG21x (216) for FILE 0x0403 "any NTAG21x"). rf_pers_resolve(d, img, len, info) then
 * applies the §4.4 rules to the image itself: the NTAG variant from CC byte [14] and the 15693 block
 * count from the UID (§3.7 geometry table, for every 15693 Mode, G-57), through the S2 validators
 * (rf_img_check), and writes the resolved img_len / blocks / uid_len back into d. rf_pers_start
 * (rf_pers.c) runs it on the image it is given; a Mode/image mismatch is a warning (info->warn).
 *
 * As built (§15.7 S1a):
 *  - Mode 0x0000 -> true, kind RF_PERS_NONE (the "stop + register reset" row; the regmap handles that
 *    Mode itself and never asks). 0x0100 (reader) and 0x0300 (MF1 reader) are not personalities -> false.
 *  - iSLIX2 (0x000A / 0x020A) is supported: the 15693 slice raised ISO15693_VICC_BLOCKS_MAX to 80 (O-17).
 *  - The 15693 rows exist only with RF2040_HAVE_ISO15693 (else false, 0x0040), as nfc_proto_built.
 *  - d->blocks: NTAG pages, MF1 blocks, 15693 user blocks, FeliCa image blocks (24), CHINA_II 0.
 *  - d->sm2 uses the rf_tag_sm2_t values (RF_PERS_SM2_*; rf_pers.c static-asserts them equal). */
#ifndef RF_PERS_LOOKUP_H
#define RF_PERS_LOOKUP_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_pers.h"
#include "store/rf_slot_img.h"

/* = rf_tag_sm2_t (hal/rf_tag.h; not included here: SDK) */
#define RF_PERS_SM2_NONE   0u
#define RF_PERS_SM2_FELICA 1u
#define RF_PERS_SM2_CHIP8  2u
#define RF_PERS_SM2_CHIP16 3u

/* Mode high bytes (S10 X_RegPara.h) */
#define RF_PERS_MODE_FLASH  0x00u   /* 0x00tt: flash slot */
#define RF_PERS_MODE_TAG    0x02u   /* 0x02tt: flash slot (TAG) */
#define RF_PERS_MODE_FILE   0x04u   /* 0x04tt: FILE_TAG record (§7.3) */

/* The Mode the desc came from, as rf_img_check wants it (0x00tt flash / 0x04tt FILE). */
static inline uint16_t rf_pers_desc_mode(const rf_pers_desc_t *d)
{
    return (uint16_t)(((d->src == RF_PERS_SRC_FILE) ? 0x0400u : 0x0000u) | d->tag_type);
}

/* Validate img against d's layout (§4.4) and resolve the image-dependent geometry into d (img_len,
 * blocks, uid_len). info (may be NULL) gets the validator's result (UID, ATQA/SAK, AFI/DSFID, warnings).
 * RF_IMG_OK, or the validator's error (d untouched then). Kinds without a slot layout (NONE,
 * SNIFF_MF1) -> RF_IMG_KIND. */
rf_img_err_t rf_pers_resolve(rf_pers_desc_t *d, const uint8_t *img, uint32_t len, rf_img_info_t *info);

#endif /* RF_PERS_LOOKUP_H */
