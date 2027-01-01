// SPDX-License-Identifier: MIT
/* Slot image layouts: pure validators rf_img_* and the layout writers rf_pers_export uses
 * (docs/m3-design.md §4.4; personality table §3.7; G-45, G-57). M3-S2 pure subset.
 *
 * Slots are headerless raw images, as in S11 (§4.3): the Mode decides the type. A validator checks
 * that an image can start its personality and returns what rf_pers_start (M3-S1) needs (UID, geometry,
 * ATQA/SAK, AFI/DSFID, system code). Validators cannot detect a 0xFF tail (§4.3); the slot commit log
 * does that (rf_flash_log.h).
 *
 * Layouts (§4.4):
 *   NTAG213/215/216  pages from page 0, 4 B each: 45/135/231 pages = 180/540/924 B. Variant from CC
 *                    byte [14]: 0x12 -> 213, 0x3E -> 215, 0x6D -> 216, anything else -> 215 (S11
 *                    X_Ntag.c:290-293). Checks = ntag21x_load's (BCC0, BCC1, UID0/UID3 != 0x88), so
 *                    an image passes here iff ntag21x_load accepts its first npages*4 bytes
 *                    (cross-checked in test_slot_layouts). A Mode/CC mismatch only warns.
 *   MF1 1K / 4K      raw blocks 0..63 / 0..255 (1024 / 4096 B); block 0 = UID (4 B + BCC, or 7 B) +
 *                    manufacturer data; ATQA/SAK by Mode (4B1K 0004/08, 7B1K 0044/08, 4B4K 0002/18,
 *                    7B4K 0042/18, mf1_card.h). UID0 (and 7B: UID3) == 0x88 is refused, as
 *                    mf1_card_default does; a wrong 4B BCC only warns (magic-card dumps carry one; the
 *                    PICC computes its own BCC).
 *   ISO 15693        [0..7] UID wire order (LSB first, [7] = 0xE0), [10] AFI, [11] DSFID, [8..9] and
 *                    [12..15] reserved (0), block i at 0x10 + 4*i, length (N + 4) * 4; N from the UID
 *                    (§3.7 table, S11 X_15693_info) for every 15693 Mode (G-57). N above
 *                    RF_IMG_15693_BLOCKS_MAX (80 since O-17: iSLIX2 fits) is unsupported. UID[7] != 0xE0,
 *                    non-zero reserved bytes and a Mode family mismatch (0x0C TI 0x07; 0x08..0x0B NXP
 *                    0x04) only warn.
 *   CHINA_II         bytes 0..7 UID; rest ignored [inf].
 *   FeliCa Lite-S    0..7 IDm, 8..15 PMm, 16..17 system code (big-endian), then 16 B blocks 0x00..0x0E
 *                    (S_PAD0..13, REG) and 0x80..0x88 (RC, MAC, ID, D_ID, SER_C, SYS_C, CKV, CK, MC):
 *                    18 + 24 * 16 = 402 B [inf]. The mapping onto felica_card_t is M3-S1's
 *                    (rf_pers_start / rf_pers_export).
 * Every validator refuses an image whose used bytes are all 0xFF (an erased slot) with RF_IMG_BLANK [inf].
 *
 * Writers (rf_img_*_put) produce exactly these layouts from plain engine memory, so M3-S1's
 * rf_pers_export is a switch over the personality calling one of them; they write img_len bytes and
 * leave [img_len, max) untouched (the 4 KB slot tail stays as the caller had it). A writer returns 0
 * (and writes nothing) when max is too small. 15693 reserved bytes are written as 0.
 *
 * Pure C: no SDK headers, no engine headers, no libc calls. rf_pers.h only for rf_pers_kind_t. */
#ifndef RF_SLOT_IMG_H
#define RF_SLOT_IMG_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_pers.h"   /* rf_pers_kind_t (src/app) */

/* The 15693 engine's block limit: ISO15693_VICC_BLOCKS_MAX, 80 since the 15693 merge (O-17: iSLIX2 is
 * supported). This header stays free of engine headers, so the value is repeated here; M3-S1
 * static-asserts the two equal (src/app/rf_pers.c, tests/host/test_pers_lookup.c). */
#ifndef RF_IMG_15693_BLOCKS_MAX
#define RF_IMG_15693_BLOCKS_MAX 80u
#endif

typedef enum {
    RF_IMG_OK = 0,
    RF_IMG_SHORT,         /* len below what the layout needs */
    RF_IMG_BLANK,         /* every used byte 0xFF */
    RF_IMG_UID,           /* UID the PICC layer refuses (cascade tag 0x88, NTAG BCC) */
    RF_IMG_UNSUPPORTED,   /* geometry beyond the engine (15693 N > RF_IMG_15693_BLOCKS_MAX) */
    RF_IMG_KIND           /* no slot layout for this personality / Mode */
} rf_img_err_t;

#define RF_IMG_W_MODE 0x01u   /* Mode vs image (NTAG variant, 15693 family): logged only */
#define RF_IMG_W_BCC  0x02u   /* MF1 4B block-0 BCC wrong */
#define RF_IMG_W_RSVD 0x04u   /* 15693 reserved header bytes not 0 */
#define RF_IMG_W_UID  0x08u   /* 15693 UID[7] != 0xE0 */

typedef struct {
    uint8_t  kind;        /* rf_pers_kind_t */
    uint8_t  warn;        /* RF_IMG_W_* */
    uint16_t img_len;     /* bytes of the slot image used */
    uint16_t blocks;      /* NTAG pages, MF1 blocks, 15693 user blocks, FeliCa blocks (24) */
    uint16_t variant;     /* NTAG 213/215/216; MF1 1 or 4 (K); 0 otherwise */
    uint8_t  uid_len;     /* NTAG 7, MF1 4|7, 15693/CHINA_II 8, FeliCa 8 (IDm) */
    uint8_t  uid[8];      /* image order (15693: wire order, LSB first) */
    uint8_t  atqa[2];     /* NTAG / MF1, on-air order */
    uint8_t  sak;
    uint8_t  afi, dsfid;  /* 15693 */
    uint16_t sys_code;    /* FeliCa, as a number (image bytes 16..17 big-endian) */
} rf_img_info_t;

/* Layout constants */
#define RF_IMG_SLOT_MAX       4096u
#define RF_IMG_15693_HDR      16u
#define RF_IMG_15693_BLK      4u
#define RF_IMG_FEL_HDR        18u
#define RF_IMG_FEL_USER       15u    /* 0x00..0x0E */
#define RF_IMG_FEL_SYS        9u     /* 0x80..0x88 */
#define RF_IMG_FEL_LEN        (RF_IMG_FEL_HDR + 16u * (RF_IMG_FEL_USER + RF_IMG_FEL_SYS))   /* 402 */
#define RF_IMG_CHINA2_LEN     8u

uint16_t     rf_img_ntag_variant(uint8_t cc2);                 /* CC byte [14] -> 213 / 215 / 216 */
uint16_t     rf_img_ntag_pages(uint16_t variant);              /* 45 / 135 / 231, 0 for others */
uint16_t     rf_img_15693_blocks(const uint8_t uid[8]);        /* §3.7 table, uid in image order */
static inline uint32_t rf_img_15693_len(uint16_t n) { return ((uint32_t)n + 4u) * 4u; }
static inline uint32_t rf_img_15693_block_off(uint16_t i) { return RF_IMG_15693_HDR + RF_IMG_15693_BLK * (uint32_t)i; }
int32_t      rf_img_felica_block_off(uint8_t blk);             /* image offset of a FeliCa block, -1 if none */

/* expect: 213 / 215 / 216, or 0 = any NTAG21x (FILE 0x0403). */
rf_img_err_t rf_img_ntag(const uint8_t *img, uint32_t len, uint16_t expect, rf_img_info_t *o);
/* tag_type: Mode low byte 0x04 4B1K, 0x05 7B1K, 0x06 4B4K, 0x07 7B4K. */
rf_img_err_t rf_img_mf1(const uint8_t *img, uint32_t len, uint8_t tag_type, rf_img_info_t *o);
/* tag_type: 0x08..0x0C, 0x0F (family check only; anything else: no family check). */
rf_img_err_t rf_img_15693(const uint8_t *img, uint32_t len, uint8_t tag_type, rf_img_info_t *o);
rf_img_err_t rf_img_china2(const uint8_t *img, uint32_t len, rf_img_info_t *o);
rf_img_err_t rf_img_felica(const uint8_t *img, uint32_t len, rf_img_info_t *o);
/* By personality kind and the S10 Mode register (0x00tt / 0x02tt flash, 0x04tt FILE): the validator
 * the §3.7 row names. RF_PERS_NONE / RF_PERS_SNIFF_MF1 / unknown -> RF_IMG_KIND. */
rf_img_err_t rf_img_check(uint8_t kind, uint16_t mode, const uint8_t *img, uint32_t len, rf_img_info_t *o);

/* Writers (rf_pers_export, M3-S1). Return the bytes written, 0 if max is too small. */
uint32_t rf_img_ntag_put(uint8_t *img, uint32_t max, const uint8_t *pages, uint16_t npages);
uint32_t rf_img_mf1_put(uint8_t *img, uint32_t max, const uint8_t *blocks, uint16_t nblocks);
uint32_t rf_img_15693_put(uint8_t *img, uint32_t max, const uint8_t uid[8], uint8_t afi, uint8_t dsfid,
                          const uint8_t *mem, uint16_t nblocks);
uint32_t rf_img_china2_put(uint8_t *img, uint32_t max, const uint8_t uid[8]);
/* user: 15 x 16 B (0x00..0x0E), sysblk: 9 x 16 B (0x80..0x88). */
uint32_t rf_img_felica_put(uint8_t *img, uint32_t max, const uint8_t idm[8], const uint8_t pmm[8],
                           uint16_t sys_code, const uint8_t *user, const uint8_t *sysblk);

#endif /* RF_SLOT_IMG_H */
