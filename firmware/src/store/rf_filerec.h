// SPDX-License-Identifier: MIT
/* FILE_TAG records (docs/m3-design.md §7.3, G-44, [inf]; M3-S5 pure part): I²C Mode 0x04tt reads a
 * tag image from a file of the FAT12 drive instead of a flash slot. Record offset = TagAddr x size;
 * a record past EOF or a missing file -> NFCStatus 0x0040 (the callers map "false / 0" to it).
 *
 *   tt    file                   record size
 *   0x03  ISO14A/NTAG21X.BIN     1024   (any NTAG21x; the variant comes from CC[14], §4.4)
 *   0x04  ISO14A/MF1_4B1K.BIN    1024
 *   0x05  ISO14A/MF1_7B1K.BIN    1024
 *   0x06  ISO14A/MF1_4B4K.BIN    4096
 *   0x07  ISO14A/MF1_7B4K.BIN    4096
 *   0x0F  ISO15/ISO15.BIN         512
 *   0x20  ISO14B/CHINA_ID.BIN       8
 *   0x30  FeliCa Lite-S/FELICA.BIN 402  (rf2040 extension, packed Lite-S images per §4.4)
 * (Other file names per S11 `X_FAT12.h:13-35`, MIT; sizes §7.3.)
 *
 * Pure: lookup, record bounds, read, and the write plan for RF_OP_FILE_PROGRAM (§7.3 step 3): the
 * record's bytes as per-sector segments and the distinct 4 KB erase blocks they touch. Core0 then
 * reads each erase block into the arena, patches the segments that fall in it and writes it with
 * rf_flash_write_sector (M3-S2/S5, not here).
 *
 * As built (§15 "fatsniff"): §7.3 says "a record spans at most two sectors" — true for an
 * unfragmented file (a 4096-B record at a 512-B-aligned file offset covers 8 consecutive 512-B
 * sectors = at most 2 erase blocks). A host may fragment a file, so the plan handles any layout:
 * up to RF_FILEREC_SEG_MAX sector segments and as many erase blocks. */
#ifndef RF_FILEREC_H
#define RF_FILEREC_H

#include <stdbool.h>
#include <stdint.h>

#include "fat12.h"

#define RF_FILEREC_SIZE_MAX   4096u
#define RF_FILEREC_SEG_MAX    (RF_FILEREC_SIZE_MAX / FAT12_SECTOR + 1u)   /* 9 */
#define RF_FILEREC_ERASE      4096u                                        /* flash erase block */
#define RF_FILEREC_SEC_PER_ERASE (RF_FILEREC_ERASE / FAT12_SECTOR)        /* 8 */

/* Independent FILE type for FeliCa Lite-S at 212 kb/s. Host-created directories
 * work on older volumes without reformatting, regardless of their 8.3 alias. */
#define RF_FILEREC_FELICA_TT   0x30u
#define RF_FILEREC_FELICA_PATH FAT12_FELICA_DIR_NAME "/FELICA.BIN"

typedef struct {
    uint8_t     tt;        /* Mode low byte */
    uint16_t    size;      /* record bytes */
    const char *path;
} rf_filerec_desc_t;

typedef struct {
    uint16_t lba;          /* volume sector */
    uint16_t sec_off;      /* first byte inside that sector */
    uint16_t len;          /* bytes */
    uint16_t rec_off;      /* matching offset inside the record */
} rf_filerec_seg_t;

/* Descriptor of FILE tag type tt, or NULL if tt is not a FILE type (-> 0x0040). */
const rf_filerec_desc_t *rf_filerec_lookup(uint8_t tt);

/* Find the file and check that record tagaddr lies inside it. *e (may be NULL) = the file entry,
 * *off (may be NULL) = the record's byte offset. False: unknown tt, no file, a directory, or the
 * record (tagaddr x size .. + size) not entirely inside the file. FELICA.BIN additionally
 * requires an integral number of records and a complete FAT chain. */
bool rf_filerec_find(const fat12_dev_t *d, const fat12_bpb_t *b, uint8_t tt, uint32_t tagaddr,
                     fat12_ent_t *e, uint32_t *off);

/* Read record tagaddr into dst (at least the record size). Returns the record size, 0 if missing or
 * the cluster chain is broken inside it. */
uint32_t rf_filerec_read(const fat12_dev_t *d, const fat12_bpb_t *b, uint8_t tt, uint32_t tagaddr,
                         uint8_t *dst, uint32_t max);

/* Write plan of record tagaddr: its bytes as segments, one per volume sector, in record order.
 * Returns the segment count (sum of len = record size), 0 if missing / broken / max too small
 * or if FELICA.BIN is read-only. */
uint32_t rf_filerec_plan(const fat12_dev_t *d, const fat12_bpb_t *b, uint8_t tt, uint32_t tagaddr,
                         rf_filerec_seg_t *seg, uint32_t max);

/* Distinct erase blocks (volume lba / 8, i.e. the 4 KB block index inside the volume) touched by the
 * segments, in first-touch order. Returns the count (<= n), written to blk[0..max). */
uint32_t rf_filerec_erase_blocks(const rf_filerec_seg_t *seg, uint32_t n, uint16_t *blk, uint32_t max);

#endif /* RF_FILEREC_H */
