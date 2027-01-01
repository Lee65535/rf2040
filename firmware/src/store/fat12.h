// SPDX-License-Identifier: MIT
/* FAT12 volume of the USB mass-storage drive (docs/m3-design.md §7.2; M3-S5 pure part): format,
 * check, find, read, locate over a parsed BPB. Pure C, no SDK, no libc header, no division (shifts
 * only); the compiler emits memset/memcpy calls for the 4 KB clear and struct copies (newlib in
 * firmware).
 *
 * Geometry facts (S11 `1-USB/flash.c:8-83`, MIT; values only, code written fresh): 512 B
 * sectors, 1 sector per cluster, 1 reserved sector, 1 FAT of 1 sector, 16 root entries, 256 sectors
 * (128 KB at flash 0x1E0000), media 0xF8, OEM "MSDOS5.0", label "PICO_UDISK", README.TXT in root
 * entry 1 at cluster 2. The format check follows S11 `fatfs_driver.c:31-47` (boot sector ends
 * 0x55AA, or root entry 1 is README.TXT) plus a sane FAT12 BPB; ANY sane BPB is accepted, so a host
 * reformat (2 FATs, 512 root entries, 4 sectors per cluster, ...) survives and is read through the
 * parsed values.
 *
 * The device is a read-only sector view (fat12_dev_t.sec): in firmware core0 maps lba to
 * rf_flash_ptr(RF_FLASH_FAT_OFF + lba * 512) (no-alloc XIP alias, §7.1); host tests map an image.
 * sec() returns NULL for an lba outside the volume; every walker treats NULL as "not there".
 *
 * Bounded everywhere: cluster chains are followed at most nclus steps, directory walks at most the
 * chain length, so a corrupt or hostile image cannot hang the reader (tests/host/test_fat12.c
 * fuzzes it).
 *
 * As built (§15 "fatsniff"):
 *  - fat12_bpb_t / fat12_ent_t / fat12_dev_t exactly as §7.2; fat12_ent_t.dir_idx is the entry index
 *    inside sector dir_lba (0..15).
 *  - fat12_format() fills the 8 sectors of erase block 0 (boot, FAT, root, README cluster 2, and
 *    ISO14A, ISO14B, ISO15, Amiibo at clusters 3..6). fat12_format_felica_dir() supplies the fifth
 *    directory, "FeliCa Lite-S", at cluster 254. Both mixed-case and long names have VFAT entries.
 *    Fixed timestamps (2026-01-01 00:00), volume ID 0x20400001 [inf].
 *  - LFN find is ASCII case-insensitive; a UCS-2 character above 0x7F matches nothing. Long
 *    names up to 255 characters; an LFN run with a wrong checksum or sequence is ignored (the SFN
 *    still matches by 8.3 name).
 *  - The 8.3 match accepts a path component that is a valid 8.3 name (1-8 name chars, optional
 *    '.' + 1-3 ext chars, characters A-Z 0-9 ! # $ % & ' ( ) - @ ^ _ ` { } ~) compared
 *    case-insensitively with the SFN. A stored name with bytes above 0x7F (incl. the 0x05 = 0xE5
 *    escape) is reachable only through its LFN.
 *  - FAT copy 0 is the one read (a host writes all copies).
 */
#ifndef FAT12_H
#define FAT12_H

#include <stdbool.h>
#include <stdint.h>

#define FAT12_SECTORS        256u
#define FAT12_SECTOR         512u
#define FAT12_FORMAT_BYTES   4096u     /* fat12_format writes erase block 0 only */
#define FAT12_FELICA_DIR_LBA (FAT12_SECTORS - 1u)
#define FAT12_FELICA_DIR_NAME "FeliCa Lite-S"

#define FAT12_ATTR_RO        0x01u
#define FAT12_ATTR_HIDDEN    0x02u
#define FAT12_ATTR_SYSTEM    0x04u
#define FAT12_ATTR_VOLUME    0x08u
#define FAT12_ATTR_DIR       0x10u
#define FAT12_ATTR_ARCHIVE   0x20u
#define FAT12_ATTR_LFN       0x0Fu

typedef struct {
    const uint8_t *(*sec)(void *c, uint16_t lba);   /* 512 bytes, or NULL outside the volume */
    void *c;
} fat12_dev_t;

typedef struct {
    uint16_t bps;          /* 512 */
    uint8_t  spc;          /* sectors per cluster: 1, 2, 4, ... 128 */
    uint16_t rsvd;
    uint8_t  nfats;
    uint16_t root_ents;
    uint16_t total;        /* sectors in the volume (<= FAT12_SECTORS) */
    uint16_t fatsz;        /* sectors per FAT */
    uint16_t root_lba, data_lba, nclus;
} fat12_bpb_t;

typedef struct {
    char     name[11];     /* SFN, space padded, as stored */
    uint8_t  attr;
    uint16_t clus;         /* first cluster (0: empty file, or the root for "..") */
    uint32_t size;         /* bytes (0 for directories) */
    uint16_t dir_lba, dir_idx;   /* where the SFN entry lives */
} fat12_ent_t;

/* Accepts the volume if (sector 0 ends 0x55AA, or root entry 1 is README.TXT) and the BPB is a sane
 * FAT12 BPB that fits the 256-sector volume:
 *   bps 512; spc a power of two 1..128; rsvd >= 1; nfats 1..2; root_ents >= 1; total = TotSec16, or
 *   TotSec32 when TotSec16 is 0, with total <= FAT12_SECTORS; media 0xF0 or 0xF8..0xFF; fatsz >= 1
 *   and large enough for nclus + 2 twelve-bit entries; data_lba < total; 1 <= nclus < 4085.
 * b (may be NULL) receives the parsed values; it is written only on success. */
bool fat12_check(const fat12_dev_t *d, fat12_bpb_t *b);

/* On a fresh format, initialise the extra directory sector at FAT12_FELICA_DIR_LBA first,
 * then publish block 0 (boot sector, FAT, root, README.TXT and four other directories).
 * The two calls share the same scratch in firmware. All other sectors are free. */
void fat12_format_felica_dir(uint8_t out[FAT12_SECTOR]);
uint32_t fat12_format(uint8_t out[FAT12_FORMAT_BYTES]);

/* Find a file or directory by path ("ISO14A/MF1_4B1K.BIN", "/README.TXT", "Amiibo/key_retail.bin";
 * '/' separated, a leading '/' is ignored, no "." / ".." handling). Each component matches an entry
 * by its 8.3 name (case-insensitive, when the component is a valid 8.3 name) or by its VFAT long
 * name (ASCII case-insensitive). Every component but the last must be a directory. Volume labels and
 * deleted entries never match. Returns false if not found (e untouched). */
bool fat12_find(const fat12_dev_t *d, const fat12_bpb_t *b, const char *path, fat12_ent_t *e);

/* Check a non-empty file in a top-level directory. Its chain must end exactly
 * at the file size rounded up to clusters and must not intersect the directory
 * or other root chains. Reject free, bad, cyclic and incomplete chains. */
bool fat12_chain_complete(const fat12_dev_t *d, const fat12_bpb_t *b, const fat12_ent_t *e);

/* Read up to n bytes of file e from byte off into dst. Returns the bytes read: min(n, size - off),
 * 0 if off >= size, fewer if the cluster chain is broken (free / bad / out-of-range / too short). */
uint32_t fat12_read(const fat12_dev_t *d, const fat12_bpb_t *b, const fat12_ent_t *e, uint32_t off,
                    uint8_t *dst, uint32_t n);

/* Volume sector (lba) holding byte off of file e (FILE_PROGRAM writes through it). False if
 * off >= size or the chain is broken before off. */
bool fat12_locate(const fat12_dev_t *d, const fat12_bpb_t *b, const fat12_ent_t *e, uint32_t off,
                  uint16_t *lba);

/* FAT entry n (copy 0): 0 free, 0xFF7 bad, >= 0xFF8 end of chain; 0xFFFF if n is outside the FAT or
 * the FAT sector is not readable. Exposed for tests and the MSC flush policy. */
uint16_t fat12_fat_get(const fat12_dev_t *d, const fat12_bpb_t *b, uint16_t n);

/* VFAT checksum of an 11-byte SFN (the byte stored in each LFN entry). */
uint8_t fat12_lfn_checksum(const char sfn[11]);

#endif /* FAT12_H */
