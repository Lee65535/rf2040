// SPDX-License-Identifier: MIT
/* MIFARE Classic card model (docs/m2b-design.md §5): memory image, 1K/4K
 * geometry, access conditions, value blocks, defaults. Pure C, no SDK, no
 * libc in the RF_RAMFUNC functions (the tag path calls them from SRAM).
 * Ported from FeLeeCa mifare.[ch] (project owner's code, D11), extended to
 * 4K; access conditions from NXP MF1S50yyX/V1 and MF1S70yyX/V1 data sheets
 * (Table 7 sector trailer, Table 8 data blocks).
 *
 * Decoding without flash tables: the access tables are 32-bit immediates
 * (bit logic, literal pool inside the .time_critical.* section), not const
 * arrays, so nothing on the tag path reads .rodata from flash.
 *
 * Decisions beyond the contract:
 *  - Invalid access bytes (the 12 bits do not equal their complements) block
 *    the sector (MF1S50 8.7.1): mf1_access_data() false for every op,
 *    mf1_access_trailer() 0 for both keys (nothing readable or writable,
 *    trailer included). Authentication itself is not affected: keys A and B
 *    stay usable, because key B is only unusable when valid conditions make
 *    it readable (mf1_keyb_usable() true).
 *  - mf1_access_data() on a trailer block, or on a block >= nblocks: false.
 *  - Block 0 default layout follows the donor's mifare_template_block():
 *    4B = UID[4] BCC SAK ATQA0 ATQA1 (bytes 6,7; the donor zeroed byte 7,
 *    which equals atqa[1] = 0 for every default), 8 zero bytes. 7B (not in
 *    the donor) = UID[7] SAK ATQA0 ATQA1 (bytes 7,8,9), 6 zero bytes. Trailer
 *    GPB is 0x69 as in the donor. */
#ifndef MF1_CARD_H
#define MF1_CARD_H

#include <stdbool.h>
#include <stdint.h>

#define MF1_BLOCK_SIZE  16
#define MF1_MAX_BLOCKS  256
typedef enum { MF1_TYPE_1K = 0, MF1_TYPE_4K = 1 } mf1_type_t;
#define MF1_FLAG_GEN2   0x01u   /* block 0 writable by an authenticated WRITE (CUID) */
typedef struct {
    uint8_t blocks[MF1_MAX_BLOCKS][MF1_BLOCK_SIZE];
    uint8_t type;        /* mf1_type_t */
    uint8_t uid[7];
    uint8_t uid_len;     /* 4 or 7 */
    uint8_t atqa[2];     /* on-air order */
    uint8_t sak;
    uint8_t flags;
} mf1_card_t;

#define MF1_KEY_A 0u
#define MF1_KEY_B 1u

/* Geometry: 1K = 16 sectors x 4 blocks; 4K = 32 x 4 then 8 x 16 (blocks
 * 128..255). Compare/shift only, no division. All RF_RAMFUNC.
 * Sector/block arguments must be in range for the card (not checked, except
 * where stated); sectors 0..15 (1K) / 0..39 (4K). */
uint32_t mf1_card_nblocks(const mf1_card_t *c);                 /* 64 / 256 */
uint32_t mf1_card_nsectors(const mf1_card_t *c);                /* 16 / 40 */
uint32_t mf1_block_sector(uint32_t block);
uint32_t mf1_sector_first_block(uint32_t sector);
uint32_t mf1_sector_trailer(uint32_t sector);
bool     mf1_is_trailer(uint32_t block);
/* Access group (0..3) of a block inside its sector: 3 = trailer. In 16-block
 * sectors blocks 0-4 -> 0, 5-9 -> 1, 10-14 -> 2, 15 -> 3. */
uint32_t mf1_block_group(uint32_t block);

/* Defaults (mf1_card_default is NOT RAMFUNC): block 0 = manufacturer block
 * (see header comment), trailers FF*6 | FF 07 80 69 | FF*6, data zero.
 * atqa/sak: 1K 4B 04 00/08, 1K 7B 44 00/08, 4K 4B 02 00/18, 4K 7B 42 00/18.
 * Returns false (card untouched) on bad type/uid_len or a UID invalid for
 * ISO14443 (uid[0] == 0x88 for 4B; uid[0] or uid[3] == 0x88 for 7B). */
bool     mf1_card_default(mf1_card_t *c, mf1_type_t t, const uint8_t *uid, uint8_t uid_len);
/* UID as crypto1 sees it: 4B uid[0..3]; 7B uid[3..6]; uid[k] is the most
 * significant byte. */
uint32_t mf1_card_cipher_uid(const mf1_card_t *c);

/* Access conditions (NXP MF1S50/MF1S70 Tables 7, 8): C1..C3 per block group.
 * Invalid access bytes (complement mismatch) deny everything. */
typedef enum { MF1_OP_READ, MF1_OP_WRITE, MF1_OP_INCR, MF1_OP_DEC_TR_RST } mf1_op_t;
/* May the key `keytype` (MF1_KEY_A/B, authenticated for the sector) do `op`
 * on data block `block`? DEC_TR_RST = decrement, transfer, restore. */
bool     mf1_access_data(const mf1_card_t *c, uint32_t block, uint8_t keytype, mf1_op_t op);
/* Trailer fields (Table 7): */
#define MF1_TF_KEYA_W   0x01u
#define MF1_TF_ACC_R    0x02u   /* access bytes 6..9 incl. GPB, read */
#define MF1_TF_ACC_W    0x04u
#define MF1_TF_KEYB_R   0x08u
#define MF1_TF_KEYB_W   0x10u
/* Rights of `keytype` on the trailer of `sector`, MF1_TF_* bitmask (key A is
 * never readable: no bit for it). 0 for invalid access bytes. */
uint8_t  mf1_access_trailer(const mf1_card_t *c, uint32_t sector, uint8_t keytype);
/* Key B readable (by key A, Table 7 rows 000/001/010) => key B is data and
 * cannot authenticate (data sheet note). */
bool     mf1_keyb_usable(const mf1_card_t *c, uint32_t sector);
const uint8_t *mf1_card_key(const mf1_card_t *c, uint32_t sector, uint8_t keytype);

/* Trailer READ as a card answers it, computed from mf1_access_trailer():
 * key A bytes 0-5 always 00; bytes 6-9 real when MF1_TF_ACC_R else 00;
 * bytes 10-15 real when MF1_TF_KEYB_R else 00. (Table 7: key A "read: never",
 * access bits and key B per the read columns.) RF_RAMFUNC, writes out[16]. */
void     mf1_trailer_read(const mf1_card_t *c, uint32_t sector, uint8_t keytype, uint8_t out[16]);

/* Value block check: value, ~value, value LE; addr, ~addr, addr, ~addr.
 * value/addr may be NULL. */
bool     mf1_value_valid(const uint8_t blk[16], int32_t *value, uint8_t *addr);
void     mf1_value_make(uint8_t blk[16], int32_t value, uint8_t addr);

#endif /* MF1_CARD_H */
