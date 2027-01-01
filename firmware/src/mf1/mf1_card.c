// SPDX-License-Identifier: MIT
/* MIFARE Classic card model; see mf1_card.h. Ported from FeLeeCa mifare.c
 * (project owner's code, D11). */
#include "mf1_card.h"

#include "rf_types.h"

#define ALWAYS_INLINE static inline __attribute__((always_inline))

uint32_t RF_RAMFUNC(mf1_card_nblocks)(const mf1_card_t *c)
{
    return c->type == MF1_TYPE_4K ? 256u : 64u;
}

uint32_t RF_RAMFUNC(mf1_card_nsectors)(const mf1_card_t *c)
{
    return c->type == MF1_TYPE_4K ? 40u : 16u;
}

uint32_t RF_RAMFUNC(mf1_block_sector)(uint32_t block)
{
    if (block < 128u)
        return block >> 2;
    return 32u + ((block - 128u) >> 4);
}

uint32_t RF_RAMFUNC(mf1_sector_first_block)(uint32_t sector)
{
    if (sector < 32u)
        return sector << 2;
    return 128u + ((sector - 32u) << 4);
}

uint32_t RF_RAMFUNC(mf1_sector_trailer)(uint32_t sector)
{
    if (sector < 32u)
        return (sector << 2) + 3u;
    return 128u + ((sector - 32u) << 4) + 15u;
}

bool RF_RAMFUNC(mf1_is_trailer)(uint32_t block)
{
    if (block < 128u)
        return (block & 3u) == 3u;
    return ((block - 128u) & 15u) == 15u;
}

uint32_t RF_RAMFUNC(mf1_block_group)(uint32_t block)
{
    if (block < 128u)
        return block & 3u;
    uint32_t off = (block - 128u) & 15u;     /* position in the 16-block sector */
    /* off / 5 by comparison (no division) */
    if (off < 5u) return 0;
    if (off < 10u) return 1;
    if (off < 15u) return 2;
    return 3;
}

/* The 12 access bits equal the complements of their copies (data sheet
 * 8.7.1: byte 6 = ~C2 | ~C1, byte 7 = C1 | ~C3, byte 8 = C3 | C2, high |
 * low nibble). */
ALWAYS_INLINE bool access_valid(const uint8_t *tr)
{
    uint8_t b6 = tr[6], b7 = tr[7], b8 = tr[8];
    return ((b6 ^ (b7 >> 4)) & 0x0Fu) == 0x0Fu &&        /* ~C1 / C1 */
           (((b6 >> 4) ^ b8) & 0x0Fu) == 0x0Fu &&        /* ~C2 / C2 */
           ((b7 ^ (b8 >> 4)) & 0x0Fu) == 0x0Fu;          /* ~C3 / C3 */
}

/* C1C2C3 of group g (0..3) as a 3-bit index (C1 = bit 2). Caller checked
 * access_valid(). */
ALWAYS_INLINE uint32_t access_idx(const uint8_t *tr, uint32_t g)
{
    uint32_t c1 = (tr[7] >> (4u + g)) & 1u;
    uint32_t c2 = (tr[8] >> g) & 1u;
    uint32_t c3 = (tr[8] >> (4u + g)) & 1u;
    return (c1 << 2) | (c2 << 1) | c3;
}

/* Data blocks, Table 8. Per C1C2C3 row one byte holding four 2-bit key
 * masks (bit0 = key A allowed, bit1 = key B), op order READ, WRITE, INCR,
 * DEC/TR/RST at bits 0-1, 2-3, 4-5, 6-7. Rows 0-3 / 4-7 packed in two
 * immediates:
 *   000 AB AB AB AB  -> FF     100 AB  B  -  -  -> 0B
 *   001 AB  -  - AB  -> C3     101  B  -  -  -  -> 02
 *   010 AB  -  -  -  -> 03     110 AB  B  B AB  -> EB
 *   011  B  B  -  -  -> 0A     111  -  -  -  -  -> 00 */
#define DATA_TBL_LO 0x0A03C3FFu
#define DATA_TBL_HI 0x00EB020Bu

bool RF_RAMFUNC(mf1_access_data)(const mf1_card_t *c, uint32_t block, uint8_t keytype, mf1_op_t op)
{
    if (block >= mf1_card_nblocks(c) || mf1_is_trailer(block) || keytype > MF1_KEY_B)
        return false;
    const uint8_t *tr = c->blocks[mf1_sector_trailer(mf1_block_sector(block))];
    if (!access_valid(tr))
        return false;                         /* sector blocked */
    uint32_t idx = access_idx(tr, mf1_block_group(block));
    uint32_t w = idx < 4u ? DATA_TBL_LO : DATA_TBL_HI;
    uint32_t mask = (w >> ((idx & 3u) * 8u + (uint32_t)op * 2u)) & 3u;
    return ((mask >> keytype) & 1u) != 0;
}

/* Sector trailer, Table 7. One byte per C1C2C3 row of MF1_TF_* flags the
 * key may exercise, four rows per immediate (row 0 in the low byte):
 *            key A                                 key B
 *   000  KA_W ACC_R KB_R KB_W (1B)         -
 *   001  all (1F)                          -
 *   010  ACC_R KB_R (0A)                   -
 *   011  ACC_R (02)                        KA_W ACC_R ACC_W KB_W (17)
 *   100  ACC_R (02)                        KA_W ACC_R KB_W (13)
 *   101  ACC_R (02)                        ACC_R ACC_W (06)
 *   110  ACC_R (02)                        ACC_R (02)
 *   111  ACC_R (02)                        ACC_R (02)
 * (key A: "key A write never/key A" etc. per Table 7; key A bytes are never
 * readable, so there is no flag for it.) */
#define TRL_A_LO 0x020A1F1Bu
#define TRL_A_HI 0x02020202u
#define TRL_B_LO 0x17000000u
#define TRL_B_HI 0x02020613u

uint8_t RF_RAMFUNC(mf1_access_trailer)(const mf1_card_t *c, uint32_t sector, uint8_t keytype)
{
    if (sector >= mf1_card_nsectors(c) || keytype > MF1_KEY_B)
        return 0;
    const uint8_t *tr = c->blocks[mf1_sector_trailer(sector)];
    if (!access_valid(tr))
        return 0;
    uint32_t idx = access_idx(tr, 3u);
    uint32_t w = keytype == MF1_KEY_B ? (idx < 4u ? TRL_B_LO : TRL_B_HI)
                                      : (idx < 4u ? TRL_A_LO : TRL_A_HI);
    return (uint8_t)(w >> ((idx & 3u) * 8u));
}

bool RF_RAMFUNC(mf1_keyb_usable)(const mf1_card_t *c, uint32_t sector)
{
    return (mf1_access_trailer(c, sector, MF1_KEY_A) & MF1_TF_KEYB_R) == 0;
}

const uint8_t *RF_RAMFUNC(mf1_card_key)(const mf1_card_t *c, uint32_t sector, uint8_t keytype)
{
    const uint8_t *tr = c->blocks[mf1_sector_trailer(sector)];
    return keytype == MF1_KEY_B ? tr + 10 : tr;
}

void RF_RAMFUNC(mf1_trailer_read)(const mf1_card_t *c, uint32_t sector, uint8_t keytype, uint8_t out[16])
{
    const uint8_t *tr = c->blocks[mf1_sector_trailer(sector)];
    uint8_t m = mf1_access_trailer(c, sector, keytype);
    for (uint32_t i = 0; i < 16u; i++) {
        uint8_t keep = 0;
        if (i >= 10u)
            keep = (m & MF1_TF_KEYB_R) != 0;
        else if (i >= 6u)
            keep = (m & MF1_TF_ACC_R) != 0;
        out[i] = keep ? tr[i] : 0;
    }
}

uint32_t RF_RAMFUNC(mf1_card_cipher_uid)(const mf1_card_t *c)
{
    const uint8_t *u = c->uid_len == 7u ? c->uid + 3 : c->uid;
    return ((uint32_t)u[0] << 24) | ((uint32_t)u[1] << 16) | ((uint32_t)u[2] << 8) | u[3];
}

bool RF_RAMFUNC(mf1_value_valid)(const uint8_t b[16], int32_t *value, uint8_t *addr)
{
    for (uint32_t i = 0; i < 4u; i++) {
        if (b[4 + i] != (uint8_t)~b[i] || b[8 + i] != b[i])
            return false;
    }
    if (b[13] != (uint8_t)~b[12] || b[14] != b[12] || b[15] != b[13])
        return false;
    if (value)
        *value = (int32_t)((uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) |
                           ((uint32_t)b[3] << 24));
    if (addr)
        *addr = b[12];
    return true;
}

void RF_RAMFUNC(mf1_value_make)(uint8_t b[16], int32_t value, uint8_t addr)
{
    uint32_t v = (uint32_t)value;
    for (uint32_t i = 0; i < 4u; i++) {
        uint8_t x = (uint8_t)(v >> (8u * i));
        b[i] = x;
        b[4 + i] = (uint8_t)~x;
        b[8 + i] = x;
    }
    b[12] = addr;
    b[13] = (uint8_t)~addr;
    b[14] = addr;
    b[15] = (uint8_t)~addr;
}

/* ---- flash only ---- */

bool mf1_card_default(mf1_card_t *c, mf1_type_t t, const uint8_t *uid, uint8_t uid_len)
{
    static const uint8_t trailer[16] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07,
                                        0x80, 0x69, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    if ((t != MF1_TYPE_1K && t != MF1_TYPE_4K) || (uid_len != 4 && uid_len != 7))
        return false;
    if (uid[0] == 0x88 || (uid_len == 7 && uid[3] == 0x88))
        return false;
    for (uint32_t i = 0; i < sizeof *c; i++)      /* no libc in this file */
        ((uint8_t *)c)[i] = 0;
    c->type = (uint8_t)t;
    c->uid_len = uid_len;
    for (uint32_t i = 0; i < uid_len; i++)
        c->uid[i] = uid[i];
    c->atqa[0] = (uint8_t)((t == MF1_TYPE_4K ? 0x02 : 0x04) | (uid_len == 7 ? 0x40 : 0x00));
    c->atqa[1] = 0x00;
    c->sak = t == MF1_TYPE_4K ? 0x18 : 0x08;
    c->flags = 0;
    uint8_t *b0 = c->blocks[0];
    for (uint32_t i = 0; i < uid_len; i++)
        b0[i] = uid[i];
    uint32_t p = uid_len;
    if (uid_len == 4)
        b0[p++] = (uint8_t)(uid[0] ^ uid[1] ^ uid[2] ^ uid[3]);   /* BCC */
    b0[p++] = c->sak;
    b0[p++] = c->atqa[0];
    b0[p++] = c->atqa[1];
    for (uint32_t s = 0; s < mf1_card_nsectors(c); s++)
        for (uint32_t i = 0; i < 16u; i++)
            c->blocks[mf1_sector_trailer(s)][i] = trailer[i];
    return true;
}
