// SPDX-License-Identifier: MIT
/* Host tests for the MIFARE Classic card model (docs/m2b-design.md §5).
 * Expected tables are written from the NXP MF1S50/MF1S70 data sheets
 * (Table 7 trailer, Table 8 data blocks) as human-readable strings, not
 * from the implementation's packed constants. */
#include <stdio.h>
#include <string.h>

#include "mf1_card.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* Table 8: per C1C2C3 row (index C1<<2|C2<<1|C3), who may read / write /
 * increment / decrement-transfer-restore: "AB", "A", "B" or "-". */
static const char *const DATA_T[8][4] = {
    /*000*/ {"AB", "AB", "AB", "AB"},
    /*001*/ {"AB", "-",  "-",  "AB"},
    /*010*/ {"AB", "-",  "-",  "-"},
    /*011*/ {"B",  "B",  "-",  "-"},
    /*100*/ {"AB", "B",  "-",  "-"},
    /*101*/ {"B",  "-",  "-",  "-"},
    /*110*/ {"AB", "B",  "B",  "AB"},
    /*111*/ {"-",  "-",  "-",  "-"},
};
/* Table 7: per row, per field (key A write, access read, access write,
 * key B read, key B write). */
static const char *const TRL_T[8][5] = {
    /*000*/ {"A", "A",  "-", "A", "A"},
    /*001*/ {"A", "A",  "A", "A", "A"},
    /*010*/ {"-", "A",  "-", "A", "-"},
    /*011*/ {"B", "AB", "B", "-", "B"},
    /*100*/ {"B", "AB", "-", "-", "B"},
    /*101*/ {"-", "AB", "B", "-", "-"},
    /*110*/ {"-", "AB", "-", "-", "-"},
    /*111*/ {"-", "AB", "-", "-", "-"},
};
static const uint8_t TRL_FLAG[5] = {MF1_TF_KEYA_W, MF1_TF_ACC_R, MF1_TF_ACC_W, MF1_TF_KEYB_R, MF1_TF_KEYB_W};

static bool in(const char *s, uint8_t keytype) { return strchr(s, keytype ? 'B' : 'A') != NULL; }

/* Set access bits of a trailer for the four groups c[g] = C1C2C3 (3 bits). */
static void set_acc(uint8_t *tr, const uint8_t c[4], bool valid)
{
    uint8_t b6 = 0, b7 = 0, b8 = 0;
    for (int g = 0; g < 4; g++) {
        uint8_t c1 = (c[g] >> 2) & 1, c2 = (c[g] >> 1) & 1, c3 = c[g] & 1;
        b6 |= (uint8_t)((!c1) << g) | (uint8_t)((!c2) << (4 + g));
        b7 |= (uint8_t)(c1 << (4 + g)) | (uint8_t)((!c3) << g);
        b8 |= (uint8_t)(c2 << g) | (uint8_t)(c3 << (4 + g));
    }
    tr[6] = b6; tr[7] = b7; tr[8] = b8;
    if (!valid) tr[6] ^= 0x01;         /* ~C1 of group 0 no longer complements */
}

static const uint8_t UID4[4] = {0x12, 0x34, 0x56, 0x78};
static const uint8_t UID7[7] = {0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};

static mf1_card_t card;   /* ~4 KiB, static */

static void test_geometry(void)
{
    for (int k = 0; k < 2; k++) {
        CHECK(mf1_card_default(&card, k ? MF1_TYPE_4K : MF1_TYPE_1K, UID4, 4));
        uint32_t nb = mf1_card_nblocks(&card);
        CHECK(nb == (k ? 256u : 64u));
        CHECK(mf1_card_nsectors(&card) == (k ? 40u : 16u));
        uint32_t ns = mf1_card_nsectors(&card);
        for (uint32_t b = 0; b < nb; b++) {
            uint32_t s, first, size;
            if (b < 128) { s = b / 4; first = s * 4; size = 4; }
            else { s = 32 + (b - 128) / 16; first = 128 + 16 * (s - 32); size = 16; }
            uint32_t trl = first + size - 1;
            CHECK(mf1_block_sector(b) == s);
            CHECK(mf1_sector_first_block(s) == first);
            CHECK(mf1_sector_trailer(s) == trl);
            CHECK(mf1_is_trailer(b) == (b == trl));
            uint32_t g = size == 4 ? b - first : (b == trl ? 3 : (b - first) / 5);
            CHECK(mf1_block_group(b) == g);
        }
        CHECK(mf1_sector_trailer(ns - 1) == nb - 1);
        CHECK(mf1_sector_trailer(0) == 3 && mf1_sector_trailer(31) == 127);
        CHECK(mf1_sector_first_block(32) == 128 && mf1_sector_trailer(32) == 143);
        CHECK(mf1_sector_trailer(39) == 255);
        /* out-of-range block is denied */
        CHECK(!mf1_access_data(&card, nb, MF1_KEY_A, MF1_OP_READ));
        CHECK(mf1_access_trailer(&card, ns, MF1_KEY_A) == 0);
    }
}

/* all 8 data conditions x key A/B x ops, for every data block of a 1K and a
 * 4K card (each sector set to the condition under test for all groups) */
static void test_access_data(void)
{
    for (int k = 0; k < 2; k++) {
        mf1_card_default(&card, k ? MF1_TYPE_4K : MF1_TYPE_1K, UID4, 4);
        for (uint8_t row = 0; row < 8; row++) {
            for (uint32_t s = 0; s < mf1_card_nsectors(&card); s++) {
                uint8_t c[4] = {row, row, row, 0};       /* trailer group transport-ish */
                set_acc(card.blocks[mf1_sector_trailer(s)], c, true);
            }
            for (uint32_t b = 0; b < mf1_card_nblocks(&card); b++) {
                if (mf1_is_trailer(b)) {
                    CHECK(!mf1_access_data(&card, b, MF1_KEY_A, MF1_OP_READ));
                    continue;
                }
                for (int kt = 0; kt < 2; kt++)
                    for (int op = 0; op < 4; op++)
                        CHECK(mf1_access_data(&card, b, (uint8_t)kt, (mf1_op_t)op) ==
                              in(DATA_T[row][op], (uint8_t)kt));
            }
        }
    }
}

/* Each group independently: distinct conditions per group in a 4-block and
 * a 16-block sector. */
static void test_groups_independent(void)
{
    mf1_card_default(&card, MF1_TYPE_4K, UID4, 4);
    uint8_t c[4] = {0, 3, 7, 5};              /* groups 0..2 data, 3 trailer */
    set_acc(card.blocks[3], c, true);
    set_acc(card.blocks[143], c, true);
    for (uint32_t off = 0; off < 3; off++) {
        for (int op = 0; op < 4; op++)
            for (int kt = 0; kt < 2; kt++)
                CHECK(mf1_access_data(&card, off, (uint8_t)kt, (mf1_op_t)op) ==
                      in(DATA_T[c[off]][op], (uint8_t)kt));
    }
    for (uint32_t off = 0; off < 15; off++) {
        uint32_t g = off < 5 ? 0 : off < 10 ? 1 : 2;
        for (int op = 0; op < 4; op++)
            for (int kt = 0; kt < 2; kt++)
                CHECK(mf1_access_data(&card, 128 + off, (uint8_t)kt, (mf1_op_t)op) ==
                      in(DATA_T[c[g]][op], (uint8_t)kt));
    }
    /* trailer rights come from group 3 only */
    CHECK(mf1_access_trailer(&card, 0, MF1_KEY_A) == mf1_access_trailer(&card, 32, MF1_KEY_A));
    uint8_t c2[4] = {7, 7, 7, 1};
    set_acc(card.blocks[143], c2, true);
    CHECK(mf1_access_trailer(&card, 32, MF1_KEY_A) == 31);        /* 001: everything for A */
    CHECK(!mf1_access_data(&card, 128, MF1_KEY_A, MF1_OP_READ));  /* 111: nothing */
}

static void test_access_trailer(void)
{
    for (int k = 0; k < 2; k++) {
        mf1_card_default(&card, k ? MF1_TYPE_4K : MF1_TYPE_1K, UID4, 4);
        for (uint8_t row = 0; row < 8; row++) {
            for (uint32_t s = 0; s < mf1_card_nsectors(&card); s++) {
                uint8_t c[4] = {0, 0, 0, row};
                set_acc(card.blocks[mf1_sector_trailer(s)], c, true);
            }
            for (uint32_t s = 0; s < mf1_card_nsectors(&card); s++) {
                for (int kt = 0; kt < 2; kt++) {
                    uint8_t want = 0;
                    for (int f = 0; f < 5; f++)
                        if (in(TRL_T[row][f], (uint8_t)kt)) want |= TRL_FLAG[f];
                    CHECK(mf1_access_trailer(&card, s, (uint8_t)kt) == want);
                }
                /* key B readable (by A) => unusable; data sheet rows 000,001,010 */
                CHECK(mf1_keyb_usable(&card, s) == (row >= 3));
            }
        }
    }
}

static void test_transport(void)
{
    /* FF 07 80 69: C1C2C3 = 001 for data groups and trailer */
    mf1_card_default(&card, MF1_TYPE_1K, UID4, 4);
    CHECK(card.blocks[3][6] == 0xFF && card.blocks[3][7] == 0x07 && card.blocks[3][8] == 0x80 &&
          card.blocks[3][9] == 0x69);
    for (uint32_t b = 1; b < 3; b++)
        for (int kt = 0; kt < 2; kt++) {   /* 000: everything for A and B */
            CHECK(mf1_access_data(&card, b, (uint8_t)kt, MF1_OP_READ));
            CHECK(mf1_access_data(&card, b, (uint8_t)kt, MF1_OP_WRITE));
            CHECK(mf1_access_data(&card, b, (uint8_t)kt, MF1_OP_INCR));
            CHECK(mf1_access_data(&card, b, (uint8_t)kt, MF1_OP_DEC_TR_RST));
        }
    /* trailer group: FF0780 -> C1=0 C2=0 C3=1 (row 001): A does everything, B nothing */
    CHECK(mf1_access_trailer(&card, 0, MF1_KEY_A) == 0x1F);
    CHECK(mf1_access_trailer(&card, 0, MF1_KEY_B) == 0);
    CHECK(!mf1_keyb_usable(&card, 0));          /* key B is data in transport config */
    CHECK(mf1_card_key(&card, 5, MF1_KEY_A) == card.blocks[23]);
    CHECK(mf1_card_key(&card, 5, MF1_KEY_B) == card.blocks[23] + 10);
}

static void test_invalid(void)
{
    mf1_card_default(&card, MF1_TYPE_4K, UID4, 4);
    uint8_t c[4] = {0, 0, 0, 1};
    for (int s = 0; s < 40; s++) {
        uint32_t tb = mf1_sector_trailer((uint32_t)s);
        /* every single-bit corruption of bytes 6..8 breaks the complement */
        for (int byte = 6; byte < 9; byte++)
            for (int bit = 0; bit < 8; bit++) {
                set_acc(card.blocks[tb], c, true);
                card.blocks[tb][byte] ^= (uint8_t)(1u << bit);
                uint32_t f = mf1_sector_first_block((uint32_t)s);
                for (uint32_t b = f; b < tb; b++)
                    for (int kt = 0; kt < 2; kt++)
                        for (int op = 0; op < 4; op++)
                            CHECK(!mf1_access_data(&card, b, (uint8_t)kt, (mf1_op_t)op));
                CHECK(mf1_access_trailer(&card, (uint32_t)s, MF1_KEY_A) == 0);
                CHECK(mf1_access_trailer(&card, (uint32_t)s, MF1_KEY_B) == 0);
                CHECK(mf1_keyb_usable(&card, (uint32_t)s));   /* documented choice */
                uint8_t out[16];
                memset(out, 0x55, 16);
                mf1_trailer_read(&card, (uint32_t)s, MF1_KEY_A, out);
                for (int i = 0; i < 16; i++) CHECK(out[i] == 0);
            }
        /* byte 9 (GPB) is free */
        set_acc(card.blocks[tb], c, true);
        card.blocks[tb][9] ^= 0xFF;
        CHECK(mf1_access_trailer(&card, (uint32_t)s, MF1_KEY_A) == 0x1F);
    }
    /* an invalid sector does not affect its neighbours */
    set_acc(card.blocks[3], c, false);
    CHECK(!mf1_access_data(&card, 1, MF1_KEY_A, MF1_OP_READ));
    CHECK(mf1_access_data(&card, 5, MF1_KEY_A, MF1_OP_READ));
    /* no bits at all (all zero / all FF) are invalid */
    memset(card.blocks[7] + 6, 0x00, 3);
    CHECK(!mf1_access_data(&card, 4, MF1_KEY_A, MF1_OP_READ));
    memset(card.blocks[7] + 6, 0xFF, 3);
    CHECK(!mf1_access_data(&card, 4, MF1_KEY_A, MF1_OP_READ));
}

static void test_trailer_read(void)
{
    for (uint8_t row = 0; row < 8; row++) {
        mf1_card_default(&card, MF1_TYPE_1K, UID4, 4);
        uint8_t c[4] = {0, 0, 0, row};
        for (int i = 0; i < 6; i++) card.blocks[3][i] = (uint8_t)(0xA0 + i);
        for (int i = 10; i < 16; i++) card.blocks[3][i] = (uint8_t)(0xB0 + i);
        set_acc(card.blocks[3], c, true);
        card.blocks[3][9] = 0x69;
        for (int kt = 0; kt < 2; kt++) {
            uint8_t out[16], m = mf1_access_trailer(&card, 0, (uint8_t)kt);
            mf1_trailer_read(&card, 0, (uint8_t)kt, out);
            for (int i = 0; i < 6; i++) CHECK(out[i] == 0);
            for (int i = 6; i < 10; i++)
                CHECK(out[i] == ((m & MF1_TF_ACC_R) ? card.blocks[3][i] : 0));
            for (int i = 10; i < 16; i++)
                CHECK(out[i] == ((m & MF1_TF_KEYB_R) ? card.blocks[3][i] : 0));
            CHECK(((m & MF1_TF_ACC_R) != 0) == in(TRL_T[row][1], (uint8_t)kt));
            CHECK(((m & MF1_TF_KEYB_R) != 0) == in(TRL_T[row][3], (uint8_t)kt));
        }
    }
}

static void test_value(void)
{
    static const int32_t vals[] = {0, 1, -1, 0x12345678, (int32_t)0x80000000, 0x7FFFFFFF, -2000000};
    for (unsigned i = 0; i < sizeof vals / sizeof vals[0]; i++)
        for (int a = 0; a < 256; a += 51) {
            uint8_t b[16], addr = 0xFF;
            int32_t v = 0;
            mf1_value_make(b, vals[i], (uint8_t)a);
            CHECK(mf1_value_valid(b, &v, &addr));
            CHECK(v == vals[i] && addr == a);
            CHECK(mf1_value_valid(b, NULL, NULL));
            CHECK(b[0] == (uint8_t)vals[i] && b[3] == (uint8_t)((uint32_t)vals[i] >> 24));
            CHECK(b[4] == (uint8_t)~b[0] && b[8] == b[0]);
            CHECK(b[12] == a && b[13] == (uint8_t)~a && b[14] == a && b[15] == (uint8_t)~a);
            for (int byte = 0; byte < 16; byte++)       /* every corrupted byte invalid */
                for (int bit = 0; bit < 8; bit += 7) {
                    uint8_t d[16];
                    memcpy(d, b, 16);
                    d[byte] ^= (uint8_t)(1u << bit);
                    CHECK(!mf1_value_valid(d, &v, &addr));
                }
        }
    /* known vector: value 1, addr 5 */
    static const uint8_t k[16] = {1,0,0,0, 0xFE,0xFF,0xFF,0xFF, 1,0,0,0, 5,0xFA,5,0xFA};
    uint8_t b[16];
    mf1_value_make(b, 1, 5);
    CHECK(memcmp(b, k, 16) == 0);
    uint8_t z[16] = {0};
    CHECK(!mf1_value_valid(z, NULL, NULL));
}

static void test_defaults(void)
{
    static const struct { mf1_type_t t; uint8_t len, atqa0, sak; } T[] = {
        {MF1_TYPE_1K, 4, 0x04, 0x08}, {MF1_TYPE_1K, 7, 0x44, 0x08},
        {MF1_TYPE_4K, 4, 0x02, 0x18}, {MF1_TYPE_4K, 7, 0x42, 0x18},
    };
    for (unsigned i = 0; i < 4; i++) {
        const uint8_t *uid = T[i].len == 4 ? UID4 : UID7;
        memset(&card, 0xCC, sizeof card);
        CHECK(mf1_card_default(&card, T[i].t, uid, T[i].len));
        CHECK(card.type == T[i].t && card.uid_len == T[i].len && card.flags == 0);
        CHECK(card.atqa[0] == T[i].atqa0 && card.atqa[1] == 0 && card.sak == T[i].sak);
        CHECK(memcmp(card.uid, uid, T[i].len) == 0);
        const uint8_t *b0 = card.blocks[0];
        CHECK(memcmp(b0, uid, T[i].len) == 0);
        uint32_t p = T[i].len;
        if (p == 4) { CHECK(b0[4] == (uint8_t)(0x12 ^ 0x34 ^ 0x56 ^ 0x78)); p++; }
        CHECK(b0[p] == T[i].sak && b0[p + 1] == T[i].atqa0 && b0[p + 2] == 0);
        for (uint32_t j = p + 3; j < 16; j++) CHECK(b0[j] == 0);
        static const uint8_t trl[16] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF, 0xFF,0x07,0x80,0x69,
                                        0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
        uint32_t nb = mf1_card_nblocks(&card);
        for (uint32_t b = 1; b < 256; b++) {
            if (b < nb && mf1_is_trailer(b)) CHECK(memcmp(card.blocks[b], trl, 16) == 0);
            else { uint8_t z[16] = {0}; CHECK(memcmp(card.blocks[b], z, 16) == 0); }
        }
        CHECK(mf1_card_cipher_uid(&card) ==
              (T[i].len == 4 ? 0x12345678u : 0xC3D4E5F6u));
    }
    /* BCC of 7B is not stored; block 0 of 7B has SAK at byte 7 */
    mf1_card_default(&card, MF1_TYPE_1K, UID7, 7);
    CHECK(card.blocks[0][7] == 0x08 && card.blocks[0][8] == 0x44);
}

static void test_invalid_uid(void)
{
    uint8_t u4[4] = {0x88, 1, 2, 3}, u7a[7] = {0x88, 1, 2, 3, 4, 5, 6}, u7b[7] = {4, 1, 2, 0x88, 4, 5, 6};
    uint8_t ok7[7] = {4, 0x88, 2, 3, 0x88, 5, 6};          /* 0x88 elsewhere is fine */
    mf1_card_default(&card, MF1_TYPE_1K, UID4, 4);
    mf1_card_t before = card;
    CHECK(!mf1_card_default(&card, MF1_TYPE_1K, u4, 4));
    CHECK(!mf1_card_default(&card, MF1_TYPE_4K, u7a, 7));
    CHECK(!mf1_card_default(&card, MF1_TYPE_4K, u7b, 7));
    CHECK(!mf1_card_default(&card, MF1_TYPE_1K, UID4, 0));
    CHECK(!mf1_card_default(&card, MF1_TYPE_1K, UID4, 5));
    CHECK(!mf1_card_default(&card, MF1_TYPE_1K, UID4, 10));
    CHECK(!mf1_card_default(&card, (mf1_type_t)2, UID4, 4));
    CHECK(memcmp(&card, &before, sizeof card) == 0);        /* untouched on failure */
    CHECK(mf1_card_default(&card, MF1_TYPE_1K, ok7, 7));
    uint8_t u4b[4] = {1, 0x88, 0x88, 0x88};
    CHECK(mf1_card_default(&card, MF1_TYPE_1K, u4b, 4));
}

static void test_cipher_uid(void)
{
    mf1_card_default(&card, MF1_TYPE_1K, UID4, 4);
    CHECK(mf1_card_cipher_uid(&card) == 0x12345678u);
    mf1_card_default(&card, MF1_TYPE_4K, UID7, 7);
    CHECK(mf1_card_cipher_uid(&card) == 0xC3D4E5F6u);
    card.uid[3] = 0x01; card.uid[6] = 0xFF;
    CHECK(mf1_card_cipher_uid(&card) == 0x01D4E5FFu);
}

int main(void)
{
    test_geometry();
    test_access_data();
    test_groups_independent();
    test_access_trailer();
    test_transport();
    test_invalid();
    test_trailer_read();
    test_value();
    test_defaults();
    test_invalid_uid();
    test_cipher_uid();
    printf("test_mf1_card: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
