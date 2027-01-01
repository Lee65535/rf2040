// SPDX-License-Identifier: MIT
/* Host test of the personality table (docs/m3-design.md §3.7, §4.4, §7.3; src/app/rf_pers_lookup.[ch]):
 *  - rf_pers_lookup for EVERY Mode 0x0000..0xFFFF x RFConfig (every low byte where the table reads it:
 *    Modes 0x02tt and 0xtt00; 00 / 09 / 0A / FF elsewhere; seven high bytes),
 *    against an independent table written here from the contract (kind, SM2, source, UID length,
 *    nominal image length / blocks, FILE path and record size); unsupported -> false with a zeroed desc;
 *  - rf_pers_resolve: the NTAG variant from CC byte [14] (0x12 213, 0x3E 215, 0x6D 216, other 215) for
 *    every NTAG Mode incl. FILE 0x0403 "any" (a mismatch warns only), the 15693 block count from the
 *    UID (every §3.7 geometry row, iSLIX2 80 blocks) for every 15693 Mode, MF1 / CHINA_II / FeliCa;
 *    short / blank images refused with the desc untouched.
 * Built twice (tests/host/run.sh): as an M3 test without RF2040_HAVE_ISO15693 (the 15693 rows must be
 * unsupported) and as test_pers_lookup_15693 with RF2040_HAVE_ISO15693=1. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mf1_card.h"
#include "rf_pers_lookup.h"
#if defined(RF2040_HAVE_ISO15693) && RF2040_HAVE_ISO15693
#include "iso15693_vicc.h"
_Static_assert(RF_IMG_15693_BLOCKS_MAX == ISO15693_VICC_BLOCKS_MAX, "slot validator limit = the VICC's (O-17)");
#define HAVE15 1
#else
#define HAVE15 0
#endif

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---- the contract's table, written independently of rf_pers_lookup.c ---- */
typedef struct {
    bool ok;
    rf_pers_kind_t kind;
    uint8_t sm2, src, uid_len;
    uint16_t img_len, blocks, rec;
    const char *file;
} want_t;

static want_t want(uint16_t mode, uint16_t rfc)
{
    want_t w = { 0 };
    const unsigned hi = mode >> 8, tt = mode & 0xFFu;
    if (mode == 0) {
        w.ok = true;
        w.kind = RF_PERS_NONE;
        return w;
    }
    if (hi == 0x04) {
        if (tt == 0x30) {    /* FILE-only type, 0x0200 + RFConfig 09 remains the flash-slot selector */
            return (want_t){ true, RF_PERS_FELICA, 1, RF_PERS_SRC_FILE, 8, 402, 24, 402, "FeliCa Lite-S/FELICA.BIN" };
        }
        static const struct { unsigned tt; const char *f; uint16_t rec; } files[] = {
            { 0x03, "ISO14A/NTAG21X.BIN", 1024 }, { 0x04, "ISO14A/MF1_4B1K.BIN", 1024 },
            { 0x05, "ISO14A/MF1_7B1K.BIN", 1024 }, { 0x06, "ISO14A/MF1_4B4K.BIN", 4096 },
            { 0x07, "ISO14A/MF1_7B4K.BIN", 4096 }, { 0x0F, "ISO15/ISO15.BIN", 512 },
            { 0x20, "ISO14B/CHINA_ID.BIN", 8 },
        };
        for (unsigned i = 0; i < sizeof files / sizeof files[0]; i++) {
            if (files[i].tt == tt) {
                w = want((uint16_t)tt, 0);   /* the flash row of the same type */
                if (!w.ok) return w;
                w.src = RF_PERS_SRC_FILE;
                w.file = files[i].f;
                w.rec = files[i].rec;
                return w;
            }
        }
        return w;
    }
    if (hi != 0x00 && hi != 0x02) return w;
    w.src = RF_PERS_SRC_SLOT;
    switch (tt) {
    case 0x01: w = (want_t){ true, RF_PERS_NTAG, 0, 0, 7, 180, 45, 0, NULL }; break;
    case 0x02: w = (want_t){ true, RF_PERS_NTAG, 0, 0, 7, 540, 135, 0, NULL }; break;
    case 0x03: w = (want_t){ true, RF_PERS_NTAG, 0, 0, 7, 924, 231, 0, NULL }; break;
    case 0x04: w = (want_t){ true, RF_PERS_MF1, 0, 0, 4, 1024, 64, 0, NULL }; break;
    case 0x05: w = (want_t){ true, RF_PERS_MF1, 0, 0, 7, 1024, 64, 0, NULL }; break;
    case 0x06: w = (want_t){ true, RF_PERS_MF1, 0, 0, 4, 4096, 256, 0, NULL }; break;
    case 0x07: w = (want_t){ true, RF_PERS_MF1, 0, 0, 7, 4096, 256, 0, NULL }; break;
    case 0x08: case 0x09: w = (want_t){ HAVE15, RF_PERS_ISO15, 3, 0, 8, (28 + 4) * 4, 28, 0, NULL }; break;
    case 0x0A: w = (want_t){ HAVE15, RF_PERS_ISO15, 3, 0, 8, (80 + 4) * 4, 80, 0, NULL }; break;
    case 0x0B: w = (want_t){ HAVE15, RF_PERS_ISO15, 3, 0, 8, (8 + 4) * 4, 8, 0, NULL }; break;
    case 0x0C: case 0x0F: w = (want_t){ HAVE15, RF_PERS_ISO15, 3, 0, 8, (64 + 4) * 4, 64, 0, NULL }; break;
    case 0x20: w = (want_t){ true, RF_PERS_CHINA2, 2, 0, 8, 8, 0, 0, NULL }; break;
    case 0x00:
        if (hi == 0x02 && (rfc & 0xFF) == 0x09) w = (want_t){ true, RF_PERS_FELICA, 1, 0, 8, 402, 24, 0, NULL };
        break;
    default: break;
    }
    if (!w.ok) w = (want_t){ 0 };
    return w;
}

static void test_table(void)
{
    static const uint16_t rfc_hi[] = { 0x00, 0x01, 0x05, 0x09, 0x0B, 0x0C, 0xFF };
    unsigned n_ok = 0, n_bad = 0;
    for (uint32_t mode = 0; mode <= 0xFFFFu; mode++) {
        for (unsigned h = 0; h < sizeof rfc_hi / sizeof rfc_hi[0]; h++) {
            for (uint32_t lo = 0; lo <= 0xFFu; lo++) {
                /* every low byte for the Modes where the table reads it, a sample elsewhere */
                if ((mode >> 8) != 0x02 && (mode & 0xFF) != 0 && lo != 0x00 && lo != 0x09 && lo != 0x0A && lo != 0xFF)
                    continue;
                const uint16_t rfc = (uint16_t)(rfc_hi[h] << 8 | lo);
                rf_pers_desc_t d;
                memset(&d, 0xA5, sizeof d);
                const bool ok = rf_pers_lookup((uint16_t)mode, rfc, &d);
                const want_t w = want((uint16_t)mode, rfc);
                if (ok != w.ok) {
                    CHECK(0, "mode %04x rfc %04x: lookup %d, want %d", (unsigned)mode, rfc, ok, w.ok);
                    n_bad++;
                    continue;
                }
                if (!ok) {
                    CHECK(d.kind == RF_PERS_NONE && d.img_len == 0 && d.file == NULL && d.tag_type == (uint8_t)mode,
                          "mode %04x: unsupported desc not cleared", (unsigned)mode);
                    continue;
                }
                n_ok++;
                const bool same = d.kind == w.kind && d.sm2 == w.sm2 && d.src == w.src && d.uid_len == w.uid_len &&
                                  d.img_len == w.img_len && d.blocks == w.blocks && d.rec_size == w.rec &&
                                  d.tag_type == (uint8_t)mode &&
                                  ((d.file == NULL && w.file == NULL) ||
                                   (d.file && w.file && strcmp(d.file, w.file) == 0));
                CHECK(same, "mode %04x rfc %04x: kind %d/%d sm2 %u/%u src %u/%u uid %u/%u len %u/%u blocks %u/%u "
                            "rec %u/%u file %s/%s", (unsigned)mode, rfc, d.kind, w.kind, d.sm2, w.sm2, d.src, w.src,
                      d.uid_len, w.uid_len, d.img_len, w.img_len, d.blocks, w.blocks, d.rec_size, w.rec,
                      d.file ? d.file : "-", w.file ? w.file : "-");
            }
        }
    }
    CHECK(!rf_pers_lookup(0x0001, 0, NULL), "NULL desc");
    /* the documented non-personalities and the 424 / unknown tag configs */
    rf_pers_desc_t d;
    CHECK(!rf_pers_lookup(0x0100, 0x0101, &d) && !rf_pers_lookup(0x0300, 0, &d), "reader modes are no personality");
    CHECK(!rf_pers_lookup(0x0200, 0x000A, &d), "FeliCa 424 tag: not built (G-55)");
    CHECK(!rf_pers_lookup(0x0401, 0, &d) && !rf_pers_lookup(0x0408, 0, &d) && !rf_pers_lookup(0x040A, 0, &d),
          "FILE rows: only 03-07, 0F, 20, 30");
    CHECK(rf_pers_lookup(0x000A, 0, &d) == (bool)HAVE15 && (!HAVE15 || d.blocks == 80), "iSLIX2 (O-17)");
    printf("table: %u supported (mode, rfconfig) pairs checked, %u mismatches, 15693 %s\n", n_ok, n_bad,
           HAVE15 ? "built" : "not built");
}

/* ---- images ---- */
static uint8_t img[RF_IMG_SLOT_MAX];

static uint32_t ntag_img(uint8_t cc2, uint16_t pages)
{
    memset(img, 0xFF, sizeof img);
    memset(img, 0, (size_t)pages * 4u);
    const uint8_t uid[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    img[0] = uid[0]; img[1] = uid[1]; img[2] = uid[2]; img[3] = (uint8_t)(0x88 ^ uid[0] ^ uid[1] ^ uid[2]);
    memcpy(img + 4, uid + 3, 4);
    img[8] = (uint8_t)(uid[3] ^ uid[4] ^ uid[5] ^ uid[6]);
    img[12] = 0xE1; img[13] = 0x10; img[14] = cc2; img[15] = 0x00;
    return (uint32_t)pages * 4u;
}

static void test_ntag(void)
{
    static const struct { uint8_t cc; uint16_t v, pages; } cc[] = {
        { 0x12, 213, 45 }, { 0x3E, 215, 135 }, { 0x6D, 216, 231 }, { 0x00, 215, 135 }, { 0x7F, 215, 135 },
    };
    static const uint16_t modes[] = { 0x0001, 0x0002, 0x0003, 0x0201, 0x0202, 0x0203, 0x0403 };
    for (unsigned m = 0; m < sizeof modes / sizeof modes[0]; m++) {
        for (unsigned k = 0; k < sizeof cc / sizeof cc[0]; k++) {
            rf_pers_desc_t d;
            CHECK(rf_pers_lookup(modes[m], 0, &d) && d.kind == RF_PERS_NTAG, "lookup %04x", modes[m]);
            const uint16_t nominal = d.blocks;
            const uint32_t n = ntag_img(cc[k].cc, cc[k].pages);
            rf_img_info_t o;
            CHECK(rf_pers_resolve(&d, img, sizeof img, &o) == RF_IMG_OK, "mode %04x cc %02x resolves", modes[m],
                  cc[k].cc);
            CHECK(d.blocks == cc[k].pages && d.img_len == n && d.uid_len == 7 && o.variant == cc[k].v,
                  "mode %04x cc %02x: variant %u pages %u len %u (want %u)", modes[m], cc[k].cc, o.variant, d.blocks,
                  d.img_len, cc[k].v);
            const bool mismatch = modes[m] != 0x0403 && nominal != cc[k].pages;
            CHECK(((o.warn & RF_IMG_W_MODE) != 0) == mismatch, "mode %04x cc %02x: warning %d, want %d", modes[m],
                  cc[k].cc, (o.warn & RF_IMG_W_MODE) != 0, mismatch);
            /* short image: refused, desc untouched */
            rf_pers_desc_t d2;
            rf_pers_lookup(modes[m], 0, &d2);
            const rf_pers_desc_t keep = d2;
            CHECK(rf_pers_resolve(&d2, img, n - 1u, &o) == RF_IMG_SHORT && memcmp(&d2, &keep, sizeof d2) == 0,
                  "short NTAG image");
        }
    }
    rf_pers_desc_t d;
    rf_pers_lookup(0x0002, 0, &d);
    memset(img, 0xFF, sizeof img);   /* an erased slot: CC[14] 0xFF -> 215, every used byte 0xFF */
    CHECK(rf_pers_resolve(&d, img, sizeof img, NULL) == RF_IMG_BLANK, "erased slot -> blank");
}

/* §3.7 geometry table rows: UID[7], UID[6], UID[5], UID[4] -> blocks */
static void test_15693(void)
{
    static const struct { uint8_t u7, u6, u5, u4; uint16_t n; } rows[] = {
        { 0xE0, 0x07, 0x00, 0x00, 64 }, { 0xE0, 0x07, 0x01, 0x00, 64 }, { 0xE0, 0x07, 0x81, 0x00, 64 },
        { 0xE0, 0x07, 0x80, 0x00, 28 }, { 0xE0, 0x07, 0xC0, 0x00, 8 },  { 0xE0, 0x07, 0xC1, 0x00, 8 },
        { 0xE0, 0x07, 0xC4, 0x00, 8 },  { 0xE0, 0x07, 0xC5, 0x00, 8 },  { 0xE0, 0x04, 0x01, 0x08, 80 },
        { 0xE0, 0x04, 0x01, 0x10, 28 }, { 0xE0, 0x04, 0x01, 0x00, 28 }, { 0xE0, 0x04, 0x01, 0x18, 28 },
        { 0xE0, 0x04, 0x03, 0x00, 8 },  { 0xE0, 0x02, 0x55, 0x00, 64 }, { 0xE0, 0x33, 0x00, 0x00, 28 },
        { 0x11, 0x07, 0x00, 0x00, 28 },
    };
    static const uint16_t modes[] = { 0x0008, 0x0009, 0x000A, 0x000B, 0x000C, 0x000F,
                                      0x0208, 0x0209, 0x020A, 0x020B, 0x020C, 0x020F, 0x040F };
    static uint8_t mem[80 * 4];
    for (unsigned i = 0; i < sizeof mem; i++) mem[i] = (uint8_t)(i * 7u + 1u);
    for (unsigned m = 0; m < sizeof modes / sizeof modes[0]; m++) {
        rf_pers_desc_t d;
        const bool ok = rf_pers_lookup(modes[m], 0, &d);
        CHECK(ok == (bool)HAVE15, "15693 mode %04x built %d", modes[m], ok);
        if (!ok) continue;
        CHECK(d.kind == RF_PERS_ISO15 && d.sm2 == RF_PERS_SM2_CHIP16, "15693 row %04x", modes[m]);
        for (unsigned r = 0; r < sizeof rows / sizeof rows[0]; r++) {
            const uint8_t uid[8] = { 0x10, 0x20, 0x30, rows[r].u4 == 0 ? 0x40 : 0x41, rows[r].u4, rows[r].u5,
                                     rows[r].u6, rows[r].u7 };
            memset(img, 0xFF, sizeof img);
            const uint32_t len = rf_img_15693_put(img, sizeof img, uid, 0x5A, 0xA5, mem, rows[r].n);
            rf_pers_desc_t dr = d;
            rf_img_info_t o;
            CHECK(rf_pers_resolve(&dr, img, sizeof img, &o) == RF_IMG_OK, "mode %04x row %u resolves", modes[m], r);
            CHECK(dr.blocks == rows[r].n && dr.img_len == len && len == (rows[r].n + 4u) * 4u && dr.uid_len == 8 &&
                      o.afi == 0x5A && o.dsfid == 0xA5,
                  "mode %04x row %u: %u blocks, want %u (geometry from the UID for every 15693 Mode, G-57)",
                  modes[m], r, dr.blocks, rows[r].n);
        }
    }
}

static void test_others(void)
{
    rf_pers_desc_t d;
    rf_img_info_t o;
    /* MF1: the four types, flash and FILE */
    static const uint16_t modes[] = { 0x0004, 0x0005, 0x0006, 0x0007, 0x0204, 0x0207, 0x0404, 0x0405, 0x0406, 0x0407 };
    static mf1_card_t card;
    for (unsigned m = 0; m < sizeof modes / sizeof modes[0]; m++) {
        CHECK(rf_pers_lookup(modes[m], 0, &d) && d.kind == RF_PERS_MF1, "MF1 %04x", modes[m]);
        const uint8_t uid[7] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
        CHECK(mf1_card_default(&card, d.blocks == 256 ? MF1_TYPE_4K : MF1_TYPE_1K, uid, d.uid_len), "card");
        memset(img, 0xFF, sizeof img);
        memcpy(img, card.blocks, (size_t)d.blocks * 16u);
        const uint16_t nb = d.blocks;
        CHECK(rf_pers_resolve(&d, img, sizeof img, &o) == RF_IMG_OK && d.blocks == nb && d.img_len == nb * 16u &&
                  o.sak == card.sak && o.atqa[0] == card.atqa[0] && o.uid_len == card.uid_len,
              "MF1 %04x resolve (blocks %u, sak %02x)", modes[m], d.blocks, o.sak);
    }
    /* CHINA_II */
    CHECK(rf_pers_lookup(0x0020, 0, &d) && rf_pers_lookup(0x0420, 0, &d), "CHINA_II rows");
    const uint8_t u8[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    memset(img, 0xFF, sizeof img);
    rf_img_china2_put(img, sizeof img, u8);
    CHECK(rf_pers_resolve(&d, img, 8, &o) == RF_IMG_OK && d.img_len == 8 && memcmp(o.uid, u8, 8) == 0, "CHINA_II");
    CHECK(rf_pers_resolve(&d, img, 7, &o) == RF_IMG_SHORT, "CHINA_II short");
    /* FeliCa */
    CHECK(rf_pers_lookup(0x0200, 0x0009, &d) && rf_pers_lookup(0x0200, 0x0509, &d), "FeliCa (any reader byte)");
    static uint8_t user[15 * 16], sysb[9 * 16];
    memset(user, 0x11, sizeof user);
    memset(sysb, 0x22, sizeof sysb);
    const uint8_t idm[8] = { 0x01, 0x2E, 3, 4, 5, 6, 7, 8 }, pmm[8] = { 0x00, 0xF1, 0, 0, 0, 1, 0x43, 0 };
    memset(img, 0xFF, sizeof img);
    CHECK(rf_img_felica_put(img, sizeof img, idm, pmm, 0x88B4, user, sysb) == 402, "FeliCa put");
    CHECK(rf_pers_resolve(&d, img, sizeof img, &o) == RF_IMG_OK && d.img_len == 402 && o.sys_code == 0x88B4,
          "FeliCa resolve");
    CHECK(rf_pers_lookup(0x0430, 0, &d) && rf_pers_resolve(&d, img, 402, &o) == RF_IMG_OK &&
          o.sys_code == 0x88B4 && memcmp(o.uid, idm, 8) == 0, "FeliCa FILE resolves the same slot layout");
    CHECK(rf_pers_resolve(&d, img, 401, &o) == RF_IMG_SHORT, "FeliCa FILE short");
    memset(img, 0xFF, 402);
    CHECK(rf_pers_resolve(&d, img, 402, &o) == RF_IMG_BLANK, "FeliCa FILE erased");
    /* kinds without a layout */
    CHECK(rf_pers_lookup(0x0000, 0, &d) && d.kind == RF_PERS_NONE, "0x0000 = stop row");
    CHECK(rf_pers_resolve(&d, img, sizeof img, &o) == RF_IMG_KIND, "NONE has no image");
    CHECK(rf_pers_resolve(NULL, img, sizeof img, &o) != RF_IMG_OK && rf_pers_resolve(&d, NULL, 8, &o) != RF_IMG_OK,
          "NULL arguments");
}

int main(void)
{
    test_table();
    test_ntag();
    test_15693();
    test_others();
    printf("test_pers_lookup (15693 %s): %d checks, %d failures\n", HAVE15 ? "built" : "not built", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
