// SPDX-License-Identifier: MIT
/* Host test of the slot image layouts (docs/m3-design.md §4.4, §3.7 15693 geometry, §12.1
 * test_slot_layouts; src/store/rf_slot_img.[ch]):
 *  - NTAG: images from the real pure model (ntag21x_init) per variant; variant from CC[14]; the
 *    validator agrees with ntag21x_load on 3000 mutated images; Mode mismatch only warns;
 *  - MF1: images from mf1_card_default for the four Modes; ATQA/SAK/UID equal the card model's;
 *    cascade-tag UIDs refused; wrong 4B BCC warns;
 *  - 15693: every row of the §3.7 geometry table; header fields; SLIX2 80 blocks (supported since O-17, RF_IMG_15693_BLOCKS_MAX 80; a build with a smaller limit refuses it); warnings;
 *  - CHINA_II, FeliCa: layout fields, block offsets;
 *  - rf_img_check dispatch by kind and Mode (flash 0x00tt / 0x02tt, FILE 0x04tt);
 *  - export round trip against FAKE engines (plain memory as an engine holds it; rf_pers_export itself
 *    is M3-S1): image -> validator -> fake engine state -> rf_img_*_put -> the same bytes; the NTAG
 *    engine is the real ntag21x_t (ntag21x_load), the others are plain structs;
 *  - short / blank images, writers refusing a small max;
 *  - M3-S2 slot store: every layout fits one 4 KB slot; NTAG / MF1 / 15693 images round-trip through
 *    the slot commit log (rf_fl_slot_program / rf_fl_slot_load over the NOR model, the code rf_tagstore.c
 *    wraps) with state OK and an unchanged rf_img_check result; a byte damaged after the commit leaves a
 *    layout-valid image whose state is TORN (TORN comes from the commit log, never from the validator,
 *    so TAG_START / EpWrite 2 must check the state, §4.3).
 * Pure: links src/store/rf_slot_img.c (run.sh M3_PURE) and the pure protocol models ($PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mf1_card.h"
#include "ntag21x.h"
#include "rf_slot_img.h"
#include "rf_flash_log.h"
#include "nor_model.h"

_Static_assert(RF_IMG_SLOT_MAX <= RF_FLASH_SLOT_SIZE, "every slot image fits one 4 KB slot");

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t rng = 0x5107u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static void fill_rand(uint8_t *p, uint32_t n) { for (uint32_t i = 0; i < n; i++) p[i] = (uint8_t)rnd(); }

static uint8_t img[RF_IMG_SLOT_MAX], out[RF_IMG_SLOT_MAX];

static void test_ntag(void)
{
    static const ntag21x_type_t types[3] = { NTAG213, NTAG215, NTAG216 };
    static const uint16_t pages[3] = { 45, 135, 231 };
    static ntag21x_t t, t2;
    const uint8_t uid[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    rf_img_info_t o;
    for (int k = 0; k < 3; k++) {
        CHECK(ntag21x_init(&t, types[k], uid), "init");
        memset(img, 0xFF, sizeof img);   /* the slot tail */
        uint32_t n = rf_img_ntag_put(img, sizeof img, &t.pages[0][0], t.npages);
        CHECK(n == pages[k] * 4u, "put len %u", n);
        CHECK(rf_img_ntag(img, sizeof img, (uint16_t)types[k], &o) == RF_IMG_OK, "valid %d", types[k]);
        CHECK(o.variant == (uint16_t)types[k] && o.blocks == pages[k] && o.img_len == n && o.warn == 0, "geometry");
        CHECK(o.uid_len == 7 && memcmp(o.uid, uid, 7) == 0 && o.atqa[0] == 0x44 && o.atqa[1] == 0 && o.sak == 0,
              "uid / atqa / sak");
        /* fake-engine round trip through the real model */
        CHECK(ntag21x_load(&t2, img, o.img_len), "ntag21x_load accepts it");
        memset(out, 0xFF, sizeof out);
        CHECK(rf_img_ntag_put(out, sizeof out, &t2.pages[0][0], t2.npages) == o.img_len &&
              memcmp(out, img, sizeof img) == 0, "export round trip (tail untouched)");
        CHECK(rf_img_ntag_put(out, o.img_len - 1u, &t2.pages[0][0], t2.npages) == 0, "small max");
        /* Mode mismatch: warning only; FILE "any" (0) no warning */
        CHECK(rf_img_ntag(img, sizeof img, types[k] == NTAG213 ? 216u : 213u, &o) == RF_IMG_OK &&
              (o.warn & RF_IMG_W_MODE), "mode mismatch warns");
        CHECK(rf_img_ntag(img, sizeof img, 0, &o) == RF_IMG_OK && o.warn == 0, "any NTAG21x");
        CHECK(rf_img_ntag(img, n - 1u, 0, &o) == RF_IMG_SHORT, "short");
    }
    /* CC[14] -> variant */
    CHECK(rf_img_ntag_variant(0x12) == 213 && rf_img_ntag_variant(0x3E) == 215 && rf_img_ntag_variant(0x6D) == 216 &&
          rf_img_ntag_variant(0x00) == 215 && rf_img_ntag_variant(0xFF) == 215 && rf_img_ntag_variant(0x7F) == 215,
          "variant table");
    CHECK(ntag21x_init(&t, NTAG216, uid), "init 216");
    rf_img_ntag_put(img, sizeof img, &t.pages[0][0], t.npages);
    img[14] = 0x00;   /* unknown CC size: 215, 540 bytes used */
    CHECK(rf_img_ntag(img, sizeof img, 0, &o) == RF_IMG_OK && o.variant == 215 && o.img_len == 540, "unknown CC -> 215");
    /* blank */
    memset(img, 0xFF, sizeof img);
    CHECK(rf_img_ntag(img, sizeof img, 0, &o) == RF_IMG_BLANK, "blank");
    CHECK(rf_img_ntag(img, 15, 0, &o) == RF_IMG_SHORT, "under 16 B");
    /* agreement with ntag21x_load on mutated headers */
    int agree = 1, oks = 0;
    for (int i = 0; i < 3000; i++) {
        CHECK(ntag21x_init(&t, types[i % 3], uid), "init");
        rf_img_ntag_put(img, sizeof img, &t.pages[0][0], t.npages);
        int m = 1 + (int)(rnd() % 3u);
        for (int j = 0; j < m; j++) {
            uint32_t pos = rnd() % 9u;
            uint32_t r = rnd();
            img[pos] = (r & 0x100u) ? 0x88u : (uint8_t)r;
        }
        if (rnd() & 1u) {   /* half of them get fresh BCCs, so the 0x88 rules decide */
            img[3] = (uint8_t)(0x88u ^ img[0] ^ img[1] ^ img[2]);
            img[8] = (uint8_t)(img[4] ^ img[5] ^ img[6] ^ img[7]);
        }
        uint32_t n = pages[i % 3] * 4u;
        rf_img_err_t e = rf_img_ntag(img, sizeof img, 0, &o);
        bool l = ntag21x_load(&t2, img, n);
        if ((e == RF_IMG_OK) != l) agree = 0;
        if (l) oks++;
    }
    CHECK(agree, "validator == ntag21x_load on mutated images");
    CHECK(oks > 100 && oks < 2900, "mutations hit both outcomes (%d ok)", oks);
}

static void test_mf1(void)
{
    static mf1_card_t c;
    rf_img_info_t o;
    const uint8_t uid7[7] = { 0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6 };
    for (uint8_t tt = 4; tt <= 7; tt++) {
        bool k4 = tt >= 6, u7 = tt & 1;
        CHECK(mf1_card_default(&c, k4 ? MF1_TYPE_4K : MF1_TYPE_1K, uid7, u7 ? 7 : 4), "default");
        uint32_t nb = mf1_card_nblocks(&c);
        memset(img, 0xFF, sizeof img);
        CHECK(rf_img_mf1_put(img, sizeof img, &c.blocks[0][0], (uint16_t)nb) == nb * 16u, "put");
        CHECK(rf_img_mf1(img, nb * 16u, tt, &o) == RF_IMG_OK && o.warn == 0, "valid tt %u", tt);
        CHECK(o.img_len == nb * 16u && o.blocks == nb && o.variant == (k4 ? 4 : 1), "geometry");
        CHECK(o.uid_len == c.uid_len && memcmp(o.uid, c.uid, c.uid_len) == 0, "uid");
        CHECK(o.atqa[0] == c.atqa[0] && o.atqa[1] == c.atqa[1] && o.sak == c.sak,
              "atqa/sak tt %u: %02X%02X/%02X vs %02X%02X/%02X", tt, o.atqa[0], o.atqa[1], o.sak,
              c.atqa[0], c.atqa[1], c.sak);
        /* fake engine: blocks as the card model holds them */
        static uint8_t eng[MF1_MAX_BLOCKS][MF1_BLOCK_SIZE];
        memcpy(eng, img, nb * 16u);
        memset(out, 0xFF, sizeof out);
        CHECK(rf_img_mf1_put(out, sizeof out, &eng[0][0], (uint16_t)nb) == nb * 16u &&
              memcmp(out, img, sizeof img) == 0, "export round trip");
        CHECK(rf_img_mf1(img, nb * 16u - 1u, tt, &o) == RF_IMG_SHORT, "short");
        /* cascade tag */
        uint8_t save = img[0];
        img[0] = 0x88;
        CHECK(rf_img_mf1(img, nb * 16u, tt, &o) == RF_IMG_UID, "uid0 0x88");
        img[0] = save;
        save = img[3];
        img[3] = 0x88;
        rf_img_err_t e = rf_img_mf1(img, nb * 16u, tt, &o);
        CHECK(u7 ? e == RF_IMG_UID : (e == RF_IMG_OK && (o.warn & RF_IMG_W_BCC)), "uid3 0x88 (tt %u)", tt);
        img[3] = save;
        if (!u7) {
            img[4] ^= 1;
            CHECK(rf_img_mf1(img, nb * 16u, tt, &o) == RF_IMG_OK && o.warn == RF_IMG_W_BCC, "bad BCC warns");
            img[4] ^= 1;
        }
        memset(img, 0xFF, nb * 16u);
        CHECK(rf_img_mf1(img, nb * 16u, tt, &o) == RF_IMG_BLANK, "blank");
    }
    CHECK(rf_img_mf1(img, sizeof img, 3, &o) == RF_IMG_KIND && rf_img_mf1(img, sizeof img, 8, &o) == RF_IMG_KIND,
          "tag type out of range");
}

static void test_15693(void)
{
    /* §3.7 geometry table, uid in image order ([7] = 0xE0 MSB, [6] mfr) */
    struct { uint8_t u7, u6, u5, u4; uint16_t n; } rows[] = {
        { 0xE0, 0x07, 0x00, 0x00, 64 }, { 0xE0, 0x07, 0x01, 0xFF, 64 }, { 0xE0, 0x07, 0x81, 0x00, 64 },
        { 0xE0, 0x07, 0x80, 0x00, 28 },
        { 0xE0, 0x07, 0xC0, 0x00, 8 }, { 0xE0, 0x07, 0xC1, 0x00, 8 }, { 0xE0, 0x07, 0xC4, 0x00, 8 },
        { 0xE0, 0x07, 0xC5, 0x00, 8 },
        { 0xE0, 0x07, 0x02, 0x00, 28 }, { 0xE0, 0x07, 0xC2, 0x00, 28 },
        { 0xE0, 0x04, 0x01, 0x08, 80 }, { 0xE0, 0x04, 0x01, 0xE8, 80 },
        { 0xE0, 0x04, 0x01, 0x10, 28 }, { 0xE0, 0x04, 0x01, 0x00, 28 }, { 0xE0, 0x04, 0x01, 0x18, 28 },
        { 0xE0, 0x04, 0x03, 0x00, 8 }, { 0xE0, 0x04, 0x03, 0x08, 8 }, { 0xE0, 0x04, 0x02, 0x00, 28 },
        { 0xE0, 0x02, 0x00, 0x00, 64 }, { 0xE0, 0x02, 0x55, 0x08, 64 },
        { 0xE0, 0x16, 0x01, 0x08, 28 }, { 0xE0, 0x00, 0x00, 0x00, 28 },
        { 0x00, 0x07, 0x00, 0x00, 28 }, { 0xE1, 0x04, 0x01, 0x08, 28 }, { 0xFF, 0x02, 0x00, 0x00, 28 },
    };
    rf_img_info_t o;
    for (unsigned r = 0; r < sizeof rows / sizeof rows[0]; r++) {
        uint8_t uid[8] = { 0x11, 0x22, 0x33, 0x44, rows[r].u4, rows[r].u5, rows[r].u6, rows[r].u7 };
        CHECK(rf_img_15693_blocks(uid) == rows[r].n, "row %u: %u blocks, expected %u", r,
              rf_img_15693_blocks(uid), rows[r].n);
        /* fake engine: uid, afi, dsfid, block memory */
        uint16_t n = rows[r].n;
        static uint8_t mem[80 * 4];
        fill_rand(mem, sizeof mem);
        uint8_t afi = (uint8_t)rnd(), dsfid = (uint8_t)rnd();
        memset(img, 0xFF, sizeof img);
        uint32_t len = rf_img_15693_put(img, sizeof img, uid, afi, dsfid, mem, n);
        CHECK(len == (n + 4u) * 4u, "put len");
        CHECK(img[7] == rows[r].u7 && img[10] == afi && img[11] == dsfid && img[8] == 0 && img[15] == 0,
              "header layout");
        CHECK(memcmp(img + 16, mem, n * 4u) == 0 && img + rf_img_15693_block_off(3) == img + 0x1C, "block i at 0x10 + 4i");
        rf_img_err_t e = rf_img_15693(img, sizeof img, 0x0F, &o);
        if (n > RF_IMG_15693_BLOCKS_MAX) {
            CHECK(e == RF_IMG_UNSUPPORTED && o.blocks == 80, "SLIX2 above RF_IMG_15693_BLOCKS_MAX: unsupported");
            continue;
        }
        CHECK(e == RF_IMG_OK, "valid row %u (%d)", r, e);
        CHECK(o.blocks == n && o.img_len == len && o.afi == afi && o.dsfid == dsfid && o.uid_len == 8 &&
              memcmp(o.uid, uid, 8) == 0, "info row %u", r);
        CHECK(((o.warn & RF_IMG_W_UID) != 0) == (rows[r].u7 != 0xE0), "UID[7] warning row %u", r);
        /* round trip: the fake engine reads header + blocks back out of the image */
        static uint8_t eng_mem[80 * 4];
        memcpy(eng_mem, img + 16, n * 4u);
        memset(out, 0xFF, sizeof out);
        CHECK(rf_img_15693_put(out, sizeof out, o.uid, o.afi, o.dsfid, eng_mem, o.blocks) == len &&
              memcmp(out, img, sizeof img) == 0, "export round trip row %u", r);
        CHECK(rf_img_15693(img, len - 1u, 0x0F, &o) == RF_IMG_SHORT, "short row %u", r);
        /* family check: 0x0C TI, 0x08..0x0B NXP */
        rf_img_15693(img, sizeof img, 0x0C, &o);
        CHECK(((o.warn & RF_IMG_W_MODE) != 0) == (rows[r].u6 != 0x07), "TagIt family row %u", r);
        rf_img_15693(img, sizeof img, 0x09, &o);
        CHECK(((o.warn & RF_IMG_W_MODE) != 0) == (rows[r].u6 != 0x04), "ICODE family row %u", r);
    }
    uint8_t uid[8] = { 1, 2, 3, 4, 0, 0, 0x07, 0xE0 };
    static uint8_t mem[256];
    rf_img_15693_put(img, sizeof img, uid, 0, 0, mem, 64);
    img[13] = 1;
    CHECK(rf_img_15693(img, sizeof img, 0x0C, &o) == RF_IMG_OK && o.warn == RF_IMG_W_RSVD, "reserved warns");
    CHECK(rf_img_15693_put(out, rf_img_15693_len(64) - 1u, uid, 0, 0, mem, 64) == 0, "small max");
    memset(img, 0xFF, sizeof img);
    CHECK(rf_img_15693(img, sizeof img, 0x0F, &o) == RF_IMG_BLANK, "blank");
    CHECK(rf_img_15693(img, 15, 0x0F, &o) == RF_IMG_SHORT, "under 16 B");
}

static void test_china2_felica(void)
{
    rf_img_info_t o;
    const uint8_t uid[8] = { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6, 0xA7 };
    memset(img, 0xFF, sizeof img);
    CHECK(rf_img_china2_put(img, sizeof img, uid) == 8, "china2 put");
    CHECK(rf_img_china2(img, sizeof img, &o) == RF_IMG_OK && o.img_len == 8 && memcmp(o.uid, uid, 8) == 0, "china2");
    uint8_t own[8];   /* the personality's own copy (§3.7), then export */
    memcpy(own, o.uid, 8);
    memset(out, 0xFF, sizeof out);
    CHECK(rf_img_china2_put(out, sizeof out, own) == 8 && memcmp(out, img, sizeof img) == 0, "china2 round trip");
    CHECK(rf_img_china2(img, 7, &o) == RF_IMG_SHORT && rf_img_china2_put(out, 7, own) == 0, "china2 short");
    memset(img, 0xFF, 8);
    CHECK(rf_img_china2(img, sizeof img, &o) == RF_IMG_BLANK, "china2 blank");

    /* FeliCa: offsets, fields, round trip */
    CHECK(RF_IMG_FEL_LEN == 402u, "402 B");
    CHECK(rf_img_felica_block_off(0x00) == 18 && rf_img_felica_block_off(0x0E) == 18 + 14 * 16 &&
          rf_img_felica_block_off(0x80) == 18 + 15 * 16 && rf_img_felica_block_off(0x88) == 402 - 16, "block offsets");
    CHECK(rf_img_felica_block_off(0x0F) == -1 && rf_img_felica_block_off(0x89) == -1 &&
          rf_img_felica_block_off(0x7F) == -1 && rf_img_felica_block_off(0x90) == -1, "no such blocks");
    struct { uint8_t idm[8], pmm[8]; uint16_t sys; uint8_t user[15][16], sysb[9][16]; } eng, eng2;
    fill_rand((uint8_t *)&eng, sizeof eng);
    eng.sys = 0x88B4;
    memset(img, 0xFF, sizeof img);
    CHECK(rf_img_felica_put(img, sizeof img, eng.idm, eng.pmm, eng.sys, &eng.user[0][0], &eng.sysb[0][0]) == 402, "put");
    CHECK(img[16] == 0x88 && img[17] == 0xB4, "system code big-endian");
    CHECK(rf_img_felica(img, sizeof img, &o) == RF_IMG_OK && o.sys_code == 0x88B4 && o.img_len == 402 &&
          o.blocks == 24 && memcmp(o.uid, eng.idm, 8) == 0, "felica info");
    CHECK(memcmp(img + rf_img_felica_block_off(0x0E), eng.user[14], 16) == 0 &&
          memcmp(img + rf_img_felica_block_off(0x82), eng.sysb[2], 16) == 0, "felica blocks in place");
    /* fake engine reads it back by block number, then exports */
    memcpy(eng2.idm, img, 8);
    memcpy(eng2.pmm, img + 8, 8);
    eng2.sys = o.sys_code;
    for (uint8_t b = 0; b < 15; b++) memcpy(eng2.user[b], img + rf_img_felica_block_off(b), 16);
    for (uint8_t b = 0; b < 9; b++) memcpy(eng2.sysb[b], img + rf_img_felica_block_off((uint8_t)(0x80 + b)), 16);
    memset(out, 0xFF, sizeof out);
    CHECK(rf_img_felica_put(out, sizeof out, eng2.idm, eng2.pmm, eng2.sys, &eng2.user[0][0], &eng2.sysb[0][0]) == 402 &&
          memcmp(out, img, sizeof img) == 0, "felica round trip");
    CHECK(rf_img_felica(img, 401, &o) == RF_IMG_SHORT, "felica short");
    CHECK(rf_img_felica_put(out, 401, eng.idm, eng.pmm, 0, &eng.user[0][0], &eng.sysb[0][0]) == 0, "felica small max");
    memset(img, 0xFF, 402);
    CHECK(rf_img_felica(img, sizeof img, &o) == RF_IMG_BLANK, "felica blank");
}

static void test_dispatch(void)
{
    static ntag21x_t t;
    static mf1_card_t c;
    const uint8_t uid[7] = { 0x04, 1, 2, 3, 4, 5, 6 };
    rf_img_info_t o;
    CHECK(ntag21x_init(&t, NTAG213, uid), "init");
    memset(img, 0xFF, sizeof img);
    rf_img_ntag_put(img, sizeof img, &t.pages[0][0], t.npages);
    CHECK(rf_img_check(RF_PERS_NTAG, 0x0001, img, sizeof img, &o) == RF_IMG_OK && o.warn == 0, "0x0001 213");
    CHECK(rf_img_check(RF_PERS_NTAG, 0x0201, img, sizeof img, &o) == RF_IMG_OK && o.warn == 0, "0x0201 213");
    CHECK(rf_img_check(RF_PERS_NTAG, 0x0003, img, sizeof img, &o) == RF_IMG_OK && o.warn == RF_IMG_W_MODE,
          "0x0003 = 216 vs a 213 image: warn");
    CHECK(rf_img_check(RF_PERS_NTAG, 0x0403, img, sizeof img, &o) == RF_IMG_OK && o.warn == 0,
          "FILE 0x0403 = any NTAG21x");
    CHECK(mf1_card_default(&c, MF1_TYPE_4K, uid, 7), "mf1 7B4K");
    rf_img_mf1_put(img, sizeof img, &c.blocks[0][0], 256);
    CHECK(rf_img_check(RF_PERS_MF1, 0x0207, img, sizeof img, &o) == RF_IMG_OK && o.sak == 0x18 && o.atqa[0] == 0x42,
          "0x0207 7B4K");
    CHECK(rf_img_check(RF_PERS_MF1, 0x0407, img, sizeof img, &o) == RF_IMG_OK, "FILE 0x0407");
    CHECK(rf_img_check(RF_PERS_MF1, 0x0005, img, sizeof img, &o) == RF_IMG_OK && o.img_len == 1024 && o.sak == 0x08,
          "0x0005 7B1K uses the first 1 KB");
    uint8_t u15[8] = { 1, 2, 3, 4, 0, 0, 0x07, 0xE0 };
    static uint8_t mem[256];
    rf_img_15693_put(img, sizeof img, u15, 0, 0, mem, 64);
    CHECK(rf_img_check(RF_PERS_ISO15, 0x000C, img, sizeof img, &o) == RF_IMG_OK && o.blocks == 64 && o.warn == 0,
          "0x000C TagIt");
    CHECK(rf_img_check(RF_PERS_ISO15, 0x0008, img, sizeof img, &o) == RF_IMG_OK && o.warn == RF_IMG_W_MODE,
          "0x0008 iSLI vs a TI UID: warn");
    CHECK(rf_img_check(RF_PERS_ISO15, 0x040F, img, sizeof img, &o) == RF_IMG_OK && o.blocks == 64,
          "FILE ISO15: geometry from the UID (G-57)");
    CHECK(rf_img_check(RF_PERS_CHINA2, 0x0020, img, sizeof img, &o) == RF_IMG_OK && o.img_len == 8, "0x0020");
    CHECK(rf_img_check(RF_PERS_FELICA, 0x0200, img, sizeof img, &o) == RF_IMG_OK && o.img_len == 402, "0x0200");
    CHECK(rf_img_check(RF_PERS_NONE, 0x0000, img, sizeof img, &o) == RF_IMG_KIND, "NONE");
    CHECK(rf_img_check(RF_PERS_SNIFF_MF1, 0x0404, img, sizeof img, &o) == RF_IMG_KIND, "SNIFF_MF1: no slot layout");
    CHECK(rf_img_check(99, 0x0001, img, sizeof img, &o) == RF_IMG_KIND && o.kind == 99, "unknown kind");
}

static void test_s2_slot_store(void)
{
    static ntag21x_t t;
    static mf1_card_t c;
    static uint8_t im[3][RF_FLASH_SLOT_SIZE], back[RF_FLASH_SLOT_SIZE];
    static const uint16_t kind[3] = { RF_PERS_NTAG, RF_PERS_MF1, RF_PERS_ISO15 };
    static const uint16_t mode[3] = { 0x0002, 0x0207, 0x000C };
    const uint8_t uid[7] = { 0x04, 9, 8, 7, 6, 5, 4 };
    uint8_t u15[8] = { 1, 2, 3, 4, 0, 0, 0x07, 0xE0 };
    static uint8_t mem[256];
    for (int k = 0; k < 3; k++) memset(im[k], 0xFF, RF_FLASH_SLOT_SIZE);
    CHECK(ntag21x_init(&t, NTAG215, uid), "init 215");
    rf_img_ntag_put(im[0], RF_FLASH_SLOT_SIZE, &t.pages[0][0], t.npages);
    CHECK(mf1_card_default(&c, MF1_TYPE_4K, uid, 7), "mf1 7B4K");
    rf_img_mf1_put(im[1], RF_FLASH_SLOT_SIZE, &c.blocks[0][0], 256);
    fill_rand(mem, sizeof mem);
    rf_img_15693_put(im[2], RF_FLASH_SLOT_SIZE, u15, 0, 0, mem, 64);
    (void)nor_rand;                 /* nor_model.h helpers this test does not need */
    (void)nor_reboot;
    nor_reset();
    for (int k = 0; k < 3; k++) {
        const uint16_t slot = (uint16_t)(3 + 5 * k);
        rf_img_info_t o1, o2;
        rf_slot_state_t st;
        CHECK(rf_img_check(kind[k], mode[k], im[k], RF_FLASH_SLOT_SIZE, &o1) == RF_IMG_OK, "kind %u valid", kind[k]);
        CHECK(rf_fl_slot_program(&nor_dev, slot, im[k]) == RF_FL_OK, "kind %u programmed", kind[k]);
        CHECK(rf_fl_slot_load(&nor_dev, slot, back, &st) == RF_FL_OK && st == RF_SLOT_OK &&
              memcmp(back, im[k], RF_FLASH_SLOT_SIZE) == 0, "kind %u round trip OK", kind[k]);
        CHECK(rf_img_check(kind[k], mode[k], back, RF_FLASH_SLOT_SIZE, &o2) == RF_IMG_OK &&
              memcmp(&o1, &o2, sizeof o1) == 0, "kind %u: same validator result after the store", kind[k]);
        /* damage in the middle of the image (user memory in all three layouts) after the commit */
        nor.mem[RF_FLASH_SLOTS_OFF + (uint32_t)slot * RF_FLASH_SLOT_SIZE + o1.img_len / 2u] ^= 0x10u;
        CHECK(rf_fl_slot_load(&nor_dev, slot, back, &st) == RF_FL_OK && st == RF_SLOT_TORN, "kind %u: TORN", kind[k]);
        CHECK(rf_img_check(kind[k], mode[k], back, RF_FLASH_SLOT_SIZE, &o2) == RF_IMG_OK,
              "kind %u: the damaged image still passes the layout validator", kind[k]);
    }
}

int main(void)
{
    test_ntag();
    test_mf1();
    test_15693();
    test_china2_felica();
    test_dispatch();
    test_s2_slot_store();
    printf("test_slot_layouts: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
