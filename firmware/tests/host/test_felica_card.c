// SPDX-License-Identifier: MIT
/* FeliCa Lite-S card layer (src/felica/felica_card.c) driven with the exact frames the SiliCa fork's tools send
 * (write.py / read.py / check.py via nfcpy), Lite-S authentication-shaped traffic, MAC on / off, write protection
 * and fuzzing. Ported from FeLeeCa tests/test_firmware.c (project owner's code, D11), adapted to the felica_card_*
 * renames; donor-specific tests (built-in cards, DataFlash image upgrade, felica_precompute) are dropped (contract §0). */
#include "felica_card.h"
#include "felica_mac_vectors.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures, checks;
#define CHECK(c)                                                                     \
    do {                                                                             \
        checks++;                                                                    \
        if (!(c)) {                                                                  \
            failures++;                                                              \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c);    \
        }                                                                            \
    } while (0)

static uint32_t rng = 12345;
static uint8_t rnd8(void)
{
    rng = rng * 1103515245u + 12345u;
    return (uint8_t)(rng >> 16);
}
static void rnd_fill(uint8_t *p, int n)
{
    for (int i = 0; i < n; i++)
        p[i] = rnd8();
}

/* ===== FeliCa card ===== */

static felica_card_t card;
static uint8_t resp[FELICA_RESP_MAX];
static uint8_t cur_idm[8]; /* IDm the "reader" uses, like nfcpy's tag.idm */
static felica_session_t fsess; /* the field session's MAC state, as nfc_felica.c keeps it (state 0: a new session) */

/* nfcpy Type3Tag.send_cmd_recv_rsp(): LEN, cmd, IDm, data */
static uint8_t send_cmd(uint8_t cmd, const uint8_t *data, int len)
{
    uint8_t f[256];
    f[0] = (uint8_t)(10 + len);
    f[1] = cmd;
    memcpy(f + 2, cur_idm, 8);
    if (len)
        memcpy(f + 10, data, len);
    memset(resp, 0xAA, sizeof(resp));
    uint8_t n = felica_process(f, resp, &fsess);
    if (n) {
        CHECK(n == resp[0]);
        CHECK(n <= FELICA_RESP_MAX);
        CHECK(resp[1] == cmd + 1);
        CHECK(memcmp(resp + 2, cur_idm, 8) == 0);
    }
    return n;
}

static uint8_t poll(uint8_t sc1, uint8_t sc2, uint8_t rc)
{
    uint8_t f[6] = {6, 0x00, sc1, sc2, rc, 0x00};
    memset(resp, 0xAA, sizeof(resp));
    return felica_process(f, resp, NULL);
}

/* write.py write_system_block(): service FFFF, one block */
static uint8_t write_block(uint8_t blk, const uint8_t data[16])
{
    uint8_t d[6 + 16] = {1, 0xFF, 0xFF, 1, 0x80, blk};
    memcpy(d + 6, data, 16);
    return send_cmd(0x08, d, sizeof(d));
}

static uint8_t read_blocks(const uint8_t *blks, int n)
{
    uint8_t d[4 + 2 * 12] = {1, 0xFF, 0xFF, (uint8_t)n};
    for (int i = 0; i < n; i++) {
        d[4 + 2 * i] = 0x80;
        d[5 + 2 * i] = blks[i];
    }
    return send_cmd(0x06, d, 4 + 2 * n);
}

static void reset_card(void)
{
    const uint8_t uid[8] = {0xA1, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    felica_defaults(&card, uid);
    card.flags &= (uint8_t)~FELICA_IMG_PROTECT;   /* donor tests run unprotected: events are reported (test_protect covers it) */
    felica_init(&card);
    memcpy(cur_idm, card.idm, 8);
    fsess.state = 0;   /* a new field session */
}

static void test_defaults_and_polling(void)
{
    reset_card();
    CHECK(card.idm[0] == 0x01); /* system-index nibble cleared */
    CHECK(card.system_code[0] == 0x88 && card.system_code[1] == 0xB4);
    static const uint8_t lite_s_pmm[8] = {0x00, 0xF1, 0x00, 0x00, 0x00, 0x01, 0x43, 0x00};
    CHECK(memcmp(card.pmm, lite_s_pmm, 8) == 0);

    CHECK(poll(0xFF, 0xFF, 0) == 18);
    CHECK(resp[1] == 0x01 && memcmp(resp + 2, card.idm, 8) == 0 && memcmp(resp + 10, card.pmm, 8) == 0);

    CHECK(poll(0x88, 0xB4, 1) == 20);
    CHECK(resp[18] == 0x88 && resp[19] == 0xB4);

    CHECK(poll(0xFF, 0xFF, 2) == 20);
    CHECK(resp[18] == 0x00 && resp[19] == 0x01);

    CHECK(poll(0x88, 0xFF, 0) == 18); /* per-byte wildcard */
    CHECK(poll(0x12, 0xFC, 0) == 0);  /* other system */
    CHECK(poll(0xFF, 0xFF, 3) == 0);  /* reserved request code */

    /* second system code: IDm upper nibble carries the index */
    card.system_code[2] = 0x00;
    card.system_code[3] = 0x03;
    CHECK(poll(0x00, 0x03, 1) == 20);
    CHECK((resp[2] >> 4) == 1 && (resp[2] & 0x0F) == (card.idm[0] & 0x0F));
    CHECK(resp[18] == 0x00 && resp[19] == 0x03);

    /* commands addressed with that IDm (index nibble set) are accepted */
    cur_idm[0] = (uint8_t)(0x10 | (card.idm[0] & 0x0F));
    CHECK(send_cmd(0x04, NULL, 0) == 11);
    cur_idm[0] = card.idm[0];
}

/* NFC Forum Type 3 Tag (2026-11-19): an image whose codes include 12FC answers every poll, 12FC too, with its IDm as it
 * is (one system, as a Lite-S with SYS_OP 01), names 12FC for request code 01, and its MC block says SYS_OP 01; without 12FC the
 * MC block keeps 00 (Amusement IC images) and 12FC is not answered. What a phone sends to read NDEF: the wildcard and
 * 12FC polls, request codes 0-2, then Read Without Encryption of service 000B (the attribute block, then up to Nbr
 * blocks), with 2- and 3-byte block list elements. */
static void test_ndef_polling(void)
{
    uint8_t mc = FELICA_BLK_MC;
    reset_card();
    CHECK(poll(0x12, 0xFC, 0) == 0);
    CHECK(read_blocks(&mc, 1) == 29 && resp[16] == 0x00);

    /* [88B4, 12FC]: the app's NDEF format of a Lite-S image */
    card.system_code[2] = 0x12;
    card.system_code[3] = 0xFC;
    CHECK(poll(0x12, 0xFC, 0) == 18);
    CHECK(memcmp(resp + 2, card.idm, 8) == 0 && memcmp(resp + 10, card.pmm, 8) == 0);   /* no index nibble */
    CHECK(poll(0x12, 0xFC, 1) == 20 && resp[18] == 0x12 && resp[19] == 0xFC && memcmp(resp + 2, card.idm, 8) == 0);
    CHECK(poll(0x12, 0xFC, 2) == 20 && resp[18] == 0x00 && resp[19] == 0x01);
    CHECK(poll(0xFF, 0xFF, 1) == 20 && resp[18] == 0x88 && resp[19] == 0xB4);
    CHECK(poll(0x88, 0xB4, 0) == 18 && memcmp(resp + 2, card.idm, 8) == 0);
    CHECK(poll(0x12, 0xFF, 1) == 20 && resp[18] == 0x12 && resp[19] == 0xFC && memcmp(resp + 2, card.idm, 8) == 0);
    CHECK(read_blocks(&mc, 1) == 29 && resp[13] == 0xFF && resp[16] == 0x01 && resp[17] == 0xFF);

    /* [12FC, 88B4]: the built-in cards' order (the chip answers its first code itself) */
    card.system_code[0] = 0x12, card.system_code[1] = 0xFC, card.system_code[2] = 0x88, card.system_code[3] = 0xB4;
    CHECK(poll(0xFF, 0xFF, 1) == 20 && resp[18] == 0x12 && resp[19] == 0xFC);
    CHECK(poll(0x88, 0xB4, 1) == 20 && memcmp(resp + 2, card.idm, 8) == 0 && resp[18] == 0x88 && resp[19] == 0xB4);
    CHECK(poll(0x12, 0xFC, 1) == 20 && memcmp(resp + 2, card.idm, 8) == 0);
    CHECK(read_blocks(&mc, 1) == 29 && resp[16] == 0x01);

    /* [12FC] alone (2026-11-20): every NDEF image the firmware and the app make. 12FC and the wildcard answer and name
     * 12FC; MC SYS_OP 01; an arcade reader's poll for 88B4 gets no answer */
    card.system_code[2] = 0x00, card.system_code[3] = 0x00;
    CHECK(poll(0x12, 0xFC, 0) == 18 && memcmp(resp + 2, card.idm, 8) == 0 && memcmp(resp + 10, card.pmm, 8) == 0);
    CHECK(poll(0x12, 0xFC, 1) == 20 && resp[18] == 0x12 && resp[19] == 0xFC && memcmp(resp + 2, card.idm, 8) == 0);
    CHECK(poll(0x12, 0xFC, 2) == 20 && resp[18] == 0x00 && resp[19] == 0x01);
    CHECK(poll(0xFF, 0xFF, 0) == 18 && memcmp(resp + 2, card.idm, 8) == 0);
    CHECK(poll(0xFF, 0xFF, 1) == 20 && resp[18] == 0x12 && resp[19] == 0xFC);
    CHECK(poll(0x12, 0xFF, 1) == 20 && resp[18] == 0x12 && resp[19] == 0xFC);
    CHECK(poll(0x88, 0xB4, 0) == 0 && poll(0x88, 0xB4, 1) == 0 && poll(0x88, 0xFF, 1) == 0);
    CHECK(read_blocks(&mc, 1) == 29 && resp[16] == 0x01);
    card.system_code[2] = 0x88, card.system_code[3] = 0xB4;

    /* a phone's NDEF read: the attribute block and four blocks at once through 000B, as 2- and 3-byte elements */
    for (int b = 0; b < 5; b++)
        memset(card.block[b], 0x10 + b, 16);
    uint8_t attr[7] = {1, 0x0B, 0x00, 1, 0x80, 0x00};
    CHECK(send_cmd(0x06, attr, 6) == 29 && resp[10] == 0 && resp[13] == 0x10);
    uint8_t four[4 + 2 + 2 + 3 + 2] = {1, 0x0B, 0x00, 4, 0x80, 1, 0x80, 2, 0x00, 3, 0x00, 0x80, 4};
    CHECK(send_cmd(0x06, four, sizeof(four)) == 13 + 64 && resp[12] == 4 && resp[13] == 0x11 && resp[13 + 48] == 0x14);
    /* written through 0009 (a phone writing NDEF): one block */
    uint8_t w[6 + 16] = {1, 0x09, 0x00, 1, 0x80, 0x01};
    memset(w + 6, 0x5A, 16);
    CHECK(send_cmd(0x08, w, sizeof(w)) == 12 && resp[10] == 0 && card.block[1][0] == 0x5A);
}

static void test_check_py(void)
{
    reset_card();
    for (int pass = 0; pass < 2; pass++) {
        uint8_t blocks[15];
        for (int i = 0; i < 12; i++)
            blocks[i] = (uint8_t)i;
        blocks[12] = FELICA_BLK_D_ID;
        blocks[13] = FELICA_BLK_SER_C;
        blocks[14] = FELICA_BLK_SYS_C;

        for (int i = 0; i < 15; i++) {
            uint8_t data[16];
            rnd_fill(data, 16);
            if (blocks[i] == FELICA_BLK_SYS_C) {
                data[0] = 0x88; /* keep a valid first system code */
                data[1] = 0xB4;
            }
            CHECK(write_block(blocks[i], data) == 12);
            CHECK(resp[10] == 0x00 && resp[11] == 0x00);
            if (blocks[i] == FELICA_BLK_D_ID)
                memcpy(cur_idm, data, 8); /* check.py: tag.idm = data[0:8] */

            CHECK(read_blocks(&blocks[i], 1) == 13 + 16);
            CHECK(resp[10] == 0 && resp[11] == 0 && resp[12] == 1);
            if (blocks[i] < 12 || blocks[i] == FELICA_BLK_D_ID)
                CHECK(memcmp(resp + 13, data, 16) == 0);
            else
                CHECK(memcmp(resp + 13, data, 8) == 0);
        }
    }
}

static void test_write_py_interface(void)
{
    reset_card();
    /* write.py idm 0123456789ABCDEF (default PMm 0001FFFFFFFFFFFF), written twice */
    uint8_t d[16] = {0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0x00, 0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    felica_take_events();
    CHECK(write_block(FELICA_BLK_D_ID, d) == 12);
    CHECK(felica_take_events() == (FELICA_EV_DATA_CHANGED | FELICA_EV_IDENTITY_CHANGED));
    memcpy(cur_idm, d, 8);
    CHECK(write_block(FELICA_BLK_D_ID, d) == 12);
    CHECK(poll(0xFF, 0xFF, 0) == 18 && memcmp(resp + 2, d, 16) == 0);

    /* write.py ser 0009 000B (byte-swapped by write.py) */
    uint8_t ser[16] = {0x09, 0x00, 0x0B, 0x00};
    CHECK(write_block(FELICA_BLK_SER_C, ser) == 12);
    CHECK(memcmp(card.service_code, ser, 8) == 0);

    /* write.py sys 88B4 */
    uint8_t sys[16] = {0x88, 0xB4};
    CHECK(write_block(FELICA_BLK_SYS_C, sys) == 12);
    CHECK(felica_take_events() & FELICA_EV_IDENTITY_CHANGED);

    /* raw block 0 (S_PAD0) */
    uint8_t s0[16];
    rnd_fill(s0, 16);
    CHECK(write_block(0, s0) == 12);
    CHECK(memcmp(card.block[0], s0, 16) == 0);
    CHECK(felica_take_events() == FELICA_EV_DATA_CHANGED);
    CHECK(write_block(0, s0) == 12);
    CHECK(felica_take_events() == 0); /* unchanged data: nothing to persist */

    /* read.py dfc/ID: service 0000, block 0x82 */
    uint8_t rd[6] = {1, 0x00, 0x00, 1, 0x80, FELICA_BLK_ID};
    CHECK(send_cmd(0x06, rd, 6) == 29);
    CHECK(memcmp(resp + 13, d, 8) == 0 && resp[21] == 0x00 && resp[22] == 0x78);

    /* ID block tail (DFC) is writable as a single block; IDd part is not touched */
    uint8_t id[16] = {0};
    id[8] = 0x00;
    id[9] = 0x68;
    CHECK(write_block(FELICA_BLK_ID, id) == 12 && resp[10] == 0);
    CHECK(card.id_tail[1] == 0x68 && memcmp(card.idm, d, 8) == 0);

    /* system blocks are single-block writes only */
    uint8_t two[4 + 4 + 32] = {1, 0xFF, 0xFF, 2, 0x80, 0x00, 0x80, FELICA_BLK_D_ID};
    CHECK(send_cmd(0x08, two, sizeof(two)) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);
}


/* The image's layout (the donor's 328-byte record, kept) and a fresh image. */
static void test_image_layout(void)
{
    reset_card();
    CHECK(sizeof(felica_card_t) == 328 && sizeof(card.last_error) == FELICA_LOG_LEN);
    CHECK(offsetof(felica_card_t, last_error) == 296 && offsetof(felica_card_t, key_check) == 305 &&
          offsetof(felica_card_t, ckv) == 306 && offsetof(felica_card_t, wcnt) == 308 && offsetof(felica_card_t, ck) == 311 &&
          offsetof(felica_card_t, flags) == 327);
    felica_defaults(&card, NULL);
    CHECK(card.flags == (FELICA_IMG_OWN | FELICA_IMG_PROTECT | FELICA_IMG_KEYS) && card.key_check == 0 &&
          felica_key_check(&card) == 0 && !felica_key_set(card.ck));   /* MAC off, protect on, the factory keys */
    CHECK(card.idm[0] == 0 && card.idm[7] == 0);
    memset(card.ck, 0x5C, 16);
    card.ckv[0] = 3;
    card.wcnt[0] = 7;
    CHECK(felica_key_set(card.ck) && felica_key_check(&card) != 0);
    felica_keys_seal(&card);
    CHECK(card.key_check == felica_key_check(&card));
    uint8_t sys[8], svc[8], tail[8], pmm[8];
    felica_default_codes(sys, svc, tail);
    CHECK(sys[0] == FELICA_SC_AIC_HI && sys[1] == FELICA_SC_AIC_LO && sys[2] == 0 && svc[0] == 0x09 && svc[2] == 0x0B &&
          tail[1] == 0x78);
    felica_default_pmm(pmm);
    CHECK(!memcmp(pmm, "\x00\xF1\x00\x00\x00\x01\x43\x00", 8));

    /* a failed read logs into the image (blocks E0-E1): this layout's 9 bytes, the keys untouched */
    reset_card();
    memset(card.ck, 0x5C, 16);
    felica_keys_seal(&card);
    const felica_card_t keys = card;
    uint8_t d[4 + 24] = {1, 0x0B, 0x00, 12};      /* twelve blocks, all invalid: a 38-byte failed command */
    for (int i = 0; i < 12; i++) { d[4 + 2 * i] = 0x80; d[5 + 2 * i] = 0x8A; }
    CHECK(send_cmd(0x06, d, sizeof(d)) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);
    const uint8_t logged[FELICA_LOG_LEN] = {17, 0x06, 1, 0x0B, 0x00, 12, 0x80, 0x8A, 0x80};
    CHECK(!memcmp(card.last_error, logged, sizeof(logged)));
    CHECK(!memcmp(&card.key_check, &keys.key_check, 23));
    uint8_t e[2] = {FELICA_BLK_ERROR, FELICA_BLK_ERROR + 1}, want[32] = {17, 0x06};
    memcpy(want + 2, card.idm, 8);
    memcpy(want + 10, logged + 2, 7);
    CHECK(read_blocks(e, 2) == 13 + 32 && !memcmp(resp + 13, want, 32));
    uint8_t s3[3] = {1, 0x09, 0x00};
    CHECK(send_cmd(0x06, s3, 3) == 0);           /* too short: no reply, nothing logged */
}

/* Write protection (FELICA_IMG_PROTECT of the image, replacing the donor's felica_set_protect): every write still
 * answers and reads back while the field lasts, but no DATA_CHANGED (nothing to save); a new IDm / system code still
 * reports IDENTITY_CHANGED. Off: DATA_CHANGED as before. */
static void test_protect(void)
{
    reset_card();
    card.flags |= FELICA_IMG_PROTECT;
    felica_take_events();
    uint8_t b[16];
    memset(b, 0x5C, 16);
    CHECK(write_block(3, b) == 12 && resp[10] == 0 && !memcmp(card.block[3], b, 16));
    const uint8_t rb = 3;
    CHECK(read_blocks(&rb, 1) == 29 && !memcmp(resp + 13, b, 16));               /* readable in the field */
    uint8_t id[16] = {0};
    id[9] = 0x42;
    CHECK(write_block(FELICA_BLK_ID, id) == 12);
    uint8_t did[16] = {0x02, 0x2E, 1, 2, 3, 4, 5, 6, 0x00, 0xF1, 0, 0, 0, 0, 0, 0};
    CHECK(write_block(FELICA_BLK_D_ID, did) == 12);
    memcpy(cur_idm, did, 8);
    uint8_t ser[16] = {0x09, 0x00};
    CHECK(write_block(FELICA_BLK_SER_C, ser) == 12);
    uint8_t sys[16] = {0x88, 0xB4};
    CHECK(write_block(FELICA_BLK_SYS_C, sys) == 12);
    CHECK(felica_take_events() == FELICA_EV_IDENTITY_CHANGED);                   /* no DATA_CHANGED */
    CHECK(felica_take_events() == 0);                                            /* taken once */
    card.flags &= (uint8_t)~FELICA_IMG_PROTECT;
    memset(b, 0x6D, 16);
    CHECK(write_block(4, b) == 12 && felica_take_events() == FELICA_EV_DATA_CHANGED);
}

/* felica_poll_tsn(): the time slot byte of a Polling command, clamped to 15; 0 for anything else. */
static void test_poll_tsn(void)
{
    uint8_t f[6] = {6, 0x00, 0xFF, 0xFF, 0x00, 0x00};
    for (int t = 0; t < 16; t++) {
        f[5] = (uint8_t)t;
        CHECK(felica_poll_tsn(f) == t);
    }
    f[5] = 0xFF;
    CHECK(felica_poll_tsn(f) == 15);
    f[5] = 3;
    f[1] = 0x06;
    CHECK(felica_poll_tsn(f) == 0);            /* not Polling */
    f[1] = 0x00;
    f[0] = 5;
    CHECK(felica_poll_tsn(f) == 0);            /* too short */
    CHECK(felica_poll_tsn(NULL) == 0);
}

static void test_lite_s_reads(void)
{
    reset_card();
    /* read.py mac: block + MAC_A */
    uint8_t b[2] = {0x00, FELICA_BLK_MAC_A};
    CHECK(read_blocks(b, 2) == 13 + 32);
    static const uint8_t zero[16];
    CHECK(memcmp(resp + 13 + 16, zero, 16) == 0);

    /* mutual-authentication shaped traffic: write RC; read ID + WCNT + MAC_A; write STATE + MAC_A */
    uint8_t rc[16];
    rnd_fill(rc, 16);
    CHECK(write_block(FELICA_BLK_RC, rc) == 12 && resp[10] == 0);
    uint8_t ids[3] = {FELICA_BLK_ID, FELICA_BLK_WCNT, FELICA_BLK_MAC_A};
    CHECK(read_blocks(ids, 3) == 13 + 48 && resp[10] == 0);
    uint8_t w2[4 + 4 + 32] = {1, 0xFF, 0xFF, 2, 0x80, FELICA_BLK_STATE, 0x80, FELICA_BLK_MAC_A};
    CHECK(send_cmd(0x08, w2, sizeof(w2)) == 12 && resp[10] == 0);

    /* MC block */
    uint8_t mc = FELICA_BLK_MC;
    CHECK(read_blocks(&mc, 1) == 29);
    CHECK(resp[13] == 0xFF && resp[14] == 0xFF && resp[15] == 0xFF && resp[16] == 0x00 && resp[17] == 0xFF);

    /* all 16 user blocks are stored; 0x8A..0x8F are invalid */
    uint8_t blk15 = 0x0F;
    uint8_t data[16];
    rnd_fill(data, 16);
    CHECK(write_block(0x0F, data) == 12 && resp[10] == 0);
    CHECK(read_blocks(&blk15, 1) == 29 && memcmp(resp + 13, data, 16) == 0);
    uint8_t bad = 0x8A;
    CHECK(read_blocks(&bad, 1) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);
    /* the failed command lands in the error log (0xE0), like the fork */
    uint8_t e0 = FELICA_BLK_ERROR;
    CHECK(read_blocks(&e0, 1) == 29);
    CHECK(resp[13] == 16 && resp[14] == 0x06 && resp[13 + 15] == 0x8A);

    /* 12 blocks per read is the maximum */
    uint8_t many[12] = {0};
    CHECK(read_blocks(many, 12) == 13 + 192 && resp[12] == 12);
    uint8_t d13[4 + 26] = {1, 0xFF, 0xFF, 13};
    CHECK(send_cmd(0x06, d13, sizeof(d13)) == 12 && resp[11] == 0xA2);

    /* unknown service */
    uint8_t svc[6] = {1, 0x4B, 0x10, 1, 0x80, 0x00};
    CHECK(send_cmd(0x06, svc, 6) == 12 && resp[11] == 0xA6);

    /* two services */
    uint8_t m2[8] = {2, 0x09, 0x00, 0x0B, 0x00, 1, 0x80, 0x00};
    CHECK(send_cmd(0x06, m2, 8) == 12 && resp[11] == 0xA1);

    /* 3-byte block list element */
    uint8_t three[7] = {1, 0x09, 0x00, 1, 0x00, 0x0F, 0x00};
    CHECK(send_cmd(0x06, three, 7) == 29 && memcmp(resp + 13, data, 16) == 0);
}

static void test_other_commands(void)
{
    reset_card();
    uint8_t rs[5] = {2, 0x09, 0x00, 0x0B, 0x00};
    CHECK(send_cmd(0x02, rs, 5) == 15 && resp[10] == 2);
    CHECK(send_cmd(0x04, NULL, 0) == 11 && resp[10] == 0);
    uint8_t ss0[2] = {0, 0}, ss1[2] = {1, 0}, ss3[2] = {3, 0};
    CHECK(send_cmd(0x0A, ss0, 2) == 12 && resp[10] == 0x09 && resp[11] == 0x00);
    CHECK(send_cmd(0x0A, ss1, 2) == 12 && resp[10] == 0x0B);
    CHECK(send_cmd(0x0A, ss3, 2) == 12 && resp[10] == 0xFF && resp[11] == 0xFF);
    CHECK(send_cmd(0x0C, NULL, 0) == 13 && resp[10] == 1 && resp[11] == 0x88 && resp[12] == 0xB4);
    uint8_t auth[16] = {0};
    CHECK(send_cmd(0x10, auth, 16) == 0); /* Authentication1 unsupported */
    CHECK(send_cmd(0x07, NULL, 0) == 0);  /* odd command code */

    /* wrong IDm: silent */
    cur_idm[7] ^= 1;
    CHECK(send_cmd(0x04, NULL, 0) == 0);
    cur_idm[7] ^= 1;

    /* echo (SiliCa test aid) */
    uint8_t echo[5] = {5, 0xF0, 0x00, 0x42, 0x43};
    CHECK(felica_process(echo, resp, NULL) == 5 && memcmp(resp, echo, 5) == 0);
    /* review fix: an echo longer than FELICA_RESP_MAX (LEN up to 255 from the air) is not answered and never writes
     * past a FELICA_RESP_MAX buffer; exactly FELICA_RESP_MAX still echoes */
    {
        static struct { uint8_t r[FELICA_RESP_MAX]; uint8_t guard[64]; } eb;
        uint8_t big[255];
        for (int n = FELICA_RESP_MAX - 1; n <= 255; n++) {
            memset(big, 0x5A, sizeof big);
            big[0] = (uint8_t)n;
            big[1] = 0xF0;
            big[2] = 0x00;
            memset(&eb, 0xC3, sizeof eb);
            const uint8_t rl = felica_process(big, eb.r, NULL);
            int guard_ok = 1;
            for (size_t i = 0; i < sizeof eb.guard; i++)
                guard_ok &= eb.guard[i] == 0xC3;
            CHECK(guard_ok);
            if (n <= FELICA_RESP_MAX)
                CHECK(rl == n && memcmp(eb.r, big, (size_t)n) == 0);
            else
                CHECK(rl == 0);
        }
    }
}

/* ---- MAC / MAC_A (2026-11-20) ---- */

/* A write of block b then MAC_A (91) in one command, service 0009, as nfcpy write_with_mac() sends it. */
static uint8_t write_mac_a(uint8_t b, const uint8_t data[16], const uint8_t mac[8], const uint8_t wcnt[3])
{
    uint8_t d[8 + 32] = {1, 0x09, 0x00, 2, 0x80, b, 0x80, FELICA_BLK_MAC_A};
    memcpy(d + 8, data, 16);
    memcpy(d + 24, mac, 8);
    memcpy(d + 32, wcnt, 3);
    return send_cmd(0x08, d, sizeof(d));
}

/* The reader's side: the MAC_A of writing data to block b at the card's write count wcnt (nfcpy write_with_mac()). */
static void reader_mac_a(felica_session_t *rd, uint8_t b, const uint8_t data[16], const uint8_t wcnt[3], uint8_t mac[8])
{
    uint8_t head[8] = {wcnt[0], wcnt[1], wcnt[2], 0, b, 0, FELICA_BLK_MAC_A, 0};
    felica_mac(rd, head, data, 2, true, mac);
}

static void mac_card(const uint8_t ck[16])
{
    reset_card();
    memcpy(card.idm, vec_idm, 8);
    memcpy(card.id_tail, vec_id_block + 8, 8);
    memcpy(cur_idm, card.idm, 8);
    memcpy(card.ck, ck, 16);
    card.ckv[0] = 0x01;                          /* vec_ckv_block */
    card.wcnt[0] = 0x04;                         /* the RC write makes it vec_wcnt_block's 05 */
    felica_keys_seal(&card);
    card.flags |= FELICA_IMG_MAC;
    card.flags &= (uint8_t)~FELICA_IMG_PROTECT;
}

/* MAC off (felica_defaults(): the Amusement IC default) answers as before 2026-11-20, byte for byte, whatever keys the
 * image holds: MAC, MAC_A, CKV, CK, WCNT and STATE read zeros, RC is refused as a read, RC / STATE / MAC_A writes are
 * acknowledged and ignored, CK and CKV writes refused (A8), and nothing counts writes. */
static void test_mac_off(void)
{
    for (int keys = 0; keys < 2; keys++) {
        mac_card(vec_mac[1].ck);
        card.flags &= (uint8_t)~FELICA_IMG_MAC;
        if (!keys) { memset(&card.key_check, 0, 22); }
        const felica_card_t was = card;
        uint8_t z[16] = {0};
        CHECK(write_block(FELICA_BLK_RC, vec_mac[1].rc) == 12 && resp[10] == 0 && resp[11] == 0);
        CHECK(fsess.state == 0);                                 /* no session key */
        uint8_t ids[2] = {FELICA_BLK_ID, FELICA_BLK_MAC};
        CHECK(read_blocks(ids, 2) == 13 + 32 && !memcmp(resp + 13, vec_id_block, 16) && !memcmp(resp + 29, z, 16));
        uint8_t ida[2] = {FELICA_BLK_ID, FELICA_BLK_MAC_A};
        CHECK(read_blocks(ida, 2) == 13 + 32 && resp[10] == 0 && !memcmp(resp + 29, z, 16));
        uint8_t sys[4] = {FELICA_BLK_CKV, FELICA_BLK_CK, FELICA_BLK_WCNT, FELICA_BLK_STATE};
        CHECK(read_blocks(sys, 4) == 13 + 64 && resp[10] == 0);
        for (int i = 0; i < 64; i++) CHECK(resp[13 + i] == 0);
        uint8_t both[3] = {FELICA_BLK_ID, FELICA_BLK_MAC, FELICA_BLK_MAC_A};   /* no MAC rules: as before */
        CHECK(read_blocks(both, 3) == 13 + 48 && resp[10] == 0);
        uint8_t rc[1] = {FELICA_BLK_RC};
        CHECK(read_blocks(rc, 1) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);
        CHECK(write_block(FELICA_BLK_CK, z) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);
        CHECK(write_block(FELICA_BLK_CKV, z) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);
        uint8_t mac[8] = {0}, w[3] = {0};
        CHECK(write_mac_a(FELICA_BLK_STATE, vec_state, mac, w) == 12 && resp[10] == 0 && resp[11] == 0);
        CHECK(write_mac_a(0x05, vec_user, mac, w) == 12 && resp[10] == 0);   /* written, no MAC checked: as before */
        CHECK(!memcmp(card.block[5], vec_user, 16));
        CHECK(!memcmp(&card.key_check, &was.key_check, 22) && card.flags == was.flags);   /* no write counted */
        uint8_t st[1] = {FELICA_BLK_STATE};
        CHECK(read_blocks(st, 1) == 13 + 16 && resp[13] == 0);
    }
}

/* MAC on: the whole mutual authentication as nfcpy FelicaLiteS.authenticate() runs it, checked against the independent
 * vectors (tools/felica_mac_ref.py): write RC; read ID + MAC (and ID + MAC_A, as Proxmark3 does; ID, CKV, WCNT + MAC_A);
 * write STATE + MAC_A; read STATE + MAC. Then the refusals, the write count and the card key's writes. */
static void test_mac_auth(void)
{
    uint8_t z[16] = {0};
    for (size_t v = 0; v < sizeof(vec_mac) / sizeof(vec_mac[0]); v++) {
        mac_card(vec_mac[v].ck);
        felica_session_t rd;
        memset(&rd, 0, sizeof(rd));                               /* the reader's: the same key from its own RC */
        felica_mac_session(&rd, vec_mac[v].rc, vec_mac[v].ck);
        CHECK(write_block(FELICA_BLK_RC, vec_mac[v].rc) == 12 && resp[10] == 0);
        CHECK(fsess.state == FELICA_SESS_RC && card.wcnt[0] == 0x05);   /* the RC write counted */
        uint8_t ids[2] = {FELICA_BLK_ID, FELICA_BLK_MAC};
        CHECK(read_blocks(ids, 2) == 13 + 32 && resp[10] == 0 && resp[12] == 2);
        CHECK(!memcmp(resp + 13, vec_id_block, 16) && !memcmp(resp + 29, vec_mac[v].mac_id, 8) && !memcmp(resp + 37, z, 8));
        uint8_t ida[2] = {FELICA_BLK_ID, FELICA_BLK_MAC_A};
        CHECK(read_blocks(ida, 2) == 13 + 32 && !memcmp(resp + 29, vec_mac[v].maca_id, 8) && !memcmp(resp + 37, z, 8));
        uint8_t aic[4] = {FELICA_BLK_ID, FELICA_BLK_CKV, FELICA_BLK_WCNT, FELICA_BLK_MAC_A};
        CHECK(read_blocks(aic, 4) == 13 + 64 && !memcmp(resp + 29, vec_ckv_block, 16) &&
              !memcmp(resp + 45, vec_wcnt_block, 16) && !memcmp(resp + 61, vec_mac[v].maca_aic, 8));
        uint8_t st[1] = {FELICA_BLK_STATE};
        CHECK(read_blocks(st, 1) == 13 + 16 && resp[13] == 0);   /* not authenticated yet */

        /* external authentication: STATE 01 with MAC_A at the card's WCNT (05) */
        uint8_t bad[8];
        memcpy(bad, vec_mac[v].maca_w_state, 8);
        bad[3] ^= 0x10;
        CHECK(write_mac_a(FELICA_BLK_STATE, vec_state, bad, vec_wcnt_block) == 12 && resp[10] == 0x02 && resp[11] == 0xB2);
        CHECK(card.wcnt[0] == 0x05 && !(fsess.state & FELICA_SESS_AUTH));   /* refused: nothing written, nothing counted */
        CHECK(write_mac_a(FELICA_BLK_STATE, vec_state, vec_mac[v].maca_w_state, vec_wcnt_block) == 12 && resp[10] == 0 &&
              resp[11] == 0);
        CHECK(fsess.state == (FELICA_SESS_RC | FELICA_SESS_AUTH) && card.wcnt[0] == 0x06);
        uint8_t sm[2] = {FELICA_BLK_STATE, FELICA_BLK_MAC}, mac[8];
        CHECK(read_blocks(sm, 2) == 13 + 32 && resp[13] == 0x01);
        felica_mac(&rd, NULL, resp + 13, 2, false, mac);         /* nfcpy read_with_mac(0x92): checks the MAC */
        CHECK(!memcmp(resp + 29, mac, 8));
        /* a replay of the same STATE write: WCNT moved on, so its MAC_A no longer checks */
        CHECK(write_mac_a(FELICA_BLK_STATE, vec_state, vec_mac[v].maca_w_state, vec_wcnt_block) == 12 && resp[11] == 0xB2);
        /* a user block with MAC_A at the card's WCNT now (06): written */
        uint8_t w6[3] = {0x06, 0, 0};
        reader_mac_a(&rd, 0x05, vec_user, w6, mac);
        CHECK(write_mac_a(0x05, vec_user, mac, w6) == 12 && resp[10] == 0 && !memcmp(card.block[5], vec_user, 16));
        CHECK(card.wcnt[0] == 0x07);

        /* the refusals: MAC and MAC_A in one read; more than 4 blocks with a MAC; MAC first or not last reads zeros */
        uint8_t mixed[3] = {FELICA_BLK_ID, FELICA_BLK_MAC, FELICA_BLK_MAC_A};
        CHECK(read_blocks(mixed, 3) == 12 && resp[10] == 0x04 && resp[11] == 0xB0);
        uint8_t five[5] = {0, 1, 2, 3, FELICA_BLK_MAC};
        CHECK(read_blocks(five, 5) == 12 && resp[10] == 0xFF && resp[11] == 0xA2);
        uint8_t first[2] = {FELICA_BLK_MAC, FELICA_BLK_ID};
        CHECK(read_blocks(first, 2) == 13 + 32 && !memcmp(resp + 13, z, 16));
        uint8_t ck[2] = {FELICA_BLK_CK, FELICA_BLK_RC};          /* CK and RC never read back */
        CHECK(read_blocks(ck, 2) == 13 + 32 && resp[10] == 0);
        for (int i = 0; i < 32; i++) CHECK(resp[13 + i] == 0);
        uint8_t plain[16] = {0x01};                              /* STATE and MAC_A written alone: ignored */
        CHECK(write_block(FELICA_BLK_STATE, z) == 12 && resp[10] == 0 && (fsess.state & FELICA_SESS_AUTH));
        CHECK(write_block(FELICA_BLK_MAC_A, plain) == 12 && resp[10] == 0);

        /* a new field session: no RC, so MAC_A is refused (element 1: SF1 02) and MAC reads zeros */
        fsess.state = 0;
        CHECK(read_blocks(ida, 2) == 12 && resp[10] == 0x02 && resp[11] == 0xB2);
        CHECK(read_blocks(ids, 2) == 13 + 32 && !memcmp(resp + 29, z, 16));
        CHECK(write_mac_a(0x05, vec_user, mac, w6) == 12 && resp[10] == 0x02 && resp[11] == 0xB2);
        CHECK(read_blocks(st, 1) == 13 + 16 && resp[13] == 0);   /* EXT_AUTH went with the session */
    }

    /* the card key from a reader (nfcpy protect(): CKV then CK, single-block writes), then an authentication with it */
    mac_card(vec_mac[0].ck);
    uint8_t ckv[16] = {0x02, 0x00};
    CHECK(write_block(FELICA_BLK_CKV, ckv) == 12 && resp[10] == 0 && card.ckv[0] == 0x02);
    CHECK(write_block(FELICA_BLK_CK, vec_mac[2].ck) == 12 && resp[10] == 0 && !memcmp(card.ck, vec_mac[2].ck, 16));
    CHECK(card.wcnt[0] == 0x06 && card.key_check == felica_key_check(&card));
    CHECK(felica_take_events() & FELICA_EV_DATA_CHANGED);
    CHECK(write_block(FELICA_BLK_RC, vec_mac[2].rc) == 12);
    uint8_t ids[2] = {FELICA_BLK_ID, FELICA_BLK_MAC};
    CHECK(read_blocks(ids, 2) == 13 + 32 && !memcmp(resp + 29, vec_mac[2].mac_id, 8));
    /* CK and CKV in a two-block write: refused, as every system block is outside a single-block write */
    uint8_t d2[4 + 4 + 32] = {1, 0x09, 0x00, 2, 0x80, FELICA_BLK_CK, 0x80, FELICA_BLK_CKV};
    CHECK(send_cmd(0x08, d2, sizeof(d2)) == 12 && resp[10] == 0xFF && resp[11] == 0xA8);

    /* under write protection (FELICA_IMG_PROTECT of the image): every write still answers, counts and reads back while the
     * field lasts, but nothing is reported for persisting; the identity events still pass (felica_take_events()) */
    mac_card(z);
    card.flags |= FELICA_IMG_PROTECT;
    (void)felica_take_events();
    CHECK(write_block(FELICA_BLK_RC, vec_mac[0].rc) == 12 && resp[10] == 0 && card.wcnt[0] == 0x05);
    CHECK(!(felica_take_events() & FELICA_EV_DATA_CHANGED));
    uint8_t ckw[16];
    memset(ckw, 0x3C, sizeof(ckw));
    CHECK(write_block(FELICA_BLK_CK, ckw) == 12 && resp[10] == 0 && !memcmp(card.ck, ckw, 16));
    CHECK(!(felica_take_events() & FELICA_EV_DATA_CHANGED));
    CHECK(write_block(3, ckw) == 12 && resp[10] == 0 && !memcmp(card.block[3], ckw, 16));
    CHECK(!(felica_take_events() & FELICA_EV_DATA_CHANGED));
    card.flags &= (uint8_t)~FELICA_IMG_PROTECT;
    CHECK(write_block(4, ckw) == 12 && (felica_take_events() & FELICA_EV_DATA_CHANGED));

    /* the write count stops at FFFFFF: a write with MAC_A is refused there, a plain one goes through, uncounted */
    mac_card(z);
    memset(card.wcnt, 0xFE, 1);
    card.wcnt[1] = card.wcnt[2] = 0xFF;
    felica_keys_seal(&card);
    CHECK(write_block(FELICA_BLK_RC, vec_mac[0].rc) == 12 && card.wcnt[0] == 0xFF && card.wcnt[1] == 0xFF && card.wcnt[2] == 0xFF);
    felica_session_t rd;
    memset(&rd, 0, sizeof(rd));
    felica_mac_session(&rd, vec_mac[0].rc, z);
    uint8_t mac[8];
    reader_mac_a(&rd, 0x05, vec_user, card.wcnt, mac);
    CHECK(write_mac_a(0x05, vec_user, mac, card.wcnt) == 12 && resp[10] == 0x02 && resp[11] == 0xB2);
    CHECK(write_block(0x05, vec_user) == 12 && resp[10] == 0 && card.wcnt[0] == 0xFF && card.wcnt[2] == 0xFF);

    /* no session memory (felica_process(..., NULL)): RC ignored, MAC reads zeros, MAC_A refused */
    mac_card(z);
    uint8_t f[10 + 6 + 16] = {32, 0x08};
    memcpy(f + 2, card.idm, 8);
    f[10] = 1, f[11] = 0x09, f[12] = 0, f[13] = 1, f[14] = 0x80, f[15] = FELICA_BLK_RC;
    memcpy(f + 16, vec_mac[0].rc, 16);
    CHECK(felica_process(f, resp, NULL) == 12 && resp[10] == 0);
}

static void fuzz(uint8_t flags)
{
    reset_card();
    card.flags = flags;                           /* no command reaches the image's flags */
    uint8_t f[256];
    for (int iter = 0; iter < 200000; iter++) {
        int len = 1 + rnd8() % 255;
        rnd_fill(f, sizeof(f));
        f[0] = (uint8_t)len;
        if (iter & 1)
            memcpy(f + 2, card.idm, 8); /* reach the per-command parsers */
        if (iter % 4 == 1)
            f[1] = (uint8_t)(rnd8() % 0x0E);
        uint8_t n = felica_process(f, resp, (flags & FELICA_IMG_MAC) ? &fsess : NULL);
        CHECK(n == 0 || (n == resp[0] && n <= FELICA_RESP_MAX));
        CHECK(card.flags == flags && card.last_error[0] <= FELICA_LOG_CMD);
        if ((iter & 255) == 0) {
            reset_card(); /* fuzzed writes can change the IDm */
            card.flags = flags;
        }
    }
}

/* MAC off (as before), and on with a session (2026-11-20: RC writes make keys, MACs are computed over fuzzed reads) */
static void test_fuzz(void)
{
    fuzz(FELICA_IMG_PROTECT);
    fuzz(FELICA_IMG_PROTECT | FELICA_IMG_KEYS | FELICA_IMG_MAC);
}


int main(void)
{
    test_defaults_and_polling();
    test_ndef_polling();
    test_check_py();
    test_write_py_interface();
    test_protect();
    test_lite_s_reads();
    test_other_commands();
    test_image_layout();
    test_poll_tsn();
    test_mac_off();
    test_mac_auth();
    test_fuzz();
    printf("test_felica_card: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
