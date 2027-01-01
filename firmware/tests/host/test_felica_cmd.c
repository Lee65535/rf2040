// SPDX-License-Identifier: MIT
/* FeliCa reader command builders / parsers (src/felica/felica_cmd.c) in loopback against the card emulator
 * (felica_card.c): the reader builds a frame, felica_process() answers, the reader parses. Ported from FeLeeCa
 * tests/test_firmware.c (felica reader tests; project owner's code, D11), renamed felica_cmd_*. */
#include "felica_card.h"
#include "felica_cmd.h"
#include "felica_mac_vectors.h"
#include <stdio.h>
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

static felica_card_t card;
static uint8_t resp[FELICA_RESP_MAX];

static void reset_card(void)
{
    const uint8_t uid[8] = {0xA1, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
    felica_defaults(&card, uid);
    felica_init(&card);
}

/* The FeliCa reader (PCD) command logic driving the felica_card.c emulator (card) through a software
 * loopback: reader builds a frame -> felica_process() -> reader parses the response. No MAC. */
static void test_felica_cmd(void)
{
    reset_card();
    uint8_t spad0[16], wd[16];
    for (int i = 0; i < 16; i++) { spad0[i] = (uint8_t)(0x90 + i); wd[i] = (uint8_t)(0xA0 + i); }
    memcpy(card.block[0], spad0, 16);   /* SPAD0 lives in user block 0 */

    uint8_t tx[FELICA_CMD_FRAME_MAX];
    uint8_t idm[8], pmm[8], out[32], sf1, sf2;

    /* Polling (wildcard) -> IDm/PMm */
    felica_cmd_build_poll(0xFF, 0xFF, 0x00, 0, tx);
    CHECK(felica_process(tx, resp, NULL) > 0);
    CHECK(felica_cmd_parse_poll(resp, resp[0], idm, pmm) == 0);
    CHECK(memcmp(idm, card.idm, 8) == 0 && memcmp(pmm, card.pmm, 8) == 0);

    /* Read Without Encryption block 0 (service 0x000B) */
    uint8_t b0[1] = {0};
    felica_cmd_build_read(idm, FELICA_SVC_RO, b0, 1, tx);
    CHECK(felica_process(tx, resp, NULL) > 0);
    CHECK(felica_cmd_parse_read(resp, resp[0], 1, out, &sf1, &sf2) == 0 && sf1 == 0);
    CHECK(memcmp(out, spad0, 16) == 0);

    /* Write Without Encryption block 1 (service 0x0009), then read back */
    felica_cmd_build_write(idm, FELICA_SVC_RW, 1, wd, tx);
    CHECK(felica_process(tx, resp, NULL) > 0);
    CHECK(felica_cmd_parse_write(resp, resp[0], &sf1, &sf2) == 0 && sf1 == 0);
    uint8_t b1[1] = {1};
    felica_cmd_build_read(idm, FELICA_SVC_RO, b1, 1, tx);
    CHECK(felica_process(tx, resp, NULL) > 0);
    CHECK(felica_cmd_parse_read(resp, resp[0], 1, out, &sf1, &sf2) == 0 && sf1 == 0);
    CHECK(memcmp(out, wd, 16) == 0);

    /* Multi-block read (0 and 1 in one command) */
    uint8_t bb[2] = {0, 1};
    felica_cmd_build_read(idm, FELICA_SVC_RO, bb, 2, tx);
    CHECK(felica_process(tx, resp, NULL) > 0);
    CHECK(felica_cmd_parse_read(resp, resp[0], 2, out, &sf1, &sf2) == 0 && sf1 == 0);
    CHECK(memcmp(out, spad0, 16) == 0 && memcmp(out + 16, wd, 16) == 0);

    /* Reading an unknown service must report a status error, not block data */
    felica_cmd_build_read(idm, 0x1234, b0, 1, tx);
    CHECK(felica_process(tx, resp, NULL) > 0);
    CHECK(felica_cmd_parse_read(resp, resp[0], 1, out, &sf1, &sf2) == 0 && sf1 != 0);

    /* A response cut short on the air (fewer bytes received than its LEN claims) is malformed,
     * never parsed from whatever the buffer held before */
    felica_cmd_build_read(idm, FELICA_SVC_RO, b0, 1, tx);
    CHECK(felica_process(tx, resp, NULL) == 29);
    CHECK(felica_cmd_parse_read(resp, 28, 1, out, &sf1, &sf2) < 0);
    CHECK(felica_cmd_parse_read(resp, 12, 1, out, &sf1, &sf2) < 0);
    CHECK(felica_cmd_parse_read(resp, 0, 1, out, &sf1, &sf2) < 0);
    resp[0] = 12; /* a status-only frame (LEN 12) claiming success must not expose stale block data */
    CHECK(felica_cmd_parse_read(resp, 29, 1, out, &sf1, &sf2) < 0);
    felica_cmd_build_poll(0xFF, 0xFF, 0x00, 0, tx);
    CHECK(felica_process(tx, resp, NULL) == 18);
    CHECK(felica_cmd_parse_poll(resp, 17, idm, pmm) < 0);
    CHECK(felica_cmd_parse_write(resp, 5, &sf1, &sf2) < 0);
}

/* Discovery (2026-11-21, `reader fsys` / `reader fsvc`): Request System Code and Search Service Code against the emulator,
 * and an area entry and malformed frames by hand. */
static void test_felica_cmd_discovery(void)
{
    reset_card();
    uint8_t tx[FELICA_CMD_FRAME_MAX], idm[8], pmm[8], sc[2], codes[2 * FELICA_CMD_SYSTEMS_MAX];
    felica_cmd_build_poll(0xFF, 0xFF, 0x01, 0, tx);              /* request code 1: the system code too */
    CHECK(felica_process(tx, resp, NULL) == 20);
    CHECK(felica_cmd_parse_poll(resp, resp[0], idm, pmm) == 0 && felica_cmd_poll_sc(resp, resp[0], sc) == 0);
    CHECK(sc[0] == 0x88 && sc[1] == 0xB4);
    felica_cmd_build_poll(0xFF, 0xFF, 0x00, 0, tx);
    CHECK(felica_process(tx, resp, NULL) == 18 && felica_cmd_poll_sc(resp, resp[0], sc) < 0);   /* none given */

    CHECK(felica_cmd_build_rsc(idm, tx) == 10);
    CHECK(felica_process(tx, resp, NULL) == 13);
    CHECK(felica_cmd_parse_rsc(resp, resp[0], codes, FELICA_CMD_SYSTEMS_MAX) == 1 && codes[0] == 0x88 && codes[1] == 0xB4);
    card.system_code[2] = 0xFE; card.system_code[3] = 0x00;       /* a second system */
    CHECK(felica_process(tx, resp, NULL) == 15);
    CHECK(felica_cmd_parse_rsc(resp, resp[0], codes, FELICA_CMD_SYSTEMS_MAX) == 2 && codes[2] == 0xFE && codes[3] == 0x00);
    CHECK(felica_cmd_parse_rsc(resp, resp[0], codes, 1) == 1);     /* at most max kept */
    CHECK(felica_cmd_parse_rsc(resp, 14, codes, 16) < 0);          /* cut short */
    resp[10] = 3;                                                     /* claims more codes than it carries */
    CHECK(felica_cmd_parse_rsc(resp, resp[0], codes, 16) < 0);

    uint16_t code = 0, end = 0;
    CHECK(felica_cmd_build_ssc(idm, 0, tx) == 12 && tx[10] == 0 && tx[11] == 0);
    CHECK(felica_process(tx, resp, NULL) == 12);
    CHECK(felica_cmd_parse_ssc(resp, resp[0], &code, &end) == FELICA_SSC_SERVICE && code == 0x0009);
    felica_cmd_build_ssc(idm, 1, tx);
    CHECK(felica_process(tx, resp, NULL) == 12);
    CHECK(felica_cmd_parse_ssc(resp, resp[0], &code, &end) == FELICA_SSC_SERVICE && code == 0x000B);
    felica_cmd_build_ssc(idm, 2, tx);
    CHECK(felica_process(tx, resp, NULL) == 12);
    CHECK(felica_cmd_parse_ssc(resp, resp[0], &code, &end) == FELICA_SSC_END);
    CHECK(felica_cmd_build_ssc(idm, 0x1234, tx) == 12 && tx[10] == 0x34 && tx[11] == 0x12);   /* little endian */
    /* an area: area code and the last service index of the area, little endian (nfcpy) */
    static const uint8_t AREA[14] = {14, 0x0B, 1, 2, 3, 4, 5, 6, 7, 8, 0x40, 0x00, 0xFF, 0x07};
    CHECK(felica_cmd_parse_ssc(AREA, 14, &code, &end) == FELICA_SSC_AREA && code == 0x0040 && end == 0x07FF);
    CHECK(felica_cmd_parse_ssc(AREA, 13, &code, &end) < 0);
    uint8_t odd[13];
    memcpy(odd, AREA, 13);
    odd[0] = 13;                                                      /* neither 2 nor 4 data bytes */
    CHECK(felica_cmd_parse_ssc(odd, 13, &code, &end) < 0);
    odd[1] = 0x07;
    odd[0] = 12;
    CHECK(felica_cmd_parse_ssc(odd, 12, &code, &end) < 0);          /* another command's response */
}

/* The reader side of the Lite-S MAC (2026-11-21, `reader fmac`): felica_cmd_mac_check() against the vectors (nfcpy's
 * conventions, made-up keys), one wrong bit, a wrong key, the block limits. */
static void test_felica_cmd_mac(void)
{
    uint8_t blocks[16 * FELICA_CMD_MAC_BLOCKS];
    for (size_t v = 0; v < sizeof(vec_mac) / sizeof(vec_mac[0]); v++) {
        /* read 82, 81: MAC */
        static const uint8_t n_id[2] = {FELICA_BLK_ID, FELICA_BLK_MAC};
        memset(blocks, 0, sizeof(blocks));
        memcpy(blocks, vec_id_block, 16);
        memcpy(blocks + 16, vec_mac[v].mac_id, 8);
        CHECK(felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_id, 2, blocks));
        blocks[3] ^= 0x01;                                            /* one bit of the data */
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_id, 2, blocks));
        blocks[3] ^= 0x01;
        blocks[16 + 7] ^= 0x80;                                       /* one bit of the MAC */
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_id, 2, blocks));
        blocks[16 + 7] ^= 0x80;
        CHECK(!felica_cmd_mac_check(vec_mac[(v + 1) % 3].ck, vec_mac[v].rc, n_id, 2, blocks));   /* another key */
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[(v + 1) % 3].rc, n_id, 2, blocks));   /* another RC */
        /* read 82, 91: MAC_A */
        static const uint8_t n_ida[2] = {FELICA_BLK_ID, FELICA_BLK_MAC_A};
        memcpy(blocks + 16, vec_mac[v].maca_id, 8);
        CHECK(felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_ida, 2, blocks));
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_id, 2, blocks));     /* the MAC_A is not the MAC */
        /* read 82, 86, 90, 91: an Amusement IC reader's MAC_A */
        static const uint8_t n_aic[4] = {FELICA_BLK_ID, FELICA_BLK_CKV, FELICA_BLK_WCNT, FELICA_BLK_MAC_A};
        memcpy(blocks, vec_id_block, 16);
        memcpy(blocks + 16, vec_ckv_block, 16);
        memcpy(blocks + 32, vec_wcnt_block, 16);
        memset(blocks + 48, 0, 16);
        memcpy(blocks + 48, vec_mac[v].maca_aic, 8);
        CHECK(felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_aic, 4, blocks));
        /* read 00, 01, 02, 81 */
        static const uint8_t n_u3[4] = {0, 1, 2, FELICA_BLK_MAC};
        memcpy(blocks, vec_user, 16);
        memcpy(blocks + 16, vec_id_block, 16);
        memcpy(blocks + 32, vec_state, 16);
        memset(blocks + 48, 0, 16);
        memcpy(blocks + 48, vec_mac[v].mac_user3, 8);
        CHECK(felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_u3, 4, blocks));
        /* the limits: no data block, more than a Lite-S takes, a last block that is no MAC */
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_u3 + 3, 1, blocks + 48));
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_u3, 3, blocks));
        CHECK(!felica_cmd_mac_check(vec_mac[v].ck, vec_mac[v].rc, n_u3, 5, blocks));
    }
}


/* Builders: exact frames; tsn lands in the time slot byte and is clamped to 15. */
static void test_felica_cmd_frames(void)
{
    uint8_t tx[FELICA_CMD_FRAME_MAX];
    static const uint8_t poll0[6] = {6, 0x00, 0xFF, 0xFF, 0x00, 0x00};
    CHECK(felica_cmd_build_poll(0xFF, 0xFF, 0x00, 0, tx) == 6 && !memcmp(tx, poll0, 6));
    static const uint8_t poll15[6] = {6, 0x00, 0x88, 0xB4, 0x01, 0x0F};
    CHECK(felica_cmd_build_poll(0x88, 0xB4, 0x01, 15, tx) == 6 && !memcmp(tx, poll15, 6));
    CHECK(felica_cmd_build_poll(0x88, 0xB4, 0x01, 200, tx) == 6 && tx[5] == 15);
    CHECK(felica_poll_tsn(tx) == 15);
    CHECK(felica_cmd_build_poll(0x00, 0x03, 0x02, 3, tx) == 6 && tx[5] == 3 && tx[4] == 2 && felica_poll_tsn(tx) == 3);

    /* a Polling with tsn is answered by the card (slot choice is the transport's) */
    reset_card();
    felica_cmd_build_poll(0xFF, 0xFF, 0x00, 7, tx);
    CHECK(felica_process(tx, resp, NULL) == 18);

    uint8_t idm[8] = {1, 2, 3, 4, 5, 6, 7, 8}, blk[3] = {0, 1, 2};
    CHECK(felica_cmd_build_read(idm, 0x000B, blk, 0, tx) < 0 && felica_cmd_build_read(idm, 0x000B, blk, 13, tx) < 0);
    CHECK(felica_cmd_build_read(idm, 0x000B, blk, 3, tx) == 14 + 6 && tx[0] == 20 && tx[1] == 0x06 &&
          tx[10] == 1 && tx[11] == 0x0B && tx[12] == 0x00 && tx[13] == 3 && tx[14] == 0x80 && tx[19] == 2);
}


int main(void)
{
    test_felica_cmd();
    test_felica_cmd_frames();
    test_felica_cmd_discovery();
    test_felica_cmd_mac();
    printf("test_felica_cmd: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
