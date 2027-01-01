// SPDX-License-Identifier: MIT
/* FeliCa reader transactions (src/felica/felica_pcd.c) over a loopback transport: felica_pcd -> felica_process()
 * directly, the slot assignment of a real air interface simulated (each simulated card picks a slot 0..tsn; two in one
 * slot give a damaged frame). Checks the request the layer hands to the transport (RX window from the PMm / slot
 * rules of docs/m2c-felica-design.md §2.2), the results and the error paths. The full air path through the real
 * codecs is airfelica (S4). All times are in 1/fc, so the test is ratio independent (run.sh runs it at both anyway). */
#include <stdio.h>
#include <string.h>

#include "felica_card.h"
#include "felica_pcd.h"

/* the transport-owned Polling scratch (felica_pcd_t.poll_resp, M3 §3.5) */
static felica_pcd_resp_t g_poll_scratch[FELICA_PCD_MAX_SLOTS];
static int failures, checks;
#define CHECK(c)                                                                     \
    do {                                                                             \
        checks++;                                                                    \
        if (!(c)) {                                                                  \
            failures++;                                                              \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c);    \
        }                                                                            \
    } while (0)

enum { M_NORMAL, M_NORESP, M_CRCERR, M_OTHER_IDM, M_WRONG_CODE, M_SHORT, M_HW_ERR, M_NO_FRAME };

typedef struct {
    felica_card_t cards[4];
    uint8_t       slot[4];       /* each card's Polling slot */
    int           ncards;
    int           mode;
    int           crc_slot;      /* Polling: this slot's frame arrives with a CRC error (-1: none) */
    /* the last request */
    felica_pcd_req_t rq;
    uint8_t       cmd[FELICA_PKT_MAX];
    int           calls;
} loop_t;

static rf_status_t loop_xfer(void *ctx, const felica_pcd_req_t *rq, felica_pcd_resp_t *resp, uint32_t max, uint32_t *n)
{
    loop_t *l = ctx;
    l->calls++;
    l->rq = *rq;
    memcpy(l->cmd, rq->pkt, rq->pkt[0]);
    l->rq.pkt = l->cmd;
    *n = 0;
    if (l->mode == M_HW_ERR)
        return RF_FIELD_OFF;
    if (l->mode == M_NORESP)
        return RF_NORESP;
    if (l->mode == M_NO_FRAME)
        return RF_OK;                   /* claims success, delivers nothing */
    uint8_t tsn = rq->pkt[1] == 0x00 ? rq->pkt[5] : 0;
    if (rq->polling) {
        for (int s = 0; s < 16 && *n < max; s++) {
            int in_slot = 0;
            uint8_t buf[FELICA_RESP_MAX];
            uint8_t len = 0;
            for (int i = 0; i < l->ncards; i++) {
                if (l->slot[i] != s || s > tsn)
                    continue;
                felica_init(&l->cards[i]);
                uint8_t r = felica_process(rq->pkt, buf, NULL);
                if (r) { in_slot++; len = r; }
            }
            if (!in_slot)
                continue;
            felica_pcd_resp_t *o = &resp[(*n)++];
            memset(o, 0, sizeof(*o));
            o->slot = (uint8_t)s;
            if (in_slot > 1) {
                o->st = RF_FRAMEERR;            /* two cards on the air at once */
            } else if (s == l->crc_slot) {
                o->st = RF_CRCERR;
            } else {
                o->st = RF_OK;
                o->len = len;
                memcpy(o->pkt, buf, len);
            }
        }
        return *n ? RF_OK : RF_NORESP;
    }
    for (int i = 0; i < l->ncards; i++) {
        uint8_t buf[FELICA_RESP_MAX];
        felica_init(&l->cards[i]);
        uint8_t r = felica_process(rq->pkt, buf, NULL);
        if (!r)
            continue;
        felica_pcd_resp_t *o = &resp[0];
        memset(o, 0, sizeof(*o));
        o->st = RF_OK;
        o->len = r;
        memcpy(o->pkt, buf, r);
        switch (l->mode) {
        case M_CRCERR: o->st = RF_CRCERR; break;
        case M_OTHER_IDM: o->pkt[5] ^= 0x01; break;
        case M_WRONG_CODE: o->pkt[1] ^= 0x10; break;
        case M_SHORT: o->len = (uint16_t)(r - 1); break;   /* LEN claims more than arrived */
        default: break;
        }
        *n = 1;
        return RF_OK;
    }
    return RF_NORESP;
}

static void setup(loop_t *l, int ncards)
{
    memset(l, 0, sizeof(*l));
    l->crc_slot = -1;
    l->ncards = ncards;
    for (int i = 0; i < ncards; i++) {
        uint8_t uid[8] = {0x01, 0x2E, (uint8_t)(0x10 + i), 3, 4, 5, 6, (uint8_t)(7 + i)};
        felica_defaults(&l->cards[i], uid);
        l->cards[i].flags &= (uint8_t)~FELICA_IMG_PROTECT;
        for (int b = 0; b < 4; b++)
            memset(l->cards[i].block[b], 0x10 * (i + 1) + b, 16);
        l->slot[i] = (uint8_t)i;
    }
}

static void test_timeout(void)
{
    /* Lite-S PMm 00F1 00 00 00 01 43 00: read (2+n)T, write (4+n)*4T, RSC 2T */
    CHECK(felica_pmm_timeout_nfc(0x01, 1) == 3u * FELICA_PMM_T_NFC);
    CHECK(felica_pmm_timeout_nfc(0x01, 4) == 6u * FELICA_PMM_T_NFC);
    CHECK(felica_pmm_timeout_nfc(0x43, 1) == 5u * 4u * FELICA_PMM_T_NFC);
    CHECK(felica_pmm_timeout_nfc(0x00, 1) == 2u * FELICA_PMM_T_NFC);
    CHECK(felica_pmm_timeout_nfc(0x09, 2) == FELICA_PMM_T_NFC * (2u * 2u + 2u));             /* B=1 A=1 */
    CHECK(felica_pmm_timeout_nfc(0x0A, 3) == FELICA_PMM_T_NFC * (2u * 3u + 3u));             /* B=1 A=2 */
    CHECK(felica_pmm_timeout_nfc(0xFF, 1) == FELICA_PMM_T_NFC * 16u * 64u);                  /* E=3 B=7 A=7 */
    CHECK(felica_pmm_timeout_nfc(0x80, 5) == FELICA_PMM_T_NFC * 6u * 16u);                   /* E=2: *16 */
}

static void test_poll(void)
{
    loop_t l;
    felica_pcd_t p = { loop_xfer, &l, g_poll_scratch };
    felica_card_info_t ci[4];
    uint32_t n, coll;

    /* one card, request code 0 / 1 / 2, tsn 0 */
    setup(&l, 1);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_OK && n == 1 && coll == 0);
    CHECK(!memcmp(ci[0].idm, l.cards[0].idm, 8) && !memcmp(ci[0].pmm, l.cards[0].pmm, 8) && ci[0].slot == 0 &&
          !ci[0].has_sc);
    CHECK(l.rq.polling == 1 && l.rq.pkt[0] == 6 && l.rq.pkt[1] == 0x00 && l.rq.pkt[2] == 0xFF && l.rq.pkt[3] == 0xFF &&
          l.rq.pkt[4] == 0 && l.rq.pkt[5] == 0);
    CHECK(l.rq.rx_open_nfc == FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC);
    CHECK(l.rq.rx_window_nfc == FELICA_RD_EARLY_NFC + FELICA_SLOT_NFC + FELICA_RD_TAIL_NFC);
    CHECK(felica_pcd_poll(&p, 0x88B4, 1, 0, ci, 4, &n, &coll) == RF_OK && n == 1 && ci[0].has_sc && ci[0].sc[0] == 0x88 &&
          ci[0].sc[1] == 0xB4 && l.rq.pkt[2] == 0x88 && l.rq.pkt[3] == 0xB4 && l.rq.pkt[4] == 1);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 2, 0, ci, 4, &n, &coll) == RF_OK && n == 1 && !ci[0].has_sc);   /* rc 2: no system code */
    /* a system code the card does not list: it stays silent */
    CHECK(felica_pcd_poll(&p, 0x12FC, 0, 0, ci, 4, &n, &coll) == RF_NORESP && n == 0 && coll == 0);

    /* the window grows with tsn; the last slot is received whole */
    for (uint8_t t = 0; t < 16; t++) {
        CHECK(felica_pcd_poll(&p, 0xFFFF, 0, t, ci, 4, &n, &coll) == RF_OK);
        CHECK(l.rq.pkt[5] == t && l.rq.rx_window_nfc == FELICA_RD_EARLY_NFC + FELICA_SLOT_NFC * (t + 1u) + FELICA_RD_TAIL_NFC);
        CHECK(l.rq.rx_open_nfc + l.rq.rx_window_nfc == FELICA_SLOT0_NFC + FELICA_SLOT_NFC * (t + 1u) + FELICA_RD_TAIL_NFC);
    }

    /* three cards in distinct slots (0, 2, 5) at tsn 7 */
    setup(&l, 3);
    l.slot[0] = 5; l.slot[1] = 0; l.slot[2] = 2;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 7, ci, 4, &n, &coll) == RF_OK && n == 3 && coll == 0);
    CHECK(ci[0].slot == 0 && !memcmp(ci[0].idm, l.cards[1].idm, 8));
    CHECK(ci[1].slot == 2 && !memcmp(ci[1].idm, l.cards[2].idm, 8));
    CHECK(ci[2].slot == 5 && !memcmp(ci[2].idm, l.cards[0].idm, 8));
    /* max 2: the first two, no error */
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 7, ci, 2, &n, &coll) == RF_OK && n == 2 && ci[1].slot == 2);
    /* a card whose slot is beyond tsn does not answer */
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 1, ci, 4, &n, &coll) == RF_OK && n == 1 && ci[0].slot == 0);

    /* collision: two cards in slot 1, a third alone in slot 3 */
    setup(&l, 3);
    l.slot[0] = 1; l.slot[1] = 1; l.slot[2] = 3;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 3, ci, 4, &n, &coll) == RF_OK && n == 1 && coll == 1 && ci[0].slot == 3);
    /* only a collision: no card, but the damaged slot is counted */
    setup(&l, 2);
    l.slot[0] = l.slot[1] = 0;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_NORESP && n == 0 && coll == 1);
    /* a CRC error in one slot */
    setup(&l, 2);
    l.slot[0] = 0; l.slot[1] = 4; l.crc_slot = 0;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 4, ci, 4, &n, &coll) == RF_OK && n == 1 && coll == 1 && ci[0].slot == 4);

    /* no cards, transport errors, bad arguments */
    setup(&l, 0);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_NORESP && n == 0 && coll == 0);
    setup(&l, 1);
    l.mode = M_HW_ERR;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_FIELD_OFF && n == 0);
    l.mode = M_NORESP;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_NORESP);
    l.mode = M_NO_FRAME;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_NORESP && n == 0);
    l.mode = M_NORMAL;
    l.calls = 0;
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 16, ci, 4, &n, &coll) == RF_PARAM);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 3, 0, ci, 4, &n, &coll) == RF_PARAM);
    CHECK(felica_pcd_poll(NULL, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_PARAM);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, NULL, 4, &n, &coll) == RF_PARAM);
    CHECK(l.calls == 0);                         /* nothing was sent for a bad argument */
    felica_pcd_t none = { NULL, NULL, g_poll_scratch };
    CHECK(felica_pcd_poll(&none, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_PARAM);
    /* M3 §3.5: the Polling scratch is the transport's; none -> RF_PARAM, nothing sent */
    felica_pcd_t noscratch = { loop_xfer, &l, NULL };
    CHECK(felica_pcd_poll(&noscratch, 0xFFFF, 0, 0, ci, 4, &n, &coll) == RF_PARAM && l.calls == 0);
}

static void test_read_write(void)
{
    loop_t l;
    felica_pcd_t p = { loop_xfer, &l, g_poll_scratch };
    felica_card_info_t ci[2];
    uint32_t n, coll;
    uint8_t out[16 * 12], sf1 = 0xEE, sf2 = 0xEE;

    setup(&l, 1);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 2, &n, &coll) == RF_OK);
    const felica_card_info_t *c = &ci[0];

    /* read two blocks: request and RX window (PMm[5] = 01: (2+n)T), data back */
    uint8_t b01[2] = {0, 1};
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 2, out, &sf1, &sf2) == RF_OK && sf1 == 0 && sf2 == 0);
    CHECK(!memcmp(out, l.cards[0].block[0], 16) && !memcmp(out + 16, l.cards[0].block[1], 16));
    CHECK(!l.rq.polling && l.rq.rx_open_nfc == FELICA_RD_MIN_TURN_NFC);
    CHECK(l.rq.rx_window_nfc == 4u * FELICA_PMM_T_NFC + FELICA_PCD_MAX_FRAME_NFC);
    CHECK(l.rq.pkt[1] == 0x06 && !memcmp(l.rq.pkt + 2, c->idm, 8) && l.rq.pkt[13] == 2);
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, NULL, NULL) == RF_OK);                 /* NULL flags ok */
    CHECK(l.rq.rx_window_nfc == 3u * FELICA_PMM_T_NFC + FELICA_PCD_MAX_FRAME_NFC);
    /* twelve blocks (the emulator's limit) */
    uint8_t twelve[12] = {0};
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, twelve, 12, out, &sf1, &sf2) == RF_OK && !memcmp(out + 16 * 11, l.cards[0].block[0], 16));

    /* the PMm of the polled card decides the window: another read PMm */
    felica_card_info_t other = *c;
    other.pmm[5] = 0x4A;                                  /* E=1 B=1 A=2 */
    CHECK(felica_pcd_read(&p, &other, FELICA_SVC_RO, b01, 2, out, &sf1, &sf2) == RF_OK);
    CHECK(l.rq.rx_window_nfc == felica_pmm_timeout_nfc(0x4A, 2) + FELICA_PCD_MAX_FRAME_NFC &&
          felica_pmm_timeout_nfc(0x4A, 2) == FELICA_PMM_T_NFC * (2u * 2u + 3u) * 4u);

    /* unknown service: the card answers with an error status; no block data */
    sf1 = sf2 = 0;
    CHECK(felica_pcd_read(&p, c, 0x1234, b01, 1, out, &sf1, &sf2) == RF_NAK && sf1 == 0xFF && sf2 == 0xA6);
    /* invalid block number */
    uint8_t bad = 0x8A;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, &bad, 1, out, &sf1, &sf2) == RF_NAK && sf1 == 0xFF && sf2 == 0xA8);

    /* write (PMm[6] = 43: (4+n)*4T), then read it back */
    uint8_t wd[16];
    for (int i = 0; i < 16; i++) wd[i] = (uint8_t)(0xA0 + i);
    CHECK(felica_pcd_write(&p, c, FELICA_SVC_RW, 5, wd, &sf1, &sf2) == RF_OK && sf1 == 0 && sf2 == 0);
    CHECK(l.rq.rx_open_nfc == FELICA_RD_MIN_TURN_NFC && l.rq.rx_window_nfc == 20u * FELICA_PMM_T_NFC + FELICA_PCD_MAX_FRAME_NFC);
    CHECK(l.rq.pkt[1] == 0x08 && l.rq.pkt[0] == 32 && !memcmp(l.rq.pkt + 16, wd, 16));
    uint8_t b5 = 5;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, &b5, 1, out, &sf1, &sf2) == RF_OK && !memcmp(out, wd, 16));
    CHECK(!memcmp(l.cards[0].block[5], wd, 16));
    /* a write the card refuses (system block 0x8F is no block) */
    CHECK(felica_pcd_write(&p, c, FELICA_SVC_RW, 0x8F, wd, &sf1, &sf2) == RF_NAK && sf1 == 0xFF && sf2 == 0xA8);

    /* error paths: nothing, CRC error, another card's IDm, wrong response code, truncated frame, transport error */
    l.mode = M_NORESP;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_NORESP);
    CHECK(felica_pcd_write(&p, c, FELICA_SVC_RW, 5, wd, &sf1, &sf2) == RF_NORESP);
    l.mode = M_NO_FRAME;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_NORESP);
    l.mode = M_CRCERR;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_CRCERR);
    CHECK(felica_pcd_write(&p, c, FELICA_SVC_RW, 5, wd, &sf1, &sf2) == RF_CRCERR);
    l.mode = M_OTHER_IDM;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_COLLISION);
    l.mode = M_WRONG_CODE;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_FRAMEERR);
    CHECK(felica_pcd_write(&p, c, FELICA_SVC_RW, 5, wd, &sf1, &sf2) == RF_FRAMEERR);
    l.mode = M_SHORT;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_FRAMEERR);
    l.mode = M_HW_ERR;
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_FIELD_OFF);
    l.mode = M_NORMAL;
    /* the card at another IDm (it is gone): silence */
    felica_card_info_t gone = *c;
    gone.idm[7] ^= 0x40;
    CHECK(felica_pcd_read(&p, &gone, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_NORESP);

    /* arguments */
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 0, out, &sf1, &sf2) == RF_PARAM);
    CHECK(felica_pcd_read(&p, c, FELICA_SVC_RO, b01, 13, out, &sf1, &sf2) == RF_PARAM);
    CHECK(felica_pcd_read(&p, NULL, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_PARAM);
    CHECK(felica_pcd_read(NULL, c, FELICA_SVC_RO, b01, 1, out, &sf1, &sf2) == RF_PARAM);
    CHECK(felica_pcd_write(&p, c, FELICA_SVC_RW, 5, NULL, &sf1, &sf2) == RF_PARAM);
}

static void test_rsc(void)
{
    loop_t l;
    felica_pcd_t p = { loop_xfer, &l, g_poll_scratch };
    felica_card_info_t ci[2];
    uint32_t n, coll, ncodes;
    uint8_t codes[2 * FELICA_CMD_SYSTEMS_MAX];

    setup(&l, 1);
    CHECK(felica_pcd_poll(&p, 0xFFFF, 0, 0, ci, 2, &n, &coll) == RF_OK);
    CHECK(felica_pcd_rsc(&p, &ci[0], codes, FELICA_CMD_SYSTEMS_MAX, &ncodes) == RF_OK && ncodes == 1 && codes[0] == 0x88 &&
          codes[1] == 0xB4);
    CHECK(l.rq.rx_window_nfc == 2u * FELICA_PMM_T_NFC + FELICA_PCD_MAX_FRAME_NFC &&   /* PMm[2] = 00: 2T */
          l.rq.rx_open_nfc == FELICA_RD_MIN_TURN_NFC && !l.rq.polling && l.rq.pkt[1] == 0x0C);
    l.cards[0].system_code[2] = 0x12;
    l.cards[0].system_code[3] = 0xFC;
    CHECK(felica_pcd_rsc(&p, &ci[0], codes, FELICA_CMD_SYSTEMS_MAX, &ncodes) == RF_OK && ncodes == 2 && codes[2] == 0x12 &&
          codes[3] == 0xFC);
    CHECK(felica_pcd_rsc(&p, &ci[0], codes, 1, &ncodes) == RF_OK && ncodes == 1);                /* at most max */
    l.mode = M_WRONG_CODE;
    CHECK(felica_pcd_rsc(&p, &ci[0], codes, 16, &ncodes) == RF_FRAMEERR && ncodes == 0);
    l.mode = M_NORESP;
    CHECK(felica_pcd_rsc(&p, &ci[0], codes, 16, &ncodes) == RF_NORESP);
    l.mode = M_NORMAL;
    CHECK(felica_pcd_rsc(&p, &ci[0], codes, 16, NULL) == RF_PARAM);
    CHECK(felica_pcd_rsc(&p, &ci[0], NULL, 16, &ncodes) == RF_PARAM);
}

/* A reader session end to end against one card with the NDEF system: poll for 12FC, then read the attribute block. */
static void test_session(void)
{
    loop_t l;
    felica_pcd_t p = { loop_xfer, &l, g_poll_scratch };
    felica_card_info_t ci[1];
    uint32_t n, coll;
    uint8_t out[16], blk = 0;
    setup(&l, 1);
    l.cards[0].system_code[0] = 0x12;
    l.cards[0].system_code[1] = 0xFC;
    l.cards[0].system_code[2] = 0;
    l.cards[0].system_code[3] = 0;
    memset(l.cards[0].block[0], 0x5A, 16);
    CHECK(felica_pcd_poll(&p, 0x12FC, 1, 3, ci, 1, &n, &coll) == RF_OK && n == 1 && ci[0].has_sc && ci[0].sc[0] == 0x12 &&
          ci[0].sc[1] == 0xFC);
    CHECK(felica_pcd_read(&p, &ci[0], FELICA_SVC_RO, &blk, 1, out, NULL, NULL) == RF_OK && out[0] == 0x5A && out[15] == 0x5A);
}

int main(void)
{
    test_timeout();
    test_poll();
    test_read_write();
    test_rsc();
    test_session();
    printf("test_felica_pcd: %d checks, %d failed\n", checks, failures);
    return failures != 0;
}
