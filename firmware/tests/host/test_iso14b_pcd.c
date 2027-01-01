// SPDX-License-Identifier: MIT
/* Host tests for src/iso14b/iso14b_pcd.c (docs/m2c-iso14b-design.md §9.4, §13) over a fake-card transport built from
 * iso14b_picc instances: 1/2/3 cards over 1..16 slots with collision detection, ATTRIB, the raw CHINA_II UID command,
 * HLTB, the requests the layer hands to the transport (CRC, waits), and the error paths.
 * S4 (§13): the same layer over the PHY-level virtual air (air14b: the real reader TX encoder, tag env
 * meter model, streaming tag decoder, PICC, chip encoder, reader env meter model and BPSK decoder, with
 * the engine's TR0 rule and the binding's window rule), 1..3 cards in distinct slots, a collision slot,
 * a damaged answer, ATTRIB + the CHINA_II UID command, HLTB / REQB / WUPB, under several comparator
 * models; every transfer's answer timing is checked (TR0 >= TR0min + 128/fc, the ATQB before
 * (4096 - 64)/fc, inside the capture window). run.sh builds it at both clock ratios. */
#include <stdio.h>
#include <string.h>

#include "air14b.h"
#include "iso14b_china2.h"
#include "iso14b_pcd.h"
#include "iso14b_reader_rf.h"
#include "iso14b_tag_engine.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

enum { M_NORMAL, M_NORESP, M_BADCRC, M_HWERR, M_SHORT, M_LONG, M_BAD_ATQB, M_COLL_FRAMEERR, M_COLL_COLLISION, M_OVERSIZE, M_ST_OVERFLOW, M_EMPTY };

#define MAXC 4
typedef struct {
    iso14b_card_t card[MAXC];
    iso14b_picc_t picc[MAXC];
    int n;
    int mode;
    /* last request */
    uint8_t  last[ISO14B_FRAME_MAX];
    uint32_t last_n, last_wait;
    int calls;
    uint32_t last_rx_max;
    int collisions_seen;
    uint8_t force[40]; uint32_t force_n;   /* M_LONG / M_BAD_ATQB: frame to return */
} fake_t;

static rf_status_t fake_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc,
                             uint8_t *rx, uint32_t rx_max, uint32_t *rx_len)
{
    fake_t *f = ctx;
    f->calls++;
    f->last_n = n;
    f->last_wait = wait_nfc;
    f->last_rx_max = rx_max;
    memcpy(f->last, wire, n);
    *rx_len = 0;
    if (f->mode == M_HWERR)
        return RF_FIELD_OFF;
    if (f->mode == M_NORESP)
        return RF_NORESP;
    if (f->mode == M_OVERSIZE) { *rx_len = rx_max + 1u; return RF_OK; }   /* transport lies about the length */
    if (f->mode == M_ST_OVERFLOW) return RF_OVERFLOW;
    if (f->mode == M_EMPTY) return RF_OK;                                  /* RF_OK with 0 bytes */
    if (f->mode == M_SHORT) { rx[0] = 0; rx[1] = 0; *rx_len = 2; return RF_OK; }
    if (f->mode == M_LONG || f->mode == M_BAD_ATQB) {
        memcpy(rx, f->force, f->force_n);
        *rx_len = f->force_n;
        return RF_OK;
    }
    if (!iso14b_crc_ok(wire, n))
        return RF_NORESP;   /* the engine drops frames with a bad CRC */
    int nans = 0, who = -1;
    iso14b_ans_t ans[MAXC];
    for (int i = 0; i < f->n; i++) {
        iso14b_picc_prepare(&f->picc[i], wire, n - 2, &ans[i]);
        if (ans[i].kind != ISO14B_ANS_NONE) {
            nans++;
            who = i;
        }
    }
    for (int i = 0; i < f->n; i++)
        iso14b_picc_commit(&f->picc[i], &ans[i], ans[i].kind != ISO14B_ANS_NONE);
    if (nans == 0)
        return RF_NORESP;
    if (nans > 1) {
        f->collisions_seen++;
        if (f->mode == M_COLL_COLLISION)
            return RF_COLLISION;
        if (f->mode == M_COLL_FRAMEERR)
            return RF_FRAMEERR;
        /* the superposition of two frames: garbage with a bad CRC */
        for (uint32_t i = 0; i < 14; i++)
            rx[i] = (uint8_t)(ans[0].buf[i] ^ ans[who].buf[i] ^ 0x5A);
        *rx_len = 14;
        return RF_OK;
    }
    if (ans[who].len + 2u > rx_max)
        return RF_OVERFLOW;
    memcpy(rx, ans[who].buf, ans[who].len);
    iso14b_crc_append(rx, ans[who].len);
    if (f->mode == M_BADCRC)
        rx[0] ^= 0x01;
    *rx_len = ans[who].len + 2u;
    return RF_OK;
}

static uint32_t model_next(uint32_t x) { x ^= x << 13; x ^= x >> 17; x ^= x << 5; return x; }

static void setup(fake_t *f, int n, uint32_t seed0, bool china)
{
    static uint8_t uid[MAXC][8];
    memset(f, 0, sizeof *f);
    f->n = n;
    for (int i = 0; i < n; i++) {
        uint8_t pupi[4] = { (uint8_t)(0x10 + i), 0x22, 0x33, (uint8_t)(0x40 + i) };
        if (china) {
            for (int k = 0; k < 8; k++) uid[i][k] = (uint8_t)(0x30 + i * 8 + k);
            iso14b_china2_card(&f->card[i], uid[i]);
        } else {
            iso14b_generic_card(&f->card[i], pupi);
        }
        iso14b_picc_init(&f->picc[i], &f->card[i], seed0 + (uint32_t)i * 7919u);
    }
}

static iso14b_pcd_t pcd_of(fake_t *f) { iso14b_pcd_t p = { fake_xfer, f }; return p; }

/* model R of a card's first draw for N slots */
static uint32_t model_r(uint32_t seed, uint8_t n_exp) { return 1 + (model_next(seed) & ((1u << n_exp) - 1u)); }

static void test_one_card_slots(void)
{
    for (uint8_t ne = 0; ne <= 4; ne++) {
        for (uint32_t seed = 1; seed <= 64; seed++) {
            fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
            setup(&f, 1, seed, false);
            iso14b_pcd_t p = pcd_of(&f);
            rf_status_t st = iso14b_pcd_detect(&p, 0, ne, false, found, 4, &n, &coll);
            uint32_t r = model_r(seed, ne);
            CHECK(st == RF_OK && n == 1 && coll == 0);
            CHECK(found[0].slot == r);
            CHECK(!memcmp(found[0].atqb.pupi, f.card[0].pupi, 4) && found[0].atqb.fsci == 5 && found[0].atqb.fwi == 4);
            CHECK(f.calls == (int)(1u << ne));   /* every slot is run */
            CHECK(f.picc[0].state == ISO14B_ST_READY_DECL);
        }
    }
}

static void test_request_frames(void)
{
    fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
    setup(&f, 0, 1, false);
    iso14b_pcd_t p = pcd_of(&f);
    CHECK(iso14b_pcd_detect(&p, 0x00, 0, true, found, 4, &n, &coll) == RF_NORESP && n == 0 && coll == 0);
    CHECK(f.calls == 1 && f.last_n == 5 && !memcmp(f.last, "\x05\x00\x08\x39\x73", 5));
    CHECK(f.last_wait == ISO14B_WAIT_ATQB);
    CHECK(iso14b_pcd_detect(&p, 0x00, 0, false, found, 4, &n, &coll) == RF_NORESP);
    CHECK(!memcmp(f.last, "\x05\x00\x00\x71\xFF", 5));
    /* 4 slots: REQB then markers 2, 3, 4 */
    f.calls = 0;
    uint8_t seq[4][8]; int k = 0;
    (void)seq; (void)k;
    CHECK(iso14b_pcd_detect(&p, 0x12, 2, false, found, 4, &n, &coll) == RF_NORESP);
    CHECK(f.calls == 4 && f.last_n == 3 && f.last[0] == 0x35 && iso14b_crc_ok(f.last, 3));   /* marker slot 4 */
    CHECK(iso14b_pcd_detect(&p, 0x00, 4, false, found, 4, &n, &coll) == RF_NORESP);
    CHECK(f.last[0] == 0xF5 && !memcmp(f.last + 1, "\x5A\x50", 2));
    /* bad args */
    CHECK(iso14b_pcd_detect(&p, 0, 5, false, found, 4, &n, &coll) == RF_PARAM);
    CHECK(iso14b_pcd_detect(NULL, 0, 0, false, found, 4, &n, &coll) == RF_PARAM);
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, NULL, 4, &n, &coll) == RF_PARAM);
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, NULL, &coll) == RF_PARAM);
}

static void test_multi_cards(void)
{
    int collided_runs = 0, clean_runs = 0;
    for (int nc = 2; nc <= 3; nc++) {
        for (uint32_t seed = 1; seed <= 300; seed++) {
            fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
            setup(&f, nc, seed, false);
            f.mode = (seed & 1) ? M_NORMAL : (seed & 2) ? M_COLL_FRAMEERR : M_COLL_COLLISION;
            uint32_t r[3], cnt[17] = { 0 };
            for (int i = 0; i < nc; i++) {
                r[i] = model_r(seed + (uint32_t)i * 7919u, 4);
                cnt[r[i]]++;
            }
            int lone = 0, ncoll = 0;
            for (int s = 1; s <= 16; s++) { lone += cnt[s] == 1; ncoll += cnt[s] > 1; }
            iso14b_pcd_t p = pcd_of(&f);
            rf_status_t st = iso14b_pcd_detect(&p, 0, 4, false, found, 4, &n, &coll);
            CHECK(n == (uint32_t)lone && coll == (uint32_t)ncoll);
            CHECK(st == (lone ? RF_OK : RF_CRCERR));
            for (uint32_t i = 0; i < n; i++) {
                CHECK(cnt[found[i].slot] == 1);
                if (i) CHECK(found[i].slot > found[i - 1].slot);
            }
            if (ncoll) collided_runs++; else clean_runs++;
            /* a second WUPB round (all cards back in the game) finds the collided cards eventually */
            uint32_t seen = 0;
            for (uint32_t i = 0; i < n; i++)
                seen |= 1u << (found[i].atqb.pupi[0] - 0x10);
            for (int rnd = 0; rnd < 40 && seen != (1u << nc) - 1u; rnd++) {
                st = iso14b_pcd_detect(&p, 0, 4, true, found, 4, &n, &coll);
                for (uint32_t i = 0; i < n; i++)
                    seen |= 1u << (found[i].atqb.pupi[0] - 0x10);
            }
            CHECK(seen == (1u << nc) - 1u);
        }
    }
    CHECK(collided_runs > 10 && clean_runs > 10);

    /* max limits the output, the rest is still counted as run */
    fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
    for (uint32_t seed = 1; seed < 500; seed++) {
        setup(&f, 3, seed, false);
        uint32_t a = model_r(seed, 4), b = model_r(seed + 7919u, 4), c = model_r(seed + 2 * 7919u, 4);
        if (a == b || b == c || a == c)
            continue;
        iso14b_pcd_t p = pcd_of(&f);
        CHECK(iso14b_pcd_detect(&p, 0, 4, false, found, 2, &n, &coll) == RF_OK && n == 2 && coll == 0);
        break;
    }
    /* three cards in three distinct slots: all found, in slot order */
    for (uint32_t seed = 1; seed < 500; seed++) {
        setup(&f, 3, seed, false);
        uint32_t a = model_r(seed, 4), b = model_r(seed + 7919u, 4), c = model_r(seed + 2 * 7919u, 4);
        if (a == b || b == c || a == c)
            continue;
        iso14b_pcd_t p = pcd_of(&f);
        CHECK(iso14b_pcd_detect(&p, 0, 4, false, found, 4, &n, &coll) == RF_OK && n == 3 && coll == 0);
        CHECK(found[0].slot < found[1].slot && found[1].slot < found[2].slot);
        break;
    }
    /* collisions only: RF_CRCERR; with the card still waiting in READY_DECL */
    for (uint32_t seed = 1; seed < 5000; seed++) {
        setup(&f, 2, seed, false);
        if (model_r(seed, 0) != model_r(seed + 7919u, 0))
            continue;
        iso14b_pcd_t p = pcd_of(&f);
        CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_CRCERR && n == 0 && coll == 1);
        break;
    }
}

static void test_transport_errors(void)
{
    fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
    setup(&f, 1, 5, false);
    iso14b_pcd_t p = pcd_of(&f);
    f.mode = M_HWERR;
    CHECK(iso14b_pcd_detect(&p, 0, 4, false, found, 4, &n, &coll) == RF_FIELD_OFF && f.calls == 1);
    f.mode = M_NORESP;
    CHECK(iso14b_pcd_detect(&p, 0, 2, false, found, 4, &n, &coll) == RF_NORESP && n == 0 && coll == 0);
    f.mode = M_BADCRC;
    setup(&f, 1, 5, false);
    f.mode = M_BADCRC;
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_CRCERR && n == 0 && coll == 1);
    /* a frame that is not an ATQB (valid CRC): collision */
    f.mode = M_BAD_ATQB;
    memcpy(f.force, "\x51\x01\x02\x03\x04\x05\x06\x07\x08\x00\x50\x40", 12);
    iso14b_crc_append(f.force, 12);
    f.force_n = 14;
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_CRCERR && coll == 1);
    memcpy(f.force, "\x50\x01\x02\x03\x04\x05\x06\x07\x08\x00\x50\x40", 12);
    iso14b_crc_append(f.force, 12);
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_OK && n == 1 && found[0].slot == 1);
    /* too-short frame (2 bytes): collision, not a crash */
    f.mode = M_SHORT;
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_CRCERR && coll == 1);
}

static void test_guards(void)
{
    fake_t f; iso14b_found_t found[4]; uint32_t n, coll, rl = 7;
    uint8_t tx[4] = { 1, 2, 3, 4 }, rx[40], mc;
    setup(&f, 1, 9, false);
    iso14b_pcd_t p = pcd_of(&f);
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_OK && n == 1);
    iso14b_atqb_t a = found[0].atqb;

    /* length wrap: huge n must be rejected before any copy or transport call */
    f.calls = 0;
    CHECK(iso14b_pcd_raw(&p, &a, tx, UINT32_MAX, rx, sizeof rx, &rl) == RF_PARAM && rl == 0);
    CHECK(iso14b_pcd_raw(&p, &a, tx, UINT32_MAX - 1u, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso14b_pcd_raw(&p, &a, tx, ISO14B_FRAME_MAX - 1u, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(f.calls == 0);

    /* transport length beyond the buffer given: RF_OVERFLOW (collision in detect) */
    f.mode = M_OVERSIZE;
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_OVERFLOW);
    CHECK(iso14b_pcd_hltb(&p, &a) == RF_OVERFLOW);
    CHECK(iso14b_pcd_raw(&p, &a, tx, 4, rx, sizeof rx, &rl) == RF_OVERFLOW);
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_CRCERR && n == 0 && coll == 1);

    /* RF_OVERFLOW status from the transport: collision in detect */
    f.mode = M_ST_OVERFLOW;
    CHECK(iso14b_pcd_detect(&p, 0, 1, false, found, 4, &n, &coll) == RF_CRCERR && n == 0 && coll == 2);

    /* RF_OK with 0 bytes is an empty slot, not a collision */
    f.mode = M_EMPTY;
    CHECK(iso14b_pcd_detect(&p, 0, 1, false, found, 4, &n, &coll) == RF_NORESP && n == 0 && coll == 0);
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_NORESP);
}

static void test_attrib_hltb_raw(void)
{
    const uint8_t uid[8] = { 0x30, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37 };
    fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
    setup(&f, 1, 9, true);
    iso14b_pcd_t p = pcd_of(&f);
    CHECK(iso14b_pcd_detect(&p, 0, 0, true, found, 4, &n, &coll) == RF_OK && n == 1);
    iso14b_atqb_t *a = &found[0].atqb;
    CHECK(!memcmp(a->pupi, "\0\0\0\0", 4) && !memcmp(a->app, "\xD1\x03\x86\x0C", 4));
    CHECK(a->fsci == 8 && a->fwi == 8 && a->proto_type == 0 && a->fo == 0);

    uint8_t mc = 0xFF;
    f.calls = 0;
    /* a card without CID support: the reader sends CID 0 whatever is asked */
    CHECK(iso14b_pcd_attrib(&p, a, 7, &mc) == RF_OK && mc == 0);
    CHECK(f.calls == 1 && f.last_n == 11 && f.last[0] == 0x1D && !memcmp(f.last + 1, a->pupi, 4));
    CHECK(f.last[5] == 0x00 && f.last[6] == 0x02 && f.last[7] == 0x00 && f.last[8] == 0x00 && iso14b_crc_ok(f.last, 11));
    CHECK(f.last_wait == (4096u << 8));
    CHECK(f.picc[0].state == ISO14B_ST_ACTIVE);

    /* raw UID command */
    uint8_t rx[32]; uint32_t rl = 0;
    CHECK(iso14b_pcd_raw(&p, a, (const uint8_t *)"\x00\x36\x00\x00\x08", 5, rx, sizeof rx, &rl) == RF_OK);
    CHECK(rl == 10 && !memcmp(rx, uid, 8) && rx[8] == 0x90 && rx[9] == 0x00);
    CHECK(f.last_n == 7 && !memcmp(f.last, "\x00\x36\x00\x00\x08\x57\x44", 7) && f.last_wait == (4096u << 8));
    CHECK(f.last_rx_max == ISO14B_PCD_FSD);
    /* rx_max too small for the payload */
    CHECK(iso14b_pcd_raw(&p, a, (const uint8_t *)"\x00\x36\x00\x00\x08", 5, rx, 9, &rl) == RF_OVERFLOW);
    /* silence for an unknown command */
    CHECK(iso14b_pcd_raw(&p, a, (const uint8_t *)"\x00\xA4\x00\x00\x00", 5, rx, sizeof rx, &rl) == RF_NORESP && rl == 0);
    /* args */
    CHECK(iso14b_pcd_raw(&p, a, NULL, 5, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso14b_pcd_raw(&p, a, rx, 0, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso14b_pcd_raw(&p, a, rx, 255, rx, sizeof rx, &rl) == RF_PARAM);   /* 255 + CRC > 256 */

    /* HLTB: 00, then HALT; the card stays quiet to REQB, wakes on WUPB */
    CHECK(iso14b_pcd_hltb(&p, a) == RF_OK);
    CHECK(f.last_n == 7 && f.last[0] == 0x50 && f.picc[0].state == ISO14B_ST_HALT);
    CHECK(iso14b_pcd_detect(&p, 0, 0, false, found, 4, &n, &coll) == RF_NORESP);
    CHECK(iso14b_pcd_detect(&p, 0, 0, true, found, 4, &n, &coll) == RF_OK && n == 1);
    /* HLTB of a card that never got ATTRIB (READY_DECL) works, a second one gets silence */
    CHECK(iso14b_pcd_hltb(&p, a) == RF_OK);
    CHECK(iso14b_pcd_hltb(&p, a) == RF_NORESP);
    CHECK(iso14b_pcd_attrib(&p, a, 0, &mc) == RF_NORESP);   /* HALT: ignored */

    /* CID: a card announcing CID support gets it, and the echo is checked */
    setup(&f, 1, 9, true);
    p = pcd_of(&f);
    f.card[0].proto[2] |= 0x01;   /* FO b1 */
    iso14b_pcd_detect(&p, 0, 0, true, found, 4, &n, &coll);
    CHECK(n == 1 && (found[0].atqb.fo & 1));
    CHECK(iso14b_pcd_attrib(&p, &found[0].atqb, 0x0B, &mc) == RF_OK && mc == 0x0B && f.last[8] == 0x0B);
}

static void test_attrib_errors(void)
{
    fake_t f; iso14b_found_t found[4]; uint32_t n, coll;
    setup(&f, 1, 9, false);
    iso14b_pcd_t p = pcd_of(&f);
    iso14b_pcd_detect(&p, 0, 0, true, found, 4, &n, &coll);
    iso14b_atqb_t a = found[0].atqb;
    uint8_t mc;
    f.mode = M_HWERR;
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_FIELD_OFF);
    CHECK(iso14b_pcd_hltb(&p, &a) == RF_FIELD_OFF);
    f.mode = M_BADCRC;
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_CRCERR);
    CHECK(iso14b_pcd_hltb(&p, &a) == RF_CRCERR);
    f.mode = M_SHORT;
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_FRAMEERR);
    f.mode = M_LONG;
    memcpy(f.force, "\x00\x01", 2);
    iso14b_crc_append(f.force, 2);
    f.force_n = 4;
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_FRAMEERR);   /* answer longer than 1 byte */
    CHECK(iso14b_pcd_hltb(&p, &a) == RF_FRAMEERR);
    f.force[0] = 0x03;
    iso14b_crc_append(f.force, 1);
    f.force_n = 3;
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_FRAMEERR);   /* CID mismatch */
    CHECK(iso14b_pcd_hltb(&p, &a) == RF_NAK);                  /* HLTB answer must be 00 */
    f.force[0] = 0x00;
    iso14b_crc_append(f.force, 1);
    CHECK(iso14b_pcd_attrib(&p, &a, 0, &mc) == RF_OK && mc == 0);
    CHECK(iso14b_pcd_attrib(&p, &a, 0, NULL) == RF_OK);
    CHECK(iso14b_pcd_hltb(&p, &a) == RF_OK);
    CHECK(iso14b_pcd_attrib(&p, NULL, 0, &mc) == RF_PARAM);
    CHECK(iso14b_pcd_hltb(NULL, &a) == RF_PARAM);
    /* waits follow the card's FWI (generic: 4) and FWI 15 -> 4 */
    f.mode = M_NORESP;
    iso14b_pcd_hltb(&p, &a);
    CHECK(f.last_wait == 65536u);
    a.fwi = 15;
    iso14b_pcd_hltb(&p, &a);
    CHECK(f.last_wait == 65536u);
    a.fwi = 9;
    iso14b_pcd_hltb(&p, &a);
    CHECK(f.last_wait == 4096u * 512u);
}

/* ======================= S4: virtual air (air14b) ======================= */

typedef struct {
    const char *name;
    uint8_t mode, load_on;
    int32_t skew_fc_q;      /* PICC duty skew in quarter 1/fc */
    uint32_t rd_jitter;     /* reader-side stretch boundary jitter, clk */
    uint32_t tag_jitter;    /* tag-side transition jitter, ticks */
    int32_t tag_drift;      /* ppm */
} air_model_t;

static const air_model_t AIR_MODELS[] = {
    { "dense, present = load off", SYNTH14B_DENSE, 0, 0, 0, 0, 0 },
    { "dense, present = load on", SYNTH14B_DENSE, 1, 0, 0, 0, 0 },
    { "sparse, present = load off", SYNTH14B_SPARSE, 0, 0, 0, 0, 0 },
    { "sparse, present = load on", SYNTH14B_SPARSE, 1, 0, 0, 0, 0 },
    { "dense, skew 1/fc, jitter, tag drift", SYNTH14B_DENSE, 0, 4, RF_SYS_PER_FC / 2u, 8, 300 },
};

static air14b_t g_air;
static uint32_t g_air_answers;

/* air14b + the timing checks of every transfer */
static rf_status_t air_wrap(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                            uint32_t rx_max, uint32_t *rx_len)
{
    air14b_t *a = ctx;
    const rf_status_t st = air14b_xfer(ctx, wire, n, wait_nfc, rx, rx_max, rx_len);
    CHECK(a->early == 0u && a->cut == 0u);
    CHECK(a->window_nfc >= (uint32_t)iso14b_rd_frame_nfc(ISO14B_ATQB_MAX + 2u));
    for (uint32_t i = 0; i < a->ncards; i++) {
        const air14b_card_t *c = &a->cards[i];
        if (c->rx_st == RF_OK)
            CHECK(c->rise_err >= -(int32_t)a->tag.bound_jitter && c->rise_err <= 3 + (int32_t)a->tag.bound_jitter);
        CHECK(!c->late);
        if (!c->answered)
            continue;
        g_air_answers++;
        CHECK(c->in_window);
        /* never early: TR0 >= TR0min + 128/fc after the true rise, less the tag-side edge jitter (the
         * jittered edge is the one the tag sees); the TR0 rule exactly (+ the decoder's EOF-rise error) */
        CHECK(c->tx_ticks + a->tag.bound_jitter >= (ISO14B_TR0_MIN_NFC + 128u) * 5u);
        CHECK((int32_t)c->tx_ticks - c->rise_err == (int32_t)(ISO14B_PICC_TR0_NFC * 5u));
        if (a->last_cmd_len == 5u || a->last_cmd_len == 3u)   /* REQB/WUPB (3 + 2) or a Slot-MARKER (1 + 2) */
            CHECK(c->tx_ticks <= (ISO14B_TR0_ATQB_MAX_NFC - 64u) * 5u);
    }
    return st;
}

static void air_setup(const air_model_t *m)
{
    air14b_init(&g_air);
    g_air.rd.m.mode = m->mode;
    g_air.rd.present_load_on = m->load_on;
    g_air.rd.skew_cyc = m->skew_fc_q * (int32_t)RF_SYS_PER_FC / 4;
    g_air.rd.bound_jitter = m->rd_jitter;
    g_air.rd.m.seed = 99u;
    g_air.tag.bound_jitter = m->tag_jitter;
    g_air.tag.drift_ppm = m->tag_drift;
    g_air.tag.m.seed = 17u;
}

static void generic_pupi(iso14b_card_t *c, uint8_t k)
{
    const uint8_t pupi[4] = { (uint8_t)(0xA0 + k), 0x11, (uint8_t)(0x22 * k), 0x5A };
    iso14b_generic_card(c, pupi);
}

static void test_air_detect(void)
{
    static const uint8_t SLOTS[3][3] = { { 1, 0, 0 }, { 2, 4, 0 }, { 1, 3, 4 } };
    for (size_t mi = 0; mi < sizeof AIR_MODELS / sizeof AIR_MODELS[0]; mi++) {
        for (uint32_t nc = 1; nc <= 3; nc++) {
            air_setup(&AIR_MODELS[mi]);
            for (uint32_t i = 0; i < nc; i++) {
                iso14b_card_t c;
                generic_pupi(&c, (uint8_t)i);
                const uint32_t seed = air14b_seed_for_slot(&c, 2, SLOTS[nc - 1][i], 1000u * (i + 1u));
                CHECK(seed != 0u);
                CHECK(air14b_add_card(&g_air, &c, seed) == (int)i);
            }
            const iso14b_pcd_t p = { air_wrap, &g_air };
            iso14b_found_t f[4];
            uint32_t n = 0, coll = 9;
            g_air_answers = 0;
            const rf_status_t st = iso14b_pcd_detect(&p, 0x00, 2, false, f, 4, &n, &coll);
            CHECK(st == RF_OK && n == nc && coll == 0);
            if (st != RF_OK || n != nc || coll != 0)
                printf("  air detect (%s, %u cards): %s n %u coll %u\n", AIR_MODELS[mi].name, (unsigned)nc,
                       rf_status_str(st), (unsigned)n, (unsigned)coll);
            CHECK(g_air_answers == nc);
            CHECK(g_air.xfers == 4u);
            for (uint32_t i = 0; i < n && i < nc; i++) {
                CHECK(f[i].slot == SLOTS[nc - 1][i]);
                CHECK(memcmp(f[i].atqb.pupi, g_air.cards[i].card.pupi, 4) == 0);
                CHECK(f[i].atqb.fwi == 4 && f[i].atqb.fsci == 5);
                CHECK(g_air.cards[i].picc.state == ISO14B_ST_READY_DECL);
            }
        }
    }
}

static void test_air_collision(void)
{
    for (size_t mi = 0; mi < sizeof AIR_MODELS / sizeof AIR_MODELS[0]; mi++) {
        /* two cards in slot 2 (same instant: their chips OR on the air), one in slot 4 */
        air_setup(&AIR_MODELS[mi]);
        static const uint8_t slot[3] = { 2, 2, 4 };
        for (uint32_t i = 0; i < 3; i++) {
            iso14b_card_t c;
            generic_pupi(&c, (uint8_t)(i + 3u));
            CHECK(air14b_add_card(&g_air, &c, air14b_seed_for_slot(&c, 2, slot[i], 5000u * (i + 1u))) == (int)i);
        }
        const iso14b_pcd_t p = { air_wrap, &g_air };
        iso14b_found_t f[4];
        uint32_t n = 0, coll = 0;
        rf_status_t st = iso14b_pcd_detect(&p, 0x00, 2, true, f, 4, &n, &coll);
        CHECK(st == RF_OK && n == 1 && coll == 1);
        CHECK(n < 1 || (f[0].slot == 4 && memcmp(f[0].atqb.pupi, g_air.cards[2].card.pupi, 4) == 0));

        /* only colliding cards: RF_CRCERR (collisions, no card) */
        air_setup(&AIR_MODELS[mi]);
        for (uint32_t i = 0; i < 2; i++) {
            iso14b_card_t c;
            generic_pupi(&c, (uint8_t)(i + 7u));
            CHECK(air14b_add_card(&g_air, &c, air14b_seed_for_slot(&c, 0, 1, 77u)) == (int)i);
        }
        st = iso14b_pcd_detect(&p, 0x00, 0, true, f, 4, &n, &coll);
        CHECK(st == RF_CRCERR && n == 0 && coll == 1);

        /* one card, its ATQB damaged on the air (bit 2 of the first byte phase-inverted): a collision */
        air_setup(&AIR_MODELS[mi]);
        iso14b_card_t c;
        generic_pupi(&c, 1);
        CHECK(air14b_add_card(&g_air, &c, 3u) == 0);
        g_air.corrupt_answer = ISO14B_PICC_TR1_CHIPS + ISO14B_PICC_SOF0_CHIPS + ISO14B_PICC_SOF1_CHIPS + ISO14B_CHIPS_PER_ETU * 3u + 1u;
        st = iso14b_pcd_detect(&p, 0x00, 0, true, f, 4, &n, &coll);
        CHECK(st == RF_CRCERR && n == 0 && coll == 1);
    }
}

static void test_air_china2(void)
{
    static const uint8_t uid[ISO14B_CHINA2_UID_LEN] = { 0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF };
    for (size_t mi = 0; mi < sizeof AIR_MODELS / sizeof AIR_MODELS[0]; mi++) {
        air_setup(&AIR_MODELS[mi]);
        iso14b_card_t cn, cg;
        iso14b_china2_card(&cn, uid);
        generic_pupi(&cg, 9);
        CHECK(air14b_add_card(&g_air, &cn, air14b_seed_for_slot(&cn, 2, 3, 10u)) == 0);
        CHECK(air14b_add_card(&g_air, &cg, air14b_seed_for_slot(&cg, 2, 1, 20u)) == 1);
        const iso14b_pcd_t p = { air_wrap, &g_air };
        iso14b_found_t f[4];
        uint32_t n = 0, coll = 0;
        rf_status_t st = iso14b_pcd_detect(&p, 0x00, 2, true, f, 4, &n, &coll);
        CHECK(st == RF_OK && n == 2 && coll == 0);
        const iso14b_found_t *ch = NULL;
        for (uint32_t i = 0; i < n; i++)
            if (f[i].atqb.app[0] == 0xD1)
                ch = &f[i];
        CHECK(ch != NULL && ch->slot == 3 && ch->atqb.fwi == 8 && ch->atqb.fsci == 8 && ch->atqb.proto_type == 0);
        if (!ch)
            continue;
        uint8_t mbli_cid = 0xFF;
        st = iso14b_pcd_attrib(&p, &ch->atqb, 0, &mbli_cid);
        CHECK(st == RF_OK && mbli_cid == 0x00 && g_air.cards[0].picc.state == ISO14B_ST_ACTIVE);
        CHECK(g_air.cards[1].picc.state == ISO14B_ST_READY_DECL);   /* wrong PUPI: ignored */
        /* the ATTRIB wait: FWT(8) capped at the 10 ms reader cap */
        CHECK(g_air.last_wait == iso14b_fwt_nfc(8) &&
              g_air.window_nfc == ISO14B_RD_WAIT_CAP_NFC + iso14b_rd_frame_nfc(8));
        static const uint8_t get_uid[5] = { 0x00, 0x36, 0x00, 0x00, 0x08 };
        uint8_t rx[ISO14B_PCD_FSD];
        uint32_t rn = 0;
        st = iso14b_pcd_raw(&p, &ch->atqb, get_uid, sizeof get_uid, rx, sizeof rx, &rn);
        CHECK(st == RF_OK && rn == 10u && memcmp(rx, uid, 8) == 0 && rx[8] == 0x90 && rx[9] == 0x00);
        static const uint8_t other[3] = { 0x00, 0xA4, 0x04 };
        st = iso14b_pcd_raw(&p, &ch->atqb, other, sizeof other, rx, sizeof rx, &rn);
        CHECK(st == RF_NORESP);
        st = iso14b_pcd_hltb(&p, &ch->atqb);
        CHECK(st == RF_OK && g_air.cards[0].picc.state == ISO14B_ST_HALT);
        /* REQB N = 1: the halted CHINA_II stays silent, the generic card (READY_DECL) answers */
        st = iso14b_pcd_detect(&p, 0x00, 0, false, f, 4, &n, &coll);
        CHECK(st == RF_OK && n == 1 && coll == 0 && memcmp(f[0].atqb.pupi, cg.pupi, 4) == 0);
        /* WUPB N = 1: both answer in slot 1 -> a collision */
        st = iso14b_pcd_detect(&p, 0x00, 0, true, f, 4, &n, &coll);
        CHECK(st == RF_CRCERR && n == 0 && coll == 1);
        CHECK(g_air.cards[0].picc.state == ISO14B_ST_READY_DECL);
    }
}

int main(void)
{
    test_one_card_slots();
    test_request_frames();
    test_multi_cards();
    test_transport_errors();
    test_guards();
    test_attrib_hltb_raw();
    test_attrib_errors();
    test_air_detect();
    test_air_collision();
    test_air_china2();
    printf("test_iso14b_pcd: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
