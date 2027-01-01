// SPDX-License-Identifier: MIT
/* Cross-slice integration checks for ISO 14443B (docs/m2c-iso14b-design.md
 * §15 Integration): the constants S1 (iso14b_codec.h) and S2
 * (iso14b_frame.h, _cmd, _picc, _pcd) each define for themselves must agree,
 * and the real S2 reader transactions must run against the real S2 PICC
 * through the real S1 codecs (reader TX encoder -> tag env words -> streaming
 * tag decoder; PICC chip encoder -> reader env words -> BPSK decoder), at
 * the build's clock ratio. Ideal air (synth14b defaults, both comparator
 * polarities, dense meter); timing (TR0, FWT, windows) and impairments are
 * S4's air14b and test_iso14b_codec. */
#include <stdio.h>
#include <string.h>

#include "iso14b_codec.h"
#include "iso14b_frame.h"
#include "iso14b_cmd.h"
#include "iso14b_picc.h"
#include "iso14b_china2.h"
#include "iso14b_pcd.h"
#include "rf_ratio.h"
#include "synth14b.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ---- S1 <-> S2 constants (both headers visible here) ---- */
_Static_assert(ISO14B_WIRE_MAX == ISO14B_FRAME_MAX, "S1 ISO14B_WIRE_MAX != S2 ISO14B_FRAME_MAX");
_Static_assert(ISO14B_PHY_ETU_NFC == ISO14B_ETU_NFC, "S1/S2 etu differ");
_Static_assert(ISO14B_PHY_FS_NFC == ISO14B_FS_NFC, "S1/S2 subcarrier period differ");
/* the PICC frames fit the codec: RX buffer incl. CRC, answer + CRC */
_Static_assert(ISO14B_PICC_RX_MAX <= ISO14B_WIRE_MAX, "PICC RX max exceeds the codec frame bound");
_Static_assert(ISO14B_PICC_TX_MAX + 2u <= ISO14B_WIRE_MAX, "PICC answer + CRC exceeds the codec frame bound");
_Static_assert(ISO14B_ATQB_MAX <= ISO14B_PICC_TX_MAX, "ATQB does not fit iso14b_ans_t");
_Static_assert(sizeof(((iso14b_ans_t *)0)->buf) == ISO14B_PICC_TX_MAX, "iso14b_ans_t buf != ISO14B_PICC_TX_MAX");
_Static_assert(ISO14B_PICC_TX_MAX <= 255u, "iso14b_ans_t.len is uint8_t");
_Static_assert(ISO14B_PCD_FSD <= ISO14B_WIRE_MAX, "FSD exceeds the codec frame bound");
/* rf_tag_tx_chip_at() takes at most 65535 chips (S3 MAX_CHIPS) */
_Static_assert(ISO14B_PICC_CHIPS_MAX(ISO14B_PICC_TX_MAX + 2u) <= 65535u,
               "longest PICC answer exceeds rf_tag_tx_chip_at's chip limit");
/* §2.3 / §2.4 timing defaults inside the S2 protocol limits */
_Static_assert(ISO14B_PICC_TR0_NFC >= ISO14B_TR0_MIN_NFC + 128u, "TR0 default below TR0min + 128/fc margin");
_Static_assert(ISO14B_PICC_TR0_NFC <= ISO14B_TR0_ATQB_MAX_NFC, "TR0 default above the ATQB TR0 max");
_Static_assert(ISO14B_PICC_TR1_CHIPS * ISO14B_CHIP_NFC >= ISO14B_TR1_MIN_NFC &&
                   ISO14B_PICC_TR1_CHIPS * ISO14B_CHIP_NFC <= ISO14B_TR1_MAX_NFC,
               "TR1 default outside 80..200/fs");
_Static_assert(ISO14B_PICC_TR1_MIN * ISO14B_CHIP_NFC == ISO14B_TR1_MIN_NFC &&
                   ISO14B_PICC_TR1_MAX * ISO14B_CHIP_NFC <= ISO14B_TR1_MAX_NFC,
               "PICC TX TR1 range vs the S2 TR1 limits");
/* S1 <-> S3 tick units (rf_ratio.h; rf_tag.h needs pico.h, S4 asserts
 * ISO14B_CHIP_TICKS == RF_TAG_CHIP_TICKS there) */
_Static_assert(ISO14B_CHIP_TICKS == 8u * RF_TAG_TICKS_PER_FC_RATIO, "chip ticks");
_Static_assert(RF_TAG_ENV_CLKDIV * RF_TAG_TICKS_PER_FC_RATIO == (uint32_t)RF_SYS_PER_FC,
               "tag env SM cycle != tag tick");
_Static_assert(8u * RF_TX_CHIP_CLKDIV == ISO14B_CHIP_TICKS * RF_SYS_PER_TAG_TICK, "chip SM: 8 cycles = 1 chip");
/* §10: 8 B per env event [D-I.1] */
_Static_assert(sizeof(iso14b_env_ev_t) == 8u, "iso14b_env_ev_t is not 8 bytes");

/* ---- virtual air through the real codecs ---- */
#define MAXW  32768u
#define MAXQ  16384u
static uint32_t g_words[MAXW];
static iso14b_env_ev_t g_ev[MAXW];
static uint8_t g_q[MAXQ];
static rf_action_t g_act[ISO14B_PCD_ACTIONS_MAX];
static uint32_t g_chipw[ISO14B_PICC_WORDS_MAX(ISO14B_PICC_TX_MAX + 2u)];
static uint8_t g_chips[ISO14B_PICC_CHIPS_MAX(ISO14B_PICC_TX_MAX + 2u)];

static uint32_t to_events(const synth14b_meter_t *m, uint32_t nw)
{
    iso14b_env_acc_t a;
    iso14b_env_acc_init(&a, m->count_cycles, m->off_start, m->off_end);
    for (uint32_t i = 0; i < nw; i++)
        iso14b_env_acc_step(&a, g_words[i], &g_ev[i]);
    return nw;
}

/* PCD -> PICC: S1 encoder -> air -> S1 streaming tag decoder, fed as the §11
 * loop does (edges at their push ticks, _idle every 40 ticks in between). */
static rf_status_t tag_rx(const uint8_t *wire, uint32_t n, uint8_t *buf, uint32_t max, uint32_t *len)
{
    size_t na = iso14b_pcd_encode(wire, n, NULL, g_act, ISO14B_PCD_ACTIONS_MAX);
    CHECK(na > 0);
    uint32_t nq = synth14b_actions_q(g_act, (uint32_t)na, g_q, MAXQ);
    CHECK(nq > 0);
    synth14b_tag_cfg_t s;
    synth14b_tag_defaults(&s);
    uint32_t end = 0;
    uint32_t nw = synth14b_tag_words(&s, g_q, nq, g_words, MAXW, NULL, &end);
    CHECK(nw > 0);
    to_events(&s.m, nw);
    iso14b_tag_dec_t d;
    const iso14b_tag_dec_cfg_t dc = { ISO14B_TAG_ENV_GAP_TICKS, 0, 0 };
    CHECK(s.m.gap_cyc == ISO14B_TAG_ENV_GAP_TICKS);
    iso14b_tag_dec_start(&d, &dc, buf, max);
    iso14b_dec_res_t r = ISO14B_DEC_MORE;
    uint32_t now = 0, eofs = 0;
    for (uint32_t i = 0; i < nw && r != ISO14B_DEC_DONE && r != ISO14B_DEC_ERR; i++) {
        const iso14b_env_ev_t *e = &g_ev[i];
        const uint32_t push = e->start ? e->t + 2u : e->t - 3u;
        while ((int32_t)(push - (now + 40u)) >= 0 && r != ISO14B_DEC_DONE && r != ISO14B_DEC_ERR) {
            now += 40u;
            r = iso14b_tag_dec_idle(&d, now);
            eofs += r == ISO14B_DEC_EOF;
        }
        if (r == ISO14B_DEC_DONE || r == ISO14B_DEC_ERR)
            break;
        if ((int32_t)(push - now) > 0)
            now = push;
        r = iso14b_tag_dec_edge(&d, e->start ? e->t : e->t - ISO14B_TAG_ENV_GAP_TICKS, e->start != 0);
        eofs += r == ISO14B_DEC_EOF;
    }
    while ((int32_t)(end + 20000u - now) > 0 && r != ISO14B_DEC_DONE && r != ISO14B_DEC_ERR) {
        now += 40u;
        r = iso14b_tag_dec_idle(&d, now);
        eofs += r == ISO14B_DEC_EOF;
    }
    CHECK(r == ISO14B_DEC_DONE && eofs == 1);
    uint32_t t_rise = 0;
    rf_status_t st = iso14b_tag_dec_result(&d, len, &t_rise);
    CHECK(st != RF_OK || t_rise != 0);
    return st;
}

/* PICC -> PCD: S1 chip encoder -> air -> S1 BPSK decoder. */
static uint8_t g_load_on;
static rf_status_t rd_rx(const uint8_t *wire, uint32_t n, uint8_t *rx, uint32_t max, uint32_t *len)
{
    uint32_t nchips = iso14b_picc_chips(wire, n, NULL, g_chipw, sizeof g_chipw / sizeof g_chipw[0]);
    CHECK(nchips > 0 && nchips <= sizeof g_chips);
    synth14b_unpack(g_chipw, nchips, g_chips);
    synth14b_rd_cfg_t s;
    synth14b_rd_defaults(&s);
    s.present_load_on = g_load_on;
    uint32_t nw = synth14b_rd_words(&s, g_chips, nchips, g_words, MAXW, NULL, NULL);
    CHECK(nw > 0);
    to_events(&s.m, nw);
    const iso14b_rx_cfg_t c = { RF_SYS_PER_FC, s.m.gap_cyc, 0, 0 };
    return iso14b_rx_decode(g_ev, nw, &c, rx, max, len, NULL);
}

typedef struct {
    iso14b_picc_t picc;
    int frames, answers, silent;
} air_t;

/* iso14b_pcd_xfer_fn over the virtual air (the §11 engine's order: CRC
 * check before prepare, commit for every prepared frame). */
static rf_status_t air_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait_nfc, uint8_t *rx,
                            uint32_t rx_max, uint32_t *rx_len)
{
    air_t *a = ctx;
    (void)wait_nfc;
    *rx_len = 0;
    uint8_t tb[ISO14B_PICC_RX_MAX];
    uint32_t tn = 0;
    rf_status_t st = tag_rx(wire, n, tb, sizeof tb, &tn);
    CHECK(st == RF_OK && tn == n && memcmp(tb, wire, n) == 0);
    if (st != RF_OK || tn < 3u || !iso14b_crc_ok(tb, tn))
        return RF_NORESP;
    a->frames++;
    iso14b_ans_t ans;
    iso14b_picc_prepare(&a->picc, tb, tn - 2u, &ans);
    if (ans.kind == ISO14B_ANS_NONE) {
        iso14b_picc_commit(&a->picc, &ans, false);
        a->silent++;
        return RF_NORESP;
    }
    uint8_t out[ISO14B_PICC_TX_MAX + 2u];
    CHECK(ans.len >= 1u && ans.len <= ISO14B_PICC_TX_MAX);
    if (ans.kind == ISO14B_ANS_ATQB) {
        /* §11: the engine sends cached ATQB chips from iso14b_picc_atqb() */
        uint8_t cached[ISO14B_ATQB_MAX];
        size_t cn = iso14b_picc_atqb(&a->picc, cached);
        CHECK((cn == ans.len && memcmp(cached, ans.buf, cn) == 0) ||
              (cn == ISO14B_ATQB_MAX && ans.len == ISO14B_ATQB_MIN && memcmp(cached, ans.buf, ans.len) == 0));
    }
    memcpy(out, ans.buf, ans.len);
    iso14b_crc_append(out, ans.len);
    st = rd_rx(out, ans.len + 2u, rx, rx_max, rx_len);
    iso14b_picc_commit(&a->picc, &ans, true);
    a->answers++;
    CHECK(st != RF_OK || (*rx_len == ans.len + 2u && memcmp(rx, out, *rx_len) == 0));
    return st;
}

static void test_china2_flow(void)
{
    static const uint8_t uid[ISO14B_CHINA2_UID_LEN] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    for (int pol = 0; pol < 2; pol++) {
        g_load_on = (uint8_t)pol;
        for (uint8_t n_exp = 0; n_exp <= 2; n_exp++) {
            iso14b_card_t card;
            iso14b_china2_card(&card, uid);
            air_t a;
            memset(&a, 0, sizeof a);
            iso14b_picc_init(&a.picc, &card, 0x1234u + n_exp);
            const iso14b_pcd_t p = { air_xfer, &a };

            iso14b_found_t f[4];
            uint32_t nf = 0, coll = 0;
            rf_status_t st = iso14b_pcd_detect(&p, 0x00, n_exp, true, f, 4, &nf, &coll);
            CHECK(st == RF_OK && nf == 1 && coll == 0);
            CHECK(memcmp(f[0].atqb.pupi, card.pupi, 4) == 0 && memcmp(f[0].atqb.app, card.app, 4) == 0);
            CHECK(f[0].atqb.fwi == 8 && f[0].atqb.fsci == 8);
            CHECK(a.picc.state == ISO14B_ST_READY_DECL);

            uint8_t mbli_cid = 0xFF;
            st = iso14b_pcd_attrib(&p, &f[0].atqb, 0, &mbli_cid);
            CHECK(st == RF_OK && mbli_cid == 0x00 && a.picc.state == ISO14B_ST_ACTIVE);

            static const uint8_t get_uid[5] = { 0x00, 0x36, 0x00, 0x00, 0x08 };
            uint8_t rx[ISO14B_PCD_FSD];
            uint32_t rn = 0;
            st = iso14b_pcd_raw(&p, &f[0].atqb, get_uid, sizeof get_uid, rx, sizeof rx, &rn);
            CHECK(st == RF_OK && rn == 10u && memcmp(rx, uid, 8) == 0 && rx[8] == 0x90 && rx[9] == 0x00);

            /* an unknown command: silence -> RF_NORESP */
            static const uint8_t other[3] = { 0x00, 0xA4, 0x04 };
            st = iso14b_pcd_raw(&p, &f[0].atqb, other, sizeof other, rx, sizeof rx, &rn);
            CHECK(st == RF_NORESP);

            st = iso14b_pcd_hltb(&p, &f[0].atqb);
            CHECK(st == RF_OK && a.picc.state == ISO14B_ST_HALT);
            /* REQB leaves a halted card silent; WUPB wakes it */
            st = iso14b_pcd_detect(&p, 0x00, 0, false, f, 4, &nf, &coll);
            CHECK(st == RF_NORESP && nf == 0);
            st = iso14b_pcd_detect(&p, 0x00, 0, true, f, 4, &nf, &coll);
            CHECK(st == RF_OK && nf == 1);
        }
    }
}

static void test_generic_ext_atqb(void)
{
    /* a 4-byte-ProtInfo card: the cached 13-byte ATQB vs the 12-byte answer
     * to a REQB with b5 = 0 (the PCD always sends b5 = 0) */
    static const uint8_t pupi[4] = { 0xA1, 0xB2, 0xC3, 0xD4 };
    for (int pol = 0; pol < 2; pol++) {
        g_load_on = (uint8_t)pol;
        iso14b_card_t card;
        iso14b_generic_card(&card, pupi);
        card.proto[3] = 0x10;
        card.proto_len = 4;
        air_t a;
        memset(&a, 0, sizeof a);
        iso14b_picc_init(&a.picc, &card, 7u);
        const iso14b_pcd_t p = { air_xfer, &a };
        iso14b_found_t f[2];
        uint32_t nf = 0, coll = 0;
        rf_status_t st = iso14b_pcd_detect(&p, 0x00, 0, true, f, 2, &nf, &coll);
        CHECK(st == RF_OK && nf == 1 && memcmp(f[0].atqb.pupi, pupi, 4) == 0);
        uint8_t mbli_cid = 0xFF;
        st = iso14b_pcd_attrib(&p, &f[0].atqb, 0, &mbli_cid);
        CHECK(st == RF_OK && a.picc.state == ISO14B_ST_ACTIVE);
        uint8_t rx[ISO14B_PCD_FSD];
        uint32_t rn = 0;
        static const uint8_t cmd[2] = { 0x00, 0xB0 };
        st = iso14b_pcd_raw(&p, &f[0].atqb, cmd, sizeof cmd, rx, sizeof rx, &rn);
        CHECK(st == RF_NORESP);   /* generic card: on_frame NULL = silence */
    }
}

int main(void)
{
    test_china2_flow();
    test_generic_ext_atqb();
    printf("test_iso14b_integ (ratio %u): %d checks, %d failures\n", (unsigned)RF_SYS_PER_FC, checks, fails);
    return fails ? 1 : 0;
}
