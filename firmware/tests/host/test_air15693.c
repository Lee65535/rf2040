// SPDX-License-Identifier: MIT
/* Virtual-air test (docs/m2c-iso15693-design.md §13 S4): the real iso15693_vcd reader transactions against
 * 1..3 real iso15693_vicc cards through tests/host/air15693 (the real codecs, the binding's rx_delay / window
 * rules and the engine's t1 rule): inventory (1 and 16 slots, 1..3 cards, a slot collision split by a mask,
 * depth 0 counting it), Get system information, a full chunked read, write single option 0 / 1 (the 20 ms
 * delay call, the lone EOF), lock + a write to the locked block (error 12), stay quiet (TX only), select /
 * reset to ready, a low-rate request through iso15693_vcd_raw (the tag answers at the low rate, checked
 * against the reference encoder; the reader has no low-rate RX), a 1-of-256 request (synthesiser only),
 * both comparator polarities and the dense / sparse / steady meter models, per-card pause-edge jitter and
 * answer offsets. Every answer: first chip t1 after the true EOF rise (+ the env quantisation), entirely
 * inside the capture window, never before the capture enable. Both ratios (run.sh). */
#include <stdio.h>
#include <string.h>

#include "air15693.h"
#include "iso15693_cmd.h"
#include "iso15693_reader_rf.h"
#include "iso15693_tag_engine.h"
#include "iso14b_frame.h"

static int checks, fails;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define TPF   RF_TAG_TICKS_PER_FC_RATIO
#define T1T   (ISO15693_VICC_T1_NFC * TPF)

static const uint8_t FID0[8] = { 0x10, 0x20, 0x30, 0x41, 0x52, 0x63, 0x74, 0x85 };

/* the per-transfer timing every answering card must meet */
static uint32_t g_answers_checked;
static void check_timing(const air15693_t *a, const char *what)
{
    CHECK(a->early == 0u, "%s: answer before the capture enable", what);
    for (uint32_t i = 0; i < a->ncards; i++) {
        const air15693_card_t *c = &a->cards[i];
        if (!c->answered)
            continue;
        const int64_t lo = (int64_t)T1T - ISO15693_TAG_RISE_LAG_TICKS + c->extra_ticks -
                           (int64_t)c->tag.bound_jitter;
        /* dense tag meter: the first carrier edge after the rise is up to TPF - 1 ticks late, the START 0..3 */
        const int64_t hi = lo + (TPF - 1) + 3 + 2 * (int64_t)c->tag.bound_jitter;
        CHECK((int64_t)c->tx_ticks >= lo && (int64_t)c->tx_ticks <= hi,
              "%s: card %u first chip %u ticks after the EOF rise (t1 %u)", what, i, c->tx_ticks, (unsigned)T1T);
        CHECK(c->in_window || c->low, "%s: card %u answer cut by the window", what, i);
        CHECK(c->rise_err >= -(int32_t)(TPF + 4u + c->tag.bound_jitter) &&
                  c->rise_err <= (int32_t)(TPF + 4u + c->tag.bound_jitter),
              "%s: card %u t_eof_rise error %d", what, i, c->rise_err);
        g_answers_checked++;
    }
}

/* every answer of an air instance: t1 within the quantisation (+- jitter), inside its window */
static uint32_t g_tot;
static void check_totals(const air15693_t *a, uint32_t jitter, const char *what)
{
    const int32_t lo = (int32_t)T1T - (int32_t)ISO15693_TAG_RISE_LAG_TICKS - (int32_t)jitter;
    const int32_t hi = lo + (int32_t)(TPF - 1u) + 3 + 2 * (int32_t)jitter;
    CHECK(a->tot_answers == 0u || (a->tot_tx_min >= lo && a->tot_tx_max <= hi),
          "%s: %u answers at t1 %+d..%+d ticks (allowed %+d..%+d)", what, a->tot_answers,
          a->tot_tx_min - (int32_t)T1T, a->tot_tx_max - (int32_t)T1T, lo - (int32_t)T1T, hi - (int32_t)T1T);
    CHECK(a->tot_early == 0u && a->tot_cut == 0u, "%s: early %u cut %u", what, a->tot_early, a->tot_cut);
    g_tot += a->tot_answers;
}

static void air_variant(air15693_t *a, int k)
{
    /* 0: dense toggle, 1: dense quiet, 2: sparse toggle, 3: steady quiet */
    a->rd.present_load_on = (uint8_t)(k & 1);
    a->rd.m.mode = k < 2 ? SYNTH15693_DENSE : k == 2 ? SYNTH15693_SPARSE : SYNTH15693_STEADY;
}

/* one card: the full command set */
static void t_one_card(int variant)
{
    air15693_t a;
    iso15693_vcd_t v;
    air15693_init(&a);
    air_variant(&a, variant);
    CHECK(air15693_add_card(&a, FID0) == 0, "add");
    a.cards[0].tag.bound_jitter = (uint32_t)variant;   /* 0..3 ticks */
    air15693_bind(&a, &v);
    air15693_card_t *c = &a.cards[0];
    char what[64];

    iso15693_inv_t inv[4];
    uint32_t n = 0, coll = 0;
    rf_status_t st = iso15693_vcd_inventory(&v, false, 0, 2, inv, 4, &n, &coll);
    snprintf(what, sizeof what, "v%d inventory", variant);
    CHECK(st == RF_OK && n == 1 && coll == 0 && memcmp(inv[0].uid, c->card.uid, 8) == 0,
          "%s: %s n %u coll %u", what, rf_status_str(st), n, coll);
    CHECK(a.xfers == 16u && c->lone_eofs == 15u, "%s: 16 xfers (%u), 15 lone EOFs (%u)", what, a.xfers,
          c->lone_eofs);
    check_timing(&a, what);   /* the last xfer: an empty or our slot */

    iso15693_sysinfo_t si;
    st = iso15693_vcd_sysinfo(&v, c->card.uid, &si);
    check_timing(&a, "sysinfo");
    CHECK(st == RF_OK && si.nblocks == ISO15693_GENERIC_BLOCKS && si.bsize == ISO15693_GENERIC_BSIZE &&
              memcmp(si.uid, c->card.uid, 8) == 0 && si.ic_ref == ISO15693_GENERIC_IC_REF,
          "v%d sysinfo: %s nb %u bs %u", variant, rf_status_str(st), si.nblocks, si.bsize);

    uint8_t rd[ISO15693_GENERIC_MEM], sec[ISO15693_GENERIC_BLOCKS];
    const uint32_t x0 = a.xfers;
    st = iso15693_vcd_read(&v, c->card.uid, 0, ISO15693_GENERIC_BLOCKS, ISO15693_GENERIC_BSIZE, true, rd, sizeof rd,
                           sec);
    check_timing(&a, "read");
    CHECK(st == RF_OK && memcmp(rd, c->mem, sizeof rd) == 0, "v%d full read: %s", variant, rf_status_str(st));
    CHECK(a.xfers - x0 == 4u, "v%d read: 4 chunks of 8 blocks + sec (%u xfers)", variant, a.xfers - x0);
    for (uint32_t i = 0; i < ISO15693_GENERIC_BLOCKS; i++)
        CHECK(sec[i] == 0, "unlocked");

    /* write option 0 (WAIT_WRITE window) */
    static const uint8_t W0[4] = { 0xDE, 0xAD, 0xBE, 0xEF }, W1[4] = { 0x01, 0x02, 0x03, 0x04 };
    st = iso15693_vcd_write(&v, c->card.uid, 3, W0, 4, false);
    CHECK(st == RF_OK && a.last_wait == ISO15693_WAIT_WRITE && memcmp(c->mem + 12, W0, 4) == 0,
          "v%d write opt 0: %s wait %u", variant, rf_status_str(st), a.last_wait);
    check_timing(&a, "write opt 0");
    /* write option 1: request (T1 window, no answer), the 20 ms delay, a lone EOF answered 00 */
    const uint32_t d0 = a.delays;
    st = iso15693_vcd_write(&v, c->card.uid, 4, W1, 4, true);
    CHECK(st == RF_OK && a.delays == d0 + 1u && a.last_delay_us == ISO15693_VCD_OPT_EOF_DELAY_US && a.last_n == 0u &&
              memcmp(c->mem + 16, W1, 4) == 0,
          "v%d write opt 1: %s delays %u last n %u", variant, rf_status_str(st), a.delays - d0, a.last_n);
    check_timing(&a, "write opt 1 (EOF)");
    /* lock block 5, then a write to it: error 12 */
    st = iso15693_vcd_lock(&v, c->card.uid, 5, false);
    CHECK(st == RF_OK && (c->card.lock[0] & 0x20u), "v%d lock: %s", variant, rf_status_str(st));
    st = iso15693_vcd_write(&v, c->card.uid, 5, W0, 4, false);
    CHECK(st == RF_NAK && v.last_err == ISO15693_ERR_LOCKED, "v%d write locked: %s err %02X", variant,
          rf_status_str(st), v.last_err);
    check_timing(&a, "error answer");
    uint8_t s5 = 0;
    st = iso15693_vcd_read(&v, c->card.uid, 5, 1, 4, true, rd, 4, &s5);
    CHECK(st == RF_OK && s5 == 1u, "v%d locked block security %u", variant, s5);

    /* stay quiet: TX only; a non-addressed inventory then finds nothing */
    const uint32_t x1 = a.xfers;
    st = iso15693_vcd_simple(&v, ISO15693_CMD_STAY_QUIET, c->card.uid);
    CHECK(st == RF_OK && a.xfers == x1 + 1u && a.last_wait == ISO15693_WAIT_NONE && a.answers == 0u &&
              c->v.state == ISO15693_ST_QUIET,
          "v%d stay quiet: %s state %u", variant, rf_status_str(st), c->v.state);
    st = iso15693_vcd_inventory(&v, false, 0, 0, inv, 4, &n, &coll);
    CHECK(st == RF_NORESP && n == 0, "v%d quiet card silent: %s n %u", variant, rf_status_str(st), n);
    /* select (QUIET -> SELECTED), reset to ready (-> READY): found again */
    st = iso15693_vcd_simple(&v, ISO15693_CMD_SELECT, c->card.uid);
    CHECK(st == RF_OK && c->v.state == ISO15693_ST_SELECTED, "v%d select: %s state %u", variant, rf_status_str(st),
          c->v.state);
    check_timing(&a, "select");
    st = iso15693_vcd_simple(&v, ISO15693_CMD_RESET_RDY, c->card.uid);
    CHECK(st == RF_OK && c->v.state == ISO15693_ST_READY, "v%d reset to ready: %s state %u", variant,
          rf_status_str(st), c->v.state);
    st = iso15693_vcd_inventory(&v, false, 0, 0, inv, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1, "v%d found again: %s n %u", variant, rf_status_str(st), n);
    CHECK(c->crc_err == 0 && c->frame_err == 0, "v%d no tag-side errors (crc %u fe %u)", variant, c->crc_err,
          c->frame_err);
    check_totals(&a, (uint32_t)variant, "one card");
}

/* three cards: distinct slots, then two sharing a slot (split by a 4-bit mask) */
static void t_three_cards(int variant)
{
    air15693_t a;
    iso15693_vcd_t v;
    for (int share = 0; share < 2; share++) {
        air15693_init(&a);
        air_variant(&a, variant);
        for (int i = 0; i < 3; i++) {
            uint8_t fid[8];
            memcpy(fid, FID0, 8);
            fid[4] = (uint8_t)(0x52u + 0x13u * (uint32_t)i);
            CHECK(air15693_add_card(&a, fid) == i, "add %d", i);
            a.cards[i].tag.bound_jitter = 2;
            a.cards[i].extra_ticks = i;   /* a later load switch: 0..2 ticks */
        }
        /* slots (UID bits 0..3) 2, 7, 11; share: card 1 in slot 2 as well, differing in bits 4..7 */
        a.cards[0].card.uid[0] = 0x32;
        a.cards[1].card.uid[0] = share ? 0x52 : 0x47;
        a.cards[2].card.uid[0] = 0x9B;
        air15693_bind(&a, &v);
        iso15693_inv_t inv[4];
        uint32_t n = 0, coll = 0;
        rf_status_t st = iso15693_vcd_inventory(&v, false, 0, 2, inv, 4, &n, &coll);
        CHECK(st == RF_OK && n == 3 && coll == 0, "v%d 3 cards share %d: %s n %u coll %u", variant, share,
              rf_status_str(st), n, coll);
        CHECK(a.xfers == (share ? 32u : 16u), "v%d share %d: %u xfers (one child round per collided slot)", variant,
              share, a.xfers);
        for (int i = 0; i < 3; i++) {
            int found = 0;
            for (uint32_t j = 0; j < n; j++)
                found |= memcmp(inv[j].uid, a.cards[i].card.uid, 8) == 0;
            CHECK(found, "v%d share %d: card %d found", variant, share, i);
        }
        /* depth 0: the collided slot is counted, the other card found */
        if (share) {
            for (int i = 0; i < 3; i++) (void)iso15693_vicc_init(&a.cards[i].v, &a.cards[i].card);
            st = iso15693_vcd_inventory(&v, false, 0, 0, inv, 4, &n, &coll);
            CHECK(st == RF_OK && n == 1 && coll == 1, "v%d depth 0: %s n %u coll %u", variant, rf_status_str(st), n,
                  coll);
            CHECK(memcmp(inv[0].uid, a.cards[2].card.uid, 8) == 0, "depth 0: the lone card");
        }
        /* addressed commands reach only their card */
        iso15693_sysinfo_t si;
        st = iso15693_vcd_sysinfo(&v, a.cards[1].card.uid, &si);
        CHECK(st == RF_OK && memcmp(si.uid, a.cards[1].card.uid, 8) == 0 && a.answers == 1u, "v%d addressed sysinfo",
              variant);
        check_timing(&a, "3-card sysinfo");
        uint8_t rd[16];
        st = iso15693_vcd_read(&v, a.cards[2].card.uid, 0, 4, 4, false, rd, sizeof rd, NULL);
        CHECK(st == RF_OK && memcmp(rd, a.cards[2].mem, 16) == 0, "v%d addressed read", variant);
        check_totals(&a, 2u, "three cards");
    }
}

/* the tag side of a low-rate request (raw): low-rate chips == the reference encoder; the reader cannot
 * decode it (no low-rate RX, §0) and never reports RF_OK. Then a 1-of-256 request (synth only). */
static uint8_t s_ref[ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) + 64u];
static uint8_t s_got[ISO15693_VICC_CHIPS(ISO15693_VICC_WIRE_MAX_LOW, 1) + 64u];
static void t_low_rate_and_256(void)
{
    air15693_t a;
    iso15693_vcd_t v;
    air15693_init(&a);
    CHECK(air15693_add_card(&a, FID0) == 0, "add");
    air15693_bind(&a, &v);
    air15693_card_t *c = &a.cards[0];
    uint8_t q[16], rx[64];
    const uint32_t nq = (uint32_t)iso15693_build_inventory(q, 0x00, true, false, 0, 0, NULL);   /* low rate */
    uint32_t rl = 0;
    rf_status_t st = iso15693_vcd_raw(&v, q, nq, ISO15693_WAIT_T1, rx, ISO15693_INV_RSP_LEN + 2u, &rl);
    CHECK(c->answered && c->low && c->ans_len == 12u, "low rate: answered %u low %u len %u", c->answered, c->low,
          c->ans_len);
    CHECK(st != RF_OK, "low-rate answer: the high-rate reader never decodes it (%s)", rf_status_str(st));
    check_timing(&a, "low-rate answer start");
    uint8_t want[10];
    want[0] = 0;
    want[1] = c->card.dsfid;
    memcpy(want + 2, c->card.uid, 8);
    CHECK(memcmp(c->ans, want, 10) == 0 && iso14b_crc_ok(c->ans, 12), "low-rate answer bytes");
    uint8_t wire[12];
    CHECK(synth15693_frame(want, 10, 0, wire, sizeof wire) == 12u, "ref frame");
    const uint32_t nr = synth15693_vicc_ref(wire, 12, 1, ISO15693_VICC_TAIL_CHIPS, s_ref, sizeof s_ref);
    uint32_t words[ISO15693_VICC_WORDS_MAX];
    const uint32_t nc = iso15693_vicc_chips(c->ans, 12, true, words, ISO15693_VICC_WORDS_MAX);
    synth15693_unpack(words, nc, s_got);
    CHECK(nr == nc && nc == 13122u && memcmp(s_ref, s_got, nc) == 0, "low-rate chips == reference (%u)", nc);

    /* 1-of-256 inventory (1 slot, high rate answer): decoded by the tag, answered, read by the reader */
    a.use256 = 1;
    const uint32_t nh = (uint32_t)iso15693_build_inventory(q, ISO15693_VCD_FLAGS_BASE, true, false, 0, 0, NULL);
    st = iso15693_vcd_raw(&v, q, nh, ISO15693_WAIT_T1, rx, ISO15693_INV_RSP_LEN + 2u, &rl);
    CHECK(st == RF_OK && rl == 10u && memcmp(rx, want, 10) == 0, "1-of-256 inventory: %s len %u", rf_status_str(st),
          rl);
    check_timing(&a, "1-of-256 answer");
    a.use256 = 0;
    check_totals(&a, 0u, "low rate / 1-of-256");
}

/* binding rules seen through the air: argument errors, TX only, the engine bound */
static void t_rules(void)
{
    air15693_t a;
    iso15693_vcd_t v;
    air15693_init(&a);
    CHECK(air15693_add_card(&a, FID0) == 0, "add");
    air15693_bind(&a, &v);
    uint8_t w[64] = { 0 }, rx[64];
    uint32_t rl = 0;
    CHECK(air15693_xfer(&a, w, 4, 3u, rx, 4, &rl) == RF_PARAM, "bad wait");
    CHECK(air15693_xfer(&a, w, 65, ISO15693_WAIT_T1, rx, 4, &rl) == RF_PARAM, "n > 64");
    CHECK(air15693_xfer(&a, w, 4, ISO15693_WAIT_T1, NULL, 4, &rl) == RF_PARAM, "rx NULL");
    /* empty field: RF_NORESP on a waiting xfer, RF_OK on a TX-only one */
    a.cards[0].present = 0;
    CHECK(air15693_xfer(&a, NULL, 0, ISO15693_WAIT_T1, rx, 12, &rl) == RF_NORESP && rl == 0, "empty: NORESP");
    CHECK(air15693_xfer(&a, NULL, 0, ISO15693_WAIT_NONE, NULL, 0, &rl) == RF_OK && a.window_nfc == 0u &&
              a.delay_nfc == 0u,
          "TX only");
    /* window = the §2.4 formula */
    CHECK(air15693_xfer(&a, NULL, 0, ISO15693_WAIT_T1, rx, 12, &rl) == RF_NORESP &&
              a.window_nfc == (4384u - 4192u) + 4096u * 13u + 128u && a.delay_nfc == ISO15693_RD_RX_DELAY_NFC,
          "T1 window %u", a.window_nfc);
    /* [R-2] a 64-byte request with a WRITE window and a 56-byte answer exceeds the engine bound: the window is
     * clamped to a 33-byte answer (was RF_PARAM); a 1-of-256 request of 10 bytes with T1 still exceeds -> RF_PARAM */
    CHECK(air15693_xfer(&a, w, 64, ISO15693_WAIT_WRITE, rx, 56, &rl) == RF_NORESP &&
              a.window_nfc == (271232u - 4192u) + 4096u * 34u + 128u &&
              a.tx_nfc + a.delay_nfc + a.window_nfc <= ISO15693_RD_MAX_XFER_NFC,
          "cap -> WRITE window clamped (%u)", a.window_nfc);
    a.use256 = 1;
    CHECK(air15693_xfer(&a, w, 10, ISO15693_WAIT_T1, rx, 12, &rl) == RF_PARAM, "1-of-256 10 B: cap -> RF_PARAM");
    a.use256 = 0;
    /* end to end: iso15693_vcd_raw option-0 Write Multiple 8 x 4 B (46 wire bytes) with a 54-byte rx buffer */
    a.cards[0].present = 1;
    uint8_t q[64], wm[34], ra[54];
    wm[0] = 4;
    wm[1] = 7;
    for (uint32_t i = 0; i < 32u; i++) wm[2u + i] = (uint8_t)(0x3Cu ^ i);
    const size_t qn = iso15693_build_req(q, sizeof q, ISO15693_VCD_FLAGS_BASE | ISO15693_REQ_ADDRESS,
                                         ISO15693_CMD_WRITEN, a.cards[0].card.uid, wm, sizeof wm);
    rl = 99;
    const rf_status_t st = iso15693_vcd_raw(&v, q, (uint32_t)qn, ISO15693_WAIT_WRITE, ra, sizeof ra, &rl);
    CHECK(st == RF_OK && rl == 1u && ra[0] == 0x00u && memcmp(a.cards[0].mem + 16, wm + 2, 32) == 0 &&
              a.window_nfc == (271232u - 4192u) + 4096u * 52u + 128u,
          "raw Write Multiple through the air: %s len %u window %u", rf_status_str(st), rl, a.window_nfc);
    check_timing(&a, "Write Multiple answer");
}

int main(void)
{
    for (int k = 0; k < 4; k++) {

        t_one_card(k);
        t_three_cards(k);
    }
    t_low_rate_and_256();
    t_rules();
    CHECK(g_tot > 100u, "answers timed: %u", g_tot);
    printf("test_air15693 (ratio %d): %d checks, %d failures, %u answers timed (%u checked per xfer)\n", RF_SYS_PER_FC,
           checks, fails, g_tot, g_answers_checked);
    return fails ? 1 : 0;
}
