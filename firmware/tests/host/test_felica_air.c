// SPDX-License-Identifier: MIT
/* FeliCa virtual air (docs/m2c-felica-design.md §13, slice S4): felica_pcd over airfelica, i.e.
 * the reader transaction layer against 1..3 felica_card images through the real reader TX encoder,
 * the real streaming tag RX decoder, felica_process, the real tag TX encoder, the rf_rx_env.pio
 * meter model (real RF_RX_ENV formula, G_eff) and the real env decoder + frame collection
 * (felica_pcd_frames, shared with felica_reader_rf.c). Polling with 1..3 cards in distinct slots,
 * a collision slot, a corrupted slot, Read / Write / Request System Code, under several comparator
 * models (edge-dense / sparse, both "present" polarities, jitter). run.sh builds it at both clock
 * ratios (RF_SYS_PER_FC 25 and 10): the capture axis is in clk_sys of the build's ratio. */
#include <stdio.h>
#include <string.h>

#include "airfelica.h"
#include "felica_card.h"
#include "felica_pcd.h"
#include "felica_tag_engine.h"

static int failures, checks;
#define CHECK(c, ...)                                                                \
    do {                                                                             \
        checks++;                                                                    \
        if (!(c)) {                                                                  \
            failures++;                                                              \
            if (failures < 40) {                                                     \
                fprintf(stderr, "%s:%d: CHECK failed: %s: ", __FILE__, __LINE__, #c);\
                fprintf(stderr, __VA_ARGS__);                                        \
                fprintf(stderr, "\n");                                               \
            }                                                                        \
        }                                                                            \
    } while (0)

#define SVC_RW 0x0009u
#define SVC_RO 0x000Bu

static airfelica_t air;
static felica_pcd_t pcd;
static felica_pcd_resp_t poll_scratch[FELICA_PCD_MAX_SLOTS];

static const uint8_t IDM[3][8] = {
    { 0x01, 0x2E, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 },
    { 0x02, 0xFE, 0xA0, 0xB1, 0xC2, 0xD3, 0xE4, 0xF5 },
    { 0x03, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 },
};

typedef struct {
    const char *name;
    uint8_t present_load_on, sparse;
    uint32_t edge_jitter, bound_jitter, drop_pm, pcd_jitter;
} model_t;

static const model_t MODELS[] = {
    { "dense, present = load off (expected)", 0, 0, 0, 0, 0, 0 },
    { "dense, present = load on", 1, 0, 0, 0, 0, 0 },
    { "sparse, present = load off", 0, 1, 0, 0, 0, 0 },
    { "sparse, present = load on", 1, 1, 0, 0, 0, 0 },
    { "dense + jitter (2 clk edges, 1/fc bounds, 2 % lost pulses, 4-tick tag RX)", 0, 0, 2, 0, 20, 4 },
};

static void setup(const model_t *m)
{
    airfelica_init(&air);
    air.env.present_load_on = m->present_load_on;
    air.env.sparse = m->sparse;
    air.env.edge_jitter = m->edge_jitter;
    air.env.bound_jitter = m->bound_jitter ? m->bound_jitter : (m->edge_jitter ? RF_SYS_PER_FC : 0u);
    air.env.drop_pm = m->drop_pm;
    air.pcd.jitter = m->pcd_jitter;
    pcd.xfer = airfelica_xfer;
    pcd.ctx = &air;
    pcd.poll_resp = poll_scratch;   /* the transport-owned Polling scratch (M3 §3.5) */
}

static void expect_idm(const felica_card_info_t *ci, int which, const char *what)
{
    uint8_t want[8];
    memcpy(want, IDM[which], 8);
    want[0] &= 0x0F;
    CHECK(memcmp(ci->idm, want, 8) == 0, "%s: IDm of card %d", what, which);
}

/* the tag side's view of the last command: decoded, t_end within the quantisation (+ jitter) */
static void check_tag_side(const char *what)
{
    for (uint32_t i = 0; i < air.ncards; i++) {
        const airfelica_card_t *c = &air.cards[i];
        CHECK(c->rx_st == RF_OK, "%s: card %u decoder status %s", what, (unsigned)i, rf_status_str(c->rx_st));
        /* pause words are quantised 0..1 tick early (synthfelica_pause_words); the lattice re-anchors on
         * the last edge (O-S1.8), so a +-j tick edge jitter moves t_end by up to +-j */
        CHECK(c->tend_err >= -1 - (int32_t)air.pcd.jitter && c->tend_err <= 2 + (int32_t)air.pcd.jitter,
              "%s: card %u t_end error %d ticks", what, (unsigned)i, (int)c->tend_err);
    }
    CHECK(air.early == 0, "%s: %u answers before the capture enable", what, (unsigned)air.early);
}

static void scenario_single(const model_t *m)
{
    setup(m);
    CHECK(airfelica_add_card(&air, IDM[0], 0) == 0, "add");
    felica_card_info_t ci[4];
    uint32_t n = 0, coll = 0;
    rf_status_t st = felica_pcd_poll(&pcd, 0xFFFF, 1, 0, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && coll == 0, "[%s] poll 1 card: %s n=%u coll=%u", m->name, rf_status_str(st),
          (unsigned)n, (unsigned)coll);
    check_tag_side("poll 1");
    if (n == 1) {
        expect_idm(&ci[0], 0, "poll 1");
        CHECK(ci[0].slot == 0, "slot %u", ci[0].slot);
        CHECK(ci[0].has_sc && ci[0].sc[0] == FELICA_SC_AIC_HI && ci[0].sc[1] == FELICA_SC_AIC_LO, "rc 1: system code");
        /* answer timing seen by the reader: first preamble transition at slot 0's start */
        const int32_t d = (int32_t)air.first_nfc - (int32_t)FELICA_SLOT0_NFC;
        CHECK(d >= -(int32_t)FELICA_HALF_NFC && d <= (int32_t)FELICA_BIT_NFC,
              "[%s] slot 0 answer at %+d/fc from its start", m->name, (int)d);
    }
    if (n != 1)
        return;
    /* Read Without Encryption: ID block 82 = IDm + DFC/arbitrary */
    uint8_t out[16 * 4], sf1 = 0xEE, sf2 = 0xEE;
    static const uint8_t b82[1] = { FELICA_BLK_ID };
    st = felica_pcd_read(&pcd, &ci[0], SVC_RO, b82, 1, out, &sf1, &sf2);
    CHECK(st == RF_OK && sf1 == 0 && sf2 == 0, "[%s] read 82: %s", m->name, rf_status_str(st));
    check_tag_side("read 82");
    CHECK(st != RF_OK || memcmp(out, ci[0].idm, 8) == 0, "read 82: IDm in the ID block");
    /* the non-Polling answer arrives no earlier than the tag's minimum turnaround */
    CHECK(air.cards[0].answered &&
              (int32_t)(air.cards[0].tx_tick - air.pcd.start_tick) > 0,
          "read answered");
    /* Write Without Encryption + read back, 2 blocks read */
    uint8_t data[16];
    for (int i = 0; i < 16; i++)
        data[i] = (uint8_t)(0xA0 + i);
    st = felica_pcd_write(&pcd, &ci[0], SVC_RW, 0x03, data, &sf1, &sf2);
    CHECK(st == RF_OK && sf1 == 0, "[%s] write 03: %s sf %02x %02x", m->name, rf_status_str(st), sf1, sf2);
    static const uint8_t b23[2] = { 0x02, 0x03 };
    st = felica_pcd_read(&pcd, &ci[0], SVC_RW, b23, 2, out, &sf1, &sf2);
    CHECK(st == RF_OK && memcmp(out + 16, data, 16) == 0, "[%s] read back 02,03: %s", m->name, rf_status_str(st));
    CHECK(memcmp(air.cards[0].card.block[3], data, 16) == 0, "card image holds the write");
    /* Request System Code */
    uint8_t codes[8];
    uint32_t nc = 0;
    st = felica_pcd_rsc(&pcd, &ci[0], codes, 4, &nc);
    CHECK(st == RF_OK && nc >= 1 && codes[0] == FELICA_SC_AIC_HI && codes[1] == FELICA_SC_AIC_LO,
          "[%s] rsc: %s n=%u", m->name, rf_status_str(st), (unsigned)nc);
    /* a card not in the field: silence */
    air.cards[0].present = 0;
    st = felica_pcd_poll(&pcd, 0xFFFF, 0, 0, ci, 4, &n, &coll);
    CHECK(st == RF_NORESP && n == 0, "[%s] no card: %s", m->name, rf_status_str(st));
}

/* cards in distinct slots, TSN 3 */
static void scenario_multi(const model_t *m, uint32_t ncards, const uint8_t *slots)
{
    setup(m);
    for (uint32_t i = 0; i < ncards; i++)
        CHECK(airfelica_add_card(&air, IDM[i], slots[i]) == (int)i, "add");
    felica_card_info_t ci[4];
    uint32_t n = 0, coll = 0;
    const rf_status_t st = felica_pcd_poll(&pcd, 0xFFFF, 0, 3, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == ncards && coll == 0, "[%s] poll %u cards: %s n=%u coll=%u", m->name, (unsigned)ncards,
          rf_status_str(st), (unsigned)n, (unsigned)coll);
    check_tag_side("poll multi");
    for (uint32_t k = 0; k < n; k++) {
        int which = -1;
        for (uint32_t i = 0; i < ncards; i++)
            if (slots[i] == ci[k].slot)
                which = (int)i;
        CHECK(which >= 0, "[%s] frame in slot %u from no card", m->name, ci[k].slot);
        if (which >= 0)
            expect_idm(&ci[k], which, "poll multi");
        if (k > 0)
            CHECK(ci[k].slot > ci[k - 1].slot, "slots in time order");
    }
    /* read each card by its IDm: the others stay silent */
    for (uint32_t k = 0; k < n; k++) {
        uint8_t out[16];
        static const uint8_t b82[1] = { FELICA_BLK_ID };
        const rf_status_t rs = felica_pcd_read(&pcd, &ci[k], SVC_RO, b82, 1, out, NULL, NULL);
        CHECK(rs == RF_OK && memcmp(out, ci[k].idm, 8) == 0, "[%s] read 82 of slot %u: %s", m->name, ci[k].slot,
              rf_status_str(rs));
        uint32_t answering = 0;
        for (uint32_t i = 0; i < ncards; i++)
            answering += air.cards[i].answered;
        CHECK(answering == 1, "only the addressed card answers (%u)", (unsigned)answering);
    }
}

/* two cards in slot 1 (collision) + one in slot 0, TSN 3; then a corrupted slot */
static void scenario_collision(const model_t *m)
{
    setup(m);
    airfelica_add_card(&air, IDM[0], 1);
    airfelica_add_card(&air, IDM[1], 1);
    airfelica_add_card(&air, IDM[2], 0);
    felica_card_info_t ci[4];
    uint32_t n = 0, coll = 0;
    rf_status_t st = felica_pcd_poll(&pcd, 0xFFFF, 0, 3, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && coll >= 1, "[%s] collision: %s n=%u coll=%u", m->name, rf_status_str(st),
          (unsigned)n, (unsigned)coll);
    if (n >= 1) {
        CHECK(ci[0].slot == 0, "the clean card's slot");
        expect_idm(&ci[0], 2, "collision");
    }

    /* corrupted (CRC) answer in slot 2, clean answer in slot 0 */
    setup(m);
    airfelica_add_card(&air, IDM[0], 0);
    airfelica_add_card(&air, IDM[1], 2);
    air.corrupt_slot = 2;
    st = felica_pcd_poll(&pcd, 0xFFFF, 0, 3, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && coll == 1 && ci[0].slot == 0, "[%s] crc slot: %s n=%u coll=%u", m->name,
          rf_status_str(st), (unsigned)n, (unsigned)coll);

    /* slot taken modulo TSN + 1: a card set to slot 5 answers TSN 1 in slot 1 */
    setup(m);
    airfelica_add_card(&air, IDM[0], 5);
    st = felica_pcd_poll(&pcd, 0xFFFF, 0, 1, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 1 && ci[0].slot == 1, "[%s] slot mod tsn: %s n=%u slot=%u", m->name,
          rf_status_str(st), (unsigned)n, n ? ci[0].slot : 99);

    /* all 16 slots: cards in slots 0 and 15 */
    setup(m);
    airfelica_add_card(&air, IDM[0], 0);
    airfelica_add_card(&air, IDM[1], 15);
    st = felica_pcd_poll(&pcd, 0xFFFF, 0, 15, ci, 4, &n, &coll);
    CHECK(st == RF_OK && n == 2 && ci[0].slot == 0 && ci[1].slot == 15, "[%s] tsn 15: %s n=%u", m->name,
          rf_status_str(st), (unsigned)n);
}

int main(void)
{
    static const uint8_t s2[2] = { 0, 2 };
    static const uint8_t s3[3] = { 0, 1, 3 };
    static const uint8_t s3b[3] = { 3, 0, 2 };
    for (size_t i = 0; i < sizeof MODELS / sizeof MODELS[0]; i++) {
        const model_t *m = &MODELS[i];
        scenario_single(m);
        scenario_multi(m, 2, s2);
        scenario_multi(m, 3, s3);
        scenario_multi(m, 3, s3b);
        scenario_collision(m);
    }
    /* slot interval rule (felica_pcd_slot_of, O-S4.3) */
    CHECK(felica_pcd_slot_of(0) == 0 && felica_pcd_slot_of(FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC) == 0, "slot 0 low");
    CHECK(felica_pcd_slot_of(FELICA_SLOT0_NFC + FELICA_SLOT_NFC - FELICA_RD_EARLY_NFC - 1u) == 0, "slot 0 high");
    CHECK(felica_pcd_slot_of(FELICA_SLOT0_NFC + FELICA_SLOT_NFC - FELICA_RD_EARLY_NFC) == 1, "slot 1 low");
    CHECK(felica_pcd_slot_of(FELICA_SLOT0_NFC + 7u * FELICA_SLOT_NFC) == 7, "slot 7 nominal");
    CHECK(felica_pcd_slot_of(FELICA_SLOT0_NFC + 40u * FELICA_SLOT_NFC) == 15, "clamped to 15");
    printf("test_felica_air (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, checks, failures);
    return failures ? 1 : 0;
}
