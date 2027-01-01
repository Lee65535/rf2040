// SPDX-License-Identifier: MIT
/* Host tests for src/iso14b/iso14b_codec.c (docs/m2c-iso14b-design.md §4,
 * §5.2, §5.3, §6.3, §7.1, §13), driven by the independent air model
 * tests/host/synth14b.[ch]. Built and run at both clock ratios (run.sh:
 * -DRF_SYS_PER_FC=25 | 10); the reader side works in clk_sys cycles
 * (RF_SYS_PER_FC per 1/fc), the tag side in ticks (5 per 1/fc). All
 * randomness is xorshift32 with fixed seeds. CRC_B comes from synth14b's
 * bit-serial reference (the codec never computes one). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "felica_codec.h"   /* felica_env_events: the accumulator cross-check */
#include "iso14b_codec.h"
#include "synth14b.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 80) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECKM(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 80) { \
    printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c); printf(__VA_ARGS__); \
    printf("\n"); } } } while (0)

/* the word format is rf_rx_env.pio's (rf_rx_env_defs.h is extracted from the .pio by run.sh) */
_Static_assert(ISO14B_ENV_WORD_START == RF_RX_ENV_KIND_START, "env word kind bit != rf_rx_env.pio");
_Static_assert(ISO14B_ENV_COUNT_MASK == RF_RX_ENV_COUNT_MASK, "env count mask != rf_rx_env.pio");
/* the reader default G (4/fc) is an exact G_eff = 12 + 4 g at this ratio */
_Static_assert((ISO14B_ENV_GAP_NFC * RF_SYS_PER_FC - RF_RX_ENV_GAP_BASE_CYCLES) %
               RF_RX_ENV_GAP_STEP_CYCLES == 0u, "ISO14B_ENV_GAP_NFC not an exact rf_rx_env G_eff");
/* the tag G_eff 80 ticks = g 17 (§6.1) */
_Static_assert(RF_RX_ENV_GAP_BASE_CYCLES + 17u * RF_RX_ENV_GAP_STEP_CYCLES == ISO14B_TAG_ENV_GAP_TICKS,
               "tag G_eff != 12 + 4 * 17");
_Static_assert(ISO14B_PCD_TX_UNIT_NFC == 32u, "reader TX unit");
_Static_assert(ISO14B_CHIP_TICKS == 40u && ISO14B_ETU_TICKS == 640u, "tag tick units");
_Static_assert(ISO14B_PCD_ACTIONS_MAX == 10u * 256u + 4u, "actions bound");

#define CPF   ((uint32_t)RF_SYS_PER_FC)
#define PC    (16u * CPF)            /* 1/fs in clk */
#define EC    (128u * CPF)           /* etu in clk */
#define ET    640u                   /* etu in ticks */

static uint32_t seed = 0x14B14B;
static uint32_t rnd(void) { return synth14b_rand(&seed); }

static void rand_bytes(uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        p[i] = (uint8_t)rnd();
}

static int64_t i64abs(int64_t v) { return v < 0 ? -v : v; }

/* ======================= reader TX encoder ======================= */

#define MAXQ (1u << 15)
static uint8_t g_q[MAXQ], g_qr[MAXQ];

static void check_pcd(const uint8_t *w, uint32_t n, const iso14b_pcd_tx_t *cfg,
                      uint32_t sl, uint32_t sh, uint32_t egt, uint32_t eof)
{
    static rf_action_t a[ISO14B_PCD_ACTIONS_MAX + 8];
    size_t na = iso14b_pcd_encode(w, n, cfg, a, ISO14B_PCD_ACTIONS_MAX);
    CHECKM(na > 0 && na <= ISO14B_PCD_ACTIONS_MAX, "n %u sl %u sh %u egt %u eof %u", n, sl, sh, egt, eof);
    if (na == 0)
        return;
    uint32_t nq = synth14b_actions_q(a, (uint32_t)na, g_q, MAXQ);
    uint32_t nr = synth14b_pcd_q(w, n, sl, sh, egt, eof, g_qr, MAXQ);
    CHECK(nq == nr + 1u);
    CHECK(nq == sl + sh + n * (40u + egt) + eof + 1u);
    CHECK(memcmp(g_q, g_qr, nr) == 0);
    CHECK(g_q[nr] == 1);                                   /* terminator */
    int ok = a[na - 1].level == 1 && a[na - 1].ticks >= 1;
    for (size_t i = 0; i < na; i++) {
        if (a[i].ticks < 1 || a[i].level > 1 || a[i].rsvd != 0)
            ok = 0;
        if (i && a[i].level == a[i - 1].level)
            ok = 0;                                        /* run-length merged */
    }
    CHECK(ok);
    CHECK(iso14b_pcd_encode(w, n, cfg, a, na - 1u) == 0u);
    CHECK(iso14b_pcd_encode(w, n, cfg, a, na) == na);
}

static void test_pcd_encode(void)
{
    uint8_t w[ISO14B_WIRE_MAX + 1];
    static rf_action_t a[ISO14B_PCD_ACTIONS_MAX];
    for (uint32_t n = 1; n <= ISO14B_WIRE_MAX; n++) {
        rand_bytes(w, n);
        check_pcd(w, n, NULL, 42, 10, 0, 42);
        if ((n & 7u) == 1u || n == ISO14B_WIRE_MAX) {
            iso14b_pcd_tx_t c = { (uint8_t)(40 + rnd() % 5u), (uint8_t)(8 + rnd() % 5u),
                                  (uint8_t)(rnd() % 25u), (uint8_t)(40 + rnd() % 5u) };
            check_pcd(w, n, &c, c.sof_low_q, c.sof_high_q, c.egt_q, c.eof_q);
        }
    }
    /* range ends */
    rand_bytes(w, 9);
    const uint8_t lo[4] = { 40, 8, 1, 40 }, hi[4] = { 44, 12, 24, 44 };
    for (uint32_t m = 0; m < 16u; m++) {
        iso14b_pcd_tx_t c = { (m & 1u) ? hi[0] : lo[0], (m & 2u) ? hi[1] : lo[1],
                              (m & 4u) ? hi[2] : lo[2], (m & 8u) ? hi[3] : lo[3] };
        check_pcd(w, 9, &c, c.sof_low_q, c.sof_high_q, c.egt_q, c.eof_q);
    }
    /* defaults: NULL == all-zero cfg == explicit defaults */
    iso14b_pcd_tx_t z = { 0, 0, 0, 0 }, d = { 42, 10, 0, 42 };
    static rf_action_t b[ISO14B_PCD_ACTIONS_MAX];
    size_t n1 = iso14b_pcd_encode(w, 9, NULL, a, ISO14B_PCD_ACTIONS_MAX);
    size_t n2 = iso14b_pcd_encode(w, 9, &z, b, ISO14B_PCD_ACTIONS_MAX);
    CHECK(n1 > 0 && n1 == n2 && memcmp(a, b, n1 * sizeof a[0]) == 0);
    n2 = iso14b_pcd_encode(w, 9, &d, b, ISO14B_PCD_ACTIONS_MAX);
    CHECK(n1 == n2 && memcmp(a, b, n1 * sizeof a[0]) == 0);
    /* out of range, bad arguments */
    const iso14b_pcd_tx_t bad[] = { { 39, 10, 0, 42 }, { 45, 10, 0, 42 }, { 42, 7, 0, 42 },
                                    { 42, 13, 0, 42 }, { 42, 10, 25, 42 }, { 42, 10, 0, 39 },
                                    { 42, 10, 0, 45 } };
    for (uint32_t i = 0; i < sizeof bad / sizeof bad[0]; i++)
        CHECK(iso14b_pcd_encode(w, 9, &bad[i], a, ISO14B_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso14b_pcd_encode(w, 0, NULL, a, ISO14B_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso14b_pcd_encode(w, ISO14B_WIRE_MAX + 1u, NULL, a, ISO14B_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso14b_pcd_encode(NULL, 3, NULL, a, ISO14B_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso14b_pcd_encode(w, 3, NULL, NULL, ISO14B_PCD_ACTIONS_MAX) == 0u);
    /* worst case: 256 x 0x55 is exactly ISO14B_PCD_ACTIONS_MAX actions */
    memset(w, 0x55, ISO14B_WIRE_MAX);
    CHECK(iso14b_pcd_encode(w, ISO14B_WIRE_MAX, NULL, a, ISO14B_PCD_ACTIONS_MAX) == ISO14B_PCD_ACTIONS_MAX);
    /* hand-checked WUPB 05 00 08 39 73: SOF 42 x 0, 10 x 1; 0x05 -> start 0,
     * 1, 0, 1, 0 x 5, stop 1; then 0x00 -> start + 8 x 0 merged ... */
    const uint8_t wupb[5] = { 0x05, 0x00, 0x08, 0x39, 0x73 };
    size_t na = iso14b_pcd_encode(wupb, 5, NULL, a, ISO14B_PCD_ACTIONS_MAX);
    CHECK(na > 9);
    CHECK(a[0].level == 0 && a[0].ticks == 42 && a[1].level == 1 && a[1].ticks == 10);
    CHECK(a[2].level == 0 && a[2].ticks == 4 && a[3].level == 1 && a[3].ticks == 4);
    CHECK(a[4].level == 0 && a[4].ticks == 4 && a[5].level == 1 && a[5].ticks == 4);
    CHECK(a[6].level == 0 && a[6].ticks == 20 && a[7].level == 1 && a[7].ticks == 4);
    CHECK(a[8].level == 0 && a[8].ticks == 36);            /* 0x00: start + 8 zeros */
    CHECK(a[na - 2].level == 0 && a[na - 2].ticks == 42 && a[na - 1].level == 1 && a[na - 1].ticks == 1);
}

/* ======================= tag TX chips ======================= */

#define MAXC (1u << 16)
static uint8_t g_ch[MAXC], g_chr[MAXC], g_lg[MAXC];

static void check_chips(const uint8_t *w, uint32_t n, const iso14b_picc_tx_t *cfg,
                        const synth14b_picc_fmt_t *f)
{
    static uint32_t words[ISO14B_PICC_WORDS_MAX(ISO14B_WIRE_MAX) + 4];
    const uint32_t WM = ISO14B_PICC_WORDS_MAX(ISO14B_WIRE_MAX);
    for (uint32_t i = 0; i < WM + 4; i++)
        words[i] = 0xFFFFFFFFu;
    uint32_t nc = iso14b_picc_chips(w, n, cfg, words, WM);
    uint32_t want = f->tr1 + f->sof0 + f->sof1 + n * (160u + f->egt) + f->eof + f->tail;
    CHECKM(nc == want, "n %u nc %u want %u", n, nc, want);
    if (nc != want)
        return;
    uint32_t nr = synth14b_picc_chips(w, n, f, g_chr, g_lg, MAXC);
    CHECK(nr == nc);
    synth14b_unpack(words, nc, g_ch);
    CHECK(memcmp(g_ch, g_chr, nc) == 0);
    const uint32_t nw = (nc + 31u) / 32u;
    if (nc & 31u)
        CHECK((words[nw - 1] >> (nc & 31u)) == 0u);        /* unused tail bits 0 */
    CHECK(words[nw] == 0xFFFFFFFFu);                       /* nothing written past */
    /* phase continuity: a chip repeats its predecessor exactly where the
     * logic level changes, and only on even chips (whole fs periods) */
    int ok = g_ch[0] == 1;                                 /* TR1 starts load on */
    for (uint32_t k = 1; k + f->tail < nc; k++) {
        int same = g_ch[k] == g_ch[k - 1];
        int change = g_lg[k] != g_lg[k - 1];
        if (same != change || (change && (k & 1u)))
            ok = 0;
    }
    for (uint32_t k = nc - f->tail; k < nc; k++)
        if (g_ch[k] != 0)
            ok = 0;                                        /* tail: load off */
    CHECK(ok);
    CHECK(iso14b_picc_chips(w, n, cfg, words, nw) == nc);
    CHECK(iso14b_picc_chips(w, n, cfg, words, nw - 1u) == 0u);
}

static void test_picc_chips(void)
{
    uint8_t w[ISO14B_WIRE_MAX + 1];
    const synth14b_picc_fmt_t def = { 192, 168, 40, 0, 168, 2 };
    for (uint32_t n = 1; n <= ISO14B_WIRE_MAX; n += (n < 20u ? 1u : 13u)) {
        rand_bytes(w, n);
        check_chips(w, n, NULL, &def);
    }
    rand_bytes(w, ISO14B_WIRE_MAX);
    check_chips(w, ISO14B_WIRE_MAX, NULL, &def);
    /* configurations across the ranges */
    const uint16_t tr1[] = { 160, 192, 254, 400 }, s0[] = { 160, 168, 176 }, s1[] = { 32, 40, 48 },
                   egt[] = { 0, 2, 24, 32 }, eof[] = { 160, 170, 176 }, tl[] = { 2, 4, 30, 64 };
    for (uint32_t i = 0; i < 60u; i++) {
        iso14b_picc_tx_t c = { tr1[rnd() % 4u], s0[rnd() % 3u], s1[rnd() % 3u], egt[rnd() % 4u],
                               eof[rnd() % 3u], tl[rnd() % 4u] };
        synth14b_picc_fmt_t f = { c.tr1, c.sof0, c.sof1, c.egt, c.eof, c.tail };
        uint32_t n = 1u + rnd() % 40u;
        rand_bytes(w, n);
        check_chips(w, n, &c, &f);
    }
    /* worst case fits ISO14B_PICC_WORDS_MAX */
    {
        iso14b_picc_tx_t c = { 400, 176, 48, 32, 176, 64 };
        synth14b_picc_fmt_t f = { 400, 176, 48, 32, 176, 64 };
        check_chips(w, ISO14B_WIRE_MAX, &c, &f);
        CHECK(400u + 176u + 48u + 256u * 192u + 176u + 64u == ISO14B_PICC_CHIPS_MAX(256));
    }
    /* all-zero cfg == NULL */
    {
        iso14b_picc_tx_t z = { 0, 0, 0, 0, 0, 0 };
        check_chips(w, 5, &z, &def);
    }
    /* invalid */
    static uint32_t words[ISO14B_PICC_WORDS_MAX(ISO14B_WIRE_MAX)];
    const uint32_t WM = ISO14B_PICC_WORDS_MAX(ISO14B_WIRE_MAX);
    const iso14b_picc_tx_t bad[] = {
        { 191, 0, 0, 0, 0, 0 }, { 158, 0, 0, 0, 0, 0 }, { 402, 0, 0, 0, 0, 0 },
        { 0, 158, 0, 0, 0, 0 }, { 0, 178, 0, 0, 0, 0 }, { 0, 167, 0, 0, 0, 0 },
        { 0, 0, 30, 0, 0, 0 }, { 0, 0, 50, 0, 0, 0 }, { 0, 0, 41, 0, 0, 0 },
        { 0, 0, 0, 34, 0, 0 }, { 0, 0, 0, 3, 0, 0 },
        { 0, 0, 0, 0, 158, 0 }, { 0, 0, 0, 0, 178, 0 }, { 0, 0, 0, 0, 169, 0 },
        { 0, 0, 0, 0, 0, 1 }, { 0, 0, 0, 0, 0, 3 }, { 0, 0, 0, 0, 0, 66 } };
    for (uint32_t i = 0; i < sizeof bad / sizeof bad[0]; i++)
        CHECKM(iso14b_picc_chips(w, 5, &bad[i], words, WM) == 0u, "bad cfg %u", i);
    CHECK(iso14b_picc_chips(w, 0, NULL, words, WM) == 0u);
    CHECK(iso14b_picc_chips(w, ISO14B_WIRE_MAX + 1u, NULL, words, WM) == 0u);
    CHECK(iso14b_picc_chips(NULL, 5, NULL, words, WM) == 0u);
    CHECK(iso14b_picc_chips(w, 5, NULL, NULL, WM) == 0u);
}

/* ======================= env accumulator ======================= */

#define MAXW (1u << 18)
static uint32_t g_words[MAXW], g_true[MAXW];
static iso14b_env_ev_t g_ev[MAXW];
static felica_env_ev_t g_fev[MAXW];

static uint32_t acc_events(const synth14b_meter_t *m, uint32_t nw, uint32_t origin)
{
    iso14b_env_acc_t a;
    iso14b_env_acc_init(&a, m->count_cycles, m->off_start, m->off_end);
    a.sum = origin;
    for (uint32_t i = 0; i < nw; i++)
        iso14b_env_acc_step(&a, g_words[i], &g_ev[i]);
    return nw;
}

/* same words through iso14b_env_acc and felica_env_events */
static void cross_check(const synth14b_meter_t *m, uint32_t nw)
{
    acc_events(m, nw, 0u);
    felica_env_cfg_t fc = { m->count_cycles, m->off_start, m->off_end, m->gap_cyc, m->cycles_per_fc, 0, false };
    CHECK(felica_env_events(g_words, nw, &fc, g_fev, MAXW) == nw);
    int ok = 1;
    for (uint32_t i = 0; i < nw; i++) {
        if (g_ev[i].t != g_fev[i].t_cyc || g_ev[i].start != g_fev[i].start ||
            g_ev[i].t != g_true[i] || g_ev[i].start != ((i & 1u) == 0u))
            ok = 0;
    }
    CHECKM(ok, "cc %u os %u oe %u", m->count_cycles, m->off_start, m->off_end);
}

static void test_env_acc(void)
{
    /* word format by hand */
    iso14b_env_acc_t a;
    iso14b_env_ev_t e;
    iso14b_env_acc_init(&a, 2, 5, 3);
    CHECK(a.sum == 0 && a.count_cycles == 2 && a.off_start == 5 && a.off_end == 3);
    iso14b_env_acc_step(&a, 0x80000000u | 10u, &e);
    CHECK(e.start == 1 && e.t == 25u);
    iso14b_env_acc_step(&a, 3u, &e);
    CHECK(e.start == 0 && e.t == 34u);
    /* the PIO formula: count 0 START = enable tick, END = +9 */
    iso14b_env_acc_init(&a, RF_RX_ENV_COUNT_CYCLES, RF_RX_ENV_OFFSET_START, RF_RX_ENV_OFFSET_END);
    iso14b_env_acc_step(&a, RF_RX_ENV_KIND_START | 0u, &e);
    CHECK(e.t == 0u && e.start);
    iso14b_env_acc_step(&a, 17u, &e);
    CHECK(e.t == 4u * 17u + 9u && !e.start);
    /* modulo 2^32 */
    a.sum = 0xFFFFFFF0u;
    iso14b_env_acc_step(&a, RF_RX_ENV_KIND_START | 5u, &e);
    CHECK(e.t == 4u && e.start);

    /* A bulk conversion may be split at any word. Compare with the tag
     * path, including a zero-length batch and wrap on the first START. */
    const uint32_t raw[] = { RF_RX_ENV_KIND_START | 5u, 17u, 0xffffffffu, 0x7fffffffu, 0x80000000u, 0u };
    const uint32_t nraw = sizeof raw / sizeof raw[0];
    const iso14b_env_acc_t initial = { .sum = 0xfffffff0u, .count_cycles = 4u, .off_start = 0u, .off_end = 9u };
    for (uint32_t split = 0; split <= nraw; ++split) {
        iso14b_env_acc_t batch = initial, step = initial;
        iso14b_env_ev_t ev[sizeof raw / sizeof raw[0]];
        iso14b_env_events(&batch, raw, split, ev);
        for (uint32_t i = 0; i < nraw; ++i) {
            if (i == split) {
                CHECK(batch.sum == step.sum);
                iso14b_env_events(&batch, raw + i, nraw - i, ev + i);
            }
            iso14b_env_acc_step(&step, raw[i], &e);
            CHECK(ev[i].t == e.t && ev[i].start == e.start);
        }
        CHECK(batch.sum == step.sum);
    }

    /* cross-check against felica_env_events on reader and tag words, the PIO
     * formula and others */
    uint8_t w[40];
    rand_bytes(w, 12);
    uint32_t nc = synth14b_picc_chips(w, 12, &(synth14b_picc_fmt_t){ 192, 168, 40, 0, 168, 2 },
                                      g_chr, NULL, MAXC);
    uint32_t nq = synth14b_pcd_q(w, 12, 42, 10, 0, 42, g_qr, MAXQ);
    for (uint32_t cc = 1; cc <= 4u; cc++) {
        for (uint32_t os = 0; os <= 6u; os += 3u) {
            for (uint32_t oe = 0; oe <= 9u; oe += 3u) {
                synth14b_rd_cfg_t r;
                synth14b_rd_defaults(&r);
                r.m.count_cycles = cc;
                r.m.off_start = os;
                r.m.off_end = oe;
                r.m.edge_jitter = 2;
                r.m.seed = cc * 100u + os * 10u + oe + 1u;
                r.present_load_on = (uint8_t)(oe & 1u);
                r.m.mode = (uint8_t)((cc + os) % 3u);
                uint32_t nw = synth14b_rd_words(&r, g_chr, nc, g_words, MAXW, g_true, NULL);
                CHECK(nw > 100u);
                cross_check(&r.m, nw);
                synth14b_tag_cfg_t t;
                synth14b_tag_defaults(&t);
                t.m.count_cycles = cc;
                t.m.off_start = os;
                t.m.off_end = oe;
                t.bound_jitter = 3;
                t.m.seed = r.m.seed;
                nw = synth14b_tag_words(&t, g_qr, nq, g_words, MAXW, g_true, NULL);
                CHECK(nw > 20u);
                cross_check(&t.m, nw);
            }
        }
    }
    /* the synthesiser's defaults are the PIO formula; START 0..3 late, END
     * within -3..+3 of last high + G_eff (rf_rx_env.pio's claims) */
    synth14b_tag_cfg_t t;
    synth14b_tag_defaults(&t);
    CHECK(t.m.count_cycles == RF_RX_ENV_COUNT_CYCLES && t.m.off_start == RF_RX_ENV_OFFSET_START &&
          t.m.off_end == RF_RX_ENV_OFFSET_END && t.m.gap_cyc == ISO14B_TAG_ENV_GAP_TICKS);
    t.m.mode = SYNTH14B_STEADY;
    for (uint32_t ph = 0; ph < 8u; ph++) {
        static const uint8_t q[6] = { 1, 0, 0, 0, 1, 1 };
        t.start_tick = 1000u + ph;
        uint32_t nw = synth14b_tag_words(&t, q, 6, g_words, MAXW, g_true, NULL);
        /* runs: [0, fall), [rise, ...): words START 0, END, START */
        uint32_t fall = 1000u + ph + 160u, rise = 1000u + ph + 640u;
        CHECKM(nw == 3u && g_true[0] == 0u && g_true[2] >= rise && g_true[2] - rise <= 3u &&
               (int32_t)(g_true[1] - ISO14B_TAG_ENV_GAP_TICKS - (fall - 1u)) >= -3 &&
               (int32_t)(g_true[1] - ISO14B_TAG_ENV_GAP_TICKS - (fall - 1u)) <= 3,
               "ph %u nw %u: %u %u %u", ph, nw, g_true[0], g_true[1], g_true[2]);
    }
}

/* ======================= reader RX decoder ======================= */

typedef struct {
    rf_status_t st;
    uint32_t len;
    iso14b_rx_info_t info;
    uint32_t nw;
} rd_out_t;

static rd_out_t rd_decode_words(const synth14b_rd_cfg_t *s, uint32_t nw, uint8_t *out, uint32_t max)
{
    rd_out_t o;
    o.nw = nw;
    acc_events(&s->m, nw, 0u);
    iso14b_rx_cfg_t c = { CPF, s->m.gap_cyc, 0, 0 };
    o.st = iso14b_rx_decode(g_ev, nw, &c, out, max, &o.len, &o.info);
    return o;
}

static rd_out_t rd_decode(const synth14b_rd_cfg_t *s, const uint8_t *chips, uint32_t nchips,
                          uint8_t *out, uint32_t max)
{
    uint32_t nw = synth14b_rd_words(s, chips, nchips, g_words, MAXW, g_true, NULL);
    return rd_decode_words(s, nw, out, max);
}

/* wire frame -> chips (the codec's encoder when the format is in its
 * range, else the reference); inv: the other subcarrier start phase */
static uint32_t mk_chips(const uint8_t *w, uint32_t n, const synth14b_picc_fmt_t *f, int inv, int ref)
{
    static uint32_t words[ISO14B_PICC_WORDS_MAX(ISO14B_WIRE_MAX)];
    uint32_t nc;
    if (!ref) {
        iso14b_picc_tx_t c = { (uint16_t)f->tr1, (uint16_t)f->sof0, (uint16_t)f->sof1,
                               (uint16_t)f->egt, (uint16_t)f->eof, (uint16_t)f->tail };
        nc = iso14b_picc_chips(w, n, &c, words, ISO14B_PICC_WORDS_MAX(ISO14B_WIRE_MAX));
        CHECK(nc > 0);
        synth14b_unpack(words, nc, g_ch);
    } else {
        nc = synth14b_picc_chips(w, n, f, g_ch, NULL, MAXC);
        CHECK(nc > 0);
    }
    if (inv)
        for (uint32_t k = 0; k + f->tail < nc; k++)
            g_ch[k] ^= 1u;
    return nc;
}

static const synth14b_picc_fmt_t FMT_DEF = { 192, 168, 40, 0, 168, 2 };

/* one frame through the air; checks bytes and info */
static void rd_one(const synth14b_rd_cfg_t *s, const synth14b_picc_fmt_t *f, uint32_t n, int inv,
                   int ref, const char *tag)
{
    uint8_t d[ISO14B_WIRE_MAX], w[ISO14B_WIRE_MAX + 2], out[ISO14B_WIRE_MAX];
    rand_bytes(d, n);
    uint32_t nw = synth14b_frame(d, n, 0, w, sizeof w);
    if (nw > ISO14B_WIRE_MAX)
        nw = ISO14B_WIRE_MAX;
    uint32_t nc = mk_chips(w, nw, f, inv, ref);
    rd_out_t o = rd_decode(s, g_ch, nc, out, sizeof out);
    CHECKM(o.st == RF_OK && o.len == nw && memcmp(out, w, nw) == 0,
           "%s: n %u st %d len %u (mode %u plo %u inv %d skew %d jit %u drift %d)", tag, nw, o.st,
           o.len, s->m.mode, s->present_load_on, inv, s->skew_cyc, s->bound_jitter, s->drift_ppm);
    if (o.st != RF_OK)
        return;
    const uint32_t sk = (uint32_t)(s->skew_cyc < 0 ? -s->skew_cyc : s->skew_cyc);
    const int64_t slack = 4 * CPF + sk + s->bound_jitter + 4 + (s->drift_ppm ? 2 * CPF : 0);
    /* SOF boundary, EOF end (+4..12/fc), learned separation */
    int64_t sof = synth14b_rd_chip_time(s, f->tr1);
    int64_t eof = synth14b_rd_chip_time(s, nc - f->tail);
    CHECKM(i64abs((int64_t)o.info.sof_cyc - sof) <= slack + 4 * CPF, "%s sof %u vs %lld", tag,
           o.info.sof_cyc, (long long)sof);
    /* lost / weak STARTs at the end of the EOF can end the 0 phase up to
     * 2.25 P early (informative value) */
    const int64_t lossy = (s->m.drop_pm || s->m.split_pm || s->stretch_drop_pm) ? 3 * PC : 0;
    CHECKM(i64abs((int64_t)o.info.eof_cyc - (eof + 8 * CPF)) <= slack + 8 * CPF + PC + lossy,
           "%s eof %u vs %lld", tag, o.info.eof_cyc, (long long)eof);
    CHECKM(i64abs((int64_t)o.info.sep_cyc - 8 * CPF) <= (int64_t)sk + CPF + s->bound_jitter,
           "%s sep %u", tag, o.info.sep_cyc);
    CHECK(o.info.lock_cyc < o.info.sof_cyc);
    if (s->m.mode == SYNTH14B_DENSE && s->stretch_drop_pm == 0 && s->m.split_pm == 0 && s->m.drop_pm == 0)
        CHECKM(o.info.inverted == (uint8_t)((s->present_load_on == 0) ^ (inv != 0)), "%s inverted %u", tag,
               o.info.inverted);
}

static void test_rd_matrix(void)
{
    /* comparator mode x polarity x subcarrier start phase x skew x jitter */
    for (uint32_t mode = 0; mode < 2u; mode++)
        for (uint32_t plo = 0; plo < 2u; plo++)
            for (int inv = 0; inv < 2; inv++)
                for (int sk = -2; sk <= 2; sk += 2)
                    for (uint32_t j = 0; j < 2u; j++) {
                        synth14b_rd_cfg_t s;
                        synth14b_rd_defaults(&s);
                        s.m.mode = (uint8_t)mode;
                        s.present_load_on = (uint8_t)plo;
                        s.skew_cyc = sk * (int32_t)CPF;
                        s.bound_jitter = j * CPF;
                        s.m.edge_jitter = j;
                        s.m.edge_phase = rnd() % CPF;
                        s.lead_cyc = (200u + rnd() % 64u) * CPF + rnd() % CPF;
                        s.m.seed = rnd();
                        rd_one(&s, &FMT_DEF, 1u + rnd() % 20u, inv, 0, "matrix");
                    }
}

static void test_rd_formats(void)
{
    /* TR1 80/200 fs, SOF 10/11 + 2/3 etu, EGT 0/1.5/2 etu, EOF 10/11 etu */
    const uint32_t tr1[] = { 160, 400 }, s0[] = { 160, 176 }, s1[] = { 32, 48 },
                   egt[] = { 0, 24, 32 }, eof[] = { 160, 176 };
    for (uint32_t a = 0; a < 2u; a++)
        for (uint32_t b = 0; b < 2u; b++)
            for (uint32_t c = 0; c < 2u; c++)
                for (uint32_t d = 0; d < 3u; d++)
                    for (uint32_t e = 0; e < 2u; e++) {
                        synth14b_picc_fmt_t f = { tr1[a], s0[b], s1[c], egt[d], eof[e], 2 };
                        synth14b_rd_cfg_t s;
                        synth14b_rd_defaults(&s);
                        s.m.mode = (uint8_t)(rnd() & 1u);
                        s.present_load_on = (uint8_t)(rnd() & 1u);
                        s.skew_cyc = ((int32_t)(rnd() % 5u) - 2) * (int32_t)CPF;
                        s.bound_jitter = CPF;
                        s.m.seed = rnd();
                        rd_one(&s, &f, 2u + rnd() % 10u, (int)(rnd() & 1u), (int)(rnd() & 1u), "formats");
                    }
}

static void test_rd_impair(void)
{
    /* duty skew +-2/fc, START jitter +-1/fc, dropped and split runs, drift */
    for (uint32_t i = 0; i < 160u; i++) {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.m.mode = (uint8_t)(i & 1u);
        s.present_load_on = (uint8_t)((i >> 1) & 1u);
        s.skew_cyc = ((int32_t)(rnd() % 5u) - 2) * (int32_t)CPF;
        s.bound_jitter = CPF;
        s.m.edge_jitter = 1u + rnd() % 3u;
        s.m.edge_phase = rnd() % CPF;
        s.m.seed = rnd();
        switch ((i >> 2) % 4u) {
        case 0:
            s.m.drop_pm = 30;                 /* dense: lost carrier edges; sparse: n/a */
            s.stretch_drop_pm = s.m.mode == SYNTH14B_SPARSE ? 8u : 0u;
            break;
        case 1:
            s.m.split_pm = 150;               /* dense: runs split inside the merge range */
            s.stretch_drop_pm = s.m.mode == SYNTH14B_SPARSE ? 8u : 0u;
            break;
        case 2:
            s.drift_ppm = (int32_t)(rnd() % 1001u) - 500;
            break;
        default:
            s.m.drop_pm = 15;
            s.m.split_pm = 60;
            s.drift_ppm = (int32_t)(rnd() % 601u) - 300;
            break;
        }
        rd_one(&s, &FMT_DEF, 1u + rnd() % 62u, (int)((i >> 4) & 1u), 0, "impair");
    }
    /* long frames */
    for (uint32_t i = 0; i < 4u; i++) {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.m.mode = (uint8_t)(i & 1u);
        s.present_load_on = (uint8_t)(i >> 1);
        s.drift_ppm = i & 1u ? 400 : -400;
        s.bound_jitter = CPF;
        s.m.seed = rnd();
        rd_one(&s, &FMT_DEF, 254u, 0, 0, "long");
    }
    /* other env gaps (bench gate §14.2 chooses 3/4/5 fc) */
    for (uint32_t g = 3; g <= 5u; g++) {
        for (uint32_t i = 0; i < 8u; i++) {
            synth14b_rd_cfg_t s;
            synth14b_rd_defaults(&s);
            s.m.gap_cyc = synth14b_geff(g * CPF);
            s.m.mode = (uint8_t)(i & 1u);
            s.present_load_on = (uint8_t)((i >> 1) & 1u);
            /* no duty skew here: G 5/fc bridges a 6/fc absent chip in the meter itself */
            s.bound_jitter = CPF;
            s.skew_cyc = (i & 4u) && g < 5u ? (int32_t)CPF : 0;
            s.m.seed = rnd();
            rd_one(&s, &FMT_DEF, 1u + rnd() % 30u, 0, 0, "gap");
        }
    }
}

/* Statistical sweep (contract §13 lists the impairments one family at a
 * time; this combines them at their extremes). Profile 0 = every §13
 * reader-RX impairment at its limit at once (duty skew exactly +-2/fc,
 * stretch-boundary jitter +-1/fc, carrier-edge jitter, dropped and split
 * runs, +-300 ppm drift). Profile 1 = beyond the contract (edge jitter
 * 3 clk, 2x drops, 2.5x splits, +-1.5/fc boundary jitter, +-500 ppm). A
 * small residual is accepted for both and documented in §15 "S1 as built"
 * (measured: profile 0 0/40000 at 25*fc, 2/40000 at 10*fc; profile 1
 * 0.05 % / 0.19 %); the bounds below are 0.05 % and 0.5 % + 1 frame (the
 * default 1000 frames per profile, fixed seeds, decode all of profile 0).
 * ISO14B_HARSH_N (env) sets the frames per profile / 4 for a long run. */
static void test_rd_harsh(void)
{
    uint32_t nper = 250u;
    const char *e = getenv("ISO14B_HARSH_N");
    if (e != NULL && atoi(e) > 0)
        nper = (uint32_t)atoi(e);
    uint8_t d[40], w[42], out[42];
    for (uint32_t prof = 0; prof < 2u; prof++) {
        uint32_t frames = 0, bad = 0;
        for (uint32_t i = 0; i < 4u * nper; i++) {
            synth14b_rd_cfg_t s;
            synth14b_rd_defaults(&s);
            s.m.mode = (uint8_t)(i & 1u);
            s.present_load_on = (uint8_t)((i >> 1) & 1u);
            s.skew_cyc = (rnd() & 1u ? 2 : -2) * (int32_t)CPF;
            s.m.edge_phase = rnd() % CPF;
            s.m.seed = rnd();
            s.lead_cyc = (200u + rnd() % 64u) * CPF + rnd() % CPF;
            if (prof == 0u) {
                s.bound_jitter = CPF;
                s.m.edge_jitter = 1u + rnd() % 2u;
                s.m.drop_pm = 15;
                s.m.split_pm = 60;
                s.drift_ppm = (int32_t)(rnd() % 601u) - 300;
            } else {
                s.bound_jitter = 3u * CPF / 2u;
                s.m.edge_jitter = 3;
                s.m.drop_pm = 30;
                s.m.split_pm = 150;
                s.stretch_drop_pm = s.m.mode == SYNTH14B_SPARSE ? 8u : 0u;
                s.drift_ppm = (int32_t)(rnd() % 1001u) - 500;
            }
            uint32_t n = 1u + rnd() % 38u;
            rand_bytes(d, n);
            uint32_t nw = synth14b_frame(d, n, 0, w, sizeof w);
            uint32_t nc = mk_chips(w, nw, &FMT_DEF, (int)((i >> 2) & 1u), 0);
            rd_out_t o = rd_decode(&s, g_ch, nc, out, sizeof out);
            frames++;
            if (!(o.st == RF_OK && o.len == nw && memcmp(out, w, nw) == 0)) {
                bad++;
                if (e != NULL && bad <= 10u)
                    printf("harsh p%u frame %u: st %d len %u/%u mode %u plo %u skew %d\n", prof, i, o.st,
                           o.len, nw, s.m.mode, s.present_load_on, s.skew_cyc);
            }
        }
        printf("test_iso14b_codec: harsh profile %u (ratio %d): %u/%u frames failed\n", prof, RF_SYS_PER_FC, bad,
               frames);
        if (prof == 0u)
            CHECKM(bad * 2000u <= frames, "harsh profile 0: %u/%u frames failed", bad, frames);   /* <= 0.05 % */
        else
            CHECKM(bad * 200u <= frames + 200u, "harsh profile 1: %u/%u frames failed", bad, frames);   /* <= 0.5 % + 1 */
    }
}

static void test_rd_window(void)
{
    uint8_t d[64], w[66], out[64];
    /* window opened mid-TR1 (>= 40 periods left), and noise before lock */
    for (uint32_t i = 0; i < 24u; i++) {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.m.mode = (uint8_t)(i & 1u);
        s.present_load_on = (uint8_t)((i >> 1) & 1u);
        s.bound_jitter = CPF;
        s.m.seed = rnd();
        uint32_t n = 3u + rnd() % 10u;
        rand_bytes(d, n);
        uint32_t nw = synth14b_frame(d, n, 0, w, sizeof w);
        synth14b_picc_fmt_t f = { 400, 168, 40, 0, 168, 2 };
        uint32_t nc = mk_chips(w, nw, &f, 0, 0);
        uint32_t skip = 0;
        if (i < 12u) {
            skip = 2u * (rnd() % 150u);       /* 50..200 periods of TR1 left */
            s.lead_cyc = rnd() % (3u * CPF);
        } else {
            s.lead_cyc = 1500u * CPF;
            s.noise_n = 10u + rnd() % 30u;
        }
        rd_out_t o = rd_decode(&s, g_ch + skip, nc - skip, out, sizeof out);
        CHECKM(o.st == RF_OK && o.len == nw && memcmp(out, w, nw) == 0, "window %u: st %d skip %u", i, o.st,
               skip);
    }
    /* window opened at the end of TR1 (lock lands in the SOF) -> FRAMEERR */
    {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.lead_cyc = 0;
        rand_bytes(d, 4);
        uint32_t nw = synth14b_frame(d, 4, 0, w, sizeof w);
        uint32_t nc = mk_chips(w, nw, &FMT_DEF, 0, 0);
        rd_out_t o = rd_decode(&s, g_ch + 180, nc - 180, out, sizeof out);
        CHECK(o.st == RF_FRAMEERR);
    }
    /* noise only, silence, TR1 too short to lock -> NORESP */
    {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.lead_cyc = 3000u * CPF;
        s.noise_n = 60;
        rd_out_t o = rd_decode(&s, g_ch, 0, out, sizeof out);
        CHECK(o.st == RF_NORESP && o.len == 0 && o.info.lock_cyc == 0);
        s.noise_n = 0;
        s.present_load_on = 1;
        o = rd_decode(&s, g_ch, 0, out, sizeof out);
        CHECK(o.st == RF_NORESP);
        synth14b_rd_defaults(&s);
        rand_bytes(d, 4);
        uint32_t nw = synth14b_frame(d, 4, 0, w, sizeof w);
        mk_chips(w, nw, &FMT_DEF, 0, 0);
        o = rd_decode(&s, g_ch, 60, out, sizeof out);    /* 30 periods of TR1, then nothing */
        CHECK(o.st == RF_NORESP);
    }
}

static void test_rd_errors(void)
{
    uint8_t d[64], w[66], out[64];
    synth14b_rd_cfg_t s;
    for (uint32_t pol = 0; pol < 4u; pol++) {
        synth14b_rd_defaults(&s);
        s.m.mode = (uint8_t)(pol & 1u);
        s.present_load_on = (uint8_t)(pol >> 1);
        s.bound_jitter = CPF;
        s.m.seed = rnd();
        rand_bytes(d, 10);
        uint32_t nw = synth14b_frame(d, 10, 0, w, sizeof w);
        /* SOF / EGT out of range (reference encoder) */
        const synth14b_picc_fmt_t badf[] = {
            { 192, 144, 40, 0, 168, 2 },   /* SOF0 9 etu */
            { 192, 192, 40, 0, 168, 2 },   /* SOF0 12 etu */
            { 192, 168, 16, 0, 168, 2 },   /* SOF1 1 etu */
            { 192, 168, 64, 0, 168, 2 },   /* SOF1 4 etu */
            { 192, 168, 40, 64, 168, 2 },  /* EGT 4 etu */
        };
        for (uint32_t i = 0; i < sizeof badf / sizeof badf[0]; i++) {
            uint32_t nc = mk_chips(w, nw, &badf[i], 0, 1);
            rd_out_t o = rd_decode(&s, g_ch, nc, out, sizeof out);
            CHECKM(o.st == RF_FRAMEERR, "pol %u bad fmt %u: st %d", pol, i, o.st);
        }
        {   /* EGT 3 etu: inside egt_max + 1/2 */
            synth14b_picc_fmt_t f = { 192, 168, 40, 48, 168, 2 };
            uint32_t nc = mk_chips(w, nw, &f, 0, 1);
            rd_out_t o = rd_decode(&s, g_ch, nc, out, sizeof out);
            CHECK(o.st == RF_OK && o.len == nw && memcmp(out, w, nw) == 0);
        }
        /* overflow */
        uint32_t nc = mk_chips(w, nw, &FMT_DEF, 0, 0);
        rd_out_t o = rd_decode(&s, g_ch, nc, out, nw - 1u);
        CHECK(o.st == RF_OVERFLOW && o.len == nw - 1u && memcmp(out, w, nw - 1u) == 0);
        o = rd_decode(&s, g_ch, nc, out, nw);
        CHECK(o.st == RF_OK && o.len == nw);
        /* truncated: chips cut inside byte 5, and the capture cut inside the EOF */
        uint32_t cut = FMT_DEF.tr1 + FMT_DEF.sof0 + FMT_DEF.sof1 + 5u * 160u + 70u;
        synth14b_rd_cfg_t t = s;
        t.tail_cyc = 0;
        o = rd_decode(&t, g_ch, cut, out, sizeof out);
        CHECKM(o.st == RF_FRAMEERR && o.len == 5u, "pol %u truncated: st %d len %u", pol, o.st, o.len);
        uint32_t nwords = synth14b_rd_words(&s, g_ch, nc, g_words, MAXW, g_true, NULL);
        int64_t t_mid = synth14b_rd_chip_time(&s, nc - FMT_DEF.tail - 84u);
        uint32_t k = 0;
        while (k < nwords && (int64_t)g_true[k] < t_mid)
            k++;
        o = rd_decode_words(&s, k, out, sizeof out);
        CHECKM(o.st == RF_FRAMEERR && o.len == nw, "pol %u EOF cut: st %d len %u", pol, o.st, o.len);
        /* EOF followed by the subcarrier in logic 1 (not stopped) */
        nc = mk_chips(w, nw, &(synth14b_picc_fmt_t){ 192, 168, 40, 0, 168, 0 }, 0, 1);
        for (uint32_t j = 0; j < 160u; j++, nc++)
            g_ch[nc] = (uint8_t)((nc & 1u) == 0u);
        o = rd_decode(&s, g_ch, nc, out, sizeof out);
        CHECKM(o.st == RF_FRAMEERR, "pol %u no subcarrier stop: st %d", pol, o.st);
        /* a stop bit 0 inside a character: no EOF */
        nc = mk_chips(w, nw, &FMT_DEF, 0, 1);
        uint32_t sb = FMT_DEF.tr1 + FMT_DEF.sof0 + FMT_DEF.sof1 + 3u * 160u + 144u;
        for (uint32_t j = 0; j < 16u; j++)
            g_ch[sb + j] ^= 1u;
        o = rd_decode(&s, g_ch, nc, out, sizeof out);
        CHECKM(o.st == RF_FRAMEERR && o.len == 3u, "pol %u stop bit 0: st %d len %u", pol, o.st, o.len);
    }
    /* bad arguments */
    uint32_t len = 7;
    iso14b_rx_info_t info;
    iso14b_rx_cfg_t c = { 0, 0, 0, 0 };
    CHECK(iso14b_rx_decode(NULL, 0, &c, out, 8, &len, &info) == RF_PARAM && len == 0);
    CHECK(iso14b_rx_decode(g_ev, 0, NULL, out, 8, &len, &info) == RF_PARAM);
    CHECK(iso14b_rx_decode(g_ev, 0, &c, NULL, 8, &len, &info) == RF_PARAM);
    CHECK(iso14b_rx_decode(g_ev, 0, &c, out, 8, NULL, &info) == RF_PARAM);
    CHECK(iso14b_rx_decode(g_ev, 0, &c, out, 8, &len, NULL) == RF_NORESP);
    const iso14b_rx_cfg_t huge = { .cycles_per_fc = UINT32_MAX };
    len = 7u;
    CHECK(iso14b_rx_decode(g_ev, 1, &huge, out, 8, &len, &info) == RF_PARAM && len == 0u);
    const iso14b_rx_cfg_t long_gap = { .egt_max_etu = UINT32_MAX };
    len = 7u;
    CHECK(iso14b_rx_decode(g_ev, 1, &long_gap, out, 8, &len, NULL) == RF_PARAM && len == 0u);
    /* cfg zeros = defaults */
    synth14b_rd_defaults(&s);
    rand_bytes(d, 6);
    uint32_t nw = synth14b_frame(d, 6, 0, w, sizeof w);
    uint32_t nc = mk_chips(w, nw, &FMT_DEF, 0, 0);
    uint32_t nwords = synth14b_rd_words(&s, g_ch, nc, g_words, MAXW, g_true, NULL);
    acc_events(&s.m, nwords, 0u);
    CHECK(iso14b_rx_decode(g_ev, nwords, &c, out, sizeof out, &len, NULL) == RF_OK && len == nw &&
          memcmp(out, w, nw) == 0);
    /* times near the 2^32 wrap */
    acc_events(&s.m, nwords, 0xFFFF0000u);
    CHECK(iso14b_rx_decode(g_ev, nwords, &c, out, sizeof out, &len, &info) == RF_OK && len == nw &&
          memcmp(out, w, nw) == 0);
    /* a lock_periods larger than TR1 -> NORESP... unless the SOF locks: FRAMEERR */
    acc_events(&s.m, nwords, 0u);
    iso14b_rx_cfg_t c2 = { CPF, 0, 100, 0 };
    rf_status_t st = iso14b_rx_decode(g_ev, nwords, &c2, out, sizeof out, &len, &info);
    CHECK(st == RF_NORESP || st == RF_FRAMEERR);
}

/* [D-S1.5] deterministic: dense comparator, duty skew +-2/fc, both
 * polarities. The 3rd SOF-0 START is moved late, to 1/fc after the next A
 * grid point (sure class A: lost carrier edges at its run's start). In the
 * 4-confirm TR1 -> SOF flip, after 2 B STARTs, it must be skipped: the SOF
 * boundary is the same as without it (else it moves 4 P late). */
static void test_rd_outlier(void)
{
    uint8_t d[8], w[10], out[10];
    for (uint32_t i = 0; i < 8u; i++) {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.present_load_on = (uint8_t)(i & 1u);
        s.skew_cyc = (i & 2u ? 2 : -2) * (int32_t)CPF;
        s.m.edge_phase = rnd() % CPF;
        s.m.seed = rnd();
        s.lead_cyc = (200u + rnd() % 64u) * CPF + rnd() % CPF;
        rand_bytes(d, 6);
        uint32_t nw = synth14b_frame(d, 6, 0, w, sizeof w);
        uint32_t nc = mk_chips(w, nw, &FMT_DEF, (int)((i >> 2) & 1u), 0);
        uint32_t nwords = synth14b_rd_words(&s, g_ch, nc, g_words, MAXW, g_true, NULL);
        acc_events(&s.m, nwords, 0u);
        iso14b_rx_cfg_t c = { CPF, s.m.gap_cyc, 0, 0 };
        uint32_t len = 0;
        iso14b_rx_info_t i0, i1;
        CHECK(iso14b_rx_decode(g_ev, nwords, &c, out, sizeof out, &len, &i0) == RF_OK && len == nw &&
              memcmp(out, w, nw) == 0);
        /* ka = last START before the SOF (class A), kb = the 3rd START after it */
        const uint32_t T = (uint32_t)synth14b_rd_chip_time(&s, FMT_DEF.tr1);
        uint32_t ka = 0, kb = 0, nb = 0;
        for (uint32_t k = 0; k < nwords; k++) {
            if (!g_ev[k].start)
                continue;
            if (g_ev[k].t < T + CPF) {
                ka = k;
            } else if (++nb == 3u) {
                kb = k;
                break;
            }
        }
        CHECK(nb == 3u && kb + 1u < nwords && !g_ev[kb + 1u].start);
        const uint32_t ta = g_ev[ka].t, old = g_ev[kb].t;
        const uint32_t nt = ta + PC * ((old - ta + PC - 1u) / PC) + CPF;
        CHECKM(nt > old + 6u * CPF && nt + CPF < g_ev[kb + 1u].t, "outlier %u: %u %u %u", i, old, nt,
               g_ev[kb + 1u].t);
        g_ev[kb].t = nt;
        len = 0;
        rf_status_t st = iso14b_rx_decode(g_ev, nwords, &c, out, sizeof out, &len, &i1);
        CHECKM(st == RF_OK && len == nw && memcmp(out, w, nw) == 0, "outlier %u: st %d len %u", i, st, len);
        CHECKM(i1.sof_cyc == i0.sof_cyc && i64abs((int64_t)i1.sof_cyc - T) <= 7 * (int64_t)CPF,
               "outlier %u: sof %u (without %u, true %u)", i, i1.sof_cyc, i0.sof_cyc, T);
    }
}

/* [D-S1.4] deterministic: two consecutive STARTs in a 2-etu PICC EGT (class
 * A) are moved 5/fc late, 3/fc from the B centre (> 2.5/fc: weak). They
 * must be ignored; were they sure they would be a confirmed flip, i.e. a
 * start bit ~1 etu early (FRAMEERR). Skew 0, both polarities and phases. */
static void test_rd_weak(void)
{
    const synth14b_picc_fmt_t f = { 192, 168, 40, 32, 168, 2 };
    uint8_t d[8], w[10], out[10];
    for (uint32_t i = 0; i < 4u; i++) {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.present_load_on = (uint8_t)(i & 1u);
        s.m.edge_phase = rnd() % CPF;
        s.m.seed = rnd();
        rand_bytes(d, 3);
        uint32_t nw = synth14b_frame(d, 3, 0, w, sizeof w);
        uint32_t nc = mk_chips(w, nw, &f, (int)(i >> 1), 0);
        uint32_t nwords = synth14b_rd_words(&s, g_ch, nc, g_words, MAXW, g_true, NULL);
        acc_events(&s.m, nwords, 0u);
        iso14b_rx_cfg_t c = { CPF, s.m.gap_cyc, 0, 0 };
        uint32_t len = 0;
        CHECK(iso14b_rx_decode(g_ev, nwords, &c, out, sizeof out, &len, NULL) == RF_OK && len == nw &&
              memcmp(out, w, nw) == 0);
        /* 6 periods into the EGT after byte 0 */
        const uint32_t g0 = (uint32_t)synth14b_rd_chip_time(&s, f.tr1 + f.sof0 + f.sof1 + 160u + 12u);
        uint32_t k = 0;
        while (k < nwords && !(g_ev[k].start && g_ev[k].t >= g0))
            k++;
        for (uint32_t m = 0; m < 2u; m++, k += 2u) {
            CHECK(k + 1u < nwords && g_ev[k].start && !g_ev[k + 1u].start &&
                  g_ev[k + 1u].t > g_ev[k].t + 6u * CPF);
            if (k + 1u >= nwords)
                break;
            g_ev[k].t += 5u * CPF;
        }
        len = 0;
        rf_status_t st = iso14b_rx_decode(g_ev, nwords, &c, out, sizeof out, &len, NULL);
        CHECKM(st == RF_OK && len == nw && memcmp(out, w, nw) == 0, "weak %u: st %d len %u", i, st, len);
    }
}

/* §5.3 step 7: >= 9.5 etu of 0 [O-S1.10] (to one subcarrier period), and
 * zero bytes -> FRAMEERR. EOF 146 / 148 chips (9.125 / 9.25 etu) ->
 * FRAMEERR, 152 / 154 / 160 -> OK (150 = 9.375 etu: either); a capture cut
 * 9.25 etu into a 10.5-etu EOF -> FRAMEERR, 9.75 etu -> OK. Every
 * comparator mode, polarity and phase, skew +-2/fc, jitter. */
static void test_rd_eof_min(void)
{
    uint8_t d[8], w[10], out[10];
    for (uint32_t i = 0; i < 16u; i++) {
        synth14b_rd_cfg_t s;
        synth14b_rd_defaults(&s);
        s.m.mode = (uint8_t)(i & 1u);
        s.present_load_on = (uint8_t)((i >> 1) & 1u);
        const int inv = (int)((i >> 2) & 1u);
        s.skew_cyc = (i & 8u ? 2 : -2) * (int32_t)CPF;
        s.bound_jitter = CPF;
        s.m.edge_jitter = 1;
        s.m.edge_phase = rnd() % CPF;
        s.m.seed = rnd();
        rand_bytes(d, 5);
        uint32_t nw = synth14b_frame(d, 5, 0, w, sizeof w);
        const uint32_t eofs[] = { 146, 148, 152, 154, 160 };
        for (uint32_t j = 0; j < sizeof eofs / sizeof eofs[0]; j++) {
            synth14b_picc_fmt_t f = { 192, 168, 40, 0, eofs[j], 2 };
            uint32_t nc = mk_chips(w, nw, &f, inv, 1);
            rd_out_t o = rd_decode(&s, g_ch, nc, out, sizeof out);
            if (eofs[j] >= 152u)
                CHECKM(o.st == RF_OK && o.len == nw && memcmp(out, w, nw) == 0, "eof %u chips (%u): st %d",
                       eofs[j], i, o.st);
            else
                CHECKM(o.st == RF_FRAMEERR && o.len == nw, "eof %u chips (%u): st %d len %u", eofs[j], i, o.st,
                       o.len);
        }
        /* capture cut inside a 10.5-etu EOF */
        uint32_t nc = mk_chips(w, nw, &FMT_DEF, inv, 0);
        uint32_t nwords = synth14b_rd_words(&s, g_ch, nc, g_words, MAXW, g_true, NULL);
        const uint32_t e0 = nc - FMT_DEF.tail - FMT_DEF.eof;
        for (uint32_t j = 0; j < 2u; j++) {
            const int64_t tc = synth14b_rd_chip_time(&s, e0 + (j ? 156u : 148u));
            uint32_t k = 0;
            while (k < nwords && (int64_t)g_true[k] < tc)
                k++;
            rd_out_t o = rd_decode_words(&s, k, out, sizeof out);
            if (j)
                CHECKM(o.st == RF_OK && o.len == nw && memcmp(out, w, nw) == 0, "eof cut 9.75 (%u): st %d", i,
                       o.st);
            else
                CHECKM(o.st == RF_FRAMEERR && o.len == nw, "eof cut 9.25 (%u): st %d len %u", i, o.st, o.len);
        }
        /* zero bytes: SOF directly followed by the EOF */
        nc = mk_chips(w, 0, &FMT_DEF, inv, 1);
        rd_out_t o = rd_decode(&s, g_ch, nc, out, sizeof out);
        CHECKM(o.st == RF_FRAMEERR && o.len == 0, "zero bytes (%u): st %d len %u", i, o.st, o.len);
    }
}

/* ======================= tag RX decoder ======================= */

typedef struct {
    iso14b_dec_res_t res;   /* last result (DONE / ERR / MORE) */
    rf_status_t st;
    uint32_t len, t_rise, t_f;
    int eofs, dones;
    uint32_t eof_now, done_now;
} tag_out_t;

/* the engine's loop (§11): words appear at their push ticks (rf_rx_env.pio:
 * START prefix sum = push - 2, END = push + 3), a fall is T_END - G_eff,
 * _idle(now) every `step` ticks while the FIFO is empty. Times are offset
 * by `origin` (wrap tests). */
static tag_out_t tag_feed(const synth14b_meter_t *m, uint32_t nw, uint32_t end, uint8_t *buf, uint32_t max,
                          const iso14b_tag_dec_cfg_t *dc, uint32_t step, uint32_t origin,
                          iso14b_tag_dec_t *dout)
{
    tag_out_t o;
    memset(&o, 0, sizeof o);
    iso14b_tag_dec_t d;
    iso14b_tag_dec_start(&d, dc, buf, max);
    acc_events(m, nw, origin);
    uint32_t now = origin;
    iso14b_dec_res_t r = ISO14B_DEC_MORE;
#define NOTE(rr, nn) do { iso14b_dec_res_t r_ = (rr); \
        if (r_ == ISO14B_DEC_EOF) { o.eofs++; o.eof_now = (nn); o.t_f = d.t_ref; } \
        else if (r_ == ISO14B_DEC_DONE) { if (!o.dones++) o.done_now = (nn); } \
        if (r_ != ISO14B_DEC_EOF) r = r_; } while (0)
    for (uint32_t i = 0; i < nw && r != ISO14B_DEC_DONE && r != ISO14B_DEC_ERR; i++) {
        const iso14b_env_ev_t *e = &g_ev[i];
        uint32_t push = e->start ? e->t + 2u : e->t - 3u;
        while ((int32_t)(push - (now + step)) >= 0 && r != ISO14B_DEC_DONE && r != ISO14B_DEC_ERR) {
            now += step;
            NOTE(iso14b_tag_dec_idle(&d, now), now);
        }
        if (r == ISO14B_DEC_DONE || r == ISO14B_DEC_ERR)
            break;
        if ((int32_t)(push - now) > 0)
            now = push;
        uint32_t t = e->start ? e->t : e->t - m->gap_cyc;
        NOTE(iso14b_tag_dec_edge(&d, t, e->start != 0), now);
    }
    while ((int32_t)(end + origin + 20000u - now) > 0 && r != ISO14B_DEC_DONE && r != ISO14B_DEC_ERR) {
        now += step;
        NOTE(iso14b_tag_dec_idle(&d, now), now);
    }
#undef NOTE
    /* sticky after DONE / ERR */
    if (r == ISO14B_DEC_DONE || r == ISO14B_DEC_ERR) {
        iso14b_dec_res_t r2 = iso14b_tag_dec_idle(&d, now + 100000u);
        iso14b_dec_res_t r3 = iso14b_tag_dec_edge(&d, now + 100001u, true);
        CHECK(r2 == r && r3 == r);
    }
    o.res = r;
    o.st = iso14b_tag_dec_result(&d, &o.len, &o.t_rise);
    if (dout)
        *dout = d;
    return o;
}

static tag_out_t tag_run(const synth14b_tag_cfg_t *s, const uint8_t *q, uint32_t nq, uint8_t *buf,
                         uint32_t max, const iso14b_tag_dec_cfg_t *dc, uint32_t step)
{
    uint32_t end;
    uint32_t nw = synth14b_tag_words(s, q, nq, g_words, MAXW, g_true, &end);
    CHECK(nw > 0);
    return tag_feed(&s->m, nw, end, buf, max, dc, step, 0u, NULL);
}

/* a frame with these PCD timings; returns nq, *eof_q = first EOF unit */
static uint32_t tag_frame(const uint8_t *w, uint32_t n, uint32_t sl, uint32_t sh, uint32_t egt,
                          uint32_t eof, uint32_t *eof_q)
{
    uint32_t nq = synth14b_pcd_q(w, n, sl, sh, egt, eof, g_q, MAXQ);
    CHECK(nq > 0);
    if (eof_q)
        *eof_q = nq - eof;
    return nq;
}

static void tag_expect_ok(const synth14b_tag_cfg_t *s, const uint8_t *w, uint32_t n, uint32_t nq,
                          uint32_t step, const char *tag)
{
    uint8_t buf[ISO14B_WIRE_MAX];
    tag_out_t o = tag_run(s, g_q, nq, buf, sizeof buf, NULL, step);
    CHECKM(o.res == ISO14B_DEC_DONE && o.st == RF_OK && o.len == n && memcmp(buf, w, n) == 0 &&
           o.eofs == 1 && o.dones == 1,
           "%s: n %u res %d st %d len %u eofs %d", tag, n, o.res, o.st, o.len, o.eofs);
    if (o.res != ISO14B_DEC_DONE)
        return;
    int64_t rise = synth14b_tag_q_time(s, nq);
    int64_t dr = (int64_t)o.t_rise - rise;
    CHECKM(dr >= -(int64_t)s->bound_jitter && dr <= (int64_t)s->bound_jitter + 8, "%s: t_eof_rise %u vs %lld",
           tag, o.t_rise, (long long)rise);
    /* EOF before the rise, never before 9.5 etu after the EOF fall */
    CHECK((int32_t)(o.eof_now - o.t_f) >= (int32_t)(19u * ET / 2u));
    CHECK((int32_t)(o.done_now - o.eof_now) >= 0);
}

static void test_tag_bytes(void)
{
    uint8_t w[64];
    synth14b_tag_cfg_t s;
    synth14b_tag_defaults(&s);
    /* every byte value: 1-byte frames, and 4 x 64 bytes */
    for (uint32_t b = 0; b < 256u; b++) {
        w[0] = (uint8_t)b;
        s.m.seed = b + 1u;
        uint32_t nq = tag_frame(w, 1, 42, 10, 0, 42, NULL);
        tag_expect_ok(&s, w, 1, nq, 37, "byte");
    }
    for (uint32_t k = 0; k < 4u; k++) {
        for (uint32_t i = 0; i < 64u; i++)
            w[i] = (uint8_t)(k * 64u + i);
        s.m.mode = (uint8_t)(k & 1u ? SYNTH14B_STEADY : SYNTH14B_DENSE);
        uint32_t nq = tag_frame(w, 64, 42, 10, 0, 42, NULL);
        tag_expect_ok(&s, w, 64, nq, 16, "all bytes");
    }
    /* frames of 1..64 bytes, random PCD timings in range, jitter, drift */
    for (uint32_t n = 1; n <= 64u; n++) {
        synth14b_tag_defaults(&s);
        rand_bytes(w, n);
        s.bound_jitter = 3;
        s.drift_ppm = (int32_t)(rnd() % 1001u) - 500;
        s.m.mode = (uint8_t)(n % 3u == 0 ? SYNTH14B_STEADY : SYNTH14B_DENSE);
        s.m.edge_jitter = 1;
        s.m.seed = rnd();
        s.start_tick = 500u + rnd() % 4000u;
        uint32_t nq = tag_frame(w, n, 40u + rnd() % 5u, 8u + rnd() % 5u, rnd() % 25u, 40u + rnd() % 5u, NULL);
        tag_expect_ok(&s, w, n, nq, 1u + rnd() % 64u, "len");
    }
}

static void test_tag_bounds(void)
{
    uint8_t w[8] = { 0x05, 0x00, 0x08, 0x39, 0x73 };
    uint8_t buf[16];
    synth14b_tag_cfg_t s;
    synth14b_tag_defaults(&s);
    s.bound_jitter = 2;
    /* SOF low 9.5..11.5 etu, SOF high 1.5..3.5 etu: +-20 ticks around each
     * bound (a glitch moves the edge inside a Q unit), no jitter */
    s.bound_jitter = 0;
    for (uint32_t i = 0; i < 8u; i++) {
        const int high = (i >> 2) & 1u;           /* 0: SOF low bound, 1: SOF high bound */
        const int upper = (i >> 1) & 1u;          /* lower / upper bound */
        const int inside = i & 1u;
        /* SOF low: 38 Q (9.5) / 46 Q (11.5); SOF high: 6 Q (1.5) / 14 Q (3.5) */
        uint32_t sl = high ? 42u : (upper ? 46u : 38u), sh = high ? (upper ? 14u : 6u) : 10u;
        uint32_t nq = tag_frame(w, 5, sl, sh, 0, 42, NULL);
        /* the edge between the SOF low and high (high = 0) or the SOF high and the start bit */
        uint32_t edge_q = high ? sl + sh : sl;
        uint32_t et = (uint32_t)synth14b_tag_q_time(&s, edge_q);
        int longer = upper ? !inside : inside;    /* lengthen the measured part? */
        synth14b_glitch_t g;
        if (!high)
            g = longer ? (synth14b_glitch_t){ et, 20, 0 } : (synth14b_glitch_t){ et - 20u, 20, 1 };
        else
            g = longer ? (synth14b_glitch_t){ et, 20, 1 } : (synth14b_glitch_t){ et - 20u, 20, 0 };
        s.gl = &g;
        s.ngl = 1;
        if (inside) {
            tag_expect_ok(&s, w, 5, nq, 23, "sof bound");
        } else {
            tag_out_t o = tag_run(&s, g_q, nq, buf, sizeof buf, NULL, 23);
            CHECKM(o.res == ISO14B_DEC_MORE && o.st == RF_NORESP && o.eofs == 0, "sof bound %u: res %d", i, o.res);
        }
    }
    s.gl = NULL;
    s.ngl = 0;
    s.bound_jitter = 2;
    for (uint32_t i = 0; i < 4u; i++) {
        const uint32_t sl_ok[] = { 39, 40, 44, 45 }, sh_ok[] = { 7, 8, 12, 13 };
        tag_expect_ok(&s, w, 5, tag_frame(w, 5, sl_ok[i], 10, 0, 42, NULL), 23, "sof low");
        tag_expect_ok(&s, w, 5, tag_frame(w, 5, 42, sh_ok[i], 0, 42, NULL), 23, "sof high");
    }
    /* well outside: no frame at all (HUNT) */
    const uint32_t sl_bad[] = { 36, 37, 47, 48 }, sh_bad[] = { 4, 5, 15, 16 };
    for (uint32_t i = 0; i < 4u; i++) {
        tag_out_t o = tag_run(&s, g_q, tag_frame(w, 5, sl_bad[i], 10, 0, 42, NULL), buf, sizeof buf, NULL, 23);
        CHECKM(o.res == ISO14B_DEC_MORE && o.st == RF_NORESP && o.eofs == 0, "sof low %u: res %d",
               sl_bad[i], o.res);
        o = tag_run(&s, g_q, tag_frame(w, 5, 42, sh_bad[i], 0, 42, NULL), buf, sizeof buf, NULL, 23);
        CHECKM(o.res == ISO14B_DEC_MORE && o.st == RF_NORESP && o.eofs == 0, "sof high %u: res %d",
               sh_bad[i], o.res);
    }
    /* EOF: 9.75..11.75 etu -> DONE (EOF recognised at 9.5 etu) */
    const uint32_t eof_ok[] = { 39, 40, 44, 47 };
    for (uint32_t i = 0; i < 4u; i++)
        tag_expect_ok(&s, w, 5, tag_frame(w, 5, 42, 10, 0, eof_ok[i], NULL), 11, "eof");
    /* EOF of 9 etu: a 00 byte then no start bit -> ERR; 12.25 etu: EOF then ERR */
    {
        tag_out_t o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 0, 36, NULL), buf, sizeof buf, NULL, 11);
        CHECK(o.res == ISO14B_DEC_ERR && o.st == RF_FRAMEERR && o.eofs == 0 && o.len == 6 && buf[5] == 0);
        o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 0, 49, NULL), buf, sizeof buf, NULL, 11);
        CHECK(o.res == ISO14B_DEC_ERR && o.st == RF_FRAMEERR && o.eofs == 1 && o.len == 5 && o.t_rise == 0);
    }
    /* zero bytes: SOF directly followed by the EOF (an all-0 character, no byte) */
    {
        tag_out_t o = tag_run(&s, g_q, tag_frame(w, 0, 42, 10, 0, 42, NULL), buf, sizeof buf, NULL, 11);
        CHECKM(o.res == ISO14B_DEC_ERR && o.st == RF_FRAMEERR && o.eofs == 0 && o.len == 0,
               "tag zero bytes: res %d st %d eofs %d len %u", o.res, o.st, o.eofs, o.len);
    }
    /* EGT 0..6 etu (24 Q) accepted with the default 7; 7.75 etu not */
    for (uint32_t egt = 0; egt <= 24u; egt++)
        tag_expect_ok(&s, w, 5, tag_frame(w, 5, 42, 10, egt, 42, NULL), 29, "egt");
    {
        tag_out_t o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 31, 42, NULL), buf, sizeof buf, NULL, 29);
        CHECK(o.res == ISO14B_DEC_ERR && o.st == RF_FRAMEERR && o.len == 1);
        iso14b_tag_dec_cfg_t dc = { 0, 2, 0 };              /* egt_max 2: limit 2.5 etu */
        o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 9, 42, NULL), buf, sizeof buf, &dc, 29);
        CHECK(o.res == ISO14B_DEC_DONE && o.st == RF_OK && o.len == 5);
        o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 11, 42, NULL), buf, sizeof buf, &dc, 29);
        CHECK(o.res == ISO14B_DEC_ERR && o.st == RF_FRAMEERR);
    }
    /* overflow */
    {
        tag_out_t o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 0, 42, NULL), buf, 4, NULL, 29);
        CHECK(o.res == ISO14B_DEC_ERR && o.st == RF_OVERFLOW && o.len == 4 && memcmp(buf, w, 4) == 0);
        o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 0, 42, NULL), buf, 5, NULL, 29);
        CHECK(o.res == ISO14B_DEC_DONE && o.st == RF_OK && o.len == 5);
        o = tag_run(&s, g_q, tag_frame(w, 5, 42, 10, 0, 42, NULL), NULL, 5, NULL, 29);
        CHECK(o.res == ISO14B_DEC_ERR && o.st == RF_OVERFLOW && o.len == 0);
    }
}

static void test_tag_eof_timing(void)
{
    /* polled every tick: EOF exactly when the low has lasted 9.5 etu + the
     * rise latency allowance (<= t_f + 9.5 etu + 4 ticks), DONE after the
     * rise is confirmed */
    uint8_t w[8], buf[8];
    for (uint32_t i = 0; i < 6u; i++) {
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        s.bound_jitter = i;
        s.m.mode = (uint8_t)(i & 1u ? SYNTH14B_STEADY : SYNTH14B_DENSE);
        s.m.seed = rnd();
        uint32_t n = 1u + i;
        rand_bytes(w, n);
        uint32_t eof_q;
        uint32_t nq = tag_frame(w, n, 42, 10, 0, 40u + (i % 3u) * 2u, &eof_q);
        tag_out_t o = tag_run(&s, g_q, nq, buf, sizeof buf, NULL, 1);
        CHECK(o.res == ISO14B_DEC_DONE && o.eofs == 1 && o.len == n && memcmp(buf, w, n) == 0);
        CHECKM(o.eof_now == o.t_f + 19u * ET / 2u + ISO14B_TAG_DEC_LAG_TICKS, "eof %u t_f %u", o.eof_now, o.t_f);
        /* t_f = the EOF fall as reported (END - G_eff: within the jitter + a carrier cycle) */
        int64_t fall = synth14b_tag_q_time(&s, eof_q);
        CHECKM(i64abs((int64_t)o.t_f - fall) <= (int64_t)i + 6, "t_f %u fall %lld", o.t_f, (long long)fall);
        /* §13 against the true fall: EOF no later than fall + 9.5 etu + 4
         * ticks, plus the meter's END quantisation (+3) and the jitter */
        CHECKM((int64_t)o.eof_now - fall <= (int64_t)(19u * ET / 2u) + 4 + 3 + (int64_t)i, "eof %u fall %lld",
               o.eof_now, (long long)fall);
        CHECKM((int64_t)o.eof_now - fall >= (int64_t)(19u * ET / 2u) - 3 - (int64_t)i, "eof %u early, fall %lld",
               o.eof_now, (long long)fall);
        CHECK(o.done_now - o.t_rise <= ISO14B_TAG_RX_SPIKE_TICKS + ISO14B_TAG_ENV_GAP_TICKS +
                                       ISO14B_TAG_DEC_LAG_TICKS + 1u);
    }
}

static void test_tag_spikes(void)
{
    uint8_t w[16], buf[16];
    for (uint32_t i = 0; i < 48u; i++) {
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        s.bound_jitter = 2;
        s.m.mode = (uint8_t)(i & 1u ? SYNTH14B_STEADY : SYNTH14B_DENSE);
        s.m.seed = rnd();
        uint32_t n = 6u;
        rand_bytes(w, n);
        w[2] = 0x00;                                   /* a 9-etu low */
        w[3] = 0xFF;                                   /* a 9-etu high */
        uint32_t eof_q;
        uint32_t nq = tag_frame(w, n, 42, 10, 0, 42, &eof_q);
        /* spikes: short highs in lows (SOF low, the 00 byte, the EOF) and
         * short lows in highs (SOF high, the FF byte), some on sample points */
        synth14b_glitch_t gl[8];
        const uint32_t base = s.start_tick;
        const uint32_t c2 = base + (42u + 10u + 2u * 40u) * 160u;  /* byte 2 start bit */
        const uint32_t c3 = c2 + 40u * 160u;
        gl[0] = (synth14b_glitch_t){ base + 1000u + rnd() % 4000u, 10u + rnd() % 140u, 1 };
        gl[1] = (synth14b_glitch_t){ c2 + 640u + rnd() % 2000u, 10u + rnd() % 140u, 1 };   /* bits 1..4 */
        gl[2] = (synth14b_glitch_t){ (uint32_t)synth14b_tag_q_time(&s, eof_q) + 700u + rnd() % 5000u,
                                     10u + rnd() % 140u, 1 };
        gl[3] = (synth14b_glitch_t){ base + 42u * 160u + 300u + rnd() % 600u, 20u + rnd() % 130u, 0 };
        gl[4] = (synth14b_glitch_t){ c3 + 640u + rnd() % 2000u, 20u + rnd() % 130u, 0 };
        /* on a sample point, apart from the ones above by > G_eff + spike (else
         * the meter joins two short highs into one long one) */
        gl[5] = (synth14b_glitch_t){ c2 + 640u * (5u + rnd() % 4u) + 320u - 70u, 140u, 1 };
        gl[6] = (synth14b_glitch_t){ c3 + 640u * (5u + rnd() % 4u) + 320u - 70u, 140u, 0 };
        s.gl = gl;
        s.ngl = 7;
        tag_out_t o = tag_run(&s, g_q, nq, buf, sizeof buf, NULL, 1u + rnd() % 40u);
        CHECKM(o.res == ISO14B_DEC_DONE && o.st == RF_OK && o.len == n && memcmp(buf, w, n) == 0,
               "spikes %u: res %d st %d len %u", i, o.res, o.st, o.len);
        int64_t rise = synth14b_tag_q_time(&s, nq);
        CHECK(i64abs((int64_t)o.t_rise - rise) <= 12);
    }
    /* a spike of >= spike_ticks inside the SOF low breaks the SOF: no frame */
    {
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        w[0] = 0x50;
        uint32_t nq = tag_frame(w, 1, 42, 10, 0, 42, NULL);
        synth14b_glitch_t g = { s.start_tick + 3000u, 400u, 1 };
        s.gl = &g;
        s.ngl = 1;
        tag_out_t o = tag_run(&s, g_q, nq, buf, sizeof buf, NULL, 17);
        CHECK(o.res == ISO14B_DEC_MORE && o.eofs == 0);
    }
}

/* [O-S1.8, 15693 S4 probe] a high seen by one meter sample inside a low reports its fall (END - G_eff, 0..3
 * early) up to 6 ticks BEFORE its rise (START, 0..3 late). Before the fix (spike window 0..spike-1, unsigned)
 * such a spike escaped the filter: inside the SOF low the frame was lost, inside the EOF low the frame ended
 * ERR or DONE with t_eof_rise at the spike (an answer before TR0). Probe at both ratios, 400 runs per case:
 * SOF low up to 160 / 400 lost, EOF low up to 11 / 400 wrong and 150 early DONEs with the injected pairs;
 * 0 after. (a) synthesised highs of 1..6 ticks; (b) an injected (rise r, fall r - k) pair, k = 1..6. */
typedef struct { uint32_t t, push; uint8_t start; } bk_ev_t;
static bk_ev_t g_bk[MAXW + 2u];

static tag_out_t bk_feed(uint32_t ne, uint32_t end, uint8_t *buf, uint32_t max, uint32_t step)
{
    tag_out_t o;
    memset(&o, 0, sizeof o);
    iso14b_tag_dec_t d;
    iso14b_tag_dec_start(&d, NULL, buf, max);
    uint32_t now = 0;
    iso14b_dec_res_t r = ISO14B_DEC_MORE;
#define BK_FIN (r == ISO14B_DEC_DONE || r == ISO14B_DEC_ERR)
#define BK_NOTE(x) do { iso14b_dec_res_t r_ = (x); if (r_ == ISO14B_DEC_EOF) o.eofs++; else r = r_; } while (0)
    for (uint32_t i = 0; i < ne && !BK_FIN; i++) {
        while ((int32_t)(g_bk[i].push - (now + step)) >= 0 && !BK_FIN) {
            now += step;
            BK_NOTE(iso14b_tag_dec_idle(&d, now));
        }
        if (BK_FIN)
            break;
        if ((int32_t)(g_bk[i].push - now) > 0)
            now = g_bk[i].push;
        BK_NOTE(iso14b_tag_dec_edge(&d, g_bk[i].t, g_bk[i].start != 0));
    }
    while ((int32_t)(end + 20000u - now) > 0 && !BK_FIN) {
        now += step;
        BK_NOTE(iso14b_tag_dec_idle(&d, now));
    }
#undef BK_NOTE
#undef BK_FIN
    o.res = r;
    o.st = iso14b_tag_dec_result(&d, &o.len, &o.t_rise);
    return o;
}

static void test_tag_spikes_backward(void)
{
    static const uint8_t w[6] = { 0x05, 0x00, 0x00, 0xFF, 0x08, 0x39 };
    uint8_t buf[16];
    uint32_t bad = 0, early = 0, runs = 0;
    for (uint32_t inj = 0; inj < 2u; inj++)
    for (uint32_t len = 1; len <= 6u; len++)
    for (uint32_t region = 0; region < 3u; region++)
    for (uint32_t k = 0; k < 40u; k++) {
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        s.m.mode = (uint8_t)(k & 1u ? SYNTH14B_STEADY : SYNTH14B_DENSE);
        s.m.seed = rnd();
        const uint32_t nq = tag_frame(w, 6, 42, 10, 0, 42, NULL);
        const uint32_t c1 = s.start_tick + (42u + 10u + 40u) * 160u;   /* byte 1 (00) start bit */
        const int64_t eof_f = synth14b_tag_q_time(&s, nq - 42u);
        const uint32_t t = region == 0u ? s.start_tick + 300u + rnd() % 5900u      /* SOF low (10.5 etu) */
                         : region == 1u ? c1 + 700u + rnd() % 5000u                 /* the 00 byte */
                                        : (uint32_t)eof_f + 300u + rnd() % 6200u;   /* EOF low (10.5 etu) */
        synth14b_glitch_t g = { t, len, 1 };
        if (!inj) {
            s.gl = &g;
            s.ngl = 1;
        }
        uint32_t end;
        const uint32_t nw = synth14b_tag_words(&s, g_q, nq, g_words, MAXW, g_true, &end);
        CHECK(nw > 0);
        acc_events(&s.m, nw, 0u);
        uint32_t ne = 0;
        for (uint32_t i = 0; i < nw; i++) {
            const iso14b_env_ev_t *e = &g_ev[i];
            if (inj && ne > 0u && (int32_t)((e->start ? e->t + 2u : e->t - 3u) - (t + 2u)) > 0 &&
                (int32_t)(g_bk[ne - 1u].push - (t + 2u)) <= 0) {
                g_bk[ne++] = (bk_ev_t){ t, t + 2u, 1 };                               /* START at t */
                g_bk[ne++] = (bk_ev_t){ t - len, t - len + s.m.gap_cyc - 3u, 0 };     /* its END - G: t - len */
            }
            g_bk[ne++] = (bk_ev_t){ e->start ? e->t : e->t - s.m.gap_cyc, e->start ? e->t + 2u : e->t - 3u,
                                    e->start };
        }
        const tag_out_t o = bk_feed(ne, end, buf, sizeof buf, 1u + rnd() % 40u);
        const int64_t rise = synth14b_tag_q_time(&s, nq);
        const int ok = o.res == ISO14B_DEC_DONE && o.st == RF_OK && o.len == 6u && memcmp(buf, w, 6) == 0 &&
                       (int64_t)o.t_rise >= rise - 4 && (int64_t)o.t_rise <= rise + 12;
        bad += !ok;
        early += o.res == ISO14B_DEC_DONE && (int64_t)o.t_rise < rise - 4;
        runs++;
    }
    CHECKM(bad == 0u && early == 0u && runs == 1440u, "backward spikes: %u / %u wrong, %u early DONE", bad, runs,
           early);
}

static void test_tag_field(void)
{
    uint8_t w[16], buf[16];
    rand_bytes(w, 10);
    for (uint32_t i = 0; i < 3u; i++) {
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        uint32_t nq = tag_frame(w, 10, 42, 10, 0, 42, NULL);
        const uint32_t c0 = s.start_tick + 52u * 160u;
        /* mid-character, right after a stop bit, inside the SOF */
        const uint32_t at[3] = { c0 + 4u * 6400u + 2900u, c0 + 6u * 6400u + 10u, s.start_tick + 2000u };
        s.field_off_tick = at[i];
        tag_out_t o = tag_run(&s, g_q, nq, buf, sizeof buf, NULL, 31);
        if (i < 2u)
            CHECKM(o.res == ISO14B_DEC_ERR && o.st == RF_FRAMEERR && o.dones == 0, "field %u: res %d", i, o.res);
        else
            CHECKM(o.res == ISO14B_DEC_MORE && o.eofs == 0, "field %u: res %d", i, o.res);
    }
}

/* back-to-back frames, the real reader encoder, the 2^32 wrap, noise first */
static void test_tag_loop(void)
{
    static rf_action_t a[ISO14B_PCD_ACTIONS_MAX];
    uint8_t w[ISO14B_WIRE_MAX], buf[ISO14B_WIRE_MAX];
    for (uint32_t i = 0; i < 40u; i++) {
        uint32_t n = 1u + rnd() % 64u;
        if (i == 39u)
            n = ISO14B_WIRE_MAX;
        rand_bytes(w, n);
        iso14b_pcd_tx_t c = { (uint8_t)(40 + rnd() % 5u), (uint8_t)(8 + rnd() % 5u), (uint8_t)(rnd() % 25u),
                              (uint8_t)(40 + rnd() % 5u) };
        size_t na = iso14b_pcd_encode(w, n, (i & 1u) ? &c : NULL, a, ISO14B_PCD_ACTIONS_MAX);
        uint32_t nq = synth14b_actions_q(a, (uint32_t)na, g_q, MAXQ);
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        s.bound_jitter = 2;
        s.drift_ppm = (int32_t)(rnd() % 401u) - 200;
        s.m.seed = rnd();
        uint32_t end;
        uint32_t nw = synth14b_tag_words(&s, g_q, nq, g_words, MAXW, g_true, &end);
        uint32_t origin = (i & 2u) ? 0xFFFFFFFFu - 2000u - rnd() % 100000u : 0u;
        tag_out_t o = tag_feed(&s.m, nw, end, buf, sizeof buf, NULL, 1u + rnd() % 50u, origin, NULL);
        CHECKM(o.res == ISO14B_DEC_DONE && o.st == RF_OK && o.len == n && memcmp(buf, w, n) == 0,
               "pcd loop %u: n %u res %d st %d len %u", i, n, o.res, o.st, o.len);
        /* the EOF ends one unit before the end of the actions (§4 as built) */
        int64_t rise = synth14b_tag_q_time(&s, nq - 1u) + origin;
        CHECKM(i64abs((int32_t)(o.t_rise - (uint32_t)rise)) <= 10, "pcd loop rise %u vs %u", o.t_rise,
               (uint32_t)rise);
    }
    /* two frames back to back (decoder restarted after DONE), noise first */
    {
        uint8_t w2[8] = { 0x1D, 0x12, 0x34, 0x56, 0x78, 0x00, 0x08, 0x01 };
        uint8_t w1[3] = { 0x05, 0x00, 0x08 };
        uint32_t nq = 0;
        for (uint32_t k = 0; k < 30u; k++)
            g_q[nq++] = 1;
        nq += synth14b_pcd_q(w1, 3, 42, 10, 0, 42, g_q + nq, MAXQ - nq);
        for (uint32_t k = 0; k < 60u; k++)
            g_q[nq++] = 1;
        nq += synth14b_pcd_q(w2, 8, 41, 9, 2, 43, g_q + nq, MAXQ - nq);
        synth14b_tag_cfg_t s;
        synth14b_tag_defaults(&s);
        synth14b_glitch_t gl[3] = { { 500, 120, 0 }, { 900, 300, 0 }, { 1400, 2000, 0 } };   /* stray lows */
        s.gl = gl;
        s.ngl = 3;
        uint32_t end;
        uint32_t nw = synth14b_tag_words(&s, g_q, nq, g_words, MAXW, g_true, &end);
        acc_events(&s.m, nw, 0u);
        iso14b_tag_dec_t d;
        iso14b_tag_dec_start(&d, NULL, buf, sizeof buf);
        uint32_t frames = 0, now = 0;
        for (uint32_t i = 0; i < nw && frames < 2u; i++) {
            const iso14b_env_ev_t *e = &g_ev[i];
            uint32_t push = e->start ? e->t + 2u : e->t - 3u;
            const uint32_t t = e->start ? e->t : e->t - s.m.gap_cyc;
            for (int fed = 0; !fed;) {
                iso14b_dec_res_t r = ISO14B_DEC_MORE;
                while (now + 20u <= push && r != ISO14B_DEC_DONE) {
                    now += 20u;
                    r = iso14b_tag_dec_idle(&d, now);
                }
                if (r != ISO14B_DEC_DONE) {
                    r = iso14b_tag_dec_edge(&d, t, e->start != 0);
                    fed = r != ISO14B_DEC_DONE;   /* DONE from _edge: its edge is not consumed */
                }
                if (r == ISO14B_DEC_DONE) {
                    uint32_t len;
                    CHECK(iso14b_tag_dec_result(&d, &len, NULL) == RF_OK);
                    if (frames == 0)
                        CHECK(len == 3 && memcmp(buf, w1, 3) == 0);
                    else
                        CHECK(len == 8 && memcmp(buf, w2, 8) == 0);
                    frames++;
                    iso14b_tag_dec_start(&d, NULL, buf, sizeof buf);
                }
            }
        }
        /* the last frame completes in _idle (the EOF rise is the last word) */
        while (frames < 2u && (int32_t)(end - now) > 0) {
            now += 20u;
            if (iso14b_tag_dec_idle(&d, now) == ISO14B_DEC_DONE) {
                uint32_t len;
                CHECK(iso14b_tag_dec_result(&d, &len, NULL) == RF_OK && len == 8 && memcmp(buf, w2, 8) == 0);
                frames++;
            }
        }
        CHECKM(frames == 2u, "back to back: %u frames, st %u n %u", frames, d.st, d.n);
    }
}

/* [D-RF.2] (review fix) one GAP limit for the fall's own _edge call, its confirmation and _idle: after
 * SOF + one character (FF), a fall at t_ref + egt_lim (t_ref = the stop bit's nominal end) is the next
 * start bit; one at t_ref + egt_lim + 1 is ERR on its own _edge call (the tag engine re-feeds that fall
 * as a possible SOF: only an ERR returned for a fall is re-fed); with no fall, _idle reports ERR as soon
 * as the high is known through t_ref + egt_lim. */
static void test_tag_egt_edge(void)
{
    const uint32_t G = ISO14B_TAG_ENV_GAP_TICKS, LAG = ISO14B_TAG_DEC_LAG_TICKS;
    for (uint32_t k = 0; k < 3u; k++) {
        iso14b_tag_dec_t d;
        uint8_t buf[4];
        iso14b_tag_dec_start(&d, NULL, buf, sizeof buf);
        const uint32_t t0 = 1000u, ts = t0 + 12u * ET, tr = ts + 10u * ET;
        CHECK(iso14b_tag_dec_edge(&d, t0, false) == ISO14B_DEC_MORE);             /* SOF low */
        CHECK(iso14b_tag_dec_edge(&d, t0 + 10u * ET, true) == ISO14B_DEC_MORE);   /* SOF high */
        CHECK(iso14b_tag_dec_edge(&d, ts, false) == ISO14B_DEC_MORE);             /* start bit */
        CHECK(iso14b_tag_dec_edge(&d, ts + ET, true) == ISO14B_DEC_MORE);         /* FF + stop, then high */
        const uint32_t lim = d.egt_lim;
        if (k < 2u) {
            const uint32_t tf = tr + lim + k;
            const iso14b_dec_res_t r = iso14b_tag_dec_edge(&d, tf, false);
            CHECKM(r == (k ? ISO14B_DEC_ERR : ISO14B_DEC_MORE), "fall at the GAP limit + %u: res %u", k, r);
            if (k == 0u) {
                /* confirmed: the start bit of a character; all low -> the EOF of a 1-byte frame */
                CHECK(iso14b_tag_dec_idle(&d, tf + G + LAG + d.spike + 1u) == ISO14B_DEC_MORE);
                iso14b_dec_res_t e = ISO14B_DEC_MORE;
                for (uint32_t now = tf; now < tf + 11u * ET && e == ISO14B_DEC_MORE; now += 40u)
                    e = iso14b_tag_dec_idle(&d, now + G + LAG);
                uint32_t len = 0;
                CHECKM(e == ISO14B_DEC_EOF && iso14b_tag_dec_result(&d, &len, NULL) == RF_OK && len == 1u &&
                           buf[0] == 0xFFu,
                       "the fall at the limit starts a character: res %u len %u", e, len);
            }
        } else {
            CHECK(iso14b_tag_dec_idle(&d, ts + 3u * ET) == ISO14B_DEC_MORE);      /* confirms the rise */
            CHECK(iso14b_tag_dec_idle(&d, tr + lim - 1u + G + LAG) == ISO14B_DEC_MORE);
            CHECK(d.n == 1u && buf[0] == 0xFFu);
            CHECKM(iso14b_tag_dec_idle(&d, tr + lim + G + LAG) == ISO14B_DEC_ERR,
                   "_idle: high known through the GAP limit -> ERR");
        }
    }
}

static void test_tag_api(void)
{
    iso14b_tag_dec_t d;
    uint8_t buf[4];
    uint32_t len = 9, tr = 9;
    iso14b_tag_dec_start(&d, NULL, buf, sizeof buf);
    CHECK(d.gap == ISO14B_TAG_ENV_GAP_TICKS && d.spike == ISO14B_TAG_RX_SPIKE_TICKS &&
          d.egt_lim == ISO14B_TAG_RX_EGT_MAX_ETU * ET + ET / 2u);
    CHECK(iso14b_tag_dec_result(&d, &len, &tr) == RF_NORESP && len == 0 && tr == 0);
    CHECK(iso14b_tag_dec_result(&d, NULL, NULL) == RF_NORESP);
    /* a rise with no prior fall, idle: nothing */
    CHECK(iso14b_tag_dec_edge(&d, 3, true) == ISO14B_DEC_MORE);
    CHECK(iso14b_tag_dec_idle(&d, 100000) == ISO14B_DEC_MORE);
    iso14b_tag_dec_cfg_t c = { 60, 3, 100 };
    iso14b_tag_dec_start(&d, &c, buf, sizeof buf);
    CHECK(d.gap == 60 && d.spike == 100 && d.egt_lim == 3u * ET + ET / 2u);
    /* contract §6.3: a plain struct, small */
    CHECK(sizeof(iso14b_tag_dec_t) - sizeof(uint8_t *) + 4u <= 48u);
}

int main(void)
{
    test_pcd_encode();
    test_picc_chips();
    test_env_acc();
    test_rd_matrix();
    test_rd_formats();
    test_rd_impair();
    test_rd_harsh();
    test_rd_window();
    test_rd_errors();
    test_rd_outlier();
    test_rd_weak();
    test_rd_eof_min();
    test_tag_api();
    test_tag_bytes();
    test_tag_bounds();
    test_tag_eof_timing();
    test_tag_spikes();
    test_tag_spikes_backward();
    test_tag_field();
    test_tag_loop();
    test_tag_egt_edge();
    printf("test_iso14b_codec (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, checks, fails);
    return fails ? 1 : 0;
}
