// SPDX-License-Identifier: MIT
/* Host tests for src/iso15693/iso15693_codec.c and src/proto/rf_env_acc.h
 * (docs/m2c-iso15693-design.md §4.1, §5.2, §5.3, §6.3, §7.1, §13 S1),
 * driven by the independent air model tests/host/synth15693.[ch]. Built and
 * run at both clock ratios (run.sh: -DRF_SYS_PER_FC=25 | 10); the reader side
 * works in clk_sys cycles (RF_SYS_PER_FC per 1/fc), the tag side in ticks (5
 * per 1/fc). All randomness is xorshift32 with fixed seeds. The CRC comes from
 * synth15693's bit-serial reference (the codec never computes one).
 * ISO15693_HARSH_N=<frames> lengthens the combined-impairment sweep. */
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "felica_codec.h"   /* felica_env_events: the accumulator cross-check */
#include "iso14b_codec.h"   /* iso14b_env_acc_step: the accumulator cross-check */
#include "iso15693_codec.h"
#include "rf_env_acc.h"
#include "synth15693.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 80) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECKM(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 80) { \
    printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c); printf(__VA_ARGS__); \
    printf("\n"); } } } while (0)

/* the word format is rf_rx_env.pio's (rf_rx_env_defs.h is extracted from the .pio by run.sh) */
_Static_assert(RF_ENV_ACC_WORD_START == RF_RX_ENV_KIND_START, "env word kind bit != rf_rx_env.pio");
_Static_assert(RF_ENV_ACC_COUNT_MASK == RF_RX_ENV_COUNT_MASK, "env count mask != rf_rx_env.pio");
/* the reader default G (4/fc) is an exact G_eff = 12 + 4 g at this ratio (§2.3: g 22 @25, g 7 @10) */
_Static_assert((ISO15693_ENV_GAP_NFC * RF_SYS_PER_FC - RF_RX_ENV_GAP_BASE_CYCLES) %
               RF_RX_ENV_GAP_STEP_CYCLES == 0u, "ISO15693_ENV_GAP_NFC not an exact rf_rx_env G_eff");
/* the tag G_eff 200 ticks = g 47 (§6.1) */
_Static_assert(RF_RX_ENV_GAP_BASE_CYCLES + 47u * RF_RX_ENV_GAP_STEP_CYCLES == ISO15693_TAG_ENV_GAP_TICKS,
               "tag G_eff != 12 + 4 * 47");
_Static_assert(ISO15693_PCD_ACTIONS_MAX == 520u, "actions bound");
_Static_assert(ISO15693_TAG_SLOT_TICKS == 640u && ISO15693_TAG_SYM4_TICKS == 5120u &&
               ISO15693_TAG_SYM256_TICKS == 327680u && ISO15693_TAG_SOF2_4_TICKS == 3200u &&
               ISO15693_TAG_SOF2_256_TICKS == 4480u && ISO15693_TAG_ORIGIN_TICKS == 5120u, "tick grid");
_Static_assert(ISO15693_VICC_CHIPS(12, 0) == 3282u && ISO15693_VICC_CHIPS(12, 1) == 13122u &&
               ISO15693_VICC_CHIPS(143, 0) == 36818u && ISO15693_VICC_CHIPS(162, 0) == 41682u &&
               ISO15693_VICC_CHIPS(40, 1) == 41794u && ISO15693_VICC_WORDS(162, 0) == 1303u &&
               ISO15693_VICC_WORDS(40, 1) == 1307u && ISO15693_VICC_WORDS(143, 0) == 1151u &&
               ISO15693_VICC_WORDS(12, 1) == 411u, "§7.1 chip table");

#define CPF   ((uint32_t)RF_SYS_PER_FC)
#define PC    (32u * CPF)            /* 1/fs in clk */
#define TPF   5u                     /* ticks per 1/fc */
/* 1-of-4 missing symbol: ERR once now - G - lag > g + L + tol4 */
#define MISS4_TICKS (ISO15693_TAG_SYM4_TICKS + ISO15693_TAG_TOL4_TICKS + ISO15693_TAG_ENV_GAP_TICKS + \
                     ISO15693_TAG_DEC_LAG_TICKS)

static uint32_t seed = 0x15693u;
static uint32_t rnd(void) { return synth15693_rand(&seed); }

static void rand_bytes(uint8_t *p, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        p[i] = (uint8_t)rnd();
}

static int64_t i64abs(int64_t v) { return v < 0 ? -v : v; }

/* ======================= reader TX encoder ======================= */

#define MAXQ (1u << 18)
static uint8_t g_q[MAXQ], g_qr[MAXQ];

static int actions_ok(const rf_action_t *a, size_t na)
{
    int ok = na > 0 && a[na - 1].level == 1;
    for (size_t i = 0; i < na; i++) {
        if (a[i].ticks < 1 || a[i].level > 1 || a[i].rsvd != 0)
            ok = 0;
        if (i && a[i].level == a[i - 1].level)
            ok = 0;                                        /* run-length merged */
    }
    return ok;
}

static void check_pcd(const uint8_t *w, uint32_t n, const iso15693_pcd_tx_t *cfg, uint32_t p)
{
    static rf_action_t a[ISO15693_PCD_ACTIONS_MAX + 8];
    size_t na = iso15693_pcd_encode(w, n, cfg, a, ISO15693_PCD_ACTIONS_MAX);
    CHECKM(na == 8u * n + 6u, "n %u p %u na %zu", n, p, na);
    if (na == 0)
        return;
    uint32_t nq = synth15693_actions_q(a, (uint32_t)na, g_q, MAXQ);
    uint32_t nr = synth15693_pcd_q(w, n, 4, p, g_qr, MAXQ);
    CHECK(nq == nr && nq * 32u == iso15693_pcd_tx_nfc(n) && nq == 32u + 128u * n + 16u);
    CHECK(memcmp(g_q, g_qr, nq) == 0);
    CHECK(actions_ok(a, na));
    /* terminator: 4 carrier units after the EOF slot; the EOF rises 4 + (4 - p) before the end */
    CHECK(a[na - 1].ticks == 8u - p && a[na - 2].level == 0 && a[na - 2].ticks == p);
    CHECK(g_q[nq - 9u + p] == 0 && g_q[nq - 8u + p] == 1 && g_q[nq - 8u] == 0);
    CHECK(iso15693_pcd_encode(w, n, cfg, a, na - 1u) == 0u);
    CHECK(iso15693_pcd_encode(w, n, cfg, a, na) == na);
}

static void test_pcd_encode(void)
{
    uint8_t w[ISO15693_WIRE_MAX + 1];
    static rf_action_t a[ISO15693_PCD_ACTIONS_MAX], b[ISO15693_PCD_ACTIONS_MAX];
    /* every byte value, both pause widths */
    for (uint32_t v = 0; v < 256u; v++) {
        w[0] = (uint8_t)v;
        check_pcd(w, 1, NULL, 4);
        iso15693_pcd_tx_t c3 = { 3, 0 };
        check_pcd(w, 1, &c3, 3);
    }
    /* lengths 1..64 */
    for (uint32_t n = 1; n <= ISO15693_WIRE_MAX; n++) {
        rand_bytes(w, n);
        check_pcd(w, n, NULL, 4);
        iso15693_pcd_tx_t c = { (uint8_t)(3u + (n & 1u)), (uint16_t)(rnd() % 1100u) };
        check_pcd(w, n, &c, c.pause_q);
    }
    /* known answer: byte E1 -> symbols 1, 0, 2, 3 -> pauses at 384, 128, 640, 896/fc */
    {
        w[0] = 0xE1;
        size_t na = iso15693_pcd_encode(w, 1, NULL, a, ISO15693_PCD_ACTIONS_MAX);
        uint32_t f[16], wd[16], tot = 0;
        uint32_t np = synth15693_actions_pauses(a, (uint32_t)na, f, wd, 16, &tot);
        const uint32_t ex[7] = { 0, 640, 1024 + 384, 2048 + 128, 3072 + 640, 4096 + 896, 5120 + 256 };
        CHECK(np == 7u && tot == 5120u + 512u);
        for (uint32_t i = 0; i < 7u && i < np; i++)
            CHECKM(f[i] == ex[i] && wd[i] == 128u, "E1 pause %u at %u w %u", i, f[i], wd[i]);
        /* 3-Q pauses: same falls, rise 32/fc earlier */
        iso15693_pcd_tx_t c3 = { 3, 0 };
        na = iso15693_pcd_encode(w, 1, &c3, a, ISO15693_PCD_ACTIONS_MAX);
        np = synth15693_actions_pauses(a, (uint32_t)na, f, wd, 16, &tot);
        CHECK(np == 7u && tot == 5632u);
        for (uint32_t i = 0; i < 7u && i < np; i++)
            CHECK(f[i] == ex[i] && wd[i] == 96u);
    }
    /* defaults: NULL == all-zero cfg == explicit defaults */
    rand_bytes(w, 9);
    iso15693_pcd_tx_t z = { 0, 0 }, d = { ISO15693_PCD_PAUSE_Q, ISO15693_PCD_EOF_LEAD_Q };
    size_t n1 = iso15693_pcd_encode(w, 9, NULL, a, ISO15693_PCD_ACTIONS_MAX);
    size_t n2 = iso15693_pcd_encode(w, 9, &z, b, ISO15693_PCD_ACTIONS_MAX);
    CHECK(n1 == 78u && n1 == n2 && memcmp(a, b, n1 * sizeof a[0]) == 0);
    n2 = iso15693_pcd_encode(w, 9, &d, b, ISO15693_PCD_ACTIONS_MAX);
    CHECK(n1 == n2 && memcmp(a, b, n1 * sizeof a[0]) == 0);
    /* errors */
    iso15693_pcd_tx_t bad2 = { 2, 0 }, bad5 = { 5, 0 };
    CHECK(iso15693_pcd_encode(w, 9, &bad2, a, ISO15693_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso15693_pcd_encode(w, 9, &bad5, a, ISO15693_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso15693_pcd_encode(w, 0, NULL, a, ISO15693_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso15693_pcd_encode(w, ISO15693_WIRE_MAX + 1u, NULL, a, ISO15693_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso15693_pcd_encode(NULL, 1, NULL, a, ISO15693_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso15693_pcd_encode(w, 1, NULL, NULL, ISO15693_PCD_ACTIONS_MAX) == 0u);
    CHECK(iso15693_pcd_encode(w, 1, NULL, a, 0) == 0u);
    /* worst case = ISO15693_PCD_ACTIONS_MAX - 2 (8 n + 6) */
    rand_bytes(w, ISO15693_WIRE_MAX);
    CHECK(iso15693_pcd_encode(w, ISO15693_WIRE_MAX, NULL, a, ISO15693_PCD_ACTIONS_MAX) == 8u * 64u + 6u);

    /* lone EOF: lead, pause, terminator */
    const uint16_t leads[3] = { 8, 131, 1024 };
    for (uint32_t i = 0; i < 3u; i++) {
        for (uint32_t p = 3; p <= 4u; p++) {
            iso15693_pcd_tx_t c = { (uint8_t)p, leads[i] };
            size_t na = iso15693_pcd_encode_eof(&c, a, 8);
            CHECKM(na == 3u && a[0].level == 1 && a[0].ticks == leads[i] && a[1].level == 0 &&
                   a[1].ticks == p && a[2].level == 1 && a[2].ticks == 8u - p && actions_ok(a, na),
                   "eof lead %u p %u", leads[i], p);
            CHECK(iso15693_pcd_encode_eof(&c, a, 2) == 0u);
        }
    }
    size_t ne = iso15693_pcd_encode_eof(NULL, a, 8);
    CHECK(ne == 3u && a[0].ticks == 131u && a[1].ticks == ISO15693_PCD_PAUSE_Q &&
          (a[0].ticks + a[1].ticks + a[2].ticks) * 32u == iso15693_pcd_tx_nfc(0));
    CHECK(iso15693_pcd_tx_nfc(0) == 4448u);
    iso15693_pcd_tx_t l7 = { 0, 7 }, l1025 = { 0, 1025 }, p2 = { 2, 131 };
    CHECK(iso15693_pcd_encode_eof(&l7, a, 8) == 0u && iso15693_pcd_encode_eof(&l1025, a, 8) == 0u &&
          iso15693_pcd_encode_eof(&p2, a, 8) == 0u && iso15693_pcd_encode_eof(NULL, NULL, 8) == 0u);

    /* §2.4 TX lengths */
    CHECK(iso15693_pcd_tx_nfc(5) == 22016u && iso15693_pcd_tx_nfc(14) == 58880u &&
          iso15693_pcd_tx_nfc(17) == 71168u && iso15693_pcd_tx_nfc(12) == 50688u &&
          iso15693_pcd_tx_nfc(64) == 1536u + 4096u * 64u && iso15693_pcd_tx_nfc(65) == 0u);

    /* 1-of-256: every byte value (4 frames of 64) and its SOF */
    for (uint32_t f = 0; f < 4u; f++) {
        for (uint32_t i = 0; i < 64u; i++)
            w[i] = (uint8_t)(f * 64u + ((i * 37u) & 63u));
        size_t na = iso15693_pcd_encode256(w, 64, a, ISO15693_PCD_ACTIONS_MAX);
        CHECK(na == 2u * 64u + 6u && actions_ok(a, na));
        uint32_t nq = synth15693_actions_q(a, (uint32_t)na, g_q, MAXQ);
        uint32_t nr = synth15693_pcd_q(w, 64, 256, ISO15693_PCD_PAUSE_Q, g_qr, MAXQ);
        CHECK(nq == nr && nq == 32u + 2048u * 64u + 16u && memcmp(g_q, g_qr, nq) == 0);
        uint32_t fl[200], wd[200];
        uint32_t np = synth15693_actions_pauses(a, (uint32_t)na, fl, wd, 200, NULL);
        CHECK(np == 64u + 3u && fl[0] == 0u && fl[1] == 896u);
        for (uint32_t i = 0; i < 64u && np == 67u; i++)
            CHECK(fl[2 + i] == 1024u + 65536u * i + 256u * w[i] + 128u);
        CHECK(np == 67u && fl[66] == 1024u + 65536u * 64u + 256u);
    }
    w[0] = 0x00;
    CHECK(iso15693_pcd_encode256(w, 1, a, 8) == 8u && iso15693_pcd_encode256(w, 1, a, 7) == 0u &&
          iso15693_pcd_encode256(w, 0, a, 8) == 0u && iso15693_pcd_encode256(w, 65, a, 600) == 0u &&
          iso15693_pcd_encode256(NULL, 1, a, 8) == 0u);
}

/* ======================= tag TX chip encoder ======================= */

#define MAXC 50000u
static uint8_t g_ch[MAXC], g_chr[MAXC];
static uint32_t g_cw[ISO15693_VICC_WORDS_MAX + 8];

static void check_chips(const uint8_t *w, uint32_t n, int low)
{
    const uint32_t nwx = ISO15693_VICC_WORDS(n, low);
    for (uint32_t i = 0; i < ISO15693_VICC_WORDS_MAX + 8u; i++)
        g_cw[i] = 0xDEADBEEFu;
    uint32_t nc = iso15693_vicc_chips(w, n, low != 0, g_cw, nwx);
    uint32_t nr = synth15693_vicc_ref(w, n, low, ISO15693_VICC_TAIL_CHIPS, g_chr, MAXC);
    CHECKM(nc == ISO15693_VICC_CHIPS(n, low) && nc == nr, "n %u low %d nc %u nr %u", n, low, nc, nr);
    if (nc == 0)
        return;
    synth15693_unpack(g_cw, nc, g_ch);
    CHECKM(memcmp(g_ch, g_chr, nc) == 0, "n %u low %d", n, low);
    int ok = g_cw[nwx] == 0xDEADBEEFu;                        /* no write past ceil(nchips/32) */
    for (uint32_t i = nc; i < nwx * 32u; i++)
        if ((g_cw[i >> 5] >> (i & 31u)) & 1u)
            ok = 0;                                          /* unused bits 0 */
    for (uint32_t i = nc - ISO15693_VICC_TAIL_CHIPS; i < nc; i++)
        if (g_ch[i])
            ok = 0;                                          /* tail: load off */
    CHECK(ok);
    /* max_words one short: 0, nothing written */
    for (uint32_t i = 0; i < nwx; i++)
        g_cw[i] = 0xDEADBEEFu;
    CHECK(iso15693_vicc_chips(w, n, low != 0, g_cw, nwx - 1u) == 0u && g_cw[0] == 0xDEADBEEFu);
}

static void test_vicc_chips(void)
{
    static uint8_t w[200];
    for (uint32_t n = 1; n <= ISO15693_VICC_WIRE_MAX; n++) {
        rand_bytes(w, n);
        check_chips(w, n, 0);
        if (n <= ISO15693_VICC_WIRE_MAX_LOW)
            check_chips(w, n, 1);
    }
    for (uint32_t v = 0; v < 256u; v++)
        w[v & 127u] = (uint8_t)v;
    check_chips(w, 128, 0);
    for (uint32_t v = 0; v < 256u; v += 40u) {
        for (uint32_t i = 0; i < 40u; i++)
            w[i] = (uint8_t)(v + i);
        check_chips(w, 40, 1);
    }
    /* §7.1 word patterns, high rate: SOF, bit 0 / 1, EOF */
    w[0] = 0x02;                                             /* bits 0, 1, 0... */
    uint32_t nc = iso15693_vicc_chips(w, 1, false, g_cw, 16);
    CHECK(nc == 128u + 256u + 82u);
    CHECK(g_cw[0] == 0u && g_cw[1] == 0x55550000u && g_cw[2] == 0x55555555u && g_cw[3] == 0x55550000u);
    CHECK(g_cw[4] == 0x00005555u && g_cw[5] == 0x55550000u && g_cw[6] == 0x00005555u);
    CHECK(g_cw[12] == 0x00005555u && g_cw[13] == 0x55555555u && g_cw[14] == 0x00005555u);
    /* low rate: bit 0 = 55555555 55555555 0 0, bit 1 the reverse; SOF 16 words, EOF 322 chips */
    nc = iso15693_vicc_chips(w, 1, true, g_cw, 64);
    CHECK(nc == 512u + 1024u + 322u);
    CHECK(g_cw[16] == 0x55555555u && g_cw[17] == 0x55555555u && g_cw[18] == 0u && g_cw[19] == 0u);
    CHECK(g_cw[20] == 0u && g_cw[21] == 0u && g_cw[22] == 0x55555555u && g_cw[23] == 0x55555555u);
    CHECK(g_cw[48] == 0x55555555u && g_cw[49] == 0x55555555u && g_cw[50] == 0u && g_cw[51] == 0u &&
          g_cw[57] == 0x55555555u && g_cw[58] == 0u);
    for (uint32_t i = 0; i < 6u; i++)
        CHECK(g_cw[i] == 0u && g_cw[6u + i] == 0x55555555u);
    /* caps and errors */
    CHECK(iso15693_vicc_chips(w, 162, false, g_cw, ISO15693_VICC_WORDS_MAX) == 41682u);
    CHECK(iso15693_vicc_chips(w, 163, false, g_cw, ISO15693_VICC_WORDS_MAX + 8u) == 0u);
    CHECK(iso15693_vicc_chips(w, 40, true, g_cw, ISO15693_VICC_WORDS_MAX) == 41794u);
    CHECK(iso15693_vicc_chips(w, 41, true, g_cw, ISO15693_VICC_WORDS_MAX + 8u) == 0u);
    CHECK(iso15693_vicc_chips(w, 0, false, g_cw, 100) == 0u && iso15693_vicc_chips(NULL, 1, false, g_cw, 100) == 0u &&
          iso15693_vicc_chips(w, 1, false, NULL, 100) == 0u);
    /* §7.1 table: inventory 12 B, Read Multiple 143 B */
    CHECK(iso15693_vicc_chips(w, 12, false, g_cw, 103) == 3282u && iso15693_vicc_chips(w, 12, false, g_cw, 102) == 0u);
    CHECK(iso15693_vicc_chips(w, 12, true, g_cw, 411) == 13122u);
    CHECK(iso15693_vicc_chips(w, 143, false, g_cw, 1151) == 36818u);
}

/* ======================= env accumulator ======================= */

#define MAXW (1u << 21)
static uint32_t g_words[MAXW], g_true[MAXW];
static uint32_t g_et[MAXW];
static uint8_t g_es[MAXW];
static iso14b_env_ev_t g_bev[MAXW];
static felica_env_ev_t g_fev[MAXW];

static void acc_events(const synth15693_meter_t *m, uint32_t nw, uint32_t origin)
{
    rf_env_acc_t a;
    rf_env_acc_init(&a, m->count_cycles, m->off_start, m->off_end);
    a.sum = origin;
    for (uint32_t i = 0; i < nw; i++) {
        bool st;
        g_et[i] = rf_env_acc_step(&a, g_words[i], &st);
        g_es[i] = st;
    }
}

static void cross_check(const synth15693_meter_t *m, uint32_t nw)
{
    acc_events(m, nw, 0u);
    iso14b_env_acc_t b;
    iso14b_env_acc_init(&b, m->count_cycles, m->off_start, m->off_end);
    for (uint32_t i = 0; i < nw; i++)
        iso14b_env_acc_step(&b, g_words[i], &g_bev[i]);
    felica_env_cfg_t fc = { m->count_cycles, m->off_start, m->off_end, m->gap_cyc, m->cycles_per_fc, 0, false };
    CHECK(felica_env_events(g_words, nw, &fc, g_fev, MAXW) == nw);
    int ok = 1;
    for (uint32_t i = 0; i < nw; i++) {
        if (g_et[i] != g_bev[i].t || g_es[i] != g_bev[i].start || g_et[i] != g_fev[i].t_cyc ||
            g_es[i] != g_fev[i].start || g_et[i] != g_true[i] || g_es[i] != ((i & 1u) == 0u))
            ok = 0;
    }
    CHECKM(ok, "cc %u os %u oe %u", m->count_cycles, m->off_start, m->off_end);
}

static void test_env_acc(void)
{
    rf_env_acc_t a;
    bool st;
    rf_env_acc_init(&a, 2, 5, 3);
    CHECK(a.sum == 0 && a.count_cycles == 2 && a.off_start == 5 && a.off_end == 3);
    CHECK(rf_env_acc_step(&a, 0x80000000u | 10u, &st) == 25u && st);
    CHECK(rf_env_acc_step(&a, 3u, &st) == 34u && !st && a.sum == 34u);
    rf_env_acc_init(&a, RF_RX_ENV_COUNT_CYCLES, RF_RX_ENV_OFFSET_START, RF_RX_ENV_OFFSET_END);
    CHECK(rf_env_acc_step(&a, RF_RX_ENV_KIND_START | 0u, &st) == 0u && st);
    CHECK(rf_env_acc_step(&a, 17u, &st) == 4u * 17u + 9u && !st);
    /* modulo 2^32, both kinds, vs iso14b_env_acc_step */
    a.sum = 0xFFFFFFF0u;
    CHECK(rf_env_acc_step(&a, RF_RX_ENV_KIND_START | 5u, &st) == 4u && st);
    a.sum = 0xFFFFFFFEu;
    CHECK(rf_env_acc_step(&a, 0u, &st) == 7u && !st);
    {
        iso14b_env_acc_t b;
        iso14b_env_ev_t e;
        iso14b_env_acc_init(&b, 4, 0, 9);
        rf_env_acc_init(&a, 4, 0, 9);
        b.sum = a.sum = 0xFFFF0000u;
        int ok = 1;
        for (uint32_t i = 0; i < 100000u; i++) {
            uint32_t wd = (rnd() & 0x8003FFFFu);
            iso14b_env_acc_step(&b, wd, &e);
            if (rf_env_acc_step(&a, wd, &st) != e.t || st != (e.start != 0))
                ok = 0;
        }
        CHECK(ok);
    }

    /* reader and tag word streams, the PIO formula and others */
    uint8_t w[40];
    rand_bytes(w, 12);
    uint32_t nc = synth15693_vicc_ref(w, 12, 0, 2, g_chr, MAXC);
    uint32_t fl[64], wd[64], end;
    uint32_t np = synth15693_vcd_falls(w, 5, 4, fl, 64, &end);
    for (uint32_t i = 0; i < np; i++) {
        fl[i] *= TPF;
        wd[i] = 640u;
    }
    for (uint32_t cc = 1; cc <= 4u; cc++) {
        for (uint32_t os = 0; os <= 6u; os += 3u) {
            for (uint32_t oe = 0; oe <= 9u; oe += 3u) {
                synth15693_rd_cfg_t r;
                synth15693_rd_defaults(&r);
                r.m.count_cycles = cc;
                r.m.off_start = os;
                r.m.off_end = oe;
                r.m.edge_jitter = 2;
                r.m.seed = cc * 100u + os * 10u + oe + 1u;
                r.present_load_on = (uint8_t)(oe & 1u);
                r.m.mode = (uint8_t)((cc + os) % 3u);
                synth15693_src_t s = { g_chr, nc, 0 };
                uint32_t nw = synth15693_rd_words(&r, &s, 1, g_words, MAXW, g_true, NULL);
                CHECK(nw > 100u);
                cross_check(&r.m, nw);
                synth15693_tag_cfg_t t;
                synth15693_tag_defaults(&t);
                t.m.count_cycles = cc;
                t.m.off_start = os;
                t.m.off_end = oe;
                t.bound_jitter = 3;
                t.ask10 = (uint8_t)(cc & 1u);
                t.m.seed = r.m.seed;
                nw = synth15693_tag_words(&t, fl, wd, np, end * TPF, g_words, MAXW, g_true, NULL);
                CHECK(nw > 20u);
                cross_check(&t.m, nw);
            }
        }
    }
    /* the synthesiser's defaults are the PIO formula; START 0..3 late, END
     * within -3..+3 of the last high + G_eff (rf_rx_env.pio's claims) */
    synth15693_tag_cfg_t t;
    synth15693_tag_defaults(&t);
    CHECK(t.m.count_cycles == RF_RX_ENV_COUNT_CYCLES && t.m.off_start == RF_RX_ENV_OFFSET_START &&
          t.m.off_end == RF_RX_ENV_OFFSET_END && t.m.gap_cyc == ISO15693_TAG_ENV_GAP_TICKS);
    t.m.mode = SYNTH15693_STEADY;
    for (uint32_t ph = 0; ph < 8u; ph++) {
        const uint32_t f0 = 0, w0 = 640;
        t.start_tick = 1000u + ph;
        uint32_t nw = synth15693_tag_words(&t, &f0, &w0, 1, 2000, g_words, MAXW, g_true, NULL);
        uint32_t fall = 1000u + ph, rise = 1640u + ph;
        CHECKM(nw == 3u && g_true[0] == 0u && g_true[2] >= rise && g_true[2] - rise <= 3u &&
               (int32_t)(g_true[1] - ISO15693_TAG_ENV_GAP_TICKS - (fall - 1u)) >= -3 &&
               (int32_t)(g_true[1] - ISO15693_TAG_ENV_GAP_TICKS - (fall - 1u)) <= 3,
               "ph %u nw %u: %u %u %u", ph, nw, g_true[0], g_true[1], g_true[2]);
    }
}

/* ======================= reader RX decoder ======================= */

typedef struct {
    rf_status_t st;
    uint32_t len, nw, ns;
    iso15693_rx_info_t info;
} rd_out_t;

/* words -> START times (in place) -> decode; cut: drop words at/after cut_cyc (0: none) */
static rd_out_t rd_words_decode(const synth15693_meter_t *m, uint32_t nw, uint32_t cut_cyc, uint8_t *out,
                                uint32_t max, const iso15693_rx_cfg_t *cfg)
{
    rd_out_t o;
    memset(&o, 0, sizeof o);
    if (cut_cyc) {
        uint32_t k = 0;
        while (k < nw && g_true[k] < cut_cyc)
            k++;
        nw = k;
    }
    o.nw = nw;
    o.ns = iso15693_rx_starts(g_words, nw, m->count_cycles, m->off_start, m->off_end, 2u * CPF);
    iso15693_rx_cfg_t def = { CPF, 0, 0 };
    o.st = iso15693_rx_decode(g_words, o.ns, cfg ? cfg : &def, out, max, &o.len, &o.info);
    return o;
}

static rd_out_t rd_run(const synth15693_rd_cfg_t *s, const synth15693_src_t *src, uint32_t nsrc, uint8_t *out,
                       uint32_t max, uint32_t cut_cyc)
{
    uint32_t nw = synth15693_rd_words(s, src, nsrc, g_words, MAXW, g_true, NULL);
    CHECK(nw > 0u);
    return rd_words_decode(&s->m, nw, cut_cyc, out, max, NULL);
}

/* an answer frame (data + CRC) -> chips via the real encoder (ref = 0) or the reference */
static uint32_t mk_chips(const uint8_t *w, uint32_t n, uint8_t *chips, int ref)
{
    if (ref)
        return synth15693_vicc_ref(w, n, 0, ISO15693_VICC_TAIL_CHIPS, chips, MAXC);
    uint32_t nc = iso15693_vicc_chips(w, n, false, g_cw, ISO15693_VICC_WORDS_MAX);
    CHECK(nc > 0u);
    synth15693_unpack(g_cw, nc, chips);
    return nc;
}

static uint32_t mk_frame(uint8_t *wire, uint32_t n_data)
{
    uint8_t d[200];
    rand_bytes(d, n_data);
    return synth15693_frame(d, n_data, 0, wire, 200);
}

/* expected START-grid anchor: slot 0 of the SOF burst (load-on chip 48 in
 * the quiet polarity, the load-off chip 49 in the toggle polarity) */
static int64_t rd_sof_expect(const synth15693_rd_cfg_t *s, int32_t off)
{
    return synth15693_rd_chip_time(s, off, s->present_load_on ? 48u : 49u);
}

static int rd_one(const synth15693_rd_cfg_t *s, uint32_t n, int32_t off, int ref, const char *tag)
{
    static uint8_t wire[200], out[200];
    uint32_t wn = n >= 3u ? mk_frame(wire, n - 2u) : n;
    if (n < 3u)
        rand_bytes(wire, n);
    uint32_t nc = mk_chips(wire, wn, g_ch, ref);
    synth15693_src_t src = { g_ch, nc, off };
    rd_out_t o = rd_run(s, &src, 1, out, 200, 0);
    int ok = o.st == RF_OK && o.len == wn && memcmp(out, wire, wn) == 0;
    CHECKM(ok, "%s: n %u mode %u pol %u off %d skew %d st %d len %u viol %u", tag, wn, s->m.mode,
           s->present_load_on, off, s->skew_cyc, o.st, o.len, o.info.viol_bit);
    if (ok) {
        int64_t ds = (int64_t)o.info.sof_cyc - rd_sof_expect(s, off);
        int64_t lim = 3 * CPF + s->bound_jitter + i64abs(s->skew_cyc) + (s->m.mode == SYNTH15693_SPARSE ? CPF : 0) +
                      i64abs((int64_t)s->drift_ppm) * 1000 * CPF / 1000000;
        CHECKM(ds >= -lim && ds <= lim, "%s: sof_cyc off by %lld", tag, (long long)ds);
        CHECK(o.info.viol_bit == UINT32_MAX);
        /* EOF end: last chip of the 24 fs + up to P/2 */
        int64_t de = (int64_t)o.info.eof_cyc - synth15693_rd_chip_time(s, off, nc - ISO15693_VICC_TAIL_CHIPS);
        CHECKM(de >= -(int64_t)PC && de <= (int64_t)PC, "%s: eof_cyc off by %lld", tag, (long long)de);
    }
    return ok;
}

static void test_rd_matrix(void)
{
    /* comparator modes x polarities x subcarrier phases 0..31/fc x duty 30..70 % */
    for (uint32_t mode = 0; mode < 3u; mode++) {
        for (uint32_t pol = 0; pol < 2u; pol++) {
            for (uint32_t ph = 0; ph < 32u; ph++) {
                synth15693_rd_cfg_t s;
                synth15693_rd_defaults(&s);
                s.m.mode = (uint8_t)mode;
                s.present_load_on = (uint8_t)pol;
                s.m.edge_phase = ph % CPF;
                s.m.seed = ph + 1u;
                const int32_t duty = 30 + (int32_t)((ph * 7u) % 41u);   /* 30..70 % */
                s.skew_cyc = (duty - 50) * 32 * (int32_t)CPF / 100;
                rd_one(&s, 12, (int32_t)(ph * CPF), (int)(ph & 1u), "matrix");
            }
        }
    }
    /* duty extremes, both polarities, dense and sparse */
    for (uint32_t pol = 0; pol < 2u; pol++) {
        for (uint32_t mode = 0; mode < 2u; mode++) {
            for (int32_t duty = 30; duty <= 70; duty += 40) {
                synth15693_rd_cfg_t s;
                synth15693_rd_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.m.mode = (uint8_t)mode;
                s.skew_cyc = (duty - 50) * 32 * (int32_t)CPF / 100;
                rd_one(&s, 20, 0, 0, "duty");
            }
        }
    }
    /* t1 min / max: the window opens 896 / 960 /fc before the SOF burst (lead 128 / 192 /fc) */
    for (uint32_t pol = 0; pol < 2u; pol++) {
        for (uint32_t lead = 128; lead <= 192u; lead += 64u) {
            synth15693_rd_cfg_t s;
            synth15693_rd_defaults(&s);
            s.present_load_on = (uint8_t)pol;
            s.lead_cyc = lead * CPF;
            rd_one(&s, 12, 0, 0, "t1");
        }
    }
    /* frame lengths 1..56 B (random data, data + CRC from 3 B) */
    for (uint32_t n = 1; n <= 56u; n++) {
        synth15693_rd_cfg_t s;
        synth15693_rd_defaults(&s);
        s.present_load_on = (uint8_t)(n & 1u);
        s.m.mode = (uint8_t)(n % 3u);
        s.m.seed = n * 3u + 7u;
        rd_one(&s, n, (int32_t)((n * 5u) % 32u * CPF), (int)(n & 2u), "length");
    }
}

static void test_rd_impair(void)
{
    /* every §13 single impairment, both polarities, dense comparator */
    for (uint32_t pol = 0; pol < 2u; pol++) {
        for (uint32_t k = 0; k < 7u; k++) {
            for (uint32_t rep = 0; rep < 12u; rep++) {
                synth15693_rd_cfg_t s;
                synth15693_rd_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.m.seed = 1000u * k + rep + 1u;
                s.m.edge_phase = rep % CPF;
                const char *tag = "?";
                switch (k) {
                case 0: s.bound_jitter = CPF; tag = "start jitter 1/fc"; break;
                case 1: s.m.drop_pm = 15; tag = "drops 1.5 %"; break;
                case 2: s.m.split_pm = 60; tag = "splits 6 %"; break;
                case 3: s.drift_ppm = (rep & 1u) ? 500 : -500; tag = "500 ppm"; break;
                case 4: s.m.edge_jitter = CPF / 2u; tag = "edge jitter"; break;
                case 5: s.noise_n = 6; s.lead_cyc = 400u * CPF; tag = "noise before the SOF"; break;
                default: s.skew_cyc = ((rep & 1u) ? 1 : -1) * 64 * (int32_t)CPF / 10; tag = "duty 30/70 %"; break;
                }
                rd_one(&s, 3u + rep * 4u, (int32_t)(rnd() % 32u * CPF), 0, tag);
            }
        }
    }
    /* sparse comparator with jitter and drift */
    for (uint32_t rep = 0; rep < 16u; rep++) {
        synth15693_rd_cfg_t s;
        synth15693_rd_defaults(&s);
        s.m.mode = SYNTH15693_SPARSE;
        s.present_load_on = (uint8_t)(rep & 1u);
        s.bound_jitter = CPF;
        s.drift_ppm = (rep & 2u) ? 500 : -500;
        s.m.seed = rep + 77u;
        rd_one(&s, 30, (int32_t)(rnd() % 32u * CPF), 0, "sparse impaired");
    }
}

/* combined impairments (14B test_rd_harsh style): profile 0 = every §13
 * reader-RX impairment at its limit at once; profile 1 = beyond the contract */
static void test_rd_harsh(void)
{
    uint32_t N = 250;
    const char *e = getenv("ISO15693_HARSH_N");
    if (e && atoi(e) > 0)
        N = (uint32_t)atoi(e);
    for (uint32_t prof = 0; prof < 2u; prof++) {
        uint32_t bad = 0, wrong = 0, total = 0;
        for (uint32_t i = 0; i < N; i++) {
            synth15693_rd_cfg_t s;
            synth15693_rd_defaults(&s);
            s.m.mode = (uint8_t)(i % 4u == 3u ? SYNTH15693_SPARSE : SYNTH15693_DENSE);
            s.present_load_on = (uint8_t)(i & 1u);
            s.m.seed = 0x4A5u + i * 7919u + prof;
            s.m.edge_phase = rnd() % CPF;
            s.lead_cyc = (128u + rnd() % 65u) * CPF;
            const int32_t duty = 30 + (int32_t)(rnd() % 41u);
            s.skew_cyc = (duty - 50) * 32 * (int32_t)CPF / 100;
            s.drift_ppm = (int32_t)(rnd() % 1001u) - 500;
            if (prof == 0) {
                s.bound_jitter = CPF;
                s.m.edge_jitter = CPF / 2u;
                s.m.drop_pm = 15;
                s.m.split_pm = 60;
                s.noise_n = 3;
            } else {
                s.bound_jitter = 3u * CPF / 2u;
                s.m.edge_jitter = CPF;
                s.m.drop_pm = 30;
                s.m.split_pm = 150;
                s.noise_n = 8;
                s.drift_ppm *= 2;
            }
            static uint8_t wire[200], out[200];
            uint32_t wn = mk_frame(wire, 1u + rnd() % 54u);
            uint32_t nc = mk_chips(wire, wn, g_ch, 0);
            synth15693_src_t src = { g_ch, nc, (int32_t)(rnd() % 32u * CPF) };
            rd_out_t o = rd_run(&s, &src, 1, out, 200, 0);
            total++;
            if (o.st != RF_OK || o.len != wn || memcmp(out, wire, wn) != 0) {
                bad++;
                if (o.st == RF_OK && synth15693_crc(out, o.len) == 0x0F47u)
                    wrong++;   /* RF_OK + valid CRC + wrong bytes: never allowed */
            }
        }
        printf("  rd_harsh r%d profile %u: %u / %u frames failed (%.3f %%)\n", RF_SYS_PER_FC, prof, bad, total,
               100.0 * bad / total);
        CHECK(wrong == 0u);
        if (prof == 0)
            CHECKM(bad * 1000u <= total * 2u + 1u, "profile 0 residual %u / %u", bad, total);
        else
            CHECKM(bad * 100u <= total * 3u + 1u, "profile 1 residual %u / %u", bad, total);
    }
}

static void test_rd_window(void)
{
    static uint8_t wire[200], out[200];
    for (uint32_t pol = 0; pol < 2u; pol++) {
        for (uint32_t mode = 0; mode < 2u; mode++) {
            synth15693_rd_cfg_t s;
            synth15693_rd_defaults(&s);
            s.present_load_on = (uint8_t)pol;
            s.m.mode = (uint8_t)mode;
            uint32_t wn = mk_frame(wire, 10);
            uint32_t nc = mk_chips(wire, wn, g_ch, 0);
            synth15693_src_t src = { g_ch, nc, 0 };
            /* cut inside the EOF: after its 8 fs + 8 nc + 16 of the 24 fs (half 4 incomplete) */
            const uint32_t eof0 = nc - ISO15693_VICC_TAIL_CHIPS - 80u;
            static const uint32_t cuts[7] = { 0, 16, 32, 48, 64, 76, 80 };
            for (uint32_t ci = 0; ci < 7u; ci++) {
                const uint32_t cut = cuts[ci];
                uint32_t cyc = (uint32_t)synth15693_rd_chip_time(&s, 0, eof0 + cut);
                rd_out_t o = rd_run(&s, &src, 1, out, 200, cyc);
                if (cut <= 64u)
                    CHECKM(o.st == RF_FRAMEERR && o.len == wn, "cut EOF+%u pol %u mode %u: st %d len %u",
                           cut, pol, mode, o.st, o.len);
                else   /* half 4 has >= 4 occupied slots, the rest reads as the 24 nc */
                    CHECKM(o.st == RF_OK && o.len == wn, "cut EOF+%u pol %u mode %u: st %d", cut, pol, mode, o.st);
            }
            /* cut mid-frame: truncated -> RF_FRAMEERR, the bytes before it kept */
            uint32_t cyc = (uint32_t)synth15693_rd_chip_time(&s, 0, 128u + 256u * 6u + 100u);
            rd_out_t o = rd_run(&s, &src, 1, out, 200, cyc);
            CHECKM(o.st == RF_FRAMEERR && o.len == 6u && memcmp(out, wire, 6) == 0, "mid cut: st %d len %u",
                   o.st, o.len);
            /* the full frame with the window ending right after the EOF burst */
            s.tail_cyc = 1;
            o = rd_run(&s, &src, 1, out, 200, 0);
            CHECKM(o.st == RF_OK && o.len == wn, "tail 0: st %d", o.st);
        }
    }
    /* no answer: RF_NORESP (only the idle carrier / silence) */
    for (uint32_t pol = 0; pol < 2u; pol++) {
        synth15693_rd_cfg_t s;
        synth15693_rd_defaults(&s);
        s.present_load_on = (uint8_t)pol;
        s.noise_n = 10;
        s.lead_cyc = 3000u * CPF;
        rd_out_t o = rd_run(&s, NULL, 0, out, 200, 0);
        CHECKM(o.st == RF_NORESP && o.len == 0u, "no answer pol %u: st %d", pol, o.st);
    }
    /* overflow: *len = max */
    {
        synth15693_rd_cfg_t s;
        synth15693_rd_defaults(&s);
        uint32_t wn = mk_frame(wire, 20);
        uint32_t nc = mk_chips(wire, wn, g_ch, 0);
        synth15693_src_t src = { g_ch, nc, 0 };
        rd_out_t o = rd_run(&s, &src, 1, out, 7, 0);
        CHECK(o.st == RF_OVERFLOW && o.len == 7u && memcmp(out, wire, 7) == 0);
        o = rd_run(&s, &src, 1, out, wn, 0);
        CHECK(o.st == RF_OK && o.len == wn);
    }
    /* zero bytes: SOF straight into the EOF -> RF_FRAMEERR, len 0 */
    for (uint32_t pol = 0; pol < 2u; pol++) {
        synth15693_rd_cfg_t s;
        synth15693_rd_defaults(&s);
        s.present_load_on = (uint8_t)pol;
        uint32_t nc = synth15693_vicc_ref(wire, 0, 0, 2, g_ch, MAXC);
        synth15693_src_t src = { g_ch, nc, 0 };
        rd_out_t o = rd_run(&s, &src, 1, out, 200, 0);
        CHECKM(o.st == RF_FRAMEERR && o.len == 0u, "zero bytes: st %d", o.st);
    }
    /* lock_pulses / half_min overrides and bad arguments */
    {
        uint32_t len = 9;
        iso15693_rx_cfg_t c = { CPF, 0, 0 };
        uint32_t t1[2] = { 0, 1 };
        CHECK(iso15693_rx_decode(NULL, 0, &c, out, 1, &len, NULL) == RF_PARAM && len == 0u);
        CHECK(iso15693_rx_decode(t1, 2, NULL, out, 1, &len, NULL) == RF_PARAM);
        CHECK(iso15693_rx_decode(t1, 2, &c, NULL, 1, &len, NULL) == RF_PARAM);
        CHECK(iso15693_rx_decode(t1, 2, &c, out, 1, NULL, NULL) == RF_PARAM);
        CHECK(iso15693_rx_decode(t1, 0, &c, out, 1, &len, NULL) == RF_NORESP);
        /* A wrapped P == 0 would never advance the slot or the phase loop. */
        c.cycles_per_fc = UINT32_MAX / ISO15693_PHY_FS_NFC + 1u;
        len = 9u;
        CHECK(iso15693_rx_decode(t1, 2, &c, out, 1, &len, NULL) == RF_PARAM && len == 0u);
        c.cycles_per_fc = UINT32_MAX;
        CHECK(iso15693_rx_decode(t1, 2, &c, out, 1, &len, NULL) == RF_PARAM);
        CHECK(iso15693_rx_starts(NULL, 5, 4, 0, 9, 50) == 0u);
    }
}

/* deterministic START streams (exact slot centres) for the half rules */
static uint32_t g_ts[20000];
static uint32_t ts_n;
static void ts_half(uint32_t c0, uint32_t mask)
{
    for (uint32_t j = 0; j < 8u; j++)
        if (mask & (1u << j))
            g_ts[ts_n++] = c0 + j * PC;
}
/* timing offsets (clk) of the data bits: bit j moves by j * ts_drift (+ ts_jclk if
 * j == ts_jbit); EOF half k moves by (nbits + k / 2) * ts_drift. 0: exact grid. */
static int32_t ts_drift, ts_jclk;
static uint32_t ts_jbit = UINT32_MAX;
/* SOF + bytes as half masks: M = 0xFF, U = 0; mod(i): override of data half i */
static uint32_t ts_build(const uint8_t *b, uint32_t nb, int eof, uint32_t ov_half, uint32_t ov_mask)
{
    ts_n = 0;
    const uint32_t O = 1000u * CPF;
    static const uint8_t sof[5] = { 1, 1, 1, 0, 1 };
    for (uint32_t h = 0; h < 5u; h++)
        ts_half(O + 8u * h * PC, sof[h] ? 0xFFu : 0u);
    uint32_t h = 0, c = O + 40u * PC;
    for (uint32_t i = 0; i < nb; i++) {
        for (uint32_t k = 0; k < 8u; k++) {
            const int one = (b[i] >> k) & 1u;
            uint32_t m0 = one ? 0u : 0xFFu, m1 = one ? 0xFFu : 0u;
            if (h == ov_half)
                m0 = ov_mask;
            if (h + 1u == ov_half)
                m1 = ov_mask;
            const uint32_t j = h / 2u;
            const uint32_t off = (uint32_t)((int32_t)j * ts_drift + (j == ts_jbit ? ts_jclk : 0));
            ts_half(c + off, m0);
            ts_half(c + 8u * PC + off, m1);
            c += 16u * PC;
            h += 2u;
        }
    }
    if (eof) {
        static const uint8_t ep[5] = { 1, 0, 1, 1, 1 };
        for (uint32_t k = 0; k < 5u; k++)
            ts_half(c + 8u * k * PC + (uint32_t)((int32_t)(h / 2u + k / 2u) * ts_drift), ep[k] ? 0xFFu : 0u);
    }
    return ts_n;
}

static void test_rd_rules(void)
{
    uint8_t b[4] = { 0xA5, 0x3C, 0x00, 0xFF }, out[8];
    uint32_t len;
    iso15693_rx_info_t info;
    iso15693_rx_cfg_t c = { CPF, 0, 0 };
    uint32_t n = ts_build(b, 4, 1, UINT32_MAX, 0);
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_OK && len == 4u && memcmp(out, b, 4) == 0 &&
          info.sof_cyc == 1000u * CPF && info.eof_cyc == 1000u * CPF + (40u + 512u + 39u) * PC + PC / 2u &&
          info.starts == n && info.viol_bit == UINT32_MAX);
    /* weak halves (3 of 8 slots): (M, weak) -> 0, (weak, M) -> 1, (U, weak) -> violation.
     * 0xA5: bit 0 = 1 (halves 0 U, 1 M), bit 1 = 0 (halves 2 M, 3 U) */
    n = ts_build(b, 4, 1, 3u, 0x25u);
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_OK && len == 4u && out[0] == 0xA5);
    n = ts_build(b, 4, 1, 0u, 0x25u);
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_OK && len == 4u && out[0] == 0xA5);
    /* 1 / 2 / 3 occupied = U / weak / weak, 4 = M (half_min): the M half of bit 0 */
    {
        const uint32_t masks[4] = { 0x01u, 0x11u, 0x15u, 0x55u };
        for (uint32_t k = 0; k < 4u; k++) {
            n = ts_build(b, 4, 1, 1u, masks[k]);             /* byte 0 bit 0 (=1): the M half 1 */
            rf_status_t st = iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info);
            if (k == 3u)
                CHECKM(st == RF_OK && out[0] == 0xA5, "4 slots = M: st %d", st);
            else
                CHECKM(st == RF_COLLISION && info.viol_bit == 0u, "%u slots: st %d viol %u", k + 1u, st,
                       info.viol_bit);
        }
    }
    /* (W, W) is (M, M): collision */
    n = ts_build(b, 4, 1, 4u, 0x07u);                        /* bit 2 (=1): U half 4 -> weak */
    {
        /* make half 5 (its M half) weak too */
        uint32_t m = 0;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t h5 = 1000u * CPF + (40u + 5u * 8u) * PC;
            if (g_ts[i] >= h5 - PC / 2u && g_ts[i] < h5 + 8u * PC - PC / 2u && g_ts[i] >= h5 + 3u * PC)
                continue;
            g_ts[m++] = g_ts[i];
        }
        CHECK(iso15693_rx_decode(g_ts, m, &c, out, 8, &len, &info) == RF_COLLISION && info.viol_bit == 2u &&
              len == 0u);
    }
    /* (M, M) mid-frame -> COLLISION; (U, U) with later activity -> COLLISION */
    n = ts_build(b, 4, 1, 20u, 0xFFu);                       /* byte 1 bit 2 (=1): U half -> M */
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_COLLISION && info.viol_bit == 10u && len == 1u);
    n = ts_build(b, 4, 1, 21u, 0x00u);                       /* its M half -> U */
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_COLLISION && info.viol_bit == 10u);
    /* no EOF: truncated -> FRAMEERR */
    n = ts_build(b, 4, 0, UINT32_MAX, 0);
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_FRAMEERR && len == 4u &&
          info.viol_bit == 32u);
    /* EOF without its 24 nc (activity right after) -> not an EOF: collision */
    n = ts_build(b, 4, 1, UINT32_MAX, 0);
    {
        uint32_t c2 = 1000u * CPF + (40u + 512u + 32u) * PC;   /* EOF half 4; +8 P = the 6th half */
        ts_n = n;
        ts_half(c2 + 8u * PC, 0xFFu);
        n = ts_n;
    }
    CHECK(iso15693_rx_decode(g_ts, n, &c, out, 8, &len, &info) == RF_COLLISION && len == 4u);
    /* SOF template violated: M M U U M -> FRAMEERR */
    n = ts_build(b, 1, 1, UINT32_MAX, 0);
    {
        uint32_t m = 0, h2 = 1000u * CPF + 16u * PC;
        for (uint32_t i = 0; i < n; i++)
            if (!(g_ts[i] >= h2 - PC / 2u && g_ts[i] < h2 + 8u * PC - PC / 2u))
                g_ts[m++] = g_ts[i];
        CHECK(iso15693_rx_decode(g_ts, m, &c, out, 8, &len, &info) == RF_FRAMEERR && len == 0u);
    }
    /* lock_pulses 24 still locks on the 24-period burst; 25 is out of reach (RF_NORESP / FRAMEERR) */
    n = ts_build(b, 2, 1, UINT32_MAX, 0);
    iso15693_rx_cfg_t c24 = { CPF, 0, 24 };
    CHECK(iso15693_rx_decode(g_ts, n, &c24, out, 8, &len, &info) == RF_OK && len == 2u);
    iso15693_rx_cfg_t h8 = { CPF, 8, 0 };
    CHECK(iso15693_rx_decode(g_ts, n, &h8, out, 8, &len, &info) == RF_OK && len == 2u);
    /* default cycles_per_fc (0 -> RF_SYS_PER_FC) */
    iso15693_rx_cfg_t c0 = { 0, 0, 0 };
    CHECK(iso15693_rx_decode(g_ts, n, &c0, out, 8, &len, &info) == RF_OK && len == 2u);
    /* START extractor: merge window on hand-made words */
    {
        /* t: S 40, E 129, S 129 (0 after the END), E 258, S 262 (4 after the END) */
        uint32_t wbuf[5] = { 0x80000000u | 10u, 20u, 0x80000000u | 0u, 30u, 0x80000000u | 1u };
        uint32_t m = iso15693_rx_starts(wbuf, 5, 4, 0, 9, 5);
        CHECK(m == 1u && wbuf[0] == 40u);
        uint32_t wb2[5] = { 0x80000000u | 10u, 20u, 0x80000000u | 0u, 30u, 0x80000000u | 1u };
        m = iso15693_rx_starts(wb2, 5, 4, 0, 9, 4);
        CHECK(m == 2u && wb2[0] == 40u && wb2[1] == 262u);
        uint32_t wb3[5] = { 0x80000000u | 10u, 20u, 0x80000000u | 0u, 30u, 0x80000000u | 1u };
        m = iso15693_rx_starts(wb3, 5, 4, 0, 9, 0);
        CHECK(m == 3u && wb3[0] == 40u && wb3[1] == 129u && wb3[2] == 262u);
    }
}

/* sorted insert / exact removal of one START in g_ts[0 .. ts_n) */
static void ts_ins(uint32_t t)
{
    uint32_t i = ts_n;
    while (i > 0u && g_ts[i - 1u] > t) {
        g_ts[i] = g_ts[i - 1u];
        i--;
    }
    g_ts[i] = t;
    ts_n++;
}
static void ts_del(uint32_t t)
{
    uint32_t m = 0;
    for (uint32_t i = 0; i < ts_n; i++)
        if (g_ts[i] != t)
            g_ts[m++] = g_ts[i];
    CHECK(m + 1u == ts_n);
    ts_n = m;
}
/* SOF centre of slot j of half h (ts_build's grid) */
#define TS_O     (1000u * CPF)
#define TS_SLOT(h, j) (TS_O + (8u * (h) + (j)) * PC)

/* §5.3 steps 2-4 / O-S1.2..O-S1.4 on exact START streams: every rule moves the result */
static void test_rd_lock(void)
{
    uint8_t b[4] = { 0xA5, 0x3C, 0x00, 0xFF }, out[8];
    uint32_t len;
    iso15693_rx_info_t info;
    iso15693_rx_cfg_t c = { CPF, 0, 0 };
#define RD_OK(tag) do { rf_status_t st_ = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info); \
        CHECKM(st_ == RF_OK && len == 4u && memcmp(out, b, 4) == 0 && info.sof_cyc == TS_O, \
               "%s: st %d len %u sof %+d clk", tag, st_, len, (int32_t)(info.sof_cyc - TS_O)); } while (0)
    /* anchor k = -1 / -2 (on-grid noise 1 or 2 periods before the burst, also with a 2P
     * step), k = +1 / +2 (burst pulses 0, 0-1 lost) */
    ts_build(b, 4, 1, UINT32_MAX, 0);
    ts_ins(TS_O - PC);
    RD_OK("noise at -P");
    ts_ins(TS_O - 2u * PC);
    RD_OK("noise at -2P, -P");
    ts_del(TS_O - PC);
    RD_OK("noise at -2P");
    ts_build(b, 4, 1, UINT32_MAX, 0);
    ts_del(TS_SLOT(0, 0));
    RD_OK("burst pulse 0 lost");
    ts_del(TS_SLOT(0, 1));
    RD_OK("burst pulses 0-1 lost");
    /* one missed period inside the chain counts as two (no restart) */
    ts_build(b, 4, 1, UINT32_MAX, 0);
    ts_del(TS_SLOT(0, 2));
    RD_OK("burst pulse 2 lost");
    ts_del(TS_SLOT(0, 5));
    RD_OK("burst pulses 2, 5 lost");
    /* phase = first START + the chain's mean residue: the first START 6/fc off still
     * anchors within 1/fc */
    for (int sgn = -1; sgn <= 1; sgn += 2) {
        ts_build(b, 4, 1, UINT32_MAX, 0);
        ts_del(TS_SLOT(0, 0));
        ts_ins(TS_SLOT(0, 0) + (uint32_t)(sgn * 6 * (int32_t)CPF));
        rf_status_t st = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info);
        const int32_t e = (int32_t)(info.sof_cyc - TS_O);
        CHECKM(st == RF_OK && len == 4u && e >= -(int32_t)CPF && e <= (int32_t)CPF, "first START %+d/fc: st %d sof %+d",
               sgn * 6, st, e);
    }
    /* lock tolerance P +- 6/fc: a stream at P + 8/fc never chains (RF_NORESP); at P + 6/fc
     * it locks and fails the SOF template (RF_FRAMEERR) */
    for (uint32_t k = 0; k < 2u; k++) {
        ts_n = 0;
        for (uint32_t i = 0; i < 48u; i++)
            g_ts[ts_n++] = TS_O + i * (PC + (k ? 6u : 8u) * CPF);
        rf_status_t st = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info);
        CHECKM(st == (k ? RF_FRAMEERR : RF_NORESP), "period P + %u/fc: st %d", k ? 6u : 8u, st);
    }
    /* [D-S1.1] no lock: a chain of >= 8 STARTs is activity (RF_FRAMEERR), < 8 nothing */
    for (uint32_t m = 4; m <= 12u; m++) {
        ts_n = 0;
        for (uint32_t i = 0; i < m; i++)
            g_ts[ts_n++] = TS_O + i * PC;
        rf_status_t st = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info);
        CHECKM(st == (m >= ISO15693_PHY_HALF_PERIODS ? RF_FRAMEERR : RF_NORESP), "%u-START burst: st %d", m, st);
    }
    /* U = <= 1 occupied slot: one stray START in the SOF's U half or in any of the EOF's
     * three trailing halves is still U; two make it weak (not an SOF / not an EOF) */
    const uint32_t eof0 = 40u + 512u;                       /* half index (from O) of the EOF */
    const uint32_t hs[4] = { 3u, eof0 / 8u + 5u, eof0 / 8u + 6u, eof0 / 8u + 7u };
    for (uint32_t i = 0; i < 4u; i++) {
        (void)eof0;
        ts_build(b, 4, 1, UINT32_MAX, 0);
        ts_ins(TS_SLOT(hs[i], 3));
        RD_OK("one stray START in a U half");
        ts_ins(TS_SLOT(hs[i], 6));
        rf_status_t st = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info);
        CHECKM(st == (i == 0u ? RF_FRAMEERR : RF_COLLISION), "two stray STARTs in U half %u: st %d", hs[i], st);
    }
    /* the EOF needs THREE U halves: a modulated 6th, 7th or 8th half is no EOF */
    for (uint32_t k = 5; k < 8u; k++) {
        ts_build(b, 4, 1, UINT32_MAX, 0);
        ts_half(TS_SLOT(eof0 / 8u + k, 0), 0xFFu);
        rf_status_t st = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info);
        CHECKM(st == RF_COLLISION && len == 4u, "EOF half %u modulated: st %d", k, st);
    }
#undef RD_OK
}

/* the reference phase tracker [O-S1.3]: per bit, all M-half STARTs share the error e;
 * within +-P/4 the grid moves by (8 e) / 32 (C division, as es / (4 ec)) */
static int32_t trk_model(uint32_t nbits)
{
    int32_t x = 0;
    for (uint32_t j = 0; j < nbits; j++) {
        const int32_t e = (int32_t)j * ts_drift + (j == ts_jbit ? ts_jclk : 0) - x;
        if (e <= (int32_t)(PC / 4u) && e >= -(int32_t)(PC / 4u))
            x += (8 * e) / 32;
    }
    return x;
}

static void test_rd_track(void)
{
    uint8_t b[6] = { 0xA5, 0x3C, 0x00, 0xFF, 0x96, 0x0F }, out[8];
    uint32_t len;
    iso15693_rx_info_t info;
    iso15693_rx_cfg_t c = { CPF, 0, 0 };
    const uint32_t eof_nom = TS_O + (40u + 16u * 48u + 39u) * PC + PC / 2u;
    /* {drift per bit, jump bit, jump}: linear drift +-1/fc per bit (lag 4/fc at gain 1/4),
     * a 7/fc phase step (tracked), a 12/fc step (outside +-P/4: ignored) */
    const int32_t cs[6][3] = { { 1, -1, 0 }, { -1, -1, 0 }, { 0, 20, 7 }, { 0, 20, -7 }, { 0, 20, 12 }, { 0, 20, -12 } };
    for (uint32_t k = 0; k < 6u; k++) {
        ts_drift = cs[k][0] * (int32_t)CPF;
        ts_jbit = cs[k][1] < 0 ? UINT32_MAX : (uint32_t)cs[k][1];
        ts_jclk = cs[k][2] * (int32_t)CPF;
        ts_build(b, 6, 1, UINT32_MAX, 0);
        const uint32_t want = eof_nom + (uint32_t)trk_model(48);
        rf_status_t st = iso15693_rx_decode(g_ts, ts_n, &c, out, 8, &len, &info);
        CHECKM(st == RF_OK && len == 6u && memcmp(out, b, 6) == 0 && info.eof_cyc == want,
               "tracking case %u: st %d len %u eof %+d clk vs model %+d", k, st, len, (int32_t)(info.eof_cyc - eof_nom),
               (int32_t)(want - eof_nom));
    }
    CHECK(trk_model(48) == 0);                                /* the 12/fc step moves nothing */
    ts_drift = 0;
    ts_jbit = UINT32_MAX;
    ts_jclk = 0;
}

/* two VICCs answering an inventory at once (§5.3 collision physics) */
static void test_rd_collision(void)
{
    static uint8_t wa[16], wb[16], ca[MAXC], cb[MAXC], out[64];
    uint32_t stats[4][8];
    memset(stats, 0, sizeof stats);
    for (uint32_t oi = 0; oi < 4u; oi++) {
        for (uint32_t rep = 0; rep < 24u; rep++) {
            uint8_t da[10] = { 0x00, 0x00 }, db[10] = { 0x00, 0x00 };
            rand_bytes(da + 2, 8);
            memcpy(db, da, 10);
            if (rep & 1u) {
                db[2 + rnd() % 8u] ^= (uint8_t)(1u << (rnd() % 8u));   /* UIDs one bit apart */
            } else {
                rand_bytes(db + 2, 8);
            }
            if (memcmp(da, db, 10) == 0)
                db[9] ^= 0x80u;
            synth15693_frame(da, 10, 0, wa, 16);
            synth15693_frame(db, 10, 0, wb, 16);
            uint32_t na = mk_chips(wa, 12, ca, 0), nb = mk_chips(wb, 12, cb, 0);
            synth15693_rd_cfg_t s;
            synth15693_rd_defaults(&s);
            s.present_load_on = (uint8_t)(rep & 2u ? 1u : 0u);
            s.m.mode = (uint8_t)(rep % 3u);
            s.m.seed = rep * 31u + oi + 1u;
            synth15693_src_t src[2] = { { ca, na, 0 }, { cb, nb, (int32_t)(8u * oi * CPF) } };
            rd_out_t o = rd_run(&s, src, 2, out, 64, 0);
            int good = o.st == RF_OK && o.len == 12u && (memcmp(out, wa, 12) == 0 || memcmp(out, wb, 12) == 0);
            CHECKM(o.st != RF_OK || good, "offset %u/fc rep %u: RF_OK with wrong bytes (len %u)", 8u * oi, rep,
                   o.len);
            CHECKM(o.st == RF_COLLISION || o.st == RF_FRAMEERR, "offset %u/fc rep %u pol %u mode %u: st %d",
                   8u * oi, rep, s.present_load_on, s.m.mode, o.st);
            stats[oi][o.st < 8 ? o.st : 7]++;
        }
        printf("  rd_collision r%d offset %2u/fc: COLLISION %u FRAMEERR %u NORESP %u OK %u\n", RF_SYS_PER_FC,
               8u * oi, stats[oi][RF_COLLISION], stats[oi][RF_FRAMEERR], stats[oi][RF_NORESP], stats[oi][RF_OK]);
    }
}

/* ======================= tag RX decoder ======================= */

typedef struct {
    iso15693_dec_res_t res;   /* final (DONE / LONE_EOF / ERR) or MORE */
    rf_status_t st;
    uint32_t len, t_rise;
    uint8_t coding;
    int eofs, dones;
    uint32_t eof_now, fin_now;
    uint32_t next;            /* first word not consumed */
    uint32_t f0;              /* first fall seen by the decoder */
} tag_out_t;

/* The engine's loop (§11): words appear at their push ticks (rf_rx_env.pio:
 * START prefix sum = push - 2, END = push + 3); a fall is T_END - G_eff;
 * _idle(now) every `step` ticks while the FIFO is empty. Feeds words
 * [first, nw) from *now, stops at the first final result (the edge of a
 * final _edge call is not consumed); then idles to end + 20000. */
static tag_out_t tag_feed_from(uint32_t gap, uint32_t nw, uint32_t first, uint32_t end, uint8_t *buf,
                               uint32_t max, const iso15693_tag_dec_cfg_t *dc, uint32_t step, uint32_t *nowp)
{
    tag_out_t o;
    memset(&o, 0, sizeof o);
    iso15693_tag_dec_t d;
    iso15693_tag_dec_start(&d, dc, buf, max);
    uint32_t now = *nowp;
    int fin = 0, have_f0 = 0;
    iso15693_dec_res_t r = ISO15693_DEC_MORE;
#define NOTE(rr, nn) do { iso15693_dec_res_t r_ = (rr); \
        if (r_ == ISO15693_DEC_EOF) { o.eofs++; o.eof_now = (nn); } \
        else if (r_ != ISO15693_DEC_MORE) { if (r_ == ISO15693_DEC_DONE) o.dones++; fin = 1; o.fin_now = (nn); r = r_; } \
    } while (0)
    uint32_t i = first;
    for (; i < nw && !fin; i++) {
        uint32_t push = g_es[i] ? g_et[i] + 2u : g_et[i] - 3u;
        while ((int32_t)(push - (now + step)) >= 0 && !fin) {
            now += step;
            NOTE(iso15693_tag_dec_idle(&d, now), now);
        }
        if (fin)
            break;
        if ((int32_t)(push - now) > 0)
            now = push;
        uint32_t t = g_es[i] ? g_et[i] : g_et[i] - gap;
        if (!g_es[i] && !have_f0) {
            have_f0 = 1;
            o.f0 = t;
        }
        NOTE(iso15693_tag_dec_edge(&d, t, g_es[i] != 0), now);
        if (fin)
            break;
    }
    o.next = i;
    while ((int32_t)(end + 20000u - now) > 0 && !fin) {
        now += step;
        NOTE(iso15693_tag_dec_idle(&d, now), now);
    }
#undef NOTE
    if (fin) {   /* sticky */
        CHECK(iso15693_tag_dec_idle(&d, now + 100000u) == r && iso15693_tag_dec_edge(&d, now + 100001u, false) == r &&
              iso15693_tag_dec_edge(&d, now + 100002u, true) == r);
    }
    o.res = r;
    o.st = iso15693_tag_dec_result(&d, &o.len, &o.t_rise, &o.coding);
    *nowp = now;
    return o;
}

static tag_out_t tag_feed(uint32_t gap, uint32_t nw, uint32_t end, uint8_t *buf, uint32_t max,
                          const iso15693_tag_dec_cfg_t *dc, uint32_t step, uint32_t origin)
{
    uint32_t now = origin;
    return tag_feed_from(gap, nw, 0, end + origin, buf, max, dc, step, &now);
}

/* pauses of a frame (ticks); width_nfc 0 -> random 81..128/fc */
static uint32_t g_fl[2000], g_wd[2000];
static uint32_t tag_pauses(const uint8_t *w, uint32_t n, uint32_t coding, uint32_t width_nfc, uint32_t *end)
{
    uint32_t e;
    uint32_t np = synth15693_vcd_falls(w, n, coding, g_fl, 2000, &e);
    CHECK(np > 0u);
    for (uint32_t i = 0; i < np; i++) {
        g_fl[i] *= TPF;
        g_wd[i] = (width_nfc ? width_nfc : 81u + rnd() % 48u) * TPF;
    }
    *end = e * TPF;
    return np;
}

static uint32_t g_nw;
static tag_out_t tag_run(const synth15693_tag_cfg_t *s, uint32_t np, uint32_t end, uint8_t *buf, uint32_t max,
                         const iso15693_tag_dec_cfg_t *dc, uint32_t step, uint32_t origin)
{
    uint32_t endt;
    uint32_t nw = synth15693_tag_words(s, g_fl, g_wd, np, end, g_words, MAXW, g_true, &endt);
    g_nw = nw;
    CHECK(nw > 0u);
    acc_events(&s->m, nw, origin);
    return tag_feed(s->m.gap_cyc, nw, endt, buf, max, dc, step, origin);
}

static int tag_expect_ok(const synth15693_tag_cfg_t *s, const uint8_t *w, uint32_t n, uint32_t coding,
                         uint32_t np, uint32_t end, uint32_t step, const char *tag)
{
    static uint8_t buf[256];
    tag_out_t o = tag_run(s, np, end, buf, sizeof buf, NULL, step, 0);
    int ok = o.res == ISO15693_DEC_DONE && o.st == RF_OK && o.len == n && memcmp(buf, w, n) == 0 && o.eofs == 1 &&
             o.dones == 1 && o.coding == (coding == 4u ? 4u : 0u);
    CHECKM(ok, "%s: n %u coding %u res %d st %d len %u eofs %d", tag, n, coding, o.res, o.st, o.len, o.eofs);
    if (!ok)
        return 0;
    /* t_eof_rise = the env START of the EOF pause's end, exactly */
    uint32_t k = 0;
    for (uint32_t i = 1; i < g_nw && !k; i++)
        if (g_es[i] && g_et[i] == o.t_rise)
            k = i;
    CHECKM(k > 0u, "%s: t_eof_rise %u is no START", tag, o.t_rise);
    int64_t rise = synth15693_tag_time(s, g_fl[np - 1u] + g_wd[np - 1u]);
    int64_t dr = (int64_t)o.t_rise - rise;
    int64_t lim = (int64_t)s->bound_jitter + TPF + 4 +   /* first carrier edge + START quantisation */
                  (s->ask10 ? (int64_t)s->slow_ticks + 60 * (int64_t)s->ripple_n : 0);
    CHECKM(dr >= -lim && dr <= lim, "%s: t_eof_rise %u vs %lld", tag, o.t_rise, (long long)rise);
    /* EOF reported after the EOF fall's END word, DONE after the rise's START */
    CHECK((int32_t)(o.fin_now - o.t_rise) >= (int32_t)ISO15693_TAG_SPIKE_TICKS);
    CHECK((int32_t)(o.fin_now - o.eof_now) >= 0);
    return 1;
}

static void test_tag_bytes(void)
{
    uint8_t w[256];
    uint32_t end;
    /* every byte value, 1-of-4 and 1-of-256, 100 % (81..128/fc) and 10 % shapes */
    for (uint32_t shape = 0; shape < 2u; shape++) {
        for (uint32_t f = 0; f < 4u; f++) {
            synth15693_tag_cfg_t s;
            synth15693_tag_defaults(&s);
            s.ask10 = (uint8_t)shape;
            s.m.seed = f + 10u * shape + 1u;
            s.bound_jitter = 2;
            for (uint32_t i = 0; i < 64u; i++)
                w[i] = (uint8_t)(f * 64u + ((i * 29u) & 63u));
            uint32_t np = tag_pauses(w, 64, 4, shape ? 128 : 0, &end);
            tag_expect_ok(&s, w, 64, 4, np, end, 64, shape ? "1-of-4 10 %" : "1-of-4 100 %");
            s.m.mode = SYNTH15693_STEADY;   /* 21 M ticks per 64 B: steady comparator for speed */
            np = tag_pauses(w, 64, 256, shape ? 128 : 0, &end);
            tag_expect_ok(&s, w, 64, 256, np, end, 997, shape ? "1-of-256 10 %" : "1-of-256 100 %");
        }
    }
    /* 1..64 B, both codings, sparse / dense, 10 % with ripple at the edges */
    for (uint32_t n = 1; n <= 64u; n++) {
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.seed = n;
        s.ask10 = (uint8_t)(n & 1u);
        s.m.mode = (uint8_t)(n % 3u == 1u ? SYNTH15693_STEADY : SYNTH15693_DENSE);   /* the tag comparator is never sparse */
        rand_bytes(w, n);
        uint32_t np = tag_pauses(w, n, 4, s.ask10 ? 128u : 0u, &end);
        tag_expect_ok(&s, w, n, 4, np, end, 100u + n, "len 1-of-4");
        if ((n & 7u) == 1u || n == 64u) {
            s.m.mode = SYNTH15693_STEADY;
            np = tag_pauses(w, n, 256, s.ask10 ? 128u : 0u, &end);
            tag_expect_ok(&s, w, n, 256, np, end, 1999, "len 1-of-256");
        }
    }
    /* the real encoders: pcd_encode (both pause widths) and pcd_encode256 */
    for (uint32_t k = 0; k < 6u; k++) {
        static rf_action_t a[ISO15693_PCD_ACTIONS_MAX];
        uint32_t n = 1u + rnd() % 64u;
        rand_bytes(w, n);
        iso15693_pcd_tx_t c = { (uint8_t)(3u + (k & 1u)), 0 };
        size_t na = k < 4u ? iso15693_pcd_encode(w, n, &c, a, ISO15693_PCD_ACTIONS_MAX)
                           : iso15693_pcd_encode256(w, n > 8u ? 8u : n, a, ISO15693_PCD_ACTIONS_MAX);
        if (k >= 4u && n > 8u)
            n = 8u;
        uint32_t tot;
        uint32_t np = synth15693_actions_pauses(a, (uint32_t)na, g_fl, g_wd, 2000, &tot);
        for (uint32_t i = 0; i < np; i++) {
            g_fl[i] *= TPF;
            g_wd[i] *= TPF;
        }
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.seed = k + 99u;
        if (k >= 4u)
            s.m.mode = SYNTH15693_STEADY;
        tag_expect_ok(&s, w, n, k < 4u ? 4u : 256u, np, tot * TPF, 50, "real encoder");
    }
}

/* the decoder on exact hand-made edges (no meter): fall/rise pairs */
typedef struct { uint32_t t; uint8_t rise; } edge_t;
static edge_t g_ed[4000];
static uint32_t ed_n;
static void ed_pause(uint32_t f, uint32_t w)
{
    g_ed[ed_n].t = f;
    g_ed[ed_n++].rise = 0;
    g_ed[ed_n].t = f + w;
    g_ed[ed_n++].rise = 1;
}
/* feed edges with _idle in between (now = edge time + its report delay) */
static iso15693_dec_res_t ed_run(iso15693_tag_dec_t *d, uint32_t until, uint32_t *fin_now)
{
    iso15693_dec_res_t r = ISO15693_DEC_MORE;
    uint32_t now = 0;
    for (uint32_t i = 0; i < ed_n; i++) {
        uint32_t push = g_ed[i].rise ? g_ed[i].t + 2u : g_ed[i].t + ISO15693_TAG_ENV_GAP_TICKS;
        while (now + 50u <= push) {
            now += 50u;
            r = iso15693_tag_dec_idle(d, now);
            if (r != ISO15693_DEC_MORE && r != ISO15693_DEC_EOF)
                goto out;
        }
        r = iso15693_tag_dec_edge(d, g_ed[i].t, g_ed[i].rise != 0);
        if (r != ISO15693_DEC_MORE && r != ISO15693_DEC_EOF)
            goto out;
    }
    while (now < until) {
        now += 50u;
        r = iso15693_tag_dec_idle(d, now);
        if (r != ISO15693_DEC_MORE && r != ISO15693_DEC_EOF)
            break;
    }
out:
    if (fin_now)
        *fin_now = now;
    return r;
}

/* frame edges: SOF at f0, data falls at the nominal ticks + delta[k] for fall index k */
static void ed_frame(uint32_t f0, const uint8_t *w, uint32_t n, uint32_t coding, uint32_t di, int32_t delta)
{
    uint32_t fl[300], e;
    uint32_t np = synth15693_vcd_falls(w, n, coding, fl, 300, &e);
    ed_n = 0;
    for (uint32_t i = 0; i < np; i++)
        ed_pause(f0 + fl[i] * TPF + (i == di ? (uint32_t)delta : 0u), 640);
}

static void test_tag_bounds(void)
{
    uint8_t w[8] = { 0x1B, 0x00, 0xFF, 0x80 }, buf[16];
    iso15693_tag_dec_t d;
    uint32_t len, tr;
    uint8_t cod;
    const uint32_t F0 = 10000;
    /* 1-of-4: a data fall at +-tol4 passes, +-(tol4 + 16) fails (exact edges) */
    for (uint32_t di = 2; di < 2u + 16u; di += 5u) {
        for (int32_t dlt = -256; dlt <= 256; dlt += 16) {
            const int32_t lim = (int32_t)ISO15693_TAG_TOL4_TICKS;
            int32_t dd = dlt == -256 ? -(lim + 16) : dlt == 256 ? lim + 16 : dlt == -240 ? -lim : dlt == 240 ? lim : dlt;
            ed_frame(F0, w, 4, 4, di, dd);
            iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
            iso15693_dec_res_t r = ed_run(&d, 200000, NULL);
            rf_status_t st = iso15693_tag_dec_result(&d, &len, &tr, &cod);
            if (dd >= -lim && dd <= lim)
                CHECKM(r == ISO15693_DEC_DONE && st == RF_OK && len == 4u && memcmp(buf, w, 4) == 0 && cod == 4u,
                       "1-of-4 fall %u delta %d: r %d st %d len %u", di, dd, r, st, len);
            else
                CHECKM(r == ISO15693_DEC_ERR && st == RF_FRAMEERR, "1-of-4 fall %u delta %d: r %d", di, dd, r);
        }
    }
    /* SOF second fall: 3200 +- tol4, 4480 +- tol256 */
    for (int32_t dd = -300; dd <= 300; dd += 20) {
        for (uint32_t cd = 4; cd <= 256u; cd += 252u) {
            const int32_t lim = (int32_t)(cd == 4u ? ISO15693_TAG_TOL4_TICKS : ISO15693_TAG_TOL256_TICKS);
            ed_frame(F0, w, 1, cd, 1, dd);
            iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
            iso15693_dec_res_t r = ed_run(&d, 2000000, NULL);
            if (dd >= -lim && dd <= lim)
                CHECKM(r == ISO15693_DEC_DONE && buf[0] == w[0], "SOF2 coding %u delta %d: r %d", cd, dd, r);
            else
                CHECKM(r != ISO15693_DEC_DONE, "SOF2 coding %u delta %d: r %d", cd, dd, r);
        }
    }
    /* 1-of-256 near rule (s <= 3, tol256 280) and far rule (nearest odd, tol 560) */
    {
        const int32_t near = (int32_t)ISO15693_TAG_TOL256_TICKS, far = (int32_t)ISO15693_TAG_TOL256_FAR_TICKS;
        const uint8_t vals[6] = { 0x00, 0x01, 0x02, 0x7F, 0xFE, 0xFF };
        for (uint32_t vi = 0; vi < 6u; vi++) {
            uint8_t ww[2] = { vals[vi], 0x55 };
            const int is_near = vals[vi] <= 1u;              /* s = 1, 3 */
            const int32_t lim = is_near ? near : far;
            const int32_t ds[6] = { -lim, lim, -(lim + 16), lim + 16, -(near + 16), near + 16 };
            for (uint32_t k = 0; k < 6u; k++) {
                if (!is_near && k >= 4u)
                    continue;
                if (vals[vi] == 0x00 && ds[k] < -(int32_t)640)
                    continue;
                ed_frame(F0, ww, 2, 256, 2, ds[k]);
                iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
                iso15693_dec_res_t r = ed_run(&d, 3000000, NULL);
                const int pass = ds[k] >= -lim && ds[k] <= lim;
                if (pass)
                    CHECKM(r == ISO15693_DEC_DONE && buf[0] == vals[vi] && buf[1] == 0x55 && d.coding == 0u,
                           "1-of-256 value %02X delta %d: r %d", vals[vi], ds[k], r);
                else
                    CHECKM(r == ISO15693_DEC_ERR, "1-of-256 value %02X delta %d: r %d", vals[vi], ds[k], r);
            }
        }
        /* the EOF (s = 2) at +-tol256 passes; +-(tol256 + 16) fails */
        {
            const int32_t ys[5] = { -near, near, -(near + 16), near + 16, 0 };
            uint8_t ww[1] = { 0x80 };
            for (uint32_t yi = 0; yi < 5u; yi++) {
                const int32_t y = ys[yi];
                ed_frame(F0, ww, 1, 256, 3, y);
                iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
                iso15693_dec_res_t r = ed_run(&d, 3000000, NULL);
                if (y >= -near && y <= near)
                    CHECKM(r == ISO15693_DEC_DONE, "EOF delta %d: r %d", y, r);
                else
                    CHECKM(r == ISO15693_DEC_ERR, "EOF delta %d: r %d", y, r);
            }
        }
        /* an even landing beyond the far tolerance is an error, never a wrong byte */
        uint8_t ww[2] = { 0x40, 0x41 };
        ed_frame(F0, ww, 2, 256, 2, 640);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 3000000, NULL) == ISO15693_DEC_ERR);
    }
    /* negative and > L + tol positions -> ERR (no wrap into the multiply) */
    {
        ed_frame(F0, w, 4, 4, 5, -1000);                     /* symbol 3 (v 0): pos -360, before its origin */
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_ERR);
        /* 1-of-256: a fall 2^31 + x ticks later (huge pos) */
        ed_n = 0;
        ed_pause(F0, 640);
        ed_pause(F0 + 4480u, 640);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 0, NULL) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_edge(&d, F0 + 5120u + 0x80000064u, false) == ISO15693_DEC_MORE);   /* pending */
        CHECK(iso15693_tag_dec_idle(&d, F0 + 5120u + 0x80000064u + 300u) == ISO15693_DEC_ERR && d.n == 0u);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 0, NULL) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_edge(&d, F0 + 5120u + 327680u + 561u, false) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_idle(&d, F0 + 5120u + 327680u + 561u + 300u) == ISO15693_DEC_ERR && d.n == 0u);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 0, NULL) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_edge(&d, F0 + 5120u + 327680u + 2000u, false) == ISO15693_DEC_ERR);   /* deadline first */
    }
    /* two falls in one symbol; EOF mid-byte; missing symbol; EOF with no byte */
    {
        uint32_t fl[64], e;
        uint32_t np = synth15693_vcd_falls(w, 2, 4, fl, 64, &e);
        ed_n = 0;
        for (uint32_t i = 0; i < np; i++) {
            ed_pause(F0 + fl[i] * TPF, 640);
            if (i == 4u)
                ed_pause(F0 + fl[i] * TPF + 1280u, 640);     /* second pause in the same symbol */
        }
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_ERR);
        /* EOF after 2 symbols of byte 1 */
        ed_n = 0;
        for (uint32_t i = 0; i < 2u + 4u + 2u; i++)
            ed_pause(F0 + fl[i] * TPF, 640);
        ed_pause(F0 + (fl[7] / 1024u * 1024u + 1024u + 256u) * TPF, 640);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_ERR && iso15693_tag_dec_result(&d, &len, NULL, NULL) ==
              RF_FRAMEERR && len == 1u);
        /* missing symbol (the 4th data pause removed): _idle ERR at g + L + tol */
        ed_n = 0;
        for (uint32_t i = 0; i < 5u; i++)
            if (i != 4u)
                ed_pause(F0 + fl[i] * TPF, 640);
        uint32_t fin;
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 200000, &fin) == ISO15693_DEC_ERR);
        const uint32_t g2 = F0 + (1024u + 2u * 1024u) * TPF;   /* origin of the missing symbol */
        CHECKM(fin >= g2 + MISS4_TICKS && fin < g2 + MISS4_TICKS + 100u, "missing symbol ERR at %u (g %u)", fin, g2);
        /* EOF straight after the SOF: no byte -> ERR */
        ed_n = 0;
        ed_pause(F0, 640);
        ed_pause(F0 + 3200u, 640);
        ed_pause(F0 + 5120u + 1280u, 640);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_ERR);
    }
    /* overflow: max bytes */
    {
        ed_frame(F0, w, 4, 4, 99, 0);
        iso15693_tag_dec_start(&d, NULL, buf, 3);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_ERR &&
              iso15693_tag_dec_result(&d, &len, NULL, NULL) == RF_OVERFLOW && len == 3u);
        iso15693_tag_dec_start(&d, NULL, buf, 4);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_DONE);
        iso15693_tag_dec_start(&d, NULL, NULL, 4);
        CHECK(ed_run(&d, 200000, NULL) == ISO15693_DEC_ERR &&
              iso15693_tag_dec_result(&d, &len, NULL, NULL) == RF_OVERFLOW && len == 0u);
    }
}

/* the lone EOF (inventory slot / option-flag answer) vs an SOF's first pause */
#define LONE_DEC_TICKS (ISO15693_TAG_LONE_QUIET_TICKS + ISO15693_TAG_ENV_GAP_TICKS + ISO15693_TAG_DEC_LAG_TICKS)
_Static_assert(LONE_DEC_TICKS == 10044u, "§6.3 / D-S1.3 lone EOF decision instant");
static void test_tag_lone_eof(void)
{
    uint8_t buf[64], w[16];
    /* k >= 24: the lone EOF comes only ~3167 ticks after the capture start (< LONE_LEAD
     * of carrier seen by the decoder): never LONE_EOF [D-S1.3]; a frame after it decodes */
    for (uint32_t k = 0; k < 28u; k++) {
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.seed = k + 5u;
        s.ask10 = (uint8_t)(k & 1u);
        s.ripple_n = 0;                                    /* t_eof_rise = word 2 below */
        s.bound_jitter = 3;
        s.m.mode = (uint8_t)(k % 3u == 2u ? SYNTH15693_STEADY : SYNTH15693_DENSE);
        const uint32_t width = (81u + (k * 7u) % 48u) * TPF;
        /* lone EOF (>= 12000 ticks of carrier after the capture start), then (optionally)
         * a frame >= t2 = 4192/fc after the rise */
        const int short_lead = k >= 24u;
        uint32_t np = 1;
        g_fl[0] = short_lead ? 0u : 9000u + (k * 397u) % 3000u;
        g_wd[0] = width;
        uint32_t end = g_fl[0] + 4000u;
        if (k >= 8u && k != 24u && k != 25u) {
            rand_bytes(w, 3);
            uint32_t e2, fl2[64];
            uint32_t n2 = synth15693_vcd_falls(w, 3, (k & 2u) ? 256u : 4u, fl2, 64, &e2);
            const uint32_t at = g_fl[0] + width + 4192u * TPF + (k * 131u) % 3000u;
            for (uint32_t i = 0; i < n2; i++) {
                g_fl[np] = at + fl2[i] * TPF;
                g_wd[np++] = 640;
            }
            end = at + e2 * TPF;
            if (k & 2u)
                s.m.mode = SYNTH15693_STEADY;
        }
        uint32_t endt;
        uint32_t nw = synth15693_tag_words(&s, g_fl, g_wd, np, end, g_words, MAXW, g_true, &endt);
        acc_events(&s.m, nw, 0);
        uint32_t now = 0;
        tag_out_t o = tag_feed_from(s.m.gap_cyc, nw, 0, endt, buf, sizeof buf, NULL, 37, &now);
        if (short_lead) {
            if (k < 26u)
                CHECKM(o.res == ISO15693_DEC_MORE, "short-lead lone EOF %u: res %d", k, o.res);
            else
                CHECKM(o.res == ISO15693_DEC_DONE && o.len == 3u && memcmp(buf, w, 3) == 0,
                       "short-lead lone EOF %u, then a frame: res %d len %u", k, o.res, o.len);
            continue;
        }
        CHECKM(o.res == ISO15693_DEC_LONE_EOF && o.st == RF_OK && o.len == 0u, "lone EOF %u: res %d", k, o.res);
        /* t_eof_rise = the START of the pause end (word 2); decided not before f0 + 10044 */
        CHECKM(g_es[2] && o.t_rise == g_et[2], "lone EOF %u: t_rise %u vs %u", k, o.t_rise, g_et[2]);
        CHECKM((int32_t)(o.fin_now - o.f0) >= (int32_t)LONE_DEC_TICKS &&
                   (int32_t)(o.fin_now - o.f0) < (int32_t)LONE_DEC_TICKS + 37,
               "lone EOF %u decided at f0 + %d", k, (int32_t)(o.fin_now - o.f0));
        if (k >= 8u) {
            iso15693_tag_dec_t dummy;
            (void)dummy;
            tag_out_t o2 = tag_feed_from(s.m.gap_cyc, nw, o.next, endt, buf, sizeof buf, NULL, 37, &now);
            CHECKM(o2.res == ISO15693_DEC_DONE && o2.len == 3u && memcmp(buf, w, 3) == 0,
                   "frame after lone EOF %u: res %d len %u", k, o2.res, o2.len);
        }
    }
    /* exact edges [D-S1.3]: the carrier since the decoder's first call (an _edge: its
     * time; a rise at start-up: the carrier starts there) must reach LONE_LEAD by f0;
     * LONE_EOF exactly when now - G - lag >= f0 + LONE_QUIET */
    iso15693_tag_dec_t d;
    uint32_t tr;
    const uint32_t LEAD = ISO15693_TAG_LONE_LEAD_TICKS, QUIET = ISO15693_TAG_LONE_QUIET_TICKS;
    const uint32_t F = 1000u + LEAD;
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    CHECK(iso15693_tag_dec_edge(&d, 1000, true) == ISO15693_DEC_MORE);   /* carrier from 1000 */
    CHECK(iso15693_tag_dec_edge(&d, F, false) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_edge(&d, F + 600u, true) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_idle(&d, F + LONE_DEC_TICKS - 1u) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_idle(&d, F + LONE_DEC_TICKS) == ISO15693_DEC_LONE_EOF);
    CHECK(iso15693_tag_dec_result(&d, NULL, &tr, NULL) == RF_OK && tr == F + 600u);
    /* one tick less carrier: not a lone EOF (back to HUNT at f0 + QUIET); the same for a
     * pause LEAD - 1 after that pause's rise; a pause LEAD after the next rise is one */
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    iso15693_tag_dec_edge(&d, 1000, true);
    iso15693_tag_dec_edge(&d, F - 1u, false);
    iso15693_tag_dec_edge(&d, F + 600u, true);
    CHECK(iso15693_tag_dec_idle(&d, F - 1u + LONE_DEC_TICKS) == ISO15693_DEC_MORE);
    {
        const uint32_t f1 = F + 600u + LEAD - 1u, f2 = f1 + 600u + LEAD;
        CHECK(iso15693_tag_dec_edge(&d, f1, false) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_edge(&d, f1 + 600u, true) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_idle(&d, f1 + LONE_DEC_TICKS) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_edge(&d, f2, false) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_edge(&d, f2 + 600u, true) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_idle(&d, f2 + LONE_DEC_TICKS - 1u) == ISO15693_DEC_MORE);
        CHECK(iso15693_tag_dec_idle(&d, f2 + LONE_DEC_TICKS) == ISO15693_DEC_LONE_EOF);
        CHECK(iso15693_tag_dec_result(&d, NULL, &tr, NULL) == RF_OK && tr == f2 + 600u);
    }
    /* first call _idle(now): the carrier counts from now - G - lag */
    for (uint32_t m = 0; m < 2u; m++) {
        const uint32_t N = 5000u, f0 = N - ISO15693_TAG_ENV_GAP_TICKS - ISO15693_TAG_DEC_LAG_TICKS + LEAD - 1u + m;
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(iso15693_tag_dec_idle(&d, N) == ISO15693_DEC_MORE);
        iso15693_tag_dec_edge(&d, f0, false);
        iso15693_tag_dec_edge(&d, f0 + 500u, true);
        CHECKM(iso15693_tag_dec_idle(&d, f0 + LONE_DEC_TICKS) == (m ? ISO15693_DEC_LONE_EOF : ISO15693_DEC_MORE),
               "idle-first lead %u", LEAD - 1u + m);
    }
    /* a fresh decoder whose first call is the fall (a re-fed edge): never a lone EOF */
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    iso15693_tag_dec_edge(&d, 50000, false);
    iso15693_tag_dec_edge(&d, 50600, true);
    CHECK(iso15693_tag_dec_idle(&d, 50000u + 4u * LONE_DEC_TICKS) == ISO15693_DEC_MORE);
    /* a decoder started inside a pause: the stray rise restarts the carrier */
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    CHECK(iso15693_tag_dec_idle(&d, 100) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_edge(&d, 300, true) == ISO15693_DEC_MORE);
    iso15693_tag_dec_edge(&d, 300u + LEAD - 1u, false);
    iso15693_tag_dec_edge(&d, 300u + LEAD + 500u, true);
    CHECK(iso15693_tag_dec_idle(&d, 300u + 4u * LONE_DEC_TICKS) == ISO15693_DEC_MORE);
    /* idle for more than 2^31 ticks: the carrier stays qualified (no int32 wrap) */
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    CHECK(iso15693_tag_dec_idle(&d, 100) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_idle(&d, 100u + 2u * LEAD) == ISO15693_DEC_MORE);
    {
        const uint32_t f0 = 100u + 0x90000000u;
        iso15693_tag_dec_edge(&d, f0, false);
        iso15693_tag_dec_edge(&d, f0 + 500u, true);
        CHECK(iso15693_tag_dec_idle(&d, f0 + LONE_DEC_TICKS) == ISO15693_DEC_LONE_EOF);
    }
    /* a fall at f0 + 4760 still makes a 1-of-256 SOF; f0 + 4761 .. f0 + QUIET is a new P0;
     * one at f0 + QUIET + 1 is late: LONE_EOF, not consumed */
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    iso15693_tag_dec_edge(&d, 1000, true);
    iso15693_tag_dec_edge(&d, F, false);
    iso15693_tag_dec_edge(&d, F + 600u, true);
    CHECK(iso15693_tag_dec_edge(&d, F + 4760u, false) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_edge(&d, F + 5400u, true) == ISO15693_DEC_MORE && d.coding == 0u);
    for (uint32_t m = 0; m < 3u; m++) {
        const uint32_t f1 = F + (m == 0u ? 4761u : m == 1u ? QUIET : QUIET + 1u);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        iso15693_tag_dec_edge(&d, 1000, true);
        iso15693_tag_dec_edge(&d, F, false);
        iso15693_tag_dec_edge(&d, F + 600u, true);
        if (m < 2u) {
            CHECK(iso15693_tag_dec_edge(&d, f1, false) == ISO15693_DEC_MORE);
            CHECK(iso15693_tag_dec_edge(&d, f1 + 600u, true) == ISO15693_DEC_MORE);
            /* the new P0 had 4761 - 600 ticks of carrier before it: not a lone EOF */
            CHECK(iso15693_tag_dec_idle(&d, f1 + 4u * LONE_DEC_TICKS) == ISO15693_DEC_MORE);
        } else {
            CHECK(iso15693_tag_dec_edge(&d, f1, false) == ISO15693_DEC_LONE_EOF);
        }
    }
    /* a sub-spike dip after the deadline: the spike's own edge reveals LONE_EOF */
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    iso15693_tag_dec_edge(&d, 1000, true);
    iso15693_tag_dec_edge(&d, F, false);
    iso15693_tag_dec_edge(&d, F + 600u, true);
    CHECK(iso15693_tag_dec_edge(&d, F + QUIET - 50u, false) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_edge(&d, F + QUIET + 50u, true) == ISO15693_DEC_LONE_EOF);
    CHECK(iso15693_tag_dec_result(&d, NULL, &tr, NULL) == RF_OK && tr == F + 600u);
    /* a pause that is neither SOF spacing restarts P0: a stray pause, then a real SOF */
    {
        uint8_t ww[2] = { 0x42, 0x99 };
        ed_frame(20000, ww, 2, 4, 99, 0);
        memmove(&g_ed[2], &g_ed[0], ed_n * sizeof g_ed[0]);
        g_ed[0].t = 20000 - 1900;
        g_ed[0].rise = 0;
        g_ed[1].t = 20000 - 1900 + 600;
        g_ed[1].rise = 1;
        ed_n += 2;
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 500000, NULL) == ISO15693_DEC_DONE && buf[0] == 0x42 && buf[1] == 0x99);
    }
}

/* ---- S4's loop (§11 steps 5/6) on exact edges, with the [O-S1.11] re-feed ---- */
typedef struct {
    iso15693_dec_res_t r;
    rf_status_t st;
    uint32_t len, t_rise;
    uint8_t b[16];
} eng_ev_t;
static eng_ev_t g_ev[64];
static uint32_t ev_n;

static uint32_t ed_push(uint32_t i)
{
    return g_ed[i].rise ? g_ed[i].t + 2u : g_ed[i].t + ISO15693_TAG_ENV_GAP_TICKS;
}
/* append a frame's pauses (640 ticks) at f0; bit i of drop (i < 32) drops pause i (0/1:
 * the SOF pauses), drop_eof the EOF pause. Returns the (last pause's) rise. */
static uint32_t ed_add_frame(uint32_t f0, const uint8_t *w, uint32_t n, uint32_t coding, uint32_t drop, int drop_eof)
{
    uint32_t fl[300], e;
    const uint32_t np = synth15693_vcd_falls(w, n, coding, fl, 300, &e);
    uint32_t last = f0;
    for (uint32_t i = 0; i < np; i++) {
        if ((i < 32u && (drop & (1u << i))) || (drop_eof && i + 1u == np))
            continue;
        ed_pause(f0 + fl[i] * TPF, 640);
        last = f0 + fl[i] * TPF + 640u;
    }
    return last;
}
/* _idle every 50 ticks from now0 while no edge is due (an edge comes at its push tick);
 * edges due by now0 are skipped (the decoder starts there). Every final result is
 * recorded and restarts the decoder, which is first fed the ERR fall (refeed:
 * iso15693_tag_dec_err_fall) and then the final _edge call's own edge. */
static void eng_run(uint32_t now0, uint32_t until, int refeed)
{
    static uint8_t buf[64];
    iso15693_tag_dec_t d;
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    ev_n = 0;
    uint32_t now = now0, i = 0;
    while (i < ed_n && (int32_t)(ed_push(i) - now0) <= 0)
        i++;
    while (i < ed_n || (int32_t)(until - now) > 0) {
        iso15693_dec_res_t r;
        int from_edge = 0;
        uint32_t et = 0;
        bool er = false;
        if (i < ed_n && (int32_t)(ed_push(i) - (now + 50u)) < 0) {
            et = g_ed[i].t;
            er = g_ed[i].rise != 0;
            i++;
            from_edge = 1;
            r = iso15693_tag_dec_edge(&d, et, er);
        } else {
            now += 50u;
            r = iso15693_tag_dec_idle(&d, now);
        }
        if (r == ISO15693_DEC_MORE || r == ISO15693_DEC_EOF)
            continue;
        if (ev_n < 64u) {
            eng_ev_t *e = &g_ev[ev_n++];
            e->r = r;
            e->st = iso15693_tag_dec_result(&d, &e->len, &e->t_rise, NULL);
            memcpy(e->b, buf, e->len < 16u ? e->len : 16u);
        }
        uint32_t ef = 0;
        const bool has_ef = refeed && r == ISO15693_DEC_ERR && iso15693_tag_dec_err_fall(&d, &ef);
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        if (has_ef)
            CHECK(iso15693_tag_dec_edge(&d, ef, false) == ISO15693_DEC_MORE);
        if (from_edge)
            CHECK(iso15693_tag_dec_edge(&d, et, er) == ISO15693_DEC_MORE);
    }
}
static uint32_t eng_count(iso15693_dec_res_t r)
{
    uint32_t c = 0;
    for (uint32_t i = 0; i < ev_n; i++)
        c += g_ev[i].r == r;
    return c;
}

/* [D-S1.3] / [O-S1.11]: no false lone EOF from a damaged or half-seen frame; the ERR
 * fall re-feed keeps the next request (§11 step 6, Feas 13) */
static void test_tag_engine(void)
{
    const uint32_t T3 = 6432u * TPF, T2 = 4192u * TPF;
    /* SOF pause 1, 2 or both missed (long carrier before the frame), every first-symbol
     * value: no LONE_EOF; the real lone EOF t3 later is one, and a frame after it decodes.
     * (The frame's last symbol is 0: see the tail note below.) */
    for (uint32_t v = 0; v < 4u; v++) {
        for (uint32_t drop = 1; drop <= 3u; drop++) {
            uint8_t w[3] = { (uint8_t)(0xB0u | v), 0xA5, 0x3C }, wb[2] = { 0x26, 0x01 };
            ed_n = 0;
            const uint32_t r1 = ed_add_frame(40000u, w, 3, 4, drop, 0);
            const uint32_t fl = r1 - 640u + T3;
            ed_pause(fl, 640);
            const uint32_t rb = ed_add_frame(fl + 640u + T2, wb, 2, 4, 0, 0);
            eng_run(0, rb + 100000u, 1);
            CHECKM(ev_n == 2u && g_ev[0].r == ISO15693_DEC_LONE_EOF && g_ev[0].t_rise == fl + 640u &&
                       g_ev[1].r == ISO15693_DEC_DONE && g_ev[1].len == 2u && memcmp(g_ev[1].b, wb, 2) == 0,
                   "SOF pauses missed (mask %u), first symbol %u: %u results, first %d", drop, v, ev_n,
                   ev_n ? (int)g_ev[0].r : -1);
        }
    }
    /* the decoder (re)started anywhere inside a 1-of-4 frame (after an ERR, an env
     * overrun restart) or fed a damaged frame: never a LONE_EOF but the real one t3 after
     * the frame. Tail note (documented, D-S1.3): a desynchronised decoder reads the last
     * data pause + the EOF pause as an SOF when the last symbol is 2 (640/fc apart: a
     * 1-of-4 SOF, missing-symbol ERR before the lone EOF) or 1 (896/fc: a 1-of-256 SOF
     * that takes the lone EOF as a data byte and ERRs later: no LONE_EOF at all). */
    uint32_t bad_ok = 0, bad_n = 0;
    for (uint32_t k = 0; k < 16u; k++) {
        uint8_t w[4];
        rand_bytes(w, 4);
        const uint32_t vl = k & 3u;                           /* the last symbol */
        w[3] = (uint8_t)((w[3] & 0x3Fu) | (vl << 6));
        ed_n = 0;
        const uint32_t r1 = ed_add_frame(40000u, w, 4, 4, 0, 0);
        const uint32_t fl = r1 - 640u + T3, until = fl + 800000u;   /* > a 1-of-256 missing-symbol ERR */
        ed_pause(fl, 640);
        const uint32_t npf = ed_n / 2u - 1u;                  /* pauses of the frame */
        for (uint32_t i = 0; i < npf; i++) {
            for (uint32_t at = 0; at < 2u; at++) {
                const uint32_t now0 = at ? g_ed[2u * i].t + 400u : g_ed[2u * i + 1u].t + 100u;
                eng_run(now0, until, 1);
                const uint32_t nl = eng_count(ISO15693_DEC_LONE_EOF);
                const int last_lone = ev_n != 0u && g_ev[ev_n - 1u].r == ISO15693_DEC_LONE_EOF &&
                                      g_ev[ev_n - 1u].t_rise == fl + 640u;
                if (vl == 1u && i + 2u < npf)                 /* the decoder sees the last data pause */
                    CHECKM(nl == 0u && ev_n != 0u && g_ev[ev_n - 1u].r == ISO15693_DEC_ERR,
                           "restart at pause %u (%s), last symbol 1: %u results, %u LONE", i, at ? "inside" : "after",
                           ev_n, nl);
                else
                    CHECKM(nl == 1u && last_lone, "restart at pause %u (%s) of frame %u: %u results, %u LONE", i,
                           at ? "inside" : "after", k, ev_n, nl);
            }
        }
        /* a bad data fall (a slot late): ERR (or an early EOF), re-fed; any LONE_EOF is the real one */
        for (uint32_t i = 2; i + 1u < npf; i++) {
            ed_n = 0;
            ed_add_frame(40000u, w, 4, 4, 0, 0);
            g_ed[2u * i].t += 640u;
            g_ed[2u * i + 1u].t += 640u;
            ed_pause(fl, 640);
            eng_run(0, until, 1);
            uint32_t false_lone = 0;
            for (uint32_t e = 0; e < ev_n; e++)
                false_lone += g_ev[e].r == ISO15693_DEC_LONE_EOF && g_ev[e].t_rise != fl + 640u;
            CHECKM(false_lone == 0u && ev_n != 0u && g_ev[0].r != ISO15693_DEC_LONE_EOF,
                   "bad data fall %u of frame %u: %u results, %u false LONE", i, k, ev_n, false_lone);
            bad_n++;
            bad_ok += eng_count(ISO15693_DEC_LONE_EOF) == 1u;
        }
    }
    printf("  tag: damaged 1-of-4 frame (one data fall a slot late), then a lone EOF: %u / %u recognised, "
           "0 false\n", bad_ok, bad_n);
    /* §11 step 6 / Feas 13: a 1-of-256 frame loses its EOF; the next request's first SOF
     * pause (t2 later, inside the open 65536/fc symbol) is the ERR fall, re-fed: the
     * request decodes. Without the re-feed it is lost (a 1-of-4 one is never a lone EOF;
     * a 1-of-256 one seen from its second SOF pause on is the D-S1.3 residual). The ERR
     * needs the open symbol's last byte <= 0xED: from 0xEE on, the next SOF pause lands
     * inside that symbol and may pass for a data byte (below). */
    for (uint32_t k = 0; k < 8u; k++) {
        uint8_t a[2] = { (uint8_t)(0x10u + 0x31u * k), (uint8_t)(0x20u + 0x1Du * k) }, bb[3] = { 0x11, 0x22, 0x33 };
        ed_n = 0;
        const uint32_t ra = ed_add_frame(10000u, a, 2, 256, 0, 1);
        const uint32_t rb = ed_add_frame(ra + T2 + (k * 977u) % 4000u, bb, 3, (k & 1u) ? 256u : 4u, 0, 0);
        for (int refeed = 1; refeed >= 0; refeed--) {
            eng_run(0, rb + 400000u, refeed);
            if (refeed)
                CHECKM(ev_n == 2u && g_ev[0].r == ISO15693_DEC_ERR && g_ev[0].st == RF_FRAMEERR && g_ev[0].len == 2u &&
                           g_ev[1].r == ISO15693_DEC_DONE && g_ev[1].len == 3u && memcmp(g_ev[1].b, bb, 3) == 0,
                       "lost 1-of-256 EOF %u, re-fed: %u results, [1] %d len %u", k, ev_n, ev_n > 1u ? (int)g_ev[1].r : -1,
                       ev_n > 1u ? g_ev[1].len : 0u);
            else
                CHECKM(eng_count(ISO15693_DEC_DONE) == 0u && ((k & 1u) || eng_count(ISO15693_DEC_LONE_EOF) == 0u),
                       "lost 1-of-256 EOF %u, no re-feed: %u DONE %u LONE", k, eng_count(ISO15693_DEC_DONE),
                       eng_count(ISO15693_DEC_LONE_EOF));
        }
    }
    {
        /* last byte 0xF8: the next 1-of-4 SOF's first pause is a data byte of the open
         * symbol; its second pause ERRs: the request is lost, safely (no lone EOF) */
        uint8_t a[2] = { 0x10, 0xF8 }, bb[3] = { 0x11, 0x22, 0x33 };
        ed_n = 0;
        const uint32_t ra = ed_add_frame(10000u, a, 2, 256, 0, 1);
        const uint32_t rb = ed_add_frame(ra + T2, bb, 3, 4, 0, 0);
        eng_run(0, rb + 400000u, 1);
        CHECKM(ev_n >= 1u && g_ev[0].r == ISO15693_DEC_ERR && g_ev[0].len == 3u && eng_count(ISO15693_DEC_DONE) == 0u &&
                   eng_count(ISO15693_DEC_LONE_EOF) == 0u,
               "lost 1-of-256 EOF, last byte F8: %u results", ev_n);
    }
    /* a 1-of-4 frame loses its EOF: missing-symbol ERR (no ERR fall), then the next frame */
    {
        uint8_t a[2] = { 0x12, 0x34 }, bb[2] = { 0x56, 0x78 };
        ed_n = 0;
        const uint32_t ra = ed_add_frame(10000u, a, 2, 4, 0, 1);
        const uint32_t rb = ed_add_frame(ra + T2, bb, 2, 4, 0, 0);
        eng_run(0, rb + 100000u, 1);
        CHECKM(ev_n == 2u && g_ev[0].r == ISO15693_DEC_ERR && g_ev[0].len == 2u && g_ev[1].r == ISO15693_DEC_DONE &&
                   memcmp(g_ev[1].b, bb, 2) == 0,
               "lost 1-of-4 EOF: %u results", ev_n);
    }
    /* a 16-slot round: request, then 15 lone EOFs (t3 apart, then the rf2040 VCD's 131 Q
     * lead = t2): DONE + 15 LONE_EOF with their rises; also right after a decoder start */
    for (uint32_t gap = 0; gap < 2u; gap++) {
        uint8_t q[5] = { 0x26, 0x01, 0x00, 0xF6, 0x0A };
        ed_n = 0;
        uint32_t r = ed_add_frame(30000u, q, 5, 4, 0, 0);
        uint32_t rises[15];
        for (uint32_t i = 0; i < 15u; i++) {
            const uint32_t f = r + (gap ? T2 : T3) + 160u * i;
            ed_pause(f, 405u + 15u * i);
            r = rises[i] = f + 405u + 15u * i;
        }
        eng_run(0, r + 100000u, 1);
        int ok = ev_n == 16u && g_ev[0].r == ISO15693_DEC_DONE && g_ev[0].len == 5u;
        for (uint32_t i = 0; ok && i < 15u; i++)
            ok = g_ev[1u + i].r == ISO15693_DEC_LONE_EOF && g_ev[1u + i].t_rise == rises[i];
        CHECKM(ok, "16-slot round (gap %s): %u results", gap ? "t2" : "t3", ev_n);
    }
    ed_n = 0;
    ed_pause(T2, 640);
    eng_run(0, T2 + 100000u, 1);
    CHECK(ev_n == 1u && g_ev[0].r == ISO15693_DEC_LONE_EOF && g_ev[0].t_rise == T2 + 640u);
    /* a low longer than pause_max (pause_max + 1: the rise check; 15000: the timeout) is
     * a field gap: the carrier restarts at its end (a pause 2000 ticks later is no lone
     * EOF, one LEAD after that pause is) */
    for (uint32_t k = 0; k < 2u; k++) {
        const uint32_t W = k ? 15000u : ISO15693_TAG_PAUSE_MAX_TICKS + 1u;
        const uint32_t b = 30000u + W + 2000u, c = b + 640u + ISO15693_TAG_LONE_LEAD_TICKS;
        ed_n = 0;
        ed_pause(30000u, W);
        ed_pause(b, 640);
        ed_pause(c, 640);
        eng_run(0, c + 100000u, 1);
        CHECKM(ev_n == 1u && g_ev[0].r == ISO15693_DEC_LONE_EOF && g_ev[0].t_rise == c + 640u,
               "field gap of %u ticks: %u results, first %d rise %u", W, ev_n, ev_n ? (int)g_ev[0].r : -1,
               ev_n ? g_ev[0].t_rise : 0u);
    }
}

/* edges straight into one decoder (no _idle until the end) */
static iso15693_dec_res_t ed_direct(iso15693_tag_dec_t *d)
{
    for (uint32_t i = 0; i < ed_n; i++) {
        const iso15693_dec_res_t r = iso15693_tag_dec_edge(d, g_ed[i].t, g_ed[i].rise != 0);
        if (r == ISO15693_DEC_DONE || r == ISO15693_DEC_ERR || r == ISO15693_DEC_LONE_EOF)
            return r;
    }
    return iso15693_tag_dec_idle(d, g_ed[ed_n - 1u].t + 1000000u);   /* > a 1-of-256 missing symbol */
}

/* [O-S1.10] every data / EOF slot accepts exactly the interval nominal +- tol (1-of-4:
 * tol4; 1-of-256: tol256 for s <= 3, tol256_far for odd s >= 5); ERR outside */
static void test_tag_slots(void)
{
    uint8_t buf[8];
    iso15693_tag_dec_t d;
    const int32_t t4 = (int32_t)ISO15693_TAG_TOL4_TICKS, tn = (int32_t)ISO15693_TAG_TOL256_TICKS,
                  tf = (int32_t)ISO15693_TAG_TOL256_FAR_TICKS;
    /* {coding, byte, fall index, tol}; 0x80 with index 3: the 1-of-256 EOF */
    const struct { uint32_t cd; uint8_t v; uint32_t di; int32_t tol; } cs[] = {
        { 4, 0x00, 2, 0 }, { 4, 0x01, 2, 0 }, { 4, 0x02, 2, 0 }, { 4, 0x03, 2, 0 },
        { 256, 0x00, 2, 1 }, { 256, 0x01, 2, 1 }, { 256, 0x02, 2, 2 }, { 256, 0x03, 2, 2 },
        { 256, 0x7F, 2, 2 }, { 256, 0xFE, 2, 2 }, { 256, 0xFF, 2, 2 }, { 256, 0x80, 3, 1 },
    };
    for (uint32_t k = 0; k < sizeof cs / sizeof cs[0]; k++) {
        const int32_t tol = cs[k].tol == 0 ? t4 : cs[k].tol == 1 ? tn : tf;
        uint8_t ww[2] = { cs[k].v, 0x55 };
        const uint32_t n = cs[k].di == 3u ? 1u : 2u;
        uint32_t bad = 0;
        for (int32_t dd = -700; dd <= 700; dd++) {
            ed_frame(10000, ww, n, cs[k].cd, cs[k].di, dd);
            iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
            const iso15693_dec_res_t r = ed_direct(&d);
            const int ok = r == ISO15693_DEC_DONE && d.n == n && memcmp(buf, ww, n) == 0;
            const int want = dd >= -tol && dd <= tol;
            if (ok != want || (!ok && r != ISO15693_DEC_ERR)) {
                if (bad++ < 3u)
                    CHECKM(0, "coding %u byte %02X delta %d: r %d n %u (want %s)", cs[k].cd, cs[k].v, dd, r, d.n,
                           want ? "DONE" : "ERR");
            }
        }
        CHECKM(bad == 0u, "coding %u byte %02X: %u deltas wrong", cs[k].cd, cs[k].v, bad);
    }
    /* [O-S1.7] pause length: exactly pause_max passes, pause_max + 1 is a field gap (the
     * rise check; the timeout catches + 2 and longer): in P0 (no frame), DATA, EOF */
    const uint32_t PM = ISO15693_TAG_PAUSE_MAX_TICKS;
    for (uint32_t wh = 0; wh < 3u; wh++) {
        for (uint32_t ex = 0; ex < 3u; ex++) {
            uint8_t ww[2] = { 0x00, 0x00 };
            ed_frame(10000, ww, 2, 4, 99, 0);
            const uint32_t pi = wh == 0u ? 0u : wh == 1u ? 6u : ed_n / 2u - 1u;
            g_ed[2u * pi + 1u].t = g_ed[2u * pi].t + PM + ex;
            iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
            const iso15693_dec_res_t r = ed_run(&d, 400000, NULL);
            if (ex == 0u)
                CHECKM(r == ISO15693_DEC_DONE && d.n == 2u, "pause %u of %u ticks: r %d", pi, PM, r);
            else if (wh == 0u)
                CHECKM(r == ISO15693_DEC_MORE, "SOF pause of %u ticks: r %d", PM + ex, r);
            else
                CHECKM(r == ISO15693_DEC_ERR && iso15693_tag_dec_result(&d, NULL, NULL, NULL) == RF_FRAMEERR &&
                           !iso15693_tag_dec_err_fall(&d, NULL),
                       "pause %u of %u ticks: r %d", pi, PM + ex, r);
        }
    }
    /* ERR falls: a bad position names that fall; a timeout / overflow none */
    {
        uint8_t ww[2] = { 0x1B, 0x00 };
        uint32_t ef = 0;
        ed_frame(10000, ww, 2, 4, 4, 640);                  /* fall 4 on an even slot */
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 400000, NULL) == ISO15693_DEC_ERR && iso15693_tag_dec_err_fall(&d, &ef) &&
              ef == g_ed[8].t);
        ed_frame(10000, ww, 2, 4, 99, 0);
        ed_n -= 2u;                                          /* no EOF: missing symbol */
        iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
        CHECK(ed_run(&d, 400000, NULL) == ISO15693_DEC_ERR && !iso15693_tag_dec_err_fall(&d, &ef));
        ed_frame(10000, ww, 2, 4, 99, 0);
        iso15693_tag_dec_start(&d, NULL, buf, 1);            /* overflow */
        CHECK(ed_run(&d, 400000, NULL) == ISO15693_DEC_ERR &&
              iso15693_tag_dec_result(&d, NULL, NULL, NULL) == RF_OVERFLOW && !iso15693_tag_dec_err_fall(&d, &ef));
    }
}

/* ISO 15693-2: the VCD's carrier may be off by +-516 ppm; 1-of-256 re-anchors per pause */
static void test_tag_ppm(void)
{
    uint8_t w[16], buf[32];
    const int32_t ppms[8] = { 516, -516, 800, -800, 300, -300, 1000, -1000 };
    for (uint32_t k = 0; k < 8u; k++) {
        /* worst pattern for the far rule: 00 then FF (654080 ticks between falls);
         * near rule: 00 then 01 and the EOF after 00 */
        const uint8_t pat[8] = { 0x00, 0xFF, 0x00, 0xFF, 0x00, 0x01, 0xFF, 0x00 };
        memcpy(w, pat, 8);
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.mode = SYNTH15693_STEADY;
        s.drift_ppm = ppms[k];
        s.m.seed = k + 1u;
        uint32_t end;
        uint32_t np = tag_pauses(w, 8, 256, 128, &end);
        tag_out_t o = tag_run(&s, np, end, buf, sizeof buf, NULL, 997, 0);
        const int ok = o.res == ISO15693_DEC_DONE && o.len == 8u && memcmp(buf, w, 8) == 0;
        if (k < 6u)
            CHECKM(ok, "1-of-256 at %d ppm: res %d len %u", ppms[k], o.res, o.len);
        else
            printf("  tag 1-of-256 at %+d ppm (documented, beyond the ~840 ppm design): %s (len %u)\n", ppms[k],
                   ok ? "decoded" : "ERR", o.len);
        /* 1-of-4 at the same offsets: always fine */
        s.m.mode = SYNTH15693_DENSE;
        rand_bytes(w, 16);
        np = tag_pauses(w, 16, 4, 0, &end);
        tag_expect_ok(&s, w, 16, 4, np, end, 64, "1-of-4 ppm");
    }
}

static void test_tag_spikes(void)
{
    uint8_t w[16];
    uint32_t end;
    for (uint32_t k = 0; k < 40u; k++) {
        rand_bytes(w, 6);
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.seed = k + 300u;
        uint32_t np = tag_pauses(w, 6, 4, 0, &end);
        static synth15693_glitch_t gl[64];
        uint32_t ng = 0;
        for (uint32_t i = 0; i + 1u < np && ng < 60u; i++) {   /* not the EOF pause (t_eof_rise) */
            const uint32_t f = (uint32_t)synth15693_tag_time(&s, g_fl[i]);
            const uint32_t wd = g_wd[i];
            const uint32_t nf = (uint32_t)synth15693_tag_time(&s, g_fl[i + 1u]);
            if ((i + k) % 3u == 0u) {
                /* a short high inside the pause: at its start (merges into the fall, which
                 * moves <= 145 ticks late), or after the END (a spike the filter drops) */
                uint32_t len = 5u + rnd() % 130u;
                uint32_t at = (k & 1u) ? f + 10u : f + 215u + rnd() % 40u;
                if (at + len + 8u < f + wd) {
                    gl[ng].t = at;
                    gl[ng].len = len;
                    gl[ng++].level = 1;
                }
            }
            if ((i + k) % 2u == 1u) {
                /* a short low (< 191 ticks: no words) in the carrier between this pause and the next */
                const uint32_t len = 20u + rnd() % 160u;
                const uint32_t lo = f + wd + 50u, hi = nf > len + 260u ? nf - len - 260u : 0u;
                if (hi > lo) {
                    gl[ng].t = lo + rnd() % (hi - lo);
                    gl[ng].len = len;
                    gl[ng++].level = 0;
                }
            }
        }
        s.gl = gl;
        s.ngl = ng;
        tag_expect_ok(&s, w, 6, 4, np, end, 33u + k, "spikes");
    }
    /* a high longer than the spike filter inside a pause splits it: ERR */
    {
        rand_bytes(w, 4);
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        uint32_t np = tag_pauses(w, 4, 4, 128, &end);
        synth15693_glitch_t g = { (uint32_t)synth15693_tag_time(&s, g_fl[5]) + 200u, 200u, 1 };
        s.gl = &g;
        s.ngl = 1;
        uint8_t buf[16];
        tag_out_t o = tag_run(&s, np, end, buf, sizeof buf, NULL, 40, 0);
        CHECKM(o.res == ISO15693_DEC_ERR, "200-tick high inside a pause: res %d", o.res);
    }
}

static void test_tag_field(void)
{
    uint8_t w[16], buf[16];
    uint32_t end;
    for (uint32_t k = 0; k < 6u; k++) {
        rand_bytes(w, 5);
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.seed = k + 1u;
        uint32_t np = tag_pauses(w, 5, 4, 0, &end);
        s.field_off_tick = (uint32_t)synth15693_tag_time(&s, g_fl[3u + k * 3u]) + 100u;
        tag_out_t o = tag_run(&s, np, end, buf, sizeof buf, NULL, 50, 0);
        CHECKM(o.res == ISO15693_DEC_ERR && o.st == RF_FRAMEERR, "field drop %u: res %d", k, o.res);
    }
    /* a field gap before any frame: back to HUNT silently, then the frame decodes */
    {
        rand_bytes(w, 3);
        uint32_t np = tag_pauses(w, 3, 4, 0, &end);
        memmove(&g_fl[1], &g_fl[0], np * sizeof g_fl[0]);
        memmove(&g_wd[1], &g_wd[0], np * sizeof g_wd[0]);
        for (uint32_t i = 1; i <= np; i++)
            g_fl[i] += 30000u;
        g_fl[0] = 0;
        g_wd[0] = 15000u;                                  /* 3000/fc gap */
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        tag_out_t o = tag_run(&s, np + 1u, end + 30000u, buf, sizeof buf, NULL, 50, 0);
        CHECKM(o.res == ISO15693_DEC_DONE && o.len == 3u && memcmp(buf, w, 3) == 0, "gap then frame: res %d", o.res);
    }
}

/* back-to-back frames, 2^32 wrap, other-VICC chatter, step sizes */
static void test_tag_loop(void)
{
    uint8_t w[3][16], buf[64];
    uint32_t n[3] = { 3, 12, 7 };
    for (uint32_t wrap = 0; wrap < 2u; wrap++) {
        for (uint32_t chat = 0; chat < 2u; chat++) {
            synth15693_tag_cfg_t s;
            synth15693_tag_defaults(&s);
            s.m.seed = 11u + wrap + 2u * chat;
            uint32_t np = 0, at = 0, end = 0;
            static synth15693_span_t sp[4];
            for (uint32_t f = 0; f < 3u; f++) {
                rand_bytes(w[f], n[f]);
                uint32_t fl2[300], e2;
                uint32_t k = synth15693_vcd_falls(w[f], n[f], 4, fl2, 300, &e2);
                for (uint32_t i = 0; i < k; i++) {
                    g_fl[np] = at + fl2[i] * TPF;
                    g_wd[np++] = (81u + rnd() % 48u) * TPF;
                }
                end = at + e2 * TPF;
                /* chatter (another VICC's fc/32 answer) in the gap after this frame */
                sp[f].t0 = (uint32_t)synth15693_tag_time(&s, end) + 4000u;
                sp[f].t1 = sp[f].t0 + 12000u;
                at = end + 21760u + 5000u;                 /* t2 >= 4192/fc */
            }
            if (chat) {
                s.chat = sp;
                s.nchat = 3;
            }
            uint32_t endt;
            uint32_t nw = synth15693_tag_words(&s, g_fl, g_wd, np, end, g_words, MAXW, g_true, &endt);
            static uint32_t nw_nochat;
            if (!chat)
                nw_nochat = nw;
            else
                CHECKM(nw == nw_nochat, "chatter made words: %u vs %u", nw, nw_nochat);   /* G = 200: none */
            const uint32_t origin = wrap ? 0xFFFFFFFFu - 40000u : 0u;
            acc_events(&s.m, nw, origin);
            uint32_t now = origin, i = 0, frames = 0;
            for (uint32_t f = 0; f < 3u; f++) {
                tag_out_t o = tag_feed_from(s.m.gap_cyc, nw, i, endt + origin, buf, sizeof buf, NULL, 41, &now);
                CHECKM(o.res == ISO15693_DEC_DONE && o.len == n[f] && memcmp(buf, w[f], n[f]) == 0,
                       "back to back %u (wrap %u chat %u): res %d len %u", f, wrap, chat, o.res, o.len);
                if (o.res == ISO15693_DEC_DONE)
                    frames++;
                i = o.next;
            }
            CHECK(frames == 3u);
        }
    }
    /* G = 80 (the 14B gap) would turn the chatter into words: the reason for G = 200 */
    {
        synth15693_tag_cfg_t s;
        synth15693_tag_defaults(&s);
        s.m.gap_cyc = 80;
        synth15693_span_t sp = { 10000, 22000 };
        s.chat = &sp;
        s.nchat = 1;
        uint32_t nw = synth15693_tag_words(&s, g_fl, g_wd, 0, 30000, g_words, MAXW, g_true, NULL);
        CHECKM(nw > 100u, "G 80 chatter: %u words", nw);
    }
}

static void test_tag_api(void)
{
    iso15693_tag_dec_t d;
    uint8_t buf[4];
    uint32_t len = 9, tr = 9;
    uint8_t cod = 9;
    iso15693_tag_dec_start(&d, NULL, buf, sizeof buf);
    CHECK(d.gap == ISO15693_TAG_ENV_GAP_TICKS && d.tol4 == ISO15693_TAG_TOL4_TICKS &&
          d.tol256 == ISO15693_TAG_TOL256_TICKS && d.tolfar == ISO15693_TAG_TOL256_FAR_TICKS &&
          d.spike == ISO15693_TAG_SPIKE_TICKS && d.pmax == ISO15693_TAG_PAUSE_MAX_TICKS);
    CHECK(iso15693_tag_dec_result(&d, &len, &tr, &cod) == RF_NORESP && len == 0 && tr == 0 && cod == 4u);
    CHECK(iso15693_tag_dec_result(&d, NULL, NULL, NULL) == RF_NORESP);
    /* a rise with no prior fall, idle: nothing */
    CHECK(iso15693_tag_dec_edge(&d, 3, true) == ISO15693_DEC_MORE);
    CHECK(iso15693_tag_dec_idle(&d, 1000000) == ISO15693_DEC_MORE);
    iso15693_tag_dec_cfg_t c = { 100, 200, 250, 500, 60, 1000 };
    iso15693_tag_dec_start(&d, &c, buf, sizeof buf);
    CHECK(d.gap == 100 && d.tol4 == 200 && d.tol256 == 250 && d.tolfar == 500 && d.spike == 60 && d.pmax == 1000);
    iso15693_tag_dec_cfg_t z = { 0, 0, 0, 0, 0, 0 };
    iso15693_tag_dec_start(&d, &z, buf, sizeof buf);
    CHECK(d.gap == ISO15693_TAG_ENV_GAP_TICKS && d.pmax == ISO15693_TAG_PAUSE_MAX_TICKS);
    /* contract §6.3: a plain struct, small (64 B on the 32-bit target: 4-byte pointer) */
    CHECK(((offsetof(iso15693_tag_dec_t, acc) + 1u - sizeof(uint8_t *) + 4u + 3u) & ~(size_t)3u) == 64u);
    /* no ERR yet: no ERR fall */
    uint32_t ef = 7;
    CHECK(!iso15693_tag_dec_err_fall(&d, &ef) && ef == 7u && !iso15693_tag_dec_err_fall(&d, NULL));
}

int main(void)
{
    test_pcd_encode();
    test_vicc_chips();
    test_env_acc();
    test_rd_rules();
    test_rd_lock();
    test_rd_track();
    test_rd_matrix();
    test_rd_impair();
    test_rd_window();
    test_rd_collision();
    test_rd_harsh();
    test_tag_api();
    test_tag_bytes();
    test_tag_bounds();
    test_tag_lone_eof();
    test_tag_engine();
    test_tag_slots();
    test_tag_ppm();
    test_tag_spikes();
    test_tag_field();
    test_tag_loop();
    printf("test_iso15693_codec (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, checks, fails);
    return fails ? 1 : 0;
}
