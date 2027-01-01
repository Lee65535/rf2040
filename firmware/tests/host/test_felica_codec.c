// SPDX-License-Identifier: MIT
/* Host tests for src/felica/felica_codec.c (docs/m2c-felica-design.md §4.1,
 * §5.3, §6, §7.1, §13), driven by the independent air model
 * tests/host/synthfelica.[ch]. Built and run at both clock ratios
 * (run.sh: -DRF_SYS_PER_FC=25 | 10); the reader-RX side works in clk_sys
 * cycles (RF_SYS_PER_FC per 1/fc), the tag side in ticks (5 per 1/fc).
 * All randomness is xorshift32 with fixed seeds. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "felica_codec.h"
#include "synthfelica.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 80) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECKM(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 80) { \
    printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c); printf(__VA_ARGS__); \
    printf("\n"); } } } while (0)

/* The decoder's word format is rf_rx_env.pio's (S3; rf_rx_env_defs.h is
 * extracted from the .pio by run.sh). */
_Static_assert(FELICA_ENV_WORD_START == RF_RX_ENV_KIND_START, "env word kind bit != rf_rx_env.pio");
_Static_assert(FELICA_ENV_COUNT_MASK == RF_RX_ENV_COUNT_MASK, "env count mask != rf_rx_env.pio");
/* the default G (4/fc) is an exact G_eff = BASE + STEP * g of the meter at this ratio */
_Static_assert((FELICA_ENV_GAP_NFC * RF_SYS_PER_FC - RF_RX_ENV_GAP_BASE_CYCLES) %
               RF_RX_ENV_GAP_STEP_CYCLES == 0u, "FELICA_ENV_GAP_NFC not an exact rf_rx_env G_eff");

#define CPF   ((uint32_t)RF_SYS_PER_FC)
#define HC    (FELICA_HALF_NFC * CPF)        /* half in cycles */
#define TH    FELICA_HALF_TICKS              /* half in ticks */

static uint32_t seed = 12345;
static uint32_t rnd(void) { return synthfelica_rand(&seed); }

static void rand_pkt(uint8_t *p, uint32_t len)
{
    p[0] = (uint8_t)len;
    for (uint32_t i = 1; i < len; i++)
        p[i] = (uint8_t)rnd();
}

static uint32_t iabs32(int32_t v) { return v < 0 ? (uint32_t)-v : (uint32_t)v; }

/* ======================= reader TX encoder ======================= */

static void check_encode(const uint8_t *pkt, uint32_t pre)
{
    static rf_action_t a[FELICA_PCD_ACTIONS_MAX + 2u * 8u * 64u];
    static uint8_t got[2u * 8u * (FELICA_WIRE_MAX + 64u) + 8u], ref[sizeof got];
    static uint8_t wire[FELICA_WIRE_MAX + 64u];
    size_t na = felica_pcd_encode(pkt, pre, a, sizeof a / sizeof a[0]);
    CHECKM(na > 0, "len %u pre %u", pkt[0], pre);
    if (na == 0)
        return;
    uint32_t nh = synthfelica_actions_halves(a, (uint32_t)na, got, sizeof got);
    uint32_t nw = synthfelica_wire(pkt, pre, 0, wire, sizeof wire);
    uint32_t nr = synthfelica_pcd_halves(wire, nw, ref, sizeof ref);
    CHECKM(nh == nr + 1u, "nh %u nr %u", nh, nr);
    if (FELICA_PCD_TX_INVERT)
        for (uint32_t i = 0; i < nr; i++)
            ref[i] ^= 1u;
    ref[nr] = 1;                                     /* terminating H half */
    CHECK(memcmp(got, ref, nr + 1u) == 0);
    /* run-length merged: adjacent actions differ, ticks 1..2, last level 1 */
    int ok = a[na - 1].level == 1;
    for (size_t i = 0; i < na; i++) {
        if (a[i].ticks < 1 || a[i].ticks > 2 || a[i].level > 1 || a[i].rsvd != 0)
            ok = 0;
        if (i && a[i].level == a[i - 1].level)
            ok = 0;
    }
    CHECK(ok);
    /* overflow: one action short -> 0, exact -> na */
    CHECK(felica_pcd_encode(pkt, pre, a, na - 1u) == 0u);
    CHECK(felica_pcd_encode(pkt, pre, a, na) == na);
}

static void test_pcd_encode(void)
{
    uint8_t p[256];
    for (uint32_t len = 2; len <= 255; len++) {
        rand_pkt(p, len);
        check_encode(p, FELICA_PREAMBLE_BYTES);
        if ((len & 15u) == 2u) {
            check_encode(p, 0);
            check_encode(p, 1);
            check_encode(p, FELICA_PCD_PREAMBLE_MAX);
        }
    }
    /* worst case fits FELICA_PCD_ACTIONS_MAX */
    static rf_action_t a[FELICA_PCD_ACTIONS_MAX];
    rand_pkt(p, 255);
    CHECK(felica_pcd_encode(p, FELICA_PREAMBLE_BYTES, a, FELICA_PCD_ACTIONS_MAX) > 0u);
    /* Polling 06 00 FF FF 00 00: hand-checked start: preamble 00 = L,H,L,H... */
    const uint8_t poll[] = { 0x06, 0x00, 0xFF, 0xFF, 0x00, 0x00 };
    size_t na = felica_pcd_encode(poll, 6, a, FELICA_PCD_ACTIONS_MAX);
    CHECK(na > 0 && a[0].level == 0 && a[0].ticks == 1 && a[1].level == 1 && a[1].ticks == 1);
    uint32_t tot = 0;
    for (size_t i = 0; i < na; i++)
        tot += a[i].ticks;
    CHECK(tot == 16u * (6u + 10u) + 1u);
    /* bad arguments */
    p[0] = 1;
    CHECK(felica_pcd_encode(p, 6, a, FELICA_PCD_ACTIONS_MAX) == 0u);
    p[0] = 0;
    CHECK(felica_pcd_encode(p, 6, a, FELICA_PCD_ACTIONS_MAX) == 0u);
    CHECK(felica_pcd_encode(poll, FELICA_PCD_PREAMBLE_MAX + 1u, a, FELICA_PCD_ACTIONS_MAX) == 0u);
    CHECK(felica_pcd_encode(NULL, 6, a, FELICA_PCD_ACTIONS_MAX) == 0u);
    CHECK(felica_pcd_encode(poll, 6, NULL, FELICA_PCD_ACTIONS_MAX) == 0u);
}

/* ======================= tag TX halves ======================= */

static void check_picc(const uint8_t *pkt, uint32_t pre)
{
    static uint32_t w[FELICA_PICC_WORDS_MAX + 4];
    static uint8_t got[FELICA_PICC_HALVES_MAX + 64], ref[FELICA_PICC_HALVES_MAX + 64];
    static uint8_t body[FELICA_BODY_MAX];
    for (uint32_t i = 0; i < FELICA_PICC_WORDS_MAX + 4; i++)
        w[i] = 0xFFFFFFFFu;
    uint32_t nh = felica_picc_halves(pkt, pre, w, FELICA_PICC_WORDS_MAX);
    uint32_t want = 2u * (pre + 8u * (pkt[0] + 4u)) + FELICA_PICC_TAIL_HALVES;
    CHECKM(nh == want, "len %u pre %u nh %u", pkt[0], pre, nh);
    if (nh != want)
        return;
    uint32_t nb = synthfelica_wire(pkt, 0, 0, body, sizeof body);
    uint32_t nr = synthfelica_tag_halves(body, nb, pre, FELICA_PICC_TAIL_HALVES, ref, sizeof ref);
    CHECK(nr == nh);
    if (FELICA_PICC_TX_INVERT)
        for (uint32_t i = 0; i + FELICA_PICC_TAIL_HALVES < nr; i++)
            ref[i] ^= 1u;
    synthfelica_unpack(w, nh, got);
    CHECK(memcmp(got, ref, nh) == 0);
    const uint32_t nw = (nh + 31u) / 32u;
    if (nh & 31u)
        CHECK((w[nw - 1] >> (nh & 31u)) == 0u);     /* unused tail bits 0 */
    CHECK(w[nw] == 0xFFFFFFFFu);                    /* nothing written past */
    CHECK(felica_picc_halves(pkt, pre, w, nw) == nh);
    CHECK(felica_picc_halves(pkt, pre, w, nw - 1u) == 0u);
}

static void test_picc_halves(void)
{
    uint8_t p[256];
    for (uint32_t len = 2; len <= 255; len++) {
        rand_pkt(p, len);
        check_picc(p, FELICA_PICC_PREAMBLE_BITS);
        check_picc(p, len % 49u);
    }
    rand_pkt(p, 255);
    check_picc(p, FELICA_PICC_PREAMBLE_MAX);
    static uint32_t w[FELICA_PICC_WORDS_MAX];
    CHECK(felica_picc_halves(p, FELICA_PICC_PREAMBLE_MAX + 1u, w, FELICA_PICC_WORDS_MAX) == 0u);
    p[0] = 1;
    CHECK(felica_picc_halves(p, 47, w, FELICA_PICC_WORDS_MAX) == 0u);
    CHECK(felica_picc_halves(NULL, 47, w, FELICA_PICC_WORDS_MAX) == 0u);
    p[0] = 6;
    CHECK(felica_picc_halves(p, 47, NULL, FELICA_PICC_WORDS_MAX) == 0u);
}

/* ======================= reader RX: env meter ======================= */

#define MAXW  (1u << 20)
static uint32_t g_words[MAXW], g_true[MAXW];
static felica_env_ev_t g_ev[MAXW];

/* As the S4 binding fills it: formula from rf_capture_env_count_cycles() /
 * _offset_start() / _offset_end() (= RF_RX_ENV_*), gap = the G_eff loaded. */
static felica_env_cfg_t dec_cfg(const synthfelica_env_cfg_t *s)
{
    felica_env_cfg_t c;
    c.count_cycles = s->count_cycles;
    c.off_start = s->off_start;
    c.off_end = s->off_end;
    c.gap_cyc = s->gap_cyc;
    c.cycles_per_fc = s->cycles_per_fc;
    c.min_preamble_bits = 0;
    c.rate424 = false;
    return c;
}

/* bursts -> words -> events; checks the prefix sums against the model */
static uint32_t capture(const synthfelica_env_cfg_t *s, const synthfelica_burst_t *b, uint32_t nb)
{
    uint32_t nw = synthfelica_env_words(s, b, nb, g_words, MAXW, NULL, g_true);
    CHECK(nw > 0);
    felica_env_cfg_t c = dec_cfg(s);
    uint32_t ne = felica_env_events(g_words, nw, &c, g_ev, MAXW);
    CHECK(ne == nw);
    int ok = 1;
    for (uint32_t i = 0; i < ne; i++) {
        if (g_ev[i].t_cyc != g_true[i] || g_ev[i].start != ((i & 1u) == 0u))
            ok = 0;
    }
    CHECK(ok);
    return ne;
}

static void test_env_events(void)
{
    static uint8_t h[FELICA_PICC_HALVES_MAX];
    uint8_t p[32], body[64];
    rand_pkt(p, 18);
    uint32_t nb = synthfelica_wire(p, 0, 0, body, sizeof body);
    uint32_t nh = synthfelica_tag_halves(body, nb, 47, 2, h, sizeof h);
    for (uint32_t cc = 1; cc <= 4; cc++) {
        for (uint32_t os = 0; os <= 7; os += 3) {
            for (uint32_t oe = 0; oe <= 7; oe += 2) {
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.count_cycles = cc;
                s.off_start = os;
                s.off_end = oe;
                s.edge_jitter = 2;
                s.seed = cc * 100 + os * 10 + oe + 1;
                synthfelica_burst_t b = { 5000u * CPF + os, h, nh };
                capture(&s, &b, 1);
            }
        }
    }
    /* truncation to max, NULL */
    synthfelica_env_cfg_t s;
    synthfelica_env_defaults(&s);
    /* the synthesiser's default formula is the PIO program's */
    CHECK(s.count_cycles == RF_RX_ENV_COUNT_CYCLES && s.off_start == RF_RX_ENV_OFFSET_START &&
          s.off_end == RF_RX_ENV_OFFSET_END);
    /* START lands 0..COUNT_CYCLES-1 after the rise (as the PIO's first high
     * sample): a quiet idle, one load-on stretch at an off-grid time */
    {
        static const uint8_t on[4] = { 1, 1, 0, 0 };
        synthfelica_env_cfg_t q = s;
        q.present_load_on = 1;
        q.sparse = 1;
        for (uint32_t ph = 0; ph < 8u; ph++) {
            q.edge_phase = 0;
            synthfelica_burst_t qb = { 1000u * CPF + ph, on, 4 };
            uint32_t qn = synthfelica_env_words(&q, &qb, 1, g_words, MAXW, NULL, g_true);
            uint32_t rise = ((1000u * CPF + ph + CPF - 1u) / CPF) * CPF;  /* first carrier edge */
            CHECKM(qn == 2u && g_true[0] >= rise && g_true[0] - rise < RF_RX_ENV_COUNT_CYCLES &&
                   g_true[1] <= rise + q.high_cyc + q.gap_cyc &&
                   rise + q.high_cyc + q.gap_cyc - g_true[1] < RF_RX_ENV_COUNT_CYCLES,
                   "ph %u: n %u start %u end %u rise %u", ph, qn, g_true[0], g_true[1], rise);
        }
    }
    synthfelica_burst_t b = { 5000u * CPF, h, nh };
    uint32_t nw = synthfelica_env_words(&s, &b, 1, g_words, MAXW, NULL, g_true);
    felica_env_cfg_t c = dec_cfg(&s);
    CHECK(felica_env_events(g_words, nw, &c, g_ev, 7) == 7u);
    CHECK(g_ev[6].t_cyc == g_true[6]);
    CHECK(felica_env_events(NULL, nw, &c, g_ev, 7) == 0u);
    /* word format */
    uint32_t wv[2] = { 0x80000000u | 10u, 3u };
    c.count_cycles = 2; c.off_start = 5; c.off_end = 3;
    CHECK(felica_env_events(wv, 2, &c, g_ev, 2) == 2u);
    CHECK(g_ev[0].start == 1 && g_ev[0].t_cyc == 25u && g_ev[1].start == 0 && g_ev[1].t_cyc == 34u);
}

typedef struct {
    rf_status_t st;
    uint8_t pkt[256];
    felica_rx_info_t info;
} frame_t;

/* decode every frame in the capture; returns the count (incl. errors) */
static uint32_t decode_all(uint32_t ne, const felica_env_cfg_t *c, frame_t *f, uint32_t maxf)
{
    uint32_t pos = 0, k = 0;
    for (int guard = 0; guard < 64; guard++) {
        frame_t tmp;
        frame_t *o = k < maxf ? &f[k] : &tmp;
        uint32_t p0 = pos;
        rf_status_t st = felica_env_decode(g_ev, ne, &pos, c, o->pkt, sizeof o->pkt, &o->info);
        o->st = st;
        if (st == RF_NORESP) {
            CHECK(pos == ne);
            break;
        }
        CHECK(pos > p0 || pos == ne);
        k++;
    }
    return k;
}

typedef struct {
    uint32_t pre;           /* preamble bits */
    uint32_t len;
    uint16_t crc_xor;
    uint32_t cut;           /* !=0: burst truncated to this many halves */
} frame_spec_t;

static uint8_t g_h[8][FELICA_PICC_HALVES_MAX + 128];

/* one frame round trip; returns status and checks content / info */
static rf_status_t env_one(const synthfelica_env_cfg_t *s, const frame_spec_t *fs, uint32_t min_pre,
                           uint32_t max, int expect_ok)
{
    uint8_t p[256], body[FELICA_BODY_MAX];
    rand_pkt(p, fs->len);
    uint32_t nb = synthfelica_wire(p, 0, fs->crc_xor, body, sizeof body);
    uint32_t nh = synthfelica_tag_halves(body, nb, fs->pre, 2, g_h[0], sizeof g_h[0]);
    if (fs->cut)
        nh = fs->cut;
    uint32_t start = 3000u * CPF + rnd() % (4u * HC);
    synthfelica_burst_t b = { start, g_h[0], nh };
    uint32_t ne = capture(s, &b, 1);
    felica_env_cfg_t c = dec_cfg(s);
    c.min_preamble_bits = min_pre;
    uint32_t pos = 0;
    static uint8_t out[256];
    felica_rx_info_t info;
    rf_status_t st = felica_env_decode(g_ev, ne, &pos, &c, out, max, &info);
    if (expect_ok) {
        const uint32_t tol = FELICA_ENV_TOL_NFC * CPF;
        CHECKM(st == RF_OK, "st %s len %u pre %u inv %u sparse %u", rf_status_str(st), fs->len,
               fs->pre, s->present_load_on, s->sparse);
        if (st != RF_OK)
            return st;
        CHECK(memcmp(out, p, fs->len) == 0);
        CHECKM(info.preamble_bits == fs->pre, "pre %u got %u", fs->pre, info.preamble_bits);
        CHECK(info.inverted == (s->present_load_on ? 0 : 1));
        uint32_t sync = start + 2u * fs->pre * HC;
        uint32_t end = sync + 16u * (fs->len + 4u) * HC;
        uint32_t first = start + (s->present_load_on ? 0u : HC);
        CHECKM(iabs32((int32_t)(info.sync_cyc - sync)) <= tol, "sync dev %d", (int)(info.sync_cyc - sync));
        CHECKM(iabs32((int32_t)(info.end_cyc - end)) <= tol, "end dev %d", (int)(info.end_cyc - end));
        CHECKM(iabs32((int32_t)(info.first_cyc - first)) <= tol + CPF, "first dev %d",
               (int)(info.first_cyc - first));
        /* nothing else in the capture */
        CHECK(felica_env_decode(g_ev, ne, &pos, &c, out, max, &info) == RF_NORESP);
    }
    return st;
}

static void env_matrix(uint32_t loops)
{
    static const uint32_t pres[] = { 46, 47, 48, 16, 40, 17 };
    for (uint32_t it = 0; it < loops; it++) {
        for (int pol = 0; pol < 2; pol++) {
            for (int sp = 0; sp < 2; sp++) {
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.sparse = (uint8_t)sp;
                s.edge_phase = rnd() % CPF;
                s.edge_jitter = 2;
                s.bound_jitter = CPF;             /* +-1/fc on run boundaries */
                s.seed = rnd();
                frame_spec_t fs = { pres[it % 6u], 0, 0, 0 };
                uint32_t r = rnd() % 8u;
                fs.len = r == 0 ? 2u : r == 1 ? 255u : r == 2 ? 18u : 2u + rnd() % 254u;
                env_one(&s, &fs, 0, 256, 1);
            }
        }
    }
}

static void test_env_decode(void)
{
    env_matrix(120);

    /* missed carrier pulses (dense only: a sparse comparator has one edge per run) */
    for (int pol = 0; pol < 2; pol++) {
        for (uint32_t drop = 50; drop <= 200; drop += 50) {
            for (int it = 0; it < 8; it++) {
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.drop_pm = drop;
                s.edge_jitter = 2;
                s.bound_jitter = CPF;
                s.seed = rnd();
                frame_spec_t fs = { 47, 2u + rnd() % 254u, 0, 0 };
                env_one(&s, &fs, 0, 256, 1);
            }
        }
    }

    /* gap G and meter-formula variants */
    for (uint32_t g = 2; g <= 16; g *= 2) {
        for (uint32_t cc = 1; cc <= 4; cc++) {
            for (int pol = 0; pol < 2; pol++) {
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.gap_cyc = g * CPF;
                s.count_cycles = cc;
                s.off_start = rnd() % 8u;
                s.off_end = rnd() % 8u;
                s.present_load_on = (uint8_t)pol;
                s.edge_jitter = 2;
                s.seed = rnd();
                frame_spec_t fs = { 47, 18, 0, 0 };
                env_one(&s, &fs, 0, 256, 1);
            }
        }
    }

    /* every byte value through the env path (dense and sparse, both polarities) */
    for (int pol = 0; pol < 2; pol++) {
        for (int sp = 0; sp < 2; sp++) {
            synthfelica_env_cfg_t s;
            synthfelica_env_defaults(&s);
            s.present_load_on = (uint8_t)pol;
            s.sparse = (uint8_t)sp;
            s.edge_jitter = 2;
            s.bound_jitter = CPF;
            for (int part = 0; part < 2; part++) {
                uint8_t p[256], body[FELICA_BODY_MAX], out[256];
                p[0] = 255;
                for (int i = 1; i < 255; i++)
                    p[i] = (uint8_t)(part * 127 + i);
                uint32_t nb = synthfelica_wire(p, 0, 0, body, sizeof body);
                uint32_t nh = synthfelica_tag_halves(body, nb, 47, 2, g_h[0], sizeof g_h[0]);
                synthfelica_burst_t b = { 2000u * CPF, g_h[0], nh };
                uint32_t ne = capture(&s, &b, 1);
                felica_env_cfg_t c = dec_cfg(&s);
                uint32_t pos = 0;
                CHECK(felica_env_decode(g_ev, ne, &pos, &c, out, 256, NULL) == RF_OK);
                CHECK(memcmp(out, p, 255) == 0);
            }
        }
    }

    /* CRC error: status CRCERR, payload still delivered */
    for (int pol = 0; pol < 2; pol++) {
        synthfelica_env_cfg_t s;
        synthfelica_env_defaults(&s);
        s.present_load_on = (uint8_t)pol;
        frame_spec_t fs = { 47, 18, 0x0100, 0 };
        CHECK(env_one(&s, &fs, 0, 256, 0) == RF_CRCERR);
        fs.crc_xor = 0x0001;
        s.sparse = 1;
        CHECK(env_one(&s, &fs, 0, 256, 0) == RF_CRCERR);
    }

    /* truncated frame: after sync -> FRAMEERR; inside the preamble -> NORESP */
    for (int pol = 0; pol < 2; pol++) {
        for (int sp = 0; sp < 2; sp++) {
            synthfelica_env_cfg_t s;
            synthfelica_env_defaults(&s);
            s.present_load_on = (uint8_t)pol;
            s.sparse = (uint8_t)sp;
            frame_spec_t fs = { 47, 40, 0, 2u * 47u + 16u * 2u + 16u * 10u + 7u };
            CHECK(env_one(&s, &fs, 0, 256, 0) == RF_FRAMEERR);
            fs.cut = 2u * 47u + 16u * 2u + 16u * 41u + 3u;   /* inside the CRC */
            CHECK(env_one(&s, &fs, 0, 256, 0) == RF_FRAMEERR);
            fs.cut = 60;
            CHECK(env_one(&s, &fs, 0, 256, 0) == RF_NORESP);
        }
    }

    /* minimum preamble: 15 zeros < 16 -> NORESP; accepted with min 8; 8 with min 8 */
    for (int pol = 0; pol < 2; pol++) {
        synthfelica_env_cfg_t s;
        synthfelica_env_defaults(&s);
        s.present_load_on = (uint8_t)pol;
        frame_spec_t fs = { 15, 18, 0, 0 };
        CHECK(env_one(&s, &fs, 0, 256, 0) == RF_NORESP);
        CHECK(env_one(&s, &fs, 8, 256, 1) == RF_OK);
        fs.pre = 8;
        CHECK(env_one(&s, &fs, 8, 256, 1) == RF_OK);
    }

    /* buffer too small: RF_PARAM, frame skipped */
    {
        synthfelica_env_cfg_t s;
        synthfelica_env_defaults(&s);
        frame_spec_t fs = { 47, 18, 0, 0 };
        CHECK(env_one(&s, &fs, 0, 17, 0) == RF_PARAM);
        CHECK(env_one(&s, &fs, 0, 18, 0) == RF_OK);
    }

    /* LEN < 2 on air -> FRAMEERR */
    for (uint32_t L = 0; L < 2; L++) {
        synthfelica_env_cfg_t s;
        synthfelica_env_defaults(&s);
        uint8_t body[8] = { 0xB2, 0x4D, (uint8_t)L, 0x00, 0x12, 0x34 };
        uint32_t nh = synthfelica_tag_halves(body, 6, 47, 2, g_h[0], sizeof g_h[0]);
        synthfelica_burst_t b = { 4000u * CPF, g_h[0], nh };
        uint32_t ne = capture(&s, &b, 1);
        felica_env_cfg_t c = dec_cfg(&s);
        uint32_t pos = 0;
        uint8_t out[8];
        CHECK(felica_env_decode(g_ev, ne, &pos, &c, out, 8, NULL) == RF_FRAMEERR);
    }

    /* NULL / empty */
    {
        felica_env_cfg_t c = { 2, 5, 3, 0, 0, 0, false };
        uint32_t pos = 0;
        uint8_t out[8];
        felica_rx_info_t info;
        CHECK(felica_env_decode(NULL, 0, &pos, &c, out, 8, &info) == RF_PARAM);
        CHECK(felica_env_decode(g_ev, 0, &pos, &c, out, 8, &info) == RF_NORESP);
        CHECK(info.preamble_bits == 0 && info.end_cyc == 0);
        CHECK(felica_env_decode(g_ev, 0, NULL, &c, out, 8, &info) == RF_PARAM);
        c.cycles_per_fc = UINT32_MAX / FELICA_HALF_NFC + 1u;
        CHECK(felica_env_decode(g_ev, 1, &pos, &c, out, 8, &info) == RF_PARAM && pos == 0u);
        c.cycles_per_fc = UINT32_MAX;
        CHECK(felica_env_decode(g_ev, 1, &pos, &c, out, 8, &info) == RF_PARAM && pos == 0u);
    }
}

/* multi-slot responses: Polling answers in slots, decoded in order by *pos */
static void test_env_slots(void)
{
    for (int pol = 0; pol < 2; pol++) {
        for (int sp = 0; sp < 2; sp++) {
            for (int it = 0; it < 6; it++) {
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.sparse = (uint8_t)sp;
                s.edge_jitter = 2;
                s.bound_jitter = CPF;
                s.seed = rnd();
                const uint32_t t0 = 1000u * CPF;          /* "command end" */
                uint32_t slots[3] = { 0, 2u + (uint32_t)it % 3u, 7u + (uint32_t)it };
                uint8_t pk[3][256];
                synthfelica_burst_t b[3];
                for (int k = 0; k < 3; k++) {
                    uint8_t body[FELICA_BODY_MAX];
                    rand_pkt(pk[k], 18);
                    pk[k][1] = 0x01;
                    uint32_t nb = synthfelica_wire(pk[k], 0, k == 1 && it == 5 ? 0x8000 : 0, body,
                                                   sizeof body);
                    uint32_t nh = synthfelica_tag_halves(body, nb, 46 + (uint32_t)(k & 1), 2,
                                                         g_h[k], sizeof g_h[k]);
                    b[k].start_cyc = t0 + RF_CYC_PER_NFC(FELICA_SLOT0_NFC + FELICA_SLOT_NFC * slots[k])
                                     + rnd() % (64u * CPF);
                    b[k].halves = g_h[k];
                    b[k].nhalves = nh;
                }
                uint32_t ne = capture(&s, b, 3);
                felica_env_cfg_t c = dec_cfg(&s);
                frame_t f[4];
                uint32_t nf = decode_all(ne, &c, f, 4);
                CHECKM(nf == 3, "nf %u pol %d sp %d", nf, pol, sp);
                for (uint32_t k = 0; k < nf && k < 3; k++) {
                    rf_status_t want = (k == 1 && it == 5) ? RF_CRCERR : RF_OK;
                    CHECKM(f[k].st == want, "slot frame %u st %s", k, rf_status_str(f[k].st));
                    CHECK(memcmp(f[k].pkt, pk[k], 18) == 0);
                    /* slot from the first preamble transition */
                    int64_t rel = (int64_t)f[k].info.first_cyc - (int64_t)t0
                                  - (int64_t)RF_CYC_PER_NFC(FELICA_SLOT0_NFC);
                    uint32_t slot = rel < 0 ? 99u : (uint32_t)(rel / (int64_t)RF_CYC_PER_NFC(FELICA_SLOT_NFC));
                    CHECKM(slot == slots[k], "slot %u want %u", slot, slots[k]);
                }
                /* Move the second sync across the counter wrap. The walker
                 * must still advance past every frame, including a bad CRC. */
                if (nf == 3u) {
                    const uint32_t shift = 0u - f[1].info.sync_cyc - HC;
                    for (uint32_t i = 0; i < ne; i++)
                        g_ev[i].t_cyc += shift;
                    frame_t shifted[3];
                    const uint32_t count = decode_all(ne, &c, shifted, 3u);
                    CHECK(count == nf);
                    for (uint32_t k = 0; k < count && k < nf; k++) {
                        CHECK(shifted[k].st == f[k].st && !memcmp(shifted[k].pkt, f[k].pkt, 18));
                        CHECK(shifted[k].info.first_cyc == f[k].info.first_cyc + shift);
                        CHECK(shifted[k].info.sync_cyc == f[k].info.sync_cyc + shift);
                        CHECK(shifted[k].info.end_cyc == f[k].info.end_cyc + shift);
                    }
                }
            }
        }
    }
}

/* garbage before the frame (random short load bursts), then the frame */
static void test_env_garbage(void)
{
    for (int pol = 0; pol < 2; pol++) {
        for (int sp = 0; sp < 2; sp++) {
            for (int it = 0; it < 20; it++) {
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.sparse = (uint8_t)sp;
                s.edge_jitter = 2;
                s.seed = rnd();
                uint32_t ng = 10u + rnd() % 60u;
                for (uint32_t i = 0; i < ng; i++)
                    g_h[1][i] = (uint8_t)(rnd() & 1u);
                uint8_t p[64], body[80];
                rand_pkt(p, 2u + rnd() % 40u);
                uint32_t nb = synthfelica_wire(p, 0, 0, body, sizeof body);
                uint32_t nh = synthfelica_tag_halves(body, nb, 47, 2, g_h[0], sizeof g_h[0]);
                synthfelica_burst_t b[2] = {
                    { 1000u * CPF + rnd() % HC, g_h[1], ng },
                    { 0, g_h[0], nh } };
                b[1].start_cyc = b[0].start_cyc + ng * HC + (4u + rnd() % 40u) * HC + rnd() % HC;
                uint32_t ne = capture(&s, b, 2);
                felica_env_cfg_t c = dec_cfg(&s);
                frame_t f[8];
                uint32_t nf = decode_all(ne, &c, f, 8);
                int found = 0;
                for (uint32_t k = 0; k < nf && k < 8; k++)
                    if (f[k].st == RF_OK && memcmp(f[k].pkt, p, p[0]) == 0)
                        found = 1;
                CHECKM(found, "garbage it %d pol %d sp %d nf %u", it, pol, sp, nf);
            }
        }
    }
}

/* random event streams: every call terminates and advances *pos */
static void test_env_fuzz(void)
{
    felica_env_cfg_t c = { 2, 5, 3, 0, 0, 0, false };
    uint32_t frames = 0;
    for (int it = 0; it < 300; it++) {
        uint32_t n = 1u + rnd() % 3000u, t = rnd() % 1000u;
        int st = (int)(rnd() & 1u);             /* sometimes start with a stray END */
        for (uint32_t i = 0; i < n; i++) {
            uint32_t r = rnd() % 16u;
            t += r < 8 ? HC / 2u + rnd() % (2u * HC) : r < 12 ? 1u + rnd() % 40u : rnd() % (40u * HC);
            g_ev[i].t_cyc = t;
            g_ev[i].start = (uint8_t)((i & 1u) ^ (uint32_t)st ? 0 : 1);
            if (rnd() % 50u == 0u)
                g_ev[i].start ^= 1u;             /* broken alternation */
        }
        uint32_t pos = 0, calls = 0;
        uint8_t out[256];
        for (;;) {
            uint32_t p0 = pos;
            rf_status_t r = felica_env_decode(g_ev, n, &pos, &c, out, sizeof out, NULL);
            calls++;
            if (r == RF_NORESP) {
                CHECK(pos == n);
                break;
            }
            frames++;
            CHECK(pos > p0 && pos <= n);
            if (pos <= p0 || calls > n + 1u)
                break;
        }
    }
    (void)frames;
}

/* the real tag encoder through the air model to the real reader decoder */
static void test_env_picc_loop(void)
{
    static uint32_t w[FELICA_PICC_WORDS_MAX];
    for (int pol = 0; pol < 2; pol++) {
        for (int sp = 0; sp < 2; sp++) {
            for (uint32_t len = 2; len <= 255; len += 23) {
                uint8_t p[256], out[256];
                rand_pkt(p, len);
                uint32_t nh = felica_picc_halves(p, FELICA_PICC_PREAMBLE_BITS, w, FELICA_PICC_WORDS_MAX);
                CHECK(nh > 0);
                synthfelica_unpack(w, nh, g_h[0]);
                synthfelica_env_cfg_t s;
                synthfelica_env_defaults(&s);
                s.present_load_on = (uint8_t)pol;
                s.sparse = (uint8_t)sp;
                s.edge_jitter = 2;
                s.bound_jitter = CPF;
                s.seed = rnd();
                synthfelica_burst_t b = { 7777u * CPF, g_h[0], nh };
                uint32_t ne = capture(&s, &b, 1);
                felica_env_cfg_t c = dec_cfg(&s);
                uint32_t pos = 0;
                felica_rx_info_t info;
                CHECK(felica_env_decode(g_ev, ne, &pos, &c, out, 256, &info) == RF_OK);
                CHECK(memcmp(out, p, len) == 0);
                CHECK(info.preamble_bits == FELICA_PICC_PREAMBLE_BITS);
            }
        }
    }
}

/* ======================= tag RX streaming decoder ======================= */

/* reader halves with `pre` zero bits of preamble, then B2 4D LEN.. CRC */
static uint32_t pcd_frame_halves(const uint8_t *pkt, uint32_t pre, uint16_t crc_xor, uint8_t *h,
                                 uint32_t max)
{
    uint8_t body[FELICA_BODY_MAX];
    uint32_t nb = synthfelica_wire(pkt, 0, crc_xor, body, sizeof body);
    if (2u * pre + 16u * nb > max)
        return 0;
    for (uint32_t i = 0; i < pre; i++) {
        h[2 * i] = 0;
        h[2 * i + 1] = 1;
    }
    return 2u * pre + synthfelica_pcd_halves(body, nb, h + 2 * pre, max - 2u * pre);
}

/* edges -> pause words -> engine prefix sums (interval = 2w + 5) */
static uint32_t g_t[1u << 16], g_pw[1u << 16];
static void through_pause_meter(uint32_t *t, uint32_t n)
{
    synthfelica_pause_words(t, n, g_pw, NULL);
    uint32_t acc = 0;
    for (uint32_t i = 0; i < n; i++) {
        acc += 2u * g_pw[i] + 5u;
        t[i] = acc;
    }
}

typedef struct {
    rf_status_t st;
    felica_dec_res_t res;
    uint32_t len, t_end, zeros, consumed;
} tag_out_t;

/* feed edges [0, n) then idle; stops at the first DONE / ERR */
static tag_out_t tag_feed(const felica_tag_dec_cfg_t *c, const uint32_t *t, uint32_t n, uint8_t *pkt,
                          uint32_t max)
{
    felica_tag_dec_t d;
    tag_out_t o;
    memset(&o, 0, sizeof o);
    felica_tag_dec_start(&d, c, pkt, max);
    felica_dec_res_t r = FELICA_DEC_MORE;
    uint32_t i;
    for (i = 0; i < n && r == FELICA_DEC_MORE; i++)
        r = felica_tag_dec_step(&d, t[i]);
    o.consumed = i;
    uint32_t now = n ? t[n - 1] : 0;
    for (int k = 0; k < 64 && r == FELICA_DEC_MORE; k++) {
        now += 37;
        r = felica_tag_dec_idle(&d, now);
    }
    o.res = r;
    o.st = felica_tag_dec_result(&d, &o.len, &o.t_end);
    o.zeros = d.zeros;
    return o;
}

static uint8_t g_rh[2u * 8u * (FELICA_WIRE_MAX + 8u) + 64u];

static uint32_t tag_edges(const uint8_t *pkt, uint32_t pre, uint16_t crc_xor,
                          const synthfelica_pcd_cfg_t *pc, uint32_t *t, uint32_t max)
{
    uint32_t nh = pcd_frame_halves(pkt, pre, crc_xor, g_rh, sizeof g_rh);
    CHECK(nh > 0);
    return synthfelica_pcd_edges(pc, g_rh, nh, t, max);
}

static void tag_expect_ok(const uint8_t *p, uint32_t pre, const synthfelica_pcd_cfg_t *pc,
                          const felica_tag_dec_cfg_t *c, uint32_t t_tol)
{
    uint8_t out[256];
    uint32_t n = tag_edges(p, pre, 0, pc, g_t, 1u << 16);
    through_pause_meter(g_t, n);
    tag_out_t o = tag_feed(c, g_t, n, out, 256);
    CHECKM(o.res == FELICA_DEC_DONE && o.st == RF_OK, "len %u pre %u res %d st %s", p[0], pre,
           (int)o.res, rf_status_str(o.st));
    CHECK(o.len == p[0]);
    CHECK(memcmp(out, p, p[0]) == 0);
    CHECKM(o.zeros == pre, "zeros %u pre %u", o.zeros, pre);
    /* t_end = end of the last CRC bit */
    int64_t T = (int64_t)(2u * pre + 16u * (p[0] + 4u)) * TH;
    T = (T * (1000000 + (int64_t)pc->drift_ppm) + 500000) / 1000000;
    uint32_t te = pc->start_tick + (uint32_t)T;
    CHECKM(iabs32((int32_t)(o.t_end - te)) <= t_tol, "t_end dev %d", (int)(o.t_end - te));
}

static void test_tag_dec(void)
{
    uint8_t p[256];
    felica_tag_dec_cfg_t c = { 0, 0 };
    synthfelica_pcd_cfg_t pc = { 100000u, 0, 0, 1 };

    /* every LEN, random content, the reader's 48-bit preamble */
    for (uint32_t len = 2; len <= 255; len++) {
        rand_pkt(p, len);
        pc.start_tick = 50000u + rnd() % 100000u;
        tag_expect_ok(p, 48, &pc, &c, 2);
    }
    /* every byte value */
    for (int part = 0; part < 2; part++) {
        p[0] = 255;
        for (int i = 1; i < 255; i++)
            p[i] = (uint8_t)(part * 127 + i);
        tag_expect_ok(p, 48, &pc, NULL, 2);
    }
    /* preambles 16..48 */
    for (uint32_t pre = 16; pre <= 48; pre++) {
        rand_pkt(p, 2u + rnd() % 30u);
        tag_expect_ok(p, pre, &pc, &c, 2);
    }
    /* below the minimum: never a frame */
    {
        uint8_t out[256];
        rand_pkt(p, 10);
        uint32_t n = tag_edges(p, 15, 0, &pc, g_t, 1u << 16);
        through_pause_meter(g_t, n);
        tag_out_t o = tag_feed(&c, g_t, n, out, 256);
        CHECK(o.res == FELICA_DEC_MORE && o.st == RF_NORESP);
        felica_tag_dec_cfg_t c8 = { 0, 8 };
        tag_expect_ok(p, 15, &pc, &c8, 2);
    }
    /* jitter and drift (reader clock vs tag time base) */
    for (int it = 0; it < 200; it++) {
        synthfelica_pcd_cfg_t pj = { 1000u + rnd() % 1000000u, 8, (int32_t)(rnd() % 801u) - 400, rnd() };
        rand_pkt(p, it < 20 ? 255u : 2u + rnd() % 254u);
        tag_expect_ok(p, 48, &pj, &c, 2u * 8u + 2u);
    }
    /* timestamps across the 2^32 wrap */
    {
        synthfelica_pcd_cfg_t pw = { 0xFFFFFFFFu - 100000u, 0, 0, 3 };
        uint8_t out[256];
        rand_pkt(p, 100);
        uint32_t n = tag_edges(p, 48, 0, &pw, g_t, 1u << 16);
        tag_out_t o = tag_feed(&c, g_t, n, out, 256);   /* raw ticks: no meter (wraps) */
        CHECK(o.res == FELICA_DEC_DONE && o.st == RF_OK && memcmp(out, p, 100) == 0);
    }
}

static void test_tag_tolerance(void)
{
    uint8_t p[64], out[256];
    const uint32_t tol = FELICA_TAG_RX_TOL_TICKS;
    felica_tag_dec_cfg_t c = { 0, 0 };
    synthfelica_pcd_cfg_t pc = { 200000u, 0, 0, 1 };
    int nerr = 0;
    for (int it = 0; it < 300; it++) {
        rand_pkt(p, 2u + rnd() % 60u);
        uint32_t n = tag_edges(p, 48, 0, &pc, g_t, 1u << 16);
        /* displace one edge after the preamble (index >= 49: B2's second edge on) */
        uint32_t k = 49u + rnd() % (n - 49u);
        int32_t sign = (rnd() & 1u) ? 1 : -1;
        uint32_t save = g_t[k];
        g_t[k] = save + (uint32_t)(sign * (int32_t)tol);
        tag_out_t o = tag_feed(&c, g_t, n, out, 256);
        CHECKM(o.res == FELICA_DEC_DONE && o.st == RF_OK && memcmp(out, p, p[0]) == 0,
               "+-tol it %d k %u", it, k);
        g_t[k] = save + (uint32_t)(sign * (int32_t)(tol + 1u));
        o = tag_feed(&c, g_t, n, out, 256);
        /* after B2 4D: frame error; inside B2 4D: not a frame (hunt restarts) */
        const uint32_t sync_end = pc.start_tick + (2u * 48u + 32u) * TH;
        if ((int32_t)(save - sync_end) > 0)
            CHECKM(o.res == FELICA_DEC_ERR && o.st == RF_FRAMEERR, "tol+1 it %d k %u res %d", it, k,
                   (int)o.res);
        else
            CHECKM(o.res == FELICA_DEC_MORE && o.st == RF_NORESP, "tol+1 sync it %d k %u res %d", it,
                   k, (int)o.res);
        nerr += (int32_t)(save - sync_end) > 0;
    }
    CHECK(nerr > 150);
    /* a custom tolerance */
    felica_tag_dec_cfg_t c20 = { 20, 0 };
    rand_pkt(p, 20);
    uint32_t n = tag_edges(p, 48, 0, &pc, g_t, 1u << 16);
    g_t[60] += 20;
    tag_out_t o = tag_feed(&c20, g_t, n, out, 256);
    CHECK(o.res == FELICA_DEC_DONE && o.st == RF_OK);
    g_t[60] += 1;
    o = tag_feed(&c20, g_t, n, out, 256);
    CHECK(o.res == FELICA_DEC_ERR);
}

static void test_tag_errors(void)
{
    uint8_t p[256], out[256];
    felica_tag_dec_cfg_t c = { 0, 0 };
    synthfelica_pcd_cfg_t pc = { 300000u, 0, 0, 1 };

    /* CRC error: DONE with RF_CRCERR, payload delivered */
    rand_pkt(p, 30);
    uint32_t n = tag_edges(p, 48, 0x0004, &pc, g_t, 1u << 16);
    tag_out_t o = tag_feed(&c, g_t, n, out, 256);
    CHECK(o.res == FELICA_DEC_DONE && o.st == RF_CRCERR && o.len == 30 && memcmp(out, p, 30) == 0);

    /* LEN < 2 -> ERR */
    for (unsigned L = 0; L < 2; L++) {
        uint8_t body[6] = { 0x00, 0xB2, 0x4D, (uint8_t)L, 0x12, 0x34 };
        uint8_t h[256];
        uint32_t nh = 0;
        for (int i = 0; i < 47; i++) { h[nh++] = 0; h[nh++] = 1; }
        nh += synthfelica_pcd_halves(body, 6, h + nh, sizeof h - nh);
        n = synthfelica_pcd_edges(&pc, h, nh, g_t, 1u << 16);
        o = tag_feed(&c, g_t, n, out, 256);
        CHECK(o.res == FELICA_DEC_ERR && o.st == RF_FRAMEERR);
    }

    /* stall inside the frame (edges stop) -> ERR from idle */
    rand_pkt(p, 50);
    n = tag_edges(p, 48, 0, &pc, g_t, 1u << 16);
    o = tag_feed(&c, g_t, n / 2u, out, 256);
    CHECK(o.res == FELICA_DEC_ERR && o.st == RF_FRAMEERR);

    /* a missing boundary edge (0 0 0 with the middle edge lost) -> ERR */
    {
        uint8_t q[8] = { 4, 0x00, 0x00, 0x00 };
        n = tag_edges(q, 48, 0, &pc, g_t, 1u << 16);
        /* after B2 4D LEN(04 = 00000100) the payload 00 00 00 is all boundary edges */
        uint32_t k = 48u + 8u + 6u + 4u;    /* some edge inside the zero payload */
        for (uint32_t i = k; i + 1 < n; i++)
            g_t[i] = g_t[i + 1];
        o = tag_feed(&c, g_t, n - 1, out, 256);
        CHECK(o.res == FELICA_DEC_ERR && o.st == RF_FRAMEERR);
    }

    /* buffer too small: DONE with RF_PARAM, max bytes stored */
    rand_pkt(p, 40);
    n = tag_edges(p, 48, 0, &pc, g_t, 1u << 16);
    memset(out, 0xEE, sizeof out);
    o = tag_feed(&c, g_t, n, out, 10);
    CHECK(o.res == FELICA_DEC_DONE && o.st == RF_PARAM && o.len == 40);
    CHECK(memcmp(out, p, 10) == 0 && out[10] == 0xEE);

    /* garbage before the preamble */
    for (int it = 0; it < 300; it++) {
        uint32_t ng = rnd() % 40u, t = 1000;
        for (uint32_t i = 0; i < ng; i++) {
            t += 100u + rnd() % 2000u;
            g_t[i] = t;
        }
        synthfelica_pcd_cfg_t pg = { t + 160u + rnd() % 3000u, 4, 0, rnd() };
        rand_pkt(p, 2u + rnd() % 100u);
        n = ng + tag_edges(p, 48, 0, &pg, g_t + ng, (1u << 16) - ng);
        through_pause_meter(g_t, n);
        o = tag_feed(&c, g_t, n, out, 256);
        CHECKM(o.res == FELICA_DEC_DONE && o.st == RF_OK && memcmp(out, p, p[0]) == 0,
               "garbage it %d", it);
    }

    /* idle: DONE exactly once now > t_end + tol (frames whose last bit is 0) */
    int seen0 = 0, seen1 = 0;
    for (int it = 0; it < 200 && !(seen0 > 10 && seen1 > 10); it++) {
        rand_pkt(p, 2u + rnd() % 20u);
        n = tag_edges(p, 48, 0, &pc, g_t, 1u << 16);
        uint8_t body[64];
        uint32_t nb = synthfelica_wire(p, 0, 0, body, sizeof body);
        int last1 = body[nb - 1] & 1u;
        felica_tag_dec_t d;
        felica_tag_dec_start(&d, &c, out, 256);
        felica_dec_res_t r = FELICA_DEC_MORE;
        for (uint32_t i = 0; i < n; i++)
            r = felica_tag_dec_step(&d, g_t[i]);
        uint32_t te = pc.start_tick + (2u * 48u + 16u * nb) * TH;
        if (last1) {
            seen1++;
            CHECK(r == FELICA_DEC_DONE);            /* completes on its mid-bit edge */
        } else {
            seen0++;
            CHECK(r == FELICA_DEC_MORE);
            CHECK(felica_tag_dec_idle(&d, te) == FELICA_DEC_MORE);
            CHECK(felica_tag_dec_idle(&d, te + FELICA_TAG_RX_TOL_TICKS) == FELICA_DEC_MORE);
            CHECK(felica_tag_dec_idle(&d, te + FELICA_TAG_RX_TOL_TICKS + 1u) == FELICA_DEC_DONE);
        }
        uint32_t len, t_end;
        CHECK(felica_tag_dec_result(&d, &len, &t_end) == RF_OK && t_end == te && len == p[0]);
        CHECK(felica_tag_dec_step(&d, te + 5000u) == FELICA_DEC_DONE);   /* sticky */
    }
    CHECK(seen0 > 10 && seen1 > 10);

    /* result before completion */
    {
        felica_tag_dec_t d;
        uint32_t len = 7, te = 7;
        felica_tag_dec_start(&d, NULL, out, 256);
        CHECK(felica_tag_dec_result(&d, &len, &te) == RF_NORESP && len == 0 && te == 0);
        CHECK(felica_tag_dec_idle(&d, 123456u) == FELICA_DEC_MORE);
    }
}

/* back-to-back frames: the next frame's first edge completes the previous
 * one (not consumed) and is fed again after dec_start */
static uint32_t g_not_consumed;
static void test_tag_multi(void)
{
    uint8_t p[3][64], out[256];
    felica_tag_dec_cfg_t c = { 0, 0 };
    for (int it = 0; it < 50; it++) {
        uint32_t n = 0, t0 = 1000;
        for (int k = 0; k < 3; k++) {
            rand_pkt(p[k], 2u + rnd() % 60u);
            synthfelica_pcd_cfg_t pc = { t0, 3, 0, rnd() };
            uint32_t m = tag_edges(p[k], 48, 0, &pc, g_t + n, (1u << 16) - n);
            n += m;
            t0 = g_t[n - 1] + 160u + 160u * (rnd() % 30u) + rnd() % 160u + 700u;
        }
        felica_tag_dec_t d;
        uint32_t i = 0;
        int got = 0;
        felica_tag_dec_start(&d, &c, out, 256);
        while (i < n) {
            felica_dec_res_t r = felica_tag_dec_step(&d, g_t[i]);
            if (r == FELICA_DEC_MORE) {
                i++;
                continue;
            }
            uint32_t len, te;
            rf_status_t st = felica_tag_dec_result(&d, &len, &te);
            CHECK(r == FELICA_DEC_DONE && st == RF_OK && got < 3 && len == p[got][0] &&
                  memcmp(out, p[got], len) == 0);
            got++;
            /* a DONE on the last-bit edge consumed it; one at/after the end did not */
            if ((int32_t)(g_t[i] - te) < 0)
                i++;
            else
                g_not_consumed++;
            felica_tag_dec_start(&d, &c, out, 256);
        }
        /* the last frame may still wait for its trailing 0 bit */
        felica_dec_res_t r = FELICA_DEC_MORE;
        for (uint32_t now = g_t[n - 1]; r == FELICA_DEC_MORE && now < g_t[n - 1] + 3000u; now += 50u)
            r = felica_tag_dec_idle(&d, now);
        uint32_t len, te;
        if (got < 3 && r == FELICA_DEC_DONE && felica_tag_dec_result(&d, &len, &te) == RF_OK &&
            len == p[got][0] && memcmp(out, p[got], len) == 0)
            got++;
        CHECKM(got == 3, "multi it %d got %d", it, got);
    }
    CHECK(g_not_consumed > 10u);              /* both completion paths exercised */
}

/* the real reader encoder through the air model into the real tag decoder */
static void test_tag_pcd_loop(void)
{
    static rf_action_t a[FELICA_PCD_ACTIONS_MAX];
    uint8_t p[256], out[256];
    for (uint32_t len = 2; len <= 255; len++) {
        rand_pkt(p, len);
        size_t na = felica_pcd_encode(p, FELICA_PREAMBLE_BYTES, a, FELICA_PCD_ACTIONS_MAX);
        uint32_t nh = synthfelica_actions_halves(a, (uint32_t)na, g_rh, sizeof g_rh);
        if (FELICA_PCD_TX_INVERT)
            for (uint32_t i = 0; i + 1 < nh; i++)
                g_rh[i] ^= 1u;
        synthfelica_pcd_cfg_t pc = { 4000u + rnd() % 1000u, 5, (int32_t)(rnd() % 201u) - 100, rnd() };
        uint32_t n = synthfelica_pcd_edges(&pc, g_rh, nh, g_t, 1u << 16);
        through_pause_meter(g_t, n);
        tag_out_t o = tag_feed(NULL, g_t, n, out, 256);
        CHECKM(o.res == FELICA_DEC_DONE && o.st == RF_OK && o.len == len && memcmp(out, p, len) == 0,
               "pcd loop len %u", len);
        /* command end = one half before the end of the actions (§4.1) */
        int64_t T = (int64_t)(nh - 1u) * TH;
        T = (T * (1000000 + (int64_t)pc.drift_ppm) + 500000) / 1000000;
        CHECK(iabs32((int32_t)(o.t_end - (pc.start_tick + (uint32_t)T))) <= 2u * 5u + 2u);
    }
}

static void test_struct(void)
{
    /* contract §6: <= 64 B of state on the 32-bit target (pointer 4 B there) */
    CHECK(sizeof(felica_tag_dec_t) - sizeof(uint8_t *) + 4u <= 64u);
}

int main(void)
{
    test_struct();
    test_pcd_encode();
    test_picc_halves();
    test_env_events();
    test_env_decode();
    test_env_slots();
    test_env_garbage();
    test_env_fuzz();
    test_env_picc_loop();
    test_tag_dec();
    test_tag_tolerance();
    test_tag_errors();
    test_tag_multi();
    test_tag_pcd_loop();
    printf("test_felica_codec (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, checks, fails);
    return fails ? 1 : 0;
}
