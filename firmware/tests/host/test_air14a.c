// SPDX-License-Identifier: MIT
/* Virtual-air end-to-end test (docs/m2a-design.md §11): the reader logic
 * (iso14a_pcd) against 1..8 emulated tags (iso14a_picc, ntag21x) through
 * the physical-layer model of tests/host/air14a.[ch], which runs the real
 * pure decoders in both directions (rf_tag14a_decode, rf_rx14a_decode).
 * Clean-room: written from ISO/IEC 14443-2/-3 and the public NXP NTAG21x
 * datasheet. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app/demo14a_cfg.h"   /* NTAG_ANSWER_WAIT_NFC: the demo reader's value */
#include "air14a.h"
#include "iso14a_pcd.h"
#include "ntag21x.h"
#include "synth14a.h"

static int g_checks, g_fail;
#define CHECK(c)                                                                   \
    do {                                                                           \
        g_checks++;                                                                \
        if (!(c)) {                                                                \
            g_fail++;                                                              \
            if (g_fail <= 40)                                                      \
                printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);              \
        }                                                                          \
    } while (0)

/* A failure where the reader ACCEPTED wrong data (status OK, data differs)
 * is "silent"; it must never happen, whatever the channel. Every other
 * failure is a detected error (status != RF_OK). */
static int g_silent;

static uint32_t rnd(uint32_t *s) { return synth14a_rand(s); }
static uint32_t urnd(uint32_t *s, uint32_t n) { return n ? rnd(s) % n : 0u; }

/* ------------------------------------------------------------------ */
/* channel tiers                                                        */

typedef struct {
    const char  *name;
    air14a_cfg_t c;
    int32_t      ppm;      /* tags get a random drift in [-ppm, +ppm] */
    double       skew;     /* tags answer 0..skew 1/fc late (PICC FDT accuracy) */
} tier_t;

static air14a_cfg_t cfg_clean(void)
{
    air14a_cfg_t c;
    memset(&c, 0, sizeof c);
    c.edge_phase_nfc = -1.0;
    c.gap_rand_nfc = 3000;
    return c;
}

static tier_t g_tiers[8];
static int    g_ntiers;

static void tiers_init(void)
{
    tier_t *t;
    /* T0: ideal comparators, but random drift / phase / gaps / time base */
    t = &g_tiers[g_ntiers++];
    t->name = "clean (drift +-300 ppm only)";
    t->c = cfg_clean();
    t->ppm = 300;
    /* T1: nominal impairments, inside every documented decoder tolerance */
    t = &g_tiers[g_ntiers++];
    t->name = "nominal: pause jit 10 split 10% | edge jit 2.4/fc";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 2.4;
    t->ppm = 300;
    /* T2: tag-RX stress up to the tag decoder's documented bound (2J+drift <= 80) */
    t = &g_tiers[g_ntiers++];
    t->name = "pause stress: jit 38 split 50% | edge jit 2.4/fc";
    t->c = cfg_clean();
    t->c.pause_jitter = 38;
    t->c.split_pm = 500;
    t->c.edge_jitter_nfc = 2.4;
    t->ppm = 300;
    /* T3: reader-RX stress at the documented rx_decode points */
    t = &g_tiers[g_ntiers++];
    t->name = "edge stress: jit 4/fc drop 2% noise 5/kbit";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 4.0;
    t->c.drop_pm = 20;
    t->c.noise_per_kbit = 5;
    t->ppm = 300;
    /* T4: harsher reader-RX (outside the 100 % points) */
    t = &g_tiers[g_ntiers++];
    t->name = "edge harsh: jit 4/fc drop 5% noise 10/kbit";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 4.0;
    t->c.drop_pm = 50;
    t->c.noise_per_kbit = 10;
    t->ppm = 300;
    /* T5: nominal + every PICC answering 0..5.4/fc late (ISO/IEC 14443-3
     * FDT accuracy 0..+0.4 us): two PICCs may be 5.4/fc apart */
    t = &g_tiers[g_ntiers++];
    t->name = "nominal + PICC skew 0..5.4/fc";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 2.4;
    t->ppm = 300;
    t->skew = 5.4;
}

static double rand_skew(uint32_t *s, double max)
{
    return max > 0.0 ? max * (double)urnd(s, 1001u) / 1000.0 : 0.0;
}

static int32_t rand_ppm(uint32_t *s, int32_t ppm)
{
    return ppm ? (int32_t)urnd(s, 2u * (uint32_t)ppm + 1u) - ppm : 0;
}

/* time-base origin: mostly random, sometimes just before the 2^32 wrap */
static uint32_t rand_origin(uint32_t *s)
{
    return (rnd(s) & 3u) == 0 ? 0xFFFFFFFFu - urnd(s, 200000u) : rnd(s);
}

static bool stats_clean(const air14a_stats_t *st)
{
    return st->tag_rx_err == 0 && st->tag_rx_mismatch == 0 && st->tag_segments == 0 &&
           st->model_errors == 0 && st->late == 0 && st->fdt_violations == 0 &&
           st->rx_fail == 0 && st->rx_mismatch == 0 && st->rx_false == 0 && st->overflow == 0;
}

static void stats_add(air14a_stats_t *acc, const air14a_stats_t *s)
{
    acc->xfers += s->xfers;
    acc->tag_frames += s->tag_frames;
    acc->tag_rx_err += s->tag_rx_err;
    acc->tag_rx_mismatch += s->tag_rx_mismatch;
    acc->tag_segments += s->tag_segments;
    acc->model_errors += s->model_errors;
    acc->answers += s->answers;
    for (int i = 0; i < 4; i++) acc->n_extra[i] += s->n_extra[i];
    if (s->n_max > acc->n_max) acc->n_max = s->n_max;
    acc->late += s->late;
    acc->fdt_violations += s->fdt_violations;
    if (s->fdt_max_err > acc->fdt_max_err) acc->fdt_max_err = s->fdt_max_err;
    if (s->slot_max_spread > acc->slot_max_spread) acc->slot_max_spread = s->slot_max_spread;
    if (s->iso_n) {
        if (acc->iso_n == 0 || s->iso_err_min < acc->iso_err_min) acc->iso_err_min = s->iso_err_min;
        if (acc->iso_n == 0 || s->iso_err_max > acc->iso_err_max) acc->iso_err_max = s->iso_err_max;
    }
    acc->iso_n += s->iso_n;
    acc->iso_violations += s->iso_violations;
    acc->rx_expected += s->rx_expected;
    acc->rx_fail += s->rx_fail;
    acc->rx_mismatch += s->rx_mismatch;
    acc->rx_false += s->rx_false;
    acc->overflow += s->overflow;
    acc->unheard += s->unheard;
}

static void stats_print(const char *ind, const air14a_stats_t *s)
{
    printf("%sxfers %u, tag frames %u (decode err %u, silent mismatch %u, split frames %u), "
           "answers %u (late %u)\n",
           ind, s->xfers, s->tag_frames, s->tag_rx_err, s->tag_rx_mismatch, s->tag_segments,
           s->answers, s->late);
    printf("%sFDT: violations %u, max |err| %.2f/fc, max slot spread %.2f/fc; reader RX: "
           "expected %u, fail %u, mismatch %u, false %u, overflow %u, unheard %u; model err %u\n",
           ind, s->fdt_violations, s->fdt_max_err, s->slot_max_spread, s->rx_expected, s->rx_fail,
           s->rx_mismatch, s->rx_false, s->overflow, s->unheard, s->model_errors);
    if (s->iso_n)
        printf("%sreal start error (FDT error + TX enable, measured widths): %+.2f..%+.2f/fc over %u, "
               "outside ISO 0..+%.2f/fc: %u\n",
               ind, s->iso_err_min, s->iso_err_max, s->iso_n, AIR14A_ISO_FDT_TOL_NFC, s->iso_violations);
}

/* ------------------------------------------------------------------ */
/* UIDs and plain tags                                                  */

static uint8_t atqa0_for(uint8_t len)
{
    return (uint8_t)(0x04u | (len == 4 ? 0x00u : len == 7 ? 0x40u : 0x80u));
}

static void rand_uid(uint32_t *s, uint8_t *uid, uint8_t len)
{
    do {
        for (uint8_t i = 0; i < len; i++)
            uid[i] = (uint8_t)rnd(s);
    } while (uid[len - 4u] == 0x88u);
}

static void plain_cfg(iso14a_picc_cfg_t *c, const uint8_t *uid, uint8_t len, uint8_t sak)
{
    memset(c, 0, sizeof *c);
    memcpy(c->uid, uid, len);
    c->uid_len = len;
    c->atqa[0] = atqa0_for(len);
    c->atqa[1] = 0x00;
    c->sak = sak;
}

static iso14a_pcd_t pcd_of(air14a_t *a)
{
    iso14a_pcd_t p = { air14a_xfer, a };
    return p;
}

/* ------------------------------------------------------------------ */
/* 1. single-tag activation: 4 / 7 / 10-byte UIDs                      */

static bool activate_once(air14a_t *a, const uint8_t *uid, uint8_t len, uint8_t sak, char *why,
                          size_t wn)
{
    iso14a_pcd_t p = pcd_of(a);
    iso14a_card_t card;
    rf_status_t st = iso14a_pcd_activate(&p, false, &card);
    if (st != RF_OK) { snprintf(why, wn, "REQA activate %s", rf_status_str(st)); return false; }
    if (card.uid_len != len || memcmp(card.uid, uid, len) != 0) { g_silent++; snprintf(why, wn, "uid"); return false; }
    if (card.sak != (uint8_t)(sak & ~0x04u)) { g_silent++; snprintf(why, wn, "sak %02x", card.sak); return false; }
    if (card.atqa[0] != atqa0_for(len) || card.atqa[1] != 0) { g_silent++; snprintf(why, wn, "atqa"); return false; }
    if (a->tags[0].picc.state != ISO14A_PICC_ACTIVE) { snprintf(why, wn, "not ACTIVE"); return false; }
    st = iso14a_pcd_hlta(&p);
    if (st != RF_OK || a->tags[0].picc.state != ISO14A_PICC_HALT) { snprintf(why, wn, "HLTA %s", rf_status_str(st)); return false; }
    uint8_t atqa[2];
    st = iso14a_pcd_request(&p, false, atqa);
    if (st != RF_NORESP) { snprintf(why, wn, "REQA after HLTA %s", rf_status_str(st)); return false; }
    st = iso14a_pcd_activate(&p, true, &card);
    if (st != RF_OK || card.uid_len != len || memcmp(card.uid, uid, len) != 0) {
        if (st == RF_OK) g_silent++;
        snprintf(why, wn, "WUPA activate %s", rf_status_str(st));
        return false;
    }
    st = iso14a_pcd_hlta(&p);
    if (st != RF_OK) { snprintf(why, wn, "HLTA 2 %s", rf_status_str(st)); return false; }
    return true;
}

static void test_single_activation(void)
{
    printf("single-tag activation (REQA/anticoll/SELECT, HLTA, REQA silent, WUPA):\n");
    static const uint8_t lens[3] = { 4, 7, 10 };
    for (int ti = 0; ti < 5; ti++) {   /* single tag: the skew tier is T1 */
        const tier_t *tr = &g_tiers[ti];
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        int pass = 0, total = 0;
        char why[192] = "";
        for (int li = 0; li < 3; li++) {
            for (int i = 0; i < 150; i++) {
                uint32_t s = 0x1000u + (uint32_t)(ti * 100000 + li * 1000 + i);
                air14a_cfg_t c = tr->c;
                c.seed = rnd(&s);
                air14a_t a;
                air14a_init(&a, &c);
                uint8_t uid[10];
                rand_uid(&s, uid, lens[li]);
                iso14a_picc_cfg_t pc;
                uint8_t sak = (uint8_t)rnd(&s);
                plain_cfg(&pc, uid, lens[li], sak);
                air14a_tag_t *tg = air14a_add_tag(&a, &pc, rand_ppm(&s, tr->ppm), rand_origin(&s));
                CHECK(tg != NULL);
                if (!tg) continue;
                char w[96];
                bool ok = activate_once(&a, uid, lens[li], sak, w, sizeof w);
                total++;
                if (ok) pass++;
                else if (why[0] == 0) snprintf(why, sizeof why, "len %u seed %d: %s", lens[li], i, w);
                stats_add(&acc, &a.st);
            }
        }
        printf("  [%s] %d/%d pass%s%s\n", tr->name, pass, total, why[0] ? "; first failure: " : "", why);
        stats_print("    ", &acc);
        /* T0-T3 are inside the decoders' documented tolerances for these
         * short frames: must be perfect. T4: detected errors only. */
        CHECK(acc.tag_rx_mismatch == 0 && acc.model_errors == 0 && acc.fdt_violations == 0 &&
              acc.iso_violations == 0);
        if (ti <= 3) {
            CHECK(pass == total);
            CHECK(stats_clean(&acc));
        } else {
            CHECK(pass * 100 >= total * 95);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 2. NTAG213/215/216 sessions                                          */

typedef struct {
    uint8_t  pg[NTAG21X_MAX_PAGES][4];
    uint16_t np, cfg;
} shadow_t;

static void shadow_read(const shadow_t *sh, uint16_t page, uint8_t *out)
{
    if (page == sh->cfg + 2u || page == sh->cfg + 3u)
        memset(out, 0, 4);
    else
        memcpy(out, sh->pg[page], 4);
}

static void shadow_write(shadow_t *sh, uint16_t page, const uint8_t *d)
{
    if (page == 2u) {
        sh->pg[2][2] |= d[2];
        sh->pg[2][3] |= d[3];
    } else if (page == 3u) {
        for (int i = 0; i < 4; i++) sh->pg[3][i] |= d[i];
    } else {
        memcpy(sh->pg[page], d, 4);
    }
}

typedef struct {
    iso14a_pcd_t p;
    uint32_t     wait;   /* extra receive tolerance for non-fixed answers */
} ses_t;

/* transceive with CRC both ways; nibble sentinel 0xFF */
static rf_status_t tcv(ses_t *s, const uint8_t *tx, size_t n, uint8_t *rx, size_t rmax,
                       size_t *rl, uint8_t *nib)
{
    *nib = 0xFF;
    return iso14a_pcd_transceive(&s->p, tx, n, true, rx, rmax, rl, true, nib, s->wait);
}

#define STEP(cond, ...)                              \
    do {                                             \
        if (!(cond)) {                               \
            snprintf(why, wn, __VA_ARGS__);          \
            return false;                            \
        }                                            \
    } while (0)
/* data check after a successful exchange: a failure is silent corruption */
#define DATA(cond, ...)                              \
    do {                                             \
        if (!(cond)) {                               \
            g_silent++;                              \
            snprintf(why, wn, __VA_ARGS__);          \
            return false;                            \
        }                                            \
    } while (0)

static bool ntag_activate(ses_t *s, const uint8_t uid7[7], bool wupa, char *why, size_t wn)
{
    iso14a_card_t card;
    rf_status_t st = iso14a_pcd_activate(&s->p, wupa, &card);
    STEP(st == RF_OK, "%s activate: %s", wupa ? "WUPA" : "REQA", rf_status_str(st));
    DATA(card.uid_len == 7 && memcmp(card.uid, uid7, 7) == 0, "uid");
    DATA(card.atqa[0] == 0x44 && card.atqa[1] == 0x00 && card.sak == 0x00, "atqa/sak");
    return true;
}

static bool ntag_read_check(ses_t *s, const shadow_t *sh, uint16_t page, char *why, size_t wn)
{
    uint8_t tx[2] = { 0x30, (uint8_t)page }, rx[16], nib;
    size_t rl;
    rf_status_t st = tcv(s, tx, 2, rx, 16, &rl, &nib);
    STEP(st == RF_OK && rl == 16, "READ %u: %s rl %zu", page, rf_status_str(st), rl);
    for (uint16_t i = 0; i < 4; i++) {
        uint8_t e[4];
        uint16_t pg = (uint16_t)((page + i) % sh->np);
        shadow_read(sh, pg, e);
        DATA(memcmp(rx + 4 * i, e, 4) == 0, "READ %u data (page %u)", page, pg);
    }
    return true;
}

static bool ntag_write(ses_t *s, shadow_t *sh, uint16_t page, const uint8_t *d, char *why, size_t wn)
{
    uint8_t tx[6] = { 0xA2, (uint8_t)page, d[0], d[1], d[2], d[3] }, nib;
    size_t rl;
    rf_status_t st = tcv(s, tx, 6, NULL, 0, &rl, &nib);
    STEP(st == RF_OK, "WRITE %u: %s", page, rf_status_str(st));
    DATA(rl == 0 && nib == 0xA, "WRITE %u: nib %x rl %zu", page, nib, rl);
    shadow_write(sh, page, d);
    return true;
}

static bool ntag_expect_nak(ses_t *s, const uint8_t *tx, size_t n, uint8_t code, const char *what,
                            char *why, size_t wn)
{
    uint8_t rx[16], nib;
    size_t rl;
    rf_status_t st = tcv(s, tx, n, rx, 16, &rl, &nib);
    STEP(st == RF_OK, "%s: expected NAK %x, got %s", what, code, rf_status_str(st));
    DATA(rl == 0 && nib == code, "%s: expected NAK %x, got nib %x rl %zu", what, code, nib, rl);
    return true;
}

static bool ntag_session(air14a_t *a, ntag21x_t *t, uint32_t *rs, uint32_t wait, char *why, size_t wn)
{
    ses_t s = { pcd_of(a), wait };
    shadow_t sh;
    memcpy(sh.pg, t->pages, sizeof sh.pg);
    sh.np = t->npages;
    sh.cfg = ntag21x_cfg_page(t->type);
    const uint16_t last = (uint16_t)(sh.np - 1u), cfg = sh.cfg;
    uint8_t uid7[7] = { t->pages[0][0], t->pages[0][1], t->pages[0][2], t->pages[1][0],
                        t->pages[1][1], t->pages[1][2], t->pages[1][3] };
    uint8_t rx[64], nib, d[16];
    size_t rl;
    rf_status_t st;

    if (!ntag_activate(&s, uid7, false, why, wn))
        return false;

    /* GET_VERSION */
    {
        uint8_t tx[1] = { 0x60 };
        st = tcv(&s, tx, 1, rx, 8, &rl, &nib);
        STEP(st == RF_OK && rl == 8, "GET_VERSION %s", rf_status_str(st));
        uint8_t st6 = t->type == NTAG213 ? 0x0F : t->type == NTAG215 ? 0x11 : 0x13;
        const uint8_t ver[8] = { 0x00, 0x04, 0x04, 0x02, 0x01, 0x00, st6, 0x03 };
        DATA(memcmp(rx, ver, 8) == 0, "GET_VERSION data");
    }
    /* READ 0 (UID/BCC/CC), READ last (rollover + PWD/PACK as 0) */
    if (!ntag_read_check(&s, &sh, 0, why, wn)) return false;
    if (!ntag_read_check(&s, &sh, last, why, wn)) return false;
    if (!ntag_read_check(&s, &sh, (uint16_t)(cfg - 1u), why, wn)) return false;

    /* WRITE random user pages, READ them back */
    for (int k = 0; k < 4; k++) {
        uint16_t pg = (uint16_t)(4u + urnd(rs, (uint32_t)(cfg - 1u - 4u)));
        for (int i = 0; i < 4; i++) d[i] = (uint8_t)rnd(rs);
        if (!ntag_write(&s, &sh, pg, d, why, wn)) return false;
        if (!ntag_read_check(&s, &sh, pg, why, wn)) return false;
    }
    /* FAST_READ 16 pages = 64 bytes (largest answer: 66 bytes with CRC) */
    {
        uint16_t s0 = (uint16_t)(4u + urnd(rs, (uint32_t)(cfg - 4u - 16u)));
        for (int k = 0; k < 16; k++) {   /* fill with random data first */
            for (int i = 0; i < 4; i++) d[i] = (uint8_t)rnd(rs);
            if (!ntag_write(&s, &sh, (uint16_t)(s0 + k), d, why, wn)) return false;
        }
        uint8_t tx[3] = { 0x3A, (uint8_t)s0, (uint8_t)(s0 + 15u) };
        st = tcv(&s, tx, 3, rx, 64, &rl, &nib);
        STEP(st == RF_OK && rl == 64, "FAST_READ 64: %s rl %zu", rf_status_str(st), rl);
        for (int k = 0; k < 16; k++) {
            uint8_t e[4];
            shadow_read(&sh, (uint16_t)(s0 + k), e);
            DATA(memcmp(rx + 4 * k, e, 4) == 0, "FAST_READ data page %d", s0 + k);
        }
        /* a short FAST_READ too */
        uint8_t tx2[3] = { 0x3A, 0, 2 };
        st = tcv(&s, tx2, 3, rx, 64, &rl, &nib);
        STEP(st == RF_OK, "FAST_READ 0..2: %s", rf_status_str(st));
        DATA(rl == 12 && memcmp(rx, sh.pg[0], 4) == 0, "FAST_READ 0..2 data");
    }
    /* COMPAT_WRITE: A0 a -> ACK, 16 bytes -> ACK, first 4 bytes written */
    {
        uint16_t pg = (uint16_t)(4u + urnd(rs, (uint32_t)(cfg - 1u - 4u)));
        uint8_t tx[2] = { 0xA0, (uint8_t)pg };
        st = tcv(&s, tx, 2, NULL, 0, &rl, &nib);
        STEP(st == RF_OK, "COMPAT_WRITE 1: %s", rf_status_str(st));
        DATA(nib == 0xA, "COMPAT_WRITE 1: nib %x", nib);
        for (int i = 0; i < 16; i++) d[i] = (uint8_t)rnd(rs);
        st = tcv(&s, d, 16, NULL, 0, &rl, &nib);
        STEP(st == RF_OK, "COMPAT_WRITE 2: %s", rf_status_str(st));
        DATA(nib == 0xA, "COMPAT_WRITE 2: nib %x", nib);
        shadow_write(&sh, pg, d);
        if (!ntag_read_check(&s, &sh, pg, why, wn)) return false;
    }
    /* bad argument -> NAK 0, tag falls back to IDLE: silent until WUPA */
    {
        uint8_t tx[2] = { 0x30, (uint8_t)(last + 1u) };
        if (!ntag_expect_nak(&s, tx, 2, 0x0, "READ past end", why, wn)) return false;
        uint8_t tx0[2] = { 0x30, 0 };
        st = tcv(&s, tx0, 2, rx, 16, &rl, &nib);
        STEP(st == RF_NORESP, "READ after NAK: %s (want NORESP)", rf_status_str(st));
        uint8_t w0[4] = { 1, 2, 3, 4 };
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
        uint8_t txw[6] = { 0xA2, 0x01, w0[0], w0[1], w0[2], w0[3] };
        if (!ntag_expect_nak(&s, txw, 6, 0x0, "WRITE page 1", why, wn)) return false;
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
    }
    /* password protection: PWD, PACK, PROT=1 (CFG1), AUTH0 = 4 (CFG0) */
    uint8_t pwd[4], pack[4] = { 0, 0, 0, 0 };
    {
        for (int i = 0; i < 4; i++) pwd[i] = (uint8_t)rnd(rs);
        pack[0] = (uint8_t)rnd(rs);
        pack[1] = (uint8_t)rnd(rs);
        if (!ntag_write(&s, &sh, (uint16_t)(cfg + 2u), pwd, why, wn)) return false;
        if (!ntag_write(&s, &sh, (uint16_t)(cfg + 3u), pack, why, wn)) return false;
        uint8_t c1[4];
        memcpy(c1, sh.pg[cfg + 1u], 4);
        c1[0] |= 0x80u;
        if (!ntag_write(&s, &sh, (uint16_t)(cfg + 1u), c1, why, wn)) return false;
        uint8_t c0[4];
        memcpy(c0, sh.pg[cfg], 4);
        c0[3] = 4;
        if (!ntag_write(&s, &sh, cfg, c0, why, wn)) return false;
        /* PWD / PACK read back as zeros */
        uint8_t txr[2] = { 0x30, (uint8_t)cfg };
        st = tcv(&s, txr, 2, rx, 16, &rl, &nib);
        /* CFG0 itself is now protected (AUTH0 = 4 <= cfg, PROT = 1) */
        STEP(st == RF_OK, "READ CFG0 protected: %s", rf_status_str(st));
        DATA(rl == 0 && nib == 0x0, "READ CFG0 protected: nib %x", nib);
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
        /* page 3 is below AUTH0: readable */
        if (!ntag_read_check(&s, &sh, 0, why, wn)) return false;
        uint8_t tx4[2] = { 0x30, 4 };
        if (!ntag_expect_nak(&s, tx4, 2, 0x0, "READ protected page 4", why, wn)) return false;
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
        uint8_t bad[5] = { 0x1B, (uint8_t)(pwd[0] ^ 1u), pwd[1], pwd[2], pwd[3] };
        if (!ntag_expect_nak(&s, bad, 5, 0x0, "PWD_AUTH wrong", why, wn)) return false;
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
        uint8_t good[5] = { 0x1B, pwd[0], pwd[1], pwd[2], pwd[3] };
        st = tcv(&s, good, 5, rx, 2, &rl, &nib);
        STEP(st == RF_OK, "PWD_AUTH: %s", rf_status_str(st));
        DATA(rl == 2 && rx[0] == pack[0] && rx[1] == pack[1], "PWD_AUTH: rl %zu", rl);
        if (!ntag_read_check(&s, &sh, 4, why, wn)) return false;
        if (!ntag_read_check(&s, &sh, (uint16_t)(cfg + 1u), why, wn)) return false;   /* PWD/PACK as 0 */
        for (int i = 0; i < 4; i++) d[i] = (uint8_t)rnd(rs);
        if (!ntag_write(&s, &sh, 5, d, why, wn)) return false;
        if (!ntag_read_check(&s, &sh, 5, why, wn)) return false;
    }
    /* READ_SIG (32 zero bytes) and READ_CNT (counter disabled: 0) */
    {
        uint8_t tx[2] = { 0x3C, 0x00 };
        st = tcv(&s, tx, 2, rx, 32, &rl, &nib);
        STEP(st == RF_OK && rl == 32, "READ_SIG %s", rf_status_str(st));
        for (int i = 0; i < 32; i++) DATA(rx[i] == 0, "READ_SIG data");
        uint8_t txc[2] = { 0x39, 0x02 };
        st = tcv(&s, txc, 2, rx, 3, &rl, &nib);
        STEP(st == RF_OK, "READ_CNT %s", rf_status_str(st));
        DATA(rl == 3 && rx[0] == 0 && rx[1] == 0 && rx[2] == 0, "READ_CNT data");
    }
    /* HLTA, REQA silent, WUPA: authentication was cleared */
    {
        st = iso14a_pcd_hlta(&s.p);
        STEP(st == RF_OK, "HLTA %s", rf_status_str(st));
        uint8_t atqa[2];
        st = iso14a_pcd_request(&s.p, false, atqa);
        STEP(st == RF_NORESP, "REQA after HLTA %s", rf_status_str(st));
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
        uint8_t tx4[2] = { 0x30, 4 };
        if (!ntag_expect_nak(&s, tx4, 2, 0x0, "READ 4 after re-select", why, wn)) return false;
        if (!ntag_activate(&s, uid7, true, why, wn)) return false;
        st = iso14a_pcd_hlta(&s.p);
        STEP(st == RF_OK, "HLTA 2 %s", rf_status_str(st));
    }
    /* the tag's memory equals the reader's shadow model */
    for (uint16_t pg = 0; pg < sh.np; pg++)
        DATA(memcmp(sh.pg[pg], t->pages[pg], 4) == 0, "memory mismatch page %u", pg);
    return true;
}

static void make_ntag(ntag21x_t *t, ntag21x_type_t type, uint32_t *s)
{
    uint8_t uid7[7];
    uid7[0] = 0x04;   /* NXP */
    for (int i = 1; i < 7; i++) uid7[i] = (uint8_t)rnd(s);
    if (uid7[3] == 0x88) uid7[3] = 0x89;
    ntag21x_init(t, type, uid7);
}

static void test_ntag(void)
{
    printf("NTAG213/215/216 sessions (GET_VERSION, READ, WRITE, FAST_READ 64 B, COMPAT_WRITE,\n"
           "  NAK fallback, PWD/PACK/AUTH0/PROT, PWD_AUTH, READ_SIG/CNT, HLTA/REQA/WUPA):\n");
    static const ntag21x_type_t types[3] = { NTAG213, NTAG215, NTAG216 };
    static ntag21x_t tags[1];
    for (int ti = 0; ti < 5; ti++) {   /* single tag: the skew tier is T1 */
        const tier_t *tr = &g_tiers[ti];
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        int pass = 0, total = 0;
        char first[320] = "";
        const int N = 100;   /* per type */
        for (int ty = 0; ty < 3; ty++) {
            for (int i = 0; i < N; i++) {
                uint32_t s = 0x5EED0000u + (uint32_t)(ti * 100000 + ty * 1000 + i);
                air14a_cfg_t c = tr->c;
                c.seed = rnd(&s);
                air14a_t a;
                air14a_init(&a, &c);
                make_ntag(&tags[0], types[ty], &s);
                iso14a_picc_cfg_t pc;
                ntag21x_picc_cfg(&tags[0], &pc);
                air14a_tag_t *tg = air14a_add_tag(&a, &pc, rand_ppm(&s, tr->ppm), rand_origin(&s));
                CHECK(tg != NULL);
                if (!tg) continue;
                char why[128] = "";
                bool ok = ntag_session(&a, &tags[0], &s, 0, why, sizeof why);
                total++;
                if (ok) pass++;
                else if (!first[0])
                    snprintf(first, sizeof first, "NTAG%d #%d: %s [last xfer dec %s tag %s nwords %u]",
                             (int)types[ty], i, why, rf_status_str(a.last.dec_status),
                             rf_status_str(a.last.tag_status[0]), a.last.nwords);
                stats_add(&acc, &a.st);
            }
        }
        printf("  [%s] %d/%d sessions pass%s%s\n", tr->name, pass, total,
               first[0] ? "; first failure: " : "", first);
        stats_print("    ", &acc);
        CHECK(acc.tag_rx_mismatch == 0 && acc.model_errors == 0 && acc.fdt_violations == 0 &&
              acc.iso_violations == 0);
        if (ti <= 2) {
            CHECK(pass == total);
            CHECK(stats_clean(&acc));
        } else if (ti == 3) {   /* 594-bit answers at 2 % drops: rx_decode limit */
            CHECK(pass * 100 >= total * 95);
        } else {
            CHECK(pass * 100 >= total * 70);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 3. multi-tag enumeration                                             */

typedef struct {
    uint8_t uid[10];
    uint8_t len;
} uidrec_t;

/* n distinct UIDs; mode 0: random lengths and random shared prefixes;
 * mode 1: one length, all equal except one random bit each (deepest
 * collisions); mode 2: like 0 but all 7-byte (CL1 CT collisions) */
static uint8_t rand_len(uint32_t *s)   /* 4, 7 or 10 */
{
    uint32_t r = urnd(s, 3);
    return r == 0 ? 4 : r == 1 ? 7 : 10;
}

static void make_uids(uint32_t *s, uidrec_t *u, int n, int mode)
{
    uint8_t base[10];
    const uint8_t blen = rand_len(s);
    rand_uid(s, base, 10);
    for (int i = 0; i < n; i++) {
        bool dup;
        do {
            const uint8_t len = mode == 1 ? blen : mode == 2 ? 7 : rand_len(s);
            u[i].len = len;
            if (mode == 1) {
                memcpy(u[i].uid, base, len);
                uint32_t b = urnd(s, 8u * len);
                u[i].uid[b >> 3] ^= (uint8_t)(1u << (b & 7u));
            } else {
                uint32_t pre = urnd(s, len);   /* shared prefix 0..len-1 bytes */
                memcpy(u[i].uid, base, pre);
                for (uint32_t k = pre; k < len; k++) u[i].uid[k] = (uint8_t)rnd(s);
                if (urnd(s, 4) == 0) {        /* or: differ in one bit only */
                    memcpy(u[i].uid, base, len);
                    uint32_t b = urnd(s, 8u * len);
                    u[i].uid[b >> 3] ^= (uint8_t)(1u << (b & 7u));
                }
            }
            dup = u[i].uid[len - 4u] == 0x88u;
            for (int j = 0; j < i && !dup; j++)
                dup = u[j].len == len && memcmp(u[j].uid, u[i].uid, len) == 0;
        } while (dup);
    }
}

/* REQA-activate + HLTA until silence. Returns true when every UID was found
 * (a UID found twice is an error unless a failed exchange preceded it: then
 * the tag may have missed its HLTA). *errors = failed exchanges. After an
 * error one extra REQA is spent: tags left in READY/ACTIVE treat the first
 * REQA as an error and fall back to IDLE silently (ISO/IEC 14443-3). */
static bool enumerate(air14a_t *a, const uidrec_t *u, int n, int *errors, char *why, size_t wn)
{
    iso14a_pcd_t p = pcd_of(a);
    bool found[AIR14A_MAX_TAGS] = { false };
    int nfound = 0;
    bool retry = false;
    *errors = 0;
    for (int it = 0; it < 8 * n + 16; it++) {
        iso14a_card_t card;
        uint8_t atqa[2];
        rf_status_t st = iso14a_pcd_request(&p, false, atqa);
        if (st == RF_NORESP) {
            if (retry) { retry = false; continue; }
            break;   /* nobody left in IDLE */
        }
        if (st == RF_OK || st == RF_COLLISION)
            st = iso14a_pcd_select(&p, &card);
        if (st != RF_OK) {
            ++*errors;
            retry = true;
            if (!why[0]) snprintf(why, wn, "activate #%d: %s", it, rf_status_str(st));
            continue;
        }
        retry = false;
        int idx = -1;
        for (int k = 0; k < n; k++)
            if (u[k].len == card.uid_len && memcmp(u[k].uid, card.uid, card.uid_len) == 0)
                idx = k;
        if (idx < 0) { g_silent++; snprintf(why, wn, "unknown UID selected"); return false; }
        if (found[idx]) {
            if (*errors == 0) { g_silent++; snprintf(why, wn, "UID found twice"); return false; }
        } else {
            found[idx] = true;
            nfound++;
        }
        st = iso14a_pcd_hlta(&p);
        if (st != RF_OK) {
            ++*errors;
            retry = true;
            if (!why[0]) snprintf(why, wn, "HLTA: %s", rf_status_str(st));
        }
    }
    if (nfound != n && !why[0]) snprintf(why, wn, "found %d of %d", nfound, n);
    return nfound == n;
}

static void test_multi(void)
{
    printf("multi-tag enumeration (REQA + anticollision/SELECT + HLTA until silence, retry after\n"
           "  errors; 2..8 tags, random / shared-prefix / 1-bit-apart UIDs, mixed 4/7/10 bytes):\n");
    static const int order[5] = { 0, 1, 5, 2, 3 };
    for (int oi = 0; oi < 5; oi++) {
        const int ti = order[oi];
        const tier_t *tr = &g_tiers[ti];
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        int pass = 0, clean = 0, total = 0, sel_total = 0;
        char first[320] = "";
        for (int n = 2; n <= 8; n++) {
            for (int mode = 0; mode < 3; mode++) {
                for (int i = 0; i < 40; i++) {
                    uint32_t s = 0xC0110000u + (uint32_t)(ti * 1000000 + n * 10000 + mode * 1000 + i);
                    air14a_cfg_t c = tr->c;
                    c.seed = rnd(&s);
                    air14a_t a;
                    air14a_init(&a, &c);
                    uidrec_t u[AIR14A_MAX_TAGS];
                    make_uids(&s, u, n, mode);
                    for (int k = 0; k < n; k++) {
                        iso14a_picc_cfg_t pc;
                        plain_cfg(&pc, u[k].uid, u[k].len, (uint8_t)(rnd(&s) & 0xFBu));
                        air14a_tag_t *tg = air14a_add_tag(&a, &pc, rand_ppm(&s, tr->ppm), rand_origin(&s));
                        CHECK(tg != NULL);
                        if (tg) tg->skew_nfc = rand_skew(&s, tr->skew);
                    }
                    char why[128] = "";
                    int errors = 0;
                    bool ok = enumerate(&a, u, n, &errors, why, sizeof why);
                    total++;
                    sel_total += n;
                    if (ok) pass++;
                    if (ok && errors == 0) clean++;
                    if ((!ok || errors) && !first[0])
                        snprintf(first, sizeof first, "n %d mode %d #%d: %s", n, mode, i, why);
                    stats_add(&acc, &a.st);
                }
            }
        }
        printf("  [%s] %d/%d populations fully enumerated (%d without any error), %d tags\n",
               tr->name, pass, total, clean, sel_total);
        if (first[0]) printf("    first error: %s\n", first);
        stats_print("    ", &acc);
        CHECK(acc.tag_rx_mismatch == 0 && acc.model_errors == 0 && acc.fdt_violations == 0 &&
              acc.iso_violations == 0);
        if (ti <= 1 || ti == 5) {   /* inside ISO timing + decoder tolerances */
            CHECK(clean == total);
            CHECK(stats_clean(&acc));
        } else {
            /* T2: pause jitter +-38 ticks puts PICCs up to ~16/fc apart (3x
             * the ISO FDT accuracy); T3: edge jitter +-4/fc on top of the
             * PICC skew. Collisions may be found late -> detected errors,
             * the reader retries. */
            CHECK(pass * 100 >= total * 99);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 4. timing details                                                    */

static void test_timing(void)
{
    printf("timing:\n");
    char why[160];
    /* 4a: time base just before the 2^32 wrap, every tag, every tier T1 */
    {
        int pass = 0;
        for (int i = 0; i < 50; i++) {
            uint32_t s = 0xAB000u + (uint32_t)i;
            air14a_cfg_t c = g_tiers[1].c;
            c.seed = rnd(&s);
            air14a_t a;
            air14a_init(&a, &c);
            static ntag21x_t t;
            make_ntag(&t, NTAG215, &s);
            iso14a_picc_cfg_t pc;
            ntag21x_picc_cfg(&t, &pc);
            /* wrap inside the first few frames */
            air14a_add_tag(&a, &pc, rand_ppm(&s, 300), 0xFFFFFFFFu - urnd(&s, 40000u));
            why[0] = 0;
            if (ntag_session(&a, &t, &s, 0, why, sizeof why) && stats_clean(&a.st)) pass++;
            else printf("    wrap #%d: %s\n", i, why);
        }
        printf("  time base crossing 2^32 during the session: %d/50 pass\n", pass);
        CHECK(pass == 50);
    }
    /* 4b: non-fixed answers later than n = 9 (slow personality): FDT stays
     * on the 128/fc grid, the PCD needs wait_nfc to catch them. proc_nfc is
     * wall time here (a test of rf_tag14a_answer_tick's n choice, ratio-
     * independent); the firmware's own cost per ratio is 4c2. */
    {
        static const uint32_t procs[] = { 0, 300, 1000, 3000 };
        for (unsigned pi = 0; pi < sizeof procs / sizeof procs[0]; pi++) {
            for (int wmode = 0; wmode < 2; wmode++) {
                int pass = 0;
                air14a_stats_t acc;
                memset(&acc, 0, sizeof acc);
                for (int i = 0; i < 20; i++) {
                    uint32_t s = 0xFD7000u + (uint32_t)(pi * 100 + (unsigned)i);
                    air14a_cfg_t c = g_tiers[1].c;
                    c.seed = rnd(&s);
                    air14a_t a;
                    air14a_init(&a, &c);
                    static ntag21x_t t;
                    make_ntag(&t, NTAG213, &s);
                    iso14a_picc_cfg_t pc;
                    ntag21x_picc_cfg(&t, &pc);
                    air14a_tag_t *tg = air14a_add_tag(&a, &pc, rand_ppm(&s, 300), rnd(&s));
                    tg->proc_nfc = procs[pi];
                    uint32_t wait = wmode ? procs[pi] + 256u : 0u;
                    why[0] = 0;
                    if (ntag_session(&a, &t, &s, wait, why, sizeof why)) pass++;
                    stats_add(&acc, &a.st);
                }
                printf("  personality processing %4u/fc, PCD wait_nfc %4u: %2d/20 sessions pass, max n %u, "
                       "FDT violations %u (max |err| %.2f/fc)\n",
                       procs[pi], wmode ? procs[pi] + 256u : 0u, pass, acc.n_max, acc.fdt_violations, acc.fdt_max_err);
                CHECK(acc.fdt_violations == 0 && acc.late == 0);
                if (wmode == 1 || procs[pi] == 0)
                    CHECK(pass == 20);
            }
        }
    }
    /* 4c: variable personality processing time (600..1100/fc): the engine's
     * rf_tag14a_answer_tick() moves answers to n = 9..11 at ratio 25. The
     * minimum lead RF_TAG_TX_MIN_AHEAD_CYC (rf_tag_engine.h) is CPU work in
     * clk_sys, so its tick value grows at ratio 10 (678 ticks = 136/fc vs
     * 272 = 54/fc): the slowest answers may move up to extra_slots more
     * slots (0 at ratio 25, 1 at ratio 10). */
    {
        int pass0 = 0, pass1 = 0;
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        for (int i = 0; i < 30; i++) {
            for (int w = 0; w < 2; w++) {
                uint32_t s = 0x1A7E00u + (uint32_t)i;
                air14a_cfg_t c = g_tiers[1].c;
                c.seed = rnd(&s);
                c.proc_rand_nfc = 500;
                air14a_t a;
                air14a_init(&a, &c);
                static ntag21x_t t;
                make_ntag(&t, NTAG216, &s);
                iso14a_picc_cfg_t pc;
                ntag21x_picc_cfg(&t, &pc);
                air14a_tag_t *tg = air14a_add_tag(&a, &pc, rand_ppm(&s, 300), rnd(&s));
                tg->proc_nfc = 600;
                why[0] = 0;
                bool ok = ntag_session(&a, &t, &s, w ? 2u * 128u : 0u, why, sizeof why);
                CHECK(a.st.fdt_violations == 0 && a.st.late == 0);
                if (ok) { if (w) pass1++; else pass0++; }
                if (w) stats_add(&acc, &a.st);
            }
        }
        printf("  personality processing 600..1100/fc -> answers at n = 9/10/11/12+: %u/%u/%u/%u;\n"
               "    sessions pass with PCD wait_nfc 0: %d/30, wait_nfc 256: %d/30\n",
               acc.n_extra[0], acc.n_extra[1], acc.n_extra[2], acc.n_extra[3], pass0, pass1);
        const uint32_t lead25 = (RF_TAG_TX_MIN_AHEAD_CYC + 4u) / 5u;   /* ticks at ratio 25 */
        const uint32_t extra_slots =
            (RF_TAG_TX_MIN_AHEAD_TICKS - lead25 + 128u * RF_TAG_TICKS_PER_FC - 1u) /
            (128u * RF_TAG_TICKS_PER_FC);
        CHECK(acc.n_extra[1] > 0 && acc.n_extra[2] > 0);
        CHECK(extra_slots == (RF_SYS_PER_FC == 25 ? 0u : 1u));
        CHECK(extra_slots == 0u ? acc.n_extra[3] == 0 : acc.n_max <= 11u + extra_slots);
        CHECK(pass1 == 30);
    }
    /* 4c2: the firmware's NTAG READ cost at the build's ratio, against the
     * demo reader's real NTAG_ANSWER_WAIT_NFC (src/app/demo14a_cfg.h, the
     * value demo14a.c uses: 4096/fc = n <= 41 at both ratios). CPU work is
     * constant in clk_sys, so the answer moves 2.5x later in 1/fc at
     * 135.6 MHz. Costs (M0+ cycle model of the real ELF, clk-ratio audit:
     * on_frame runs from flash, XIP misses cheaper at boot2 CLKDIV 2):
     * 26.8k clk_sys at ratio 25 (n = 11); at ratio 10 22.1k (n = 20..21),
     * the cost BEFORE the streaming decoder, kept on purpose as the worst
     * case: as built the 10x READ lands at n = 17 (check_budget.py,
     * docs/clk-ratio-design.md §6), and a reader that only catches the
     * as-built n is one decoder regression away from missing it. The
     * former 1280/fc (n <= 19) misses the 22.1k READ: the sessions below
     * listen exactly NTAG_ANSWER_WAIT_NFC, so a too-short demo wait fails
     * them, and the static assert fails the build first. */
    {
#define T4C2_READ_CYC (RF_SYS_PER_FC == 25 ? 26800u : 22100u)
        _Static_assert(9u + NTAG_ANSWER_WAIT_NFC / 128u >=
                           9u + (RF_NFC_CEIL_OF_CYC(T4C2_READ_CYC) + 127u) / 128u,
                       "demo reader NTAG_ANSWER_WAIT_NFC misses the emulator's READ at this RF_SYS_PER_FC");
        const uint32_t read_cyc = T4C2_READ_CYC;
        const uint32_t proc = RF_NFC_CEIL_OF_CYC(read_cyc);
        int pass = 0;
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        for (int i = 0; i < 20; i++) {
            uint32_t s = 0xC7C700u + (uint32_t)i;
            air14a_cfg_t c = g_tiers[1].c;
            c.seed = rnd(&s);
            air14a_t a;
            air14a_init(&a, &c);
            static ntag21x_t t;
            make_ntag(&t, NTAG215, &s);
            iso14a_picc_cfg_t pc;
            ntag21x_picc_cfg(&t, &pc);
            air14a_tag_t *tg = air14a_add_tag(&a, &pc, rand_ppm(&s, 300), rnd(&s));
            tg->proc_nfc = proc;
            why[0] = 0;
            if (ntag_session(&a, &t, &s, NTAG_ANSWER_WAIT_NFC, why, sizeof why)) pass++;
            stats_add(&acc, &a.st);
        }
        const uint32_t n_need = acc.n_max;   /* the latest answer's FDT n */
        printf("  firmware NTAG READ cost at ratio %u: %u clk_sys = %u/fc -> max n %u; %d/20 sessions pass "
               "with the demo reader's NTAG_ANSWER_WAIT_NFC %u/fc (n <= %u)\n",
               (unsigned)RF_SYS_PER_FC, read_cyc, proc, n_need, pass, (unsigned)NTAG_ANSWER_WAIT_NFC,
               9u + NTAG_ANSWER_WAIT_NFC / 128u);
        CHECK(pass == 20 && acc.fdt_violations == 0 && acc.late == 0 && acc.iso_violations == 0);
        /* the cost moved the answer past n = 9, by about proc - 850/fc (the
         * n = 9 slack after silence) */
        CHECK(n_need > 9u && n_need <= 9u + (proc + 127u) / 128u);
        CHECK(n_need <= 9u + NTAG_ANSWER_WAIT_NFC / 128u);
#undef T4C2_READ_CYC
    }
    /* 4c3: fixed-n answers (ATQA, anticollision, SAK) must be ready by n = 9
     * whatever the ratio: their CPU cost is clk_sys, the window 1/fc. The
     * clk-ratio design target (silence -> TX ~1k clk, AIR14A_FIXED_N_CYC)
     * activates at both ratios; the pre-clk batch decode (SELECT ~15.1k clk,
     * m0sim) fits at 339 MHz but is LATE at 135.6 MHz: the model must see
     * that (no activation, answers counted late, never sent off-slot). */
    {
        static const uint32_t costs[] = { AIR14A_FIXED_N_CYC, 15100u };
        for (unsigned ci = 0; ci < 2; ci++) {
            int act = 0;
            uint32_t late = 0, viol = 0;
            for (int i = 0; i < 10; i++) {
                uint32_t s = 0xF1C5u + 100u * ci + (uint32_t)i;
                air14a_cfg_t c = cfg_clean();
                c.seed = rnd(&s);
                c.fixed_cyc = costs[ci];
                air14a_t a;
                air14a_init(&a, &c);
                uint8_t uid[7];
                rand_uid(&s, uid, 7);
                iso14a_picc_cfg_t pc;
                plain_cfg(&pc, uid, 7, 0x20);
                air14a_add_tag(&a, &pc, rand_ppm(&s, 300), rnd(&s));
                iso14a_pcd_t p = pcd_of(&a);
                iso14a_card_t card;
                if (iso14a_pcd_activate(&p, false, &card) == RF_OK && card.uid_len == 7 &&
                    memcmp(card.uid, uid, 7) == 0)
                    act++;
                late += a.st.late;
                viol += a.st.fdt_violations;
            }
            /* n = 9 budget from silence detection, 1/fc: last pause end (32/fc
             * after its start) + FDT(9, last bit 0) - 288/fc silence - push
             * latency - 4 us minimum ahead - TX lead, - 8/fc margin */
            const uint32_t budget = 32u + 1172u - RF_TAG14A_EOF_SILENCE_NFC -
                                    (RF_TAG_PUSH_LATENCY_TICKS + RF_TAG_TX_MIN_AHEAD_TICKS +
                                     RF_TAG_TX_LEAD_TICKS + RF_TAG_TICKS_PER_FC - 1u) / RF_TAG_TICKS_PER_FC -
                                    8u;
            const bool fits = RF_NFC_CEIL_OF_CYC(costs[ci]) <= budget;
            printf("  fixed-n cost %5u clk_sys (%4u/fc at ratio %u): %d/10 activations, %u late answers\n",
                   costs[ci], RF_NFC_CEIL_OF_CYC(costs[ci]), (unsigned)RF_SYS_PER_FC, act, late);
            CHECK(viol == 0);
            CHECK(fits == (ci == 0 || RF_SYS_PER_FC == 25));   /* the premise above */
            if (fits) {
                CHECK(act == 10 && late == 0);
            } else {
                CHECK(act == 0 && late > 0);
            }
        }
    }
    /* 4d: idle reset (300 ms without a frame) wakes a halted tag; field reset;
     * absent tag */
    {
        uint32_t s = 0x1D1Eu;
        air14a_cfg_t c = cfg_clean();
        c.seed = 99;
        air14a_t a;
        air14a_init(&a, &c);
        uint8_t uid[4] = { 0x12, 0x34, 0x56, 0x78 };
        iso14a_picc_cfg_t pc;
        plain_cfg(&pc, uid, 4, 0x08);
        air14a_add_tag(&a, &pc, rand_ppm(&s, 300), rnd(&s));
        iso14a_pcd_t p = pcd_of(&a);
        iso14a_card_t card;
        uint8_t atqa[2];
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK);
        CHECK(iso14a_pcd_hlta(&p) == RF_OK);
        CHECK(iso14a_pcd_request(&p, false, atqa) == RF_NORESP);
        air14a_idle(&a, AIR14A_IDLE_RESET_NFC / 2u);
        CHECK(iso14a_pcd_request(&p, false, atqa) == RF_NORESP);   /* 150 ms: still halted */
        air14a_idle(&a, AIR14A_IDLE_RESET_NFC + 1000u);
        CHECK(a.tags[0].picc.state == ISO14A_PICC_IDLE);
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK && card.uid_len == 4);
        CHECK(iso14a_pcd_hlta(&p) == RF_OK);
        air14a_field_reset(&a);
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK);
        a.tags[0].present = false;
        CHECK(iso14a_pcd_request(&p, true, atqa) == RF_NORESP);
        CHECK(stats_clean(&a.st));
        printf("  idle reset / field reset / absent tag: ok\n");
    }
    /* 4e: a huge wait_nfc: the window is capped to the 50 ms engine bound */
    {
        uint32_t s = 0xB16u;
        air14a_cfg_t c = g_tiers[1].c;
        c.seed = 7;
        air14a_t a;
        air14a_init(&a, &c);
        static ntag21x_t t;
        make_ntag(&t, NTAG213, &s);
        iso14a_picc_cfg_t pc;
        ntag21x_picc_cfg(&t, &pc);
        air14a_add_tag(&a, &pc, 100, rnd(&s));
        why[0] = 0;
        bool ok = ntag_session(&a, &t, &s, 2000000u, why, sizeof why);
        printf("  PCD wait_nfc 2e6 (window capped at 678000/fc): session %s %s\n", ok ? "ok" : "FAILED", why);
        CHECK(ok && stats_clean(&a.st));
    }
}

/* ------------------------------------------------------------------ */
/* 4f. FDT vs PCD pause width (measured pause ends)                     */
/* ISO/IEC 14443-3 counts the FDT from the END of the PCD's last pause and
 * ISO/IEC 14443-2 allows pause widths t1 = 28..40.5/fc; the PICC FDT
 * tolerance is 0..+0.4 us (~0..+5.42/fc), early is never allowed. The tag
 * measures each pause end (rf_tag_rx_pause_end, rf_tag_pw_* in
 * rf_tag_engine.h) and times the answer from the measured end E of the
 * last pause: E = floor(rise + lat), lat in [LAT_MIN, LAT_MAX] =
 * [RF_TAG_PAUSE_END_LAT_MIN_CYC, _MAX_CYC] / RF_SYS_PER_TAG_TICK ticks (a
 * CPU latency in clk_sys: 1.2..2.8 ticks at ratio 25, 3..7 ticks at ratio
 * 10), minus CAL = RF_TAG_PAUSE_END_CAL_TICKS, so on an ideal channel (no
 * jitter, drift, skew) the exact quantisation bound is
 *     FDT error in ((LAT_MIN - 1 - CAL) / 5, (LAT_MAX - CAL) / 5] /fc
 *     = (0.04, 0.56] /fc at ratio 25 (CAL 0)
 * for EVERY width; asserted per answer for t1 = 28..41/fc and 40.5, also
 * with +-300 ppm drift (+ drift over the FDT). Ratio-aware bounds: never
 * early, and the real start (+ the modelled TX-enable latency) inside the
 * ISO +0.4 us tolerance at the build's ratio. Then the fallbacks with
 * failing probes: borrowed widths stay inside their documented window and
 * never early; late splits (plausible stale ends before a re-report) are
 * voided by the tracker; with no measurement at all the nominal RF_TAG14A_PAUSE_NFC
 * applies (early by t1 - 32/fc for t1 > 32: the counted last resort). */

typedef struct {
    air14a_t *a;
    uint32_t answers, kinds[3];
    double   min_err[3], max_err[3];   /* per RF_TAG_PW_* kind */
} fdtw_t;

static rf_status_t fdtw_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    fdtw_t *w = ctx;
    rf_status_t st = air14a_xfer(w->a, tx, rx);
    for (uint32_t k = 0; k < w->a->ntags; k++) {
        if (w->a->last.tag_n[k] == 0)
            continue;   /* no answer from this tag in this transfer */
        const double e = w->a->last.fdt_err[k];
        const uint32_t kd = w->a->last.pw_kind[k] < 3u ? w->a->last.pw_kind[k] : 2u;
        if (w->kinds[kd] == 0) {
            w->min_err[kd] = w->max_err[kd] = e;
        }
        w->answers++;
        w->kinds[kd]++;
        if (e < w->min_err[kd]) w->min_err[kd] = e;
        if (e > w->max_err[kd]) w->max_err[kd] = e;
    }
    return st;
}

/* 6 activations (4/7/10-byte UIDs: ATQA, anticollision, SAK answers) of a
 * plain tag on cfg c; returns the number that succeeded */
static int fdtw_run(const air14a_cfg_t *c, int32_t ppm, fdtw_t *w, air14a_t *a, uint32_t *s)
{
    air14a_init(a, c);
    memset(w, 0, sizeof *w);
    w->a = a;
    iso14a_pcd_t p = { fdtw_xfer, w };
    int act = 0;
    for (int i = 0; i < 6; i++) {
        static const uint8_t lens[3] = { 4, 7, 10 };
        const uint8_t len = lens[i % 3];
        uint8_t uid[10];
        rand_uid(s, uid, len);
        iso14a_picc_cfg_t pc;
        plain_cfg(&pc, uid, len, 0x20);
        a->ntags = 0;
        air14a_add_tag(a, &pc, ppm, rnd(s));
        iso14a_card_t card;
        if (iso14a_pcd_activate(&p, true, &card) == RF_OK && card.uid_len == len &&
            memcmp(card.uid, uid, len) == 0)
            act++;
    }
    return act;
}

static void test_pause_width(void)
{
    const double tol_late = AIR14A_ISO_FDT_TOL_NFC;   /* 5.424/fc */
    const double tpf = (double)RF_TAG_TICKS_PER_FC;   /* ticks per 1/fc (5, both ratios) */
    const double cal = (double)(RF_TAG_PAUSE_END_CAL_TICKS);
    const double lat_min = AIR14A_END_LAT_MIN_TICKS - cal;   /* ticks (clk / RF_SYS_PER_TAG_TICK) */
    const double lat_max = AIR14A_END_LAT_MAX_TICKS - cal;
    const double q_lo = (lat_min - 1.0) / tpf, q_hi = lat_max / tpf;     /* 1/fc */
    /* TX-enable latency on top (excluded from fdt_err, in iso_err) */
    const double en_max = (double)AIR14A_TX_EN_LAT_MAX_CYC / (double)RF_SYS_PER_FC;
    printf("FDT error vs PCD pause width t1 (answers timed from the measured pause END; ISO t1\n"
           "  28..40.5/fc; PICC tolerance 0..+%.2f/fc; ratio %u: quantisation bound (%.2f, %.2f]/fc,\n"
           "  + TX enable <= %.2f/fc):\n",
           tol_late, (unsigned)RF_SYS_PER_FC, q_lo, q_hi, en_max);
    /* never early; at ratio 25 within 0.6/fc; at every ratio the computed
     * instant + TX enable leaves >= 2/fc of the ISO tolerance for the
     * comparator delay (T3) */
    CHECK(q_lo >= -1e-9);
    CHECK(RF_SYS_PER_FC != 25 || q_hi <= 0.6 + 1e-9);
    CHECK(q_hi + en_max <= tol_late - 2.0);
    static const double widths[] = { 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 40.5, 41 };
    const unsigned nw = sizeof widths / sizeof widths[0];
    double all_lo = 1e9, all_hi = -1e9;
    for (int drift = 0; drift < 2; drift++) {
        for (unsigned wi = 0; wi < nw; wi++) {
            const double t1 = widths[wi];
            uint32_t s = 0xF0D7u + wi + 100u * (unsigned)drift;
            air14a_cfg_t c = cfg_clean();   /* ideal comparators, no skew */
            c.pause_nfc = t1;
            c.seed = rnd(&s);
            const int32_t ppm = drift ? (wi & 1u ? 300 : -300) : 0;
            air14a_t a;
            fdtw_t w;
            const int act = fdtw_run(&c, ppm, &w, &a, &s);
            const double M = RF_TAG_PW_MEASURED;
            /* drift over the tag-timed FDT (n = 9: <= 1236/fc) */
            const double d = 1e-6 * fabs((double)ppm) * 1300.0;
            const double lo = w.min_err[(int)M], hi = w.max_err[(int)M];
            if (!drift) {
                if (lo < all_lo) all_lo = lo;
                if (hi > all_hi) all_hi = hi;
            }
            printf("  t1 %4.1f/fc%s: FDT error %+.3f..%+.3f/fc over %u answers (all measured: %s), "
                   "%d/6 activations\n",
                   t1, drift ? " +-300 ppm" : "          ", lo, hi, w.answers,
                   w.kinds[RF_TAG_PW_MEASURED] == w.answers ? "yes" : "NO", act);
            CHECK(w.answers >= 6u * 3u);
            CHECK(w.kinds[RF_TAG_PW_MEASURED] == w.answers);
            CHECK(lo > q_lo - d - 1e-9 && hi <= q_hi + d + 1e-9);
            CHECK(lo >= -d - 1e-9 && hi <= q_hi + d + 1e-9);   /* never early (ideal) */
            CHECK(a.st.iso_n == w.answers && a.st.iso_violations == 0);
            CHECK(a.st.iso_err_min >= -d - 1e-9 && a.st.iso_err_max <= q_hi + en_max + d + 1e-9);
            CHECK(a.st.fdt_violations == 0 && a.st.model_errors == 0 && act == 6);
        }
    }
    printf("  all widths, no drift: FDT error %+.3f..%+.3f/fc (bound (%.2f, %.2f])\n", all_lo, all_hi, q_lo, q_hi);

    /* invalid measurements: 40 % of the probes fail (half no measurement,
     * half an implausible end), 30 % split pauses -> borrowed widths */
    printf("  failing pause-end probes (40 %%, splits 30 %%): borrowed widths\n");
    const double hb = (3.0 + lat_max + (double)RF_TAG_PAUSE_BORROW_MARGIN_TICKS) / tpf;   /* lat_max - CAL */
    uint32_t borrowed = 0;
    for (unsigned wi = 0; wi < nw; wi++) {
        const double t1 = widths[wi];
        uint32_t s = 0xFA11u + wi;
        air14a_cfg_t c = cfg_clean();
        c.pause_nfc = t1;
        c.end_fail_pm = 400;
        c.split_pm = 300;
        c.seed = rnd(&s);
        air14a_t a;
        fdtw_t w;
        int act = 0;
        uint32_t ans = 0, kb = 0, km = 0, kn = 0;
        double blo = 1e9, bhi = -1e9, mlo = 1e9, mhi = -1e9;
        for (int rep = 0; rep < 4; rep++) {
            act += fdtw_run(&c, 0, &w, &a, &s);
            c.seed = rnd(&s);
            ans += w.answers;
            km += w.kinds[RF_TAG_PW_MEASURED];
            kb += w.kinds[RF_TAG_PW_BORROWED];
            kn += w.kinds[RF_TAG_PW_NOMINAL];
            if (w.kinds[RF_TAG_PW_BORROWED]) {
                if (w.min_err[RF_TAG_PW_BORROWED] < blo) blo = w.min_err[RF_TAG_PW_BORROWED];
                if (w.max_err[RF_TAG_PW_BORROWED] > bhi) bhi = w.max_err[RF_TAG_PW_BORROWED];
            }
            if (w.kinds[RF_TAG_PW_MEASURED]) {
                if (w.min_err[RF_TAG_PW_MEASURED] < mlo) mlo = w.min_err[RF_TAG_PW_MEASURED];
                if (w.max_err[RF_TAG_PW_MEASURED] > mhi) mhi = w.max_err[RF_TAG_PW_MEASURED];
            }
            CHECK(a.st.fdt_violations == 0 && a.st.model_errors == 0);
            CHECK(a.st.pw_borrowed == w.kinds[RF_TAG_PW_BORROWED] &&
                  a.st.pw_nominal == w.kinds[RF_TAG_PW_NOMINAL]);
        }
        borrowed += kb;
        printf("    t1 %4.1f/fc: %3u answers: measured %3u (%+.3f..%+.3f), borrowed %2u (%+.3f..%+.3f, "
               "window [0, %.2f]), nominal %u; %d/24 activations\n",
               t1, ans, km, km ? mlo : 0.0, km ? mhi : 0.0, kb, kb ? blo : 0.0, kb ? bhi : 0.0, hb, kn,
               act);
        if (km) CHECK(mlo > q_lo - 1e-9 && mhi <= q_hi + 1e-9);
        if (kb) CHECK(blo >= 0.0 && bhi <= hb + 1e-9);
        CHECK(km + kb + kn == ans && ans > 0);
    }
    CHECK(borrowed > 0);

    /* late splits: the spike sits near the END of the pause (re-report
     * 100..140 ticks after the first), so a stale end delivered by the
     * first report (E 4 ticks before the re-report, 19.2..27.2/fc) is
     * plausible; with 30 % failing probes the re-report often measures
     * nothing. The tracker must void the stale end (rf_tag_pw_pause): every
     * answer stays measured-exact or borrowed-late, never early. Fails on a
     * tracker that keeps the stale end. t1 >= 32/fc: the resumed low must
     * be >= 16 ticks for the meter to re-report. */
    printf("  late splits (spike near the pause end, 50 %%; failing probes 30 %%): stale ends voided\n");
    uint32_t stale_pl = 0;
    for (unsigned wi = 4; wi < nw; wi++) {
        const double t1 = widths[wi];
        uint32_t s = 0x5A1Eu + wi;
        air14a_cfg_t c = cfg_clean();
        c.pause_nfc = t1;
        c.end_fail_pm = 300;
        c.split_pm = 500;
        c.split_late = 80u;
        c.seed = rnd(&s);
        air14a_t a;
        fdtw_t w;
        int act = 0;
        uint32_t ans = 0, kb = 0, km = 0, kn = 0, sp = 0;
        double blo = 1e9, bhi = -1e9, mlo = 1e9, mhi = -1e9;
        for (int rep = 0; rep < 4; rep++) {
            act += fdtw_run(&c, 0, &w, &a, &s);
            c.seed = rnd(&s);
            ans += w.answers;
            km += w.kinds[RF_TAG_PW_MEASURED];
            kb += w.kinds[RF_TAG_PW_BORROWED];
            kn += w.kinds[RF_TAG_PW_NOMINAL];
            sp += a.st.stale_plausible;
            if (w.kinds[RF_TAG_PW_BORROWED]) {
                if (w.min_err[RF_TAG_PW_BORROWED] < blo) blo = w.min_err[RF_TAG_PW_BORROWED];
                if (w.max_err[RF_TAG_PW_BORROWED] > bhi) bhi = w.max_err[RF_TAG_PW_BORROWED];
            }
            if (w.kinds[RF_TAG_PW_MEASURED]) {
                if (w.min_err[RF_TAG_PW_MEASURED] < mlo) mlo = w.min_err[RF_TAG_PW_MEASURED];
                if (w.max_err[RF_TAG_PW_MEASURED] > mhi) mhi = w.max_err[RF_TAG_PW_MEASURED];
            }
            CHECK(a.st.fdt_violations == 0 && a.st.model_errors == 0);
        }
        stale_pl += sp;
        printf("    t1 %4.1f/fc: %3u answers: measured %3u (%+.3f..%+.3f), borrowed %2u (%+.3f..%+.3f), "
               "nominal %u; plausible stale ends %u; %d/24 activations\n",
               t1, ans, km, km ? mlo : 0.0, km ? mhi : 0.0, kb, kb ? blo : 0.0, kb ? bhi : 0.0, kn, sp,
               act);
        if (km) CHECK(mlo > q_lo - 1e-9 && mhi <= q_hi + 1e-9);
        if (kb) CHECK(blo >= 0.0 && bhi <= hb + 1e-9);
        CHECK(km + kb + kn == ans && ans > 0);
    }
    CHECK(stale_pl > 20u);   /* the scenario really offers plausible stale ends */

    /* no measurement at all: the nominal fallback, error = 32 - t1 plus the
     * start-timestamp rounding (-2..+1 ticks) */
    printf("  every pause-end probe fails: nominal RF_TAG14A_PAUSE_NFC = %u/fc (counted)\n",
           (unsigned)RF_TAG14A_PAUSE_NFC);
    for (unsigned wi = 0; wi < nw; wi += 2) {
        const double t1 = widths[wi];
        uint32_t s = 0x0A11u + wi;
        air14a_cfg_t c = cfg_clean();
        c.pause_nfc = t1;
        c.end_fail_pm = 1000;
        c.seed = rnd(&s);
        air14a_t a;
        fdtw_t w;
        const int act = fdtw_run(&c, 0, &w, &a, &s);
        const double pred = (double)RF_TAG14A_PAUSE_NFC - t1;
        const double lo = w.min_err[RF_TAG_PW_NOMINAL], hi = w.max_err[RF_TAG_PW_NOMINAL];
        printf("    t1 %4.1f/fc: %u answers, all nominal: %s, FDT error %+.2f..%+.2f/fc (32 - t1 = %+.1f)%s\n",
               t1, w.answers, w.kinds[RF_TAG_PW_NOMINAL] == w.answers ? "yes" : "NO", lo, hi, pred,
               pred < 0.0 ? " early" : "");
        CHECK(w.answers > 0 && w.kinds[RF_TAG_PW_NOMINAL] == w.answers);
        CHECK(a.st.pw_nominal == w.answers);
        CHECK(lo >= pred - 2.0 / tpf - 1e-9 && hi <= pred + 1.0 / tpf + 1e-9);
        CHECK(a.st.fdt_violations == 0 && act == 6);
    }
}

/* ------------------------------------------------------------------ */
/* 5. outside the tolerances: failures must be loud, never silent       */

static void test_beyond(void)
{
    printf("beyond the tolerances (failures must be detected, not silent):\n");
    /* tag-RX pause jitter far above tol/2: tag decode errors, the PICC drops
     * the frame; the reader sees NORESP. Report how often a corrupted frame
     * still decoded as OK (Miller-valid but wrong: caught by parity/CRC/BCC
     * in the PICC). */
    static const uint32_t jit[] = { 60, 100 };
    for (unsigned j = 0; j < 2; j++) {
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        int pass = 0, wrong = 0;
        for (int i = 0; i < 100; i++) {
            uint32_t s = 0xBE0000u + j * 1000u + (uint32_t)i;
            air14a_cfg_t c = cfg_clean();
            c.pause_jitter = jit[j];
            c.seed = rnd(&s);
            air14a_t a;
            air14a_init(&a, &c);
            uint8_t uid[7];
            rand_uid(&s, uid, 7);
            iso14a_picc_cfg_t pc;
            plain_cfg(&pc, uid, 7, 0x20);
            air14a_add_tag(&a, &pc, 0, rnd(&s));
            iso14a_pcd_t p = pcd_of(&a);
            iso14a_card_t card;
            rf_status_t st = iso14a_pcd_activate(&p, false, &card);
            if (st == RF_OK) {
                if (card.uid_len == 7 && memcmp(card.uid, uid, 7) == 0) pass++;
                else wrong++;
            }
            stats_add(&acc, &a.st);
        }
        printf("  pause jitter +-%u ticks: %d/100 activations, %d wrong UIDs; tag frames %u, decode errors %u, "
               "Miller-valid but wrong %u\n",
               jit[j], pass, wrong, acc.tag_frames, acc.tag_rx_err, acc.tag_rx_mismatch);
        CHECK(wrong == 0);
        CHECK(acc.tag_rx_err > 0);
    }
    /* carrier-rate chatter doubles the edge count: the 4096-word reader
     * buffer overflows on the largest answers */
    {
        uint32_t s = 0xC4A7u;
        air14a_cfg_t c = cfg_clean();
        c.chatter = 1;
        c.seed = 5;
        air14a_t a;
        air14a_init(&a, &c);
        static ntag21x_t t;
        make_ntag(&t, NTAG215, &s);
        iso14a_picc_cfg_t pc;
        ntag21x_picc_cfg(&t, &pc);
        air14a_add_tag(&a, &pc, 0, 0);
        ses_t ss = { pcd_of(&a), 0 };
        uint8_t uid7[7] = { t.pages[0][0], t.pages[0][1], t.pages[0][2], t.pages[1][0],
                            t.pages[1][1], t.pages[1][2], t.pages[1][3] };
        char why[96];
        CHECK(ntag_activate(&ss, uid7, false, why, sizeof why));
        uint8_t rx[64], nib;
        size_t rl;
        uint8_t tx16[2] = { 0x30, 4 };
        rf_status_t st16 = tcv(&ss, tx16, 2, rx, 16, &rl, &nib);
        uint8_t tx64[3] = { 0x3A, 4, 19 };
        rf_status_t st64 = tcv(&ss, tx64, 3, rx, 64, &rl, &nib);
        printf("  chatter 1 (2 edges per subcarrier period): READ 16 B %s, FAST_READ 64 B %s (%u words)\n",
               rf_status_str(st16), rf_status_str(st64), a.last.nwords);
        CHECK(st16 == RF_OK);
        CHECK(st64 == RF_OK || st64 == RF_OVERFLOW);
        CHECK(a.st.rx_mismatch == 0);
    }
}

int main(void)
{
    printf("test_air14a:\n");
    tiers_init();
    test_single_activation();
    test_ntag();
    test_multi();
    test_timing();
    test_pause_width();
    test_beyond();
    printf("silent failures (wrong data accepted as OK) over all tiers: %d\n", g_silent);
    CHECK(g_silent == 0);
    printf("test_air14a: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
