// SPDX-License-Identifier: MIT
/* Host tests for src/proto/iso14a_pcd.c (docs/m2a-design.md §7).
 *
 * The PCD runs against a LOGICAL air written here, independently of
 * iso14a_picc.c and of the codec in iso14a.c: own bit framing, parity,
 * CRC_A and an ISO/IEC 14443-3 PICC state model (IDLE/READY/ACTIVE/HALT,
 * cascade levels). Several simulated cards answer at once; their framed
 * answers are OR-combined and the first framed index where answering cards
 * differ is reported as the collision. Scripted transports cover the error
 * paths and the transceive cases. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"
#include "iso14a_pcd.h"

static int g_checks, g_fail;
#define CHECK(cond, ...) do { \
        g_checks++; \
        if (!(cond)) { \
            g_fail++; \
            printf("FAIL %s:%d: ", __FILE__, __LINE__); \
            printf(__VA_ARGS__); \
            printf("\n"); \
        } \
    } while (0)

/* ------------------------------------------------------------------ */
/* independent bit helpers                                             */

static uint32_t g_rng;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static unsigned getb(const uint8_t *b, size_t i) { return (b[i / 8] >> (i % 8)) & 1u; }
static void putb(uint8_t *b, size_t i, unsigned v)
{
    if (v)
        b[i / 8] |= (uint8_t)(1u << (i % 8));
    else
        b[i / 8] &= (uint8_t)~(1u << (i % 8));
}
static unsigned oddpar(uint8_t v)
{
    unsigned ones = 0;
    for (int i = 0; i < 8; i++)
        ones += (v >> i) & 1u;
    return (ones & 1u) ? 0u : 1u;
}
/* CRC_A: x^16 + x^12 + x^5 + 1, reflected (0x8408), preset 0x6363 */
static uint16_t crc_a(const uint8_t *d, size_t n)
{
    uint16_t c = 0x6363;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int k = 0; k < 8; k++)
            c = (c & 1u) ? (uint16_t)((c >> 1) ^ 0x8408u) : (uint16_t)(c >> 1);
    }
    return c;
}
static void add_crc(uint8_t *d, size_t n)
{
    uint16_t c = crc_a(d, n);
    d[n] = (uint8_t)c;
    d[n + 1] = (uint8_t)(c >> 8);
}
/* frame data bits [first, n), parity after each byte end over the whole
 * byte; out must be zeroed */
static size_t m_frame(const uint8_t *data, size_t first, size_t n, uint8_t *out)
{
    size_t o = 0;
    for (size_t b = first; b < n; b++) {
        putb(out, o++, getb(data, b));
        if (b % 8 == 7)
            putb(out, o++, oddpar(data[b / 8]));
    }
    return o;
}
/* framed PCD bits -> data; returns data bits, -1 on a parity error */
static long m_parse(const uint8_t *fb, size_t nf, uint8_t *d, size_t maxbytes)
{
    memset(d, 0, maxbytes);
    size_t nd = 0, i = 0;
    while (i < nf) {
        if (nd / 8 >= maxbytes)
            return -1;
        putb(d, nd, getb(fb, i));
        nd++;
        i++;
        if (nd % 8 == 0 && i < nf) {
            if (getb(fb, i) != oddpar(d[nd / 8 - 1]))
                return -1;
            i++;
        }
    }
    return (long)nd;
}

/* ------------------------------------------------------------------ */
/* logical air with simulated cards                                    */

enum { C_IDLE, C_READY, C_ACTIVE, C_HALT, C_OFF };
#define MAXC 8

typedef struct {
    uint8_t uid[10];
    int     uid_len;
    uint8_t atqa[2];
    uint8_t sak;              /* final SAK (cascade bit cleared by the card) */
    /* faults */
    uint8_t bcc_xor[3];
    bool    no_ct;            /* non-final CLn starts with 0x77 instead of CT */
    bool    bad_sak_crc;
    bool    sak_par_flip;
    bool    ac_par_flip;
    bool    atqa_par_flip;
    bool    hlta_nak;         /* answers HLTA with a 4-bit NAK */
    bool    cascade_final;    /* sets the cascade bit in the final SAK */
    int     atqa_delta, sak_delta; /* added to the framed answer length */
    /* state */
    int     st, lvl;
    bool    from_halt;
} mcard_t;

typedef struct {
    mcard_t c[MAXC];
    int     n;
    int     xfers, ac_frames, sel_frames;
    int     force_at;         /* xfer index to override, -1 none */
    rf_status_t force_st;
    int     bad_fdt, window_viol, bad_wait;
} air_t;

static int nlev(const mcard_t *c) { return c->uid_len == 4 ? 1 : (c->uid_len == 7 ? 2 : 3); }

static void card_cl(const mcard_t *c, int lvl, uint8_t cl[5])
{
    if (lvl < nlev(c) - 1) {
        cl[0] = c->no_ct ? 0x77 : 0x88;
        memcpy(cl + 1, c->uid + 3 * lvl, 3);
    } else {
        memcpy(cl, c->uid + 3 * lvl, 4);
    }
    cl[4] = (uint8_t)(cl[0] ^ cl[1] ^ cl[2] ^ cl[3] ^ c->bcc_xor[lvl]);
}

static void err_idle(mcard_t *c)
{
    if (c->st == C_READY || c->st == C_ACTIVE)
        c->st = c->from_halt ? C_HALT : C_IDLE;
}

/* one PCD frame into one card: returns true + framed answer if it answers */
static bool card_rx(mcard_t *c, const uint8_t *d, long nd, bool shortf, uint8_t *ans, size_t *an)
{
    memset(ans, 0, 16);
    *an = 0;
    if (c->st == C_OFF)
        return false;
    if (nd < 0) { /* transmission error */
        if (c->st == C_READY)
            err_idle(c);
        return false;
    }
    if (shortf) {
        bool reqa = d[0] == 0x26, wupa = d[0] == 0x52;
        if ((reqa && c->st == C_IDLE) || (wupa && (c->st == C_IDLE || c->st == C_HALT))) {
            c->from_halt = c->st == C_HALT;
            c->st = C_READY;
            c->lvl = 0;
            *an = m_frame(c->atqa, 0, 16, ans);
            if (c->atqa_par_flip)
                ans[1] ^= 0x01; /* framed index 8 = parity of byte 0 */
            *an = (size_t)((int)*an + c->atqa_delta);
            return true;
        }
        if (c->st == C_READY || c->st == C_ACTIVE)
            err_idle(c);
        return false;
    }
    if (nd >= 16 && (d[0] == 0x93 || d[0] == 0x95 || d[0] == 0x97)) {
        int L = (d[0] - 0x93) / 2;
        if (c->st != C_READY || c->lvl != L)
            return false;
        uint8_t cl[5];
        card_cl(c, L, cl);
        if (d[1] == 0x70) {
            if (nd != 72 || crc_a(d, 7) != (uint16_t)(d[7] | (d[8] << 8)) || memcmp(d + 2, cl, 5) != 0) {
                err_idle(c);
                return false;
            }
            bool casc = L < nlev(c) - 1;
            uint8_t s[3];
            s[0] = casc ? 0x04 : (c->cascade_final ? (uint8_t)(c->sak | 0x04) : (uint8_t)(c->sak & ~0x04));
            add_crc(s, 1);
            if (c->bad_sak_crc)
                s[2] ^= 0x01;
            *an = m_frame(s, 0, 24, ans);
            if (c->sak_par_flip)
                ans[1] ^= 0x01;
            *an = (size_t)((int)*an + c->sak_delta);
            if (casc)
                c->lvl++;
            else
                c->st = C_ACTIVE;
            return true;
        }
        int nb = d[1] >> 4, nr = d[1] & 0x0F;
        if (nb < 2 || nb > 6 || nr > 7 || nd != nb * 8 + nr)
            return false;
        int kk = (nb - 2) * 8 + nr;
        if (kk > 39)
            return false;
        for (int b = 0; b < kk; b++)
            if (getb(d + 2, (size_t)b) != getb(cl, (size_t)b))
                return false;
        *an = m_frame(cl, (size_t)kk, 40, ans);
        if (c->ac_par_flip) {
            size_t g0 = 8 - (size_t)(kk % 8); /* framed index of the first parity bit */
            if (g0 < *an)
                putb(ans, g0, !getb(ans, g0));
        }
        return true;
    }
    if (nd == 32 && d[0] == 0x50 && d[1] == 0x00 && crc_a(d, 2) == (uint16_t)(d[2] | (d[3] << 8))) {
        if (c->st == C_ACTIVE) {
            c->st = C_HALT;
            if (c->hlta_nak) {
                ans[0] = 0x04;
                *an = 4;
                return true;
            }
            return false;
        }
        if (c->st == C_READY)
            err_idle(c);
        return false;
    }
    if (c->st == C_READY)
        err_idle(c);
    return false;
}

static rf_status_t air_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    air_t *a = ctx;
    int idx = a->xfers++;
    if (tx->fdt_n != 9)
        a->bad_fdt++;
    if (tx->rx_wait_nfc != 0)
        a->bad_wait++;

    uint8_t d[80];
    long nd;
    bool shortf = tx->nbits == 7;
    if (shortf) {
        memset(d, 0, sizeof d);
        d[0] = tx->bits[0] & 0x7F;
        nd = 7;
    } else {
        nd = m_parse(tx->bits, tx->nbits, d, sizeof d);
    }
    if (nd >= 16 && (d[0] == 0x93 || d[0] == 0x95 || d[0] == 0x97))
        *(d[1] == 0x70 ? &a->sel_frames : &a->ac_frames) += 1;

    uint8_t ans[MAXC][16];
    size_t an[MAXC];
    bool on[MAXC];
    int cnt = 0;
    size_t maxn = 0;
    for (int i = 0; i < a->n; i++) {
        on[i] = card_rx(&a->c[i], d, nd, shortf, ans[i], &an[i]);
        if (on[i]) {
            cnt++;
            if (an[i] > maxn)
                maxn = an[i];
        }
    }
    rx->nbits = 0;
    rx->coll_bit = -1;
    if (idx == a->force_at)
        return a->force_st;
    if (cnt == 0)
        return RF_NORESP;
    if (maxn > tx->rx_max_bits)
        a->window_viol++;
    if (maxn > rx->max_bits)
        return RF_OVERFLOW;

    int32_t coll = -1;
    uint8_t out[16];
    memset(out, 0, sizeof out);
    for (size_t i = 0; i < maxn; i++) {
        int seen = -1; /* -1 none, 0, 1, 2 = absent */
        unsigned orv = 0;
        for (int k = 0; k < a->n; k++) {
            if (!on[k])
                continue;
            int v = i < an[k] ? (int)getb(ans[k], i) : 2;
            if (v == 1)
                orv = 1;
            if (seen < 0)
                seen = v;
            else if (seen != v && coll < 0)
                coll = (int32_t)i;
        }
        putb(out, i, orv);
    }
    memcpy(rx->bits, out, (maxn + 7) / 8);
    rx->nbits = (uint32_t)maxn;
    rx->coll_bit = coll;
    return coll >= 0 ? RF_COLLISION : RF_OK;
}

static void air_reset(air_t *a)
{
    for (int i = 0; i < a->n; i++) {
        a->c[i].st = C_IDLE;
        a->c[i].lvl = 0;
        a->c[i].from_halt = false;
    }
    a->xfers = a->ac_frames = a->sel_frames = 0;
    a->force_at = -1;
}

static void card_init(mcard_t *c, const uint8_t *uid, int len, uint8_t sak)
{
    memset(c, 0, sizeof *c);
    memcpy(c->uid, uid, (size_t)len);
    c->uid_len = len;
    c->atqa[0] = (uint8_t)((len == 4 ? 0x00 : (len == 7 ? 0x40 : 0x80)) | 0x04);
    c->atqa[1] = 0x00;
    c->sak = sak;
}

/* ------------------------------------------------------------------ */
/* expected behaviour (independent of the PCD code)                    */

/* card key: UID-CLn+BCC of every level in transmission order */
static int key_cmp(const mcard_t *x, const mcard_t *y)
{
    int lx = nlev(x), ly = nlev(y), l = lx < ly ? lx : ly;
    for (int L = 0; L < l; L++) {
        uint8_t a[5], b[5];
        card_cl(x, L, a);
        card_cl(y, L, b);
        for (size_t i = 0; i < 40; i++) {
            unsigned va = getb(a, i), vb = getb(b, i);
            if (va != vb)
                return (int)va - (int)vb;
        }
    }
    return 0;
}

/* transport calls of one request + select of the winner w among woken[] */
static int expected_xfers(const air_t *a, const bool *woken, int w)
{
    const mcard_t *W = &a->c[w];
    bool cand[MAXC];
    for (int i = 0; i < a->n; i++)
        cand[i] = woken[i];
    int frames = 1; /* REQA/WUPA */
    for (int L = 0; L < nlev(W); L++) {
        uint8_t clw[5];
        card_cl(W, L, clw);
        int rounds = 1;
        int k = 0;
        for (;;) {
            int p = -1;
            for (int b = k; b < 40 && p < 0; b++) {
                int seen = -1;
                for (int i = 0; i < a->n; i++) {
                    if (!cand[i] || nlev(&a->c[i]) <= L)
                        continue;
                    uint8_t cl[5];
                    card_cl(&a->c[i], L, cl);
                    bool match = true;
                    for (int q = 0; q < k; q++)
                        if (getb(cl, (size_t)q) != getb(clw, (size_t)q))
                            match = false;
                    if (!match)
                        continue;
                    int v = (int)getb(cl, (size_t)b);
                    if (seen < 0)
                        seen = v;
                    else if (seen != v)
                        p = b;
                }
            }
            if (p < 0)
                break;
            k = p + 1;
            if (k < 40)
                rounds++;
            else
                break;
        }
        frames += rounds + 1; /* + SELECT */
        for (int i = 0; i < a->n; i++) {
            if (!cand[i] || nlev(&a->c[i]) <= L) {
                cand[i] = false;
                continue;
            }
            uint8_t cl[5];
            card_cl(&a->c[i], L, cl);
            if (memcmp(cl, clw, 5) != 0)
                cand[i] = false;
        }
    }
    return frames;
}

static int g_rounds_max_seen;

/* Activate every card in turn (REQA, HLTA), then WUPA once. */
static void run_population(air_t *a, const char *tag)
{
    iso14a_pcd_t p = { air_xfer, a };
    air_reset(a);
    a->bad_fdt = a->window_viol = a->bad_wait = 0;
    bool found[MAXC] = { false };

    for (int it = 0; it < a->n; it++) {
        bool woken[MAXC];
        int w = -1;
        uint8_t eatqa[2] = { 0, 0 };
        bool atqa_differ = false;
        for (int i = 0; i < a->n; i++) {
            woken[i] = !found[i];
            if (!woken[i])
                continue;
            if (w >= 0 && (a->c[i].atqa[0] != a->c[w].atqa[0] || a->c[i].atqa[1] != a->c[w].atqa[1]))
                atqa_differ = true;
            eatqa[0] |= a->c[i].atqa[0];
            eatqa[1] |= a->c[i].atqa[1];
            if (w < 0 || key_cmp(&a->c[i], &a->c[w]) > 0)
                w = i;
        }
        int exf = expected_xfers(a, woken, w);
        a->xfers = 0;
        a->ac_frames = 0;
        iso14a_card_t card;
        memset(&card, 0xA5, sizeof card);
        rf_status_t st;
        if (it & 1) {
            st = iso14a_pcd_activate(&p, false, &card);
        } else {
            st = iso14a_pcd_request(&p, false, card.atqa);
            CHECK(st == (atqa_differ ? RF_COLLISION : RF_OK), "%s it %d: request %s", tag, it, rf_status_str(st));
            st = iso14a_pcd_select(&p, &card);
        }
        const mcard_t *W = &a->c[w];
        CHECK(st == RF_OK, "%s it %d: activate %s", tag, it, rf_status_str(st));
        CHECK(card.uid_len == W->uid_len && memcmp(card.uid, W->uid, (size_t)W->uid_len) == 0,
              "%s it %d: wrong card (len %u, want card %d)", tag, it, card.uid_len, w);
        CHECK(card.sak == (W->sak & ~0x04), "%s it %d: sak %02x", tag, it, card.sak);
        CHECK(card.atqa[0] == eatqa[0] && card.atqa[1] == eatqa[1], "%s it %d: atqa %02x %02x", tag, it,
              card.atqa[0], card.atqa[1]);
        CHECK(a->xfers == exf, "%s it %d: %d transfers, expected %d", tag, it, a->xfers, exf);
        CHECK(W->st == C_ACTIVE, "%s it %d: winner not ACTIVE", tag, it);
        if (a->ac_frames > g_rounds_max_seen)
            g_rounds_max_seen = a->ac_frames;
        st = iso14a_pcd_hlta(&p);
        CHECK(st == RF_OK, "%s it %d: hlta %s", tag, it, rf_status_str(st));
        CHECK(W->st == C_HALT, "%s it %d: winner not HALT", tag, it);
        found[w] = true;
    }
    iso14a_card_t card;
    rf_status_t st = iso14a_pcd_activate(&p, false, &card);
    CHECK(st == RF_NORESP && card.uid_len == 0, "%s: REQA after all halted: %s", tag, rf_status_str(st));
    /* WUPA wakes all halted cards: the overall maximum wins */
    int w = 0;
    for (int i = 1; i < a->n; i++)
        if (key_cmp(&a->c[i], &a->c[w]) > 0)
            w = i;
    st = iso14a_pcd_activate(&p, true, &card);
    CHECK(st == RF_OK && card.uid_len == a->c[w].uid_len &&
          memcmp(card.uid, a->c[w].uid, card.uid_len) == 0, "%s: WUPA activate %s", tag, rf_status_str(st));
    CHECK(iso14a_pcd_hlta(&p) == RF_OK, "%s: final hlta", tag);
    CHECK(a->bad_fdt == 0 && a->bad_wait == 0, "%s: fdt_n/rx_wait wrong", tag);
    CHECK(a->window_viol == 0, "%s: answer longer than rx_max_bits", tag);
}

/* random UID honouring the CT rule (no 0x88 where a CT could be) */
static void rand_uid(uint8_t *u, int len)
{
    for (int i = 0; i < len; i++)
        u[i] = (uint8_t)rnd();
}
static bool uid_ok(const uint8_t *u, int len)
{
    if (u[0] == 0x88)
        return false;
    if (len >= 7 && u[3] == 0x88)
        return false;
    return true;
}
static int rand_len(void)
{
    static const int l[3] = { 4, 7, 10 };
    return l[rnd() % 3];
}
static uint8_t rand_sak(void)
{
    static const uint8_t s[6] = { 0x00, 0x08, 0x09, 0x18, 0x20, 0x28 };
    return s[rnd() % 6];
}
static bool uid_unique(const air_t *a, int upto)
{
    for (int i = 0; i < upto; i++)
        if (key_cmp(&a->c[i], &a->c[upto]) == 0 && nlev(&a->c[i]) == nlev(&a->c[upto]))
            return false;
    return true;
}

/* ------------------------------------------------------------------ */
/* tests                                                               */

static void test_single_cards(void)
{
    static const uint8_t u4[4] = { 0x12, 0x34, 0x56, 0x78 };
    static const uint8_t u7[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    static const uint8_t u10[10] = { 0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6, 0x07, 0x18, 0x29 };
    const uint8_t *us[3] = { u4, u7, u10 };
    const int ls[3] = { 4, 7, 10 };
    for (int t = 0; t < 3; t++) {
        air_t a;
        memset(&a, 0, sizeof a);
        a.n = 1;
        card_init(&a.c[0], us[t], ls[t], 0x08);
        run_population(&a, "single");
        /* frame shapes */
        air_reset(&a);
        iso14a_pcd_t p = { air_xfer, &a };
        iso14a_card_t card;
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK, "single %d", ls[t]);
        CHECK(a.xfers == 1 + 2 * nlev(&a.c[0]), "single %d: %d transfers", ls[t], a.xfers);
        CHECK(card.atqa[0] == a.c[0].atqa[0] && card.atqa[1] == 0, "single %d atqa", ls[t]);
    }
}

/* capture of the first transfers for frame-shape checks */
typedef struct {
    air_t   *air;
    int      n;
    uint8_t  bits[8][16];
    uint32_t nbits[8], rmb[8];
} spy_t;
static rf_status_t spy_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    spy_t *s = ctx;
    if (s->n < 8) {
        memset(s->bits[s->n], 0, 16);
        memcpy(s->bits[s->n], tx->bits, (tx->nbits + 7) / 8 > 16 ? 16 : (tx->nbits + 7) / 8);
        s->nbits[s->n] = tx->nbits;
        s->rmb[s->n] = tx->rx_max_bits;
        s->n++;
    }
    return air_xfer(s->air, tx, rx);
}

static void test_frame_shapes(void)
{
    static const uint8_t u4[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    air_t a;
    memset(&a, 0, sizeof a);
    a.n = 1;
    card_init(&a.c[0], u4, 4, 0x08);
    air_reset(&a);
    spy_t s = { .air = &a };
    iso14a_pcd_t p = { spy_xfer, &s };
    iso14a_card_t card;
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK, "shape activate");
    CHECK(iso14a_pcd_hlta(&p) == RF_OK, "shape hlta");
    CHECK(s.n == 4, "shape: %d transfers", s.n);
    /* REQA: 7 bits 0x26, expect 18 framed bits */
    CHECK(s.nbits[0] == 7 && (s.bits[0][0] & 0x7F) == 0x26 && s.rmb[0] == 18, "REQA shape");
    /* ANTICOLLISION 93 20: 18 framed bits, expect 45 */
    uint8_t ref[16] = { 0 }, d[16] = { 0x93, 0x20 };
    size_t n = m_frame(d, 0, 16, ref);
    CHECK(s.nbits[1] == n && memcmp(s.bits[1], ref, (n + 7) / 8) == 0 && s.rmb[1] == 45, "AC shape");
    /* SELECT 93 70 uid bcc crc: 81 bits, expect 27 */
    memset(ref, 0, sizeof ref);
    d[0] = 0x93; d[1] = 0x70; memcpy(d + 2, u4, 4);
    d[6] = (uint8_t)(u4[0] ^ u4[1] ^ u4[2] ^ u4[3]);
    add_crc(d, 7);
    n = m_frame(d, 0, 72, ref);
    CHECK(n == 81 && s.nbits[2] == n && memcmp(s.bits[2], ref, 11) == 0 && s.rmb[2] == 27, "SELECT shape");
    /* HLTA 50 00 crc: 36 bits */
    memset(ref, 0, sizeof ref);
    uint8_t h[4] = { 0x50, 0x00 };
    add_crc(h, 2);
    CHECK(h[2] == 0x57 && h[3] == 0xCD, "test CRC_A self-check");
    n = m_frame(h, 0, 32, ref);
    CHECK(s.nbits[3] == n && memcmp(s.bits[3], ref, 5) == 0 && s.rmb[3] > 0 && s.rmb[3] <= 18, "HLTA shape");
    /* WUPA */
    s.n = 0;
    air_reset(&a);
    a.c[0].st = C_HALT;
    CHECK(iso14a_pcd_activate(&p, true, &card) == RF_OK, "WUPA from HALT");
    CHECK(s.nbits[0] == 7 && (s.bits[0][0] & 0x7F) == 0x52, "WUPA shape");
}

/* two cards differing in exactly one UID bit, every bit position */
static void test_single_bit_pairs(void)
{
    const int lens[3] = { 4, 7, 10 };
    g_rng = 0x1234567u;
    for (int li = 0; li < 3; li++) {
        int len = lens[li];
        for (int b = 0; b < len * 8; b++) {
            air_t a;
            memset(&a, 0, sizeof a);
            a.n = 2;
            uint8_t u[10], v[10];
            do {
                rand_uid(u, len);
                memcpy(v, u, 10);
                v[b / 8] ^= (uint8_t)(1u << (b % 8));
            } while (!uid_ok(u, len) || !uid_ok(v, len));
            card_init(&a.c[0], u, len, rand_sak());
            card_init(&a.c[1], v, len, rand_sak());
            char tag[64];
            snprintf(tag, sizeof tag, "pair len %d bit %d", len, b);
            run_population(&a, tag);
        }
    }
}

/* last-bit / first-bit / BCC-only differences */
static void test_edge_pairs(void)
{
    /* differ only in the very last UID bit: collision at CLn bit 31,
     * the BCC differs too but is never reached */
    static const uint8_t base7[7] = { 0x04, 0x5A, 0xA5, 0x3C, 0xC3, 0x0F, 0x70 };
    air_t a;
    memset(&a, 0, sizeof a);
    a.n = 2;
    uint8_t v[7];
    memcpy(v, base7, 7);
    v[6] ^= 0x80;
    card_init(&a.c[0], base7, 7, 0x00);
    card_init(&a.c[1], v, 7, 0x00);
    run_population(&a, "last bit");

    /* same CLn bytes, one card with a corrupted BCC: the collision is in
     * the BCC; the 1-side wins. bcc_xor on the bit-7 position -> collision
     * at CLn data bit 39 (no further ANTICOLLISION, k = 40). */
    for (int bit = 0; bit < 8; bit++) {
        for (int bad_wins = 0; bad_wins < 2; bad_wins++) {
            static const uint8_t u4[4] = { 0x31, 0x41, 0x59, 0x26 };
            memset(&a, 0, sizeof a);
            a.n = 2;
            card_init(&a.c[0], u4, 4, 0x08);
            card_init(&a.c[1], u4, 4, 0x08);
            uint8_t bcc = (uint8_t)(u4[0] ^ u4[1] ^ u4[2] ^ u4[3]);
            unsigned good_bit = (bcc >> bit) & 1u;
            /* card 1 is the corrupted one; it has the 1 iff good_bit == 0 */
            a.c[1].bcc_xor[0] = (uint8_t)(1u << bit);
            bool bad_has_one = good_bit == 0;
            if ((bad_has_one ? 1 : 0) != bad_wins)
                continue;
            air_reset(&a);
            iso14a_pcd_t p = { air_xfer, &a };
            iso14a_card_t card;
            rf_status_t st = iso14a_pcd_activate(&p, false, &card);
            if (bad_wins) {
                CHECK(st == RF_CRCERR && card.uid_len == 0, "bcc bit %d bad wins: %s", bit, rf_status_str(st));
            } else {
                CHECK(st == RF_OK && card.uid_len == 4 && memcmp(card.uid, u4, 4) == 0 &&
                      a.c[0].st == C_ACTIVE && a.c[1].st != C_ACTIVE,
                      "bcc bit %d good wins: %s", bit, rf_status_str(st));
            }
            /* AC frames: 1 + (bit < 7 ? 1 : 0) */
            CHECK(a.ac_frames == (bit < 7 ? 2 : 1), "bcc bit %d: %d AC frames", bit, a.ac_frames);
        }
    }

    /* identical full UIDs: both are selected together (same SAK) */
    static const uint8_t u4b[4] = { 0x01, 0x02, 0x03, 0x04 };
    memset(&a, 0, sizeof a);
    a.n = 2;
    card_init(&a.c[0], u4b, 4, 0x08);
    card_init(&a.c[1], u4b, 4, 0x08);
    air_reset(&a);
    iso14a_pcd_t p = { air_xfer, &a };
    iso14a_card_t card;
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK && a.c[0].st == C_ACTIVE && a.c[1].st == C_ACTIVE,
          "twin cards");
    /* same UID, different SAK: the SAK answers collide */
    a.c[1].sak = 0x20;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_COLLISION && card.uid_len == 0, "twin cards, SAK collision");

    /* 7-byte and 10-byte UIDs sharing the first 3 bytes (same CL1) */
    static const uint8_t m7[7] = { 0x04, 0x77, 0x66, 0x01, 0x02, 0x03, 0x04 };
    static const uint8_t m10[10] = { 0x04, 0x77, 0x66, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07 };
    memset(&a, 0, sizeof a);
    a.n = 3;
    card_init(&a.c[0], m7, 7, 0x00);
    card_init(&a.c[1], m10, 10, 0x20);
    card_init(&a.c[2], m7, 4, 0x08); /* 4-byte 04 77 66 01 */
    run_population(&a, "mixed shared prefix");
}

static void test_random_populations(void)
{
    static const uint32_t seeds[] = { 1u, 2u, 3u, 0xC0FFEEu, 0xDEADBEEFu, 42u, 7777u, 0x13572468u };
    int runs = 0;
    for (size_t si = 0; si < sizeof seeds / sizeof seeds[0]; si++) {
        g_rng = seeds[si];
        for (int rep = 0; rep < 60; rep++) {
            air_t a;
            memset(&a, 0, sizeof a);
            a.n = 2 + (int)(rnd() % 7); /* 2..8 */
            int mode = (int)(rnd() % 4);
            int blen = rand_len();
            uint8_t base[10];
            do
                rand_uid(base, blen);
            while (!uid_ok(base, blen));
            for (int i = 0; i < a.n; i++) {
                uint8_t u[10];
                int len;
                do {
                    switch (mode) {
                    case 0: /* fully random, mixed sizes */
                        len = rand_len();
                        rand_uid(u, len);
                        break;
                    case 1: { /* long shared prefix: randomize from a late byte */
                        len = blen;
                        memcpy(u, base, 10);
                        int from = len - 1 - (int)(rnd() % 2);
                        for (int k = from; k < len; k++)
                            u[k] = (uint8_t)rnd();
                        break;
                    }
                    case 2: { /* single or double bit flips of the base */
                        len = blen;
                        memcpy(u, base, 10);
                        int nf = 1 + (int)(rnd() % 2);
                        for (int f = 0; f < nf; f++) {
                            int b = (int)(rnd() % (unsigned)(len * 8));
                            u[b / 8] ^= (uint8_t)(1u << (b % 8));
                        }
                        break;
                    }
                    default: { /* mixed sizes sharing the first 3..6 bytes */
                        len = rand_len();
                        rand_uid(u, len);
                        int share = 3 + (int)(rnd() % 4);
                        if (share > len)
                            share = len;
                        memcpy(u, base, (size_t)share);
                        break;
                    }
                    }
                    card_init(&a.c[i], u, len, rand_sak());
                    if (rnd() % 4 == 0)
                        a.c[i].atqa[0] = (uint8_t)((a.c[i].atqa[0] & 0xC0) | 0x02);
                } while (!uid_ok(u, len) || !uid_unique(&a, i));
            }
            char tag[96];
            snprintf(tag, sizeof tag, "seed %u rep %d mode %d n %d", (unsigned)seeds[si], rep, mode, a.n);
            run_population(&a, tag);
            runs++;
        }
    }
    printf("random populations: %d, max AC frames in one activation: %d\n", runs, g_rounds_max_seen);
}

static void test_error_paths(void)
{
    static const uint8_t u7[7] = { 0x04, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    static const uint8_t u10[10] = { 0x04, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x01, 0x02 };
    air_t a;
    iso14a_pcd_t p = { air_xfer, &a };
    iso14a_card_t card;
    uint8_t atqa[2];

    /* no card */
    memset(&a, 0, sizeof a);
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_NORESP && card.uid_len == 0, "no card activate");
    CHECK(iso14a_pcd_hlta(&p) == RF_OK, "no card hlta");
    CHECK(iso14a_pcd_request(&p, true, atqa) == RF_NORESP && atqa[0] == 0 && atqa[1] == 0, "no card request");

    /* bad BCC on each level of a 10-byte UID */
    for (int L = 0; L < 3; L++) {
        memset(&a, 0, sizeof a);
        a.n = 1;
        card_init(&a.c[0], u10, 10, 0x00);
        a.c[0].bcc_xor[L] = 0x10;
        air_reset(&a);
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_CRCERR && card.uid_len == 0, "bad BCC L%d", L);
        CHECK(a.sel_frames == L, "bad BCC L%d: no SELECT sent with a bad BCC (%d)", L, a.sel_frames);
    }
    /* bad SAK CRC */
    memset(&a, 0, sizeof a);
    a.n = 1;
    card_init(&a.c[0], u7, 7, 0x00);
    a.c[0].bad_sak_crc = true;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_CRCERR, "bad SAK CRC");
    /* parity errors: ATQA, anticollision answer, SAK */
    a.c[0].bad_sak_crc = false;
    a.c[0].atqa_par_flip = true;
    air_reset(&a);
    CHECK(iso14a_pcd_request(&p, false, atqa) == RF_PARITYERR && atqa[0] == 0x44, "ATQA parity");
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, true, &card) == RF_PARITYERR, "ATQA parity via activate");
    a.c[0].atqa_par_flip = false;
    a.c[0].ac_par_flip = true;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_PARITYERR, "AC parity");
    a.c[0].ac_par_flip = false;
    a.c[0].sak_par_flip = true;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_PARITYERR, "SAK parity");
    a.c[0].sak_par_flip = false;
    /* wrong ATQA / SAK lengths */
    for (int dlt = -9; dlt <= 9; dlt++) {
        if (dlt == 0 || dlt == -18)
            continue;
        a.c[0].atqa_delta = dlt;
        air_reset(&a);
        rf_status_t st = iso14a_pcd_request(&p, false, atqa);
        CHECK(st == RF_FRAMEERR, "ATQA length %+d: %s", dlt, rf_status_str(st));
        a.c[0].atqa_delta = 0;
        a.c[0].sak_delta = dlt;
        air_reset(&a);
        st = iso14a_pcd_activate(&p, false, &card);
        CHECK(st == RF_FRAMEERR && card.uid_len == 0, "SAK length %+d: %s", dlt, rf_status_str(st));
        a.c[0].sak_delta = 0;
    }
    /* cascade bit at the last level, cascade without CT */
    memset(&a, 0, sizeof a);
    a.n = 1;
    card_init(&a.c[0], u10, 10, 0x00);
    a.c[0].cascade_final = true;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR, "cascade at level 3");
    a.c[0].cascade_final = false;
    a.c[0].no_ct = true;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR, "cascade without CT");
    /* HLTA answered */
    memset(&a, 0, sizeof a);
    a.n = 1;
    card_init(&a.c[0], u7, 7, 0x00);
    a.c[0].hlta_nak = true;
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK, "hlta-nak activate");
    CHECK(iso14a_pcd_hlta(&p) == RF_FRAMEERR, "hlta answered");

    /* transport status passthrough at every transfer of a 2-card activation */
    static const rf_status_t forced[] = { RF_OVERFLOW, RF_TIMEOUT, RF_FIELD_OFF, RF_FRAMEERR, RF_NORESP };
    memset(&a, 0, sizeof a);
    a.n = 2;
    card_init(&a.c[0], u7, 7, 0x00);
    card_init(&a.c[1], u10, 10, 0x20);
    air_reset(&a);
    CHECK(iso14a_pcd_activate(&p, false, &card) == RF_OK, "2-card baseline");
    int total = a.xfers;
    for (size_t f = 0; f < sizeof forced / sizeof forced[0]; f++) {
        for (int at = 0; at < total; at++) {
            air_reset(&a);
            a.force_at = at;
            a.force_st = forced[f];
            rf_status_t st = iso14a_pcd_activate(&p, false, &card);
            CHECK(st == forced[f] && card.uid_len == 0, "force %s at %d: got %s", rf_status_str(forced[f]), at,
                  rf_status_str(st));
        }
        air_reset(&a);
        a.force_at = 0;
        a.force_st = forced[f];
        rf_status_t st = iso14a_pcd_hlta(&p);
        CHECK(st == (forced[f] == RF_NORESP ? RF_OK : forced[f]), "hlta force %s: %s", rf_status_str(forced[f]),
              rf_status_str(st));
    }

    /* NULL arguments */
    iso14a_pcd_t bad = { NULL, NULL };
    CHECK(iso14a_pcd_request(NULL, false, atqa) == RF_PARAM, "NULL p");
    CHECK(iso14a_pcd_request(&bad, false, atqa) == RF_PARAM, "NULL xfer");
    CHECK(iso14a_pcd_request(&p, false, NULL) == RF_PARAM, "NULL atqa");
    CHECK(iso14a_pcd_select(&p, NULL) == RF_PARAM, "NULL card");
    CHECK(iso14a_pcd_select(&bad, &card) == RF_PARAM && card.uid_len == 0, "select NULL xfer");
    CHECK(iso14a_pcd_activate(&p, false, NULL) == RF_PARAM, "activate NULL card");
    CHECK(iso14a_pcd_hlta(NULL) == RF_PARAM, "hlta NULL");
}

/* ------------------------------------------------------------------ */
/* scripted anticollision transports                                   */

typedef struct {
    int     mode;
    int     ac, calls;
    uint32_t limit;           /* mode 0: collide while known bits < limit */
    int32_t coll_index;       /* mode 1/2: collision index of the first AC answer */
    uint8_t cl[5];
    uint8_t last_nvb;
    uint8_t sent[5];
    rf_status_t first_st;     /* mode 2: status of the first AC answer */
    int32_t delta_bits;       /* mode 2: added to nbits of the first AC answer */
} acs_t;

static rf_status_t acs_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    acs_t *s = ctx;
    s->calls++;
    rx->nbits = 0;
    rx->coll_bit = -1;
    uint8_t ans[16] = { 0 };
    size_t an;
    if (tx->nbits == 7) {
        uint8_t q[2] = { 0x04, 0x00 };
        an = m_frame(q, 0, 16, ans);
    } else {
        uint8_t d[16];
        long nd = m_parse(tx->bits, tx->nbits, d, sizeof d);
        if (nd < 16 || d[0] != 0x93)
            return RF_NORESP;
        if (d[1] == 0x70) {
            if (nd != 72 || memcmp(d + 2, s->cl, 5) != 0)
                return RF_NORESP;
            uint8_t q[3] = { 0x00 };
            add_crc(q, 1);
            an = m_frame(q, 0, 24, ans);
        } else {
            s->ac++;
            s->last_nvb = d[1];
            memcpy(s->sent, d + 2, 5);
            uint32_t k = (uint32_t)((d[1] >> 4) - 2) * 8u + (d[1] & 7u);
            if (nd != (long)(16 + k))
                return RF_FRAMEERR;
            an = m_frame(s->cl, k, 40, ans);
            if (s->mode == 0 && k < s->limit) {
                memset(ans, 0xFF, sizeof ans); /* OR of all-ones and all-zeros */
                memcpy(rx->bits, ans, (an + 7) / 8);
                rx->nbits = (uint32_t)an;
                rx->coll_bit = 0;
                return RF_COLLISION;
            }
            if ((s->mode == 1 || s->mode == 2) && s->ac == 1) {
                memcpy(rx->bits, ans, (an + 7) / 8 + 1);
                rx->nbits = (uint32_t)((int32_t)an + (s->mode == 2 ? s->delta_bits : 0));
                rx->coll_bit = s->coll_index;
                return s->mode == 2 ? s->first_st : RF_COLLISION;
            }
        }
    }
    memcpy(rx->bits, ans, (an + 7) / 8);
    rx->nbits = (uint32_t)an;
    return RF_OK;
}

static void test_scripted_anticollision(void)
{
    iso14a_card_t card;
    /* round bound: 32 collisions are resolved, the 33rd is refused */
    for (uint32_t limit = 31; limit <= 33; limit++) {
        acs_t s;
        memset(&s, 0, sizeof s);
        s.mode = 0;
        s.limit = limit;
        memset(s.cl, 0xFF, 4);
        s.cl[4] = 0x00;
        iso14a_pcd_t p = { acs_xfer, &s };
        rf_status_t st = iso14a_pcd_activate(&p, false, &card);
        if (limit <= 32) {
            CHECK(st == RF_OK && card.uid_len == 4 && memcmp(card.uid, s.cl, 4) == 0,
                  "bound limit %u: %s", limit, rf_status_str(st));
            CHECK(s.ac == (int)limit + 1, "bound limit %u: %d AC frames", limit, s.ac);
        } else {
            CHECK(st == RF_COLLISION && card.uid_len == 0, "bound exceeded: %s", rf_status_str(st));
            CHECK(s.ac == (int)ISO14A_PCD_MAX_COLL_ROUNDS + 1, "bound exceeded: %d AC frames", s.ac);
        }
    }

    static const uint8_t cl[5] = { 0x5B, 0x13, 0xE7, 0x40, 0x5B ^ 0x13 ^ 0xE7 ^ 0x40 };
    /* collision reported on a parity position: the byte is kept, no bit forced */
    {
        acs_t s;
        memset(&s, 0, sizeof s);
        s.mode = 1;
        memcpy(s.cl, cl, 5);
        s.coll_index = 8; /* parity of CLn byte 0 */
        iso14a_pcd_t p = { acs_xfer, &s };
        rf_status_t st = iso14a_pcd_activate(&p, false, &card);
        CHECK(st == RF_OK && memcmp(card.uid, cl, 4) == 0, "parity-position collision: %s", rf_status_str(st));
        CHECK(s.ac == 2 && s.last_nvb == 0x30 && s.sent[0] == cl[0], "parity-position: nvb %02x", s.last_nvb);
    }
    /* collision at every data position of the first answer: NVB and the
     * partial bits (known bits kept, collided bit = 1) */
    for (int32_t c = 0; c < 45; c++) {
 /* framed index -> data bit for first_bit 0, computed independently */
        size_t db = (size_t)(c / 9) * 8 + (size_t)((c % 9) < 8 ? (c % 9) : 7);
        bool par = (c % 9) == 8;
        acs_t s;
        memset(&s, 0, sizeof s);
        s.mode = 1;
        memcpy(s.cl, cl, 5);
        if (!par)
            s.cl[db / 8] |= (uint8_t)(1u << (db % 8)); /* the "winning" card has a 1 there */
        s.cl[4] = (uint8_t)(s.cl[0] ^ s.cl[1] ^ s.cl[2] ^ s.cl[3]);
        if (!par && db / 8 == 4 && !((s.cl[4] >> (db % 8)) & 1u))
            continue; /* BCC bit forced to 1 would not be this card */
        s.coll_index = c;
        iso14a_pcd_t p = { acs_xfer, &s };
        rf_status_t st = iso14a_pcd_activate(&p, false, &card);
        CHECK(st == RF_OK && memcmp(card.uid, s.cl, 4) == 0, "coll at %d: %s", c, rf_status_str(st));
        size_t k = db + 1;
        if (k < 40) {
            uint8_t nvb = (uint8_t)(((2 + k / 8) << 4) | (k % 8));
            bool bits_ok = true;
            for (size_t b = 0; b < k; b++)
                if (getb(s.sent, b) != getb(s.cl, b))
                    bits_ok = false;
            CHECK(s.ac == 2 && s.last_nvb == nvb && bits_ok, "coll at %d: nvb %02x want %02x", c, s.last_nvb, nvb);
        } else {
            CHECK(s.ac == 1, "coll at %d (last bit): %d AC frames", c, s.ac);
        }
    }
    /* collision index outside the answer, missing index, wrong length */
    {
        acs_t s;
        memset(&s, 0, sizeof s);
        s.mode = 2;
        memcpy(s.cl, cl, 5);
        iso14a_pcd_t p = { acs_xfer, &s };
        s.first_st = RF_COLLISION;
        s.coll_index = 45;
        s.delta_bits = 1;
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR, "coll index past answer");
        memset(&s, 0, sizeof s);
        s.mode = 2;
        memcpy(s.cl, cl, 5);
        s.first_st = RF_COLLISION;
        s.coll_index = -1;
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR, "RF_COLLISION without index");
        memset(&s, 0, sizeof s);
        s.mode = 2;
        memcpy(s.cl, cl, 5);
        s.first_st = RF_OK;
        s.coll_index = -1;
        s.delta_bits = 1;
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR, "AC answer too long");
        /* collision index at or past the received bits (inside the expected answer) */
        for (int32_t c = 10; c <= 30; c += 20) {
            memset(&s, 0, sizeof s);
            s.mode = 2;
            memcpy(s.cl, cl, 5);
            s.first_st = RF_COLLISION;
            s.coll_index = c;
            s.delta_bits = -(45 - 10); /* nbits = 10 */
            CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR && s.ac == 1, "coll index %d >= nbits", c);
        }
        memset(&s, 0, sizeof s);
        s.mode = 2;
        memcpy(s.cl, cl, 5);
        s.first_st = RF_OK;
        s.delta_bits = -1;
        CHECK(iso14a_pcd_activate(&p, false, &card) == RF_FRAMEERR, "AC answer too short");
    }
}

/* ------------------------------------------------------------------ */
/* transceive                                                          */

typedef struct {
    rf_status_t st;
    uint8_t  bits[80];
    uint32_t nbits;
    /* captured */
    uint8_t  tx[80];
    uint32_t tx_nbits, fdt_n, wait, rmb;
    int      calls;
} txs_t;

static rf_status_t txs_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    txs_t *s = ctx;
    s->calls++;
    memset(s->tx, 0, sizeof s->tx);
    memcpy(s->tx, tx->bits, (tx->nbits + 7) / 8);
    s->tx_nbits = tx->nbits;
    s->fdt_n = tx->fdt_n;
    s->wait = tx->rx_wait_nfc;
    s->rmb = tx->rx_max_bits;
    rx->coll_bit = s->st == RF_COLLISION ? 0 : -1;
    rx->nbits = 0;
    if (s->st == RF_OK || s->st == RF_COLLISION) {
        if (s->nbits > rx->max_bits)
            return RF_OVERFLOW;
        memcpy(rx->bits, s->bits, (s->nbits + 7) / 8);
        rx->nbits = s->nbits;
    }
    return s->st;
}

static void txs_reply(txs_t *s, const uint8_t *data, size_t n, bool crc)
{
    uint8_t b[80];
    memcpy(b, data, n);
    if (crc)
        add_crc(b, n);
    memset(s->bits, 0, sizeof s->bits);
    s->nbits = (uint32_t)m_frame(b, 0, (n + (crc ? 2 : 0)) * 8, s->bits);
    s->st = RF_OK;
}

static void test_transceive(void)
{
    txs_t s;
    memset(&s, 0, sizeof s);
    iso14a_pcd_t p = { txs_xfer, &s };
    uint8_t rx[80], nib = 0xEE;
    size_t rl = 99;
    const uint8_t rd[2] = { 0x30, 0x04 };
    uint8_t page[16];
    for (int i = 0; i < 16; i++)
        page[i] = (uint8_t)(0x10 + i);

    /* READ: 30 04 + CRC, 16 bytes + CRC */
    txs_reply(&s, page, 16, true);
    rf_status_t st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, &nib, 1234);
    CHECK(st == RF_OK && rl == 16 && memcmp(rx, page, 16) == 0 && nib == 0xEE, "READ: %s rl %zu",
          rf_status_str(st), rl);
    uint8_t ref[80] = { 0 }, t4[4] = { 0x30, 0x04 };
    add_crc(t4, 2);
    size_t n = m_frame(t4, 0, 32, ref);
    CHECK(s.tx_nbits == n && memcmp(s.tx, ref, (n + 7) / 8) == 0, "READ TX bits");
    CHECK(s.fdt_n == 9 && s.wait == 1234 && s.rmb == 18 * 9, "READ window: fdt %u wait %u rmb %u", s.fdt_n,
          s.wait, s.rmb);
    /* bad CRC: diagnostics still filled */
    s.bits[5] ^= 0x10; /* framed index 44 = parity bit of byte 4 */
    st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, NULL, 0);
    CHECK(st == RF_PARITYERR && rl == 16, "parity error: %s", rf_status_str(st));
    {
        uint8_t bad[18];
        memcpy(bad, page, 16);
        add_crc(bad, 16);
        bad[17] ^= 0x01;
        memset(s.bits, 0, sizeof s.bits);
        s.nbits = (uint32_t)m_frame(bad, 0, 18 * 8, s.bits);
        st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, NULL, 0);
        CHECK(st == RF_CRCERR && rl == 16 && memcmp(rx, page, 16) == 0, "CRC error: %s", rf_status_str(st));
    }
    /* ACK / NAK nibbles */
    for (unsigned v = 0; v < 16; v++) {
        memset(s.bits, 0, sizeof s.bits);
        s.bits[0] = (uint8_t)(v | 0xF0); /* junk above bit 3 must be ignored */
        s.nbits = 4;
        s.st = RF_OK;
        nib = 0xEE;
        rl = 99;
        const uint8_t wr[6] = { 0xA2, 0x05, 1, 2, 3, 4 };
        st = iso14a_pcd_transceive(&p, wr, 6, true, NULL, 0, &rl, false, &nib, 0);
        CHECK(st == RF_OK && nib == v && rl == 0 && s.rmb == 4, "nibble %x: %s rmb %u", v, rf_status_str(st), s.rmb);
        st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, &nib, 0);
        CHECK(st == RF_OK && nib == v && rl == 0, "nibble %x instead of data", v);
    }
    st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, NULL, 0);
    CHECK(st == RF_FRAMEERR && rl == 0, "nibble without nibble pointer: %s", rf_status_str(st));
    /* partial byte */
    s.nbits = 13;
    st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, &nib, 0);
    CHECK(st == RF_FRAMEERR && rl == 0, "13 bits: %s", rf_status_str(st));
    /* 1 byte answer with rx_crc */
    const uint8_t one = 0x5A;
    txs_reply(&s, &one, 1, false);
    st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, NULL, 0);
    CHECK(st == RF_CRCERR, "1 byte with rx_crc: %s", rf_status_str(st));
    /* no CRC expected: raw bytes, CRC bytes included */
    txs_reply(&s, page, 4, true);
    st = iso14a_pcd_transceive(&p, rd, 2, false, rx, 16, &rl, false, NULL, 0);
    CHECK(st == RF_OK && rl == 6 && memcmp(rx, page, 4) == 0, "raw rx: %s rl %zu", rf_status_str(st), rl);
    n = m_frame(rd, 0, 16, (memset(ref, 0, sizeof ref), ref));
    CHECK(s.tx_nbits == n && memcmp(s.tx, ref, 3) == 0 && s.rmb == 16 * 9, "raw tx without CRC");
    /* answer longer than rx_max */
    txs_reply(&s, page, 16, true);
    st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 15, &rl, true, NULL, 0);
    CHECK(st == RF_PARAM && rl == 0, "too small rx: %s", rf_status_str(st));
    /* exact fit */
    st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, NULL, 0);
    CHECK(st == RF_OK && rl == 16, "exact rx fit");
    /* no response, passthrough */
    static const rf_status_t pass[] = { RF_NORESP, RF_OVERFLOW, RF_TIMEOUT, RF_FIELD_OFF, RF_FRAMEERR, RF_COLLISION };
    for (size_t i = 0; i < sizeof pass / sizeof pass[0]; i++) {
        s.st = pass[i];
        rl = 99;
        st = iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, &nib, 0);
        CHECK(st == pass[i] && rl == 0, "passthrough %s: %s", rf_status_str(pass[i]), rf_status_str(st));
    }
    s.st = RF_OK;
    s.nbits = 0;
    CHECK(iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, &rl, true, &nib, 0) == RF_NORESP, "RF_OK with 0 bits");
    /* TX only */
    s.st = RF_NORESP;
    st = iso14a_pcd_transceive(&p, rd, 2, true, NULL, 0, &rl, false, NULL, 0);
    CHECK(st == RF_OK && s.rmb == 0, "tx only: %s rmb %u", rf_status_str(st), s.rmb);
    txs_reply(&s, &one, 1, false);
    CHECK(iso14a_pcd_transceive(&p, rd, 2, true, NULL, 0, &rl, false, NULL, 0) == RF_FRAMEERR, "tx only answered");
    /* parameter errors */
    int calls = s.calls;
    CHECK(iso14a_pcd_transceive(&p, rd, 0, true, rx, 16, &rl, true, NULL, 0) == RF_PARAM, "tx_len 0");
    CHECK(iso14a_pcd_transceive(&p, NULL, 2, true, rx, 16, &rl, true, NULL, 0) == RF_PARAM, "tx NULL");
    CHECK(iso14a_pcd_transceive(&p, rd, 2, true, NULL, 16, &rl, true, NULL, 0) == RF_PARAM, "rx NULL");
    CHECK(iso14a_pcd_transceive(&p, rd, 2, true, rx, 16, NULL, true, NULL, 0) == RF_PARAM, "rx_len NULL");
    CHECK(iso14a_pcd_transceive(NULL, rd, 2, true, rx, 16, &rl, true, NULL, 0) == RF_PARAM, "p NULL");
    uint8_t big[80];
    memset(big, 0x3C, sizeof big);
    CHECK(iso14a_pcd_transceive(&p, big, 65, true, rx, 16, &rl, true, NULL, 0) == RF_PARAM, "65 + CRC");
    CHECK(iso14a_pcd_transceive(&p, big, 67, false, rx, 16, &rl, true, NULL, 0) == RF_PARAM, "67 raw");
    CHECK(s.calls == calls, "no transfer on parameter errors");
    txs_reply(&s, &one, 1, true);
    CHECK(iso14a_pcd_transceive(&p, big, 64, true, rx, 16, &rl, true, NULL, 0) == RF_OK && rl == 1 &&
          s.tx_nbits == 66 * 9, "64 + CRC");
    CHECK(iso14a_pcd_transceive(&p, big, 66, false, rx, 16, &rl, true, NULL, 0) == RF_OK && s.tx_nbits == 66 * 9,
          "66 raw");
    /* rx window cap */
    CHECK(iso14a_pcd_transceive(&p, rd, 2, true, rx, 1000, &rl, true, NULL, 0) == RF_OK &&
          s.rmb == ISO14A_MAX_FRAME_BITS, "window cap %u", s.rmb);

    /* randomized round trips */
    g_rng = 0xBADC0DEu;
    for (int it = 0; it < 3000; it++) {
        size_t tl = 1 + rnd() % 64;
        bool tc = rnd() & 1, rc = rnd() & 1;
        size_t rlen = rnd() % 65;
        if (!rc && rlen == 0)
            rlen = 1;
        uint8_t tx[66], data[66];
        for (size_t i = 0; i < tl; i++)
            tx[i] = (uint8_t)rnd();
        for (size_t i = 0; i < rlen; i++)
            data[i] = (uint8_t)rnd();
        if (rc && rlen + 2 > ISO14A_MAX_FRAME_BYTES)
            rlen = ISO14A_MAX_FRAME_BYTES - 2;
        txs_reply(&s, data, rlen, rc);
        int fault = (int)(rnd() % 4); /* 0 none, 1 parity, 2 crc */
        if (fault == 1 && s.nbits >= 9) {
            size_t pb = (rnd() % (s.nbits / 9)) * 9 + 8;
            putb(s.bits, pb, !getb(s.bits, pb));
        } else if (fault == 2 && rc) {
            /* flip a data bit and its parity: parity stays valid, CRC breaks */
            size_t byte = rnd() % (s.nbits / 9), bit = rnd() % 8;
            putb(s.bits, byte * 9 + bit, !getb(s.bits, byte * 9 + bit));
            putb(s.bits, byte * 9 + 8, !getb(s.bits, byte * 9 + 8));
        } else {
            fault = 0;
        }
        size_t rmax = rlen + rnd() % 3;
        rl = 99;
        st = iso14a_pcd_transceive(&p, tx, tl, tc, rx, rmax, &rl, rc, &nib, (uint32_t)it);
        rf_status_t want = fault == 1 ? RF_PARITYERR : fault == 2 ? RF_CRCERR : RF_OK;
        CHECK(st == want && rl == rlen && (fault || memcmp(rx, data, rlen) == 0), "rt %d: %s want %s rl %zu/%zu",
              it, rf_status_str(st), rf_status_str(want), rl, rlen);
        uint8_t tb[68];
        memcpy(tb, tx, tl);
        if (tc)
            add_crc(tb, tl);
        memset(ref, 0, sizeof ref);
        n = m_frame(tb, 0, (tl + (tc ? 2 : 0)) * 8, ref);
        CHECK(s.tx_nbits == n && memcmp(s.tx, ref, (n + 7) / 8) == 0 && s.wait == (uint32_t)it, "rt %d tx", it);
        size_t wb = rmax + (rc ? 2 : 0);
        if (wb > ISO14A_MAX_FRAME_BYTES)
            wb = ISO14A_MAX_FRAME_BYTES;
        CHECK(s.rmb == (wb * 9 < 4 ? 4 : wb * 9), "rt %d rmb %u", it, s.rmb);
    }
}

/* iso14a_pcd_reselect: WUPA/REQA + SELECT of a known UID per level, no
 * anticollision; only that card may end up ACTIVE, every other woken card
 * falls back to IDLE / HALT (docs/m2b-design.md §8). */
static void test_reselect(void)
{
    static const uint32_t seeds[] = { 11u, 0xBEEFu, 0x5E1EC7u };
    int runs = 0;
    for (size_t si = 0; si < sizeof seeds / sizeof seeds[0]; si++) {
        g_rng = seeds[si];
        for (int rep = 0; rep < 150; rep++) {
            air_t a;
            memset(&a, 0, sizeof a);
            a.n = 1 + (int)(rnd() % 6);
            uint8_t base[10];
            rand_uid(base, 10);
            for (int i = 0; i < a.n; i++) {
                uint8_t u[10];
                int len;
                do {
                    len = rand_len();
                    rand_uid(u, len);
                    if (rnd() % 2) { /* share the first 3..6 bytes (same CL1 for 7B / 10B) */
                        int share = 3 + (int)(rnd() % 4);
                        memcpy(u, base, (size_t)(share < len ? share : len));
                    }
                    card_init(&a.c[i], u, len, rand_sak());
                } while (!uid_ok(u, len) || !uid_unique(&a, i));
            }
            air_reset(&a);
            const int t = (int)(rnd() % (unsigned)a.n);
            bool woken[MAXC];
            uint8_t eatqa[2] = { 0, 0 };
            for (int i = 0; i < a.n; i++) {
                a.c[i].st = (rnd() & 1u) ? C_HALT : C_IDLE;
                woken[i] = true;   /* WUPA */
                eatqa[0] |= a.c[i].atqa[0];
                eatqa[1] |= a.c[i].atqa[1];
            }
            int st0[MAXC];
            for (int i = 0; i < a.n; i++) st0[i] = a.c[i].st;
            iso14a_pcd_t p = { air_xfer, &a };
            iso14a_card_t card;
            memset(&card, 0, sizeof card);
            memcpy(card.uid, a.c[t].uid, (size_t)a.c[t].uid_len);
            card.uid_len = (uint8_t)a.c[t].uid_len;
            card.sak = 0xEE;
            rf_status_t st = iso14a_pcd_reselect(&p, true, &card);
            CHECK(st == RF_OK, "reselect seed %u rep %d: %s", (unsigned)seeds[si], rep, rf_status_str(st));
            CHECK(a.c[t].st == C_ACTIVE, "reselect rep %d: target not ACTIVE", rep);
            CHECK(card.sak == (a.c[t].sak & ~0x04) && card.uid_len == a.c[t].uid_len &&
                  memcmp(card.uid, a.c[t].uid, card.uid_len) == 0, "reselect rep %d: card", rep);
            CHECK(card.atqa[0] == eatqa[0] && card.atqa[1] == eatqa[1], "reselect rep %d: atqa", rep);
            CHECK(a.xfers == 1 + nlev(&a.c[t]) && a.ac_frames == 0, "reselect rep %d: %d xfers", rep, a.xfers);
            for (int i = 0; i < a.n; i++)
                if (i != t && woken[i])
                    CHECK(a.c[i].st == st0[i], "reselect rep %d: card %d state %d, was %d", rep, i,
                          a.c[i].st, st0[i]);
            /* REQA: a HALTed target is not woken */
            for (int i = 0; i < a.n; i++) a.c[i].st = C_HALT;
            a.xfers = 0;
            st = iso14a_pcd_reselect(&p, false, &card);
            CHECK(st == RF_NORESP, "reselect REQA, all halted: %s", rf_status_str(st));
            /* the target left the field: nobody answers the SELECT */
            for (int i = 0; i < a.n; i++) a.c[i].st = C_IDLE;
            a.c[t].st = C_OFF;
            st = iso14a_pcd_reselect(&p, true, &card);
            CHECK(st == RF_NORESP, "reselect, target gone: %s", rf_status_str(st));
            for (int i = 0; i < a.n; i++)
                CHECK(a.c[i].st != C_ACTIVE && a.c[i].st != C_READY, "target gone: card %d state %d", i,
                      a.c[i].st);
            runs++;
        }
    }
    /* argument and protocol errors */
    air_t a;
    memset(&a, 0, sizeof a);
    a.n = 1;
    static const uint8_t u7[7] = { 0x04, 0x10, 0x20, 0x30, 0x40, 0x50, 0x60 };
    card_init(&a.c[0], u7, 7, 0x08);
    air_reset(&a);
    iso14a_pcd_t p = { air_xfer, &a };
    iso14a_pcd_t nop = { NULL, NULL };
    iso14a_card_t card;
    memset(&card, 0, sizeof card);
    CHECK(iso14a_pcd_reselect(&p, true, NULL) == RF_PARAM, "NULL card");
    CHECK(iso14a_pcd_reselect(&nop, true, &card) == RF_PARAM, "NULL xfer");
    for (int len = 0; len <= 10; len++) {
        card.uid_len = (uint8_t)len;
        if (len != 4 && len != 7 && len != 10)
            CHECK(iso14a_pcd_reselect(&p, true, &card) == RF_PARAM, "uid_len %d", len);
    }
    CHECK(a.xfers == 0, "nothing sent on RF_PARAM");
    /* a 4-byte "UID" equal to the 7B card's CL1 (CT + 3 bytes): the card
     * answers with the cascade bit -> the UID is longer than claimed */
    card.uid_len = 4;
    card.uid[0] = 0x88; card.uid[1] = 0x04; card.uid[2] = 0x10; card.uid[3] = 0x20;
    CHECK(iso14a_pcd_reselect(&p, true, &card) == RF_FRAMEERR, "cascade on the final level");
    /* the 7B card as 7B, final SAK with the cascade bit set */
    air_reset(&a);
    memcpy(card.uid, u7, 7);
    card.uid_len = 7;
    a.c[0].cascade_final = true;
    CHECK(iso14a_pcd_reselect(&p, true, &card) == RF_FRAMEERR, "cascade bit at the last level");
    a.c[0].cascade_final = false;
    air_reset(&a);
    a.c[0].bad_sak_crc = true;
    CHECK(iso14a_pcd_reselect(&p, true, &card) == RF_CRCERR, "SAK CRC");
    a.c[0].bad_sak_crc = false;
    air_reset(&a);
    a.force_at = 1;
    a.force_st = RF_TIMEOUT;
    CHECK(iso14a_pcd_reselect(&p, true, &card) == RF_TIMEOUT, "transport error");
    air_reset(&a);
    CHECK(iso14a_pcd_reselect(&p, true, &card) == RF_OK && card.sak == 0x08 &&
          a.c[0].st == C_ACTIVE, "7B ok");
    printf("reselect: %d populations\n", runs);
}

int main(void)
{
    test_frame_shapes();
    test_single_cards();
    test_single_bit_pairs();
    test_edge_pairs();
    test_random_populations();
    test_error_paths();
    test_scripted_anticollision();
    test_transceive();
    test_reselect();
    printf("test_iso14a_pcd: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
