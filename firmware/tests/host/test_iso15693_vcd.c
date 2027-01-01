// SPDX-License-Identifier: MIT
/* Host tests for src/iso15693/iso15693_vcd.c (docs/m2c-iso15693-design.md §9.5, §13 S2) over a fake transport built
 * from real iso15693_vicc instances (1..N cards): 16-slot inventory with collisions and mask recursion (slot-8
 * collision E0070000A1B2C3D8 vs ...78 split by a 4-bit mask), depth limit, dedupe, AFI; sysinfo; chunked reads
 * (28 blocks -> 4 chunks) with the Read Single fallback; option-0 / option-1 writes and locks (T1-window request,
 * delay, lone EOF; immediate errors); stay quiet / select / reset to ready; raw exchange; the R-S2.1 transport fault
 * modes and length guards. The PHY-level virtual air (air15693) comes with S4. */
#include <stdio.h>
#include <string.h>

#include "iso15693_vcd.h"
#include "iso15693_vicc.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 80) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

enum { M_NORMAL, M_NORESP, M_HWERR, M_OVERSIZE, M_ST_OVERFLOW, M_EMPTY, M_SHORT, M_BADCRC, M_SAME_ALL };
enum { C_COLLISION, C_FRAMEERR, C_CRCERR };

#define MAXC 6
#define LOGN 400
typedef struct { uint32_t n, wait, rx_max; uint8_t f[ISO15693_VCD_TX_MAX]; } logent_t;
typedef struct {
    iso15693_card_t card[MAXC];
    iso15693_vicc_t vicc[MAXC];
    uint8_t mem[MAXC][64 * 4];
    int n;
    int mode, coll_mode;
    int no_readn;          /* != 0: the cards answer 01 <no_readn> to Read Multiple */
    int err_len;           /* != 0: every answer becomes 01 err_code [00 ...], err_len bytes */
    uint8_t err_code;
    int immediate_err;     /* 1: the cards answer option-1 errors at once, 2: every option-1 answer (non-compliant) */
    int calls, delays;
    uint32_t last_delay;
    logent_t log[LOGN];
} fake_t;

static void put_frame(uint8_t *rx, uint32_t *rx_len, const uint8_t *b, uint32_t n)
{
    memcpy(rx, b, n);
    iso14b_crc_append(rx, n);
    *rx_len = n + 2u;
}

static rf_status_t fake_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx, uint32_t rx_max,
                             uint32_t *rx_len)
{
    fake_t *f = ctx;
    if (f->calls < LOGN) {
        logent_t *e = &f->log[f->calls];
        e->n = n;
        e->wait = wait;
        e->rx_max = rx_max;
        memcpy(e->f, wire, n <= sizeof e->f ? n : sizeof e->f);
    }
    f->calls++;
    *rx_len = 0;
    CHECK(n == 0 || (n >= 3 && n <= ISO15693_VCD_TX_MAX && iso14b_crc_ok(wire, n)));
    CHECK(wait <= ISO15693_WAIT_NONE);
    CHECK(wait != ISO15693_WAIT_NONE || rx_max == 0);
    CHECK(rx_max <= ISO15693_VCD_RX_MAX);   /* O-S2.6: no window beyond the transport's answer cap */
    if (f->mode == M_HWERR) return RF_FIELD_OFF;
    if (f->mode == M_NORESP) return RF_NORESP;
    if (f->mode == M_OVERSIZE) { *rx_len = rx_max + 1u; return RF_OK; }
    if (f->mode == M_ST_OVERFLOW) return RF_OVERFLOW;
    if (f->mode == M_EMPTY) return RF_OK;
    if (f->mode == M_SHORT) { rx[0] = 0; rx[1] = 0; *rx_len = 2; return RF_OK; }
    if (f->mode == M_SAME_ALL) {
        const uint8_t inv[10] = { 0x00, 0x11, 1, 2, 3, 4, 5, 6, 7, 0xE0 };
        if (rx_max < 12u)
            return RF_OVERFLOW;   /* the capture is bounded by the window */
        put_frame(rx, rx_len, inv, 10);
        return RF_OK;
    }
    iso15693_ans_t ans[MAXC];
    int nans = 0, who = -1;
    for (int i = 0; i < f->n; i++) {
        if (n == 0)
            iso15693_vicc_prepare_eof(&f->vicc[i], &ans[i]);
        else
            iso15693_vicc_prepare(&f->vicc[i], wire, n - 2u, &ans[i]);
        iso15693_ans_t *a = &ans[i];
        if (n && f->no_readn && wire[1] == ISO15693_CMD_READN && a->kind == ISO15693_ANS_NOW) {
            a->buf[0] = 0x01;
            a->buf[1] = (uint8_t)f->no_readn;
            a->len = 2;
        }
        if (f->err_len && a->kind != ISO15693_ANS_NONE) {
            a->buf[0] = 0x01;
            a->buf[1] = f->err_code;
            for (int k = 2; k < f->err_len; k++) a->buf[k] = 0x00;
            a->len = (uint16_t)f->err_len;
        }
        bool now = a->kind == ISO15693_ANS_NOW;
        if (f->immediate_err && a->kind == ISO15693_ANS_ON_EOF && (f->immediate_err == 2 || (a->buf[0] & 1u)))
            now = true;
        if (now && wait != ISO15693_WAIT_NONE) {
            nans++;
            who = i;
        }
        if (n == 0)
            iso15693_vicc_commit_eof(&f->vicc[i], a, now);
        else
            iso15693_vicc_commit(&f->vicc[i], wire, n - 2u, a, now);
        if (now && a->kind == ISO15693_ANS_ON_EOF)
            f->vicc[i].pend_len = 0;   /* answered already */
    }
    if (wait == ISO15693_WAIT_NONE || nans == 0)
        return wait == ISO15693_WAIT_NONE ? RF_OK : RF_NORESP;
    if (nans > 1) {
        if (f->coll_mode == C_FRAMEERR) return RF_FRAMEERR;
        if (f->coll_mode == C_CRCERR) {
            for (uint32_t i = 0; i < 12 && i < rx_max; i++) rx[i] = (uint8_t)(0x5A ^ i);
            *rx_len = rx_max < 12 ? rx_max : 12;
            return RF_OK;
        }
        return RF_COLLISION;
    }
    if (ans[who].low_rate)
        return RF_NORESP;   /* the reader decodes the high rate only */
    if (ans[who].len + 2u > rx_max)
        return RF_OVERFLOW;
    put_frame(rx, rx_len, ans[who].buf, ans[who].len);
    if (f->mode == M_BADCRC)
        rx[0] ^= 0x40;
    return RF_OK;
}

static void fake_delay(void *ctx, uint32_t us)
{
    fake_t *f = ctx;
    f->delays++;
    f->last_delay = us;
}

static void uid_msb(uint8_t air[8], uint64_t msb)
{
    for (int i = 0; i < 8; i++) air[i] = (uint8_t)(msb >> (8 * i));
}

static fake_t F;
static iso15693_vcd_t V;

static void setup(int n, const uint64_t *uids)
{
    memset(&F, 0, sizeof F);
    F.n = n;
    for (int i = 0; i < n; i++) {
        iso15693_card_t *c = &F.card[i];
        uid_msb(c->uid, uids[i]);
        c->dsfid = (uint8_t)(0x10 + i);
        c->nblocks = 28;
        c->bsize = 4;
        c->ic_ref = 0x01;
        for (int k = 0; k < 64 * 4; k++) F.mem[i][k] = (uint8_t)(k * 5 + i);
        c->mem = F.mem[i];
        iso15693_vicc_init(&F.vicc[i], c);
    }
    memset(&V, 0, sizeof V);
    V.xfer = fake_xfer;
    V.delay = fake_delay;
    V.ctx = &F;
}

static bool have(const iso15693_inv_t *out, uint32_t n, const uint8_t uid[8])
{
    for (uint32_t i = 0; i < n; i++)
        if (!memcmp(out[i].uid, uid, 8)) return true;
    return false;
}

static bool frame_is(const logent_t *e, const uint8_t *b, uint32_t n)
{
    return e->n == n + 2u && !memcmp(e->f, b, n) && iso14b_crc_ok(e->f, e->n);
}

/* ---------------------------------------------------------------- inventory */

static void test_inventory_basic(void)
{
    iso15693_inv_t out[8];
    uint32_t n = 99, coll = 99;
    const uint64_t u1[1] = { 0xE004015012345678ull };
    setup(1, u1);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, &coll) == RF_OK && n == 1 && coll == 0);
    CHECK(!memcmp(out[0].uid, F.card[0].uid, 8) && out[0].dsfid == 0x10);
    CHECK(F.calls == 16);
    const uint8_t req[3] = { 0x06, 0x01, 0x00 };
    CHECK(frame_is(&F.log[0], req, 3) && F.log[0].wait == ISO15693_WAIT_T1 && F.log[0].rx_max == 12);
    CHECK(F.log[0].f[3] == 0xCD && F.log[0].f[4] == 0x09);   /* §3.2 vector */
    for (int i = 1; i < 16; i++) CHECK(F.log[i].n == 0 && F.log[i].wait == ISO15693_WAIT_T1 && F.log[i].rx_max == 12);
    /* no card */
    setup(0, u1);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, &coll) == RF_NORESP && n == 0 && coll == 0);
    CHECK(F.calls == 16);
    /* two cards, different slots */
    const uint64_t u2[2] = { 0xE004015012345678ull, 0xE004015012345673ull };
    setup(2, u2);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, &coll) == RF_OK && n == 2 && coll == 0);
    CHECK(F.calls == 16 && !memcmp(out[0].uid, F.card[1].uid, 8) && !memcmp(out[1].uid, F.card[0].uid, 8));
    /* max: the count stops at max */
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 1, &n, &coll) == RF_OK && n == 1);
    /* AFI */
    F.card[0].afi = 0x35;
    F.card[1].afi = 0x47;
    CHECK(iso15693_vcd_inventory(&V, true, 0x30, 2, out, 8, &n, &coll) == RF_OK && n == 1 &&
          !memcmp(out[0].uid, F.card[0].uid, 8));
    const uint8_t reqa[4] = { 0x16, 0x01, 0x30, 0x00 };
    CHECK(frame_is(&F.log[F.calls - 16], reqa, 4));
    CHECK(iso15693_vcd_inventory(&V, true, 0x00, 2, out, 8, &n, &coll) == RF_OK && n == 2);
    CHECK(iso15693_vcd_inventory(&V, true, 0x50, 2, out, 8, &n, &coll) == RF_NORESP && n == 0);
    /* dedupe: a transport that returns the same answer in every slot */
    setup(0, u1);
    F.mode = M_SAME_ALL;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, &coll) == RF_OK && n == 1 && coll == 0);
    /* parameters */
    CHECK(iso15693_vcd_inventory(&V, false, 0, ISO15693_VCD_DEPTH_MAX + 1u, out, 8, &n, &coll) == RF_PARAM);
    const int c0 = F.calls;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 5, out, 8, &n, &coll) == RF_PARAM && F.calls == c0);
    CHECK(iso15693_vcd_inventory(NULL, false, 0, 2, out, 8, &n, &coll) == RF_PARAM);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, NULL, 8, &n, &coll) == RF_PARAM);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, NULL, &coll) == RF_PARAM);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, NULL) == RF_OK);
}

static void test_inventory_collisions(void)
{
    iso15693_inv_t out[8];
    uint32_t n, coll;
    /* §13: slot-8 collision E0070000A1B2C3D8 vs ...78, resolved by a 4-bit mask */
    const uint64_t u2[2] = { 0xE0070000A1B2C3D8ull, 0xE0070000A1B2C378ull };
    for (int cm = 0; cm < 3; cm++) {
        setup(2, u2);
        F.coll_mode = cm;
        CHECK(iso15693_vcd_inventory(&V, false, 0, 1, out, 8, &n, &coll) == RF_OK && n == 2 && coll == 0);
        CHECK(have(out, n, F.card[0].uid) && have(out, n, F.card[1].uid));
        CHECK(F.calls == 32);
        const uint8_t req2[4] = { 0x06, 0x01, 0x04, 0x08 };
        CHECK(frame_is(&F.log[16], req2, 4));
        /* depth 0: one round only, the collision is counted */
        setup(2, u2);
        F.coll_mode = cm;
        CHECK(iso15693_vcd_inventory(&V, false, 0, 0, out, 8, &n, &coll) == RF_COLLISION && n == 0 && coll == 1);
        CHECK(F.calls == 16);
    }
    /* depth limit: three cards equal in the low 8 bits, apart in bits 8..11 -> two levels needed */
    const uint64_t u3[3] = { 0xE0070000A1B2C158ull, 0xE0070000A1B2C258ull, 0xE0070000A1B2C358ull };
    setup(3, u3);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 1, out, 8, &n, &coll) == RF_COLLISION && n == 0 && coll == 1);
    CHECK(F.calls == 32);
    setup(3, u3);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, &coll) == RF_OK && n == 3 && coll == 0);
    CHECK(F.calls == 48);
    const uint8_t req3[5] = { 0x06, 0x01, 0x08, 0x58 };
    CHECK(frame_is(&F.log[32], req3, 4));
    /* a found card plus an unresolved collision: RF_OK with the collision counted */
    const uint64_t u4[4] = { 0xE0070000A1B2C158ull, 0xE0070000A1B2C258ull, 0xE0070000A1B2C358ull,
                             0xE0070000A1B20001ull };
    setup(4, u4);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 1, out, 8, &n, &coll) == RF_OK && n == 1 && coll == 1);
    /* the deepest split: cards equal in the low 16 bits need depth 4 (mask 16 bits, 5 rounds) */
    const uint64_t u5[2] = { 0xE007000011115678ull, 0xE007000022225678ull };
    setup(2, u5);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 4, out, 8, &n, &coll) == RF_OK && n == 2 && coll == 0);
    CHECK(F.calls == 5 * 16);
    const uint8_t req5[6] = { 0x06, 0x01, 0x10, 0x78, 0x56 };
    CHECK(frame_is(&F.log[64], req5, 5));
    setup(2, u5);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 3, out, 8, &n, &coll) == RF_COLLISION && coll == 1);
    /* random populations of 1..6 cards: every card found whenever they differ within the low 20 bits */
    uint32_t x = 0x1569u;
    for (int it = 0; it < 400; it++) {
        uint64_t u[MAXC];
        const int nc = 1 + it % MAXC;
        for (int i = 0; i < nc; i++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            /* few distinct nibbles so that collisions and splits are common */
            u[i] = 0xE007000000000000ull | ((uint64_t)(x & 0x33333u));
        }
        bool distinct = true;
        for (int i = 0; i < nc; i++)
            for (int k = 0; k < i; k++)
                if (((u[i] ^ u[k]) & 0xFFFFFu) == 0) distinct = false;
        if (!distinct) continue;
        setup(nc, u);
        F.coll_mode = it % 3;
        const rf_status_t st = iso15693_vcd_inventory(&V, false, 0, ISO15693_VCD_DEPTH_MAX, out, 8, &n, &coll);
        CHECK(st == RF_OK && n == (uint32_t)nc && coll == 0);
        for (int i = 0; i < nc; i++) CHECK(have(out, n, F.card[i].uid));
    }
    /* two collided slots (3 and 9): their child rounds run in slot order (O-S2.7) */
    const uint64_t u6[4] = { 0xE0070000A1B2C313ull, 0xE0070000A1B2C323ull, 0xE0070000A1B2C319ull,
                             0xE0070000A1B2C329ull };
    setup(4, u6);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 1, out, 8, &n, &coll) == RF_OK && n == 4 && coll == 0);
    CHECK(F.calls == 48);
    const uint8_t rq3[4] = { 0x06, 0x01, 0x04, 0x03 }, rq9[4] = { 0x06, 0x01, 0x04, 0x09 };
    CHECK(frame_is(&F.log[16], rq3, 4) && frame_is(&F.log[32], rq9, 4));
    CHECK(!memcmp(out[0].uid, F.card[0].uid, 8) && !memcmp(out[1].uid, F.card[1].uid, 8) &&
          !memcmp(out[2].uid, F.card[2].uid, 8) && !memcmp(out[3].uid, F.card[3].uid, 8));
    /* a transport error other than the collision kinds aborts */
    setup(2, u2);
    F.mode = M_HWERR;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 8, &n, &coll) == RF_FIELD_OFF && n == 0 && F.calls == 1);
    /* R-S2.1: overlong RF_OK and RF_OVERFLOW status count as collided slots; RF_OK with 0 bytes is empty */
    setup(1, u2);
    F.mode = M_OVERSIZE;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 0, out, 8, &n, &coll) == RF_COLLISION && coll == 16);
    F.mode = M_ST_OVERFLOW;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 0, out, 8, &n, &coll) == RF_COLLISION && coll == 16);
    F.mode = M_EMPTY;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 0, out, 8, &n, &coll) == RF_NORESP && coll == 0);
    F.mode = M_SHORT;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 0, out, 8, &n, &coll) == RF_COLLISION && coll == 16);
    F.mode = M_BADCRC;
    CHECK(iso15693_vcd_inventory(&V, false, 0, 0, out, 8, &n, &coll) == RF_COLLISION && coll == 1);
}

/* ---------------------------------------------------------------- commands */

static const uint64_t U1 = 0xE004015012345678ull;

static void test_sysinfo(void)
{
    iso15693_sysinfo_t s;
    setup(1, &U1);
    const uint8_t *uid = F.card[0].uid;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_OK);
    CHECK(s.nblocks == 28 && s.bsize == 4 && s.ic_ref == 1 && s.dsfid == 0x10 && !memcmp(s.uid, uid, 8));
    const uint8_t req[10] = { 0x22, 0x2B, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };
    CHECK(frame_is(&F.log[0], req, 10) && F.log[0].f[10] == 0xA0 && F.log[0].f[11] == 0x3C);
    CHECK(F.log[0].wait == ISO15693_WAIT_T1 && F.log[0].rx_max == 17);
    CHECK(iso15693_vcd_sysinfo(&V, NULL, &s) == RF_OK);
    const uint8_t req0[2] = { 0x02, 0x2B };
    CHECK(frame_is(&F.log[1], req0, 2));
    uint8_t other[8];
    uid_msb(other, U1 + 1);
    CHECK(iso15693_vcd_sysinfo(&V, other, &s) == RF_NORESP);
    for (int k = 1; k < 8; k++) {   /* UIDs that differ from the card's only in byte k */
        uid_msb(other, U1 ^ (1ull << (8 * k + (k & 7))));
        CHECK(iso15693_vcd_sysinfo(&V, other, &s) == RF_NORESP);
    }
    /* an error answer: 01 xx -> RF_NAK with last_err; other error shapes -> RF_FRAMEERR */
    F.err_code = 0x03;
    F.err_len = 2;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_NAK && V.last_err == 0x03);
    F.err_len = 3;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_FRAMEERR && V.last_err == 0);
    F.err_len = 1;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_FRAMEERR && V.last_err == 0);
    F.err_len = 0;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_OK && V.last_err == 0);
    F.mode = M_BADCRC;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_CRCERR);
    F.mode = M_OVERSIZE;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_OVERFLOW);
    F.mode = M_ST_OVERFLOW;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_OVERFLOW);
    F.mode = M_EMPTY;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_NORESP);
    F.mode = M_SHORT;
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_FRAMEERR);
    F.mode = M_SAME_ALL;   /* a valid frame of the wrong shape */
    CHECK(iso15693_vcd_sysinfo(&V, uid, &s) == RF_FRAMEERR);
    F.mode = M_NORMAL;
    CHECK(iso15693_vcd_sysinfo(&V, uid, NULL) == RF_PARAM);
}

static void test_read(void)
{
    uint8_t out[64 * 32], sec[256];
    setup(1, &U1);
    const uint8_t *uid = F.card[0].uid;
    F.card[0].lock[1] = 0x81;   /* blocks 8 and 15 */
    /* 28 blocks -> 4 chunks of 8, 8, 8, 4 */
    memset(out, 0, sizeof out);
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, sizeof out, NULL) == RF_OK);
    CHECK(!memcmp(out, F.mem[0], 112) && F.calls == 4);
    const uint8_t r0[12] = { 0x22, 0x23, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0, 0x00, 0x07 };
    CHECK(frame_is(&F.log[0], r0, 12) && F.log[0].rx_max == 1 + 32 + 2 && F.log[0].wait == ISO15693_WAIT_T1);
    CHECK(F.log[1].f[10] == 8 && F.log[1].f[11] == 7 && F.log[2].f[10] == 16 && F.log[3].f[10] == 24 &&
          F.log[3].f[11] == 3 && F.log[3].rx_max == 1 + 16 + 2);
    /* with security status: per = 5, chunk 8 */
    F.calls = 0;
    memset(out, 0, sizeof out);
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, true, out, sizeof out, sec) == RF_OK);
    CHECK(!memcmp(out, F.mem[0], 112) && F.calls == 4 && F.log[0].f[0] == 0x62 && F.log[0].rx_max == 1 + 40 + 2);
    for (int i = 0; i < 28; i++) CHECK(sec[i] == ((i == 8 || i == 15) ? 1 : 0));
    CHECK(iso15693_vcd_read(&V, uid, 3, 2, 4, true, out, sizeof out, NULL) == RF_OK && !memcmp(out, F.mem[0] + 12, 8));
    /* non-addressed */
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, NULL, 5, 1, 4, false, out, 4, NULL) == RF_OK && !memcmp(out, F.mem[0] + 20, 4));
    const uint8_t rn[4] = { 0x02, 0x23, 0x05, 0x00 };
    CHECK(frame_is(&F.log[0], rn, 4));
    /* fallback to Read Single on 01 */
    F.no_readn = 1;
    F.calls = 0;
    memset(out, 0, sizeof out);
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, true, out, sizeof out, sec) == RF_OK);
    CHECK(!memcmp(out, F.mem[0], 112) && F.calls == 1 + 28);
    CHECK(F.log[0].f[1] == 0x23 && F.log[1].f[1] == 0x20 && F.log[1].n == 2 + 8 + 1 + 2 && F.log[1].rx_max == 1 + 5 + 2);
    CHECK(F.log[28].f[10] == 27);
    for (int i = 0; i < 28; i++) CHECK(sec[i] == ((i == 8 || i == 15) ? 1 : 0));
    /* ... and on 02; any other error is passed through (no fallback) */
    F.no_readn = ISO15693_ERR_FORMAT;
    F.calls = 0;
    memset(out, 0, sizeof out);
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, sizeof out, NULL) == RF_OK);
    CHECK(!memcmp(out, F.mem[0], 112) && F.calls == 1 + 28 && F.log[1].f[1] == 0x20 && F.log[28].f[1] == 0x20);
    F.no_readn = ISO15693_ERR_BLK_NA;
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, sizeof out, NULL) == RF_NAK && V.last_err == 0x10 &&
          F.calls == 1);
    F.no_readn = ISO15693_ERR_UNKNOWN;
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, sizeof out, NULL) == RF_NAK && V.last_err == 0x0F &&
          F.calls == 1);
    F.no_readn = 0;
    /* an error answer of 3 bytes is malformed: RF_FRAMEERR, no fallback */
    F.err_code = ISO15693_ERR_NOT_SUPP;
    F.err_len = 3;
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, sizeof out, NULL) == RF_FRAMEERR && V.last_err == 0 &&
          F.calls == 1);
    F.err_len = 2;
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, sizeof out, NULL) == RF_NAK && V.last_err == 0x01 &&
          F.calls == 2);   /* Read Multiple 01 -> Read Single, which answers 01 01 as well */
    F.err_len = 0;
    /* block size limits the chunk: 32 B + sec -> 1 block per Read Multiple; 13 x 4 B without sec */
    setup(1, &U1);
    F.card[0].bsize = 32;
    F.card[0].nblocks = 8;
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 8, 32, true, out, sizeof out, sec) == RF_OK && F.calls == 8);
    CHECK(!memcmp(out, F.mem[0], 256));
    F.card[0].bsize = 4;
    F.card[0].nblocks = 64;
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 64, 4, false, out, sizeof out, NULL) == RF_OK && F.calls == 8);
    /* bsize 26: with sec (per 27) 1 block per chunk (1 + 2 x 27 + 2 = 57 > 56), without (per 26) 2 blocks (55) */
    setup(1, &U1);
    F.card[0].bsize = 26;
    F.card[0].nblocks = 4;
    F.card[0].lock[0] = 0x04;
    F.calls = 0;
    memset(out, 0, sizeof out);
    CHECK(iso15693_vcd_read(&V, uid, 0, 4, 26, true, out, sizeof out, sec) == RF_OK && F.calls == 4);
    CHECK(!memcmp(out, F.mem[0], 104) && sec[0] == 0 && sec[2] == 1 && sec[3] == 0);
    for (int i = 0; i < 4; i++)
        CHECK(F.log[i].f[1] == 0x23 && F.log[i].f[10] == i && F.log[i].f[11] == 0 && F.log[i].rx_max == 1 + 27 + 2);
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 4, 26, false, out, sizeof out, NULL) == RF_OK && F.calls == 2);
    CHECK(F.log[0].f[11] == 1 && F.log[0].rx_max == 1 + 52 + 2 && F.log[1].f[10] == 2);
    /* errors */
    setup(1, &U1);
    CHECK(iso15693_vcd_read(&V, uid, 27, 2, 4, false, out, sizeof out, NULL) == RF_NAK && V.last_err == 0x10);
    CHECK(iso15693_vcd_read(&V, uid, 26, 2, 4, false, out, sizeof out, NULL) == RF_OK && V.last_err == 0);
    F.calls = 0;
    CHECK(iso15693_vcd_read(&V, uid, 0, 28, 4, false, out, 111, NULL) == RF_OVERFLOW && F.calls == 0);
    CHECK(iso15693_vcd_read(&V, uid, 0, 0, 4, false, out, sizeof out, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_read(&V, uid, 255, 2, 4, false, out, sizeof out, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_read(&V, uid, 0, 257, 4, false, out, sizeof out, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_read(&V, uid, 0, 1, 0, false, out, sizeof out, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_read(&V, uid, 0, 1, 33, false, out, sizeof out, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_read(&V, uid, 0, 1, 4, false, NULL, sizeof out, NULL) == RF_PARAM);
    CHECK(F.calls == 0);
    CHECK(iso15693_vcd_read(&V, uid, 0, 2, 8, false, out, sizeof out, NULL) == RF_FRAMEERR);   /* wrong bsize */
    F.mode = M_NORESP;
    CHECK(iso15693_vcd_read(&V, uid, 0, 2, 4, false, out, sizeof out, NULL) == RF_NORESP);
    F.mode = M_BADCRC;
    CHECK(iso15693_vcd_read(&V, uid, 0, 2, 4, false, out, sizeof out, NULL) == RF_CRCERR);
}

static void test_write(void)
{
    setup(1, &U1);
    const uint8_t *uid = F.card[0].uid;
    const uint8_t d[4] = { 0x11, 0x22, 0x33, 0x44 }, d2[4] = { 0x55, 0x66, 0x77, 0x88 };
    /* option 0: WAIT_WRITE, rx_max 4 */
    CHECK(iso15693_vcd_write(&V, uid, 5, d, 4, false) == RF_OK && !memcmp(F.mem[0] + 20, d, 4));
    CHECK(F.calls == 1 && F.log[0].wait == ISO15693_WAIT_WRITE && F.log[0].rx_max == 4 && F.log[0].n == 17);
    const uint8_t w0[15] = { 0x22, 0x21, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0, 0x05, 0x11, 0x22, 0x33, 0x44 };
    CHECK(frame_is(&F.log[0], w0, 15) && F.delays == 0);
    /* option 1: T1-window request (no answer), delay, lone EOF */
    F.calls = 0;
    CHECK(iso15693_vcd_write(&V, uid, 6, d2, 4, true) == RF_OK && !memcmp(F.mem[0] + 24, d2, 4));
    CHECK(F.calls == 2 && F.log[0].wait == ISO15693_WAIT_T1 && F.log[0].rx_max == 4 && F.log[0].f[0] == 0x62);
    CHECK(F.log[1].n == 0 && F.log[1].wait == ISO15693_WAIT_T1 && F.log[1].rx_max == 4);
    CHECK(F.delays == 1 && F.last_delay == ISO15693_VCD_OPT_EOF_DELAY_US && F.last_delay == 20000u);
    CHECK(F.vicc[0].pend_len == 0);
    /* non-addressed, the §3.2 write vector */
    F.calls = 0;
    CHECK(iso15693_vcd_write(&V, NULL, 5, d, 4, true) == RF_OK);
    const uint8_t w1[7] = { 0x42, 0x21, 0x05, 0x11, 0x22, 0x33, 0x44 };
    CHECK(frame_is(&F.log[0], w1, 7) && F.log[0].f[7] == 0xA1 && F.log[0].f[8] == 0x2A);
    /* errors: option 0 -> RF_NAK at once; option 1 with the error on the EOF -> RF_NAK, last_err 12 */
    F.card[0].lock[0] = 0x80;   /* block 7 */
    F.calls = 0;
    CHECK(iso15693_vcd_write(&V, uid, 7, d, 4, false) == RF_NAK && V.last_err == 0x12 && F.calls == 1);
    F.calls = 0;
    F.delays = 0;
    CHECK(iso15693_vcd_write(&V, uid, 7, d, 4, true) == RF_NAK && V.last_err == 0x12 && F.calls == 2 && F.delays == 1);
    CHECK(iso15693_vcd_write(&V, uid, 40, d, 4, true) == RF_NAK && V.last_err == 0x10);
    CHECK(iso15693_vcd_write(&V, uid, 3, d, 3, true) == RF_NAK && V.last_err == 0x02);
    /* option 1 with an immediate 01 12 -> RF_NAK, no EOF, no delay */
    F.immediate_err = 1;
    F.calls = 0;
    F.delays = 0;
    CHECK(iso15693_vcd_write(&V, uid, 7, d, 4, true) == RF_NAK && V.last_err == 0x12 && F.calls == 1 && F.delays == 0);
    F.immediate_err = 0;
    /* option 1 when the card answers 00 at once: success, no EOF */
    F.immediate_err = 2;
    F.calls = 0;
    F.delays = 0;
    CHECK(iso15693_vcd_write(&V, uid, 6, d, 4, true) == RF_OK && F.calls == 1 && F.delays == 0 &&
          !memcmp(F.mem[0] + 24, d, 4));
    F.immediate_err = 0;
    /* RF_OK with no bytes in the T1 window = no answer: the EOF follows */
    F.calls = 0;
    F.mode = M_EMPTY;
    CHECK(iso15693_vcd_write(&V, uid, 6, d, 4, true) == RF_NORESP && F.calls == 2);
    F.mode = M_NORMAL;
    /* the request is not for this card: no answer on the EOF -> RF_NORESP */
    uint8_t other[8];
    uid_msb(other, U1 + 1);
    CHECK(iso15693_vcd_write(&V, other, 6, d, 4, true) == RF_NORESP);
    CHECK(iso15693_vcd_write(&V, other, 6, d, 4, false) == RF_NORESP);
    /* transport faults on the request window abort without an EOF */
    F.mode = M_BADCRC;
    F.calls = 0;
    CHECK(iso15693_vcd_write(&V, uid, 6, d, 4, false) == RF_CRCERR);
    F.mode = M_HWERR;
    F.calls = 0;
    CHECK(iso15693_vcd_write(&V, uid, 6, d, 4, true) == RF_FIELD_OFF && F.calls == 1);
    F.mode = M_NORMAL;
    /* malformed error answers (the 4-byte window holds at most 2 bytes): a lone 01 -> RF_FRAMEERR (option 0, and
       option 1 on the EOF); a 3-byte error does not fit the window -> RF_OVERFLOW */
    F.err_code = 0x12;
    F.err_len = 1;
    CHECK(iso15693_vcd_write(&V, uid, 20, d, 4, false) == RF_FRAMEERR && V.last_err == 0);
    CHECK(iso15693_vcd_write(&V, uid, 20, d, 4, true) == RF_FRAMEERR && V.last_err == 0);
    CHECK(iso15693_vcd_lock(&V, uid, 20, false) == RF_FRAMEERR && V.last_err == 0);
    F.err_len = 3;
    CHECK(iso15693_vcd_write(&V, uid, 20, d, 4, false) == RF_OVERFLOW && V.last_err == 0);
    F.err_len = 2;
    CHECK(iso15693_vcd_lock(&V, uid, 20, false) == RF_NAK && V.last_err == 0x12);
    F.err_len = 0;
    /* delay hook optional */
    V.delay = NULL;
    CHECK(iso15693_vcd_write(&V, uid, 6, d2, 4, true) == RF_OK);
    V.delay = fake_delay;
    /* parameters */
    F.calls = 0;
    CHECK(iso15693_vcd_write(&V, uid, 6, NULL, 4, true) == RF_PARAM);
    CHECK(iso15693_vcd_write(&V, uid, 6, d, 0, true) == RF_PARAM);
    CHECK(iso15693_vcd_write(&V, uid, 6, d, 33, true) == RF_PARAM);
    CHECK(F.calls == 0);
    /* a 32-byte block fits a 64-byte request (2 + 8 + 1 + 32 + 2 = 45) */
    uint8_t big[32] = { 0 };
    setup(1, &U1);
    F.card[0].bsize = 32;
    F.card[0].nblocks = 8;
    CHECK(iso15693_vcd_write(&V, uid, 1, big, 32, false) == RF_OK && F.log[0].n == 45);
    /* lock, option 0 and 1 */
    setup(1, &U1);
    CHECK(iso15693_vcd_lock(&V, uid, 9, false) == RF_OK && F.card[0].lock[1] == 0x02);
    CHECK(iso15693_vcd_lock(&V, uid, 9, false) == RF_NAK && V.last_err == 0x11);
    F.calls = 0;
    CHECK(iso15693_vcd_lock(&V, uid, 10, true) == RF_OK && F.card[0].lock[1] == 0x06 && F.calls == 2);
    const uint8_t l1[11] = { 0x62, 0x22, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0, 0x0A };
    CHECK(frame_is(&F.log[0], l1, 11));
    CHECK(iso15693_vcd_lock(&V, uid, 10, true) == RF_NAK && V.last_err == 0x11);
    CHECK(iso15693_vcd_lock(&V, NULL, 11, false) == RF_OK && F.card[0].lock[1] == 0x0E);
    CHECK(iso15693_vcd_lock(NULL, uid, 11, false) == RF_PARAM);
}

static void test_simple(void)
{
    iso15693_inv_t out[4];
    uint32_t n, coll;
    setup(1, &U1);
    const uint8_t *uid = F.card[0].uid;
    /* stay quiet: WAIT_NONE, success without an answer */
    CHECK(iso15693_vcd_simple(&V, 0x02, uid) == RF_OK && F.vicc[0].state == ISO15693_ST_QUIET);
    CHECK(F.log[0].wait == ISO15693_WAIT_NONE && F.log[0].rx_max == 0);
    const uint8_t q[10] = { 0x22, 0x02, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };
    CHECK(frame_is(&F.log[0], q, 10) && F.log[0].f[10] == 0xAE && F.log[0].f[11] == 0xF9);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 4, &n, &coll) == RF_NORESP);
    /* RF_NORESP from a TX-only transfer is success as well; other errors are passed through */
    F.mode = M_NORESP;
    CHECK(iso15693_vcd_simple(&V, 0x02, uid) == RF_OK);
    F.mode = M_HWERR;
    CHECK(iso15693_vcd_simple(&V, 0x02, uid) == RF_FIELD_OFF);
    F.mode = M_NORMAL;
    /* reset to ready (addressed: a QUIET card processes it) */
    CHECK(iso15693_vcd_simple(&V, 0x26, uid) == RF_OK && F.vicc[0].state == ISO15693_ST_READY);
    CHECK(iso15693_vcd_inventory(&V, false, 0, 2, out, 4, &n, &coll) == RF_OK && n == 1);
    /* select */
    F.calls = 0;
    CHECK(iso15693_vcd_simple(&V, 0x25, uid) == RF_OK && F.vicc[0].state == ISO15693_ST_SELECTED);
    const uint8_t s[10] = { 0x22, 0x25, 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };
    CHECK(frame_is(&F.log[0], s, 10) && F.log[0].f[10] == 0x75 && F.log[0].f[11] == 0xE7);
    CHECK(F.log[0].wait == ISO15693_WAIT_T1 && F.log[0].rx_max == 4);
    uint8_t other[8];
    uid_msb(other, U1 + 1);
    CHECK(iso15693_vcd_simple(&V, 0x25, other) == RF_NORESP && F.vicc[0].state == ISO15693_ST_READY);
    for (int k = 1; k < 8; k++) {   /* UIDs that differ from the card's only in byte k */
        CHECK(iso15693_vcd_simple(&V, 0x25, uid) == RF_OK && F.vicc[0].state == ISO15693_ST_SELECTED);
        uid_msb(other, U1 ^ (1ull << (8 * k + (k & 7))));
        CHECK(iso15693_vcd_simple(&V, 0x25, other) == RF_NORESP && F.vicc[0].state == ISO15693_ST_READY);
    }
    F.err_code = 0x0F;
    F.err_len = 1;
    CHECK(iso15693_vcd_simple(&V, 0x26, uid) == RF_FRAMEERR && V.last_err == 0);
    F.err_len = 2;
    CHECK(iso15693_vcd_simple(&V, 0x26, uid) == RF_NAK && V.last_err == 0x0F);
    F.err_len = 0;
    /* non-addressed reset to ready */
    F.vicc[0].state = ISO15693_ST_SELECTED;
    CHECK(iso15693_vcd_simple(&V, 0x26, NULL) == RF_OK && F.vicc[0].state == ISO15693_ST_READY);
    /* parameters */
    F.calls = 0;
    CHECK(iso15693_vcd_simple(&V, 0x02, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_simple(&V, 0x25, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_simple(&V, 0x20, uid) == RF_PARAM);
    CHECK(iso15693_vcd_simple(NULL, 0x26, uid) == RF_PARAM);
    CHECK(F.calls == 0);
    F.mode = M_SAME_ALL;
    CHECK(iso15693_vcd_simple(&V, 0x26, uid) == RF_OVERFLOW);   /* a 12-byte answer in a 4-byte window */
}

static void test_raw(void)
{
    uint8_t rx[64];
    uint32_t rl = 99;
    setup(1, &U1);
    const uint8_t tx[2] = { 0x02, 0x2B };
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_OK && rl == 15 && rx[0] == 0 &&
          rx[1] == 0x0F && rx[12] == 0x1B);
    CHECK(F.log[0].rx_max == ISO15693_VCD_RX_MAX);
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, 15, &rl) == RF_OK && rl == 15 && F.log[1].rx_max == 17);
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, 14, &rl) == RF_OVERFLOW && rl == 0);
    /* an error answer is data */
    const uint8_t bad[3] = { 0x02, 0x20, 0x40 };
    CHECK(iso15693_vcd_raw(&V, bad, 3, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_OK && rl == 2 && rx[0] == 1 &&
          rx[1] == 0x10 && V.last_err == 0);
    /* option-1 write by hand: request, then a lone EOF (n == 0, tx NULL) */
    const uint8_t w[7] = { 0x42, 0x21, 0x05, 9, 9, 9, 9 };
    CHECK(iso15693_vcd_raw(&V, w, 7, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_NORESP);
    CHECK(iso15693_vcd_raw(&V, NULL, 0, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_OK && rl == 1 && rx[0] == 0);
    CHECK(F.mem[0][20] == 9);
    /* TX only */
    F.calls = 0;
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_NONE, NULL, 0, &rl) == RF_OK && rl == 0 && F.log[0].rx_max == 0);
    /* length guards: tx + CRC <= 64, never wrapping; no transport call */
    uint8_t big[70] = { 0x02, 0x99 };
    F.calls = 0;
    CHECK(iso15693_vcd_raw(&V, big, 63, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso15693_vcd_raw(&V, big, UINT32_MAX, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso15693_vcd_raw(&V, big, UINT32_MAX - 1u, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso15693_vcd_raw(&V, NULL, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_PARAM);
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, NULL, 4, &rl) == RF_PARAM);
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, 4, NULL) == RF_PARAM);
    CHECK(iso15693_vcd_raw(&V, tx, 2, 3, rx, 4, &rl) == RF_PARAM);
    CHECK(F.calls == 0);
    CHECK(iso15693_vcd_raw(&V, big, 62, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_OK && F.calls == 1 &&
          F.log[0].n == 64 && rl == 2 && rx[1] == 0x01);   /* unknown command 99 -> 01 01 */
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, UINT32_MAX, &rl) == RF_OK &&
          F.log[1].rx_max == ISO15693_VCD_RX_MAX);
    /* R-S2.1 fault modes */
    F.mode = M_OVERSIZE;
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_OVERFLOW && rl == 0);
    F.mode = M_ST_OVERFLOW;
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_OVERFLOW);
    F.mode = M_EMPTY;
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_NORESP);
    F.mode = M_SHORT;
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_FRAMEERR);
    F.mode = M_BADCRC;
    CHECK(iso15693_vcd_raw(&V, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_CRCERR);
    /* no transport */
    iso15693_vcd_t z;
    memset(&z, 0, sizeof z);
    CHECK(iso15693_vcd_raw(&z, tx, 2, ISO15693_WAIT_T1, rx, sizeof rx, &rl) == RF_PARAM);
    uint32_t n, coll;
    iso15693_inv_t out[2];
    CHECK(iso15693_vcd_inventory(&z, false, 0, 1, out, 2, &n, &coll) == RF_PARAM);
}

int main(void)
{
    CHECK(ISO15693_VCD_STACK == 61u && sizeof(((iso15693_vcd_t *)0)->stack) == 244u);
    test_inventory_basic();
    test_inventory_collisions();
    test_sysinfo();
    test_read();
    test_write();
    test_simple();
    test_raw();
    printf("test_iso15693_vcd: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
