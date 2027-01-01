// SPDX-License-Identifier: MIT
/* Host tests for src/iso15693/iso15693_vicc.[ch] (docs/m2c-iso15693-design.md §9.2, §13 S2): the mode-filter table x
 * every command x every state; b3 = 1 with cmd != 01 and cmd 01 with b3 = 0 silent; 1- and 16-slot inventory with
 * AFI and mask; slot counting over lone EOFs, round end on a new frame / frame error / reset; the low-rate 16-slot
 * slot answer; dual subcarrier (no answer; answer-free effects only); option-1 writes (ON_EOF, errors included,
 * memory written at commit, answer only on the next lone EOF, cancelled by any frame); lock semantics 10/11/12;
 * atomic Write Multiple; block-count edges (nb 0, first + nb + 1 = nblocks + 1, first 0xFF); answer caps (0F);
 * commit(false) of a NOW answer applies nothing; prepare / prepare_eof are const (memcmp of state before/after). */
#include <stdio.h>
#include <string.h>

#include "iso15693_vicc.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 80) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static const uint8_t UID[8] = { 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };   /* E004015012345678, slot 8 */
static const uint8_t OTHER[8] = { 0x77, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };

static uint8_t mem[ISO15693_VICC_BLOCKS_MAX * 4];
static iso15693_card_t card;
static iso15693_vicc_t v;
static int custom_calls;
static uint32_t custom_ret;

static uint32_t custom_fn(void *ctx, const iso15693_req_t *r, uint8_t *out, uint32_t max)
{
    (void)ctx;
    custom_calls++;
    if (custom_ret > max)
        return custom_ret;
    for (uint32_t i = 0; i < custom_ret; i++)
        out[i] = (uint8_t)(i == 0 ? 0x00 : r->cmd + i);
    return custom_ret;
}

static void setup_nb(uint8_t nblocks, uint8_t bsize, const uint8_t *uid)
{
    memset(&card, 0, sizeof card);
    memcpy(card.uid, uid, 8);
    card.dsfid = 0x00;
    card.afi = 0x00;
    card.ic_ref = 0x01;
    card.nblocks = nblocks;
    card.bsize = bsize;
    for (unsigned i = 0; i < sizeof mem; i++)
        mem[i] = (uint8_t)(i * 7u + 3u);
    card.mem = mem;
    CHECK(iso15693_vicc_init(&v, &card));
    custom_calls = 0;
    custom_ret = 0;
}
static void setup_n(uint8_t nblocks, const uint8_t *uid) { setup_nb(nblocks, 4, uid); }
static void setup(void) { setup_n(28, UID); }

static int hexb(const char *s, uint8_t *o)
{
    int n = 0;
    while (s && *s) {
        if (*s == ' ') { s++; continue; }
        unsigned x;
        if (sscanf(s, "%2x", &x) != 1) break;
        o[n++] = (uint8_t)x;
        s += 2;
    }
    return n;
}

/* request: flags cmd [uid] par (custom: mfg first via par) */
static uint32_t rq(uint8_t *b, uint8_t flags, uint8_t cmd, const uint8_t *uid, const char *par)
{
    uint8_t p[300];
    const int pn = hexb(par, p);
    const size_t n = iso15693_build_req(b, 300, flags, cmd, uid, p, (size_t)pn);
    if (!uid)
        b[0] = flags;   /* keep a caller's Address bit (malformed-request tests) */
    return (uint32_t)n;
}

typedef struct { iso15693_vicc_t v; iso15693_card_t c; uint8_t m[sizeof mem]; } snap_t;
static void snap(snap_t *s) { s->v = v; s->c = card; memcpy(s->m, mem, sizeof mem); }
static bool same(const snap_t *s)
{
    return !memcmp(&s->v, &v, sizeof v) && !memcmp(&s->c, &card, sizeof card) && !memcmp(s->m, mem, sizeof mem);
}

static void prep(const uint8_t *in, uint32_t n, iso15693_ans_t *a)
{
    snap_t s;
    snap(&s);
    memset(a, 0xA5, sizeof *a);
    iso15693_vicc_prepare(&v, in, n, a);
    CHECK(same(&s));   /* prepare is const */
}
static void xact(const uint8_t *in, uint32_t n, iso15693_ans_t *a, bool sent)
{
    prep(in, n, a);
    iso15693_vicc_commit(&v, in, n, a, sent);
}
/* the default engine: the answer is sent iff it is NOW */
static void go(const uint8_t *in, uint32_t n, iso15693_ans_t *a)
{
    prep(in, n, a);
    iso15693_vicc_commit(&v, in, n, a, a->kind == ISO15693_ANS_NOW);
}
static void go_req(iso15693_ans_t *a, uint8_t flags, uint8_t cmd, const uint8_t *uid, const char *par)
{
    uint8_t b[300];
    const uint32_t n = rq(b, flags, cmd, uid, par);
    prep(b, n, a);
    iso15693_vicc_commit(&v, b, n, a, a->kind == ISO15693_ANS_NOW);
}
static void eof(iso15693_ans_t *a)
{
    snap_t s;
    snap(&s);
    memset(a, 0x5A, sizeof *a);
    iso15693_vicc_prepare_eof(&v, a);
    CHECK(same(&s));
    iso15693_vicc_commit_eof(&v, a, a->kind == ISO15693_ANS_NOW);
}
static bool ans_is(const iso15693_ans_t *a, uint8_t kind, const char *hex)
{
    uint8_t w[200];
    const int n = hexb(hex, w);
    return a->kind == kind && a->len == (uint16_t)n && !memcmp(a->buf, w, (size_t)n);
}
static bool silent(const iso15693_ans_t *a) { return a->kind == ISO15693_ANS_NONE && a->len == 0; }

/* ---------------------------------------------------------------- mode filter table x commands x states */

enum { RK_PLAIN, RK_OURS, RK_OTHER, RK_SEL, RK_SEL_ADDR, RK_N };
static const uint8_t CMDS[] = { 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x02,
                                0xA0, 0x99 };

static const char *par_for(uint8_t cmd)
{
    switch (cmd) {
    case 0x20: return "01";
    case 0x21: return "02 AA BB CC DD";
    case 0x22: return "03";
    case 0x23: return "00 01";
    case 0x24: return "04 00 11 22 33 44";
    case 0x27: return "35";
    case 0x29: return "66";
    case 0x2C: return "00 03";
    case 0xA0: return "04 55";   /* own mfg (NXP) */
    default: return "";
    }
}

/* RK_OTHER runs once per UID byte k: a UID that differs from ours only in byte k (k = 0: OTHER) */
static void test_mode_filter(void)
{
    for (int st = 0; st < 3; st++)
        for (int rk = 0; rk < RK_N; rk++)
            for (int k = 0; k < (rk == RK_OTHER ? 8 : 1); k++)
            for (size_t ci = 0; ci < sizeof CMDS; ci++)
                for (int opt = 0; opt < 2; opt++) {
                    const uint8_t cmd = CMDS[ci];
                    uint8_t other_k[8];
                    memcpy(other_k, UID, 8);
                    other_k[k] = (uint8_t)(other_k[k] ^ (k == 0 ? 0x0F : 0x01u << (k - 1)));
                    if (k == 0) CHECK(!memcmp(other_k, OTHER, 8));
                    setup();
                    v.state = (uint8_t)st;
                    uint8_t fl = (uint8_t)(0x02 | (opt ? 0x40 : 0));
                    const uint8_t *uid = NULL;
                    if (rk == RK_OURS || rk == RK_SEL_ADDR) uid = UID;
                    if (rk == RK_OTHER) uid = other_k;
                    if (rk == RK_SEL || rk == RK_SEL_ADDR) fl |= 0x10;
                    /* table [std-check]: who processes */
                    bool proc;
                    if (rk == RK_OURS) proc = true;
                    else if (rk == RK_PLAIN) proc = st != ISO15693_ST_QUIET;
                    else if (rk == RK_SEL) proc = st == ISO15693_ST_SELECTED;
                    else proc = false;
                    iso15693_ans_t a;
                    go_req(&a, fl, cmd, uid, par_for(cmd));
                    /* commands that never answer even when processed: 02 always; 25 / 02 without Address */
                    bool answers = proc && cmd != 0x02 && !(cmd == 0x25 && !uid);
                    if (answers) {
                        const bool opt_eof = opt && (cmd == 0x21 || cmd == 0x22 || cmd == 0x24 ||
                                                     (cmd >= 0x27 && cmd <= 0x2A));
                        CHECK(a.kind == (opt_eof ? ISO15693_ANS_ON_EOF : ISO15693_ANS_NOW));
                        CHECK(a.ign == ISO15693_IGN_NONE && a.low_rate == 0);
                        if (cmd == 0x99 || cmd == 0xA0)
                            CHECK(ans_is(&a, a.kind, "01 01"));
                        else
                            CHECK(a.len >= 1 && a.buf[0] == 0x00);
                    } else {
                        CHECK(silent(&a));
                        CHECK(a.ign != ISO15693_IGN_NONE || (cmd == 0x02 && proc && uid));
                        if (rk == RK_OTHER) CHECK(a.ign == ISO15693_IGN_NOT_US);
                    }
                    /* state after */
                    uint8_t want = (uint8_t)st;
                    if (proc && cmd == 0x02 && uid) want = ISO15693_ST_QUIET;
                    if (proc && cmd == 0x25 && uid) want = ISO15693_ST_SELECTED;
                    if (proc && cmd == 0x26) want = ISO15693_ST_READY;
                    if (rk == RK_OTHER && cmd == 0x25 && st == ISO15693_ST_SELECTED) want = ISO15693_ST_READY;
                    CHECK(v.state == want);
                    /* effects only when processed */
                    if (!proc) {
                        CHECK(card.afi == 0 && card.dsfid == 0 && card.lock[0] == 0 && !card.afi_locked);
                        CHECK(mem[2 * 4] == (uint8_t)(2 * 4 * 7 + 3));
                    }
                    if (proc && cmd == 0x21) CHECK(!memcmp(mem + 8, "\xAA\xBB\xCC\xDD", 4));
                    if (proc && cmd == 0x27) CHECK(card.afi == 0x35);
                    if (proc && cmd == 0x22) CHECK(card.lock[0] == 0x08);
                }
}

/* ---------------------------------------------------------------- inventory */

static void test_inventory_1slot(void)
{
    iso15693_ans_t a;
    uint8_t b[16];
    setup();
    card.dsfid = 0x5D;
    uint32_t n = (uint32_t)iso15693_build_inventory(b, 0x02, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 5D 78 56 34 12 50 01 04 E0") && a.inv_slot == ISO15693_INV_NONE);
    CHECK(v.inv_slot == ISO15693_INV_NONE);
    /* SELECTED answers, QUIET does not */
    v.state = ISO15693_ST_SELECTED;
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW && v.state == ISO15693_ST_SELECTED);
    v.state = ISO15693_ST_QUIET;
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_NOT_US);
    /* AFI */
    setup();
    card.afi = 0x35;
    const struct { uint8_t afi; bool hit; } af[] = { { 0x00, true }, { 0x30, true }, { 0x35, true }, { 0x05, false },
                                                     { 0x40, false }, { 0x36, false } };
    for (size_t i = 0; i < sizeof af / sizeof af[0]; i++) {
        n = (uint32_t)iso15693_build_inventory(b, 0x02, true, true, af[i].afi, 0, NULL);
        go(b, n, &a);
        CHECK((a.kind == ISO15693_ANS_NOW) == af[i].hit);
    }
    /* without the AFI flag the AFI is not checked */
    n = (uint32_t)iso15693_build_inventory(b, 0x02, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW);
    /* mask */
    const uint8_t mk[8] = { 0x78, 0x56, 0x34, 0x12, 0x50, 0x01, 0x04, 0xE0 };
    for (uint8_t L = 0; L <= 64; L++) {
        n = (uint32_t)iso15693_build_inventory(b, 0x02, true, false, 0, L, mk);
        go(b, n, &a);
        CHECK(a.kind == ISO15693_ANS_NOW);
        if (L) {
            uint8_t bad[8];
            memcpy(bad, mk, 8);
            bad[(L - 1) >> 3] ^= (uint8_t)(1u << ((L - 1) & 7));
            n = (uint32_t)iso15693_build_inventory(b, 0x02, true, false, 0, L, bad);
            go(b, n, &a);
            CHECK(silent(&a) && a.ign == ISO15693_IGN_NOT_US);
        }
    }
    /* low rate */
    n = (uint32_t)iso15693_build_inventory(b, 0x00, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW && a.low_rate == 1);
    /* protocol extension / RFU */
    n = (uint32_t)iso15693_build_inventory(b, 0x0A, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
    n = (uint32_t)iso15693_build_inventory(b, 0x82, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW);
    /* option flag ignored by inventory */
    n = (uint32_t)iso15693_build_inventory(b, 0x42, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW);
}

static void run_round(const uint8_t *uid, uint8_t flags_base, uint8_t mask_len, const uint8_t *mask, int *slot_seen,
                      uint8_t *low_seen)
{
    iso15693_ans_t a;
    uint8_t b[16];
    *slot_seen = -1;
    setup_n(28, uid);
    const uint32_t n = (uint32_t)iso15693_build_inventory(b, flags_base, false, false, 0, mask_len, mask);
    go(b, n, &a);
    if (a.kind == ISO15693_ANS_NOW) { *slot_seen = 0; *low_seen = a.low_rate; }
    for (int s = 1; s < 16; s++) {
        eof(&a);
        if (a.kind == ISO15693_ANS_NOW) {
            CHECK(*slot_seen < 0);
            *slot_seen = s;
            *low_seen = a.low_rate;
            CHECK(a.len == 10 && a.buf[0] == 0 && !memcmp(a.buf + 2, uid, 8));
        }
    }
    eof(&a);   /* a 16th EOF: nothing */
    CHECK(silent(&a));
}

static void test_inventory_16slot(void)
{
    iso15693_ans_t a;
    uint8_t b[16];
    int seen;
    uint8_t low = 0xFF;
    run_round(UID, 0x02, 0, NULL, &seen, &low);
    CHECK(seen == 8 && low == 0);
    const uint8_t m4 = 0x08, m8 = 0x78;
    run_round(UID, 0x02, 4, &m4, &seen, &low);
    CHECK(seen == 7);
    run_round(UID, 0x02, 8, &m8, &seen, &low);
    CHECK(seen == 6);
    const uint8_t m4x = 0x09;
    run_round(UID, 0x02, 4, &m4x, &seen, &low);
    CHECK(seen == -1);
    /* every slot value */
    for (uint8_t s = 0; s < 16; s++) {
        uint8_t u[8];
        memcpy(u, UID, 8);
        u[0] = (uint8_t)((u[0] & 0xF0) | s);
        run_round(u, 0x02, 0, NULL, &seen, &low);
        CHECK(seen == s);
        if (s == 0) CHECK(v.inv_slot == ISO15693_INV_NONE);
    }
    /* low-rate 16-slot inventory: the slot-5 answer is low rate */
    uint8_t u5[8];
    memcpy(u5, UID, 8);
    u5[0] = 0x75;
    run_round(u5, 0x00, 0, NULL, &seen, &low);
    CHECK(seen == 5 && low == 1);
    /* the request itself: NONE with inv_slot, committed round */
    setup();
    uint32_t n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
    prep(b, n, &a);
    CHECK(silent(&a) && a.inv_slot == 8 && a.ign == ISO15693_IGN_NONE);
    iso15693_vicc_commit(&v, b, n, &a, false);   /* NONE: applies whatever sent says */
    CHECK(v.inv_slot == 8 && v.inv_cur == 0 && v.inv_low == 0);
    /* round end on a new frame */
    eof(&a); eof(&a); eof(&a);
    CHECK(v.inv_cur == 3);
    uint8_t r[16];
    n = rq(r, 0x02, 0x2B, NULL, "");
    go(r, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW && v.inv_slot == ISO15693_INV_NONE);
    for (int s = 0; s < 15; s++) { eof(&a); CHECK(silent(&a)); }
    /* ... also on a frame for another card, a frame that does not parse, and a late answer */
    const struct { const char *hex; } other[] = { { "22 20 77 56 34 12 50 01 04 E0 00" }, { "02" }, { "06 A0" },
                                                  { "02 01 00" } };
    for (size_t i = 0; i < sizeof other / sizeof other[0]; i++) {
        setup();
        n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
        go(b, n, &a);
        eof(&a);
        const int rn = hexb(other[i].hex, r);
        go(r, (uint32_t)rn, &a);
        CHECK(silent(&a) && v.inv_slot == ISO15693_INV_NONE);
    }
    setup();
    n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
    go(b, n, &a);
    n = rq(r, 0x02, 0x2B, NULL, "");
    xact(r, n, &a, false);                      /* late NOW: the new-frame rule still holds */
    CHECK(v.inv_slot == ISO15693_INV_NONE);
    /* round end on a frame error and on reset */
    n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
    go(b, n, &a);
    eof(&a);
    iso15693_vicc_frame_error(&v);
    CHECK(v.inv_slot == ISO15693_INV_NONE);
    for (int s = 0; s < 15; s++) { eof(&a); CHECK(silent(&a)); }
    go(b, n, &a);
    v.state = ISO15693_ST_SELECTED;
    iso15693_vicc_reset(&v);
    CHECK(v.inv_slot == ISO15693_INV_NONE && v.state == ISO15693_ST_READY && v.pend_len == 0);
    /* reset (field off) drops a pending option-1 answer: the next lone EOF is silent */
    n = rq(r, 0x42, 0x21, UID, "05 01 02 03 04");
    go(r, n, &a);
    CHECK(a.kind == ISO15693_ANS_ON_EOF && v.pend_len == 1);
    iso15693_vicc_reset(&v);
    CHECK(v.pend_len == 0);
    eof(&a);
    CHECK(silent(&a));
    n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
    /* a late slot answer ends the round too */
    go(b, n, &a);
    for (int s = 1; s < 8; s++) eof(&a);
    iso15693_vicc_prepare_eof(&v, &a);
    CHECK(a.kind == ISO15693_ANS_NOW);
    iso15693_vicc_commit_eof(&v, &a, false);
    CHECK(v.inv_slot == ISO15693_INV_NONE);
    /* a new 16-slot request restarts the count */
    go(b, n, &a);
    for (int s = 1; s < 5; s++) eof(&a);
    go(b, n, &a);
    for (int s = 1; s < 8; s++) { eof(&a); CHECK(silent(&a)); }
    eof(&a);
    CHECK(a.kind == ISO15693_ANS_NOW);
    /* lone EOF with nothing active */
    setup();
    eof(&a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_NONE);
}

static void test_b3_rules(void)
{
    iso15693_ans_t a;
    uint8_t b[32];
    int n;
    setup();
    card.on_custom = custom_fn;
    custom_ret = 3;
    /* b3 = 1 with cmd != 01: NXP Inventory Read style (A0 + mfg 04) -> silent, on_custom not called */
    n = hexb("06 A0 04 00", b);
    go(b, (uint32_t)n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT && custom_calls == 0);
    n = hexb("26 20 00 05", b);
    go(b, (uint32_t)n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
    /* cmd 01 with b3 = 0 -> silent, also addressed to us */
    n = hexb("02 01 00", b);
    go(b, (uint32_t)n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
    n = rq(b, 0x02, 0x01, UID, "00");
    go(b, (uint32_t)n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
    /* the same custom command without b3 is processed */
    n = rq(b, 0x02, 0xA0, NULL, "04 00");
    go(b, (uint32_t)n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 A1 A2") && custom_calls == 1);
    /* a request that does not parse */
    n = hexb("22 20 78 56", b);
    go(b, (uint32_t)n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
}

/* ---------------------------------------------------------------- dual subcarrier, low rate */

static void test_dual_sub(void)
{
    iso15693_ans_t a;
    uint8_t b[32];
    uint32_t n;
    /* inventory: no answer, no round */
    setup();
    n = (uint32_t)iso15693_build_inventory(b, 0x03, true, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_DUAL_SUB);
    n = (uint32_t)iso15693_build_inventory(b, 0x03, false, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_DUAL_SUB && a.inv_slot == ISO15693_INV_NONE &&
          v.inv_slot == ISO15693_INV_NONE);
    /* a dual-sub frame ends a running round */
    n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
    go(b, n, &a);
    CHECK(v.inv_slot == 8);
    n = rq(b, 0x03, 0x2B, NULL, "");
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_DUAL_SUB && v.inv_slot == ISO15693_INV_NONE);
    /* ... and drops a pending option answer */
    n = rq(b, 0x42, 0x21, UID, "05 01 02 03 04");
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_ON_EOF && v.pend_len == 1);
    n = rq(b, 0x03, 0x20, NULL, "00");
    go(b, n, &a);
    CHECK(silent(&a) && v.pend_len == 0);
    eof(&a);
    CHECK(silent(&a));
    /* 02 ours -> QUIET */
    setup();
    n = rq(b, 0x03, 0x02, UID, "");
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_DUAL_SUB && v.state == ISO15693_ST_QUIET);
    /* 25 other UID while SELECTED -> READY */
    v.state = ISO15693_ST_SELECTED;
    n = rq(b, 0x03, 0x25, OTHER, "");
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_DUAL_SUB && v.state == ISO15693_ST_READY);
    /* answer-tied effects are not applied: Select ours, Reset to ready, writes, locks */
    n = rq(b, 0x03, 0x25, UID, "");
    go(b, n, &a);
    CHECK(silent(&a) && v.state == ISO15693_ST_READY);
    v.state = ISO15693_ST_QUIET;
    n = rq(b, 0x03, 0x26, UID, "");
    go(b, n, &a);
    CHECK(silent(&a) && v.state == ISO15693_ST_QUIET);
    v.state = ISO15693_ST_READY;
    const uint8_t before = mem[20];
    n = rq(b, 0x03, 0x21, NULL, "05 01 02 03 04");
    go(b, n, &a);
    CHECK(silent(&a) && mem[20] == before);
    n = rq(b, 0x43, 0x21, NULL, "05 01 02 03 04");   /* option 1 as well */
    go(b, n, &a);
    CHECK(silent(&a) && mem[20] == before && v.pend_len == 0);
    n = rq(b, 0x03, 0x22, NULL, "05");
    go(b, n, &a);
    CHECK(silent(&a) && card.lock[0] == 0);
    n = rq(b, 0x03, 0x27, NULL, "44");
    go(b, n, &a);
    CHECK(silent(&a) && card.afi == 0);
    /* not for us: still counted as dual sub */
    n = rq(b, 0x03, 0x20, OTHER, "00");
    go(b, n, &a);
    CHECK(silent(&a) && a.ign == ISO15693_IGN_DUAL_SUB);
    /* low-rate flag: answer at low rate, also for errors */
    n = rq(b, 0x00, 0x20, NULL, "00");
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_NOW && a.low_rate == 1 && a.len == 5);
    n = rq(b, 0x00, 0x20, NULL, "40");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10") && a.low_rate == 1);
    n = rq(b, 0x02, 0x20, NULL, "00");
    go(b, n, &a);
    CHECK(a.low_rate == 0);
}

/* ---------------------------------------------------------------- writes, locks, option flag */

static void test_option_writes(void)
{
    iso15693_ans_t a;
    uint8_t b[64];
    uint32_t n;
    setup();
    /* option 0: NOW, written at commit */
    n = rq(b, 0x02, 0x21, UID, "05 11 22 33 44");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && !memcmp(mem + 20, "\x11\x22\x33\x44", 4));
    /* option 1: ON_EOF, written at commit, answer only on the next lone EOF */
    n = rq(b, 0x42, 0x21, UID, "06 55 66 77 88");
    prep(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "00"));
    CHECK(mem[24] != 0x55);
    iso15693_vicc_commit(&v, b, n, &a, false);   /* ON_EOF: applies whatever sent says */
    CHECK(!memcmp(mem + 24, "\x55\x66\x77\x88", 4) && v.pend_len == 1 && v.pend_low == 0);
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && a.low_rate == 0 && v.pend_len == 0);
    eof(&a);
    CHECK(silent(&a));
    /* cancelled by any frame (memory stays written) */
    n = rq(b, 0x42, 0x21, UID, "07 01 01 01 01");
    go(b, n, &a);
    CHECK(v.pend_len == 1 && mem[28] == 0x01);
    uint8_t r[16];
    const uint32_t rn = rq(r, 0x22, 0x20, OTHER, "00");
    go(r, rn, &a);
    CHECK(silent(&a) && v.pend_len == 0);
    eof(&a);
    CHECK(silent(&a) && mem[28] == 0x01);
    /* ... and by a frame error */
    go(b, n, &a);
    iso15693_vicc_frame_error(&v);
    eof(&a);
    CHECK(silent(&a));
    /* commit_eof clears the pending answer whatever sent says */
    go(b, n, &a);
    iso15693_vicc_prepare_eof(&v, &a);
    CHECK(a.kind == ISO15693_ANS_NOW);
    iso15693_vicc_commit_eof(&v, &a, false);
    CHECK(v.pend_len == 0);
    /* low-rate option write: the EOF answer is low rate */
    n = rq(b, 0x40, 0x21, UID, "07 02 02 02 02");
    go(b, n, &a);
    CHECK(a.kind == ISO15693_ANS_ON_EOF && a.low_rate == 1);
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && a.low_rate == 1);
    /* option 1 with an error -> ON_EOF error (10 / 11 / 12 / 02), nothing written */
    n = rq(b, 0x42, 0x21, UID, "1C 01 02 03 04");      /* block 28 of 28 */
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "01 10"));
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    n = rq(b, 0x42, 0x22, UID, "09");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "00") && card.lock[1] == 0x02);
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00"));
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "01 11"));
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 11"));
    const uint8_t m36 = mem[36];
    n = rq(b, 0x42, 0x21, UID, "09 01 02 03 04");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "01 12") && mem[36] == m36);
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 12"));
    n = rq(b, 0x42, 0x21, UID, "09 01 02 03");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "01 02"));
    eof(&a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    /* option 1 on write multiple / AFI / DSFID */
    n = rq(b, 0x42, 0x24, UID, "0A 01 A1 A2 A3 A4 B1 B2 B3 B4");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "00") && !memcmp(mem + 40, "\xA1\xA2\xA3\xA4\xB1\xB2\xB3\xB4", 8));
    n = rq(b, 0x42, 0x27, UID, "21");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "00") && card.afi == 0x21);
    n = rq(b, 0x42, 0x2A, UID, "");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "00") && card.dsfid_locked);
    n = rq(b, 0x42, 0x29, UID, "01");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "01 12") && card.dsfid == 0);
    /* the option flag is ignored where the command does not define it */
    const uint8_t plain[] = { 0x25, 0x26, 0x2B, 0x2C };
    for (size_t i = 0; i < sizeof plain; i++) {
        n = rq(b, 0x42, plain[i], UID, plain[i] == 0x2C ? "00 00" : "");
        go(b, n, &a);
        CHECK(a.kind == ISO15693_ANS_NOW && a.buf[0] == 0x00);
    }
    /* protocol extension -> 02, also ON_EOF for an option-1 write */
    n = rq(b, 0x0A, 0x20, UID, "00");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    n = rq(b, 0x4A, 0x21, UID, "00 01 02 03 04");
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_ON_EOF, "01 02"));
}

static void test_locks(void)
{
    iso15693_ans_t a;
    uint8_t b[300];
    uint32_t n;
    setup();
    go_req(&a, 0x02, 0x22, NULL, "03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.lock[0] == 0x08);
    go_req(&a, 0x02, 0x22, NULL, "03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 11"));
    go_req(&a, 0x02, 0x21, NULL, "03 00 00 00 00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 12") && mem[12] == (uint8_t)(12 * 7 + 3));
    go_req(&a, 0x02, 0x22, NULL, "1C");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x22, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x22, NULL, "03 00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    /* security status */
    go_req(&a, 0x42, 0x20, NULL, "03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 01 57 5E 65 6C"));
    go_req(&a, 0x42, 0x20, NULL, "02");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 00 3B 42 49 50"));
    go_req(&a, 0x02, 0x20, NULL, "03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 57 5E 65 6C"));
    go_req(&a, 0x02, 0x2C, NULL, "02 02");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 00 01 00"));
    go_req(&a, 0x42, 0x23, NULL, "02 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 00 3B 42 49 50 01 57 5E 65 6C"));
    go_req(&a, 0x02, 0x23, NULL, "02 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 3B 42 49 50 57 5E 65 6C"));
    /* atomic Write Multiple: blocks 2..4 with 3 locked -> 12, nothing written */
    go_req(&a, 0x02, 0x24, NULL, "02 02 01 01 01 01 02 02 02 02 03 03 03 03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 12") && mem[8] == (uint8_t)(8 * 7 + 3) && mem[16] == (uint8_t)(16 * 7 + 3));
    go_req(&a, 0x02, 0x24, NULL, "04 02 01 01 01 01 02 02 02 02 03 03 03 03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && mem[16] == 1 && mem[20] == 2 && mem[24] == 3 && mem[27] == 3);
    go_req(&a, 0x02, 0x24, NULL, "04 02 01 01 01 01 02 02 02 02 03 03 03");     /* count / length mismatch */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x24, NULL, "04");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x24, NULL, "1A 01 01 01 01 01 02 02 02 02");              /* 26 + 2 = 28: OK */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00"));
    go_req(&a, 0x02, 0x24, NULL, "1B 01 01 01 01 01 02 02 02 02");              /* 27 + 2 = 29 > 28 */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    /* write multiple: nb 0 = one block */
    go_req(&a, 0x02, 0x24, NULL, "05 00 0A 0B 0C 0D");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && !memcmp(mem + 20, "\x0A\x0B\x0C\x0D", 4));
    /* AFI / DSFID */
    go_req(&a, 0x02, 0x27, NULL, "35");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.afi == 0x35);
    go_req(&a, 0x02, 0x28, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.afi_locked);
    go_req(&a, 0x02, 0x27, NULL, "36");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 12") && card.afi == 0x35);
    go_req(&a, 0x02, 0x28, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 11"));
    go_req(&a, 0x02, 0x29, NULL, "4D");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.dsfid == 0x4D);
    go_req(&a, 0x02, 0x2A, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.dsfid_locked);
    go_req(&a, 0x02, 0x29, NULL, "4E");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 12") && card.dsfid == 0x4D);
    go_req(&a, 0x02, 0x2A, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 11"));
    go_req(&a, 0x02, 0x27, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x28, NULL, "00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x2B, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 0F 78 56 34 12 50 01 04 E0 4D 35 1B 03 01"));
    /* AFI now 0x35: inventory with AFI 0x30 answers, 0x20 does not */
    n = (uint32_t)iso15693_build_inventory(b, 0x02, true, true, 0x30, 0, NULL);
    go(b, n, &a);
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 4D 78 56 34 12 50 01 04 E0"));
    n = (uint32_t)iso15693_build_inventory(b, 0x02, true, true, 0x20, 0, NULL);
    go(b, n, &a);
    CHECK(silent(&a));
}

static void test_block_counts(void)
{
    iso15693_ans_t a;
    setup();
    go_req(&a, 0x02, 0x23, NULL, "00 00");    /* nb 0x00 = one block */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 03 0A 11 18"));
    go_req(&a, 0x02, 0x2C, NULL, "00 00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 00"));
    go_req(&a, 0x02, 0x23, NULL, "18 03");    /* 24 + 4 = 28: OK */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 17);
    go_req(&a, 0x02, 0x23, NULL, "19 03");    /* first + nb + 1 = nblocks + 1 */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x2C, NULL, "19 03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x2C, NULL, "18 03");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 00 00 00 00"));
    go_req(&a, 0x02, 0x23, NULL, "FF FF");    /* no 8-bit wrap */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x23, NULL, "FF 00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x23, NULL, "01 FF");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x2C, NULL, "FF FF");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x24, NULL, "FF 00 01 02 03 04");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x20, NULL, "FF");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x20, NULL, "1B");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 5);
    go_req(&a, 0x02, 0x23, NULL, "00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x23, NULL, "00 00 00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x20, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    go_req(&a, 0x02, 0x2B, NULL, "00");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 02"));
    /* read-multiple cap: 28 blocks + sec = 141 B: OK at high rate, 0F at low rate */
    go_req(&a, 0x42, 0x23, NULL, "00 1B");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 141 && a.buf[0] == 0x00 && a.buf[1] == 0x00 && a.buf[2] == 3);
    go_req(&a, 0x40, 0x23, NULL, "00 1B");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F") && a.low_rate == 1);
    go_req(&a, 0x00, 0x23, NULL, "00 08");    /* 1 + 9 * 4 = 37 <= 38 */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 37 && a.low_rate == 1);
    go_req(&a, 0x00, 0x23, NULL, "00 09");    /* 41 > 38 */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    go_req(&a, 0x00, 0x2C, NULL, "00 1B");    /* 29 <= 38 */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 29);
    /* 64-block card: 64 x 4 + 1 = 257 > 160 */
    setup_n(64, UID);
    go_req(&a, 0x02, 0x23, NULL, "00 3F");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    go_req(&a, 0x02, 0x23, NULL, "00 26");    /* 39 x 4 + 1 = 157 */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 157);
    go_req(&a, 0x02, 0x23, NULL, "00 27");    /* 161 */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    go_req(&a, 0x02, 0x2C, NULL, "00 3F");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 65);
    go_req(&a, 0x02, 0x22, NULL, "3F");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.lock[7] == 0x80);
    go_req(&a, 0x02, 0x2C, NULL, "3E 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 00 01"));
    go_req(&a, 0x02, 0x22, NULL, "40");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    /* exactly at the cap: low rate 2C 37 blocks = 1 + 37 = 38 B OK, 38 blocks 0F */
    go_req(&a, 0x00, 0x2C, NULL, "00 24");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 38 && a.low_rate == 1 && a.buf[0] == 0x00);
    go_req(&a, 0x00, 0x2C, NULL, "00 25");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    go_req(&a, 0x02, 0x2C, NULL, "00 3F");    /* 65 at high rate: no cap */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 65);
    /* high rate, bsize 3: 23 53 blocks = 1 + 159 = 160 B OK, 54 blocks = 163 0F; with sec 1 + 39 x 4 = 157 */
    setup_nb(64, 3, UID);
    go_req(&a, 0x02, 0x23, NULL, "00 34");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 160 && a.buf[0] == 0x00 && !memcmp(a.buf + 1, mem, 159));
    go_req(&a, 0x02, 0x23, NULL, "00 35");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    go_req(&a, 0x02, 0x23, NULL, "0B 34");    /* blocks 11..63 */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 160 && !memcmp(a.buf + 1, mem + 33, 159));
    go_req(&a, 0x02, 0x2B, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 0F 78 56 34 12 50 01 04 E0 00 00 3F 02 01"));
    /* [O-S4.8] an 80-block (SLIX2-class) card: lock bitmap byte 9, sysinfo 4F, 2C over all 80 blocks (81 B) at
     * the high rate, Read Multiple of all 80 (321 B) -> 0F, block 80 -> 10 */
    setup_n(80, UID);
    CHECK(sizeof card.lock == 10u);
    go_req(&a, 0x02, 0x22, NULL, "4F");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.lock[9] == 0x80);
    go_req(&a, 0x02, 0x22, NULL, "50");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x20, NULL, "50");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x2C, NULL, "00 4F");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 81 && a.buf[80] == 1 && a.buf[79] == 0);
    go_req(&a, 0x02, 0x2C, NULL, "01 4F");   /* first + count = 81 > 80 */
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 10"));
    go_req(&a, 0x02, 0x23, NULL, "00 4F");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    go_req(&a, 0x42, 0x23, NULL, "40 0F");   /* blocks 64..79 + sec: 1 + 16 x 5 = 81 */
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 81 && a.buf[76] == 1 && a.buf[71] == 0 && !memcmp(a.buf + 77, mem + 79 * 4, 4));
    go_req(&a, 0x02, 0x2B, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 0F 78 56 34 12 50 01 04 E0 00 00 4F 03 01"));
}

/* card geometry: iso15693_card_ok / init, and the tag path never serves an invalid card */
static void test_geometry(void)
{
    static uint8_t big[ISO15693_VICC_BLOCKS_MAX * ISO15693_VICC_BSIZE_MAX];
    iso15693_ans_t a;
    uint8_t b[300];
    uint32_t n;
    setup();
    CHECK(iso15693_card_ok(&card));
    CHECK(!iso15693_card_ok(NULL));
    const struct { uint8_t nb, bs; bool ok; } g[] = {
        { 1, 1, true }, { 64, 32, true }, { 64, 1, true }, { 1, 32, true }, { 0, 4, false }, { 65, 4, true },
        { 80, 32, true }, { 80, 1, true }, { 81, 4, false },   /* [O-S4.8] BLOCKS_MAX 80 */
        { 100, 4, false }, { 255, 4, false }, { 28, 0, false }, { 28, 33, false }, { 28, 255, false },
    };
    for (size_t i = 0; i < sizeof g / sizeof g[0]; i++) {
        setup();
        card.nblocks = g[i].nb;
        card.bsize = g[i].bs;
        card.mem = big;
        memset(big, 0x5C, sizeof big);
        CHECK(iso15693_card_ok(&card) == g[i].ok);
        v.state = ISO15693_ST_SELECTED;
        v.pend_len = 1;
        CHECK(iso15693_vicc_init(&v, &card) == g[i].ok);
        CHECK(v.card == &card && v.state == ISO15693_ST_READY && v.pend_len == 0 && v.inv_slot == ISO15693_INV_NONE);
        /* lock the last block (or block 99), read single, read multiple, sysinfo, inventory */
        const uint8_t last = (uint8_t)(g[i].nb > 100 ? 99 : (g[i].nb ? g[i].nb - 1 : 0));
        n = rq(b, 0x02, 0x22, NULL, "00");
        b[2] = last;
        go(b, n, &a);
        if (g[i].ok) {
            CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && ((card.lock[last >> 3] >> (last & 7)) & 1));
        } else {
            CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
            static const uint8_t zl[sizeof card.lock];
            CHECK(card.mem == big && !memcmp(card.lock, zl, sizeof zl));
        }
        go_req(&a, 0x42, 0x20, NULL, "00");
        if (g[i].ok) CHECK(a.kind == ISO15693_ANS_NOW && a.len == 2u + g[i].bs && a.buf[2] == 0x5C);
        else CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
        go_req(&a, 0x02, 0x2B, UID, "");
        if (g[i].ok) CHECK(a.kind == ISO15693_ANS_NOW && a.buf[12] == g[i].nb - 1 && a.buf[13] == g[i].bs - 1);
        else CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
        n = (uint32_t)iso15693_build_inventory(b, 0x02, true, false, 0, 0, NULL);
        go(b, n, &a);
        if (g[i].ok) CHECK(a.kind == ISO15693_ANS_NOW);
        else CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
    }
    /* mem NULL */
    setup();
    card.mem = NULL;
    CHECK(!iso15693_card_ok(&card) && !iso15693_vicc_init(&v, &card));
    go_req(&a, 0x02, 0x20, NULL, "00");
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT);
    /* a card made invalid after init is not served either (M3 image loader) */
    setup();
    card.nblocks = 100;
    go_req(&a, 0x02, 0x22, NULL, "63");
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT && card.mem == mem);
    /* ... and commit applies no effect to it, even from an answer record prepared earlier */
    memset(&a, 0, sizeof a);
    a.kind = ISO15693_ANS_NONE;
    a.next_state = ISO15693_ST_READY;
    a.inv_slot = ISO15693_INV_NONE;
    a.eff = ISO15693_EFF_LOCK;
    a.eff_blk = 99;
    a.eff_cnt = 1;
    iso15693_vicc_commit(&v, b, 3, &a, true);
    CHECK(card.mem == mem && !memcmp(card.lock, "\0\0\0\0\0\0\0\0", 8));
    a.eff = ISO15693_EFF_WRITE;
    a.eff_blk = 0;
    a.eff_off = 0;
    card.bsize = 0;
    const uint8_t w4[4] = { 1, 2, 3, 4 };
    iso15693_vicc_commit(&v, w4, 4, &a, true);
    card.bsize = 33;
    iso15693_vicc_commit(&v, w4, 4, &a, true);
    a.eff = ISO15693_EFF_WRITE_AFI;
    a.eff_val = 0x77;
    iso15693_vicc_commit(&v, w4, 4, &a, true);
    CHECK(mem[0] == 3 && card.afi == 0);
    card.bsize = 4;
    card.nblocks = 28;
    go_req(&a, 0x02, 0x22, NULL, "1B");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && card.lock[3] == 0x08);
}

static void test_commit_rules(void)
{
    iso15693_ans_t a;
    uint8_t b[64];
    uint32_t n;
    setup();
    /* a late NOW applies nothing */
    n = rq(b, 0x02, 0x25, UID, "");
    xact(b, n, &a, false);
    CHECK(a.kind == ISO15693_ANS_NOW && v.state == ISO15693_ST_READY);
    xact(b, n, &a, true);
    CHECK(v.state == ISO15693_ST_SELECTED);
    n = rq(b, 0x02, 0x21, UID, "00 01 02 03 04");
    xact(b, n, &a, false);
    CHECK(mem[0] == 3);
    n = rq(b, 0x02, 0x22, UID, "00");
    xact(b, n, &a, false);
    CHECK(card.lock[0] == 0);
    n = rq(b, 0x02, 0x27, UID, "11");
    xact(b, n, &a, false);
    CHECK(card.afi == 0);
    n = rq(b, 0x02, 0x26, UID, "");
    xact(b, n, &a, false);
    CHECK(v.state == ISO15693_ST_SELECTED);
    /* 1-slot or slot-0 inventory late: no round */
    n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 4, (const uint8_t *)"\x08");   /* slot 7 */
    xact(b, n, &a, false);
    CHECK(v.inv_slot == 7);   /* NONE: applied whatever sent says */
    uint8_t u0[8];
    memcpy(u0, UID, 8);
    u0[0] = 0x70;
    setup_n(28, u0);
    n = (uint32_t)iso15693_build_inventory(b, 0x02, false, false, 0, 0, NULL);
    xact(b, n, &a, false);
    CHECK(a.kind == ISO15693_ANS_NOW && v.inv_slot == ISO15693_INV_NONE);
    xact(b, n, &a, true);
    CHECK(v.inv_slot == 0);
    eof(&a);
    CHECK(silent(&a) && v.inv_slot == ISO15693_INV_NONE);
    /* Select ours from QUIET; select-flag requests then work */
    setup();
    v.state = ISO15693_ST_QUIET;
    go_req(&a, 0x02, 0x20, NULL, "00");
    CHECK(silent(&a));
    go_req(&a, 0x02, 0x25, UID, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && v.state == ISO15693_ST_SELECTED);
    go_req(&a, 0x12, 0x20, NULL, "00");
    CHECK(a.kind == ISO15693_ANS_NOW);
    go_req(&a, 0x02, 0x20, NULL, "00");
    CHECK(a.kind == ISO15693_ANS_NOW);
    go_req(&a, 0x02, 0x26, NULL, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && v.state == ISO15693_ST_READY);
    go_req(&a, 0x12, 0x20, NULL, "00");
    CHECK(silent(&a));
    /* stay quiet: never answers; non-addressed stay quiet ignored */
    go_req(&a, 0x02, 0x02, NULL, "");
    CHECK(silent(&a) && a.ign == ISO15693_IGN_FORMAT && v.state == ISO15693_ST_READY);
    go_req(&a, 0x02, 0x02, UID, "00");
    CHECK(silent(&a) && v.state == ISO15693_ST_READY);
    go_req(&a, 0x02, 0x02, UID, "");
    CHECK(silent(&a) && a.ign == ISO15693_IGN_NONE && v.state == ISO15693_ST_QUIET);
    go_req(&a, 0x02, 0x26, UID, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00") && v.state == ISO15693_ST_READY);
    /* RFU bit ignored */
    go_req(&a, 0x82, 0x20, NULL, "00");
    CHECK(a.kind == ISO15693_ANS_NOW);
    /* sysinfo of the §3.2 vector */
    go_req(&a, 0x02, 0x2B, UID, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 0F 78 56 34 12 50 01 04 E0 00 00 1B 03 01"));
    iso14b_crc_append(a.buf, a.len);
    CHECK(a.buf[15] == 0x2C && a.buf[16] == 0xE2);
}

static void test_custom(void)
{
    iso15693_ans_t a;
    setup();
    go_req(&a, 0x02, 0xA5, NULL, "04 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 01"));   /* own mfg, no hook */
    go_req(&a, 0x02, 0xA5, NULL, "07 01");
    CHECK(silent(&a) && a.ign == ISO15693_IGN_NOT_US);   /* foreign mfg */
    go_req(&a, 0x02, 0xA5, UID, "04 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 01"));
    card.on_custom = custom_fn;
    custom_ret = 4;
    go_req(&a, 0x02, 0xA5, NULL, "04 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "00 A6 A7 A8") && custom_calls == 1);
    custom_ret = 0;
    go_req(&a, 0x02, 0xA5, NULL, "04 01");
    CHECK(silent(&a) && custom_calls == 2);
    custom_ret = 39;
    go_req(&a, 0x00, 0xA5, NULL, "04 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    custom_ret = 38;
    go_req(&a, 0x00, 0xA5, NULL, "04 01");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 38);
    custom_ret = 160;
    go_req(&a, 0x02, 0xA5, NULL, "04 01");
    CHECK(a.kind == ISO15693_ANS_NOW && a.len == 160);
    custom_ret = 500;
    go_req(&a, 0x02, 0xA5, NULL, "04 01");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 0F"));
    const int c0 = custom_calls;
    v.state = ISO15693_ST_QUIET;
    go_req(&a, 0x02, 0xA5, NULL, "04 01");
    CHECK(silent(&a) && custom_calls == c0);
    /* unknown command: 01 01 when for us, else silent */
    go_req(&a, 0x02, 0x99, UID, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 01"));
    go_req(&a, 0x02, 0x99, NULL, "");
    CHECK(silent(&a));
    go_req(&a, 0x02, 0x30, UID, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 01"));
    go_req(&a, 0x02, 0x00, UID, "");
    CHECK(ans_is(&a, ISO15693_ANS_NOW, "01 01"));
}

/* random frames never break the const / bounds contract */
static void test_fuzz(void)
{
    uint32_t x = 0xBADC0DEu;
    for (int it = 0; it < 200000; it++) {
        if (it % 1000 == 0) {
            setup();
            card.on_custom = (it & 1000) ? custom_fn : NULL;
            custom_ret = (uint32_t)(it % 7);
        }
        uint8_t b[64];
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;
        const uint32_t n = 1u + x % 30u;
        for (uint32_t i = 0; i < n; i++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            b[i] = (uint8_t)x;
        }
        if (x & 0x100) b[1] = (uint8_t)(0x20 + (x >> 9) % 13u);
        if (x & 0x200) { b[0] = (uint8_t)((b[0] & ~0x20u) | 0x20u); memcpy(b + 2, UID, n > 10 ? 8 : 0); }
        iso15693_ans_t a;
        if (x & 0x400) {
            eof(&a);
        } else {
            xact(b, n, &a, (x >> 11) & 1);
        }
        CHECK(a.len <= (a.low_rate ? ISO15693_VICC_TX_MAX_LOW : ISO15693_VICC_TX_MAX));
        CHECK(a.kind != ISO15693_ANS_ON_EOF || a.len <= 2);
        CHECK(v.state <= ISO15693_ST_SELECTED && v.pend_len <= 2);
        CHECK(v.inv_slot == ISO15693_INV_NONE || (v.inv_slot < 16 && v.inv_cur < 16));
    }
}

int main(void)
{
    test_mode_filter();
    test_inventory_1slot();
    test_inventory_16slot();
    test_b3_rules();
    test_dual_sub();
    test_option_writes();
    test_locks();
    test_block_counts();
    test_geometry();
    test_commit_rules();
    test_custom();
    test_fuzz();
    printf("test_iso15693_vicc: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
