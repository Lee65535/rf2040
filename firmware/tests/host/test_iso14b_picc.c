// SPDX-License-Identifier: MIT
/* Host tests for src/iso14b/iso14b_picc.c (docs/m2c-iso14b-design.md §9.2): the state-machine corpus. The slot draw
 * is checked against an independent xorshift32 model. */
#include <stdio.h>
#include <string.h>

#include "iso14b_china2.h"
#include "iso14b_picc.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint32_t model_next(uint32_t x)
{
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}

static const uint8_t PUPI[4] = { 0xA1, 0xB2, 0xC3, 0xD4 };

static uint32_t hook_calls, hook_len;
static uint8_t hook_last[80];
static uint32_t hook(void *ctx, const uint8_t *in, uint32_t n, uint8_t *out, uint32_t max)
{
    (void)ctx;
    hook_calls++;
    memcpy(hook_last, in, n < sizeof hook_last ? n : sizeof hook_last);
    uint32_t l = hook_len;
    for (uint32_t i = 0; i < l && i < max; i++)
        out[i] = (uint8_t)(0x40 + i);
    return l;
}

/* feed one frame, commit as sent */
static iso14b_ans_t step_s(iso14b_picc_t *p, const uint8_t *f, uint32_t n, bool sent)
{
    iso14b_ans_t a;
    memset(&a, 0xEE, sizeof a);
    iso14b_picc_prepare(p, f, n, &a);
    iso14b_picc_commit(p, &a, sent);
    return a;
}
#define STEP(p, ...) step_s(p, (const uint8_t[]){ __VA_ARGS__ }, sizeof((const uint8_t[]){ __VA_ARGS__ }), true)

static iso14b_ans_t reqb(iso14b_picc_t *p, uint8_t afi, uint8_t ne, bool wupb)
{
    uint8_t b[3];
    iso14b_build_reqb(b, afi, ne, wupb, false);
    return step_s(p, b, 3, true);
}

static iso14b_ans_t reqb_x(iso14b_picc_t *p, uint8_t afi, uint8_t ne, bool wupb, bool ext)
{
    uint8_t b[3];
    iso14b_build_reqb(b, afi, ne, wupb, ext);
    return step_s(p, b, 3, true);
}

static void make(iso14b_card_t *c, iso14b_picc_t *p, uint32_t seed)
{
    iso14b_generic_card(c, PUPI);
    c->app[0] = 0x11; c->app[3] = 0x44;
    iso14b_picc_init(p, c, seed);
}

static void test_draw(void)
{
    /* the first draw of every seed is the model's: R = 1 + (x & (N-1)) */
    int seen[17] = { 0 };
    for (uint32_t seed = 1; seed < 4000; seed++) {
        iso14b_card_t c; iso14b_picc_t p;
        make(&c, &p, seed);
        iso14b_ans_t a = reqb(&p, 0, 4, false);
        uint32_t r = 1 + (model_next(seed) & 15u);
        seen[r]++;
        CHECK(p.rng == model_next(seed));
        if (r == 1) {
            CHECK(a.kind == ISO14B_ANS_ATQB && p.state == ISO14B_ST_READY_DECL);
        } else {
            CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ && p.slot == r);
        }
    }
    for (int r = 1; r <= 16; r++)
        CHECK(seen[r] > 100);   /* all of 1..16 hit, roughly uniform (250 expected) */
    /* N = 1, 2, 4, 8 */
    for (uint8_t ne = 0; ne <= 3; ne++) {
        int hit[9] = { 0 };
        for (uint32_t seed = 1; seed < 600; seed++) {
            iso14b_card_t c; iso14b_picc_t p;
            make(&c, &p, seed);
            reqb(&p, 0, ne, false);
            uint32_t r = p.state == ISO14B_ST_READY_DECL ? 1u : p.slot;
            CHECK(r >= 1 && r <= (1u << ne));
            hit[r]++;
        }
        for (uint32_t r = 1; r <= (1u << ne); r++)
            CHECK(hit[r] > 0);
    }
    /* seed 0 does not lock the generator */
    iso14b_card_t c; iso14b_picc_t p;
    make(&c, &p, 0);
    CHECK(p.rng != 0);
    reqb(&p, 0, 4, false);
    CHECK(p.rng != 0);
}

/* find a seed whose first draw (N = 16) is r */
static uint32_t seed_for(uint32_t r)
{
    for (uint32_t s = 1;; s++)
        if (1 + (model_next(s) & 15u) == r)
            return s;
}

static void test_idle_ready(void)
{
    iso14b_card_t c; iso14b_picc_t p; iso14b_ans_t a;
    uint8_t atqb[16];

    /* R = 1: ATQB at once */
    make(&c, &p, seed_for(1));
    a = reqb(&p, 0, 4, false);
    CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 12 && p.state == ISO14B_ST_READY_DECL);
    CHECK(iso14b_picc_atqb(&p, atqb) == 12 && !memcmp(atqb, a.buf, 12));
    CHECK(!memcmp(a.buf, "\x50\xA1\xB2\xC3\xD4\x11\x00\x00\x44\x00\x50\x40", 12));

    /* R = 5: slot markers */
    make(&c, &p, seed_for(5));
    a = reqb(&p, 0, 4, false);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ && p.slot == 5);
    for (uint8_t s = 2; s <= 16; s++) {
        if (s == 5) continue;
        uint8_t m;
        iso14b_build_slot_marker(&m, s);
        a = step_s(&p, &m, 1, true);
        CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ && p.slot == 5);
    }
    a = STEP(&p, 0x45);
    CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 12 && p.state == ISO14B_ST_READY_DECL);
    /* in READY_DECL slot markers are ignored */
    a = STEP(&p, 0x45);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_DECL);

    /* extended ProtInfo: 13-byte ATQB */
    c.proto[3] = 0x70; c.proto_len = 4;
    make(&c, &p, seed_for(1));
    c.proto[0] = 0; c.proto[1] = 0x50; c.proto[2] = 0x40; c.proto[3] = 0x70; c.proto_len = 4;
    a = reqb_x(&p, 0, 4, false, true);
    CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 13 && a.buf[12] == 0x70);
    CHECK(iso14b_picc_atqb(&p, atqb) == 13);
    /* PCD without REQB b5: even a 4-byte card answers the plain 12-byte ATQB (REQB and slot-marker paths) */
    make(&c, &p, seed_for(1));
    c.proto[0] = 0; c.proto[1] = 0x50; c.proto[2] = 0x40; c.proto[3] = 0x70; c.proto_len = 4;
    a = reqb_x(&p, 0, 4, false, false);
    CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 12 && a.buf[11] == 0x40);
    make(&c, &p, seed_for(7));
    c.proto_len = 4; c.proto[3] = 0x70;
    a = reqb_x(&p, 0, 4, false, true);   /* R > 1 for this seed: the slot answer remembers b5 = 1 */
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ);
    {
        uint8_t m; iso14b_build_slot_marker(&m, p.slot);
        a = step_s(&p, &m, 1, true);
        CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 13);
    }
    make(&c, &p, seed_for(7));
    c.proto_len = 4; c.proto[3] = 0x70;
    a = reqb_x(&p, 0, 4, false, false);
    {
        uint8_t m; iso14b_build_slot_marker(&m, p.slot);
        a = step_s(&p, &m, 1, true);
        CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 12);
    }
    /* a bogus proto_len from the caller never overruns: clamped to the 3-byte form */
    c.proto_len = 200;
    make(&c, &p, seed_for(1));
    c.proto_len = 200;
    a = reqb_x(&p, 0, 0, false, true);
    CHECK(a.kind == ISO14B_ANS_ATQB && a.len == 12);
    c.proto_len = 4;

    /* REQB in READY_REQ redraws, WUPB too; non-matching AFI is ignored */
    make(&c, &p, seed_for(7));
    reqb(&p, 0, 4, false);
    CHECK(p.state == ISO14B_ST_READY_REQ);
    uint32_t r0 = p.rng;
    reqb(&p, 0, 4, true);
    CHECK(p.rng == model_next(r0));
    CHECK(p.state == ISO14B_ST_READY_REQ || p.state == ISO14B_ST_READY_DECL);
    uint8_t st = p.state, sl = p.slot;
    r0 = p.rng;
    a = reqb(&p, 0x51, 4, false);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == st && p.slot == sl && p.rng == r0);

    /* READY_REQ ignores ATTRIB / HLTB / other (even for our PUPI) */
    make(&c, &p, seed_for(9));
    reqb(&p, 0, 4, false);
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 0, 0);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ);
    a = STEP(&p, 0x50, 0xA1, 0xB2, 0xC3, 0xD4);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ);
    a = STEP(&p, 0x01, 0x02);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_REQ);

    /* IDLE ignores everything but REQB/WUPB */
    make(&c, &p, 5);
    a = STEP(&p, 0x15);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 0, 0);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);
    a = STEP(&p, 0x50, 0xA1, 0xB2, 0xC3, 0xD4);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);
    a = step_s(&p, NULL, 0, true);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);
    a = STEP(&p, 0x05, 0x00, 0x05);   /* RFU N: not a REQB */
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);
}

static void test_afi_card(void)
{
    iso14b_card_t c; iso14b_picc_t p;
    make(&c, &p, seed_for(1));
    c.afi = 0x31;
    iso14b_ans_t a = reqb(&p, 0x40, 0, false);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);
    a = reqb(&p, 0x30, 0, false);
    CHECK(a.kind == ISO14B_ANS_ATQB);
    iso14b_picc_reset(&p);
    a = reqb(&p, 0x31, 0, false);
    CHECK(a.kind == ISO14B_ANS_ATQB);
    iso14b_picc_reset(&p);
    a = reqb(&p, 0x01, 0, false);
    CHECK(a.kind == ISO14B_ANS_NONE);
    a = reqb(&p, 0x00, 0, false);
    CHECK(a.kind == ISO14B_ANS_ATQB);
}

static void to_decl(iso14b_picc_t *p)
{
    iso14b_picc_reset(p);
    uint8_t b[3];
    iso14b_build_reqb(b, 0, 0, false, false);   /* N = 1: always R = 1 */
    iso14b_ans_t a = step_s(p, b, 3, true);
    CHECK(a.kind == ISO14B_ANS_ATQB && p->state == ISO14B_ST_READY_DECL);
}

static void test_attrib_active_halt(void)
{
    iso14b_card_t c; iso14b_picc_t p; iso14b_ans_t a;

    make(&c, &p, 77);
    c.attrib_cid_echo = 1;
    c.on_frame = hook; c.ctx = NULL;
    to_decl(&p);
    /* wrong PUPI / short ATTRIB are ignored */
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD5, 0, 0x20, 1, 3);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_DECL);
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 1);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_DECL);
    /* commit(sent = false) keeps the state */
    {
        const uint8_t f[] = { 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 1, 3 };
        a = step_s(&p, f, sizeof f, false);
        CHECK(a.kind == ISO14B_ANS_OTHER && a.len == 1 && a.buf[0] == 0x03 && a.next_state == ISO14B_ST_ACTIVE);
        CHECK(p.state == ISO14B_ST_READY_DECL);
        /* the retransmit works */
        a = step_s(&p, f, sizeof f, true);
        CHECK(p.state == ISO14B_ST_ACTIVE);
    }
    /* ACTIVE: REQB/WUPB ignored (no hook call), other -> hook */
    hook_calls = 0;
    a = reqb(&p, 0, 0, true);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_ACTIVE && hook_calls == 0);
    hook_len = 3;
    a = STEP(&p, 0xAA, 0xBB);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.len == 3 && !memcmp(a.buf, "\x40\x41\x42", 3) && hook_calls == 1);
    CHECK(hook_last[0] == 0xAA && hook_last[1] == 0xBB && p.state == ISO14B_ST_ACTIVE);
    hook_len = 0;
    a = STEP(&p, 0xAA);
    CHECK(a.kind == ISO14B_ANS_NONE && hook_calls == 2 && p.state == ISO14B_ST_ACTIVE);
    hook_len = 200;   /* hook claims more than the buffer: clamped */
    a = STEP(&p, 0xAA);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.len == ISO14B_PICC_TX_MAX);
    /* an ATTRIB again in ACTIVE is a plain frame for the hook */
    hook_len = 1;
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 1, 3);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.len == 1 && a.buf[0] == 0x40);
    /* HLTB with another PUPI goes to the hook; ours halts */
    a = STEP(&p, 0x50, 0xA1, 0xB2, 0xC3, 0xD5);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.buf[0] == 0x40 && p.state == ISO14B_ST_ACTIVE);
    a = STEP(&p, 0x50, 0xA1, 0xB2, 0xC3, 0xD4);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.len == 1 && a.buf[0] == 0x00 && p.state == ISO14B_ST_HALT);

    /* HALT: REQB, other, ATTRIB ignored; WUPB re-enters like IDLE */
    a = reqb(&p, 0, 0, false);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_HALT);
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 1, 3);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_HALT);
    a = STEP(&p, 0x15);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_HALT);
    c.afi = 0x22;
    a = reqb(&p, 0x33, 0, true);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_HALT);
    a = reqb(&p, 0x20, 0, true);
    CHECK(a.kind == ISO14B_ANS_ATQB && p.state == ISO14B_ST_READY_DECL);

    /* READY_DECL: HLTB -> 00, HALT; commit(false) keeps */
    c.afi = 0;
    to_decl(&p);
    {
        const uint8_t f[] = { 0x50, 0xA1, 0xB2, 0xC3, 0xD4 };
        a = step_s(&p, f, 5, false);
        CHECK(a.kind == ISO14B_ANS_OTHER && p.state == ISO14B_ST_READY_DECL);
        a = step_s(&p, f, 5, true);
        CHECK(a.len == 1 && a.buf[0] == 0 && p.state == ISO14B_ST_HALT);
    }
    /* READY_DECL: REQB redraws (N = 1 -> ATQB again), wrong-PUPI HLTB ignored */
    to_decl(&p);
    a = STEP(&p, 0x50, 0x00, 0xB2, 0xC3, 0xD4);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_READY_DECL);
    a = reqb(&p, 0, 0, false);
    CHECK(a.kind == ISO14B_ANS_ATQB && p.state == ISO14B_ST_READY_DECL);
    a = reqb(&p, 0, 4, true);   /* redraw with N = 16: may drop back to READY_REQ */
    CHECK(p.state == (a.kind == ISO14B_ANS_ATQB ? ISO14B_ST_READY_DECL : ISO14B_ST_READY_REQ));
    /* ATTRIB with INF still accepted */
    to_decl(&p);
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 1, 0xF7, 9, 9, 9);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.len == 1 && a.buf[0] == 0x07 && p.state == ISO14B_ST_ACTIVE);

    /* no hook: ACTIVE stays silent; CID 0 when attrib_cid_echo is 0 */
    c.on_frame = NULL; c.attrib_cid_echo = 0;
    to_decl(&p);
    a = STEP(&p, 0x1D, 0xA1, 0xB2, 0xC3, 0xD4, 0, 0x20, 1, 5);
    CHECK(a.len == 1 && a.buf[0] == 0x00 && p.state == ISO14B_ST_ACTIVE);
    a = STEP(&p, 0x00, 0x36);
    CHECK(a.kind == ISO14B_ANS_NONE);

    /* reset: field off -> IDLE */
    iso14b_picc_reset(&p);
    CHECK(p.state == ISO14B_ST_IDLE);
}

static void test_commit_none(void)
{
    /* kind NONE applies its transition even with sent = false (nothing to send) */
    iso14b_card_t c; iso14b_picc_t p;
    make(&c, &p, seed_for(6));
    uint8_t b[3];
    iso14b_build_reqb(b, 0, 4, false, false);
    iso14b_ans_t a;
    iso14b_picc_prepare(&p, b, 3, &a);
    CHECK(a.kind == ISO14B_ANS_NONE && p.state == ISO14B_ST_IDLE);   /* prepare alone changes only rng */
    CHECK(p.slot == 0);
    iso14b_picc_commit(&p, &a, false);
    CHECK(p.state == ISO14B_ST_READY_REQ && p.slot == 6);
    /* an ATQB unsent: still READY_REQ with the slot kept */
    uint8_t m;
    iso14b_build_slot_marker(&m, 6);
    iso14b_picc_prepare(&p, &m, 1, &a);
    CHECK(a.kind == ISO14B_ANS_ATQB);
    iso14b_picc_commit(&p, &a, false);
    CHECK(p.state == ISO14B_ST_READY_REQ && p.slot == 6);
    iso14b_picc_commit(&p, &a, true);
    CHECK(p.state == ISO14B_ST_READY_DECL);
}

static void test_china2_picc(void)
{
    const uint8_t uid[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    iso14b_card_t c; iso14b_picc_t p; iso14b_ans_t a;
    iso14b_china2_card(&c, uid);
    iso14b_picc_init(&p, &c, 3);
    a = reqb(&p, 0, 0, true);
    CHECK(a.kind == ISO14B_ANS_ATQB && !memcmp(a.buf, "\x50\x00\x00\x00\x00\xD1\x03\x86\x0C\x00\x80\x80", 12));
    a = STEP(&p, 0x1D, 0, 0, 0, 0, 0x00, 0x20, 0x00, 0x00);
    CHECK(a.len == 1 && a.buf[0] == 0x00 && p.state == ISO14B_ST_ACTIVE);
    a = STEP(&p, 0x00, 0x36, 0x00, 0x00, 0x08);
    CHECK(a.kind == ISO14B_ANS_OTHER && a.len == 10 && !memcmp(a.buf, uid, 8) && a.buf[8] == 0x90 && a.buf[9] == 0);
    a = STEP(&p, 0x00, 0x36, 0x00, 0x00, 0x09);
    CHECK(a.kind == ISO14B_ANS_NONE);
    a = STEP(&p, 0x50, 0, 0, 0, 0);
    CHECK(a.len == 1 && p.state == ISO14B_ST_HALT);
}

int main(void)
{
    test_draw();
    test_idle_ready();
    test_afi_card();
    test_attrib_active_halt();
    test_commit_none();
    test_china2_picc();
    printf("test_iso14b_picc: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
