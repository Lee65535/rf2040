// SPDX-License-Identifier: MIT
/* Host tests for crypto1 (docs/m2b-design.md §2, §10).
 * - FeLeeCa donor vectors (D11): prng_successor, auth_once round trips,
 *   known-answer keystream/handshake values produced by the donor's
 *   crypto1.c (semantics must be identical);
 * - a SLOW reference cipher written directly from the published definition
 *   (Garcia et al., "Dismantling MIFARE Classic", ESORICS 2008) on a
 *   48-bit state, against which the generated filter is checked
 *   exhaustively (2^20 inputs) and the fast cipher bit for bit on random
 *   keys/inputs, incl. enc = true feeding;
 * - the public mfkey64 example trace (on-air values from outside this code
 *   base: pins uid / nonce / word byte and bit order; not the key order,
 *   its key is FFFFFFFFFFFF);
 * - the PRNG successor against a bit-stream reference of the 16-bit LFSR;
 * - crypto1_get_lfsr(init(k)) == k; word big-endian wire order. */
#include <stdio.h>
#include <string.h>

#include "crypto1.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint64_t rng_state = 0x9E3779B97F4A7C15ull;
static uint64_t rnd64(void)
{
    uint64_t x = rng_state; /* xorshift64 */
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    return rng_state = x;
}
static uint32_t rnd32(void) { return (uint32_t)(rnd64() >> 16); }

/* ---------------- slow reference, from the paper ----------------
 * State: uint64_t r, bit i = x_i (i = 0..47), x0 the oldest bit. Key
 * load: x_i = k_i, k = key bytes in transmission order, each LSB first,
 * i.e. x_{8a+b} = bit b of key[a]. One clock: output f(x0..x47), then
 * x48 = L(x0..x47) ^ fed bit and the window moves to x1..x48.
 * Mapping to crypto1_t: odd bit j = x_{47-2j}, even bit j = x_{46-2j}. */
#define X(r, i) ((uint32_t)((r) >> (i)) & 1u)

static uint32_t ref_fa(uint32_t y0, uint32_t y1, uint32_t y2, uint32_t y3)
{
    return ((y0 | y1) ^ (y0 & y3)) ^ (y2 & ((y0 ^ y1) | y3));
}
static uint32_t ref_fb(uint32_t y0, uint32_t y1, uint32_t y2, uint32_t y3)
{
    return ((y0 & y1) | y2) ^ ((y0 ^ y1) & (y2 | y3));
}
static uint32_t ref_fc(uint32_t y0, uint32_t y1, uint32_t y2, uint32_t y3, uint32_t y4)
{
    return (y0 | ((y1 | y4) & (y3 ^ y4))) ^ ((y0 ^ (y1 & y3)) & ((y2 ^ y3) | (y1 & y4)));
}
static uint32_t ref_f(uint64_t r)
{
    return ref_fc(ref_fa(X(r, 9), X(r, 11), X(r, 13), X(r, 15)),
                  ref_fb(X(r, 17), X(r, 19), X(r, 21), X(r, 23)),
                  ref_fb(X(r, 25), X(r, 27), X(r, 29), X(r, 31)),
                  ref_fa(X(r, 33), X(r, 35), X(r, 37), X(r, 39)),
                  ref_fb(X(r, 41), X(r, 43), X(r, 45), X(r, 47)));
}
static uint32_t ref_L(uint64_t r)
{
    static const uint8_t taps[] = {0, 5, 9, 10, 12, 14, 15, 17, 19, 24, 25, 27, 29,
                                   35, 39, 41, 42, 43};
    uint32_t v = 0;
    for (size_t i = 0; i < sizeof taps; i++)
        v ^= X(r, taps[i]);
    return v;
}
static uint64_t ref_init(const uint8_t key[6])
{
    uint64_t r = 0;
    for (uint32_t i = 0; i < 48; i++)
        r |= (uint64_t)((key[i >> 3] >> (i & 7)) & 1u) << i;
    return r;
}
static uint32_t ref_clock(uint64_t *r, uint32_t in, bool enc)
{
    uint32_t b = ref_f(*r);
    uint32_t x48 = ref_L(*r) ^ (in & 1u) ^ (enc ? b : 0u);
    *r = (*r >> 1) | ((uint64_t)x48 << 47);
    return b;
}
static crypto1_t ref_to_c1(uint64_t r)
{
    crypto1_t s = {0, 0};
    for (uint32_t j = 0; j < 24; j++) {
        s.odd |= X(r, 47 - 2 * j) << j;
        s.even |= X(r, 46 - 2 * j) << j;
    }
    return s;
}
static bool same_state(const crypto1_t *s, uint64_t r)
{
    crypto1_t t = ref_to_c1(r);
    return (s->odd & 0xFFFFFFu) == t.odd && (s->even & 0xFFFFFFu) == t.even;
}
static void key_bytes(uint64_t k, uint8_t key[6])
{
    for (int i = 0; i < 6; i++)
        key[i] = (uint8_t)(k >> (40 - 8 * i));
}

/* ---------------- donor vectors ---------------- */

/* Published mfkey32 nonce relations: ar = suc64(nt), at = suc96(nt). */
static void test_prng(void)
{
    uint32_t nt = 0x50829cd6u;
    CHECK(crypto1_prng_successor(nt, 64) == 0x73ba72d6u);
    CHECK(crypto1_prng_successor(nt, 96) == 0x93c7b940u);
    CHECK(crypto1_prng_successor(crypto1_prng_successor(nt, 64), 32) ==
          crypto1_prng_successor(nt, 96));
    CHECK(crypto1_prng_successor(0xdeadbeefu, 0) == 0xdeadbeefu);
    /* composition holds for arbitrary splits */
    for (int i = 0; i < 100; i++) {
        uint32_t x = rnd32(), a = rnd32() & 127u, b = rnd32() & 127u;
        CHECK(crypto1_prng_successor(crypto1_prng_successor(x, a), b) ==
              crypto1_prng_successor(x, a + b));
    }
}

/* PRNG successor vs a bit-stream reference written from the definition:
 * stream a(p) = nonce bit p ^ 24 (wire order: byte 0 first, LSB first) for
 * p < 32, a(t) = a(t-16) ^ a(t-14) ^ a(t-13) ^ a(t-11) beyond; suc(x, n)
 * = the 32-bit window starting at a(n). Any x (also non-windows), n < 200. */
static uint32_t ref_suc(uint32_t x, uint32_t n)
{
    uint8_t a[232];
    for (uint32_t p = 0; p < 32; p++)
        a[p] = (uint8_t)((x >> (p ^ 24u)) & 1u);
    for (uint32_t t = 32; t < n + 32u; t++)
        a[t] = a[t - 16] ^ a[t - 14] ^ a[t - 13] ^ a[t - 11];
    uint32_t y = 0;
    for (uint32_t p = 0; p < 32; p++)
        y |= (uint32_t)a[n + p] << (p ^ 24u);
    return y;
}

static void test_prng_reference(void)
{
    uint32_t bad = 0;
    for (int t = 0; t < 4000; t++) {
        uint32_t x = rnd32(), n = rnd32() % 200u;
        if (t < 200) n = (uint32_t)t;   /* every n incl. 0..31 (part of x kept) */
        if (crypto1_prng_successor(x, n) != ref_suc(x, n)) bad++;
    }
    CHECK(bad == 0);
    CHECK(ref_suc(0x50829cd6u, 64) == 0x73ba72d6u && ref_suc(0x50829cd6u, 96) == 0x93c7b940u);
}

static void test_filter_peek(void)
{
    crypto1_t s;
    const uint8_t key[6] = {1, 2, 3, 4, 5, 6};
    crypto1_init_key(&s, key);
    crypto1_word(&s, 0xcafebabeu, false);
    crypto1_t snap = s;
    uint8_t p1 = crypto1_peek(&s), p2 = crypto1_peek(&s);
    CHECK(p1 == p2);
    CHECK(s.odd == snap.odd && s.even == snap.even);
    CHECK(crypto1_bit(&s, 0, false) == p1);
}

static void test_init_forms(void)
{
    const uint8_t key[6] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
    crypto1_t a, b;
    crypto1_init(&a, 0xA0A1A2A3A4A5ull);
    crypto1_init_key(&b, key);
    CHECK(a.odd == b.odd && a.even == b.even);
    CHECK(same_state(&a, ref_init(key)));
}

/* Donor auth_once: reader feeds plaintext, tag feeds the ciphertext with
 * enc = true; both LFSRs stay identical. */
static void auth_once(uint64_t key, uint32_t uid, uint32_t nt, uint32_t nr)
{
    crypto1_t rdr, tag;
    crypto1_init(&rdr, key);
    crypto1_init(&tag, key);
    crypto1_word(&rdr, uid ^ nt, false);
    crypto1_word(&tag, uid ^ nt, false);

    uint32_t ks1 = crypto1_word(&rdr, nr, false);
    uint32_t nr_enc = nr ^ ks1;
    uint32_t ks1_tag = crypto1_word(&tag, nr_enc, true);
    CHECK(ks1 == ks1_tag);
    CHECK(crypto1_get_lfsr(&rdr) == crypto1_get_lfsr(&tag));

    uint32_t ar = crypto1_prng_successor(nt, 64);
    uint32_t ar_enc = ar ^ crypto1_word(&rdr, 0, false);
    CHECK((ar_enc ^ crypto1_word(&tag, 0, false)) == ar);

    uint32_t at = crypto1_prng_successor(nt, 96);
    uint32_t at_enc = at ^ crypto1_word(&tag, 0, false);
    CHECK((at_enc ^ crypto1_word(&rdr, 0, false)) == at);
    CHECK(crypto1_get_lfsr(&rdr) == crypto1_get_lfsr(&tag));
}

static void test_handshake(void)
{
    auth_once(0xFFFFFFFFFFFFull, 0xcafebabeu, 0x01234567u, 0x89abcdefu);
    auth_once(0xA0A1A2A3A4A5ull, 0x5c72325eu, 0x50829cd6u, 0xb8671f76u);
    auth_once(0x000000000000ull, 0x00000000u, 0x00000000u, 0x00000000u);
    auth_once(0x123456789abcull, 0xdeadbeefu, 0x0f0f0f0fu, 0xa5a5a5a5u);
}

/* Known answers from the donor's crypto1.c (FeLeeCa, D11): the handshake
 * {nr}, {ar}, {at} as seen on air for (key, uid, nt, nr). */
static const struct { uint64_t key; uint32_t uid, nt, nr, nr_enc, ar_enc, at_enc; } KAT_AUTH[] = {
    { 0xFFFFFFFFFFFFull, 0xCAFEBABEu, 0x01234567u, 0x89ABCDEFu, 0x15707F58u, 0xEC8F3643u, 0x2232E7F4u },
    { 0xA0A1A2A3A4A5ull, 0x5C72325Eu, 0x50829CD6u, 0xB8671F76u, 0x762E68B8u, 0x7ED03BABu, 0x618D08EAu },
    { 0x000000000000ull, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u },
    { 0x123456789ABCull, 0xDEADBEEFu, 0x0F0F0F0Fu, 0xA5A5A5A5u, 0x8BB755BBu, 0x2D56195Fu, 0x5EB06977u },
};
/* crypto1_init(key); a = crypto1_word(feed, enc); b = crypto1_word(0, false) */
static const struct { uint64_t key; uint32_t feed; bool enc; uint32_t a, b; } KAT_KS[] = {
    { 0xFFFFFFFFFFFFull, 0x00000000u, false, 0xFF3FE936u, 0xDBD948EBu },
    { 0xA0A1A2A3A4A5ull, 0x00000000u, false, 0x70FDEA9Du, 0xF5D18F5Cu },
    { 0x123456789ABCull, 0xDEADBEEFu, false, 0x62B6AB3Eu, 0x7C23BA06u },
    { 0x123456789ABCull, 0xDEADBEEFu, true,  0x62A62A12u, 0x483229FCu },
    { 0xD3F7D3F7D3F7ull, 0x0CF0AE88u, true,  0xA96A996Au, 0x675C552Cu },
};

static void test_kat(void)
{
    for (size_t i = 0; i < sizeof KAT_AUTH / sizeof KAT_AUTH[0]; i++) {
        crypto1_t s;
        crypto1_init(&s, KAT_AUTH[i].key);
        crypto1_word(&s, KAT_AUTH[i].uid ^ KAT_AUTH[i].nt, false);
        CHECK((KAT_AUTH[i].nr ^ crypto1_word(&s, KAT_AUTH[i].nr, false)) == KAT_AUTH[i].nr_enc);
        CHECK((crypto1_prng_successor(KAT_AUTH[i].nt, 64) ^ crypto1_word(&s, 0, false)) ==
              KAT_AUTH[i].ar_enc);
        CHECK((crypto1_prng_successor(KAT_AUTH[i].nt, 96) ^ crypto1_word(&s, 0, false)) ==
              KAT_AUTH[i].at_enc);
    }
    for (size_t i = 0; i < sizeof KAT_KS / sizeof KAT_KS[0]; i++) {
        crypto1_t s;
        crypto1_init(&s, KAT_KS[i].key);
        CHECK(crypto1_word(&s, KAT_KS[i].feed, KAT_KS[i].enc) == KAT_KS[i].a);
        CHECK(crypto1_word(&s, 0, false) == KAT_KS[i].b);
        /* the slow reference agrees with the donor's numbers too */
        uint8_t key[6];
        key_bytes(KAT_KS[i].key, key);
        uint64_t r = ref_init(key);
        uint32_t a = 0, b = 0;
        for (int k = 0; k < 32; k++) {
            int bit = k ^ 24; /* wire order */
            a |= ref_clock(&r, KAT_KS[i].feed >> bit, KAT_KS[i].enc) << bit;
        }
        for (int k = 0; k < 32; k++)
            b |= ref_clock(&r, 0, false) << (k ^ 24);
        CHECK(a == KAT_KS[i].a && b == KAT_KS[i].b);
    }
}

/* Independent on-air vector: the public mfkey64 example trace (key
 * FFFFFFFFFFFF; uid 9c599b32, nt 82a4166c, {nr} a1e458ce, {ar} 6eea41e0,
 * {at} 5cadf439 as captured on air). Unlike KAT_AUTH / KAT_KS above (made
 * with the donor's code), these numbers come from outside this code base, so
 * they pin the byte / bit order of the uid ^ nt feed, the {nr} feed (tag
 * side, enc = true), the nonce words and the PRNG successor (a word byte-
 * order mutation applied to the cipher AND the slow reference is caught
 * here). Limits: the key FFFFFFFFFFFF reads the same in any byte or bit
 * order, so the key load order is still pinned only by the donor-made
 * KAT_* vectors; and the tuple carries no parity bits, so the
 * encrypted-parity convention is not covered by it. */
static void test_mfkey64_vector(void)
{
    const uint32_t uid = 0x9c599b32u, nt = 0x82a4166cu;
    const uint32_t nr_enc = 0xa1e458ceu, ar_enc = 0x6eea41e0u, at_enc = 0x5cadf439u;
    const uint32_t suc64 = 0x8d65734bu, suc96 = 0x9a427b20u;
    CHECK(crypto1_prng_successor(nt, 64) == suc64);
    CHECK(crypto1_prng_successor(nt, 96) == suc96);
    CHECK(crypto1_prng_successor(suc64, 32) == suc96);

    /* tag side: decrypt {nr} while feeding it, then check {ar}, make {at} */
    crypto1_t tag;
    crypto1_init(&tag, 0xFFFFFFFFFFFFull);
    (void)crypto1_word(&tag, uid ^ nt, false);
    const uint32_t ks1 = crypto1_word(&tag, nr_enc, true);
    CHECK((ar_enc ^ crypto1_word(&tag, 0, false)) == suc64);
    CHECK((at_enc ^ crypto1_word(&tag, 0, false)) == suc96);

    /* reader side with the recovered plain nr reproduces the whole trace */
    const uint32_t nr = nr_enc ^ ks1;
    crypto1_t rdr;
    const uint8_t key[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    crypto1_init_key(&rdr, key);
    (void)crypto1_word(&rdr, uid ^ nt, false);
    CHECK((nr ^ crypto1_word(&rdr, nr, false)) == nr_enc);
    CHECK((suc64 ^ crypto1_word(&rdr, 0, false)) == ar_enc);
    CHECK((suc96 ^ crypto1_word(&rdr, 0, false)) == at_enc);
    CHECK(crypto1_get_lfsr(&rdr) == crypto1_get_lfsr(&tag));

    /* and so does the slow reference written from the paper */
    uint64_t r = ref_init(key);
    uint32_t w[4] = { uid ^ nt, nr, 0, 0 }, ks[4] = { 0, 0, 0, 0 };
    for (int i = 0; i < 4; i++)
        for (int k = 0; k < 32; k++)
            ks[i] |= ref_clock(&r, w[i] >> (k ^ 24), false) << (k ^ 24);
    CHECK((nr ^ ks[1]) == nr_enc);
    CHECK((suc64 ^ ks[2]) == ar_enc);
    CHECK((suc96 ^ ks[3]) == at_enc);
}

/* Donor test_stream_parity: post-auth stream with encrypted parity. */
static uint8_t odd8(uint8_t b)
{
    b ^= b >> 4; b ^= b >> 2; b ^= b >> 1;
    return (uint8_t)((b & 1u) ^ 1u);
}
static void test_stream_parity(void)
{
    uint32_t uid = 0x11223344u, nt = 0x22446688u, nr = 0x13572468u;
    crypto1_t tx, rx;
    crypto1_init(&tx, 0xFFFFFFFFFFFFull);
    crypto1_init(&rx, 0xFFFFFFFFFFFFull);
    crypto1_word(&tx, uid ^ nt, false);
    crypto1_word(&rx, uid ^ nt, false);
    uint32_t ks1 = crypto1_word(&tx, nr, false);
    crypto1_word(&rx, nr ^ ks1, true);
    crypto1_word(&tx, 0, false); crypto1_word(&rx, 0, false);
    crypto1_word(&tx, 0, false); crypto1_word(&rx, 0, false);
    const uint8_t plain[18] = {0x30, 0x00, 0xde, 0xad, 0xbe, 0xef, 1, 2, 3, 4,
                               5, 6, 7, 8, 9, 10, 0x11, 0x22};
    for (int i = 0; i < 18; i++) {
        uint8_t enc = (uint8_t)(plain[i] ^ crypto1_byte(&tx, 0, false));
        uint8_t par_tx = (uint8_t)(odd8(plain[i]) ^ crypto1_peek(&tx));
        uint8_t dec = (uint8_t)(enc ^ crypto1_byte(&rx, 0, false));
        uint8_t par_rx = (uint8_t)(odd8(dec) ^ crypto1_peek(&rx));
        CHECK(dec == plain[i]);
        CHECK(par_tx == par_rx);
    }
}

/* ---------------- against the paper's definition ---------------- */

/* (a) the generated filter == f for all 2^20 values of its taps; the other
 * 28 state bits (and odd bits 20..31) do not matter. */
static void test_filter_exhaustive(void)
{
    uint32_t bad = 0;
    for (uint32_t v = 0; v < (1u << 20); v++) {
        uint64_t r = rnd64() & 0xFFFFFFFFFFFFull; /* random non-tap bits */
        for (uint32_t j = 0; j < 20; j++) {
            r &= ~(1ull << (47 - 2 * j));
            r |= (uint64_t)((v >> j) & 1u) << (47 - 2 * j);
        }
        uint32_t want = ref_f(r);
        if (crypto1_filter(v) != want || crypto1_filter(v | (rnd32() << 20)) != want ||
            crypto1_filter(ref_to_c1(r).odd) != want)
            bad++;
    }
    CHECK(bad == 0);
}

/* (b) fast vs slow: 256+ clocks per key through bit/byte/word, mixed enc. */
static void test_vs_reference(void)
{
    uint32_t bad_ks = 0, bad_state = 0;
    for (int t = 0; t < 600; t++) {
        uint8_t key[6];
        key_bytes(rnd64(), key);
        crypto1_t s;
        crypto1_init_key(&s, key);
        uint64_t r = ref_init(key);
        if (!same_state(&s, r))
            bad_state++;
        for (int blk = 0; blk < 12; blk++) { /* 12 x 32 = 384 clocks */
            uint32_t in = rnd32();
            bool enc = (rnd32() & 1u) != 0;
            uint32_t want = 0;
            int mode = (int)(rnd32() % 3u);
            for (int k = 0; k < 32; k++) {
                int bit = (mode == 2) ? (k ^ 24) : k; /* word: wire order */
                want |= ref_clock(&r, in >> bit, enc) << bit;
            }
            uint32_t got = 0;
            if (mode == 0) {
                for (int k = 0; k < 32; k++)
                    got |= (uint32_t)crypto1_bit(&s, (uint8_t)((in >> k) & 1u), enc) << k;
            } else if (mode == 1) {
                for (int k = 0; k < 32; k += 8)
                    got |= (uint32_t)crypto1_byte(&s, (uint8_t)(in >> k), enc) << k;
            } else {
                got = crypto1_word(&s, in, enc);
            }
            if (got != want)
                bad_ks++;
            if (!same_state(&s, r))
                bad_state++;
        }
    }
    CHECK(bad_ks == 0);
    CHECK(bad_state == 0);

    /* crypto1_bit uses bit 0 of `in` only */
    for (int t = 0; t < 200; t++) {
        uint8_t key[6];
        key_bytes(rnd64(), key);
        crypto1_t a, b;
        crypto1_init_key(&a, key);
        b = a;
        uint8_t in = (uint8_t)rnd32();
        bool enc = (t & 1) != 0;
        CHECK(crypto1_bit(&a, in, enc) == crypto1_bit(&b, in & 1u, enc));
        CHECK(crypto1_get_lfsr(&a) == crypto1_get_lfsr(&b));
    }
}

/* (c) get_lfsr inverts init; also after clocking it tracks the reference */
static void test_get_lfsr(void)
{
    const uint64_t fixed[] = {0, 0xFFFFFFFFFFFFull, 0xA0A1A2A3A4A5ull, 0x000000000001ull,
                              0x800000000000ull, 0x123456789ABCull};
    for (size_t i = 0; i < sizeof fixed / sizeof fixed[0]; i++) {
        crypto1_t s;
        crypto1_init(&s, fixed[i]);
        CHECK(crypto1_get_lfsr(&s) == fixed[i]);
    }
    uint32_t bad = 0;
    for (int t = 0; t < 10000; t++) {
        uint64_t k = rnd64() & 0xFFFFFFFFFFFFull;
        crypto1_t s;
        crypto1_init(&s, k);
        if (crypto1_get_lfsr(&s) != k)
            bad++;
        uint8_t key[6];
        key_bytes(k, key);
        uint64_t r = ref_init(key);
        crypto1_word(&s, (uint32_t)t, false);
        for (int b = 0; b < 32; b++)
            ref_clock(&r, (uint32_t)t >> (b ^ 24), false);
        /* the LFSR window x_k..x_{k+47} reads back as a key48 value */
        crypto1_t chk;
        crypto1_init(&chk, crypto1_get_lfsr(&s));
        if (!same_state(&chk, r))
            bad++;
    }
    CHECK(bad == 0);
}

/* (d) word = 4 bytes in big-endian wire order */
static void test_word_order(void)
{
    for (int t = 0; t < 500; t++) {
        uint64_t k = rnd64() & 0xFFFFFFFFFFFFull;
        uint32_t in = rnd32();
        bool enc = (t & 1) != 0;
        crypto1_t a, b;
        crypto1_init(&a, k);
        crypto1_init(&b, k);
        uint32_t w = crypto1_word(&a, in, enc);
        uint32_t v = 0;
        v |= (uint32_t)crypto1_byte(&b, (uint8_t)(in >> 24), enc) << 24;
        v |= (uint32_t)crypto1_byte(&b, (uint8_t)(in >> 16), enc) << 16;
        v |= (uint32_t)crypto1_byte(&b, (uint8_t)(in >> 8), enc) << 8;
        v |= (uint32_t)crypto1_byte(&b, (uint8_t)in, enc);
        CHECK(w == v);
        CHECK(crypto1_get_lfsr(&a) == crypto1_get_lfsr(&b));
    }
    /* first keystream bit of a word lands at bit 24 (first bit on air) */
    crypto1_t a, b;
    crypto1_init(&a, 0xA0A1A2A3A4A5ull);
    b = a;
    uint32_t w = crypto1_word(&a, 0, false);
    CHECK(((w >> 24) & 1u) == crypto1_bit(&b, 0, false));
    CHECK(((w >> 25) & 1u) == crypto1_bit(&b, 0, false));
}

int main(void)
{
    test_prng();
    test_prng_reference();
    test_filter_peek();
    test_init_forms();
    test_handshake();
    test_kat();
    test_mfkey64_vector();
    test_stream_parity();
    test_filter_exhaustive();
    test_vs_reference();
    test_get_lfsr();
    test_word_order();
    printf("test_crypto1: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
