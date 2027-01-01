// SPDX-License-Identifier: MIT
/* Host tests for the MIFARE Classic encrypted framing (docs/m2b-design.md
 * §3, §10): a full first-auth handshake and an encrypted command/response
 * exchange built only from crypto1 + mf1_frame, nested auth both ways,
 * parity/data error detection, ACK/NAK nibbles, malformed bit counts, and
 * a cross-check against the FeLeeCa donor's mifare_frame put_enc/get_enc
 * semantics (byte + parity arrays, D11), re-stated here as a reference. */
#include <stdio.h>
#include <string.h>

#include "crypto1.h"
#include "iso14a.h"
#include "mf1_frame.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint64_t rng_state = 0xD1B54A32D192ED03ull;
static uint32_t rnd32(void)
{
    uint64_t x = rng_state;
    x ^= x << 13;
    x ^= x >> 7;
    x ^= x << 17;
    rng_state = x;
    return (uint32_t)(x >> 16);
}

#define GETBIT(b, i) (((b)[(i) >> 3] >> ((i) & 7)) & 1u)

static bool same(const crypto1_t *a, const crypto1_t *b)
{
    return crypto1_get_lfsr(a) == crypto1_get_lfsr(b);
}

/* framed bits -> data bytes + parity bits (test-side unpacker) */
static void unpack(const uint8_t *framed, uint32_t n, uint8_t *data, uint8_t *par)
{
    for (uint32_t i = 0; i < n; i++) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8; k++)
            v |= GETBIT(framed, 9 * i + k) << k;
        data[i] = (uint8_t)v;
        par[i] = (uint8_t)GETBIT(framed, 9 * i + 8);
    }
}
/* data bytes + parity bits -> framed bits */
static uint32_t pack(const uint8_t *data, const uint8_t *par, uint32_t n, uint8_t *framed)
{
    memset(framed, 0, (9 * n + 7) / 8);
    for (uint32_t i = 0; i < n; i++)
        for (uint32_t k = 0; k < 9; k++) {
            uint32_t b = k < 8 ? (data[i] >> k) & 1u : par[i] & 1u;
            framed[(9 * i + k) >> 3] |= (uint8_t)(b << ((9 * i + k) & 7));
        }
    return 9 * n;
}

/* ---- donor semantics (FeLeeCa mifare_frame.c / mifare_reader.c /
 * mifare_emu.c), restated on bytes + parity arrays ---- */
static void donor_put_enc(crypto1_t *cs, const uint8_t *pt, uint32_t n, uint32_t nfed,
                          uint8_t *tx, uint8_t *par)
{
    for (uint32_t i = 0; i < n; i++) {
        uint8_t ks = crypto1_byte(cs, i < nfed ? pt[i] : 0, false); /* enc_nr feeds nr */
        tx[i] = (uint8_t)(pt[i] ^ ks);
        par[i] = (uint8_t)(iso14a_odd_parity(pt[i]) ^ crypto1_peek(cs));
    }
}
static int donor_get_enc(crypto1_t *cs, const uint8_t *rx, uint32_t n, uint32_t nfed,
                         const uint8_t *par, uint8_t *pt)
{
    int bad = 0;
    for (uint32_t i = 0; i < n; i++) {
        uint8_t ks = i < nfed ? crypto1_byte(cs, rx[i], true) : crypto1_byte(cs, 0, false);
        pt[i] = (uint8_t)(rx[i] ^ ks);
        if (par[i] != (uint8_t)(iso14a_odd_parity(pt[i]) ^ crypto1_peek(cs)))
            bad = 1;
    }
    return bad ? -1 : 0;
}

static const uint8_t KEY_A[6] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
static const uint8_t KEY_B[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* first auth up to AUTHED, checking every step; *nr_enc_out (may be NULL) = {nr} */
static void first_auth(crypto1_t *rdr, crypto1_t *tag, const uint8_t key[6], uint32_t uid,
                       uint32_t nt, uint32_t nr, uint32_t *nr_enc_out)
{
    crypto1_init_key(rdr, key);
    crypto1_init_key(tag, key);
    crypto1_word(rdr, uid ^ nt, false);
    crypto1_word(tag, uid ^ nt, false);

    /* reader -> {nr}{ar}: 72 framed bits */
    uint8_t pt[8], fr[9], got[8];
    mf1_put_be32(pt, nr);
    mf1_put_be32(pt + 4, crypto1_prng_successor(nt, 64));
    crypto1_t before = *rdr;
    CHECK(mf1_enc_frame(rdr, pt, 8, 4, fr) == 72);

    /* parity bits are odd(pt) ^ the keystream bit after each byte */
    crypto1_t ref = before;
    for (int i = 0; i < 8; i++) {
        uint8_t ks = crypto1_byte(&ref, i < 4 ? pt[i] : 0, false);
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8; k++)
            v |= GETBIT(fr, 9u * (uint32_t)i + k) << k;
        CHECK(v == (uint32_t)(pt[i] ^ ks));
        CHECK(GETBIT(fr, 9u * (uint32_t)i + 8u) ==
              (uint32_t)(iso14a_odd_parity(pt[i]) ^ crypto1_peek(&ref)));
    }
    CHECK(same(&ref, rdr));
    if (nr_enc_out) {
        uint8_t d[8], p[8];
        unpack(fr, 8, d, p);
        *nr_enc_out = mf1_be32(d);
    }

    bool ok = false;
    CHECK(mf1_dec_frame(tag, fr, 72, 4, got, &ok) == 8);
    CHECK(ok);
    CHECK(mf1_be32(got) == nr);
    CHECK(mf1_be32(got + 4) == crypto1_prng_successor(nt, 64));
    CHECK(same(rdr, tag));

    /* tag -> {at}: 36 framed bits, no CRC */
    uint8_t at[4], fa[5];
    mf1_put_be32(at, crypto1_prng_successor(nt, 96));
    CHECK(mf1_enc_frame(tag, at, 4, 0, fa) == 36);
    CHECK((fa[4] & 0xF0u) == 0);
    ok = false;
    CHECK(mf1_dec_frame(rdr, fa, 36, 0, got, &ok) == 4);
    CHECK(ok);
    CHECK(mf1_be32(got) == crypto1_prng_successor(nt, 96));
    CHECK(same(rdr, tag));
}

static void test_first_auth_and_read(void)
{
    crypto1_t rdr, tag;
    uint32_t uid = 0x5C72325Eu, nt = 0x50829CD6u, nr = 0xB8671F76u, nr_enc = 0;
    first_auth(&rdr, &tag, KEY_A, uid, nt, nr, &nr_enc);
    /* donor known answer (test_crypto1.c KAT_AUTH[1]): {nr} on air */
    CHECK(nr_enc == 0x762E68B8u);

    /* reader -> {READ 04 CRC} */
    uint8_t cmd[4] = {0x30, 0x04}, fr[80], got[18];
    iso14a_append_crc(cmd, 2);
    CHECK(mf1_enc_frame(&rdr, cmd, 4, 0, fr) == 36);
    bool ok = false;
    CHECK(mf1_dec_frame(&tag, fr, 36, 0, got, &ok) == 4);
    CHECK(ok && memcmp(got, cmd, 4) == 0 && iso14a_check_crc(got, 4));

    /* tag -> {16 data + CRC}: 162 bits */
    uint8_t rsp[18];
    for (int i = 0; i < 16; i++)
        rsp[i] = (uint8_t)(0x40 + i);
    iso14a_append_crc(rsp, 16);
    memset(fr, 0xEE, sizeof fr);
    CHECK(mf1_enc_frame(&tag, rsp, 18, 0, fr) == 162);
    CHECK((fr[20] & 0xFCu) == 0);   /* bits 162..167 zero */
    CHECK(fr[21] == 0xEE);          /* nothing written past (162+7)/8 = 21 bytes */
    ok = false;
    CHECK(mf1_dec_frame(&rdr, fr, 162, 0, got, &ok) == 18);
    CHECK(ok && memcmp(got, rsp, 18) == 0 && iso14a_check_crc(got, 18));

    /* WRITE: reader {A0 05 CRC}, tag {ACK} */
    uint8_t w[4] = {0xA0, 0x05};
    iso14a_append_crc(w, 2);
    mf1_enc_frame(&rdr, w, 4, 0, fr);
    CHECK(mf1_dec_frame(&tag, fr, 36, 0, got, &ok) == 4 && ok && iso14a_check_crc(got, 4));
    uint8_t enc = mf1_enc_nibble(&tag, 0xA);
    CHECK(enc <= 0xF);
    CHECK(mf1_dec_nibble(&rdr, enc) == 0xA);
    CHECK(same(&rdr, &tag));
}

/* nested auth: tag encrypts nt under the new key, reader recovers it */
static void test_nested(void)
{
    for (int t = 0; t < 200; t++) {
        crypto1_t rdr, tag;
        uint32_t uid = rnd32(), nt = rnd32(), nr = rnd32();
        first_auth(&rdr, &tag, KEY_A, uid, nt, nr, NULL);

        uint8_t key2[6];
        for (int i = 0; i < 6; i++)
            key2[i] = (uint8_t)rnd32();
        uint32_t nt2 = rnd32();
        uint8_t fr[5] = {0xEE, 0xEE, 0xEE, 0xEE, 0xEE};
        mf1_enc_nested_nt(&tag, key2, uid, nt2, fr);
        CHECK((fr[4] & 0xF0u) == 0);
        bool ok = false;
        CHECK(mf1_dec_nested_nt(&rdr, key2, uid, fr, &ok) == nt2);
        CHECK(ok);
        CHECK(same(&rdr, &tag));
        /* the state equals a first auth's after crypto1_word(uid ^ nt) */
        crypto1_t fresh;
        crypto1_init_key(&fresh, key2);
        crypto1_word(&fresh, uid ^ nt2, false);
        CHECK(same(&fresh, &tag));
        /* {nt} on air = nt ^ keystream of that clocking */
        crypto1_init_key(&fresh, key2);
        uint32_t ks = crypto1_word(&fresh, uid ^ nt2, false);
        uint8_t d[4], p[4];
        unpack(fr, 4, d, p);
        CHECK(mf1_be32(d) == (nt2 ^ ks));

        /* {nr}{ar} then {at} continue as in a first auth */
        uint8_t pt[8], f72[9], got[8];
        mf1_put_be32(pt, nr);
        mf1_put_be32(pt + 4, crypto1_prng_successor(nt2, 64));
        mf1_enc_frame(&rdr, pt, 8, 4, f72);
        CHECK(mf1_dec_frame(&tag, f72, 72, 4, got, &ok) == 8 && ok);
        CHECK(memcmp(got, pt, 8) == 0);
        CHECK(same(&rdr, &tag));
    }

    /* reader with the wrong key: a different nt (and usually bad parity) */
    crypto1_t rdr, tag;
    first_auth(&rdr, &tag, KEY_A, 0x01020304u, 0x11111111u, 0x22222222u, NULL);
    uint8_t fr[5];
    mf1_enc_nested_nt(&tag, KEY_B, 0x01020304u, 0xCAFEF00Du, fr);
    bool ok = true;
    uint32_t wrong = mf1_dec_nested_nt(&rdr, KEY_A, 0x01020304u, fr, &ok);
    CHECK(wrong != 0xCAFEF00Du);
    /* nested parity corruption is detected */
    mf1_enc_nested_nt(&tag, KEY_B, 0x01020304u, 0xCAFEF00Du, fr);
    fr[3] ^= 0x04u; /* bit 26 = parity of byte 2 */
    ok = true;
    CHECK(mf1_dec_nested_nt(&rdr, KEY_B, 0x01020304u, fr, &ok) == 0xCAFEF00Du);
    CHECK(!ok);
}

/* flip a parity bit / a data bit: detected, the rest decrypts, keystream
 * stays in step for the next frame */
static void test_parity_errors(void)
{
    for (int t = 0; t < 300; t++) {
        crypto1_t a, b;
        crypto1_init_key(&a, KEY_B);
        crypto1_word(&a, rnd32(), false);
        b = a;
        uint32_t n = 1 + rnd32() % 20u;
        uint8_t pt[20], fr[23], got[20];
        for (uint32_t i = 0; i < n; i++)
            pt[i] = (uint8_t)rnd32();
        uint32_t nb = mf1_enc_frame(&a, pt, n, 0, fr);
        uint32_t i = rnd32() % n;
        bool data = (t & 1) != 0;
        uint32_t pos = 9 * i + (data ? rnd32() % 8u : 8u);
        fr[pos >> 3] ^= (uint8_t)(1u << (pos & 7));
        bool ok = true;
        CHECK(mf1_dec_frame(&b, fr, nb, 0, got, &ok) == n);
        CHECK(!ok);
        for (uint32_t k = 0; k < n; k++)
            if (k != i || !data)
                CHECK(got[k] == pt[k]);
        if (data)
            CHECK(got[i] != pt[i]);
        CHECK(same(&a, &b));
        /* next frame fine */
        uint8_t nx[3] = {0x12, 0x34, 0x56};
        mf1_enc_frame(&a, nx, 3, 0, fr);
        CHECK(mf1_dec_frame(&b, fr, 27, 0, got, &ok) == 3 && ok && memcmp(got, nx, 3) == 0);
    }
    /* fed bytes ({nr}): a corrupted bit is never silently accepted as the
     * original nr */
    for (int t = 0; t < 300; t++) {
        crypto1_t a, b;
        crypto1_init_key(&a, KEY_A);
        crypto1_word(&a, rnd32(), false);
        b = a;
        uint8_t pt[8], fr[9], got[8];
        for (int i = 0; i < 8; i++)
            pt[i] = (uint8_t)rnd32();
        mf1_enc_frame(&a, pt, 8, 4, fr);
        uint32_t pos = rnd32() % 72u;
        fr[pos >> 3] ^= (uint8_t)(1u << (pos & 7));
        bool ok = true;
        mf1_dec_frame(&b, fr, 72, 4, got, &ok);
        CHECK(!ok || memcmp(got, pt, 8) != 0);
    }
}

static void test_nibbles(void)
{
    crypto1_t a, b;
    crypto1_init_key(&a, KEY_A);
    crypto1_word(&a, 0x01234567u, false);
    for (uint8_t v = 0; v < 16; v++) {
        b = a;
        crypto1_t ks = a;
        uint32_t k = 0;
        for (int i = 0; i < 4; i++)
            k |= (uint32_t)crypto1_bit(&ks, 0, false) << i;
        uint8_t e = mf1_enc_nibble(&a, v);
        CHECK(e == (uint8_t)((v ^ k) & 0xFu));
        CHECK(mf1_dec_nibble(&b, e) == v);
        CHECK(same(&a, &b) && same(&a, &ks));
        CHECK(mf1_enc_nibble(&b, (uint8_t)(v | 0xF0u)) <= 0xF); /* high bits ignored */
        a = b;
    }
}

static void test_bad_nbits(void)
{
    crypto1_t a, b;
    crypto1_init_key(&a, KEY_A);
    crypto1_word(&a, 0xDEADBEEFu, false);
    uint8_t fr[80] = {0}, got[66];
    memset(got, 0x5A, sizeof got);
    for (uint32_t nb = 0; nb <= 600; nb++) {
        if (nb != 0 && nb % 9 == 0)
            continue;
        b = a;
        bool ok = true;
        CHECK(mf1_dec_frame(&b, fr, nb, 0, got, &ok) == 0);
        CHECK(!ok);
        CHECK(b.odd == a.odd && b.even == a.even); /* not clocked */
    }
    CHECK(got[0] == 0x5A);
    /* n = 0 encrypt: nothing written, no clocking */
    b = a;
    fr[0] = 0xEE;
    CHECK(mf1_enc_frame(&b, got, 0, 0, fr) == 0);
    CHECK(fr[0] == 0xEE && b.odd == a.odd && b.even == a.even);
}

/* our framed output == donor put_enc bytes+parity packed; our decrypt ==
 * donor get_enc on the unpacked frame (random n, nfed, data) */
static void test_donor_crosscheck(void)
{
    for (int t = 0; t < 2000; t++) {
        uint8_t key[6];
        for (int i = 0; i < 6; i++)
            key[i] = (uint8_t)rnd32();
        crypto1_t a, b;
        crypto1_init_key(&a, key);
        crypto1_word(&a, rnd32(), false);
        b = a;
        uint32_t n = 1 + rnd32() % 66u, nfed = rnd32() % 6u;
        uint8_t pt[66], tx[66], par[66], fr_ref[75], fr[76];
        for (uint32_t i = 0; i < n; i++)
            pt[i] = (uint8_t)rnd32();
        donor_put_enc(&a, pt, n, nfed, tx, par);
        uint32_t nb_ref = pack(tx, par, n, fr_ref);
        memset(fr, 0xEE, sizeof fr);
        CHECK(mf1_enc_frame(&b, pt, n, nfed, fr) == nb_ref);
        CHECK(memcmp(fr, fr_ref, (nb_ref + 7) / 8) == 0);
        CHECK(fr[(nb_ref + 7) / 8] == 0xEE);
        CHECK(same(&a, &b));

        /* decrypt side: corrupt the frame sometimes */
        crypto1_t c, d;
        crypto1_init_key(&c, key);
        crypto1_word(&c, (uint32_t)t, false);
        d = c;
        if (t & 1) {
            uint32_t pos = rnd32() % nb_ref;
            fr[pos >> 3] ^= (uint8_t)(1u << (pos & 7));
        }
        uint8_t rx[66], rpar[66], pt_ref[66], pt_got[66];
        unpack(fr, n, rx, rpar);
        int r = donor_get_enc(&c, rx, n, nfed, rpar, pt_ref);
        bool ok = false;
        CHECK(mf1_dec_frame(&d, fr, nb_ref, nfed, pt_got, &ok) == n);
        CHECK(memcmp(pt_got, pt_ref, n) == 0);
        CHECK(ok == (r == 0));
        CHECK(same(&c, &d));
    }
}

static void test_be32(void)
{
    uint8_t b[4];
    mf1_put_be32(b, 0x0A0B0C0Du);
    CHECK(b[0] == 0x0A && b[1] == 0x0B && b[2] == 0x0C && b[3] == 0x0D);
    CHECK(mf1_be32(b) == 0x0A0B0C0Du);
    for (int t = 0; t < 100; t++) {
        uint32_t v = rnd32();
        mf1_put_be32(b, v);
        CHECK(mf1_be32(b) == v);
    }
}

int main(void)
{
    test_first_auth_and_read();
    test_nested();
    test_parity_errors();
    test_nibbles();
    test_bad_nbits();
    test_donor_crosscheck();
    test_be32();
    printf("test_mf1_frame: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
