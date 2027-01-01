// SPDX-License-Identifier: MIT
/* Host test of the 14A reader framing helpers (docs/m3-design.md §3.8; src/app/rf_reader_frame.[ch]):
 *  - rf_rd14a_frame with parity = iso14a_frame_bits of the bytes (+ CRC_A) for random frames of every
 *    length and last_bits; REQA (7 bits, no parity); parity off = the raw bit stream, 8 (len-1) + lb bits;
 *    every refusal (len 0, lb > 8, CRC with a partial byte, too long, max_bits too small, NULL);
 *  - rf_rd14a_unframe_ignore: bytes back from framed streams whose parity bits are random (ignored),
 *    trailing 1..8-bit groups, the return = the whole answer's size with at most max bytes written;
 *  - rf_rd14a_unframe_rawpar: ceil(nbits/8) raw bytes (bits beyond nbits masked), ndata = the
 *    de-interleaved count, last_bits = nbits & 7, at most max written. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"
#include "rf_reader_frame.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t g_rng = 0x12345678u;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

static unsigned bit_at(const uint8_t *b, size_t i)
{
    return (b[i >> 3] >> (i & 7u)) & 1u;
}

#define BITS_MAX ISO14A_MAX_FRAME_BITS
#define BUF ((BITS_MAX + 7u) / 8u + 4u)

static void test_frame(void)
{
    uint8_t tx[ISO14A_MAX_FRAME_BYTES], ref[ISO14A_MAX_FRAME_BYTES + 2u], a[BUF], b[BUF];
    /* REQA: 7 bits, no parity, no CRC */
    const uint8_t reqa = 0x26u;
    memset(a, 0xEE, sizeof a);
    CHECK(rf_rd14a_frame(&reqa, 1, 7, false, true, a, BITS_MAX) == 7u && (a[0] & 0x7Fu) == 0x26u, "REQA");
    for (int it = 0; it < 4000; it++) {
        const bool crc = (rnd() & 1u) != 0u;
        const size_t maxlen = crc ? ISO14A_MAX_FRAME_BYTES - 2u : ISO14A_MAX_FRAME_BYTES;
        const size_t len = 1u + rnd() % maxlen;
        const uint8_t lb = crc ? (uint8_t)((rnd() & 1u) ? 0u : 8u) : (uint8_t)(rnd() % 9u);
        const unsigned l = lb == 0u ? 8u : lb;
        for (size_t i = 0; i < len; i++) {
            tx[i] = (uint8_t)rnd();
        }
        memcpy(ref, tx, len);
        size_t n = len;
        if (crc) {
            iso14a_append_crc(ref, len);
            n += 2u;
        }
        const size_t nb = 8u * (n - 1u) + (crc ? 8u : l);
        /* parity on = iso14a_frame_bits */
        memset(a, 0, sizeof a);
        memset(b, 0, sizeof b);
        const size_t ra = rf_rd14a_frame(tx, len, lb, crc, true, a, BITS_MAX);
        const size_t rb = iso14a_frame_bits(ref, nb, true, b, BITS_MAX);
        CHECK(ra == rb && ra != 0u && memcmp(a, b, (ra + 7u) / 8u) == 0, "parity frame len %zu lb %u crc %d", len,
              lb, crc);
        /* parity off = the raw stream */
        memset(a, 0xA5, sizeof a);
        const size_t r0 = rf_rd14a_frame(tx, len, lb, crc, false, a, BITS_MAX);
        CHECK(r0 == nb, "raw frame bits %zu want %zu", r0, nb);
        bool same = true;
        for (size_t i = 0; i < nb && same; i++) {
            same = bit_at(a, i) == bit_at(ref, i);
        }
        CHECK(same, "raw frame stream len %zu", len);
        if (nb & 7u) {
            CHECK((a[nb / 8u] >> (nb & 7u)) == 0u, "raw frame: bits past the end cleared");
        }
        /* max_bits one short */
        CHECK(rf_rd14a_frame(tx, len, lb, crc, false, a, nb - 1u) == 0u, "raw max_bits short");
    }
    /* refusals */
    CHECK(rf_rd14a_frame(tx, 0, 0, false, true, a, BITS_MAX) == 0u, "len 0");
    CHECK(rf_rd14a_frame(tx, 1, 9, false, true, a, BITS_MAX) == 0u, "lb 9");
    CHECK(rf_rd14a_frame(tx, 2, 4, true, true, a, BITS_MAX) == 0u, "CRC with a partial byte");
    CHECK(rf_rd14a_frame(tx, ISO14A_MAX_FRAME_BYTES - 1u, 0, true, true, a, BITS_MAX) == 0u, "too long with CRC");
    CHECK(rf_rd14a_frame(tx, ISO14A_MAX_FRAME_BYTES - 2u, 0, true, true, a, BITS_MAX) != 0u, "64 + CRC fits");
    CHECK(rf_rd14a_frame(tx, ISO14A_MAX_FRAME_BYTES + 1u, 0, false, false, a, 9999u) == 0u, "too long raw");
    CHECK(rf_rd14a_frame(NULL, 1, 0, false, true, a, BITS_MAX) == 0u && rf_rd14a_frame(tx, 1, 0, false, true, NULL,
                                                                                        BITS_MAX) == 0u, "NULL");
}

static void test_unframe_ignore(void)
{
    uint8_t data[ISO14A_MAX_FRAME_BYTES], bits[BUF], out[ISO14A_MAX_FRAME_BYTES + 8u];
    for (int it = 0; it < 4000; it++) {
        const size_t full = rnd() % (ISO14A_MAX_FRAME_BYTES);
        const size_t rest = (full == 0u) ? 1u + rnd() % 8u : rnd() % 9u;   /* 0..8 data bits trailing */
        const size_t need = full + (rest ? 1u : 0u);
        for (size_t i = 0; i < need; i++) {
            data[i] = (uint8_t)rnd();
        }
        if (rest) {
            data[full] &= (uint8_t)((1u << rest) - 1u);
        }
        /* framed stream: 8 data + random "parity" per full byte, then the rest's data bits */
        memset(bits, 0, sizeof bits);
        size_t nb = 0;
        for (size_t k = 0; k < need; k++) {
            const size_t m = k < full ? 8u : rest;
            for (size_t j = 0; j < m; j++, nb++) {
                bits[nb >> 3] |= (uint8_t)(((data[k] >> j) & 1u) << (nb & 7u));
            }
            if (k < full) {
                bits[nb >> 3] |= (uint8_t)((rnd() & 1u) << (nb & 7u));
                nb++;
            }
        }
        const size_t max = rnd() % (need + 3u);
        memset(out, 0xC3, sizeof out);
        uint8_t lb = 0xFF;
        const size_t r = rf_rd14a_unframe_ignore(bits, nb, out, max, &lb);
        CHECK(r == need, "ignore need %zu got %zu", need, r);
        const size_t w = need < max ? need : max;
        CHECK(memcmp(out, data, w) == 0, "ignore bytes");
        bool canary = true;
        for (size_t i = w; i < sizeof out; i++) {
            canary = canary && out[i] == 0xC3u;
        }
        CHECK(canary, "ignore wrote past min(need, max)");
        CHECK(lb == ((rest == 0u || rest == 8u) ? 0u : rest), "ignore last bits %u rest %zu", lb, rest);
    }
    uint8_t lb = 0xFF;
    CHECK(rf_rd14a_unframe_ignore(bits, 0, out, 4, &lb) == 0u && lb == 0u, "empty");
}

static void test_unframe_rawpar(void)
{
    uint8_t bits[BUF], out[BUF + 8u];
    for (int it = 0; it < 4000; it++) {
        const size_t nb = 1u + rnd() % BITS_MAX;
        for (size_t i = 0; i < sizeof bits; i++) {
            bits[i] = (uint8_t)rnd();
        }
        const size_t need = (nb + 7u) / 8u;
        const size_t max = rnd() % (need + 3u);
        memset(out, 0x5A, sizeof out);
        uint8_t lb = 0xFF;
        size_t nd = 9999;
        const size_t r = rf_rd14a_unframe_rawpar(bits, nb, out, max, &lb, &nd);
        CHECK(r == need, "rawpar need");
        CHECK(nd == nb / 9u + (nb % 9u ? 1u : 0u), "rawpar ndata");
        CHECK(lb == (nb & 7u), "rawpar last bits");
        const size_t w = need < max ? need : max;
        bool ok = true;
        for (size_t i = 0; i < w * 8u && i < nb && ok; i++) {
            ok = bit_at(out, i) == bit_at(bits, i);
        }
        for (size_t i = nb; i < w * 8u && ok; i++) {
            ok = bit_at(out, i) == 0u;
        }
        for (size_t i = w; i < sizeof out && ok; i++) {
            ok = out[i] == 0x5Au;
        }
        CHECK(ok, "rawpar bytes nb %zu max %zu", nb, max);
    }
    /* 2 bytes + parity = 18 bits -> 3 raw bytes, n = 2 */
    size_t nd = 0;
    uint8_t lb = 0;
    CHECK(rf_rd14a_unframe_rawpar(bits, 18, out, sizeof out, &lb, &nd) == 3u && nd == 2u && lb == 2u, "ATQA raw");
    CHECK(rf_rd14a_unframe_rawpar(bits, 18, NULL, 0, NULL, NULL) == 3u, "NULL outputs");
}

int main(void)
{
    test_frame();
    test_unframe_ignore();
    test_unframe_rawpar();
    printf("test_reader_frame: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
