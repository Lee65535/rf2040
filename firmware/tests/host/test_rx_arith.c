// SPDX-License-Identifier: MIT
/* M3-S6 (docs/m3-design.md §8.2, D-S6.6): src/engine/rx_arith.h, the helper-free `/`, `%` and 64-bit
 * product of rx_decode.c's SRAM build, against the C operators: exact multiples of p and their
 * neighbours (the loop bounds of rx_mod's fast path), both signs, the fast-path limits +-8p, INT32_MIN /
 * INT32_MAX, the decoder's periods at both ratios plus random p, and rx_mul64's 32-bit-product window
 * edges (in and just outside). The decoder's own tests (test_rx_decode_ram, test_air14a_ram,
 * test_sniff14a_dec_ram) run the helpers in place; this one reaches the exact-multiple cases they miss
 * (mutation check, §15.14). Domain: 0 < p, 8 p < 2^31 (the decoder: p <= 16000). */
#include <stdio.h>
#include <stdint.h>

#include "rx_arith.h"

static int checks, fails;
#define CHECK(c, ...) do { checks++; if (!(c)) { if (++fails < 20) { printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t rng = 0x12345678u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }

static void div_mod(int32_t x, int32_t p)
{
    CHECK(rx_div(x, p) == x / p, "rx_div(%ld, %ld) = %ld, want %ld", (long)x, (long)p, (long)rx_div(x, p), (long)(x / p));
    CHECK(rx_mod(x, p) == x % p, "rx_mod(%ld, %ld) = %ld, want %ld", (long)x, (long)p, (long)rx_mod(x, p), (long)(x % p));
}

static void mul(int32_t a, int32_t b)
{
    CHECK(rx_mul64(a, b) == (int64_t)a * b, "rx_mul64(%ld, %ld)", (long)a, (long)b);
}

int main(void)
{
    /* periods: 1, small, the decoder's p = 16 cpf and h = 4 / 8 cpf at both ratios, the 16000 cap, random */
    int32_t ps[64];
    unsigned np = 0;
    const int32_t fixed[] = { 1, 2, 3, 7, 40, 80, 100, 160, 200, 250, 400, 1600, 16000, 65535, 0x0FFFFFFF };   /* 8 p must fit int32 */
    for (unsigned i = 0; i < sizeof fixed / sizeof fixed[0]; i++) ps[np++] = fixed[i];
    while (np < 64u) ps[np++] = (int32_t)(1u + rnd() % 20000u);

    for (unsigned i = 0; i < np; i++) {
        const int32_t p = ps[i];
        for (int32_t k = -20; k <= 20; k++) {
            const int64_t m = (int64_t)k * p;
            for (int32_t d = -2; d <= 2; d++) {
                const int64_t x = m + d;
                if (x >= INT32_MIN && x <= INT32_MAX) div_mod((int32_t)x, p);
            }
        }
        div_mod(INT32_MIN, p);
        div_mod(INT32_MIN + 1, p);
        div_mod(INT32_MAX, p);
        div_mod(0, p);
        for (int n = 0; n < 2000; n++) div_mod((int32_t)rnd(), p);
        for (int n = 0; n < 2000; n++) div_mod((int32_t)(rnd() % 40000u) - 20000, p);
    }
    for (int n = 0; n < 200000; n++) {
        const uint32_t x = rnd(), d = 1u + (rnd() >> (rnd() & 31u));
        CHECK(rx_udiv(x, d) == x / d, "rx_udiv(%lu, %lu)", (unsigned long)x, (unsigned long)d);
    }
    CHECK(rx_udiv(0xFFFFFFFFu, 0x80000000u) == 1u, "rx_udiv high d");
    CHECK(rx_udiv(0x80000000u, 0x80000001u) == 0u, "rx_udiv x < d");

    /* rx_mul64: the 32-bit window edges (a in [-32767, 32767], b in [-65536, 65536]) and past them */
    const int32_t as[] = { 0, 1, -1, 16000, -16000, 32766, 32767, 32768, -32767, -32768, 65536, INT32_MAX, INT32_MIN };
    const int32_t bs[] = { 0, 1, -1, 64000, -64000, 65535, 65536, 65537, -65535, -65536, -65537, INT32_MAX, INT32_MIN };
    for (unsigned i = 0; i < sizeof as / sizeof as[0]; i++)
        for (unsigned j = 0; j < sizeof bs / sizeof bs[0]; j++) mul(as[i], bs[j]);
    for (int n = 0; n < 200000; n++) mul((int32_t)rnd() >> (rnd() & 31u), (int32_t)rnd() >> (rnd() & 31u));

    printf("test_rx_arith: %d checks, %d failures\n", checks, fails);
    return fails != 0;
}
