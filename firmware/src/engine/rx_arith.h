// SPDX-License-Identifier: MIT
/* M3-S6 (docs/m3-design.md §8.2, D-S6.6): helper-free integer arithmetic for rx_decode.c's SRAM build
 * (RF_SNIFF_DECODE_RAM=1, the ratio-25 app): the same results as the C operators `/`, `%` and the 64-bit
 * product for every input the decoder gives them, without a call into the SDK's flash-resident division /
 * 64-bit multiply helpers (an XIP miss each under the §8.2 always-miss budget). Included by rx_decode.c
 * only under RF_SNIFF_DECODE_RAM; tests/host/test_rx_arith.c checks every helper against the operator.
 * SNIFF_RAM(name) is the includer's section macro (default: the plain name). */
#ifndef RX_ARITH_H
#define RX_ARITH_H

#include <stdint.h>

#ifndef SNIFF_RAM
#define SNIFF_RAM(name) name
#endif

/* x / d for d > 0, shift-subtract (no helper call) */
static inline uint32_t SNIFF_RAM(rx_udiv)(uint32_t x, uint32_t d)
{
    uint32_t q = 0u, bit = 1u;
    while (d < x && (d & 0x80000000u) == 0u) {
        d <<= 1;
        bit <<= 1;
    }
    while (bit != 0u) {
        if (x >= d) {
            x -= d;
            q |= bit;
        }
        d >>= 1;
        bit >>= 1;
    }
    return q;
}
/* x / p (C semantics: truncation toward zero), p > 0 */
static inline int32_t SNIFF_RAM(rx_div)(int32_t x, int32_t p)
{
    if (x == INT32_MIN)
        return x / p;
    return x >= 0 ? (int32_t)rx_udiv((uint32_t)x, (uint32_t)p) : -(int32_t)rx_udiv((uint32_t)-x, (uint32_t)p);
}
/* x % p (C semantics: the result has the sign of x), p > 0 */
static inline int32_t SNIFF_RAM(rx_mod)(int32_t x, int32_t p)
{
    if (x >= 0 && x < 8 * p) {                /* the usual case: |x| within a few half-bits */
        while (x >= p) x -= p;
        return x;
    }
    if (x < 0 && x > -8 * p) {
        while (x <= -p) x += p;
        return x;
    }
    return x - rx_div(x, p) * p;
}
/* (int64_t)a * b; |a| < 2^15 and |b| <= 2^16 (every call: a <= p = 16 cycles_per_fc <= 16000 or a small
 * count, b <= H = 64 cycles_per_fc <= 64000 or a small quotient): |a * b| < 2^31, the 32-bit product is
 * exact; anything else takes the 64-bit operator */
static inline int64_t SNIFF_RAM(rx_mul64)(int32_t a, int32_t b)
{
    if ((uint32_t)a + 32767u < 65535u && (uint32_t)b + 65536u <= 131072u)
        return (int64_t)(a * b);
    return (int64_t)a * b;
}

#endif /* RX_ARITH_H */
