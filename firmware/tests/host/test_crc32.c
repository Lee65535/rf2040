// SPDX-License-Identifier: MIT
/* Host test of the shared CRC-32 (docs/m3-design.md §4.2; src/store/rf_crc32.[ch]):
 *  - check value: "123456789" -> 0xCBF43926 (IEEE reflected, init/xorout 0xFFFFFFFF);
 *  - empty input -> 0; known vectors ("a" -> 0xE8B7BE43, 32 x 0x00 -> 0x190A55AD, 32 x 0xFF ->
 *    0xFF6CAB0B);
 *  - streaming: every split of a 1 KB buffer through rf_crc32_update equals the one-shot value;
 *  - against a bitwise reference (one bit per step, 0xEDB88320) on random lengths 0..4096.
 * Pure: links src/store/rf_crc32.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rf_crc32.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t ref_crc(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        c ^= p[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ ((c & 1u) ? 0xEDB88320u : 0u);
    }
    return ~c;
}

int main(void)
{
    CHECK(rf_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u, "check value %08X",
          rf_crc32((const uint8_t *)"123456789", 9));
    CHECK(rf_crc32(NULL, 0) == 0u, "empty");
    CHECK(rf_crc32((const uint8_t *)"a", 1) == 0xE8B7BE43u, "a");
    uint8_t z[32], f[32];
    memset(z, 0, sizeof z);
    memset(f, 0xFF, sizeof f);
    CHECK(rf_crc32(z, 32) == 0x190A55ADu, "zeros %08X", rf_crc32(z, 32));
    CHECK(rf_crc32(f, 32) == 0xFF6CAB0Bu, "ones %08X", rf_crc32(f, 32));

    static uint8_t buf[4096];
    uint32_t rng = 0x2040u;
    for (uint32_t i = 0; i < sizeof buf; i++) {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        buf[i] = (uint8_t)rng;
    }
    uint32_t whole = rf_crc32(buf, 1024);
    for (uint32_t k = 0; k <= 1024; k++) {
        uint32_t c = rf_crc32_update(rf_crc32_update(0, buf, k), buf + k, 1024 - k);
        CHECK(c == whole, "split %u", k);
    }
    for (int t = 0; t < 200; t++) {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        uint32_t n = rng % (sizeof buf + 1u);
        CHECK(rf_crc32(buf, n) == ref_crc(buf, n), "ref len %u", n);
    }
    printf("test_crc32: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
