// SPDX-License-Identifier: MIT
/* Host tests for src/iso14b/iso14b_frame.c (docs/m2c-iso14b-design.md §3): CRC_B against an independent bitwise
 * model (every known-answer vector of the table plus random frames), append / verify, FWT and FSC tables. */
#include <stdio.h>
#include <string.h>

#include "iso14b_frame.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* independent model: bit-serial, shift right, polynomial 0x8408 (reflected 0x1021) */
static uint16_t model_crc(const uint8_t *d, size_t n)
{
    uint32_t crc = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        for (int b = 0; b < 8; b++) {
            uint32_t in = ((uint32_t)d[i] >> b) & 1u;
            uint32_t fb = (crc ^ in) & 1u;
            crc >>= 1;
            if (fb) crc ^= 0x8408u;
        }
    }
    return (uint16_t)(crc ^ 0xFFFFu);
}

static int hexb(const char *s, uint8_t *o)
{
    int n = 0;
    while (*s) {
        if (*s == ' ') { s++; continue; }
        unsigned v;
        sscanf(s, "%2x", &v);
        o[n++] = (uint8_t)v;
        s += 2;
    }
    return n;
}

static void test_vectors(void)
{
    /* contract §3 table: data -> CRC bytes on the wire (low first) */
    static const struct { const char *d; uint8_t lo, hi; } v[] = {
        { "05 00 00", 0x71, 0xFF }, { "05 00 08", 0x39, 0x73 }, { "05 00 04", 0x55, 0xB9 },
        { "05 00 0C", 0x1D, 0x35 }, { "15", 0x54, 0xB7 },       { "F5", 0x5A, 0x50 },
        { "50 12 34 56 78", 0xE5, 0xDD }, { "00", 0x78, 0xF0 }, { "08", 0x30, 0x7C },
        { "00 36 00 00 08", 0x57, 0x44 },
        { "50 12 34 56 78 00 00 00 00 00 81 81", 0xC2, 0x2E },
        { "1D 12 34 56 78 00 08 01 00", 0xD8, 0x62 },
    };
    for (size_t i = 0; i < sizeof v / sizeof v[0]; i++) {
        uint8_t b[32];
        int n = hexb(v[i].d, b);
        uint16_t m = model_crc(b, (size_t)n);
        /* the model and the table agree (no disagreement found: §15) */
        CHECK((uint8_t)m == v[i].lo && (uint8_t)(m >> 8) == v[i].hi);
        CHECK(iso14b_crc(b, (size_t)n) == m);
        uint8_t w[40];
        memcpy(w, b, (size_t)n);
        iso14b_crc_append(w, (size_t)n);
        CHECK(w[n] == v[i].lo && w[n + 1] == v[i].hi);
        CHECK(iso14b_crc_ok(w, (size_t)n + 2));
        w[n] ^= 1;
        CHECK(!iso14b_crc_ok(w, (size_t)n + 2));
    }
    const uint8_t chk[] = "123456789";
    CHECK(model_crc(chk, 9) == 0x906Eu);
    CHECK(iso14b_crc(chk, 9) == 0x906Eu);
    CHECK(iso14b_crc(chk, 0) == 0x0000u);   /* init FFFF, xorout FFFF */
}

static void test_random(void)
{
    uint32_t x = 0x1234567u;
    uint8_t b[ISO14B_FRAME_MAX + 2];
    for (int it = 0; it < 2000; it++) {
        size_t n = 1 + (it % 254);
        for (size_t i = 0; i < n; i++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            b[i] = (uint8_t)x;
        }
        CHECK(iso14b_crc(b, n) == model_crc(b, n));
        iso14b_crc_append(b, n);
        CHECK(iso14b_crc_ok(b, n + 2));
        /* single-bit error anywhere is detected */
        b[it % (n + 2)] ^= (uint8_t)(1u << (it & 7));
        CHECK(!iso14b_crc_ok(b, n + 2));
    }
    /* every single byte value */
    for (int v = 0; v < 256; v++) {
        uint8_t c = (uint8_t)v;
        CHECK(iso14b_crc(&c, 1) == model_crc(&c, 1));
    }
}

static void test_crc_ok_args(void)
{
    const uint8_t a[] = { 0x00, 0x00 };
    CHECK(!iso14b_crc_ok(a, 0));
    CHECK(!iso14b_crc_ok(a, 2));
    const uint8_t w[] = { 0x00, 0x78, 0xF0 };
    CHECK(iso14b_crc_ok(w, 3));
    /* wire order: low byte first; swapped is wrong */
    const uint8_t sw[] = { 0x00, 0xF0, 0x78 };
    CHECK(!iso14b_crc_ok(sw, 3));
}

static void test_timing(void)
{
    for (uint8_t f = 0; f <= 14; f++)
        CHECK(iso14b_fwt_nfc(f) == (4096u << f));
    CHECK(iso14b_fwt_nfc(4) == 65536u);     /* 4.83 ms */
    CHECK(iso14b_fwt_nfc(15) == iso14b_fwt_nfc(4));
    CHECK(iso14b_fwt_nfc(200) == iso14b_fwt_nfc(4));
    CHECK(iso14b_fwt_nfc(9) == 4096u * 512u);   /* 154.7 ms */
    static const uint16_t fsc[9] = { 16, 24, 32, 40, 48, 64, 96, 128, 256 };
    for (uint8_t i = 0; i < 9; i++)
        CHECK(iso14b_fsc_bytes(i) == fsc[i]);
    for (uint8_t i = 9; i < 16; i++)
        CHECK(iso14b_fsc_bytes(i) == 256);
    CHECK(ISO14B_ETU_NFC == 128 && ISO14B_FS_NFC == 16 && ISO14B_TR0_MIN_NFC == 64 * ISO14B_FS_NFC);
    CHECK(ISO14B_TR0_ATQB_MAX_NFC == 256 * ISO14B_FS_NFC);
    CHECK(ISO14B_TR1_MIN_NFC == 80 * ISO14B_FS_NFC && ISO14B_TR1_MAX_NFC == 200 * ISO14B_FS_NFC);
    CHECK(ISO14B_FRAME_MAX == iso14b_fsc_bytes(8));
    CHECK(ISO14B_PICC_RX_MAX == iso14b_fsc_bytes(5));
}

int main(void)
{
    test_vectors();
    test_random();
    test_crc_ok_args();
    test_timing();
    printf("test_iso14b_frame: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
