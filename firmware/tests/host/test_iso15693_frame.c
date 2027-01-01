// SPDX-License-Identifier: MIT
/* Host tests for src/iso15693/iso15693_frame.[ch] (docs/m2c-iso15693-design.md §3, §13 S2): the ISO 15693 CRC
 * (iso14b_crc*, C2) against an independent bit-serial model on every known-answer vector of §3.2 (incl. the
 * ISO 15693-3 Annex example), every single byte and 2000 random frames; the AFI rule against iso14b_afi_match over
 * all 65536 pairs; UID print order; timing constants. */
#include <stdio.h>
#include <string.h>

#include "iso14b_cmd.h"
#include "iso15693_frame.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* independent model: bit-serial over ISO/IEC 13239, polynomial x^16 + x^12 + x^5 + 1 processed LSB first
 * (reflected 0x8408), preset 0xFFFF, ones' complement of the register at the end */
static uint16_t model_crc(const uint8_t *d, size_t n)
{
    uint32_t reg = 0xFFFFu;
    for (size_t i = 0; i < n; i++) {
        for (int b = 0; b < 8; b++) {
            const uint32_t bit = ((uint32_t)d[i] >> b) & 1u;
            const uint32_t fb = (reg ^ bit) & 1u;
            reg >>= 1;
            if (fb) reg ^= 0x8408u;
        }
    }
    return (uint16_t)(~reg & 0xFFFFu);
}

static int hexb(const char *s, uint8_t *o)
{
    int n = 0;
    while (*s) {
        if (*s == ' ') { s++; continue; }
        unsigned v;
        if (sscanf(s, "%2x", &v) != 1) break;
        o[n++] = (uint8_t)v;
        s += 2;
    }
    return n;
}

#define UID_AIR "78 56 34 12 50 01 04 E0"   /* E004015012345678 */

static void test_vectors(void)
{
    /* contract §3.2 table: frame -> CRC on the wire (low byte first) */
    static const struct { const char *d; uint8_t lo, hi; } v[] = {
        { "26 01 00", 0xF6, 0x0A },
        { "06 01 00", 0xCD, 0x09 },
        { "16 01 00 00", 0x39, 0x2E },
        { "02 2B", 0x26, 0xA3 },
        { "22 2B " UID_AIR, 0xA0, 0x3C },
        { "02 20 00", 0x47, 0x50 },
        { "02 23 00 03", 0x6C, 0x1B },
        { "22 02 " UID_AIR, 0xAE, 0xF9 },
        { "22 25 " UID_AIR, 0x75, 0xE7 },
        { "00 00 " UID_AIR, 0xAF, 0x96 },
        { "00", 0x78, 0xF0 },
        { "01 0F", 0x68, 0xEE },
        { "01 10", 0x1E, 0x06 },
        { "00 0F " UID_AIR " 00 00 1B 03 01", 0x2C, 0xE2 },
        { "42 21 05 11 22 33 44", 0xA1, 0x2A },
        { "01 02 03 04", 0x91, 0x39 },   /* ISO 15693-3 Annex example [std-check] */
    };
    for (size_t i = 0; i < sizeof v / sizeof v[0]; i++) {
        uint8_t b[40];
        const int n = hexb(v[i].d, b);
        const uint16_t m = model_crc(b, (size_t)n);
        /* model == table (a disagreement would be reported in §15; none) */
        CHECK((uint8_t)m == v[i].lo && (uint8_t)(m >> 8) == v[i].hi);
        CHECK(iso14b_crc(b, (size_t)n) == m);
        uint8_t w[48];
        memcpy(w, b, (size_t)n);
        iso14b_crc_append(w, (size_t)n);
        CHECK(w[n] == v[i].lo && w[n + 1] == v[i].hi);
        CHECK(iso14b_crc_ok(w, (size_t)n + 2));
        w[n + 1] ^= 0x80;
        CHECK(!iso14b_crc_ok(w, (size_t)n + 2));
    }
    const uint8_t chk[] = "123456789";
    CHECK(model_crc(chk, 9) == 0x906Eu);
    CHECK(iso14b_crc(chk, 9) == 0x906Eu);
    /* residue: CRC over data + its (ones'-complemented) CRC is the constant 0xF0B8 before the final complement */
    uint8_t w[12];
    memcpy(w, chk, 9);
    iso14b_crc_append(w, 9);
    CHECK((uint16_t)~model_crc(w, 11) == 0xF0B8u);
}

static void test_random(void)
{
    uint32_t x = 0x15693u;
    uint8_t b[ISO15693_VICC_TX_MAX + 2u];
    for (int it = 0; it < 2000; it++) {
        const size_t n = 1u + (size_t)(it % ISO15693_VICC_TX_MAX);
        for (size_t i = 0; i < n; i++) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            b[i] = (uint8_t)x;
        }
        CHECK(iso14b_crc(b, n) == model_crc(b, n));
        iso14b_crc_append(b, n);
        CHECK(iso14b_crc_ok(b, n + 2));
        b[(size_t)it % (n + 2)] ^= (uint8_t)(1u << (it & 7));   /* any single-bit error is detected */
        CHECK(!iso14b_crc_ok(b, n + 2));
    }
    for (int v = 0; v < 256; v++) {
        const uint8_t c = (uint8_t)v;
        CHECK(iso14b_crc(&c, 1) == model_crc(&c, 1));
    }
}

static void test_afi(void)
{
    int diff = 0, all00 = 0;
    for (int q = 0; q < 256; q++)
        for (int c = 0; c < 256; c++) {
            const bool m = iso15693_afi_match((uint8_t)q, (uint8_t)c);
            diff += m != iso14b_afi_match((uint8_t)q, (uint8_t)c);
            if (q == 0) all00 += m;
        }
    CHECK(diff == 0);
    CHECK(all00 == 256);
    /* the four rule cells */
    CHECK(iso15693_afi_match(0x30, 0x35) && iso15693_afi_match(0x30, 0x30) && !iso15693_afi_match(0x30, 0x45));
    CHECK(iso15693_afi_match(0x05, 0x05) && !iso15693_afi_match(0x05, 0x15) && !iso15693_afi_match(0x05, 0x00));
    CHECK(iso15693_afi_match(0x35, 0x35) && !iso15693_afi_match(0x35, 0x36) && !iso15693_afi_match(0x35, 0x30));
    CHECK(!iso15693_afi_match(0x10, 0x00));   /* a card with AFI 00 answers only to request AFI 00 */
}

static void test_uid(void)
{
    uint8_t air[8], msb[8], back[8];
    hexb(UID_AIR, air);
    iso15693_uid_to_msb(air, msb);
    const uint8_t want[8] = { 0xE0, 0x04, 0x01, 0x50, 0x12, 0x34, 0x56, 0x78 };
    CHECK(memcmp(msb, want, 8) == 0);
    iso15693_uid_to_msb(msb, back);
    CHECK(memcmp(back, air, 8) == 0);
    memcpy(back, air, 8);
    iso15693_uid_to_msb(back, back);   /* in place */
    CHECK(memcmp(back, want, 8) == 0);
    CHECK(air[7] == ISO15693_UID_MSB);
}

static void test_constants(void)
{
    CHECK(ISO15693_T1_NOM_NFC == 4352u && ISO15693_T1_MIN_NFC == 4320u && ISO15693_T1_MAX_NFC == 4384u);
    CHECK(ISO15693_T1_NOM_NFC - ISO15693_T1_MIN_NFC == 32u && ISO15693_T1_MAX_NFC - ISO15693_T1_NOM_NFC == 32u);
    CHECK(ISO15693_VICC_T1_NFC == 4352u);
    CHECK(ISO15693_T3_MIN_NFC == 6432u && ISO15693_T3_MIN_LOW_NFC == 12576u);
    CHECK(ISO15693_WRITE_MAX_NFC == 271200u);   /* 20 ms at 13.56 MHz */
    CHECK(ISO15693_VICC_TX_MAX + 2u == 162u && ISO15693_VICC_TX_MAX_LOW + 2u == 40u);
    CHECK(ISO15693_VCD_TX_MAX == 64u && ISO15693_VICC_RX_MAX == 64u);
    /* t1 in tag ticks (5 per 1/fc) fits the 16-bit HAL start (§2.5) */
    CHECK(ISO15693_VICC_T1_NFC * 5u < 32767u);
    /* custom range helper */
    CHECK(ISO15693_IS_CUSTOM(0xA0) && ISO15693_IS_CUSTOM(0xDF) && !ISO15693_IS_CUSTOM(0x9F) &&
          !ISO15693_IS_CUSTOM(0xE0) && !ISO15693_IS_CUSTOM(0x00));
    int nc = 0;
    for (int c = 0; c < 256; c++) nc += ISO15693_IS_CUSTOM((uint8_t)c);
    CHECK(nc == 64);
}

int main(void)
{
    test_vectors();
    test_random();
    test_afi();
    test_uid();
    test_constants();
    printf("test_iso15693_frame: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
