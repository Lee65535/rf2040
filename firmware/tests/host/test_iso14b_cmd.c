// SPDX-License-Identifier: MIT
/* Host tests for src/iso14b/iso14b_cmd.c (docs/m2c-iso14b-design.md §9.1): builders, parsers, round trips, AFI matrix. */
#include <stdio.h>
#include <string.h>

#include "iso14b_cmd.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void test_reqb(void)
{
    uint8_t b[4];
    CHECK(iso14b_build_reqb(b, 0x00, 0, false, false) == 3 && !memcmp(b, "\x05\x00\x00", 3));
    CHECK(iso14b_build_reqb(b, 0x00, 0, true, false) == 3 && !memcmp(b, "\x05\x00\x08", 3));
    CHECK(iso14b_build_reqb(b, 0x00, 2, false, false) == 3 && !memcmp(b, "\x05\x00\x02", 3));
    CHECK(iso14b_build_reqb(b, 0x00, 4, true, false) == 3 && !memcmp(b, "\x05\x00\x0C", 3));
    CHECK(iso14b_build_reqb(b, 0xA5, 3, true, true) == 3 && !memcmp(b, "\x05\xA5\x1B", 3));
    CHECK(iso14b_build_reqb(b, 0, 5, false, false) == 0);
    CHECK(iso14b_build_reqb(NULL, 0, 0, false, false) == 0);
    /* round trip over everything */
    for (int afi = 0; afi < 256; afi += 17)
        for (uint8_t n = 0; n <= 4; n++)
            for (int w = 0; w < 2; w++)
                for (int e = 0; e < 2; e++) {
                    uint8_t a, ne; bool wu, ex;
                    iso14b_build_reqb(b, (uint8_t)afi, n, w, e);
                    CHECK(iso14b_parse_reqb(b, 3, &a, &ne, &wu, &ex));
                    CHECK(a == afi && ne == n && wu == (bool)w && ex == (bool)e);
                }
    uint8_t a, ne; bool wu, ex;
    CHECK(!iso14b_parse_reqb((const uint8_t *)"\x05\x00\x05", 3, &a, &ne, &wu, &ex));   /* n = 5 RFU */
    CHECK(!iso14b_parse_reqb((const uint8_t *)"\x05\x00\x07", 3, &a, &ne, &wu, &ex));
    CHECK(!iso14b_parse_reqb((const uint8_t *)"\x05\x00\x20", 3, &a, &ne, &wu, &ex));   /* RFU b6 */
    CHECK(!iso14b_parse_reqb((const uint8_t *)"\x15\x00\x00", 3, &a, &ne, &wu, &ex));   /* not 05 */
    CHECK(!iso14b_parse_reqb((const uint8_t *)"\x05\x00", 2, &a, &ne, &wu, &ex));
    CHECK(!iso14b_parse_reqb((const uint8_t *)"\x05\x00\x00\x00", 4, &a, &ne, &wu, &ex));
    CHECK(!iso14b_parse_reqb(NULL, 3, &a, &ne, &wu, &ex));
    CHECK(iso14b_parse_reqb((const uint8_t *)"\x05\x00\x00", 3, NULL, NULL, NULL, NULL));
}

static void test_slot(void)
{
    uint8_t b[2];
    CHECK(iso14b_build_slot_marker(b, 2) == 1 && b[0] == 0x15);
    CHECK(iso14b_build_slot_marker(b, 16) == 1 && b[0] == 0xF5);
    CHECK(iso14b_build_slot_marker(b, 1) == 0);
    CHECK(iso14b_build_slot_marker(b, 17) == 0);
    for (int s = 2; s <= 16; s++) {
        iso14b_build_slot_marker(b, (uint8_t)s);
        CHECK(iso14b_parse_slot_marker(b, 1) == s);
        uint8_t a, ne; bool wu, ex;
        CHECK(!iso14b_parse_reqb(b, 1, &a, &ne, &wu, &ex));
    }
    CHECK(iso14b_parse_slot_marker((const uint8_t *)"\x05", 1) == -1);   /* high nibble 0: REQB, not a marker */
    CHECK(iso14b_parse_slot_marker((const uint8_t *)"\x16", 1) == -1);
    CHECK(iso14b_parse_slot_marker((const uint8_t *)"\x15\x00", 2) == -1);
    CHECK(iso14b_parse_slot_marker((const uint8_t *)"\x15", 0) == -1);
    CHECK(iso14b_parse_slot_marker(NULL, 1) == -1);
}

static void test_attrib_hltb(void)
{
    const uint8_t pupi[4] = { 0x12, 0x34, 0x56, 0x78 };
    uint8_t b[40];
    CHECK(iso14b_build_attrib(b, sizeof b, pupi, 0x00, 0x08, 0x01, 0x00, NULL, 0) == 9);
    CHECK(!memcmp(b, "\x1D\x12\x34\x56\x78\x00\x08\x01\x00", 9));
    const uint8_t inf[3] = { 1, 2, 3 };
    CHECK(iso14b_build_attrib(b, sizeof b, pupi, 1, 2, 3, 4, inf, 3) == 12);
    CHECK(!memcmp(b + 5, "\x01\x02\x03\x04\x01\x02\x03", 7));
    CHECK(iso14b_build_attrib(b, 11, pupi, 1, 2, 3, 4, inf, 3) == 0);
    CHECK(iso14b_build_attrib(b, 12, pupi, 1, 2, 3, 4, inf, 3) == 12);
    CHECK(iso14b_build_attrib(b, 8, pupi, 1, 2, 3, 4, NULL, 0) == 0);
    CHECK(iso14b_build_attrib(b, 99, pupi, 1, 2, 3, 4, NULL, 5) == 0);
    CHECK(iso14b_build_hltb(b, pupi) == 5 && !memcmp(b, "\x50\x12\x34\x56\x78", 5));
}

static void test_atqb(void)
{
    uint8_t d[13] = { 0x50, 1, 2, 3, 4, 5, 6, 7, 8, 0x01, 0x85, 0x91, 0x70 };
    iso14b_atqb_t a;
    CHECK(iso14b_parse_atqb(d, 13, &a));
    CHECK(!memcmp(a.pupi, d + 1, 4) && !memcmp(a.app, d + 5, 4) && !memcmp(a.proto, d + 9, 4) && a.proto_len == 4);
    CHECK(a.bitrate == 0x01 && a.fsci == 8 && a.proto_type == 5 && a.fwi == 9 && a.adc == 0 && a.fo == 1 && a.sfgi == 7);
    d[11] = 0x4E;   /* FWI 4, ADC 3, FO 2 */
    CHECK(iso14b_parse_atqb(d, 12, &a) && a.proto_len == 3 && a.fwi == 4 && a.adc == 3 && a.fo == 2 && a.sfgi == 0);
    uint8_t o[14];
    CHECK(iso14b_build_atqb(o, &a) == 12 && !memcmp(o, d, 12));
    CHECK(iso14b_parse_atqb(d, 13, &a) && iso14b_build_atqb(o, &a) == 13 && !memcmp(o, d, 13));
    CHECK(!iso14b_parse_atqb(d, 11, &a));
    CHECK(!iso14b_parse_atqb(d, 14, &a));
    d[0] = 0x51;
    CHECK(!iso14b_parse_atqb(d, 12, &a));
    a.proto_len = 5;
    CHECK(iso14b_build_atqb(o, &a) == 0);
}

static void test_afi(void)
{
    /* request 00 matches everything */
    for (int c = 0; c < 256; c++)
        CHECK(iso14b_afi_match(0x00, (uint8_t)c));
    /* request X0: card family X */
    for (int c = 0; c < 256; c++)
        CHECK(iso14b_afi_match(0x30, (uint8_t)c) == ((c >> 4) == 3));
    /* otherwise exact (covers 0Y) */
    for (int r = 1; r < 256; r++) {
        if ((r & 0x0F) == 0) continue;
        for (int c = 0; c < 256; c++)
            CHECK(iso14b_afi_match((uint8_t)r, (uint8_t)c) == (r == c));
    }
    CHECK(!iso14b_afi_match(0x01, 0x00) && iso14b_afi_match(0x01, 0x01));
}

int main(void)
{
    test_reqb();
    test_slot();
    test_attrib_hltb();
    test_atqb();
    test_afi();
    printf("test_iso14b_cmd: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
