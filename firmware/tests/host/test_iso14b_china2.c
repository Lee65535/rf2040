// SPDX-License-Identifier: MIT
/* Host tests for src/iso14b/iso14b_china2.c (docs/m2c-iso14b-design.md §9.3): the CHINA_II card image and handler,
 * the generic card. All CHINA_II behaviour is unverified on real cards (§14.5); this checks the contract. */
#include <stdio.h>
#include <string.h>

#include "iso14b_china2.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void test_china2(void)
{
    const uint8_t uid[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    iso14b_card_t c;
    memset(&c, 0xAA, sizeof c);
    iso14b_china2_card(&c, uid);
    CHECK(!memcmp(c.pupi, "\0\0\0\0", 4));
    CHECK(!memcmp(c.app, "\xD1\x03\x86\x0C", 4));
    CHECK(c.proto_len == 3 && !memcmp(c.proto, "\x00\x80\x80", 3) && c.proto[3] == 0);
    CHECK(c.afi == 0 && c.attrib_cid_echo == 1 && c.on_frame == iso14b_china2_frame && c.ctx == uid);

    iso14b_picc_t p;
    iso14b_picc_init(&p, &c, 1);
    uint8_t atqb[16];
    CHECK(iso14b_picc_atqb(&p, atqb) == 12);
    iso14b_atqb_t a;
    CHECK(iso14b_parse_atqb(atqb, 12, &a));
    CHECK(a.fsci == 8 && a.proto_type == 0 && a.fwi == 8 && a.fo == 0 && a.adc == 0 && a.bitrate == 0);
    CHECK(iso14b_fsc_bytes(a.fsci) == 256 && iso14b_fwt_nfc(a.fwi) == 4096u << 8);

    uint8_t out[16];
    memset(out, 0xEE, sizeof out);
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\x36\x00\x00\x08", 5, out, 16) == 10);
    CHECK(!memcmp(out, uid, 8) && out[8] == 0x90 && out[9] == 0x00 && out[10] == 0xEE);
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\x36\x00\x00\x08", 5, out, 9) == 0);   /* buffer too small */
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\x36\x00\x00\x08", 5, out, 10) == 10);
    /* everything else: silence */
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\x36\x00\x00\x09", 5, out, 16) == 0);
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\x36\x00\x00", 4, out, 16) == 0);
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\x36\x00\x00\x08\x00", 6, out, 16) == 0);
    CHECK(iso14b_china2_frame(c.ctx, (const uint8_t *)"\x00\xA4\x00\x00\x00", 5, out, 16) == 0);
    CHECK(iso14b_china2_frame(NULL, (const uint8_t *)"\x00\x36\x00\x00\x08", 5, out, 16) == 0);
    CHECK(iso14b_china2_frame(c.ctx, NULL, 0, out, 16) == 0);
}

static void test_generic(void)
{
    const uint8_t pupi[4] = { 9, 8, 7, 6 };
    iso14b_card_t c;
    memset(&c, 0xAA, sizeof c);
    iso14b_generic_card(&c, pupi);
    CHECK(!memcmp(c.pupi, pupi, 4) && !memcmp(c.app, "\0\0\0\0", 4));
    CHECK(c.proto_len == 3 && !memcmp(c.proto, "\x00\x50\x40", 3));
    CHECK(c.afi == 0 && c.attrib_cid_echo == 0 && c.on_frame == NULL && c.ctx == NULL);
    iso14b_picc_t p;
    iso14b_picc_init(&p, &c, 5);
    uint8_t atqb[16];
    iso14b_atqb_t a;
    CHECK(iso14b_picc_atqb(&p, atqb) == 12 && iso14b_parse_atqb(atqb, 12, &a));
    CHECK(a.fsci == 5 && iso14b_fsc_bytes(a.fsci) == ISO14B_PICC_RX_MAX && a.fwi == 4 && a.proto_type == 0);
    CHECK(!memcmp(a.pupi, pupi, 4));
}

int main(void)
{
    test_china2();
    test_generic();
    printf("test_iso14b_china2: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
