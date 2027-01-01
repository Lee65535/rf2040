// SPDX-License-Identifier: MIT
/* Host tests for src/felica/felica_frame.c (docs/m2c-felica-design.md §3,
 * §13): CRC-16/XMODEM check value, known frames, felica_frame_body()
 * framing and argument checks. Reference CRCs were computed independently
 * with Python's binascii.crc_hqx(data, 0) (CRC-CCITT, non-reflected, the
 * XMODEM parameters) and cross-checked against synthfelica_crc (bit-serial). */
#include <stdio.h>
#include <string.h>

#include "felica_frame.h"
#include "synthfelica.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void test_crc(void)
{
    const uint8_t chk[] = "123456789";
    CHECK(felica_crc(chk, 9) == 0x31C3u);
    CHECK(felica_crc(chk, 0) == 0x0000u);
    /* Polling FFFF, RC 00, TSN 00: the frame commonly seen on air ends 09 21 */
    const uint8_t poll[] = { 0x06, 0x00, 0xFF, 0xFF, 0x00, 0x00 };
    CHECK(felica_crc(poll, sizeof poll) == 0x0921u);
    const uint8_t poll_rc1[] = { 0x06, 0x00, 0xFF, 0xFF, 0x01, 0x00 };
    CHECK(felica_crc(poll_rc1, sizeof poll_rc1) == 0x3A10u);
    /* a Polling response shaped like felica_card's (12 01 IDm PMm; felica_card
     * is slice S2, so the bytes are typed here) */
    const uint8_t resp[] = { 0x12, 0x01, 0x01, 0x2E, 0x4C, 0xD3, 0x8B, 0x1A, 0x0E, 0x05,
                             0x03, 0x01, 0x86, 0x93, 0x8B, 0x02, 0x4B, 0x00 };
    CHECK(felica_crc(resp, sizeof resp) == 0xED02u);

    /* inline step == full function == independent bit-serial reference */
    uint32_t s = 7;
    uint8_t buf[300];
    for (int it = 0; it < 2000; it++) {
        uint32_t n = synthfelica_rand(&s) % 300u;
        for (uint32_t i = 0; i < n; i++)
            buf[i] = (uint8_t)synthfelica_rand(&s);
        uint16_t r = 0;
        for (uint32_t i = 0; i < n; i++)
            r = felica_crc_byte(r, buf[i]);
        CHECK(r == felica_crc(buf, n));
        CHECK(r == synthfelica_crc(buf, n));
    }
    for (unsigned b = 0; b < 256; b++) {
        uint8_t v = (uint8_t)b;
        CHECK(felica_crc(&v, 1) == synthfelica_crc(&v, 1));
    }
}

static void test_body(void)
{
    const uint8_t poll[] = { 0x06, 0x00, 0xFF, 0xFF, 0x00, 0x00 };
    uint8_t out[FELICA_BODY_MAX + 8];
    const uint8_t want[] = { 0xB2, 0x4D, 0x06, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x09, 0x21 };
    memset(out, 0xEE, sizeof out);
    CHECK(felica_frame_body(poll, out, sizeof out) == 10u);
    CHECK(memcmp(out, want, 10) == 0);
    CHECK(out[10] == 0xEE);                          /* nothing written past the body */
    /* exact fit / one short */
    CHECK(felica_frame_body(poll, out, 10) == 10u);
    CHECK(felica_frame_body(poll, out, 9) == 0u);
    /* LEN < 2 rejected, LEN 2 accepted */
    uint8_t p[256];
    p[0] = 0; CHECK(felica_frame_body(p, out, sizeof out) == 0u);
    p[0] = 1; CHECK(felica_frame_body(p, out, sizeof out) == 0u);
    p[0] = 2; p[1] = 0x55;
    CHECK(felica_frame_body(p, out, sizeof out) == 6u);
    CHECK(out[2] == 2 && out[3] == 0x55);
    CHECK(((uint16_t)(out[4] << 8) | out[5]) == synthfelica_crc(p, 2));
    /* LEN 255 (max) */
    p[0] = 255;
    for (int i = 1; i < 255; i++)
        p[i] = (uint8_t)(i * 37);
    CHECK(felica_frame_body(p, out, FELICA_BODY_MAX) == 259u);
    CHECK(FELICA_BODY_MAX == 259u);
    CHECK(memcmp(out + 2, p, 255) == 0);
    uint8_t ref[FELICA_BODY_MAX];
    CHECK(synthfelica_wire(p, 0, 0, ref, sizeof ref) == 259u);
    CHECK(memcmp(out, ref, 259) == 0);
    CHECK(felica_frame_body(p, out, 258) == 0u);
    /* NULL */
    CHECK(felica_frame_body(NULL, out, sizeof out) == 0u);
    CHECK(felica_frame_body(poll, NULL, sizeof out) == 0u);
    /* every LEN vs the reference */
    uint32_t s = 99;
    for (unsigned len = 2; len <= 255; len++) {
        p[0] = (uint8_t)len;
        for (unsigned i = 1; i < len; i++)
            p[i] = (uint8_t)synthfelica_rand(&s);
        size_t nb = felica_frame_body(p, out, sizeof out);
        uint32_t nr = synthfelica_wire(p, 0, 0, ref, sizeof ref);
        CHECK(nb == len + 4u && nr == nb && memcmp(out, ref, nb) == 0);
    }
}

static void test_constants(void)
{
    CHECK(FELICA_HALF_NFC == 32u && FELICA_BIT_NFC == 64u);
    CHECK(FELICA_HALF_TICKS == 160u && FELICA_BIT_TICKS == 320u);
    CHECK(FELICA_WIRE_MAX == 265u);
    CHECK(RF_CYC_PER_NFC(FELICA_HALF_NFC) == 32u * (uint32_t)RF_SYS_PER_FC);
    CHECK(FELICA_SLOT0_NFC * RF_TAG_TICKS_PER_FC_RATIO == 163840u);
    CHECK(FELICA_SLOT_NFC * RF_TAG_TICKS_PER_FC_RATIO == 81920u);
}

int main(void)
{
    test_crc();
    test_body();
    test_constants();
    printf("test_felica_frame (ratio %d): %d checks, %d failures\n", RF_SYS_PER_FC, checks, fails);
    return fails ? 1 : 0;
}
