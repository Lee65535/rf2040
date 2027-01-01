// SPDX-License-Identifier: MIT
/* Host tests for src/proto/iso14a.c (BEH-CAP, BEH-14A; m1-design §3.4). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* Independent bitwise CRC_A (shift-left MSB-first style on bit-reversed
 * data would be overkill; this one processes bits one at a time with the
 * ISO 14443-3 Annex B reference formulation). */
static uint16_t crc_ref(const uint8_t *d, size_t n)
{
    uint16_t crc = 0x6363;
    for (size_t i = 0; i < n; i++) {
        for (int b = 0; b < 8; b++) {
            unsigned in = (d[i] >> b) & 1u;
            unsigned fb = (crc & 1u) ^ in;
            crc >>= 1;
            if (fb) crc ^= 0x8408;
        }
    }
    return crc;
}

static void test_crc(void)
{
    uint8_t hlta[4] = {0x50, 0x00};
    iso14a_append_crc(hlta, 2);
    CHECK(hlta[2] == 0x57 && hlta[3] == 0xCD);
    CHECK(iso14a_check_crc(hlta, 4));
    hlta[1] ^= 1;
    CHECK(!iso14a_check_crc(hlta, 4));
    CHECK(!iso14a_check_crc(hlta, 1));
    /* SELECT-style: SEL 0x93, NVB 0x70, UID 4 bytes + BCC; reference impl */
    uint8_t sel[9] = {0x93, 0x70, 0x08, 0x12, 0x34, 0x56, 0};
    sel[6] = sel[2] ^ sel[3] ^ sel[4] ^ sel[5];
    CHECK(iso14a_crc(sel, 7) == crc_ref(sel, 7));
    iso14a_append_crc(sel, 7);
    CHECK(iso14a_check_crc(sel, 9));
    CHECK(iso14a_crc(sel, 9) == 0); /* residue of data+CRC (LSB first) is 0 */
    srand(1234);
    for (int t = 0; t < 500; t++) {
        uint8_t buf[64];
        size_t n = (size_t)(rand() % 62);
        for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)rand();
        CHECK(iso14a_crc(buf, n) == crc_ref(buf, n));
    }
    CHECK(iso14a_crc(NULL, 0) == 0x6363);
}

static void test_parity(void)
{
    CHECK(iso14a_odd_parity(0x00) == 1);
    CHECK(iso14a_odd_parity(0x01) == 0);
    CHECK(iso14a_odd_parity(0x03) == 1);
    CHECK(iso14a_odd_parity(0xFF) == 1);
    CHECK(iso14a_odd_parity(0x26) == 0); /* 3 ones -> 0 */
    for (int v = 0; v < 256; v++) {
        int ones = __builtin_popcount((unsigned)v);
        CHECK(((ones + iso14a_odd_parity((uint8_t)v)) & 1) == 1);
    }
}

static void test_frame_unframe(void)
{
    uint8_t out[16];
    uint8_t reqa = 0x26;
    /* short frame: 7 bits, no parity */
    CHECK(iso14a_frame_bits(&reqa, 7, false, out, 128) == 7);
    CHECK(out[0] == 0x26);
    /* with parity on a 7-bit frame: no complete byte -> no parity */
    CHECK(iso14a_frame_bits(&reqa, 7, true, out, 128) == 7);
    /* HLTA 50 00 57 CD with parity: 36 bits */
    uint8_t h[4] = {0x50, 0x00, 0x57, 0xCD};
    CHECK(iso14a_frame_bits(h, 32, true, out, 36) == 36);
    CHECK(iso14a_frame_bits(h, 32, true, out, 35) == 0);
    /* 0x50 = 0101 0000 LSB-first 0,0,0,0,1,0,1,0 ; 2 ones -> parity 1 */
    CHECK(out[0] == 0x50 >> 0 && (out[1] & 1) == 1);
    uint8_t by[8]; size_t nb, eb;
    CHECK(iso14a_unframe(out, 36, by, 8, &nb, &eb) == RF_OK);
    CHECK(nb == 4 && eb == 0 && memcmp(by, h, 4) == 0);
    /* parity error */
    out[0] ^= 0x01; /* flips data bit0 of byte 0 */
    CHECK(iso14a_unframe(out, 36, by, 8, &nb, &eb) == RF_PARITYERR);
    out[0] ^= 0x01;
    /* partial trailing 4-bit ACK (0xA) after one byte: 9 + 4 bits */
    uint8_t d = 0x5A, bits[4];
    CHECK(iso14a_frame_bits(&d, 8, true, bits, 9) == 9);
    bits[1] |= (uint8_t)(0xA << 1); /* bits 9..12 (bit 8 is parity at bits[1]&1) */
    CHECK(iso14a_unframe(bits, 13, by, 8, &nb, &eb) == RF_OK);
    CHECK(nb == 1 && eb == 4 && by[0] == 0x5A && by[1] == 0xA);
    /* only 4 bits */
    uint8_t ack = 0x0A;
    CHECK(iso14a_unframe(&ack, 4, by, 8, &nb, &eb) == RF_OK);
    CHECK(nb == 0 && eb == 4 && by[0] == 0xA);
    /* too small output */
    CHECK(iso14a_unframe(out, 36, by, 3, &nb, &eb) == RF_PARAM);
    /* round trip random */
    srand(77);
    for (int t = 0; t < 200; t++) {
        uint8_t src[20], fr[32], back[20];
        size_t n = 1 + (size_t)(rand() % 18);
        for (size_t i = 0; i < n; i++) src[i] = (uint8_t)rand();
        size_t tb = iso14a_frame_bits(src, n * 8, true, fr, 256);
        CHECK(tb == n * 9);
        CHECK(iso14a_unframe(fr, tb, back, 20, &nb, &eb) == RF_OK);
        CHECK(nb == n && eb == 0 && memcmp(src, back, n) == 0);
    }
}

/* expand actions into a '0'/'1' tick string */
static size_t expand(const rf_action_t *a, size_t n, char *s)
{
    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
        CHECK(a[i].ticks >= 1);
        if (i) CHECK(a[i].level != a[i - 1].level); /* merged */
        for (unsigned t = 0; t < a[i].ticks; t++) s[k++] = (char)('0' + a[i].level);
    }
    s[k] = 0;
    return k;
}

static void check_seq(const char *name, const uint8_t *bits, size_t nbits, const char *exp,
                      size_t exp_actions, uint32_t exp_tail)
{
    rf_action_t a[128]; char s[512]; uint32_t tail = 0;
    size_t n = iso14a_miller_encode(bits, nbits, a, 128, &tail);
    expand(a, n, s);
    if (strcmp(s, exp)) printf("%s:\n got %s\n exp %s\n", name, s, exp);
    CHECK(strcmp(s, exp) == 0);
    CHECK(n == exp_actions);
    CHECK(tail == exp_tail);
}

static void test_miller(void)
{
    /* Symbols (4 ticks): X=1101  Y=1111  Z=0111.
     * Rule: 1->X; 0->Y, but Z if previous was 0 (SOF counts as 0).
     * Frame = Z(SOF), bits..., EOF = logic 0 then Y.
     *
     * REQA 0x26 = bits LSB-first 0,1,1,0,0,1,0:
     *   SOF Z                 0111
     *   b0=0, prev SOF  -> Z  0111
     *   b1=1            -> X  1101
     *   b2=1            -> X  1101
     *   b3=0, prev 1    -> Y  1111
     *   b4=0, prev 0    -> Z  0111
     *   b5=1            -> X  1101
     *   b6=0, prev 1    -> Y  1111
     *   EOF logic0, prev 0 -> Z 0111, then Y 1111
     * Adjacent equal ticks merge into runs. */
    uint8_t reqa = 0x26;
    check_seq("REQA", &reqa, 7,
              "0111" "0111" "1101" "1101" "1111" "0111" "1101" "1111" "0111" "1111",
              /* pauses: SOF,b0,b1,b2,b4,b5,EOFZ = 7 pauses?
               * Z,Z,X,X,Z,X,Z = 7 pauses; actions = 2*7 = 14 (starts with
               * a pause, ends with on-run) */
              14,
              /* last OFF is EOF's Z first tick; after it 3 + 4 on-ticks */
              7 * 32);
    /* WUPA 0x52 low 7 bits LSB-first: 0,1,0,0,1,0,1
     *   SOF Z 0111; b0=0 (prev SOF) Z 0111; b1=1 X 1101; b2=0 Y 1111;
     *   b3=0 (prev 0) Z 0111; b4=1 X 1101; b5=0 (prev1) Y 1111;
     *   b6=1 X 1101; EOF logic0 (prev 1) Y 1111; Y 1111.
     * pauses: SOF,b0,b1,b3,b4,b6 = 6 -> 12 actions. Tail after X's pause:
     * 1 + 4 + 4 = 9 ticks. */
    uint8_t wupa = 0x52;
    check_seq("WUPA", &wupa, 7,
              "0111" "0111" "1101" "1111" "0111" "1101" "1111" "1101" "1111" "1111",
              12, 9 * 32);
    /* zero bits: SOF then EOF: Z, then logic0 after SOF(0) -> Z, then Y */
    check_seq("EMPTY", &wupa, 0, "0111" "0111" "1111", 4, 7 * 32);

    /* byte 0x00 + parity(1): 0,0,0,0,0,0,0,0,1  ... all zero bits: Z,Z,..:
     * SOF Z; 8 zeros: first after SOF -> Z, rest Z (prev 0) ; then X(parity 1);
     * EOF logic0 prev1 -> Y, then Y. */
    uint8_t z = 0x00, fr[2];
    CHECK(iso14a_frame_bits(&z, 8, true, fr, 16) == 9);
    char exp[256] = "0111";
    for (int i = 0; i < 8; i++) strcat(exp, "0111");
    strcat(exp, "1101" "1111" "1111");
    /* pauses: 1+8+1 = 10 -> 20 actions; tail = 1+4+4 */
    check_seq("0x00+P", fr, 9, exp, 20, 9 * 32);

    /* run-length merge cross check on random data via independent expansion */
    srand(5);
    for (int t = 0; t < 100; t++) {
        uint8_t bits[16]; rf_action_t a[400]; char s[1700], ref[1700];
        size_t nb = (size_t)(rand() % 100);
        for (int i = 0; i < 16; i++) bits[i] = (uint8_t)rand();
        size_t n = iso14a_miller_encode(bits, nb, a, 400, NULL);
        size_t k = expand(a, n, s);
        CHECK(k == (nb + 3) * 4);
        ref[0] = 0; strcat(ref, "0111");
        int pz = 1;
        for (size_t i = 0; i < nb; i++) {
            if ((bits[i >> 3] >> (i & 7)) & 1) { strcat(ref, "1101"); pz = 0; }
            else { strcat(ref, pz ? "0111" : "1111"); pz = 1; }
        }
        strcat(ref, pz ? "0111" : "1111"); strcat(ref, "1111");
        CHECK(strcmp(ref, s) == 0);
    }

    /* overflow -> 0 */
    rf_action_t small[13]; uint32_t tail = 99;
    CHECK(iso14a_miller_encode(&reqa, 7, small, 13, &tail) == 0);
    CHECK(iso14a_miller_encode(&reqa, 7, small, 1, NULL) == 0);
    rf_action_t ok[14];
    CHECK(iso14a_miller_encode(&reqa, 7, ok, 14, NULL) == 14);
    CHECK(iso14a_miller_encode(&reqa, 7, small, 0, NULL) == 0);
}

static void test_fdt(void)
{
    CHECK(iso14a_fdt_nfc(9, true) == 9 * 128 + 84);
    CHECK(iso14a_fdt_nfc(9, false) == 9 * 128 + 20);
    CHECK(iso14a_fdt_nfc(0, false) == 20);
}

/* ---------------- M2a: split framing, Manchester halves ---------------- */

static unsigned gb(const uint8_t *b, size_t i) { return (b[i >> 3] >> (i & 7)) & 1u; }

/* Independent reference: framed bits as an int array. */
static size_t ref_split(const uint8_t *d, size_t first, size_t nbits, int *out)
{
    size_t o = 0;
    for (size_t b = first; b < nbits; b++) {
        out[o++] = (int)gb(d, b);
        if ((b & 7) == 7) {
            unsigned ones = 0;
            for (int k = 0; k < 8; k++) ones += gb(d, (b & ~(size_t)7) + (size_t)k);
            out[o++] = (ones & 1u) ? 0 : 1; /* odd parity */
        }
    }
    return o;
}

static void test_split(void)
{
    srand(777);
    uint8_t fb[128];
    int ref[512];
    /* first_bit 0 == frame_bits(true) */
    for (int t = 0; t < 300; t++) {
        uint8_t d[40], a[100], b[100];
        size_t nb = (size_t)(rand() % 300);
        for (size_t i = 0; i < sizeof d; i++) d[i] = (uint8_t)rand();
        size_t n1 = iso14a_frame_split(d, 0, nb, a, 800);
        size_t n2 = iso14a_frame_bits(d, nb, true, b, 800);
        CHECK(n1 == n2);
        if (n1) CHECK(memcmp(a, b, (n1 + 7) / 8) == 0);
        /* bits beyond n1 in last byte are zero */
        if (n1 & 7) CHECK((a[n1 >> 3] >> (n1 & 7)) == 0);
    }
    /* every first_bit 0..39 over 5-byte UID-CLn + BCC, all nbits */
    const uint8_t uid[5] = {0x88, 0x04, 0xA2, 0x5B, 0};
    uint8_t cl[5];
    memcpy(cl, uid, 5);
    cl[4] = (uint8_t)(cl[0] ^ cl[1] ^ cl[2] ^ cl[3]);
    for (size_t first = 0; first <= 40; first++) {
        for (size_t nb = 0; nb <= 40; nb++) {
            memset(fb, 0xEE, sizeof fb);
            size_t exp_n = (nb > first) ? ref_split(cl, first, nb, ref) : 0;
            size_t n = iso14a_frame_split(cl, first, nb, fb, 128);
            CHECK(n == exp_n);
            for (size_t i = 0; i < n; i++)
                if ((int)gb(fb, i) != ref[i]) { CHECK(0); break; }
            if (n & 7) CHECK((fb[n >> 3] >> (n & 7)) == 0);
            if (n) CHECK(fb[(n - 1) >> 3] != 0xEE || n >= 8); /* written */
            /* too small buffer */
            if (n) {
                CHECK(iso14a_frame_split(cl, first, nb, fb, n - 1) == 0);
                CHECK(iso14a_frame_split(cl, first, nb, fb, n) == n);
            }
        }
    }
    /* known vectors: split at bit 11 of 0x88 0x04 ...: byte1 parity covers whole byte */
    {
        uint8_t d[2] = {0x88, 0x04}; /* byte1 = 0x04: one 1 -> parity 0 */
        uint8_t o[4] = {0};
        CHECK(iso14a_frame_split(d, 11, 16, o, 32) == 6); /* 5 data bits + parity */
        /* data bits 11..15 of 0x0400: bit 10 set only, so 11..15 are 0 */
        CHECK(o[0] == 0x00);
        d[1] = 0x84; /* bits 8+2 and 8+7 set: 11..15 = 0,0,0,0,1 ; parity of 0x84 = 1 */
        CHECK(iso14a_frame_split(d, 11, 16, o, 32) == 6);
        CHECK(o[0] == ((1u << 4) | (1u << 5)));
    }
    CHECK(iso14a_frame_split(cl, 0, 8, fb, 9) == 9);
    CHECK(iso14a_frame_split(cl, 0, 8, fb, 8) == 0);
    CHECK(iso14a_frame_split(cl, 9, 8, fb, 64) == 0);
    CHECK(iso14a_frame_split(cl, 8, 8, fb, 64) == 0);
    CHECK(iso14a_frame_split(NULL, 0, 8, fb, 64) == 0);
    CHECK(iso14a_frame_split(cl, 0, 8, NULL, 64) == 0);
    /* single trailing partial byte has no parity */
    CHECK(iso14a_frame_split(cl, 0, 7, fb, 64) == 7);
    CHECK(iso14a_frame_split(cl, 3, 7, fb, 64) == 4);
}

static void test_unframe_split(void)
{
    srand(4242);
    const uint8_t cl[5] = {0x88, 0x04, 0xA2, 0x5B, 0x29};
    uint8_t fb[128], out[16];
    /* round trips for all first/nbits, with pre-filled low bits preserved */
    for (size_t first = 0; first <= 40; first++) {
        for (size_t nb = first + 1; nb <= 40; nb++) {
            size_t n = iso14a_frame_split(cl, first, nb, fb, 128);
            CHECK(n > 0);
            memset(out, 0xA5, sizeof out);
            /* caller pre-fills known low part of split byte */
            uint8_t known = (uint8_t)(cl[first >> 3] & ((1u << (first & 7)) - 1u));
            out[first >> 3] = (uint8_t)(known | (0xFFu << (first & 7)));
            size_t nd = 0, bad = 12345;
            rf_status_t st = iso14a_unframe_split(fb, n, first, out, 16, &nd, &bad);
            CHECK(st == RF_OK);
            CHECK(bad == 12345);
            CHECK(nd == nb);
            /* the split byte keeps its known low bits */
            if (first & 7) CHECK(((out[first >> 3] ^ cl[first >> 3]) & ((1u << (first & 7)) - 1u)) == 0);
            for (size_t i = first; i < nb; i++)
                if (gb(out, i) != gb(cl, i)) { CHECK(0); break; }
            /* bits above nb in the last stored byte are zero (stored cleanly) */
            if (nb & 7) CHECK((out[(nb - 1) >> 3] >> (nb & 7)) == 0);
            /* bytes after the last stored one untouched */
            CHECK(out[((nb + 7) >> 3)] == 0xA5);
            /* too-small buffer */
            size_t need = (nb + 7) >> 3;
            CHECK(iso14a_unframe_split(fb, n, first, out, need - 1, &nd, NULL) == RF_PARAM);
            CHECK(iso14a_unframe_split(fb, n, first, out, need, &nd, NULL) == RF_OK);
            /* parity error: flip each parity position, check index of first */
            for (size_t i = 0; i < n; i++) {
                size_t db = iso14a_framed_to_data_bit(i, first);
                /* parity position iff the next data bit index mapping repeats */
                bool is_par = (i > 0 && iso14a_framed_to_data_bit(i - 1, first) == db);
                if (!is_par) continue;
                uint8_t bad_fb[128];
                memcpy(bad_fb, fb, sizeof bad_fb);
                bad_fb[i >> 3] ^= (uint8_t)(1u << (i & 7));
                size_t bi = 777;
                CHECK(iso14a_unframe_split(bad_fb, n, first, out, 16, &nd, &bi) == RF_PARITYERR);
                CHECK(bi == i && nd == nb);
                CHECK(iso14a_unframe_split(bad_fb, n, first, out, 16, NULL, NULL) == RF_PARITYERR);
            }
        }
    }
    /* two parity errors: first index reported */
    {
        size_t n = iso14a_frame_split(cl, 0, 40, fb, 128);
        fb[0] ^= 1; /* data bit 0 flipped -> parity of byte 0 wrong */
        fb[(18 + 0) >> 3] ^= (uint8_t)(1u << (18 & 7)); /* data bit 0 of byte 2 -> parity wrong */
        size_t bi = 0, nd = 0;
        CHECK(iso14a_unframe_split(fb, n, 0, out, 16, &nd, &bi) == RF_PARITYERR);
        CHECK(bi == 8 && nd == 40);
    }
    /* trailing partial groups: 8 data bits without parity, and 4 bits */
    {
        uint8_t src[2] = {0x3C, 0x0B};
        size_t n = iso14a_frame_split(src, 0, 12, fb, 128);
        CHECK(n == 13);
        size_t nd = 0;
        memset(out, 0, sizeof out);
        CHECK(iso14a_unframe_split(fb, n, 0, out, 2, &nd, NULL) == RF_OK);
        CHECK(nd == 12 && out[0] == 0x3C && out[1] == 0x0B);
        /* drop parity of byte 0: 8 data bits, no parity, no check */
        CHECK(iso14a_unframe_split(fb, 8, 0, out, 1, &nd, NULL) == RF_OK);
        CHECK(nd == 8 && out[0] == 0x3C);
        /* 9 framed bits with wrong parity is an error, 8 never is */
        fb[1] ^= 1;
        CHECK(iso14a_unframe_split(fb, 9, 0, out, 1, &nd, NULL) == RF_PARITYERR);
        CHECK(iso14a_unframe_split(fb, 8, 0, out, 1, &nd, NULL) == RF_OK);
    }
    /* ack-style: 4 bits */
    {
        uint8_t ack = 0x0A;
        CHECK(iso14a_unframe_split(&ack, 4, 0, out, 1, NULL, NULL) == RF_OK && out[0] == 0x0A);
    }
    /* empty frame, params */
    {
        size_t nd = 99;
        out[0] = 0x77;
        CHECK(iso14a_unframe_split(fb, 0, 5, out, 0, &nd, NULL) == RF_OK && nd == 5 && out[0] == 0x77);
        CHECK(iso14a_unframe_split(NULL, 4, 0, out, 1, &nd, NULL) == RF_PARAM);
        CHECK(iso14a_unframe_split(fb, 4, 0, NULL, 1, &nd, NULL) == RF_PARAM);
        CHECK(iso14a_unframe_split(fb, 4, 0, out, 0, &nd, NULL) == RF_PARAM && nd == 0);
    }
    /* randomized: random first/nbits over random data */
    for (int t = 0; t < 500; t++) {
        uint8_t d[40], o2[40];
        for (size_t i = 0; i < sizeof d; i++) d[i] = (uint8_t)rand();
        size_t nb = 1 + (size_t)(rand() % 300), first = (size_t)rand() % nb;
        size_t n = iso14a_frame_split(d, first, nb, fb, 128 * 8);
        memcpy(o2, d, sizeof o2); /* pre-filled == true data below first */
        for (size_t i = first; i < sizeof o2 * 8; i++) o2[i >> 3] ^= (uint8_t)(0x55u & (1u << (i & 7)));
        size_t nd = 0;
        CHECK(iso14a_unframe_split(fb, n, first, o2, 40, &nd, NULL) == RF_OK);
        CHECK(nd == nb);
        for (size_t i = 0; i < nb; i++)
            if (gb(o2, i) != gb(d, i)) { CHECK(0); break; }
    }
}

static void test_framed_to_data(void)
{
    /* first_bit = 0: 9-bit groups */
    for (size_t i = 0; i < 90; i++)
        CHECK(iso14a_framed_to_data_bit(i, 0) == (i / 9) * 8 + ((i % 9) < 8 ? (i % 9) : 7));
    CHECK(iso14a_framed_to_data_bit(8, 0) == 7);
    CHECK(iso14a_framed_to_data_bit(9, 0) == 8);
    /* every first_bit: compare with walking the frame */
    for (size_t first = 0; first < 64; first++) {
        size_t i = 0, d = first;
        for (int k = 0; k < 100; k++) {
            CHECK(iso14a_framed_to_data_bit(i, first) == d);
            i++;
            if ((d & 7) == 7) {
                CHECK(iso14a_framed_to_data_bit(i, first) == d); /* parity -> byte's last bit */
                i++;
            }
            d++;
        }
    }
}

/* reference half stream */
static size_t ref_halves(const uint8_t *bits, size_t nbits, int *h)
{
    size_t n = 0;
    h[n++] = 1; h[n++] = 0;
    for (size_t i = 0; i < nbits; i++) {
        if (gb(bits, i)) { h[n++] = 1; h[n++] = 0; }
        else             { h[n++] = 0; h[n++] = 1; }
    }
    h[n++] = 0; h[n++] = 0;
    return n;
}

static void test_halves(void)
{
    uint32_t w[32];
    int h[1200];
    /* empty frame: SOF + EOF = 1 0 0 0 */
    memset(w, 0xFF, sizeof w);
    CHECK(iso14a_manchester_halves(NULL, 0, w, 1) == 4);
    CHECK(w[0] == 0x1u);
    /* one bit 1: 1 0 | 1 0 | 0 0 ; bit 0: 1 0 | 0 1 | 0 0 */
    uint8_t one = 1, zero = 0;
    CHECK(iso14a_manchester_halves(&one, 1, w, 1) == 6 && w[0] == 0x5u);
    CHECK(iso14a_manchester_halves(&zero, 1, w, 1) == 6 && w[0] == 0x9u);
    /* REQA 7 bits 0x26: halves = 2*9 = 18 */
    uint8_t reqa = 0x26;
    CHECK(iso14a_manchester_halves(&reqa, 7, w, 1) == 18);
    /* too small */
    CHECK(iso14a_manchester_halves(&reqa, 7, w, 0) == 0);
    /* word boundaries: pairs = nbits+2; 14 bits = 16 pairs = 1 word, 15 bits = 2 words */
    uint8_t ones[4] = {0xFF, 0xFF, 0xFF, 0xFF};
    memset(w, 0xFF, sizeof w);
    CHECK(iso14a_manchester_halves(ones, 14, w, 1) == 32);
    CHECK(w[0] == 0x15555555u); /* SOF 01, 14x 01, EOF 00 in the top pair */
    CHECK(iso14a_manchester_halves(ones, 15, w, 1) == 0);
    memset(w, 0xFF, sizeof w);
    CHECK(iso14a_manchester_halves(ones, 15, w, 2) == 34);
    CHECK(w[0] == 0x55555555u && w[1] == 0u);
    CHECK(iso14a_manchester_halves(ones, 16, w, 2) == 36 && w[0] == 0x55555555u && w[1] == 0x1u);
    CHECK(iso14a_manchester_halves(ones, 15, w, 3) == 34);
    /* w[2] untouched when 2 words suffice */
    w[2] = 0xDEADBEEF;
    CHECK(iso14a_manchester_halves(ones, 15, w, 3) == 34 && w[2] == 0xDEADBEEF);
    /* randomized vs reference for all lengths */
    srand(99);
    for (size_t nb = 0; nb <= 300; nb++) {
        uint8_t b[40];
        for (size_t i = 0; i < sizeof b; i++) b[i] = (uint8_t)rand();
        uint32_t big[32];
        memset(big, 0xCC, sizeof big);
        size_t nh = ref_halves(b, nb, h);
        size_t words = (nh + 31) / 32;
        CHECK(words <= 32);
        uint32_t r = iso14a_manchester_halves(b, nb, big, 32);
        CHECK(r == nh && r == 2 * (nb + 2));
        for (size_t k = 0; k < nh; k++)
            if ((int)((big[k >> 5] >> (k & 31)) & 1u) != h[k]) { CHECK(0); break; }
        /* unused tail bits are zero */
        for (size_t k = nh; k < words * 32; k++)
            if ((big[k >> 5] >> (k & 31)) & 1u) { CHECK(0); break; }
        if (words < 32) CHECK(big[words] == 0xCCCCCCCCu);
        CHECK(iso14a_manchester_halves(b, nb, big, words) == nh);
        if (words) CHECK(iso14a_manchester_halves(b, nb, big, words - 1) == 0);
    }
    CHECK(iso14a_manchester_halves(&one, 1, NULL, 4) == 0);
}

static void test_last_bit(void)
{
    uint8_t b[2] = {0x01, 0x02};
    CHECK(!iso14a_last_bit(b, 0));
    CHECK(iso14a_last_bit(b, 1));
    CHECK(!iso14a_last_bit(b, 2));
    CHECK(!iso14a_last_bit(b, 8));
    CHECK(!iso14a_last_bit(b, 9));
    CHECK(iso14a_last_bit(b, 10));
    CHECK(!iso14a_last_bit(b, 16));
    b[1] = 0x80;
    CHECK(iso14a_last_bit(b, 16));
    CHECK(!iso14a_last_bit(NULL, 5));
    /* last bit of a framed frame is the parity bit */
    uint8_t d = 0x00, fb[2];
    CHECK(iso14a_frame_split(&d, 0, 8, fb, 16) == 9 && iso14a_last_bit(fb, 9)); /* parity 1 */
    d = 0x01;
    CHECK(iso14a_frame_split(&d, 0, 8, fb, 16) == 9 && !iso14a_last_bit(fb, 9)); /* parity 0 */
}

int main(void)
{
    test_crc();
    test_parity();
    test_frame_unframe();
    test_miller();
    test_fdt();
    test_split();
    test_unframe_split();
    test_framed_to_data();
    test_halves();
    test_last_bit();
    printf("test_iso14a: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
