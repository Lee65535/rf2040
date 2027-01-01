// SPDX-License-Identifier: MIT
/* Host tests for the NTAG21x personality (docs/m2a-design.md §6). */
#include <stdio.h>
#include <string.h>

#include "iso14a.h"
#include "ntag21x.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static const uint8_t UID[7] = {0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6};

typedef struct {
    iso14a_pers_reply_t r;
    uint8_t tx[ISO14A_MAX_FRAME_BYTES];
} rsp_t;

/* send cmd (without CRC) with CRC appended */
static void send_ex(ntag21x_t *t, const uint8_t *cmd, size_t n, bool crc_ok, bool par_ok,
                    size_t tx_max, rsp_t *o)
{
    uint8_t f[80];
    memcpy(f, cmd, n);
    iso14a_append_crc(f, n);
    if (!crc_ok) f[n] ^= 0x01;
    memset(o, 0, sizeof *o);
    memset(o->tx, 0xEE, sizeof o->tx);
    ntag21x_ops.on_frame(t, f, n + 2u, par_ok, o->tx, tx_max, &o->r);
}
static void send(ntag21x_t *t, const uint8_t *cmd, size_t n, rsp_t *o)
{
    send_ex(t, cmd, n, true, true, ISO14A_MAX_FRAME_BYTES - 2u, o);
}
#define SEND(t, o, ...) do { const uint8_t c_[] = {__VA_ARGS__}; send(t, c_, sizeof c_, o); } while (0)

static bool is_ack(const rsp_t *o)
{
    return o->r.nibble && !o->r.crc && (o->tx[0] & 0xF) == 0xA && o->r.next == ISO14A_PERS_STAY;
}
static bool is_nak(const rsp_t *o, uint8_t code)
{
    return o->r.nibble && !o->r.crc && (o->tx[0] & 0xF) == code && o->r.next == ISO14A_PERS_IDLE;
}
static bool is_data(const rsp_t *o, size_t n)
{
    return !o->r.nibble && o->r.crc && o->r.len == n && o->r.next == ISO14A_PERS_STAY;
}

static const ntag21x_type_t TYPES[3] = {NTAG213, NTAG215, NTAG216};

static void test_factory(void)
{
    static const uint8_t cc[3][4] = {{0xE1,0x10,0x12,0}, {0xE1,0x10,0x3E,0}, {0xE1,0x10,0x6D,0}};
    static const uint16_t np[3] = {45, 135, 231}, cp[3] = {0x29, 0x83, 0xE3};
    static const uint8_t vb[3] = {0x0F, 0x11, 0x13};
    for (int i = 0; i < 3; i++) {
        static ntag21x_t t;
        rsp_t o;
        CHECK(ntag21x_init(&t, TYPES[i], UID));
        CHECK(t.npages == np[i]);
        CHECK(ntag21x_npages(TYPES[i]) == np[i] && ntag21x_cfg_page(TYPES[i]) == cp[i]);
        CHECK(t.pages[0][0] == 0x04 && t.pages[0][1] == 0xA1 && t.pages[0][2] == 0xB2);
        CHECK(t.pages[0][3] == (0x88 ^ 0x04 ^ 0xA1 ^ 0xB2));
        CHECK(memcmp(t.pages[1], UID + 3, 4) == 0);
        CHECK(t.pages[2][0] == (0xC3 ^ 0xD4 ^ 0xE5 ^ 0xF6) && t.pages[2][1] == 0x48 &&
              t.pages[2][2] == 0 && t.pages[2][3] == 0);
        CHECK(memcmp(t.pages[3], cc[i], 4) == 0);
        { static const uint8_t n4[4] = {3, 0, 0xFE, 0}; CHECK(memcmp(t.pages[4], n4, 4) == 0); }
        for (int p = 5; p < np[i]; p++) {
            static const uint8_t z[4], ff[4] = {0xFF,0xFF,0xFF,0xFF};
            if (p == cp[i]) { static const uint8_t c0[4] = {4,0,0,0xFF}; CHECK(memcmp(t.pages[p], c0, 4) == 0); }
            else if (p == cp[i] + 1) { static const uint8_t c1[4] = {0,5,0,0}; CHECK(memcmp(t.pages[p], c1, 4) == 0); }
            else if (p == cp[i] - 1) { static const uint8_t lk[4] = {0,0,0,0xBD}; CHECK(memcmp(t.pages[p], lk, 4) == 0); }
            else if (p == cp[i] + 2) CHECK(memcmp(t.pages[p], ff, 4) == 0);
            else CHECK(memcmp(t.pages[p], z, 4) == 0);
        }
        /* beyond npages untouched zero */
        for (int p = np[i]; p < 231; p++) CHECK(t.pages[p][0] == 0 && t.pages[p][3] == 0);

        SEND(&t, &o, 0x60);
        CHECK(is_data(&o, 8));
        { static const uint8_t v[8] = {0, 4, 4, 2, 1, 0, 0, 3}; uint8_t e[8]; memcpy(e, v, 8); e[6] = vb[i];
          CHECK(memcmp(o.tx, e, 8) == 0); }

        iso14a_picc_cfg_t cfg;
        ntag21x_picc_cfg(&t, &cfg);
        CHECK(cfg.uid_len == 7 && memcmp(cfg.uid, UID, 7) == 0);
        CHECK(cfg.atqa[0] == 0x44 && cfg.atqa[1] == 0 && cfg.sak == 0);
        CHECK(cfg.ops == &ntag21x_ops && cfg.ctx == &t);
    }
    {
        ntag21x_t t;
        uint8_t bad[7] = {0x88, 1, 2, 3, 4, 5, 6};
        CHECK(!ntag21x_init(&t, NTAG213, bad));
        uint8_t bad3[7] = {0x04, 1, 2, 0x88, 4, 5, 6};
        CHECK(!ntag21x_init(&t, NTAG213, bad3));
        CHECK(!ntag21x_init(&t, (ntag21x_type_t)7, UID));
        CHECK(!ntag21x_init(&t, NTAG213, NULL));
        CHECK(!ntag21x_init(NULL, NTAG213, UID));
    }
}

static void test_load(void)
{
    static ntag21x_t a, b;
    static uint8_t img[231 * 4];
    for (int i = 0; i < 3; i++) {
        ntag21x_init(&a, TYPES[i], UID);
        a.pages[10][2] = 0x77;
        size_t n = (size_t)a.npages * 4;
        memcpy(img, a.pages, n);
        a.nfc_counter = 5;
        b.authenticated = true; b.compat_pending = true;
        CHECK(ntag21x_load(&b, img, n));
        CHECK(b.type == TYPES[i] && b.npages == a.npages && !b.authenticated && !b.compat_pending);
        CHECK(memcmp(b.pages, a.pages, n) == 0 && b.nfc_counter == 0);
        /* bad lengths */
        CHECK(!ntag21x_load(&b, img, n - 1));
        CHECK(!ntag21x_load(&b, img, n + 4));
        CHECK(!ntag21x_load(&b, img, 0));
        /* bad BCC0 / BCC1 leave *t untouched */
        img[3] ^= 1;
        b.pages[0][0] = 0x99;
        CHECK(!ntag21x_load(&b, img, n) && b.pages[0][0] == 0x99);
        img[3] ^= 1; img[8] ^= 1;
        CHECK(!ntag21x_load(&b, img, n));
        img[8] ^= 1;
        /* UID3 == 0x88 (cascade tag at level 2) rejected, BCC1 made valid */
        { uint8_t o4 = img[4], o8 = img[8];
          img[4] = 0x88; img[8] = (uint8_t)(0x88 ^ img[5] ^ img[6] ^ img[7]);
          CHECK(!ntag21x_load(&b, img, n));
          img[4] = o4; img[8] = o8; }
        CHECK(ntag21x_load(&b, img, n));
    }
    CHECK(!ntag21x_load(NULL, img, 180));
    CHECK(!ntag21x_load(&b, NULL, 180));
}

static void test_read(void)
{
    static ntag21x_t t;
    rsp_t o;
    for (int i = 0; i < 3; i++) {
        ntag21x_init(&t, TYPES[i], UID);
        int last = t.npages - 1, c = ntag21x_cfg_page(TYPES[i]);
        for (int p = 0; p <= last; p++) for (int k = 0; k < 4; k++) t.pages[p][k] = (uint8_t)(p * 7 + k);
        t.pages[c + 2][0] = 0x11; t.pages[c + 3][0] = 0x22; t.pages[c + 3][1] = 0x33;
        /* all start pages, incl. roll-over */
        for (int a = 0; a <= last; a++) {
            SEND(&t, &o, 0x30, (uint8_t)a);
            CHECK(is_data(&o, 16));
            for (int k = 0; k < 4; k++) {
                int p = (a + k) % t.npages;
                uint8_t e[4];
                memcpy(e, t.pages[p], 4);
                if (p == c + 2 || p == c + 3) memset(e, 0, 4);
                if (memcmp(o.tx + 4 * k, e, 4) != 0) { CHECK(0); }
            }
        }
        SEND(&t, &o, 0x30, (uint8_t)(last + 1));
        CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0x30, 0xFF);
        CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0x30);                 /* too short */
        CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0x30, 0, 0);           /* too long */
        CHECK(is_nak(&o, 0));
        /* FAST_READ */
        SEND(&t, &o, 0x3A, 0, 15);
        CHECK(is_data(&o, 64));
        CHECK(memcmp(o.tx, t.pages[0], 64) == 0);
        SEND(&t, &o, 0x3A, 4, 4);
        CHECK(is_data(&o, 4) && memcmp(o.tx, t.pages[4], 4) == 0);
        SEND(&t, &o, 0x3A, 0, 16);          /* 68 bytes */
        CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0x3A, 5, 4);
        CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0x3A, (uint8_t)last, (uint8_t)(last + 1));
        CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0x3A, (uint8_t)(c - 1), (uint8_t)(c + 3 > last ? last : c + 3));
        if (c + 3 <= last) {
            CHECK(is_data(&o, 20));
            CHECK(memcmp(o.tx, t.pages[c - 1], 4) == 0 && memcmp(o.tx + 4, t.pages[c], 8) == 0);
            uint8_t z[8] = {0};
            CHECK(memcmp(o.tx + 12, z, 8) == 0);
        }
        SEND(&t, &o, 0x3A, (uint8_t)(last - 1), (uint8_t)last);
        CHECK(is_data(&o, 8));
        SEND(&t, &o, 0x3A, 1);
        CHECK(is_nak(&o, 0));
    }
}

static void test_write(void)
{
    static ntag21x_t t;
    rsp_t o;
    for (int i = 0; i < 3; i++) {
        ntag21x_init(&t, TYPES[i], UID);
        int last = t.npages - 1;
        SEND(&t, &o, 0xA2, 0, 1, 2, 3, 4); CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0xA2, 1, 1, 2, 3, 4); CHECK(is_nak(&o, 0));
        CHECK(t.pages[0][0] == 0x04 && memcmp(t.pages[1], UID + 3, 4) == 0);
        /* page 2: bytes 0-1 ignored, 2-3 OR'ed */
        uint8_t b0 = t.pages[2][0];
        SEND(&t, &o, 0xA2, 2, 0xFF, 0xFF, 0x0F, 0x01); CHECK(is_ack(&o));
        CHECK(t.pages[2][0] == b0 && t.pages[2][1] == 0x48 && t.pages[2][2] == 0x0F && t.pages[2][3] == 0x01);
        SEND(&t, &o, 0xA2, 2, 0, 0, 0xF0, 0x02); CHECK(is_ack(&o));
        CHECK(t.pages[2][2] == 0xFF && t.pages[2][3] == 0x03);
        SEND(&t, &o, 0xA2, 2, 0, 0, 0, 0); CHECK(is_ack(&o));
        CHECK(t.pages[2][2] == 0xFF && t.pages[2][3] == 0x03);
        /* CC OTP */
        uint8_t cc2 = t.pages[3][2];
        SEND(&t, &o, 0xA2, 3, 0x00, 0x01, 0x00, 0x80); CHECK(is_ack(&o));
        CHECK(t.pages[3][0] == 0xE1 && t.pages[3][1] == 0x11 && t.pages[3][2] == cc2 && t.pages[3][3] == 0x80);
        /* ordinary */
        SEND(&t, &o, 0xA2, 4, 9, 8, 7, 6); CHECK(is_ack(&o));
        CHECK(t.pages[4][0] == 9 && t.pages[4][3] == 6);
        SEND(&t, &o, 0xA2, (uint8_t)last, 1, 2, 3, 4); CHECK(is_ack(&o));
        CHECK(memcmp(t.pages[last], "\x01\x02\x03\x04", 4) == 0);
        SEND(&t, &o, 0xA2, (uint8_t)(last + 1), 1, 2, 3, 4); CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0xA2, 0xFF, 1, 2, 3, 4); CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0xA2, 5, 1, 2, 3); CHECK(is_nak(&o, 0));
        SEND(&t, &o, 0xA2, 5, 1, 2, 3, 4, 5); CHECK(is_nak(&o, 0));
        /* PWD/PACK writable w/o protection; read back zero */
        int c = ntag21x_cfg_page(TYPES[i]);
        SEND(&t, &o, 0xA2, (uint8_t)(c + 2), 1, 2, 3, 4); CHECK(is_ack(&o));
        SEND(&t, &o, 0xA2, (uint8_t)(c + 3), 0xAA, 0xBB, 0, 0); CHECK(is_ack(&o));
        SEND(&t, &o, 0x30, (uint8_t)(c)); CHECK(is_data(&o, 16));
        { uint8_t z[8] = {0}; CHECK(memcmp(o.tx + 8, z, 8) == 0); }
        SEND(&t, &o, 0x1B, 1, 2, 3, 4); CHECK(is_data(&o, 2) && o.tx[0] == 0xAA && o.tx[1] == 0xBB);
    }
}

static void test_compat(void)
{
    static ntag21x_t t;
    rsp_t o;
    uint8_t d[16];
    for (int i = 0; i < 16; i++) d[i] = (uint8_t)(0x10 + i);
    ntag21x_init(&t, NTAG215, UID);
    SEND(&t, &o, 0xA0, 6); CHECK(is_ack(&o)); CHECK(t.compat_pending);
    send(&t, d, 16, &o); CHECK(is_ack(&o)); CHECK(!t.compat_pending);
    CHECK(memcmp(t.pages[6], d, 4) == 0 && t.pages[7][0] == 0);
    /* data frame without pending A0 : unknown -> silent idle */
    send(&t, d, 16, &o);
    CHECK(o.r.len == 0 && !o.r.nibble && !o.r.crc && o.r.next == ISO14A_PERS_IDLE);
    CHECK(t.pages[6][0] == 0x10 && t.pages[7][0] == 0);
    /* interrupted by another command: cancelled, command processed */
    SEND(&t, &o, 0xA0, 6); CHECK(is_ack(&o));
    SEND(&t, &o, 0x30, 0); CHECK(is_data(&o, 16)); CHECK(!t.compat_pending);
    send(&t, d, 16, &o); CHECK(o.r.len == 0 && o.r.next == ISO14A_PERS_IDLE);
    /* bad CRC on data frame: NAK 1, cancelled */
    SEND(&t, &o, 0xA0, 8); CHECK(is_ack(&o));
    send_ex(&t, d, 16, false, true, 64, &o); CHECK(is_nak(&o, 1)); CHECK(!t.compat_pending);
    CHECK(t.pages[8][0] == 0);
    /* parity error */
    SEND(&t, &o, 0xA0, 8); CHECK(is_ack(&o));
    send_ex(&t, d, 16, true, false, 64, &o); CHECK(is_nak(&o, 1)); CHECK(!t.compat_pending);
    /* bad pages */
    SEND(&t, &o, 0xA0, 0); CHECK(is_nak(&o, 0)); CHECK(!t.compat_pending);
    SEND(&t, &o, 0xA0, 1); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0xA0, 135); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0xA0, 134); CHECK(is_ack(&o));
    send(&t, d, 16, &o); CHECK(is_ack(&o)); CHECK(memcmp(t.pages[134], d, 4) == 0);
    /* CC OTP semantics apply to compat write too */
    SEND(&t, &o, 0xA0, 3); CHECK(is_ack(&o));
    send(&t, d, 16, &o); CHECK(is_ack(&o)); CHECK(t.pages[3][0] == (0xE1 | 0x10));
    /* select/deselect clears */
    SEND(&t, &o, 0xA0, 9); CHECK(is_ack(&o));
    ntag21x_ops.on_deselect(&t); CHECK(!t.compat_pending);
    SEND(&t, &o, 0xA0, 9); CHECK(is_ack(&o));
    ntag21x_ops.on_select(&t); CHECK(!t.compat_pending);
    /* 16-byte payload that looks like a command is still data */
    SEND(&t, &o, 0xA0, 10); CHECK(is_ack(&o));
    d[0] = 0x30; send(&t, d, 16, &o); CHECK(is_ack(&o)); CHECK(t.pages[10][0] == 0x30);
}

static void test_misc(void)
{
    static ntag21x_t t;
    rsp_t o;
    uint8_t f[8];
    ntag21x_init(&t, NTAG213, UID);
    /* CRC / parity errors -> NAK 1 */
    { const uint8_t c[] = {0x30, 0}; send_ex(&t, c, 2, false, true, 64, &o); CHECK(is_nak(&o, 1));
      send_ex(&t, c, 2, true, false, 64, &o); CHECK(is_nak(&o, 1));
      const uint8_t g[] = {0x60}; send_ex(&t, g, 1, false, true, 64, &o); CHECK(is_nak(&o, 1)); }
    /* too short for CRC */
    memset(&o, 0, sizeof o);
    f[0] = 0x30;
    ntag21x_ops.on_frame(&t, f, 1, true, o.tx, 64, &o.r); CHECK(is_nak(&o, 1));
    ntag21x_ops.on_frame(&t, f, 0, true, o.tx, 64, &o.r); CHECK(is_nak(&o, 1));
    /* unknown command: silent idle */
    SEND(&t, &o, 0x99, 1, 2);
    CHECK(o.r.len == 0 && !o.r.nibble && !o.r.crc && o.r.next == ISO14A_PERS_IDLE);
    SEND(&t, &o, 0x50, 0);   /* HLTA never reaches us; if it does: silent */
    CHECK(o.r.len == 0 && !o.r.nibble);
    /* GET_VERSION wrong length */
    SEND(&t, &o, 0x60, 0); CHECK(is_nak(&o, 0));
    /* READ_CNT / READ_SIG */
    SEND(&t, &o, 0x39, 2); CHECK(is_data(&o, 3) && !o.tx[0] && !o.tx[1] && !o.tx[2]);
    t.nfc_counter = 0x123456;
    SEND(&t, &o, 0x39, 2); CHECK(is_data(&o, 3) && !o.tx[0] && !o.tx[1] && !o.tx[2]); /* disabled */
    t.pages[0x29 + 1][0] |= 0x10;   /* NFC_CNT_EN */
    SEND(&t, &o, 0x39, 2); CHECK(is_data(&o, 3) && o.tx[0] == 0x56 && o.tx[1] == 0x34 && o.tx[2] == 0x12);
    SEND(&t, &o, 0x39, 1); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0x39); CHECK(is_nak(&o, 0));
    t.pages[0x29 + 1][0] |= 0x08;   /* NFC_CNT_PWD_PROT */
    SEND(&t, &o, 0x39, 2); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0x1B, 0xFF, 0xFF, 0xFF, 0xFF); CHECK(is_data(&o, 2));
    SEND(&t, &o, 0x39, 2); CHECK(is_data(&o, 3) && o.tx[0] == 0x56);
    SEND(&t, &o, 0x3C, 0); CHECK(is_data(&o, 32));
    { uint8_t z[32] = {0}; CHECK(memcmp(o.tx, z, 32) == 0); }
    for (int i = 0; i < 32; i++) t.sig[i] = (uint8_t)(i + 1);
    SEND(&t, &o, 0x3C, 0); CHECK(is_data(&o, 32) && memcmp(o.tx, t.sig, 32) == 0);
    SEND(&t, &o, 0x3C, 1); CHECK(is_nak(&o, 0));
    /* tx_max too small -> NAK 0, never overflow (guard bytes stay 0xEE) */
    {
        uint8_t cmd[][3] = {{0x60, 0, 0}, {0x30, 0, 0}, {0x3A, 0, 3}, {0x39, 2, 0}, {0x3C, 0, 0}, {0x1B, 0xFF, 0}};
        size_t nl[] = {1, 2, 3, 2, 2, 0};
        size_t need[] = {8, 16, 16, 3, 32, 0};
        for (int i = 0; i < 5; i++) {
            send_ex(&t, cmd[i], nl[i], true, true, need[i] - 1, &o);
            CHECK(is_nak(&o, 0));
            send_ex(&t, cmd[i], nl[i], true, true, need[i], &o);
            CHECK(o.r.crc && o.r.len == need[i]);
        }
    }
    /* PWD_AUTH tx_max */
    { const uint8_t c[] = {0x1B, 0xFF, 0xFF, 0xFF, 0xFF}; send_ex(&t, c, 5, true, true, 1, &o); CHECK(is_nak(&o, 0)); }
    /* guard: with tx_max 16 read never touches tx[16..] */
    { const uint8_t c[] = {0x30, 0}; send_ex(&t, c, 2, true, true, 16, &o); CHECK(o.tx[16] == 0xEE && o.tx[17] == 0xEE); }
    /* 66-byte reply frame bound: FAST_READ max 64 fits in tx_max 64 */
    { const uint8_t c[] = {0x3A, 0, 15}; send_ex(&t, c, 3, true, true, 64, &o); CHECK(is_data(&o, 64) && o.tx[64] == 0xEE); }
}

static void test_auth(void)
{
    static ntag21x_t t;
    rsp_t o;
    int c = 0x29;
    ntag21x_init(&t, NTAG213, UID);
    /* set PWD, PACK, AUTH0 = 0x10, PROT = 0 */
    SEND(&t, &o, 0xA2, (uint8_t)(c + 2), 0xDE, 0xAD, 0xBE, 0xEF); CHECK(is_ack(&o));
    SEND(&t, &o, 0xA2, (uint8_t)(c + 3), 0x12, 0x34, 0, 0); CHECK(is_ack(&o));
    SEND(&t, &o, 0xA2, (uint8_t)c, 4, 0, 0, 0x10); CHECK(is_ack(&o));
    /* PROT=0: reads free, writes of protected pages need auth */
    SEND(&t, &o, 0x30, 0x10); CHECK(is_data(&o, 16));
    SEND(&t, &o, 0x3A, 0x0E, 0x12); CHECK(is_data(&o, 20));
    SEND(&t, &o, 0xA2, 0x0F, 1, 2, 3, 4); CHECK(is_ack(&o));
    SEND(&t, &o, 0xA2, 0x10, 1, 2, 3, 4); CHECK(is_nak(&o, 0));
    CHECK(t.pages[0x10][0] == 0);
    SEND(&t, &o, 0xA0, 0x10); CHECK(is_nak(&o, 0)); CHECK(!t.compat_pending);
    SEND(&t, &o, 0xA2, (uint8_t)c, 0, 0, 0, 0xFF); CHECK(is_nak(&o, 0));   /* cfg protected */
    /* wrong pwd */
    SEND(&t, &o, 0x1B, 0xDE, 0xAD, 0xBE, 0xEE); CHECK(is_nak(&o, 0)); CHECK(!t.authenticated);
    SEND(&t, &o, 0x1B, 0xDE, 0xAD, 0xBE); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0x1B, 0xDE, 0xAD, 0xBE, 0xEF); CHECK(is_data(&o, 2) && o.tx[0] == 0x12 && o.tx[1] == 0x34);
    CHECK(t.authenticated);
    SEND(&t, &o, 0xA2, 0x10, 1, 2, 3, 4); CHECK(is_ack(&o)); CHECK(t.pages[0x10][3] == 4);
    /* NAK must not drop auth flag in tag (only a new select does) - NAK idle is a PICC matter;
       but on_deselect clears */
    ntag21x_ops.on_deselect(&t); CHECK(!t.authenticated);
    SEND(&t, &o, 0xA2, 0x10, 1, 2, 3, 4); CHECK(is_nak(&o, 0));
    /* PROT=1, AUTH0=4: reads from page 4 need auth */
    ntag21x_ops.on_select(&t);
    SEND(&t, &o, 0x1B, 0xDE, 0xAD, 0xBE, 0xEF); CHECK(is_data(&o, 2));
    SEND(&t, &o, 0xA2, (uint8_t)(c + 1), 0x80, 5, 0, 0); CHECK(is_ack(&o));
    SEND(&t, &o, 0xA2, (uint8_t)c, 4, 0, 0, 4); CHECK(is_ack(&o));
    ntag21x_ops.on_select(&t); CHECK(!t.authenticated);
    SEND(&t, &o, 0x30, 0); CHECK(is_data(&o, 16));
    SEND(&t, &o, 0x30, 3); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0x30, 4); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0x3A, 0, 3); CHECK(is_data(&o, 16));
    SEND(&t, &o, 0x3A, 3, 4); CHECK(is_nak(&o, 0));
    /* roll-over from protected last pages into page 0 */
    SEND(&t, &o, 0x30, 44); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0x39, 2); CHECK(is_data(&o, 3));
    SEND(&t, &o, 0x60); CHECK(is_data(&o, 8));
    SEND(&t, &o, 0x1B, 0xDE, 0xAD, 0xBE, 0xEF); CHECK(is_data(&o, 2));
    SEND(&t, &o, 0x30, 44); CHECK(is_data(&o, 16));
    SEND(&t, &o, 0x30, 4); CHECK(is_data(&o, 16));
    /* AUTH0 > last: protection off */
    ntag21x_ops.on_deselect(&t);
    t.pages[c][3] = 45;
    SEND(&t, &o, 0x30, 4); CHECK(is_data(&o, 16));
    SEND(&t, &o, 0xA2, 4, 1, 1, 1, 1); CHECK(is_ack(&o));
    t.pages[c][3] = 0xFF;
    SEND(&t, &o, 0xA2, 4, 1, 1, 1, 1); CHECK(is_ack(&o));
    /* AUTH0 = 0: even page 0 read protected; write of page 2 needs auth */
    t.pages[c][3] = 0;
    SEND(&t, &o, 0x30, 0); CHECK(is_nak(&o, 0));
    SEND(&t, &o, 0xA2, 2, 0, 0, 1, 1); CHECK(is_nak(&o, 0));
}

/* randomized: reference model vs implementation for READ/FAST_READ/WRITE */
static uint32_t rs = 0xC0FFEE11u;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }

static void test_random(void)
{
    static ntag21x_t t;
    static uint8_t model[256][4];
    rsp_t o;
    for (int ti = 0; ti < 3; ti++) {
        ntag21x_init(&t, TYPES[ti], UID);
        int n = t.npages, last = n - 1, c = ntag21x_cfg_page(TYPES[ti]);
        for (int p = 0; p < n; p++) memcpy(model[p], t.pages[p], 4);
        for (int it = 0; it < 4000; it++) {
            uint32_t r = rnd();
            int a = (int)((r >> 8) % (uint32_t)(n + 4));
            uint8_t d[4] = {(uint8_t)rnd(), (uint8_t)rnd(), (uint8_t)rnd(), (uint8_t)rnd()};
            if (a == c) d[3] = 0xFF;                    /* keep protection off */
            if (a == c + 1) d[0] &= 0x7F;
            switch (r & 3) {
            case 0:
                SEND(&t, &o, 0xA2, (uint8_t)a, d[0], d[1], d[2], d[3]);
                if (a < 2 || a > last) CHECK(is_nak(&o, 0));
                else {
                    CHECK(is_ack(&o));
                    if (a == 2) { model[2][2] |= d[2]; model[2][3] |= d[3]; }
                    else if (a == 3) for (int k = 0; k < 4; k++) model[3][k] |= d[k];
                    else memcpy(model[a], d, 4);
                }
                break;
            case 1:
                SEND(&t, &o, 0x30, (uint8_t)a);
                if (a > last) CHECK(is_nak(&o, 0));
                else {
                    CHECK(is_data(&o, 16));
                    for (int k = 0; k < 4; k++) {
                        int p = (a + k) % n;
                        uint8_t e[4]; memcpy(e, model[p], 4);
                        if (p == c + 2 || p == c + 3) memset(e, 0, 4);
                        CHECK(memcmp(o.tx + 4 * k, e, 4) == 0);
                    }
                }
                break;
            case 2: {
                int e2 = a + (int)((r >> 20) % 20);
                SEND(&t, &o, 0x3A, (uint8_t)a, (uint8_t)e2);
                if (a > last || e2 > last || e2 - a + 1 > 16) CHECK(is_nak(&o, 0));
                else {
                    CHECK(is_data(&o, (size_t)(e2 - a + 1) * 4));
                    for (int p = a; p <= e2; p++) {
                        uint8_t e[4]; memcpy(e, model[p], 4);
                        if (p == c + 2 || p == c + 3) memset(e, 0, 4);
                        CHECK(memcmp(o.tx + 4 * (p - a), e, 4) == 0);
                    }
                }
                break; }
            default: {
                uint8_t blk[16];
                for (int k = 0; k < 16; k++) blk[k] = (uint8_t)rnd();
                SEND(&t, &o, 0xA0, (uint8_t)a);
                if (a < 2 || a > last) { CHECK(is_nak(&o, 0)); break; }
                CHECK(is_ack(&o));
                send(&t, blk, 16, &o);
                CHECK(is_ack(&o));
                if (a == c) blk[3] = 0xFF;
                /* model must mimic: cfg writes keep what was sent; re-fix protection */
                if (a == 2) { model[2][2] |= blk[2]; model[2][3] |= blk[3]; }
                else if (a == 3) for (int k = 0; k < 4; k++) model[3][k] |= blk[k];
                else memcpy(model[a], blk, 4);
                /* restore protection-off in impl & model if cfg0 was hit */
                if (a == c) { model[c][3] = 0xFF; t.pages[c][3] = 0xFF; }
                if (a == c + 1) { model[c + 1][0] &= 0x7F; t.pages[c + 1][0] &= 0x7F; }
            }
            }
            if (it % 97 == 0) for (int p = 0; p < n; p++) CHECK(memcmp(model[p], t.pages[p], 4) == 0);
        }
        for (int p = 0; p < n; p++) CHECK(memcmp(model[p], t.pages[p], 4) == 0);
        /* identity pages never changed */
        CHECK(memcmp(t.pages[0], (uint8_t[]){0x04, 0xA1, 0xB2, 0x88 ^ 0x04 ^ 0xA1 ^ 0xB2}, 4) == 0);
    }
}

int main(void)
{
    test_factory();
    test_load();
    test_read();
    test_write();
    test_compat();
    test_misc();
    test_auth();
    test_random();
    printf("%d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
