// SPDX-License-Identifier: MIT
/* Host test of the PN532 frame layer (docs/m3-design.md §6.1, §12.1 test_pn532_frame;
 * src/host/pn532_frame.[ch]):
 *  - the §6.1 golden vector: GetFirmwareVersion request parsed, response built byte-exact;
 *  - ACK / NACK / error frame builders byte-exact and parsed back as their events;
 *  - round trip build -> parse for every body length 1..265 (normal <= 254, extended above), a
 *    hand-built normal LEN 255 frame (LCS 01) and a spec-legal extended frame below 255;
 *  - bad LCS, bad DCS, extended length 0 / above PN532_BODY_MAX -> PN_RX_BAD + counters, and the
 *    next good frame parses;
 *  - resync after garbage: crafted header prefixes that hide a sync (rescan), random garbage
 *    without a "00 FF" pair, back-to-back frames without pre-/postamble;
 *  - HSU wake-up: 55 55 00 ... preamble skipped, one wake count per run of >= 2 x 0x55, none for a
 *    single 0x55 or a 0x55 inside a body.
 * Pure: links src/host/pn532_frame.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pn532_frame.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

typedef struct { pn_rx_ev_t ev; uint32_t at; uint16_t len; uint8_t body[PN532_BODY_MAX]; } ev_rec_t;
static ev_rec_t g_ev[64];
static uint32_t g_nev;

static void feed(pn_rx_t *p, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        pn_rx_ev_t e = pn_rx_byte(p, b[i]);
        if (e != PN_RX_NONE && g_nev < 64u) {
            g_ev[g_nev].ev = e;
            g_ev[g_nev].at = i;
            g_ev[g_nev].len = p->len;
            if (e == PN_RX_FRAME || e == PN_RX_ERRFRAME) memcpy(g_ev[g_nev].body, p->body, p->len);
            g_nev++;
        }
    }
}

static uint32_t rng = 0x532u;
static uint8_t rnd8(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (uint8_t)rng; }

static const uint8_t GFV_REQ[] = { 0x00, 0x00, 0xFF, 0x02, 0xFE, 0xD4, 0x02, 0x2A, 0x00 };
static const uint8_t GFV_RSP[] = { 0x00, 0x00, 0xFF, 0x06, 0xFA, 0xD5, 0x03, 0x32, 0x01, 0x06, 0x07, 0xE8, 0x00 };

static void test_golden(void)
{
    pn_rx_t p;
    pn_rx_init(&p);
    g_nev = 0;
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && g_ev[0].at == 7, "GFV request event n=%u", g_nev);
    CHECK(g_ev[0].len == 2 && g_ev[0].body[0] == 0xD4 && g_ev[0].body[1] == 0x02, "GFV body");

    uint8_t out[PN532_FRAME_MAX];
    const uint8_t body[] = { 0xD5, 0x03, 0x32, 0x01, 0x06, 0x07 };
    uint32_t n = pn_build_frame(out, body, sizeof body);
    CHECK(n == sizeof GFV_RSP && memcmp(out, GFV_RSP, n) == 0, "GFV response bytes");

    /* the request rebuilt by the builder is the golden request */
    n = pn_build_frame(out, (const uint8_t[]){ 0xD4, 0x02 }, 2);
    CHECK(n == sizeof GFV_REQ && memcmp(out, GFV_REQ, n) == 0, "GFV request rebuilt");
}

static void test_ack_nack_err(void)
{
    uint8_t b[16];
    static const uint8_t ACK[] = { 0x00, 0x00, 0xFF, 0x00, 0xFF, 0x00 };
    static const uint8_t NACK[] = { 0x00, 0x00, 0xFF, 0xFF, 0x00, 0x00 };
    static const uint8_t ERR[] = { 0x00, 0x00, 0xFF, 0x01, 0xFF, 0x7F, 0x81, 0x00 };
    CHECK(pn_build_ack(b) == 6 && memcmp(b, ACK, 6) == 0, "ACK bytes");
    CHECK(pn_build_nack(b) == 6 && memcmp(b, NACK, 6) == 0, "NACK bytes");
    CHECK(pn_build_error(b) == 8 && memcmp(b, ERR, 8) == 0, "error bytes");
    /* the error frame is an ordinary normal frame with body 7F */
    CHECK(pn_build_frame(b, (const uint8_t[]){ 0x7F }, 1) == 8 && memcmp(b, ERR, 8) == 0, "error = frame(7F)");

    pn_rx_t p;
    pn_rx_init(&p);
    g_nev = 0;
    feed(&p, ACK, 6); feed(&p, NACK, 6); feed(&p, ERR, 8); feed(&p, ACK, 6);
    CHECK(g_nev == 4, "4 events, got %u", g_nev);
    CHECK(g_ev[0].ev == PN_RX_ACK && g_ev[1].ev == PN_RX_NACK && g_ev[2].ev == PN_RX_ERRFRAME &&
          g_ev[3].ev == PN_RX_ACK, "ACK NACK ERR ACK: %d %d %d %d", g_ev[0].ev, g_ev[1].ev, g_ev[2].ev, g_ev[3].ev);
    CHECK(g_ev[0].at == 4 && g_ev[1].at == 4 && g_ev[2].at == 6, "event positions");
    CHECK(p.bad_lcs == 0 && p.bad_dcs == 0 && p.resync == 0, "no errors");

    /* a frame of TFI D4 with one byte 7F is not the error frame */
    g_nev = 0;
    uint32_t n = pn_build_frame(b, (const uint8_t[]){ 0xD4, 0x7F }, 2);
    feed(&p, b, n);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME, "D4 7F is a frame");
}

static void test_roundtrip(void)
{
    static uint8_t body[PN532_BODY_MAX], out[PN532_FRAME_MAX + 8];
    pn_rx_t p;
    pn_rx_init(&p);
    for (uint32_t n = 1; n <= PN532_BODY_MAX; n++) {
        for (uint32_t i = 0; i < n; i++) body[i] = rnd8();
        body[0] = 0xD4;
        uint32_t fl = pn_build_frame(out, body, (uint16_t)n);
        CHECK(fl == (n <= 254 ? n + 7 : n + 10), "frame length n=%u fl=%u", n, fl);
        CHECK(out[fl - 1] == 0x00, "postamble n=%u", n);
        if (n > 254) CHECK(out[3] == 0xFF && out[4] == 0xFF, "extended marker n=%u", n);
        g_nev = 0;
        feed(&p, out, fl);
        CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && g_ev[0].len == n &&
              memcmp(g_ev[0].body, body, n) == 0, "round trip n=%u (nev %u)", n, g_nev);
        CHECK(g_ev[0].at == fl - 2, "event at DCS n=%u", n);
    }
    CHECK(pn_build_frame(out, body, 0) == 0, "n=0 refused");
    CHECK(pn_build_frame(out, body, PN532_BODY_MAX + 1) == 0, "n=266 refused");
    CHECK(p.bad_lcs == 0 && p.bad_dcs == 0 && p.resync == 0, "no errors in round trips");

    /* normal frame with LEN 255 (LCS 01): legal, builder never makes it (extended above 254) */
    uint32_t o = 0;
    out[o++] = 0x00; out[o++] = 0x00; out[o++] = 0xFF; out[o++] = 0xFF; out[o++] = 0x01;
    uint8_t s = 0;
    for (uint32_t i = 0; i < 255; i++) { body[i] = (uint8_t)(i * 7u + 3u); body[0] = 0xD4; }
    for (uint32_t i = 0; i < 255; i++) { out[o++] = body[i]; s = (uint8_t)(s + body[i]); }
    out[o++] = (uint8_t)(0u - s); out[o++] = 0x00;
    g_nev = 0;
    feed(&p, out, o);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && g_ev[0].len == 255 && memcmp(g_ev[0].body, body, 255) == 0,
          "normal LEN 255");

    /* extended frame with a short body (legal) */
    o = 0;
    out[o++] = 0x00; out[o++] = 0x00; out[o++] = 0xFF; out[o++] = 0xFF; out[o++] = 0xFF;
    out[o++] = 0x00; out[o++] = 0x03; out[o++] = 0xFD;
    out[o++] = 0xD4; out[o++] = 0x4A; out[o++] = 0x01;
    out[o++] = (uint8_t)(0u - (0xD4u + 0x4Au + 0x01u)); out[o++] = 0x00;
    g_nev = 0;
    feed(&p, out, o);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && g_ev[0].len == 3 && g_ev[0].body[1] == 0x4A, "extended 3");
}

static void test_bad(void)
{
    pn_rx_t p;
    pn_rx_init(&p);
    uint8_t f[PN532_FRAME_MAX];
    /* bad LCS */
    static const uint8_t BL[] = { 0x00, 0x00, 0xFF, 0x02, 0xFD, 0xD4, 0x02, 0x2A, 0x00 };
    g_nev = 0;
    feed(&p, BL, sizeof BL);
    CHECK(p.bad_lcs == 1 && g_nev >= 1 && g_ev[0].ev == PN_RX_BAD, "bad LCS (n %u)", g_nev);
    for (uint32_t i = 0; i < g_nev; i++) CHECK(g_ev[i].ev != PN_RX_FRAME, "no frame from a bad LCS");
    g_nev = 0;
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME, "good frame after bad LCS");

    /* bad DCS */
    static const uint8_t BD[] = { 0x00, 0x00, 0xFF, 0x02, 0xFE, 0xD4, 0x02, 0x2B, 0x00 };
    g_nev = 0;
    feed(&p, BD, sizeof BD);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_BAD && p.bad_dcs == 1, "bad DCS");
    g_nev = 0;
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME, "good frame after bad DCS");

    /* extended length 266 and 0 (with valid LCS) */
    static const uint8_t XL[] = { 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x01, 0x0A, 0xF5 };
    static const uint8_t X0[] = { 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00 };
    uint32_t before = p.bad_lcs;
    g_nev = 0;
    feed(&p, XL, sizeof XL);
    feed(&p, X0, sizeof X0);
    CHECK(p.bad_lcs == before + 2, "extended 266 and 0 rejected (%u)", p.bad_lcs - before);
    g_nev = 0;
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME, "good frame after bad extended");

    /* a truncated frame followed by a good one: the body eats bytes; the frame after that parses */
    uint32_t n = pn_build_frame(f, (const uint8_t[]){ 0xD4, 0x14, 0x01 }, 3);
    g_nev = 0;
    feed(&p, f, 6);            /* header + 1 byte of 3 */
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    feed(&p, f, n);
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    uint32_t good = 0;
    for (uint32_t i = 0; i < g_nev; i++)
        if (g_ev[i].ev == PN_RX_FRAME) {
            good++;
            CHECK((g_ev[i].len == 3 && g_ev[i].body[1] == 0x14) || (g_ev[i].len == 2 && g_ev[i].body[1] == 0x02),
                  "only real frames");
        }
    CHECK(good >= 2 && g_ev[g_nev - 1].ev == PN_RX_FRAME && g_ev[g_nev - 1].body[1] == 0x02, "recovers");
}

/* One garbage prefix followed by the golden request: the request must come out intact. */
static void resync_case(const uint8_t *g, uint32_t gn, pn_rx_ev_t pre, const char *what)
{
    pn_rx_t p;
    pn_rx_init(&p);
    g_nev = 0;
    feed(&p, g, gn);
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    uint32_t frames = 0, pre_seen = 0;
    for (uint32_t i = 0; i < g_nev; i++) {
        if (g_ev[i].ev == PN_RX_FRAME) {
            frames++;
            CHECK(g_ev[i].len == 2 && g_ev[i].body[0] == 0xD4 && g_ev[i].body[1] == 0x02, "%s: body", what);
        }
        if (pre != PN_RX_NONE && g_ev[i].ev == pre) pre_seen++;
    }
    CHECK(frames == 1, "%s: frames %u", what, frames);
    if (pre != PN_RX_NONE) CHECK(pre_seen == 1, "%s: expected prefix event", what);
}

static void test_resync(void)
{
    /* each prefix is directly followed by 00 00 FF 02 FE D4 02 2A 00 */
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0x05 }, 3, PN_RX_BAD, "LEN 05 + preamble as LCS");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0x03 }, 3, PN_RX_BAD, "LEN 03");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0x00 }, 3, PN_RX_BAD, "broken ACK");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0xFF, 0x12 }, 4, PN_RX_BAD, "LEN FF + 12");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0xFF, 0xFF }, 4, PN_RX_BAD, "extended header eats the sync");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0xFF, 0xFF, 0x01 }, 5, PN_RX_BAD, "extended LM 01");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00 }, 6, PN_RX_BAD, "extended 0000");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0x00, 0xFF }, 4, PN_RX_ACK, "ACK without postamble");
    resync_case((const uint8_t[]){ 0x00, 0xFF, 0xFF, 0x00 }, 4, PN_RX_NACK, "NACK without postamble");
    resync_case((const uint8_t[]){ 0xFF, 0xFF, 0x00, 0x01, 0xFF, 0x7E }, 6, PN_RX_NONE, "noise");
    resync_case((const uint8_t[]){ 0x00, 0x00, 0x00 }, 3, PN_RX_NONE, "zeros");

    /* rescan counter: the extended case rescans twice (00 00 FF 00 ... is the real sync) */
    pn_rx_t p;
    pn_rx_init(&p);
    feed(&p, (const uint8_t[]){ 0x00, 0xFF, 0x05, 0x00 }, 4);
    CHECK(p.resync == 1 && p.bad_lcs == 1, "resync counted");

    /* random garbage without a "00 FF" pair, then the frame: always parsed */
    for (int t = 0; t < 2000; t++) {
        uint8_t g[64];
        uint32_t gn = rnd8() % 64u;
        for (uint32_t i = 0; i < gn; i++) {
            uint8_t b = rnd8();
            if (i > 0 && g[i - 1] == 0x00 && b == 0xFF) b = 0xFE;
            g[i] = b;
        }
        if (gn > 0 && g[gn - 1] == 0x00) g[gn - 1] = 0x01;   /* GFV_REQ starts 00 00 FF anyway */
        char what[32];
        snprintf(what, sizeof what, "garbage %d", t);
        resync_case(g, gn, PN_RX_NONE, what);
    }

    /* back to back without pre-/postamble: 00 FF LEN LCS ... DCS 00 FF LEN ... */
    static const uint8_t BB[] = { 0x00, 0xFF, 0x02, 0xFE, 0xD4, 0x02, 0x2A,
                                  0x00, 0xFF, 0x02, 0xFE, 0xD4, 0x02, 0x2A,
                                  0xFF, 0x02, 0xFE, 0xD4, 0x02, 0x2A };   /* third: no 00 -> no sync */
    pn_rx_init(&p);
    g_nev = 0;
    feed(&p, BB, sizeof BB);
    CHECK(g_nev == 2 && g_ev[0].ev == PN_RX_FRAME && g_ev[1].ev == PN_RX_FRAME, "back to back: %u", g_nev);

    /* a DCS of 00 followed by FF is no sync */
    uint8_t f[PN532_FRAME_MAX];
    const uint8_t body[] = { 0xD4, 0x2C };   /* sum 0x00 -> DCS 00 */
    uint32_t n = pn_build_frame(f, body, 2);
    CHECK(f[n - 2] == 0x00, "DCS 00 vector");
    pn_rx_init(&p);
    g_nev = 0;
    feed(&p, f, n - 1);                                       /* no postamble */
    feed(&p, (const uint8_t[]){ 0xFF, 0x00, 0xFF }, 3);      /* not an ACK: the 00 before FF was a DCS */
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME, "DCS 00 + FF: %u events", g_nev);
}

static void test_wakeup(void)
{
    pn_rx_t p;
    pn_rx_init(&p);
    uint8_t w[32];
    uint32_t n = 0;
    w[n++] = 0x55; w[n++] = 0x55;
    for (int i = 0; i < 14; i++) w[n++] = 0x00;
    g_nev = 0;
    feed(&p, w, n);
    feed(&p, GFV_REQ, sizeof GFV_REQ);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && p.wake == 1, "wake-up preamble (wake %u)", p.wake);
    /* a long run counts once; a single 55 does not count */
    feed(&p, (const uint8_t[]){ 0x55, 0x55, 0x55, 0x55, 0x55 }, 5);
    CHECK(p.wake == 2, "long run once (%u)", p.wake);
    feed(&p, (const uint8_t[]){ 0x55, 0x00, 0x55, 0x01 }, 4);
    CHECK(p.wake == 2, "single 55 ignored (%u)", p.wake);
    /* 55 55 inside a body is data */
    uint8_t f[PN532_FRAME_MAX];
    uint32_t fl = pn_build_frame(f, (const uint8_t[]){ 0xD4, 0x00, 0x00, 0x55, 0x55, 0x55 }, 6);
    g_nev = 0;
    feed(&p, f, fl);
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && g_ev[0].body[4] == 0x55 && p.wake == 2, "55 in a body");
    /* 55 directly before the sync (no 00 preamble padding) */
    g_nev = 0;
    feed(&p, (const uint8_t[]){ 0x55, 0x55 }, 2);
    feed(&p, GFV_REQ + 1, sizeof GFV_REQ - 1);   /* 00 FF 02 ... */
    CHECK(g_nev == 1 && g_ev[0].ev == PN_RX_FRAME && p.wake == 3, "55 55 00 FF ...");
    /* reset keeps counters, init clears them */
    pn_rx_reset(&p);
    CHECK(p.wake == 3, "reset keeps counters");
    pn_rx_init(&p);
    CHECK(p.wake == 0 && p.bad_lcs == 0 && p.bad_dcs == 0 && p.resync == 0, "init clears");
}

/* M3-S4 (uart_host / host_link, §6.3): a libnfc-style HSU byte stream as the UART ring delivers it, in
 * every split. The parser is byte-wise; host_link reads the ring in chunks and the session may stop in the
 * middle of a chunk, so the events (kind, order, bodies) must not depend on where a chunk ends. Stream:
 * wake-up 55 55 00 x 14, SAMConfiguration, an ACK glued to a frame (no gap), an extended frame (260 B
 * body with 55 55 inside), a NACK, a frame with garbage and a lone 55 in front, the error frame. */
static void test_hsu_stream(void)
{
    static uint8_t st[1024];
    uint32_t n = 0;
    st[n++] = 0x55; st[n++] = 0x55;
    for (int i = 0; i < 14; i++) st[n++] = 0x00;
    n += pn_build_frame(st + n, (const uint8_t[]){ 0xD4, 0x14, 0x01, 0x14, 0x01 }, 5);
    n += pn_build_ack(st + n);
    n += pn_build_frame(st + n, (const uint8_t[]){ 0xD4, 0x02 }, 2);
    uint8_t ext[260];
    ext[0] = 0xD4; ext[1] = 0x40; ext[2] = 0x01;
    for (int i = 3; i < 260; i++) ext[i] = (uint8_t)(i % 7 == 0 ? 0x55 : i);
    n += pn_build_frame(st + n, ext, sizeof ext);
    n += pn_build_nack(st + n);
    st[n++] = 0x41; st[n++] = 0x55; st[n++] = 0x13;
    n += pn_build_frame(st + n, (const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4);
    n += pn_build_error(st + n);
    CHECK(n < sizeof st && st[sizeof st - 1u] == 0u, "stream fits");

    /* reference: one pass */
    pn_rx_t p;
    pn_rx_init(&p);
    g_nev = 0;
    feed(&p, st, n);
    static ev_rec_t ref[16];
    const uint32_t nref = g_nev;
    memcpy(ref, g_ev, sizeof ref);
    CHECK(nref == 7 && ref[0].ev == PN_RX_FRAME && ref[0].len == 5 && ref[1].ev == PN_RX_ACK &&
              ref[2].ev == PN_RX_FRAME && ref[2].len == 2 && ref[3].ev == PN_RX_FRAME && ref[3].len == 260 &&
              memcmp(ref[3].body, ext, 260) == 0 && ref[4].ev == PN_RX_NACK && ref[5].ev == PN_RX_FRAME &&
              ref[5].len == 4 && ref[6].ev == PN_RX_ERRFRAME,
          "HSU stream events (n %u)", nref);
    CHECK(p.wake == 1 && p.bad_lcs == 0 && p.bad_dcs == 0, "one wake-up, no checksum error (wake %u)", p.wake);
    /* every chunk size 1..300 and random splits: the same events */
    for (uint32_t c = 1; c <= 300; c++) {
        pn_rx_init(&p);
        g_nev = 0;
        for (uint32_t o = 0; o < n;) {
            uint32_t k = c == 300 ? 1u + rnd8() % 40u : c;
            if (k > n - o) k = n - o;
            feed(&p, st + o, k);
            o += k;
        }
        bool same = g_nev == nref;
        for (uint32_t i = 0; same && i < nref; i++) {
            same = g_ev[i].ev == ref[i].ev && g_ev[i].len == ref[i].len &&
                   ((g_ev[i].ev != PN_RX_FRAME && g_ev[i].ev != PN_RX_ERRFRAME) ||
                    memcmp(g_ev[i].body, ref[i].body, ref[i].len) == 0);
        }
        CHECK(same && p.wake == 1, "chunk size %u: same events", c);
    }
}

int main(void)
{
    test_golden();
    test_ack_nack_err();
    test_roundtrip();
    test_bad();
    test_resync();
    test_wakeup();
    test_hsu_stream();
    printf("test_pn532_frame: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
