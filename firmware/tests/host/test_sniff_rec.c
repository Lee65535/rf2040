// SPDX-License-Identifier: MIT
/* Host test of the sniff record ring (docs/m3-design.md §8.2 record, §8.3, §12.1 test_sniff_rec;
 * src/sniff/sniff_rec.[ch]):
 *  - ring init rules (power-of-two cap >= 16);
 *  - record byte layout (little-endian header, data, parity bitmap; partial-byte masking);
 *  - put/get wrap: 20000 random records through small rings (64 B .. 1 KB) against a reference
 *    queue, records split across the ring end, random fetch sizes (whole records only);
 *  - full ring: the record is dropped (0), `dropped` counts, the next STORED record carries
 *    RF_SNIFF_F_OVERFLOW, and only that one; rf_sniff_ring_mark_overflow likewise;
 *  - truncation: put cuts nbits > 2048 (+ RF_SNIFF_F_TRUNC); get cuts a first record larger than the
 *    fetch buffer (the 296-byte max record into the 256-byte I²C data port), never stalls, and stops
 *    before a record that does not fit behind others;
 *  - parity packing: rf_sniff_pack_14a against iso14a_frame_bits (src/proto/iso14a.c) for random
 *    frames incl. 7-bit / 4-bit short frames, flipped parity bits, a trailing 8-bit group, data_max.
 * Pure: links src/sniff/sniff_rec.c (run.sh M3_PURE) and src/proto/iso14a.c (PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"
#include "sniff_rec.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint32_t g_rng = 0x5EEDu;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13; g_rng ^= g_rng >> 17; g_rng ^= g_rng << 5;
    return g_rng;
}

/* ---- reference model -------------------------------------------------- */

typedef struct {
    uint32_t t;
    uint8_t flags, proto;
    uint32_t nbits;
    uint8_t data[RF_SNIFF_NBITS_MAX / 8];
    uint8_t par[RF_SNIFF_NBITS_MAX / 64];
} ref_rec_t;

#define QN 4096
static ref_rec_t g_q[QN];
static uint32_t g_qh, g_qt;

/* expected serialisation of a reference record */
static uint32_t ser(const ref_rec_t *r, uint8_t *out)
{
    out[0] = (uint8_t)r->t; out[1] = (uint8_t)(r->t >> 8);
    out[2] = (uint8_t)(r->t >> 16); out[3] = (uint8_t)(r->t >> 24);
    out[4] = r->flags; out[5] = r->proto;
    out[6] = (uint8_t)r->nbits; out[7] = (uint8_t)(r->nbits >> 8);
    uint32_t nb = (r->nbits + 7) / 8, np = (nb + 7) / 8, nfull = r->nbits / 8;
    for (uint32_t i = 0; i < nb; i++) {
        uint8_t m = 0xFF;
        if (i == nb - 1 && (r->nbits & 7)) m = (uint8_t)((1u << (r->nbits & 7)) - 1u);
        out[8 + i] = r->data[i] & m;
    }
    for (uint32_t i = 0; i < np; i++) {
        uint8_t m = 0;
        for (uint32_t b = 0; b < 8; b++) if (i * 8 + b < nfull) m |= (uint8_t)(1u << b);
        out[8 + nb + i] = r->par[i] & m;
    }
    return 8 + nb + np;
}

static void fill_random(ref_rec_t *r, uint32_t maxbits)
{
    r->t = rnd();
    r->flags = (uint8_t)(rnd() & 0x07u);
    r->proto = RF_SNIFF_PROTO_14A;
    r->nbits = rnd() % (maxbits + 1);
    for (uint32_t i = 0; i < sizeof r->data; i++) r->data[i] = (uint8_t)rnd();
    for (uint32_t i = 0; i < sizeof r->par; i++) r->par[i] = (uint8_t)rnd();
}

static uint32_t put_ref(rf_sniff_ring_t *ring, const ref_rec_t *r)
{
    rf_sniff_rec_t h = { r->t, r->flags, r->proto, (uint16_t)r->nbits };
    return rf_sniff_rec_put(ring, &h, r->data, r->par);
}

/* ---- tests ------------------------------------------------------------ */

static void test_init(void)
{
    rf_sniff_ring_t r;
    static uint8_t b[64];
    CHECK(!rf_sniff_ring_init(&r, b, 0), "cap 0");
    CHECK(!rf_sniff_ring_init(&r, b, 8), "cap 8");
    CHECK(!rf_sniff_ring_init(&r, b, 48), "cap 48 not pow2");
    CHECK(!rf_sniff_ring_init(&r, NULL, 64), "NULL buf");
    rf_sniff_rec_t h = { 1, 0, 1, 8 };
    uint8_t d = 0x55, out[32];
    CHECK(rf_sniff_rec_put(&r, &h, &d, NULL) == 0, "put on unusable ring");
    CHECK(rf_sniff_rec_get(&r, out, sizeof out) == 0, "get on unusable ring");
    CHECK(!rf_sniff_ring_init(NULL, b, 64), "NULL ring");
    CHECK(rf_sniff_ring_init(&r, b, 16), "cap 16");
    CHECK(rf_sniff_ring_init(&r, b, 64), "cap 64");
    CHECK(rf_sniff_ring_used(&r) == 0, "empty");
    CHECK(rf_sniff_rec_bytes(0) == 8 && rf_sniff_rec_bytes(7) == 10 && rf_sniff_rec_bytes(8) == 10 &&
          rf_sniff_rec_bytes(9) == 11 && rf_sniff_rec_bytes(64) == 17 && rf_sniff_rec_bytes(72) == 19 &&
          rf_sniff_rec_bytes(2048) == RF_SNIFF_REC_MAX && RF_SNIFF_REC_MAX == 296, "rec_bytes");
}

static void test_layout(void)
{
    static uint8_t b[256];
    rf_sniff_ring_t r;
    rf_sniff_ring_init(&r, b, sizeof b);
    /* REQA as seen reader->tag: 7 bits 0x26, no parity */
    rf_sniff_rec_t h = { 0x12345678u, RF_SNIFF_F_CRC_OK, RF_SNIFF_PROTO_14A, 7 };
    uint8_t d = 0xA6, p = 0xFF;   /* bit 7 set (beyond nbits) must be cleared, parity none */
    CHECK(rf_sniff_rec_put(&r, &h, &d, &p) == 10, "REQA bytes");
    /* 18-byte MF1 block answer with parity */
    uint8_t blk[18], par[3] = { 0xFF, 0xFF, 0xFF };
    for (int i = 0; i < 18; i++) blk[i] = (uint8_t)(0x10 + i);
    rf_sniff_rec_t h2 = { 0xCAFEBABEu, RF_SNIFF_F_DIR_T2R, RF_SNIFF_PROTO_14A, 144 };
    CHECK(rf_sniff_rec_put(&r, &h2, blk, par) == 8 + 18 + 3, "block bytes");
    uint8_t out[64];
    uint32_t n = rf_sniff_rec_get(&r, out, sizeof out);
    CHECK(n == 10 + 29, "get both %u", n);
    static const uint8_t want1[10] = { 0x78, 0x56, 0x34, 0x12, 0x02, 0x01, 0x07, 0x00, 0x26, 0x00 };
    CHECK(memcmp(out, want1, 10) == 0, "REQA layout");
    static const uint8_t want2h[8] = { 0xBE, 0xBA, 0xFE, 0xCA, 0x01, 0x01, 0x90, 0x00 };
    CHECK(memcmp(out + 10, want2h, 8) == 0, "block header");
    CHECK(memcmp(out + 18, blk, 18) == 0, "block data");
    CHECK(out[36] == 0xFF && out[37] == 0xFF && out[38] == 0x03, "block parity %02X %02X %02X",
          out[36], out[37], out[38]);
    rf_sniff_rec_t ph;
    const uint8_t *pd, *pp;
    CHECK(rf_sniff_rec_parse(out + 10, n - 10, &ph, &pd, &pp) == 29 && ph.t_nfc == 0xCAFEBABEu &&
          ph.nbits == 144 && ph.flags == 1 && pd == out + 18 && pp == out + 36, "parse");
    CHECK(rf_sniff_rec_parse(out + 10, 28, &ph, &pd, &pp) == 0, "parse short");
    CHECK(rf_sniff_rec_parse(out, 7, &ph, NULL, NULL) == 0, "parse < header");
    CHECK(rf_sniff_ring_used(&r) == 0, "drained");
    CHECK(rf_sniff_rec_get(&r, out, sizeof out) == 0, "none pending");
    /* zero-bit record, NULL data with nbits > 0 -> stored as 0 bits */
    rf_sniff_rec_t h3 = { 5, 0, 1, 40 };
    CHECK(rf_sniff_rec_put(&r, &h3, NULL, NULL) == 8, "NULL data");
    CHECK(rf_sniff_rec_get(&r, out, sizeof out) == 8 && out[6] == 0 && out[7] == 0, "0 bits");
}

static void test_wrap(void)
{
    static const uint32_t caps[] = { 64, 128, 256, 1024 };
    static uint8_t b[1024], out[1100], want[RF_SNIFF_REC_MAX];
    for (uint32_t ci = 0; ci < sizeof caps / sizeof caps[0]; ci++) {
        rf_sniff_ring_t r;
        rf_sniff_ring_init(&r, b, caps[ci]);
        /* start positions near the 2^32 wrap of the free-running counters */
        r.wr = r.rd = 0xFFFFFF00u + ci * 7u;
        g_qh = g_qt = 0;
        uint32_t maxbits = caps[ci] >= 512 ? 2048 : (caps[ci] - 8) * 8 * 8 / 9 / 2;
        uint32_t ovf_pending = 0, stored = 0, fetched = 0, drops = 0, splits = 0;
        for (int step = 0; step < 20000; step++) {
            if (rnd() % 3) {
                ref_rec_t *q = &g_q[g_qt % QN];
                fill_random(q, maxbits);
                uint32_t need = rf_sniff_rec_bytes(q->nbits);
                uint32_t wpos = r.wr & (caps[ci] - 1);
                uint32_t room = caps[ci] - rf_sniff_ring_used(&r);
                uint32_t got = put_ref(&r, q);
                if (need > room) {
                    CHECK(got == 0, "put into a full ring must drop");
                    drops++;
                    ovf_pending = 1;
                    CHECK(r.ovf == 1, "ovf pending after drop");
                } else {
                    CHECK(got == need, "put %u want %u", got, need);
                    if (got == 0) continue;
                    if (wpos + need > caps[ci]) splits++;
                    if (ovf_pending) q->flags |= RF_SNIFF_F_OVERFLOW;
                    ovf_pending = 0;
                    g_qt++;
                    stored++;
                }
            } else {
                uint32_t max = rnd() % (caps[ci] + 40);
                if (max < 10) max = 10;
                uint32_t n = rf_sniff_rec_get(&r, out, max);
                uint32_t o = 0;
                /* expected: whole records in order, as many as fit (the first one may be cut) */
                while (g_qh != g_qt) {
                    uint32_t len = ser(&g_q[g_qh % QN], want);
                    if (o + len > max) break;
                    CHECK(o + len <= n && memcmp(out + o, want, len) == 0, "record %u cap %u",
                          g_qh, caps[ci]);
                    o += len;
                    g_qh++;
                    fetched++;
                }
                if (o == 0 && g_qh != g_qt) {
                    /* first record bigger than max: must come out cut */
                    rf_sniff_rec_t ph;
                    const uint8_t *pd, *pp;
                    uint32_t len = rf_sniff_rec_parse(out, n, &ph, &pd, &pp);
                    CHECK(len == n && len <= max && (ph.flags & RF_SNIFF_F_TRUNC) &&
                          ph.nbits % 8 == 0 && ph.nbits < g_q[g_qh % QN].nbits,
                          "cut first record len %u n %u max %u", len, n, max);
                    CHECK(memcmp(pd, g_q[g_qh % QN].data, ph.nbits / 8) == 0, "cut data");
                    g_qh++;
                    o = n;
                }
                CHECK(n == o, "get bytes %u want %u (max %u)", n, o, max);
            }
            CHECK(rf_sniff_ring_used(&r) <= caps[ci], "used <= cap");
        }
        printf("  cap %4u: stored %u fetched %u dropped %u (ring %u) split %u\n", caps[ci], stored,
               fetched, drops, r.dropped, splits);
        CHECK(drops == r.dropped, "dropped counter");
        CHECK(splits > 0 && drops > 0, "wrap and full exercised");
    }
}

static void test_full_and_overflow(void)
{
    static uint8_t b[64];
    rf_sniff_ring_t r;
    rf_sniff_ring_init(&r, b, sizeof b);
    uint8_t d[16];
    memset(d, 0x3C, sizeof d);
    rf_sniff_rec_t h = { 1, 0, 1, 128 };                   /* 8 + 16 + 2 = 26 bytes */
    CHECK(rf_sniff_rec_put(&r, &h, d, NULL) == 26, "1");
    CHECK(rf_sniff_rec_put(&r, &h, d, NULL) == 26, "2");
    CHECK(rf_sniff_rec_put(&r, &h, d, NULL) == 0, "3 dropped");   /* 52 + 26 > 64 */
    CHECK(rf_sniff_rec_put(&r, &h, d, NULL) == 0, "4 dropped");
    CHECK(r.dropped == 2, "dropped 2");
    rf_sniff_rec_t hs = { 2, 0, 1, 0 };
    CHECK(rf_sniff_rec_put(&r, &hs, NULL, NULL) == 8, "small fits");
    uint8_t out[128];
    uint32_t n = rf_sniff_rec_get(&r, out, sizeof out);
    CHECK(n == 60 && !(out[4] & RF_SNIFF_F_OVERFLOW) && !(out[30] & RF_SNIFF_F_OVERFLOW) &&
          (out[56] & RF_SNIFF_F_OVERFLOW), "overflow flag only on the next stored record");
    CHECK(rf_sniff_rec_put(&r, &hs, NULL, NULL) == 8, "after");
    n = rf_sniff_rec_get(&r, out, sizeof out);
    CHECK(n == 8 && !(out[4] & RF_SNIFF_F_OVERFLOW), "flag cleared");
    rf_sniff_ring_mark_overflow(&r);
    CHECK(rf_sniff_rec_put(&r, &hs, NULL, NULL) == 8, "after mark");
    n = rf_sniff_rec_get(&r, out, sizeof out);
    CHECK(n == 8 && (out[4] & RF_SNIFF_F_OVERFLOW), "mark_overflow");
    /* a record larger than the whole ring is never stored */
    rf_sniff_rec_t hb = { 3, 0, 1, 512 };
    static uint8_t big[64];
    CHECK(rf_sniff_rec_put(&r, &hb, big, NULL) == 0, "bigger than ring");
}

static void test_truncation(void)
{
    static uint8_t b[16384], d[512], p[64], out[1024];
    rf_sniff_ring_t r;
    rf_sniff_ring_init(&r, b, sizeof b);
    for (int i = 0; i < 512; i++) d[i] = (uint8_t)(i * 7 + 1);
    memset(p, 0xFF, sizeof p);
    rf_sniff_rec_t h = { 9, RF_SNIFF_F_DIR_T2R, 1, 3000 };
    CHECK(rf_sniff_rec_put(&r, &h, d, p) == RF_SNIFF_REC_MAX, "put cut to 2048 bits");
    /* fetch through the 256-byte data port: delivered cut, removed whole */
    rf_sniff_rec_t h2 = { 10, 0, 1, 16 };
    CHECK(rf_sniff_rec_put(&r, &h2, d, p) == 11, "small behind");
    uint32_t n = rf_sniff_rec_get(&r, out, 256);
    rf_sniff_rec_t ph;
    const uint8_t *pd, *pp;
    CHECK(rf_sniff_rec_parse(out, n, &ph, &pd, &pp) == n && n == 256, "cut len %u", n);
    CHECK(ph.nbits == 1760 && ph.flags == (RF_SNIFF_F_DIR_T2R | RF_SNIFF_F_TRUNC) && ph.t_nfc == 9,
          "cut hdr nbits %u flags %02X", ph.nbits, ph.flags);
    CHECK(memcmp(pd, d, 220) == 0, "cut data");
    int pok = 1;
    for (int i = 0; i < 27; i++) if (pp[i] != 0xFF) pok = 0;
    if (pp[27] != 0x0F) pok = 0;                  /* 220 parity bits: 216..219 in the last byte */
    CHECK(pok, "cut parity");
    n = rf_sniff_rec_get(&r, out, 256);
    CHECK(n == 11 && out[0] == 10, "next record follows");
    /* the full record through a big buffer: 2048 bits + TRUNC from put */
    CHECK(rf_sniff_rec_put(&r, &h, d, p) == RF_SNIFF_REC_MAX, "again");
    n = rf_sniff_rec_get(&r, out, sizeof out);
    CHECK(n == RF_SNIFF_REC_MAX && rf_sniff_rec_parse(out, n, &ph, &pd, &pp) == n && ph.nbits == 2048 &&
          (ph.flags & RF_SNIFF_F_TRUNC) && memcmp(pd, d, 256) == 0, "2048-bit record");
    /* behind another record a too-big one waits for the next fetch */
    CHECK(rf_sniff_rec_put(&r, &h2, d, p) == 11, "small first");
    CHECK(rf_sniff_rec_put(&r, &h, d, p) == RF_SNIFF_REC_MAX, "big second");
    n = rf_sniff_rec_get(&r, out, 256);
    CHECK(n == 11, "stops before the big one %u", n);
    n = rf_sniff_rec_get(&r, out, 9);
    CHECK(n == 0, "max < 10 copies nothing");
    n = rf_sniff_rec_get(&r, out, 10);
    CHECK(n == 10 && out[6] == 8 && out[7] == 0 && (out[4] & RF_SNIFF_F_TRUNC) && out[8] == d[0] &&
          out[9] == 0x01, "cut to 1 byte: parity bit 0 only (%02X)", out[9]);
    CHECK(rf_sniff_ring_used(&r) == 0, "removed whole");
}

static void setbit(uint8_t *b, uint32_t i, uint32_t v)
{
    if (v) b[i >> 3] |= (uint8_t)(1u << (i & 7)); else b[i >> 3] &= (uint8_t)~(1u << (i & 7));
}

/* framed bits of a PICC answer to a split anticollision frame: the reader sent the low r bits of
 * u[0]; the PICC sends u[0] bits r..7, the parity of the WHOLE u[0], then u[1..n) with parity. */
static uint32_t frame_split(const uint8_t *u, uint32_t n, uint32_t r, uint8_t *f)
{
    uint32_t k = 0;
    memset(f, 0, 32);
    for (uint32_t i = r; i < 8; i++) setbit(f, k++, (u[0] >> i) & 1u);
    setbit(f, k++, iso14a_odd_parity(u[0]));
    for (uint32_t j = 1; j < n; j++) {
        for (uint32_t i = 0; i < 8; i++) setbit(f, k++, (u[j] >> i) & 1u);
        setbit(f, k++, iso14a_odd_parity(u[j]));
    }
    return k;
}

/* Split-byte anticollision answers (review finding: the packer assumed a byte-aligned start, so a
 * valid answer came out with parity bits in the data and a parity error). For every split r = 1..7:
 * the data bits are exactly the on-air payload (u[0] bits r..7, then u[1..4]), concatenating the
 * reader's r bits with them rebuilds the UID + BCC, parity bit g is the group's received parity, the
 * frame is parity-OK; a flipped parity of a later byte is an error. */
static void test_pack_split(void)
{
    const uint8_t u[5] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xDE ^ 0xAD ^ 0xBE ^ 0xEF };
    uint8_t f[32], got[16], par[4];
    for (uint32_t r = 1; r <= 7; r++) {
        const uint32_t fb = 8 - r;
        uint32_t nf = frame_split(u, 5, r, f);
        uint32_t nd = 0;
        memset(got, 0xEE, sizeof got);
        memset(par, 0xEE, sizeof par);
        bool ok = rf_sniff_pack_14a(f, nf, fb, got, sizeof got, par, sizeof par, &nd);
        CHECK(ok, "split r=%u: valid answer is parity-OK", r);
        CHECK(nd == fb + 32, "split r=%u: nbits %u", r, nd);
        /* rebuild: reader bits u[0] & ((1 << r) - 1), then the stored data bits */
        uint8_t re[8] = { 0 };
        uint32_t k = 0;
        for (uint32_t i = 0; i < r; i++, k++) re[k >> 3] |= (uint8_t)(((u[0] >> i) & 1u) << (k & 7));
        for (uint32_t i = 0; i < nd; i++, k++) re[k >> 3] |= (uint8_t)(((got[i >> 3] >> (i & 7)) & 1u) << (k & 7));
        CHECK(k == 40 && memcmp(re, u, 5) == 0, "split r=%u: reader bits + data = UID + BCC", r);
        uint32_t nb = (nd + 7) / 8;
        CHECK((nd & 7) == 0 || (got[nb - 1] >> (nd & 7)) == 0, "split r=%u: high bits 0", r);
        for (uint32_t g = 0; g < 5; g++)
            CHECK(((par[0] >> g) & 1u) == iso14a_odd_parity(u[g]), "split r=%u: parity bit %u", r, g);
        CHECK((par[0] >> 5) == 0, "split r=%u: no parity bits beyond group 4", r);
        /* a flipped parity bit of byte 2 is still an error */
        uint32_t pi = fb + 1 + 9 * 2 - 1;      /* parity of u[2]: after the head (fb + 1) and 2 groups of 9 */
        setbit(f, pi, !((f[pi >> 3] >> (pi & 7)) & 1u));
        CHECK(!rf_sniff_pack_14a(f, nf, fb, got, sizeof got, par, sizeof par, &nd) && nd == fb + 32,
              "split r=%u: bad parity of u[2] detected", r);
        setbit(f, pi, !((f[pi >> 3] >> (pi & 7)) & 1u));
        /* the head's own parity bit is stored but not checked (it covers the reader's bits) */
        setbit(f, fb, !((f[fb >> 3] >> (fb & 7)) & 1u));
        CHECK(rf_sniff_pack_14a(f, nf, fb, got, sizeof got, par, sizeof par, &nd) &&
              ((par[0] & 1u) == (iso14a_odd_parity(u[0]) ^ 1u)), "split r=%u: head parity stored, unchecked", r);
        setbit(f, fb, !((f[fb >> 3] >> (fb & 7)) & 1u));
        /* the head alone without its parity bit (a whole group cut): data kept, a parity error */
        CHECK(!rf_sniff_pack_14a(f, fb, fb, got, sizeof got, par, sizeof par, &nd) && nd == fb &&
              got[0] == (uint8_t)(u[0] >> r) && (par[0] & 1u) == 0, "split r=%u: head without parity", r);
        /* shorter than the head: data only, no error */
        CHECK(fb < 2 || (rf_sniff_pack_14a(f, fb - 1, fb, got, sizeof got, par, sizeof par, &nd) && nd == fb - 1),
              "split r=%u: short head", r);
        /* data_max cuts inside a group: only whole bytes of data are stored */
        CHECK(rf_sniff_pack_14a(f, nf, fb, got, 2, par, sizeof par, &nd) && nd == 16, "split r=%u: data_max", r);
    }
}

static void test_pack(void)
{
    uint8_t data[80], framed[100], got[80], par[16];
    for (int t = 0; t < 3000; t++) {
        uint32_t nbits = rnd() % (64 * 8 + 1);
        if (t < 4) nbits = (uint32_t[]){ 7, 4, 0, 8 }[t];
        for (uint32_t i = 0; i < sizeof data; i++) data[i] = (uint8_t)rnd();
        size_t nf = iso14a_frame_bits(data, nbits, true, framed, sizeof framed * 8);
        CHECK(nf == nbits + nbits / 8 || nbits == 0, "frame_bits");
        int flip = -1;
        if (nbits >= 8 && (rnd() & 1)) {
            uint32_t byte = rnd() % (nbits / 8);
            flip = (int)byte;
            uint32_t pi = byte * 9 + 8;
            setbit(framed, pi, !((framed[pi >> 3] >> (pi & 7)) & 1u));
        }
        memset(got, 0xEE, sizeof got);
        memset(par, 0xEE, sizeof par);
        uint32_t nd = 12345;
        bool ok = rf_sniff_pack_14a(framed, (uint32_t)nf, 8, got, sizeof got, par, sizeof par, &nd);
        CHECK(nd == nbits, "nbits %u want %u", nd, nbits);
        CHECK(ok == (flip < 0), "parity ok %d flip %d", ok, flip);
        uint32_t nb = (nbits + 7) / 8;
        for (uint32_t i = 0; i < nb; i++) {
            uint8_t m = (i == nb - 1 && (nbits & 7)) ? (uint8_t)((1u << (nbits & 7)) - 1u) : 0xFF;
            CHECK(got[i] == (data[i] & m), "data byte %u", i);
            uint32_t pb = (par[i >> 3] >> (i & 7)) & 1u;
            uint32_t want = (i < nbits / 8) ? iso14a_odd_parity(data[i]) ^ (flip == (int)i) : 0u;
            CHECK(pb == want, "parity bit %u", i);
        }
    }
    /* trailing group of exactly 8 bits (no parity on air): data kept, counted as an error */
    uint8_t f2[4] = { 0xAB, 0, 0, 0 };
    uint32_t nd = 0;
    CHECK(!rf_sniff_pack_14a(f2, 8, 8, got, sizeof got, par, sizeof par, &nd) && nd == 8 && got[0] == 0xAB &&
          (par[0] & 1u) == 0, "trailing 8 bits");
    /* data_max bound */
    uint8_t d3[10];
    for (int i = 0; i < 10; i++) d3[i] = (uint8_t)(0x40 + i);
    size_t nf = iso14a_frame_bits(d3, 80, true, framed, sizeof framed * 8);
    CHECK(rf_sniff_pack_14a(framed, (uint32_t)nf, 8, got, 4, par, sizeof par, &nd) && nd == 32 &&
          memcmp(got, d3, 4) == 0, "data_max");
    CHECK(rf_sniff_pack_14a(NULL, 10, 8, got, 4, par, 1, &nd) && nd == 0, "NULL framed");
    /* first_bits 0 = 8: the same as an aligned frame */
    uint8_t g0[16];
    CHECK(rf_sniff_pack_14a(framed, (uint32_t)nf, 0, g0, sizeof g0, par, sizeof par, &nd) && nd == 80 &&
          memcmp(g0, d3, 10) == 0, "first_bits 0 = 8");
    test_pack_split();
}

int main(void)
{
    test_init();
    test_layout();
    test_wrap();
    test_full_and_overflow();
    test_truncation();
    test_pack();
    printf("test_sniff_rec: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
