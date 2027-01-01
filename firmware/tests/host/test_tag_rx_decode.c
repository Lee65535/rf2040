// SPDX-License-Identifier: MIT
/* Host tests for src/engine/tag_rx_decode.c (docs/m2a-design.md §4) and the
 * test-only synthesiser tests/host/synth14a_tag.[ch].
 * Link: src/proto/iso14a.c (iso14a_miller_encode, used by the synthesiser)
 * and src/engine/rf_types.c. Framing helpers are local (independent of the
 * M2a iso14a additions). All randomness is xorshift32 with fixed seeds. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"
#include "synth14a_tag.h"
#include "tag_rx_decode.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; if (fails < 60) \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECKM(c, ...) do { checks++; if (!(c)) { fails++; if (fails < 60) { \
    printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c); printf(__VA_ARGS__); \
    printf("\n"); } } } while (0)

#define H5   320u    /* half-bit at 5 ticks/fc */
#define MAXB 1200u   /* framed-bit buffer (>= 66 * 9 = 594) */
#define MAXP 4096u   /* pause buffer */

/* ---- helpers ---------------------------------------------------------- */

static uint32_t rnd(uint32_t *s)
{
    uint32_t x = *s ? *s : 0x12345678u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

static void setbit(uint8_t *b, uint32_t i, unsigned v)
{
    if (v) b[i >> 3] |= (uint8_t)(1u << (i & 7));
    else   b[i >> 3] &= (uint8_t)~(1u << (i & 7));
}
static unsigned getbit(const uint8_t *b, uint32_t i) { return (b[i >> 3] >> (i & 7)) & 1u; }

static unsigned odd_par(uint8_t v)
{
    unsigned ones = 0;
    for (int i = 0; i < 8; i++) ones += (v >> i) & 1u;
    return !(ones & 1u);
}

/* data bits [0, ndata) LSB-first, odd parity after every complete byte
 * (a trailing partial byte has none): PCD bit-oriented / standard frame */
static uint32_t frame_local(const uint8_t *d, uint32_t ndata, uint8_t *bits)
{
    uint32_t k = 0;
    for (uint32_t i = 0; i < ndata; i++) {
        setbit(bits, k++, getbit(d, i));
        if ((i & 7u) == 7u) setbit(bits, k++, odd_par(d[i >> 3]));
    }
    return k;
}

static uint16_t crc_a(const uint8_t *d, size_t n)
{
    uint16_t crc = 0x6363;
    for (size_t i = 0; i < n; i++)
        for (int b = 0; b < 8; b++) {
            unsigned fb = (crc ^ (d[i] >> b)) & 1u;
            crc >>= 1;
            if (fb) crc ^= 0x8408;
        }
    return crc;
}

static bool bits_equal(const uint8_t *a, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        if (getbit(a, i) != getbit(b, i)) return false;
    return true;
}

/* ---- streaming decoder == batch decoder (docs/clk-ratio-design.md §3.1) ----
 * Every rf_tag14a_decode() call in this file goes through dec_both(): it
 * runs the batch decoder (the result the tests check) AND the streaming
 * form rf_tag14a_dec_start/_step/_finish on the same input, and checks the
 * status, every info field and the decoded bits are identical, the words
 * past the decoded bits are 0 and nothing past ceil(max_bits/32) words is
 * written (bits past min(nbits, max_bits) up to the word end are 0 too). So the whole corpus below (hand frames, exhaustive lengths,
 * jitter/drift, splits/merges, violations strict/lenient, off-lattice,
 * degenerate, max_bits overflow, wrap, 30M+ rounding gaps, differential
 * fuzz, garbage) is also the streaming decoder's equivalence corpus. */
#define SW_WORDS 8192u
static uint32_t g_sw[SW_WORDS + 4];
static uint32_t g_scmp[16];   /* comparisons per status */

static rf_status_t dec_both(const uint32_t *t, uint32_t n, const rf_tag14a_cfg_t *c,
                            uint8_t *bits_out, uint32_t max_bits, rf_tag14a_info_t *info)
{
    rf_tag14a_info_t bi;
    const rf_status_t bs = rf_tag14a_decode(t, n, c, bits_out, max_bits, &bi);
    if (info) *info = bi;
    if (t == NULL || n == 0u || max_bits > 32u * SW_WORDS) return bs;
    const uint32_t nw = (max_bits + 31u) / 32u;
    for (uint32_t i = 0; i < 4u; i++) g_sw[nw + i] = 0xDEADBEEFu;
    if (nw) g_sw[nw - 1u] = 0x5A5A5A5Au;   /* must be zeroed by dec_start */
    rf_tag14a_dec_t d;
    rf_tag14a_dec_start(&d, c, bits_out ? g_sw : NULL, max_bits, t[0]);
    for (uint32_t i = 1; i < n; i++) rf_tag14a_dec_step(&d, t[i]);
    rf_tag14a_info_t si;
    memset(&si, 0x77, sizeof si);
    const rf_status_t ss = rf_tag14a_dec_finish(&d, &si);
    bool ok = ss == bs && si.nbits == bi.nbits && si.last_bit_one == bi.last_bit_one &&
              si.sof_tick == bi.sof_tick && si.last_pause_tick == bi.last_pause_tick &&
              si.npauses == bi.npauses && si.violations == bi.violations;
    for (uint32_t i = 0; i < 4u; i++) ok = ok && g_sw[nw + i] == 0xDEADBEEFu;
    if (ok && bits_out && (bs == RF_OK || bs == RF_PARAM || bs == RF_FRAMEERR)) {
        const uint32_t nb = bi.nbits < max_bits ? bi.nbits : max_bits;
        for (uint32_t i = 0; i < nb && ok; i++)
            ok = getbit(bits_out, i) == ((g_sw[i >> 5] >> (i & 31u)) & 1u);
        for (uint32_t i = nb; bs != RF_FRAMEERR && !d.early && i < 32u * nw && ok; i++)
            ok = ((g_sw[i >> 5] >> (i & 31u)) & 1u) == 0u;
    }
    checks++;
    g_scmp[(unsigned)bs & 15u]++;
    if (!ok) {
        fails++;
        if (fails < 60)
            printf("FAIL stream != batch: n %u max_bits %u: batch %s nbits %u np %u viol %u last %d, "
                   "stream %s nbits %u np %u viol %u last %d\n", n, max_bits, rf_status_str(bs),
                   bi.nbits, bi.npauses, bi.violations, bi.last_bit_one, rf_status_str(ss), si.nbits,
                   si.npauses, si.violations, si.last_bit_one);
    }
    return bs;
}
#define rf_tag14a_decode dec_both

static rf_tag14a_cfg_t dcfg(uint32_t flags)
{
    rf_tag14a_cfg_t c = {0, 0, 0, flags};
    return c;
}

/* pauses at the given half indices (SOF = half 0 must be first) */
static uint32_t at_halves(uint32_t base, const uint32_t *hv, uint32_t n, uint32_t *t)
{
    for (uint32_t i = 0; i < n; i++) t[i] = base + hv[i] * H5;
    return n;
}

/* ---- reference decoder (independent arithmetic: uint64 division, slot
 * symbol table, per-slot rule walk) ------------------------------------- */

typedef struct { rf_status_t st; uint32_t nbits, viol, np; bool last1; uint32_t lpt; } ref_t;

static ref_t ref_decode(const uint32_t *t, uint32_t n, uint32_t tpf, uint32_t merge,
                        uint32_t tol, bool lenient, uint32_t max_bits, uint8_t *bits)
{
    ref_t r = {RF_NORESP, 0, 0, 0, false, 0};
    if (n == 0) return r;
    const uint64_t H = 64ull * tpf;
    uint32_t nslots = (uint32_t)((uint64_t)(t[n - 1] - t[0]) / (32u * tpf)) + n + 8u;
    uint8_t *sym = calloc(nslots, 1);   /* per slot: 0 = Y, 1 = Z, 2 = X */
    if (sym == NULL) exit(2);
    uint64_t k = 0;
    uint32_t prev = t[0], np = 1, lastslot = 0;
    r.lpt = t[0];
    unsigned prevbit = 0;   /* SOF counts as logic 0 */
    uint32_t done = 0;      /* slots whose rules were checked */
    for (uint32_t i = 1; i < n; i++) {
        uint32_t d = t[i] - prev;
        if (d < merge) continue;
        np++;
        r.lpt = t[i];
        uint64_t q = ((uint64_t)d + H / 2) / H;
        int64_t dev = (int64_t)d - (int64_t)(q * H);
        if (dev < 0) dev = -dev;
        if ((uint64_t)dev > tol) { r.st = RF_FRAMEERR; goto err; }
        uint64_t kn = k + q;
        if ((kn >> 1) == (k >> 1)) { r.st = RF_FRAMEERR; goto err; }
        if ((kn >> 1) >= nslots) { printf("ref: slot range\n"); exit(2); }
        sym[kn >> 1] = (kn & 1) ? 2 : 1;
        /* walk the rules over the new slots */
        for (uint32_t s = done + 1; s <= (uint32_t)(kn >> 1); s++) {
            unsigned b = sym[s] == 2;
            bool bad = (sym[s] == 0 && prevbit == 0) || (sym[s] == 1 && prevbit == 1);
            if (bad) {
                r.viol++;
                if (!lenient) { r.st = RF_FRAMEERR; goto err; }
            }
            if (s - 1 < max_bits) setbit(bits, s - 1, b);
            prevbit = b;
        }
        done = lastslot = (uint32_t)(kn >> 1);
        k = kn;
        prev = t[i];
    }
    r.np = np;
    if (lastslot == 0) { r.st = RF_NORESP; free(sym); return r; }
    if (sym[lastslot] == 2) { r.nbits = lastslot; r.last1 = true; }
    else { r.nbits = lastslot - 1; r.last1 = lastslot >= 2 && sym[lastslot - 1] == 2; }
    if (r.nbits == 0) { r.last1 = false; r.st = RF_NORESP; free(sym); return r; }
    r.st = r.nbits > max_bits ? RF_PARAM : RF_OK;
    free(sym);
    return r;
err:
    r.np = np;
    free(sym);
    return r;
}

/* ---- round trip harness ---------------------------------------------- */

typedef struct { int ok, err; } tally_t;

/* Synthesise `bits`, decode, compare everything; also via PIO words when
 * via_words. Returns the decode status. */
static rf_status_t roundtrip(const uint8_t *bits, uint32_t nbits, const synth14a_tag_cfg_t *sc,
                             const rf_tag14a_cfg_t *dc, bool via_words, const char *what)
{
    static uint32_t t[MAXP], prim[MAXP], w[MAXP], tq[MAXP], tr[MAXP];
    static uint8_t out[MAXB / 8 + 8];
    synth14a_tag_cfg_t s0 = *sc;
    s0.split_pm = 0;
    uint32_t n = synth14a_tag_pauses(sc, bits, nbits, t, MAXP);
    uint32_t np = synth14a_tag_pauses(&s0, bits, nbits, prim, MAXP);
    CHECKM(n > 0 && np > 0 && n >= np, "%s: synth n=%u np=%u", what, n, np);
    if (n == 0 || np == 0) return RF_PARAM;

    memset(out, 0xA5, sizeof out);
    rf_tag14a_info_t inf;
    rf_status_t st = rf_tag14a_decode(t, n, dc, out, MAXB, &inf);
    CHECKM(st == RF_OK, "%s: nbits=%u status %s (viol %u np %u)", what, nbits,
           rf_status_str(st), inf.violations, inf.npauses);
    if (st != RF_OK) return st;
    CHECKM(inf.nbits == nbits, "%s: nbits %u != %u", what, inf.nbits, nbits);
    CHECKM(bits_equal(out, bits, nbits), "%s: bits differ (nbits %u)", what, nbits);
    if (nbits & 7u)
        CHECKM((out[(nbits - 1) >> 3] >> (nbits & 7u)) == 0, "%s: tail bits not cleared", what);
    CHECKM(inf.last_bit_one == (getbit(bits, nbits - 1) != 0), "%s: last_bit_one", what);
    CHECKM(inf.sof_tick == prim[0], "%s: sof_tick", what);
    CHECKM(inf.last_pause_tick == prim[np - 1], "%s: last_pause_tick %u != %u", what,
           inf.last_pause_tick, prim[np - 1]);
    CHECKM(inf.npauses == np, "%s: npauses %u != %u", what, inf.npauses, np);
    CHECKM(inf.violations == 0, "%s: violations %u", what, inf.violations);

    if (via_words) {
        /* pause SM enabled at E = 1000 ticks before the nominal SOF; the
         * engine's time base is E + sum of intervals (mod 2^32) */
        static uint32_t rel[MAXP];
        const uint32_t E = sc->start_tick - 1000u;
        for (uint32_t i = 0; i < n; i++) rel[i] = t[i] - E;
        synth14a_tag_words(rel, n, w, tq);
        uint32_t acc = E;
        bool same = true;
        for (uint32_t i = 0; i < n; i++) {
            acc += rf_tag_interval_ticks(w[i]);
            tr[i] = acc;
            if (tr[i] - E != tq[i]) same = false;
        }
        CHECKM(same, "%s: words prefix sums != quantised", what);
        for (uint32_t i = 0; i < n; i++) {
            uint32_t e = t[i] - tr[i];
            if (e > 1u) { CHECKM(0, "%s: quantisation error %u at %u", what, e, i); break; }
        }
        memset(out, 0x5A, sizeof out);
        rf_tag14a_info_t i2;
        rf_status_t s2 = rf_tag14a_decode(tr, n, dc, out, MAXB, &i2);
        CHECKM(s2 == RF_OK && i2.nbits == nbits && bits_equal(out, bits, nbits) &&
               i2.last_bit_one == inf.last_bit_one && i2.npauses == np,
               "%s: via words status %s nbits %u", what, rf_status_str(s2), i2.nbits);
    }
    return st;
}

static void rand_bits(uint32_t *seed, uint8_t *b, uint32_t nbits)
{
    memset(b, 0, (nbits + 7) / 8 + 1);
    for (uint32_t i = 0; i < nbits; i++) setbit(b, i, rnd(seed) & 1u);
}

/* ---- tests ------------------------------------------------------------ */

static void test_reqa_hand(void)
{
    /* m2a-design §4.1: REQA 26 -> Z Z X X Y Z X Y | EOF Z Y */
    static const uint32_t hv[] = {0, 2, 5, 7, 10, 13, 16};
    uint32_t t[8];
    uint8_t out[4];
    at_halves(1000, hv, 7, t);
    rf_tag14a_info_t inf;
    rf_status_t st = rf_tag14a_decode(t, 7, NULL, out, 32, &inf);
    CHECK(st == RF_OK);
    CHECK(inf.nbits == 7 && out[0] == 0x26 && !inf.last_bit_one);
    CHECK(inf.sof_tick == 1000 && inf.last_pause_tick == 1000 + 16 * H5);
    CHECK(inf.npauses == 7 && inf.violations == 0);

    /* the synthesiser produces exactly this pattern */
    uint8_t b = 0x26;
    synth14a_tag_cfg_t sc = {1000, 0, 0, 0, 1, 0};
    uint32_t ts[16];
    uint32_t n = synth14a_tag_pauses(&sc, &b, 7, ts, 16);
    CHECK(n == 7 && memcmp(ts, t, sizeof(uint32_t) * 7) == 0);

    /* WUPA 52 -> bits 0100101 (LSB first), last bit 1: no EOF pause */
    b = 0x52;
    n = synth14a_tag_pauses(&sc, &b, 7, ts, 16);
    st = rf_tag14a_decode(ts, n, NULL, out, 7, &inf);
    CHECK(st == RF_OK && inf.nbits == 7 && (out[0] & 0x7F) == 0x52 && inf.last_bit_one);
    CHECK(inf.last_pause_tick == ts[n - 1] && ts[n - 1] == 1000 + 15 * H5); /* X in slot 7 */

    /* info may be NULL */
    CHECK(rf_tag14a_decode(t, 7, NULL, out, 32, NULL) == RF_OK && out[0] == 0x26);
}

static void test_short_frames_exhaustive(void)
{
    /* every 7-bit short frame, and every bit pattern of 1..12 framed bits */
    for (uint32_t len = 1; len <= 12; len++)
        for (uint32_t v = 0; v < (1u << len); v++) {
            uint8_t b[2] = {(uint8_t)v, (uint8_t)(v >> 8)};
            synth14a_tag_cfg_t sc = {50000u + v, 0, 0, 0, v + 1, 0};
            char what[48];
            snprintf(what, sizeof what, "exh len %u v %u", len, v);
            roundtrip(b, len, &sc, NULL, (v & 15u) == 0, what);
        }
}

static void test_standard_frames(void)
{
    uint32_t seed = 0xC0FFEEu;
    static uint8_t d[80], bits[MAXB / 8 + 8];
    for (uint32_t rep = 0; rep < 6; rep++)
        for (uint32_t nb = 1; nb <= ISO14A_MAX_FRAME_BYTES; nb++) {
            for (uint32_t i = 0; i < nb; i++) d[i] = (uint8_t)rnd(&seed);
            if (rep & 1u && nb >= 3) {          /* data + CRC_A */
                uint16_t c = crc_a(d, nb - 2);
                d[nb - 2] = (uint8_t)c;
                d[nb - 1] = (uint8_t)(c >> 8);
            }
            memset(bits, 0, sizeof bits);
            uint32_t nf = frame_local(d, nb * 8u, bits);
            CHECK(nf == nb * 9u);
            synth14a_tag_cfg_t sc = {1000u + rnd(&seed) % 100000u, rep * 8u, 0, 0, rnd(&seed), 0};
            char what[48];
            snprintf(what, sizeof what, "std %u bytes rep %u", nb, rep);
            roundtrip(bits, nf, &sc, NULL, rep < 2, what);
        }
}

static void test_anticollision(void)
{
    /* SEL 93 + NVB 0x20..0x67 with b whole bytes (incl. SEL/NVB) and r bits */
    uint8_t uidcl[5] = {0x04, 0xA1, 0xB2, 0xC3, 0};
    uidcl[4] = (uint8_t)(uidcl[0] ^ uidcl[1] ^ uidcl[2] ^ uidcl[3]);
    for (uint32_t b = 2; b <= 6; b++)
        for (uint32_t r = 0; r < 8; r++) {
            uint8_t d[8] = {0x93, (uint8_t)(0x20u + 16u * (b - 2u) + r)};
            memcpy(d + 2, uidcl, 5);
            uint8_t bits[16] = {0};
            uint32_t ndata = b * 8u + r;
            uint32_t nf = frame_local(d, ndata, bits);
            CHECK(nf == ndata + b);
            synth14a_tag_cfg_t sc = {7777u, 20, 300, 100, b * 8 + r, 0};
            char what[48];
            snprintf(what, sizeof what, "anticoll b %u r %u", b, r);
            roundtrip(bits, nf, &sc, NULL, true, what);
        }
    /* 93 20 explicitly: 18 framed bits, last bit = parity of 0x20 = 0 */
    {
        uint8_t d[2] = {0x93, 0x20}, bits[4] = {0};
        uint32_t nf = frame_local(d, 16, bits);
        uint32_t t[64];
        uint8_t out[4];
        synth14a_tag_cfg_t sc = {100u, 0, 0, 0, 3, 0};
        uint32_t n = synth14a_tag_pauses(&sc, bits, nf, t, 64);
        rf_tag14a_info_t inf;
        CHECK(rf_tag14a_decode(t, n, NULL, out, 18, &inf) == RF_OK);
        CHECK(inf.nbits == 18 && out[0] == 0x93 && getbit(out, 8) == odd_par(0x93));
        CHECK(inf.last_bit_one == (odd_par(0x20) != 0));
    }
    /* SELECT 93 70 UID BCC CRC: 9 bytes, 81 framed bits */
    {
        uint8_t d[9] = {0x93, 0x70};
        memcpy(d + 2, uidcl, 5);
        uint16_t c = crc_a(d, 7);
        d[7] = (uint8_t)c;
        d[8] = (uint8_t)(c >> 8);
        uint8_t bits[16] = {0};
        uint32_t nf = frame_local(d, 72, bits);
        synth14a_tag_cfg_t sc = {0xFFFFF000u, 30, -500, 200, 99, 0};   /* across the wrap */
        roundtrip(bits, nf, &sc, NULL, false, "select");
    }
}

static void test_all_lengths(void)
{
    static uint8_t bits[MAXB / 8 + 8];
    uint32_t seed = 0xBADC0DEu;
    for (uint32_t rep = 0; rep < 8; rep++)
        for (uint32_t len = 1; len <= 200; len++) {
            rand_bits(&seed, bits, len);
            synth14a_tag_cfg_t sc = {200u + rnd(&seed) % 5000u, rep * 5u,
                                     (int32_t)(rnd(&seed) % 1001u) - 500, rep * 40u, rnd(&seed), 0};
            char what[48];
            snprintf(what, sizeof what, "len %u rep %u", len, rep);
            roundtrip(bits, len, &sc, NULL, rep == 0 || rep == 7, what);
        }
}

static void test_jitter_drift(void)
{
    static uint8_t bits[MAXB / 8 + 8];
    uint32_t seed = 0x5EED0001u;
    /* gap deviation <= 2 * jitter + drift <= tol (80): always decodes */
    const int32_t ppms[] = {-500, -250, 0, 250, 500};
    for (uint32_t p = 0; p < 5; p++)
        for (uint32_t rep = 0; rep < 40; rep++) {
            uint32_t len = 1 + rnd(&seed) % ISO14A_MAX_FRAME_BITS;
            rand_bits(&seed, bits, len);
            synth14a_tag_cfg_t sc = {rnd(&seed), 39, ppms[p], 0, rnd(&seed), 0};
            char what[48];
            snprintf(what, sizeof what, "jitter39 ppm %d len %u", ppms[p], len);
            roundtrip(bits, len, &sc, NULL, false, what);
        }
    /* large drift: per-gap tracking survives cumulative error >> tol */
    for (int32_t ppm = -20000; ppm <= 20000; ppm += 5000) {
        rand_bits(&seed, bits, ISO14A_MAX_FRAME_BITS);
        synth14a_tag_cfg_t sc = {1u, 0, ppm, 0, 5, 0};
        char what[48];
        snprintf(what, sizeof what, "drift %d ppm", ppm);
        roundtrip(bits, ISO14A_MAX_FRAME_BITS, &sc, NULL, false, what);
    }
    /* jitter well beyond tol/2: the lattice check must fire somewhere */
    {
        int errs = 0;
        for (uint32_t rep = 0; rep < 50; rep++) {
            rand_bits(&seed, bits, 300);
            synth14a_tag_cfg_t sc = {1000u, 120, 0, 0, rnd(&seed), 0};
            uint32_t t[MAXP];
            uint8_t out[MAXB / 8];
            uint32_t n = synth14a_tag_pauses(&sc, bits, 300, t, MAXP);
            rf_tag14a_info_t inf;
            if (rf_tag14a_decode(t, n, NULL, out, MAXB, &inf) != RF_OK) errs++;
        }
        CHECK(errs > 25);
    }
}

static void test_split(void)
{
    static uint8_t bits[MAXB / 8 + 8];
    uint32_t seed = 0x5917u;
    for (uint32_t pm = 100; pm <= 1000; pm += 300)
        for (uint32_t rep = 0; rep < 60; rep++) {
            uint32_t len = 1 + rnd(&seed) % 300u;
            rand_bits(&seed, bits, len);
            synth14a_tag_cfg_t sc = {rnd(&seed), rep % 25u, (int32_t)(rep * 17u % 1001u) - 500,
                                     pm, rnd(&seed), 0};
            char what[48];
            snprintf(what, sizeof what, "split %u len %u", pm, len);
            roundtrip(bits, len, &sc, NULL, rep < 10, what);
        }
    /* every pause doubled, 1-bit frame "1": SOF, SOF', X, X' */
    {
        uint32_t t[4] = {500, 560, 500 + 3 * H5, 500 + 3 * H5 + 20};
        uint8_t out[1];
        rf_tag14a_info_t inf;
        CHECK(rf_tag14a_decode(t, 4, NULL, out, 1, &inf) == RF_OK);
        CHECK(inf.nbits == 1 && (out[0] & 1) && inf.npauses == 2 &&
              inf.last_pause_tick == 500 + 3 * H5 && inf.last_bit_one);
    }
    /* merge boundary (default 48/fc = 240 ticks): 239 merged, 240 is a pause */
    {
        uint32_t t[3] = {0, 239, 3 * H5};
        uint8_t out[1];
        rf_tag14a_info_t inf;
        CHECK(rf_tag14a_decode(t, 3, NULL, out, 8, &inf) == RF_OK && inf.npauses == 2);
        t[1] = 240;   /* q = 1, dev 80: on the lattice, half 1 = 2nd pause in slot 0 */
        CHECK(rf_tag14a_decode(t, 3, NULL, out, 8, &inf) == RF_FRAMEERR);
        /* custom merge_ticks */
        rf_tag14a_cfg_t c = {0, 100, 0, 0};
        t[1] = 99;
        CHECK(rf_tag14a_decode(t, 3, &c, out, 8, &inf) == RF_OK && inf.npauses == 2);
        t[1] = 100;   /* q = 0, dev 100 > 80: off lattice */
        CHECK(rf_tag14a_decode(t, 3, &c, out, 8, &inf) == RF_FRAMEERR);
    }
}

typedef struct {
    const char *name;
    uint32_t hv[12];
    uint32_t n;
    rf_status_t strict, lenient;
    uint32_t viol;       /* lenient violations */
    uint32_t nbits;      /* lenient nbits (when OK) */
    uint8_t value;       /* lenient bits value (when OK) */
    bool last1;
} vcase_t;

static void test_violations(void)
{
    static const vcase_t vc[] = {
        /* first data bit 0 must be Z: slot 1 Y, slot 2 X -> "01" */
        {"Y first", {0, 5}, 2, RF_FRAMEERR, RF_OK, 1, 2, 0x2, true},
        /* 0 after 0 must be Z: Z, Y, X -> "001" */
        {"Y after Z", {0, 2, 7}, 3, RF_FRAMEERR, RF_OK, 1, 3, 0x4, true},
        /* 0 after 1 must be Y: X, Z, X -> "101" */
        {"Z after X", {0, 3, 4, 7}, 4, RF_FRAMEERR, RF_OK, 1, 3, 0x5, true},
        /* EOF Z directly after X (should be Y): "1", last bit 1 */
        {"EOF Z after X", {0, 3, 4}, 3, RF_FRAMEERR, RF_OK, 1, 1, 0x1, true},
        /* Y Y Y then X: 3 violations -> "0001" */
        {"Y run", {0, 9}, 2, RF_FRAMEERR, RF_OK, 3, 4, 0x8, true},
        /* X Y Y X: second Y violates -> "1001" */
        {"X Y Y X", {0, 3, 9}, 3, RF_FRAMEERR, RF_OK, 1, 4, 0x9, true},
        /* legal X Y Z EOF: "10" + EOF Z: X(3) Y Z(6)? "100": X, Y, Z, EOF Z(8) */
        {"legal 100", {0, 3, 6, 8}, 4, RF_OK, RF_OK, 0, 3, 0x1, false},
        /* legal 10 + EOF: X(3), Y, EOF Z (6) */
        {"legal 10", {0, 3, 6}, 3, RF_OK, RF_OK, 0, 2, 0x1, false},
        /* two in one slot: Z and X in slot 1 */
        {"ZX one slot", {0, 2, 3}, 3, RF_FRAMEERR, RF_FRAMEERR, 0, 0, 0, false},
        /* SOF and X in slot 0 */
        {"slot0 X", {0, 1, 3}, 3, RF_FRAMEERR, RF_FRAMEERR, 0, 0, 0, false},
        /* Z after X then Z: two violations? X(3) Z(4) Z(6): Z after X viol, Z after Z ok -> EOF */
        {"X Z EOF", {0, 3, 4, 6}, 4, RF_FRAMEERR, RF_OK, 1, 2, 0x1, false},
        /* many: Y first, Z after X, Y after Z, EOF: Y(1) X(2)=5, Z(3)=6, Y(4), X(5)=11, Z(6)=12 */
        {"many", {0, 5, 6, 11, 12}, 5, RF_FRAMEERR, RF_OK, 4, 5, 0x12, true},
    };
    for (size_t i = 0; i < sizeof vc / sizeof vc[0]; i++) {
        const vcase_t *v = &vc[i];
        uint32_t t[12];
        uint8_t out[4];
        rf_tag14a_info_t inf;
        at_halves(0xFFFFFE00u, v->hv, v->n, t);   /* straddles 2^32 */
        rf_tag14a_cfg_t cs = dcfg(0), cl = dcfg(RF_TAG14A_LENIENT);
        rf_status_t s = rf_tag14a_decode(t, v->n, &cs, out, 32, &inf);
        CHECKM(s == v->strict, "%s strict: %s", v->name, rf_status_str(s));
        if (v->strict == RF_FRAMEERR && v->lenient == RF_OK)
            CHECKM(inf.violations == 1, "%s strict violations %u", v->name, inf.violations);
        s = rf_tag14a_decode(t, v->n, &cl, out, 32, &inf);
        CHECKM(s == v->lenient, "%s lenient: %s", v->name, rf_status_str(s));
        if (s == RF_OK) {
            CHECKM(inf.violations == v->viol, "%s viol %u", v->name, inf.violations);
            CHECKM(inf.nbits == v->nbits, "%s nbits %u", v->name, inf.nbits);
            CHECKM((out[0] & ((1u << v->nbits) - 1u)) == v->value, "%s value %02x", v->name, out[0]);
            CHECKM(inf.last_bit_one == v->last1, "%s last1", v->name);
            CHECKM(inf.last_pause_tick == t[v->n - 1] && inf.sof_tick == t[0], "%s ticks", v->name);
        }
    }
}

static void test_off_lattice(void)
{
    /* 1-bit frame "1": SOF, X at half 3; move the X by e */
    for (int32_t e = -200; e <= 200; e++) {
        uint32_t t[2] = {7, 7u + 3u * H5 + (uint32_t)e};
        uint8_t out[1];
        rf_tag14a_info_t inf;
        rf_status_t s = rf_tag14a_decode(t, 2, NULL, out, 8, &inf);
        rf_status_t want;
        if (e >= -80 && e <= 80) want = RF_OK;
        else if (e >= 160) want = RF_FRAMEERR;   /* q = 4: Y in slot 1 (strict) then Z */
        else want = RF_FRAMEERR;
        CHECKM(s == want, "e=%d: %s", e, rf_status_str(s));
    }
    /* mid-frame: displace one pause of a 40-bit frame by +-tol and +-(tol+1) */
    static uint8_t bits[8];
    uint32_t seed = 0x0FF1u;
    for (uint32_t rep = 0; rep < 30; rep++) {
        rand_bits(&seed, bits, 40);
        uint32_t t[128];
        synth14a_tag_cfg_t sc = {9000u, 0, 0, 0, 1, 0};
        uint32_t n = synth14a_tag_pauses(&sc, bits, 40, t, 128);
        uint32_t j = 1 + rnd(&seed) % (n - 1);
        static const int32_t ds[] = {80, -80, 81, -81, 159, -159};
        for (int z = 0; z < 6; z++) {
            uint32_t tt[128];
            memcpy(tt, t, n * sizeof *t);
            tt[j] += (uint32_t)ds[z];
            uint8_t out[8];
            rf_tag14a_info_t inf;
            rf_status_t s = rf_tag14a_decode(tt, n, NULL, out, 64, &inf);
            if (z < 2)
                CHECKM(s == RF_OK && inf.nbits == 40 && bits_equal(out, bits, 40),
                       "displace %d ok: %s", ds[z], rf_status_str(s));
            else
                CHECKM(s == RF_FRAMEERR, "displace %d: %s", ds[z], rf_status_str(s));
        }
    }
    /* custom tolerance */
    {
        rf_tag14a_cfg_t c = {0, 0, 10, 0};
        uint32_t t[2] = {0, 3 * H5 + 10};
        uint8_t out[1];
        CHECK(rf_tag14a_decode(t, 2, &c, out, 8, NULL) == RF_OK);
        t[1] = 3 * H5 - 11;
        CHECK(rf_tag14a_decode(t, 2, &c, out, 8, NULL) == RF_FRAMEERR);
    }
}

static void test_degenerate(void)
{
    uint32_t t[4] = {123, 123 + 2 * H5, 0, 0};
    uint8_t out[2] = {0x77, 0x77};
    rf_tag14a_info_t inf;
    memset(&inf, 0xEE, sizeof inf);
    CHECK(rf_tag14a_decode(t, 0, NULL, out, 16, &inf) == RF_NORESP);
    CHECK(inf.nbits == 0 && inf.npauses == 0 && inf.violations == 0 && !inf.last_bit_one &&
          inf.sof_tick == 0 && inf.last_pause_tick == 0);
    CHECK(rf_tag14a_decode(t, 1, NULL, out, 16, &inf) == RF_NORESP);    /* SOF only */
    CHECK(inf.npauses == 1 && inf.nbits == 0 && inf.sof_tick == 123);
    CHECK(rf_tag14a_decode(t, 2, NULL, out, 16, &inf) == RF_NORESP);    /* SOF + EOF */
    CHECK(inf.npauses == 2 && inf.nbits == 0 && !inf.last_bit_one &&
          inf.last_pause_tick == 123 + 2 * H5);
    uint32_t t2[3] = {123, 150, 123 + 2 * H5};                        /* split SOF + EOF */
    CHECK(rf_tag14a_decode(t2, 3, NULL, out, 16, &inf) == RF_NORESP && inf.npauses == 2);
    CHECK(rf_tag14a_decode(NULL, 2, NULL, out, 16, &inf) == RF_PARAM && inf.nbits == 0);
    CHECK(rf_tag14a_decode(t, 2, NULL, NULL, 16, &inf) == RF_PARAM);
    CHECK(rf_tag14a_decode(NULL, 0, NULL, out, 16, &inf) == RF_PARAM);
    rf_tag14a_cfg_t c = {(1u << 20) + 1u, 0, 0, 0};
    CHECK(rf_tag14a_decode(t, 2, &c, out, 16, &inf) == RF_PARAM);
    c.ticks_per_fc = 1u << 20;
    uint32_t t3[2] = {0, 3u * 64u * (1u << 20)};
    CHECK(rf_tag14a_decode(t3, 2, &c, out, 16, &inf) == RF_OK && inf.nbits == 1);
    CHECK(out[1] == 0x77);
    /* half-index overflow: tpf 1 (H = 64), every gap 0xFFFFFFC0 = (2^26 - 1)
     * halves (odd: X). 64 gaps fit in 32 bits, the 65th overflows -> RF_PARAM
     * with nbits = the slot reached before it. */
    {
        static uint32_t tw[80];
        for (uint32_t i = 0; i < 80; i++) tw[i] = i * 0xFFFFFFC0u;
        rf_tag14a_cfg_t cw = {1, 0, 32, RF_TAG14A_LENIENT};
        uint8_t ob[4] = {0, 0, 0, 0xCC};
        CHECK(rf_tag14a_decode(tw, 80, &cw, ob, 24, &inf) == RF_PARAM);
        CHECK(inf.npauses == 66 && inf.nbits == (uint32_t)((64ull * 0x3FFFFFFull) >> 1));
        CHECK(inf.last_pause_tick == tw[65] && ob[3] == 0xCC);
        /* 64 gaps fit; half 64 * (2^26 - 1) is even: EOF Z after a Y */
        CHECK(rf_tag14a_decode(tw, 65, &cw, ob, 24, &inf) == RF_PARAM);
        CHECK(inf.npauses == 65 && inf.nbits == (uint32_t)((64ull * 0x3FFFFFFull) >> 1) - 1u &&
              !inf.last_bit_one);
    }
}

static void test_max_bits(void)
{
    uint32_t seed = 0x3A3Au;
    static uint8_t bits[MAXB / 8 + 8];
    for (uint32_t len = 1; len <= 70; len++)
        for (uint32_t last = 0; last < 2; last++) {
            rand_bits(&seed, bits, len);
            setbit(bits, len - 1, last);
            uint32_t t[256];
            synth14a_tag_cfg_t sc = {44u, 0, 0, 0, 1, 0};
            uint32_t n = synth14a_tag_pauses(&sc, bits, len, t, 256);
            uint8_t buf[16];
            rf_tag14a_info_t inf;
            /* exact fit: buffer of (len+7)/8 bytes, canary after it */
            memset(buf, 0xCC, sizeof buf);
            uint32_t nb = (len + 7) / 8;
            rf_status_t s = rf_tag14a_decode(t, n, NULL, buf, len, &inf);
            CHECKM(s == RF_OK && inf.nbits == len && bits_equal(buf, bits, len),
                   "fit len %u", len);
            CHECKM(buf[nb] == 0xCC && buf[nb + 1] == 0xCC, "fit canary len %u", len);
            /* one short */
            memset(buf, 0xCC, sizeof buf);
            s = rf_tag14a_decode(t, n, NULL, buf, len - 1, &inf);
            CHECKM(s == RF_PARAM && inf.nbits == len,
                   "short len %u: %s nbits %u", len, rf_status_str(s), inf.nbits);
            bool can = true;
            for (uint32_t i = (len - 1 + 7) / 8; i < sizeof buf; i++)
                if (buf[i] != 0xCC) can = false;
            CHECKM(can, "short canary len %u", len);
            CHECKM(len == 1 || bits_equal(buf, bits, len - 1), "short prefix len %u", len);
        }
    /* max_bits 0 */
    uint32_t t[2] = {0, 3 * H5};
    uint8_t b = 0xCC;
    rf_tag14a_info_t inf;
    CHECK(rf_tag14a_decode(t, 2, NULL, &b, 0, &inf) == RF_PARAM && inf.nbits == 1 && b == 0xCC);
}

static void test_wrap(void)
{
    static uint8_t bits[MAXB / 8 + 8];
    uint32_t seed = 0xFEEDu;
    for (uint32_t off = 0; off < 400000u; off += 4999u) {
        uint32_t len = 1 + rnd(&seed) % 594u;
        rand_bits(&seed, bits, len);
        synth14a_tag_cfg_t sc = {0u - off, 20, (int32_t)(off % 1001u) - 500, 150, rnd(&seed), 0};
        char what[48];
        snprintf(what, sizeof what, "wrap off %u len %u", off, len);
        roundtrip(bits, len, &sc, NULL, true, what);
    }
}

/* Lattice rounding, exhaustively through the public API: SOF at base, one
 * pause d ticks later. Expected outcome from a uint64-division model. */
static void check_one_gap(uint32_t base, uint32_t d, uint32_t tpf, bool lenient)
{
    const uint64_t H = 64ull * tpf;
    uint32_t t[2] = {base, base + d};
    uint8_t out[2] = {0, 0};
    rf_tag14a_info_t inf;
    rf_tag14a_cfg_t c = {tpf, 0, lenient ? 32u * tpf : 0u, lenient ? RF_TAG14A_LENIENT : 0u};
    rf_status_t s = rf_tag14a_decode(t, 2, &c, out, 8, &inf);
    uint32_t merge = 48u * tpf, tol = lenient ? 32u * tpf : 16u * tpf;
    rf_status_t want;
    uint32_t wbits = 0, wviol = 0;
    bool wlast = false;
    if (d < merge) {
        want = RF_NORESP;
    } else {
        uint64_t q = ((uint64_t)d + H / 2) / H;
        int64_t dev = (int64_t)d - (int64_t)(q * H);
        if (dev < 0) dev = -dev;
        uint64_t sl = q >> 1;
        if ((uint64_t)dev > tol || sl == 0) {
            want = RF_FRAMEERR;
        } else if (q & 1) {
            wbits = (uint32_t)sl; wlast = true; wviol = (uint32_t)sl - 1;
            want = !lenient && wviol ? RF_FRAMEERR : (wbits > 8 ? RF_PARAM : RF_OK);
        } else {
            wbits = (uint32_t)sl - 1; wviol = (uint32_t)sl - 1;
            want = !lenient && wviol ? RF_FRAMEERR : (wbits == 0 ? RF_NORESP :
                                                       wbits > 8 ? RF_PARAM : RF_OK);
        }
        if (want == RF_FRAMEERR && !lenient && wviol && (uint64_t)dev <= tol && sl) {
            wbits = 0; wlast = false; wviol = 1;   /* strict: stops at the first violation */
        }
    }
    checks++;
    bool ok = s == want;
    if (ok && (want == RF_OK || want == RF_PARAM))
        ok = inf.nbits == wbits && inf.last_bit_one == wlast && inf.violations == wviol;
    if (ok && want == RF_OK)
        ok = (out[0] & ((1u << wbits) - 1u)) == (wlast ? 1u << (wbits - 1) : 0u);
    if (ok && want == RF_FRAMEERR && wviol)
        ok = inf.violations == 1;
    if (!ok) {
        fails++;
        if (fails < 60)
            printf("FAIL gap d=%u tpf=%u lenient=%d: got %s nbits %u last %d viol %u, want %s "
                   "nbits %u last %d viol %u\n", d, tpf, lenient, rf_status_str(s), inf.nbits,
                   inf.last_bit_one, inf.violations, rf_status_str(want), wbits, wlast, wviol);
    }
}

static void test_rounding_exhaustive(void)
{
    int f0 = fails;
    /* tpf 5: every d < 2^22 (13107 halves: fast path d < 8H and the long
     * division far beyond any frame), strict and lenient */
    for (uint32_t d = 0; d < (1u << 22); d++) {
        check_one_gap(0xFFFFF000u, d, 5, false);
        check_one_gap(0x00000010u, d, 5, true);
    }
    /* other tick rates */
    static const uint32_t tpfs[] = {1, 2, 3, 4, 6, 7, 13, 25, 100};
    for (size_t i = 0; i < sizeof tpfs / sizeof tpfs[0]; i++)
        for (uint32_t d = 0; d < (1u << 18); d++) {
            check_one_gap(77u, d, tpfs[i], false);
            check_one_gap(77u, d, tpfs[i], true);
        }
    /* every lattice point of the whole uint32 range at tpf 5: the point
     * itself and both rounding boundaries around it (q*H - H/2 is the tie
     * that rounds up to q, q*H + H/2 - 1 the last value rounding down to q);
     * the values in between are covered by the exhaustive range above for
     * small q and are monotone in the algorithm */
    for (uint64_t q = 0; q * 320u <= 0xFFFFFFFFull + 160u; q++) {
        static const int32_t o[] = {-160, 0, 159};
        for (int z = 0; z < 3; z++) {
            int64_t d = (int64_t)(q * 320u) + o[z];
            if (d < 0 || d > 0xFFFFFFFFll) continue;
            check_one_gap(0, (uint32_t)d, 5, true);
        }
    }
    /* random d over the full range, several tpf incl. the maximum */
    uint32_t seed = 0xD1CEu;
    static const uint32_t tp2[] = {5, 1, 7, 1000, 65537, 1u << 20};
    for (size_t i = 0; i < sizeof tp2 / sizeof tp2[0]; i++)
        for (int r = 0; r < 400000; r++) {
            uint32_t d = rnd(&seed);
            check_one_gap(rnd(&seed), d, tp2[i], (r & 1) != 0);
        }
    printf("rounding: exhaustive/sampled gap checks %s\n", fails == f0 ? "ok" : "FAILED");
}

/* Differential fuzz against the reference decoder: legal frames perturbed
 * by dropped / inserted / moved pauses, strict and lenient. */
static void test_fuzz_reference(void)
{
    static uint8_t bits[MAXB / 8 + 8], out[MAXB / 8 + 8], rout[MAXB / 8 + 8];
    static uint32_t t[MAXP], u[MAXP];
    uint32_t seed = 0xF022u;
    for (int rep = 0; rep < 60000; rep++) {
        uint32_t len = 1 + rnd(&seed) % 120u;
        rand_bits(&seed, bits, len);
        synth14a_tag_cfg_t sc = {rnd(&seed), rnd(&seed) % 60u, (int32_t)(rnd(&seed) % 2001u) - 1000,
                                 rnd(&seed) % 200u, rnd(&seed), 0};
        uint32_t n = synth14a_tag_pauses(&sc, bits, len, t, MAXP);
        uint32_t m = 0;
        uint32_t mode = rnd(&seed) % 4u;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t r = rnd(&seed) % 100u;
            if (i && mode >= 1 && r < 4) continue;                         /* drop */
            u[m++] = t[i];
            if (mode >= 2 && r >= 96 && i + 1 < n)                         /* insert */
                u[m++] = t[i] + (uint32_t)(rnd(&seed) % (t[i + 1] - t[i] + 1));
            if (mode == 3 && r >= 50 && r < 53)                            /* move */
                u[m - 1] += (uint32_t)(rnd(&seed) % 400u) - 200u;
        }
        /* keep the list non-decreasing (decoder precondition) */
        for (uint32_t i = 1; i < m; i++)
            if ((int32_t)(u[i] - u[i - 1]) < 0) u[i] = u[i - 1];
        bool len_ok = (u[m - 1] - u[0]) < 2000000u;
        if (!len_ok) continue;
        uint32_t maxb = (rnd(&seed) & 1u) ? MAXB : 1 + rnd(&seed) % 130u;
        uint32_t tpf = (rnd(&seed) % 8u) ? 5u : 4u + rnd(&seed) % 3u;
        uint32_t merge = (rnd(&seed) & 3u) ? 0u : 50u + rnd(&seed) % 300u;
        uint32_t tol = (rnd(&seed) & 3u) ? 0u : 10u + rnd(&seed) % 150u;
        bool len_flag = rnd(&seed) & 1u;
        rf_tag14a_cfg_t c = {tpf == 5 ? 0u : tpf, merge, tol, len_flag ? RF_TAG14A_LENIENT : 0u};
        uint32_t em = merge ? merge : 48u * tpf, et = tol ? tol : 16u * tpf;
        rf_tag14a_info_t inf;
        memset(out, 0, sizeof out);
        memset(rout, 0, sizeof rout);
        rf_status_t s = rf_tag14a_decode(u, m, &c, out, maxb, &inf);
        ref_t r = ref_decode(u, m, tpf, em, et, len_flag, maxb, rout);
        bool ok = s == r.st && inf.npauses == r.np;
        if (ok && s != RF_FRAMEERR)
            ok = inf.violations == r.viol && inf.last_pause_tick == r.lpt;
        if (ok && (s == RF_OK || s == RF_PARAM))
            ok = inf.nbits == r.nbits && inf.last_bit_one == r.last1;
        if (ok && s == RF_OK)
            ok = bits_equal(out, rout, r.nbits);
        if (ok && s == RF_PARAM)
            ok = bits_equal(out, rout, maxb);
        if (ok && s == RF_FRAMEERR)
            ok = inf.violations == r.viol && inf.last_pause_tick == r.lpt;
        checks++;
        if (!ok) {
            fails++;
            if (fails < 60)
                printf("FAIL fuzz rep %d: got %s nbits %u viol %u np %u, ref %s nbits %u viol %u np %u\n",
                       rep, rf_status_str(s), inf.nbits, inf.violations, inf.npauses,
                       rf_status_str(r.st), r.nbits, r.viol, r.np);
        }
    }
}

/* Fully random timestamp lists: no crash, no write past max_bits. */
static void test_garbage(void)
{
    uint32_t seed = 0x6A6Au;
    static uint32_t t[300];
    uint8_t buf[40];
    for (int rep = 0; rep < 200000; rep++) {
        uint32_t n = rnd(&seed) % 300u;
        uint32_t acc = rnd(&seed);
        uint32_t scale = 1u << (rnd(&seed) % 14u);
        for (uint32_t i = 0; i < n; i++) {
            acc += rnd(&seed) % scale;
            t[i] = (rep & 7) ? acc : rnd(&seed);
        }
        uint32_t maxb = rnd(&seed) % 257u;
        memset(buf, 0xCC, sizeof buf);
        rf_tag14a_cfg_t c = dcfg(rnd(&seed) & 1u);
        rf_tag14a_info_t inf;
        rf_status_t s = rf_tag14a_decode(t, n, &c, buf, maxb, &inf);
        bool ok = true;
        for (uint32_t i = (maxb + 7) / 8; i < sizeof buf; i++)
            if (buf[i] != 0xCC) ok = false;
        if (s == RF_OK) ok = ok && inf.nbits >= 1 && inf.nbits <= maxb;
        if (!ok) { CHECKM(0, "garbage rep %d", rep); break; }
    }
    checks++;
}

static void test_words(void)
{
    /* quantisation rules of synth14a_tag_words */
    uint32_t seed = 0x3030u;
    static uint32_t t[1000], w[1000], q[1000];
    for (int rep = 0; rep < 2000; rep++) {
        uint32_t n = 1 + rnd(&seed) % 1000u;
        uint32_t acc = rnd(&seed) % 100u;
        for (uint32_t i = 0; i < n; i++) {
            uint32_t r = rnd(&seed);
            acc += (r & 3u) == 0 ? r % 8u : r % 3000u;   /* incl. intervals < 5 */
            if ((r & 0xFF) == 7) acc -= 3;               /* occasional step back */
            t[i] = acc;
        }
        CHECK(synth14a_tag_words(t, n, w, q) == n);
        uint32_t prev = 0, sum = 0;
        bool ok = true;
        for (uint32_t i = 0; i < n; i++) {
            sum += rf_tag_interval_ticks(w[i]);
            int32_t iv = (int32_t)(t[i] - prev);
            if (sum != q[i]) ok = false;
            if (((q[i] - prev) & 1u) == 0 || q[i] - prev < 5u) ok = false;
            if (iv >= 5 && !(q[i] == t[i] || q[i] == t[i] - 1)) ok = false;
            if (iv < 5 && q[i] != prev + 5u) ok = false;
            prev = q[i];
        }
        if (!ok) { CHECKM(0, "words rep %d", rep); break; }
    }
    checks++;
    /* NULL ticks_quantised is allowed */
    uint32_t tt[2] = {100, 740}, ww[2];
    CHECK(synth14a_tag_words(tt, 2, ww, NULL) == 2 && ww[0] == 47 && ww[1] == 318);
}

static void test_synth(void)
{
    /* jitter bounds, drift scaling, split placement vs a clean run */
    static uint8_t bits[80];
    static uint32_t a[MAXP], b[MAXP], c[MAXP];
    uint32_t seed = 0x7777u;
    for (int rep = 0; rep < 200; rep++) {
        uint32_t len = 1 + rnd(&seed) % 594u;
        rand_bits(&seed, bits, len);
        uint32_t j = rnd(&seed) % 100u;
        int32_t ppm = (int32_t)(rnd(&seed) % 2001u) - 1000;
        synth14a_tag_cfg_t clean = {1000, 0, 0, 0, 1, 0}, jit = {1000, j, ppm, 0, rnd(&seed), 0};
        synth14a_tag_cfg_t spl = jit;
        spl.split_pm = 1 + rnd(&seed) % 1000u;
        uint32_t na = synth14a_tag_pauses(&clean, bits, len, a, MAXP);
        uint32_t nb = synth14a_tag_pauses(&jit, bits, len, b, MAXP);
        uint32_t nc = synth14a_tag_pauses(&spl, bits, len, c, MAXP);
        bool ok = na == nb && na > 0 && a[0] == 1000;
        for (uint32_t i = 0; ok && i < na; i++) {
            if ((a[i] - 1000u) % SYNTH14A_TAG_MILLER_TICKS) ok = false;
            int64_t nom = (int64_t)(a[i] - 1000u);
            int64_t dr = (nom * (1000000 + ppm) + (nom >= 0 ? 500000 : -500000)) / 1000000;
            int64_t e = (int64_t)(int32_t)(b[i] - 1000u) - dr;
            if (e < -(int64_t)j || e > (int64_t)j) ok = false;
        }
        /* split run = clean-jitter run with duplicates 20..60 after their primary */
        uint32_t k = 0;
        for (uint32_t i = 0; ok && i < nc; i++) {
            if (k < nb && c[i] == b[k]) { k++; continue; }
            uint32_t g = c[i] - c[i - 1];
            if (i == 0 || g < 20 || g > 60) ok = false;
        }
        ok = ok && k == nb;
        if (!ok) { CHECKM(0, "synth rep %d", rep); break; }
    }
    checks++;
    /* max too small */
    uint8_t b0 = 0x26;
    synth14a_tag_cfg_t sc = {0, 0, 0, 0, 1, 0};
    uint32_t tt[8];
    CHECK(synth14a_tag_pauses(&sc, &b0, 7, tt, 6) == 0);
    CHECK(synth14a_tag_pauses(&sc, &b0, 7, tt, 7) == 7);
}

/* The engine's use of the streaming form: max_bits = ISO14A_MAX_FRAME_BITS,
 * default cfg, frames of every length with jitter, drift and split
 * re-reports (merged), plus random violations (a pause dropped / added),
 * and frames longer than max_bits (RF_PARAM): all through dec_both(). */
static void test_stream_engine_like(void)
{
    static uint8_t bits[MAXB / 8 + 8], out[MAXB / 8 + 8];
    static uint32_t t[MAXP];
    uint32_t seed = 0x5EA3u;
    for (int rep = 0; rep < 40000; rep++) {
        const uint32_t len = 1u + rnd(&seed) % 700u;   /* > 594: too long */
        rand_bits(&seed, bits, len);
        synth14a_tag_cfg_t sc = {rnd(&seed), rnd(&seed) % 40u, (int32_t)(rnd(&seed) % 2001u) - 1000,
                                 rnd(&seed) % 600u, rnd(&seed), 0};
        uint32_t n = synth14a_tag_pauses(&sc, bits, len, t, MAXP);
        if (n == 0) continue;
        const uint32_t r = rnd(&seed) % 8u;
        if (r == 0 && n > 3) {                           /* drop one */
            const uint32_t k = 1u + rnd(&seed) % (n - 1u);
            memmove(&t[k], &t[k + 1], (n - k - 1u) * sizeof t[0]);
            n--;
        } else if (r == 1 && n > 2 && n < MAXP) {        /* add one between two */
            const uint32_t k = 1u + rnd(&seed) % (n - 1u);
            memmove(&t[k + 1], &t[k], (n - k) * sizeof t[0]);
            t[k] = t[k - 1] + (t[k + 1] - t[k - 1]) / 2u;
            n++;
        }
        rf_tag14a_cfg_t c = dcfg((rnd(&seed) & 3u) == 0 ? RF_TAG14A_LENIENT : 0u);
        rf_tag14a_info_t inf;
        (void)rf_tag14a_decode(t, n, &c, out, ISO14A_MAX_FRAME_BITS, &inf);
    }
}

int main(void)
{
    test_reqa_hand();
    test_short_frames_exhaustive();
    test_standard_frames();
    test_anticollision();
    test_all_lengths();
    test_jitter_drift();
    test_split();
    test_violations();
    test_off_lattice();
    test_degenerate();
    test_max_bits();
    test_wrap();
    test_words();
    test_synth();
    test_fuzz_reference();
    test_garbage();
    test_rounding_exhaustive();
    test_stream_engine_like();
    printf("stream == batch: %u OK, %u NORESP, %u FRAMEERR, %u PARAM comparisons\n", g_scmp[RF_OK],
           g_scmp[RF_NORESP], g_scmp[RF_FRAMEERR], g_scmp[RF_PARAM]);
    CHECK(g_scmp[RF_OK] > 100000u && g_scmp[RF_NORESP] > 100u && g_scmp[RF_FRAMEERR] > 100000u &&
          g_scmp[RF_PARAM] > 1000u);
    printf("test_tag_rx_decode: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
