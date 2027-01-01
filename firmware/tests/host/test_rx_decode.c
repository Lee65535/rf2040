// SPDX-License-Identifier: MIT
/* Host tests for src/engine/rx_decode.c (m1-design §3.3/§4; BEH-CAP-1,
 * BEH-CAP-5, behaviors.md §6.3) on synthetic captures (synth14a.c).
 * Framing helpers are local so this test does not depend on iso14a.c.
 *
 * Clock ratio (docs/clk-ratio-design.md §4): the decoder takes cycles_per_fc
 * at run time, so every case runs at BOTH 25 and 10 clk_sys per 1/fc
 * (independent of the build's RF_SYS_PER_FC). Times that are physical
 * (jitter, edge phase, start, tail) are written as clk_sys at ratio 25 and
 * scaled with CY() -- the same fraction of 1/fc at every ratio. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rx_decode.h"
#include "synth14a.h"

static int checks, fails;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint32_t g_cpf = 25u;   /* clk_sys per 1/fc of the current pass */
#define CPF  g_cpf
#define P_SC (16u * CPF)   /* subcarrier period, cycles */
/* x clk_sys at ratio 25 -> the same time at the current ratio (rounded) */
#define CY(x) ((uint32_t)(((uint64_t)(x) * CPF + 12u) / 25u))
#define MAXB 1200u
#define MAXW 20000u

/* ---- local ISO 14443-3 framing (independent of src/proto) ------------ */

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

static void setbit(uint8_t *bits, uint32_t i, unsigned v)
{
    if (v) bits[i >> 3] |= (uint8_t)(1u << (i & 7));
    else   bits[i >> 3] &= (uint8_t)~(1u << (i & 7));
}
static unsigned getbit(const uint8_t *bits, uint32_t i) { return (bits[i >> 3] >> (i & 7)) & 1u; }

/* bytes -> bits LSB-first with odd parity after each byte */
static uint32_t frame_par(const uint8_t *d, size_t n, uint8_t *bits)
{
    uint32_t k = 0;
    for (size_t i = 0; i < n; i++) {
        unsigned ones = 0;
        for (int b = 0; b < 8; b++) {
            unsigned v = (d[i] >> b) & 1u;
            ones += v;
            setbit(bits, k++, v);
        }
        setbit(bits, k++, !(ones & 1u));
    }
    return k;
}

/* ---- harness ---------------------------------------------------------- */

static rf_rx_cfg_t rxcfg(void)
{
    rf_rx_cfg_t c = {2, 5, CPF, 2, 0, 0, 0}; /* count_offset 5: arbitrary test value */
    return c;
}

static synth14a_cfg_t syncfg(uint32_t seed)
{
    synth14a_cfg_t s;
    memset(&s, 0, sizeof s);
    s.count_cycles = 2;
    s.count_offset = 5;
    s.cycles_per_fc = CPF;
    s.start_cycle = CY(3000);
    s.edge_phase = CY(100);
    s.tail_cycles = CY(20000);
    s.seed = seed;
    return s;
}

typedef struct {
    rf_status_t st;
    rf_rx14a_info_t info;
    int bits_ok;
    long sof_err;
} res_t;

static uint32_t g_words[MAXW], g_edges[MAXW];
static uint8_t g_halves[2 * MAXB + 8], g_out[MAXB / 8 + 8];

static res_t run(const synth14a_cfg_t *s, const rf_rx_cfg_t *c, const uint8_t *bits,
                 uint32_t nbits, int32_t coll)
{
    res_t r;
    memset(&r, 0, sizeof r);
    uint32_t nh = synth14a_halves(bits, nbits, coll, g_halves, sizeof g_halves);
    uint32_t endc = 0;
    uint32_t nw = synth14a_words(s, g_halves, nh, g_words, MAXW, &endc, NULL);
    uint32_t ne = rf_rx_edges(g_words, nw, c, g_edges);
    if (ne != nw) { r.st = RF_PARAM; return r; }
    memset(g_out, 0xA5, sizeof g_out);
    r.st = rf_rx14a_decode(g_edges, ne, c, g_out, MAXB, &r.info);
    r.bits_ok = r.info.nbits == nbits;
    for (uint32_t i = 0; r.bits_ok && i < nbits; i++)
        if ((int32_t)i != coll && getbit(g_out, i) != getbit(bits, i))
            r.bits_ok = 0;
    r.sof_err = (long)r.info.sof_cycle - (long)s->start_cycle;
    return r;
}

static int good(const res_t *r, int32_t coll)
{
    rf_status_t want = coll >= 0 ? RF_COLLISION : RF_OK;
    return r->st == want && r->bits_ok && r->info.coll_bit == coll &&
           labs(r->sof_err) <= (long)P_SC;
}

static uint32_t random_bits(uint32_t *rng, uint8_t *bits, uint32_t nbits)
{
    for (uint32_t i = 0; i < nbits; i++)
        setbit(bits, i, synth14a_rand(rng) & 1u);
    return nbits;
}

/* ---- tests ------------------------------------------------------------ */

static void test_edges(void)
{
    rf_rx_cfg_t c = rxcfg();
    uint32_t w[3] = {10, 0, 3}, e[3];
    CHECK(rf_rx_edges(w, 3, &c, e) == 3);
    CHECK(e[0] == 25 && e[1] == 30 && e[2] == 41);
    CHECK(rf_rx_edges(w, 3, &c, w) == 3); /* in place */
    CHECK(w[0] == 25 && w[1] == 30 && w[2] == 41);
    uint32_t big[2] = {0xFFFFFFFFu, 0xFFFFFFFFu};
    CHECK(rf_rx_edges(big, 2, &c, e) == 0); /* 2*(2^32-1)+5 does not fit */
    rf_rx_cfg_t c1 = {1, 0, CPF, 2, 0, 0, 0};
    CHECK(rf_rx_edges(big, 2, &c1, e) == 1 && e[0] == 0xFFFFFFFFu);
    CHECK(rf_rx_edges(NULL, 2, &c, e) == 0);
}

static void test_atqa(void)
{
    const uint8_t atqa[2] = {0x44, 0x00};
    uint8_t bits[8] = {0};
    uint32_t nb = frame_par(atqa, 2, bits);
    CHECK(nb == 18);
    /* 0x44 LSB-first 00100010, P=1 (two ones), 0x00, P=1 */
    static const uint8_t exp[18] = {0,0,1,0,0,0,1,0,1, 0,0,0,0,0,0,0,0,1};
    for (int i = 0; i < 18; i++) CHECK(getbit(bits, (uint32_t)i) == exp[i]);
    rf_rx_cfg_t c = rxcfg();
    synth14a_cfg_t s = syncfg(1);
    res_t r = run(&s, &c, bits, nb, -1);
    CHECK(good(&r, -1));
    CHECK(r.st == RF_OK && r.info.nbits == 18 && r.info.coll_bit == -1);
    printf("  ATQA 44 00: %s nbits=%u sof=%u (true %u, phase %u)\n", rf_status_str(r.st),
           (unsigned)r.info.nbits, (unsigned)r.info.sof_cycle, (unsigned)s.start_cycle,
           (unsigned)s.edge_phase);
    /* every edge phase and several start offsets, clean and +-1.2/fc jitter */
    int bad = 0, n = 0;
    long worst = 0;
    for (uint32_t ph = 0; ph < P_SC; ph += 5)
        for (uint32_t st = 0; st < 3; st++) {
            s = syncfg(ph * 7 + st + 1);
            s.edge_phase = ph;
            s.start_cycle = CY(40 + st * 1234);
            s.jitter = st == 2 ? CY(30) : 0;
            r = run(&s, &c, bits, nb, -1);
            n++;
            if (!good(&r, -1)) bad++;
            if (labs(r.sof_err) > worst) worst = labs(r.sof_err);
        }
    CHECK(bad == 0);
    printf("  ATQA over %d phase/start/jitter cases: %d bad, worst |sof err| = %ld cycles (P=%u)\n",
           n, bad, worst, (unsigned)P_SC);
}

static void test_sak_ack(void)
{
    rf_rx_cfg_t c = rxcfg();
    uint8_t sak[3] = {0x08};
    uint16_t crc = crc_a(sak, 1);
    sak[1] = (uint8_t)crc;
    sak[2] = (uint8_t)(crc >> 8);
    CHECK(crc_a(sak, 3) == 0);
    uint8_t bits[8] = {0};
    uint32_t nb = frame_par(sak, 3, bits);
    synth14a_cfg_t s = syncfg(7);
    s.jitter = CY(30);
    res_t r = run(&s, &c, bits, nb, -1);
    CHECK(good(&r, -1) && r.info.nbits == 27);
    printf("  SAK 08 %02X %02X: %s nbits=%u\n", sak[1], sak[2], rf_status_str(r.st),
           (unsigned)r.info.nbits);

    const uint8_t acks[3] = {0xA, 0x4, 0x0}; /* ACK, NAK, NAK */
    for (int i = 0; i < 3; i++) {
        uint8_t b[1] = {acks[i]};
        s = syncfg(100u + (uint32_t)i);
        s.jitter = CY(30);
        r = run(&s, &c, b, 4, -1);
        CHECK(good(&r, -1) && r.info.nbits == 4 && (g_out[0] & 0xF) == acks[i]);
    }
    printf("  4-bit ACK/NAK 0xA/0x4/0x0: ok\n");
}

static void test_random(void)
{
    rf_rx_cfg_t c = rxcfg();
    uint32_t rng = 12345;
    int bad = 0;
    const int N = 3000;
    for (int t = 0; t < N; t++) {
        uint8_t bits[MAXB / 8] = {0};
        uint32_t nb = 1 + synth14a_rand(&rng) % 600;
        random_bits(&rng, bits, nb);
        synth14a_cfg_t s = syncfg(synth14a_rand(&rng));
        s.start_cycle = synth14a_rand(&rng) % CY(30000);
        s.edge_phase = synth14a_rand(&rng) % P_SC;
        s.jitter = CY(30);
        res_t r = run(&s, &c, bits, nb, -1);
        if (!good(&r, -1)) {
            if (bad < 5)
                printf("  random #%d nb=%u: st=%s nbits=%u sof_err=%ld\n", t, (unsigned)nb,
                       rf_status_str(r.st), (unsigned)r.info.nbits, r.sof_err);
            bad++;
        }
    }
    CHECK(bad == 0);
    printf("  random frames 1..600 bits, jitter +-%u (1.2/fc), any phase/start: %d/%d bad\n",
           (unsigned)CY(30), bad, N);
}

static void test_collision(void)
{
    rf_rx_cfg_t c = rxcfg();
    /* anticollision CL1 response: UID0..3 + BCC = 5 bytes, 45 bits */
    uint8_t uid[5] = {0x04, 0xA2, 0x3B, 0x91, 0};
    uid[4] = uid[0] ^ uid[1] ^ uid[2] ^ uid[3];
    uint8_t bits[8] = {0};
    uint32_t nb = frame_par(uid, 5, bits);
    int bad = 0;
    for (int32_t k = 0; k < (int32_t)nb; k++) {
        synth14a_cfg_t s = syncfg(500u + (uint32_t)k);
        s.jitter = CY(30);
        s.edge_phase = (uint32_t)(k * 37) % P_SC;
        res_t r = run(&s, &c, bits, nb, k);
        if (!good(&r, k) || getbit(g_out, (uint32_t)k) != 1) bad++;
    }
    CHECK(bad == 0);
    printf("  collision at every bit k of a 45-bit CL1 frame: %d bad (coll_bit==k, status COLLISION, bit stored 1)\n",
           bad);
}

static void test_errors(void)
{
    rf_rx_cfg_t c = rxcfg();
    rf_rx14a_info_t info;
    uint8_t out[4];
    CHECK(rf_rx14a_decode(NULL, 0, &c, out, 32, &info) == RF_NORESP); /* empty capture */
    CHECK(rf_rx14a_decode(g_edges, 1, NULL, out, 32, &info) == RF_PARAM);
    CHECK(rf_rx14a_decode(g_edges, 1, &c, out, 32, NULL) == RF_PARAM);
    rf_rx_cfg_t c0 = c;
    c0.cycles_per_fc = 0;
    CHECK(rf_rx14a_decode(g_edges, 1, &c0, out, 32, &info) == RF_PARAM);
    uint32_t dec[3] = {100, 50, 200};
    CHECK(rf_rx14a_decode(dec, 3, &c, out, 32, &info) == RF_PARAM);
    uint32_t lone[3] = {1000, 9000, 30000}; /* sparse single edges only */
    CHECK(rf_rx14a_decode(lone, 3, &c, out, 32, &info) == RF_NORESP);

    /* bits_out too small: 18-bit ATQA into 17 */
    const uint8_t atqa[2] = {0x44, 0x00};
    uint8_t bits[8] = {0};
    uint32_t nb = frame_par(atqa, 2, bits);
    synth14a_cfg_t s = syncfg(3);
    uint32_t nh = synth14a_halves(bits, nb, -1, g_halves, sizeof g_halves);
    uint32_t endc;
    uint32_t nw = synth14a_words(&s, g_halves, nh, g_words, MAXW, &endc, NULL);
    uint32_t ne = rf_rx_edges(g_words, nw, &c, g_edges);
    CHECK(rf_rx14a_decode(g_edges, ne, &c, g_out, 17, &info) == RF_PARAM && info.nbits == 17);
    CHECK(rf_rx14a_decode(g_edges, ne, &c, g_out, 18, &info) == RF_OK && info.nbits == 18);

    /* known window: complete frame OK, window closing mid-frame FRAMEERR */
    rf_rx_cfg_t cw = c;
    cw.end_cycle = endc;
    CHECK(rf_rx14a_decode(g_edges, ne, &cw, g_out, 32, &info) == RF_OK && info.nbits == 18);
    uint32_t cut = s.start_cycle + 10u * 128u * CPF; /* SOF + 9 bits */
    uint32_t nc = 0;
    while (nc < ne && g_edges[nc] < cut) nc++;
    cw.end_cycle = cut;
    rf_status_t st = rf_rx14a_decode(g_edges, nc, &cw, g_out, 32, &info);
    CHECK(st == RF_FRAMEERR && info.nbits == 9);
    /* same truncation with unknown window: silence reads as EOF */
    st = rf_rx14a_decode(g_edges, nc, &c, g_out, 32, &info);
    CHECK(st == RF_OK);
    printf("  errors: PARAM/NORESP/overflow/FRAMEERR ok (truncated w/o end_cycle -> %s, %u bits)\n",
           rf_status_str(st), (unsigned)info.nbits);
}

static void test_chatter_drift(void)
{
    rf_rx_cfg_t c = rxcfg();
    uint32_t rng = 99;
    int bad_ch = 0, bad_dr = 0, bad_nodr = 0;
    for (int t = 0; t < 300; t++) {
        uint8_t bits[MAXB / 8] = {0};
        uint32_t nb = 576; /* 64 bytes with parity */
        random_bits(&rng, bits, nb);
        synth14a_cfg_t s = syncfg(synth14a_rand(&rng));
        s.edge_phase = synth14a_rand(&rng) % P_SC;
        s.jitter = CY(30);
        s.chatter = 1 + (uint32_t)t % 6; /* 1..6 carrier-rate extra edges */
        res_t r = run(&s, &c, bits, nb, -1);
        if (!good(&r, -1)) bad_ch++;
        s.chatter = 0;
        s.drift_ppm = (t & 1) ? 1000 : -1000; /* 1000 ppm: 2.6 P over 576 bits */
        r = run(&s, &c, bits, nb, -1);
        if (!good(&r, -1)) bad_dr++;
        rf_rx_cfg_t cs = c; /* tracking matters: compare a larger drift */
        s.drift_ppm = 3000;
        r = run(&s, &cs, bits, nb, -1);
        if (!good(&r, -1)) bad_nodr++;
    }
    CHECK(bad_ch == 0);
    CHECK(bad_dr == 0);
    printf("  chatter 1..6 carrier-rate edges, 576 bits: %d/300 bad\n", bad_ch);
    printf("  drift +-1000 ppm, 576 bits (phase tracker): %d/300 bad; 3000 ppm: %d/300 bad (info)\n",
           bad_dr, bad_nodr);
}

/* success rate (per mille) of ATQA (18 b) and a 16-byte frame (144 b) */
typedef enum { K_JITTER, K_DROP, K_NOISE } knob_t;

static void sweep_point(knob_t k, uint32_t v, uint32_t flags, int trials, int *pm18, int *pm144)
{
    rf_rx_cfg_t c = rxcfg();
    c.flags = flags;
    uint32_t rng = 4242 + v * 31 + flags;
    for (int f = 0; f < 2; f++) {
        int ok = 0;
        for (int t = 0; t < trials; t++) {
            uint8_t bits[MAXB / 8] = {0};
            uint32_t nb;
            if (f == 0) {
                const uint8_t atqa[2] = {0x44, 0x00};
                nb = frame_par(atqa, 2, bits);
            } else {
                uint8_t d[16];
                for (int i = 0; i < 16; i++) d[i] = (uint8_t)synth14a_rand(&rng);
                nb = frame_par(d, 16, bits);
            }
            synth14a_cfg_t s = syncfg(synth14a_rand(&rng));
            s.start_cycle = CY(2000) + synth14a_rand(&rng) % CY(20000); /* idle before SOF */
            s.edge_phase = synth14a_rand(&rng) % P_SC;
            s.jitter = CY(30);
            if (k == K_JITTER) s.jitter = CY(v);   /* v: clk_sys at ratio 25 */
            if (k == K_DROP) s.drop_pm = v;
            if (k == K_NOISE) s.noise_per_kbit = v;
            res_t r = run(&s, &c, bits, nb, -1);
            if (good(&r, -1)) ok++;
        }
        int pm = ok * 1000 / trials;
        if (f == 0) *pm18 = pm; else *pm144 = pm;
    }
}

static void test_robustness(void)
{
    const int T = 1000;
    int a, b, as, bs;
    printf("  robustness (frame success %%, %d trials/point; ATQA 18 b | 16 B 144 b; default | STRICT)\n", T);
    printf("    jitter +-cycles (P=%u), = x/25 of 1/fc:\n", (unsigned)P_SC);
    static const uint32_t jit[] = {0, 30, 60, 100, 140, 170, 200, 230};   /* clk at ratio 25 */
    for (unsigned i = 0; i < sizeof jit / sizeof jit[0]; i++) {
        sweep_point(K_JITTER, jit[i], 0, T, &a, &b);
        printf("      %4u (%4.1f/fc): %5.1f | %5.1f\n", (unsigned)CY(jit[i]), jit[i] / 25.0, a / 10.0, b / 10.0);
        if (jit[i] == 30) CHECK(a == 1000 && b == 1000);
        if (jit[i] == 100) CHECK(a == 1000 && b == 1000);
    }
    printf("    dropped edges (jitter +-1.2/fc):\n");
    static const uint32_t drop[] = {0, 50, 100, 200, 300, 400};
    for (unsigned i = 0; i < sizeof drop / sizeof drop[0]; i++) {
        sweep_point(K_DROP, drop[i], 0, T, &a, &b);
        sweep_point(K_DROP, drop[i], RF_RX14A_STRICT, T, &as, &bs);
        printf("      %3u%%: %5.1f | %5.1f    strict %5.1f | %5.1f\n", (unsigned)drop[i] / 10,
               a / 10.0, b / 10.0, as / 10.0, bs / 10.0);
        if (drop[i] == 100) CHECK(a >= 980 && b >= 980);
    }
    printf("    noise edges per 1000 bit periods, uniform over capture (jitter +-1.2/fc):\n");
    static const uint32_t noise[] = {0, 10, 25, 50, 100, 200, 400};
    for (unsigned i = 0; i < sizeof noise / sizeof noise[0]; i++) {
        sweep_point(K_NOISE, noise[i], 0, T, &a, &b);
        sweep_point(K_NOISE, noise[i], RF_RX14A_STRICT, T, &as, &bs);
        printf("      %4u: %5.1f | %5.1f    strict %5.1f | %5.1f\n", (unsigned)noise[i],
               a / 10.0, b / 10.0, as / 10.0, bs / 10.0);
        if (noise[i] == 25) CHECK(a >= 995 && b >= 990);
        if (noise[i] == 50) CHECK(a >= 990 && b >= 980);
    }
}

static void test_noise_only(void)
{
    rf_rx_cfg_t c = rxcfg();
    int noresp = 0;
    for (int t = 0; t < 500; t++) {
        synth14a_cfg_t s = syncfg((uint32_t)t + 1);
        s.noise_per_kbit = 50;
        s.tail_cycles = CY(200000); /* ~62 bit periods of capture */
        uint32_t endc;
        uint32_t nw = synth14a_words(&s, g_halves, 0, g_words, MAXW, &endc, NULL);
        uint32_t ne = rf_rx_edges(g_words, nw, &c, g_edges);
        rf_rx14a_info_t info;
        if (rf_rx14a_decode(g_edges, ne, &c, g_out, MAXB, &info) == RF_NORESP) noresp++;
    }
    CHECK(noresp >= 475);
    printf("  noise only (50/kbit, 62 bit periods): %d/500 NORESP (rest = false frames)\n", noresp);
}

int main(void)
{
    printf("test_rx_decode:\n");
    static const uint32_t cpfs[] = {25u, 10u};   /* rf_ratio.h: 339 / 135.6 MHz */
    for (unsigned i = 0; i < sizeof cpfs / sizeof cpfs[0]; i++) {
        g_cpf = cpfs[i];
        printf(" cycles_per_fc %u:\n", (unsigned)g_cpf);
        test_edges();
        test_atqa();
        test_sak_ack();
        test_random();
        test_collision();
        test_errors();
        test_chatter_drift();
        test_noise_only();
        test_robustness();
    }
    printf("test_rx_decode: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
