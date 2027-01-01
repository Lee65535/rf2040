// SPDX-License-Identifier: MIT
/* Host test of the tag-on 14A sniff decoder (docs/m3-design.md §8.2, §11 S6 "decode of a synthetic
 * capture matches"; src/sniff/sniff14a_dec.[ch]) at the build's RF_SYS_PER_FC (run.sh: 25 and 10).
 *
 * Synthetic capture, both channels from one air model (as test_env_edges, written independently of
 * src/proto): an external reader's carrier from the enable on; reader frames as ISO 14443-2 modified
 * Miller pauses (28..40/fc wide); card frames as subcarrier load modulation (synth14a edges, the dips
 * [e - 8/fc, e)). Channel 1 = rf_rx_env words of the reader tap (every dip longer than G_eff: END at
 * dip start + G_eff, START at the dip end; the first word is the carrier START at enable), channel 2 =
 * rf_rx_pause words of the tag tap (one per reader pause start, interval_ticks = 2 w + 5, ticks of
 * 1/(5 fc), quantised so the error never accumulates). Both meters start at the same enable. The
 * "DMA" writes the words into power-of-two rings as air time passes and the test hands the decoder the
 * absolute write positions and a "now" up to which both rings are complete.
 *
 * Checks (records read back with rf_sniff_rec_get / rf_sniff_rec_parse, the host's path):
 *  - a full REQA / ATQA / ANTICOLL / UID / SELECT / SAK / READ (r10) or AUTH (r25) -> one record per
 *    frame, in air order, dir bit, data and parity bits, CRC_OK on the CRC frames, t_nfc within 16/fc;
 *  - a split anticollision (NVB 0x25: the card sends the 3 high bits of uid0 + the parity of uid0, then
 *    uid1..3, BCC) is stored with first_bits 3 (rf_sniff_pack_14a split head);
 *  - random chunking of positions / now / max_words with small rings that wrap many times: same records;
 *  - a frame followed by silence closes only by `now` (288/fc reader, 384/fc card);
 *  - meter restart (rf_sniff_dec_restart): later frames carry t0 in t_nfc (also past 2^32 clk_sys);
 *  - error flags: a parity error (PAR_ERR), a Miller lattice error (ERR), a card collision (COLL), a
 *    frame longer than the reader word buffer (TRUNC), a full record ring (OVERFLOW on the next record);
 *  - rf_sniff_cyc_to_nfc against 64-bit division; rf_sniff_crc_a vectors; init parameter checks;
 *  - 300 random exchanges (FAST_READ at r10, 1..20-byte frames at r25, +-1/fc jitter, 0.3 % lost subcarrier
 *    edges): >= 99 % of the card frames and 100 % of the reader frames exact, no extra records. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sniff14a_dec.h"
#include "rf_ratio.h"
#include "rf_rx_env_defs.h"
#include "synth14a.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define CPF   ((uint32_t)RF_SYS_PER_FC)
#define CPT   ((uint32_t)RF_SYS_PER_TAG_TICK)
#define FC(x) ((uint64_t)(x) * CPF)
#define G_EFF (RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES * \
               ((4u * CPF - RF_RX_ENV_GAP_BASE_CYCLES + 2u) / RF_RX_ENV_GAP_STEP_CYCLES))

static uint32_t g_rng = 0x5A1FFu;
static uint32_t rnd(void) { return synth14a_rand(&g_rng); }

static void setbit(uint8_t *b, uint32_t i, unsigned v)
{
    if (v) b[i >> 3] |= (uint8_t)(1u << (i & 7)); else b[i >> 3] &= (uint8_t)~(1u << (i & 7));
}
static unsigned getbit(const uint8_t *b, uint32_t i) { return (b[i >> 3] >> (i & 7)) & 1u; }
static unsigned odd_par(uint32_t byte) { return !(__builtin_popcount(byte) & 1); }

/* data bits -> framed: groups of `first` (0 = 8) then 8 bits, each complete group followed by its odd
 * parity bit (a split head's parity covers head_byte, the whole byte); par = the parity bitmap. */
static uint32_t frame14(const uint8_t *d, uint32_t nbits, uint32_t first, int head_byte, uint8_t *out,
                        uint8_t *par)
{
    uint32_t k = 0, in = 0, g = 0, glen = first ? first : 8u;
    memset(par, 0, 40);
    while (in < nbits) {
        uint32_t n = nbits - in < glen ? nbits - in : glen;
        uint32_t ones = 0;
        for (uint32_t j = 0; j < n; j++) {
            unsigned v = getbit(d, in++);
            setbit(out, k++, v);
            ones += v;
        }
        if (n == glen) {
            unsigned p = (g == 0 && glen < 8u && head_byte >= 0) ? odd_par((uint32_t)head_byte) : !(ones & 1u);
            setbit(out, k++, p);
            setbit(par, g, p);
        }
        g++;
        glen = 8u;
    }
    return k;
}

static uint16_t crc_a(const uint8_t *d, uint32_t n)
{
    uint16_t crc = 0x6363;
    for (uint32_t i = 0; i < n; i++)
        for (int b = 0; b < 8; b++) {
            unsigned fb = (crc ^ (d[i] >> b)) & 1u;
            crc >>= 1;
            if (fb) crc ^= 0x8408;
        }
    return crc;
}

/* ---- scenario ------------------------------------------------------------ */

typedef struct { uint64_t s, e; uint8_t reader; } dip_t;
#define MAXDIPS 300000
#define MAXREC  2048
static dip_t g_dips[MAXDIPS];
static uint32_t g_nd;
static uint64_t g_pauses[MAXDIPS / 4];
static uint32_t g_np;

typedef struct {
    uint64_t sof;
    uint8_t dir, crc, flags_want;
    uint32_t nbits;
    uint8_t data[300], par[40];
} exp_t;
static exp_t g_exp[MAXREC];
static uint32_t g_nexp;

static void reset_scn(void) { g_nd = 0; g_np = 0; g_nexp = 0; }

static exp_t *expect(uint64_t sof, uint8_t dir, const uint8_t *data, uint32_t nbits, const uint8_t *par)
{
    exp_t *x = &g_exp[g_nexp++];
    memset(x, 0, sizeof *x);
    x->sof = sof;
    x->dir = dir;
    x->nbits = nbits;
    memcpy(x->data, data, (nbits + 7) / 8);
    if ((nbits & 7) != 0) x->data[nbits >> 3] &= (uint8_t)((1u << (nbits & 7)) - 1u);
    memcpy(x->par, par, 40);
    if ((nbits & 7) != 0) setbit(x->par, nbits >> 3, 0);   /* sniff_rec: a partial last byte has parity 0 */
    uint32_t nb = (nbits + 7) / 8;
    if ((nbits & 7) == 0 && nbits >= 24) {
        uint16_t c = crc_a(data, nb - 2);
        x->crc = data[nb - 2] == (uint8_t)c && data[nb - 1] == (uint8_t)(c >> 8);
    }
    return x;
}

/* card frame (framed bits) with SOF at t: dips [e - 8/fc, e) */
static void add_card_ex(uint64_t t, const uint8_t *framed, uint32_t nf, int32_t coll, uint32_t jitter,
                        uint32_t drop_pm, uint32_t seed)
{
    static uint8_t halves[2 * 2700 + 8];
    static uint32_t words[30000], edges[30000];
    synth14a_cfg_t s;
    memset(&s, 0, sizeof s);
    s.count_cycles = 1;
    s.cycles_per_fc = CPF;
    s.start_cycle = (uint32_t)FC(100);
    s.edge_phase = (uint32_t)FC(8);
    s.jitter = jitter;
    s.drop_pm = drop_pm;
    s.seed = seed;
    uint32_t nh = synth14a_halves(framed, nf, coll, halves, sizeof halves);
    uint32_t nw = synth14a_words(&s, halves, nh, words, 30000, NULL, edges);
    CHECK(nh && nw, "synth");
    for (uint32_t i = 0; i < nw; i++) {
        uint64_t e = t + edges[i] - FC(100);
        g_dips[g_nd].s = e - FC(8);
        g_dips[g_nd].e = e;
        g_dips[g_nd].reader = 0;
        g_nd++;
    }
}

static void add_card(uint64_t t, const uint8_t *framed, uint32_t nf, uint32_t jitter, uint32_t drop_pm,
                     uint32_t seed)
{
    add_card_ex(t, framed, nf, -1, jitter, drop_pm, seed);
}

/* reader frame (framed bits) at t, modified Miller; returns the last pause start. shift_slot >= 0
 * moves that bit's pause by shift cycles (a lattice error). */
static uint64_t add_reader_ex(uint64_t t, const uint8_t *framed, uint32_t nf, uint32_t width_fc, int32_t shift_slot,
                              uint64_t shift)
{
    uint64_t last = t;
    unsigned prev = 0;
#define PAUSE(at) do { uint64_t _p = (at); g_dips[g_nd].s = _p; g_dips[g_nd].e = _p + FC(width_fc); \
        g_dips[g_nd].reader = 1; g_nd++; g_pauses[g_np++] = _p; last = _p; } while (0)
    PAUSE(t);
    uint64_t b0 = t + FC(128);
    for (uint32_t i = 0; i <= nf; i++) {
        unsigned v = i < nf ? getbit(framed, i) : 0u;
        uint64_t bt = b0 + FC(128) * i + ((int32_t)i == shift_slot ? shift : 0u);
        if (v) PAUSE(bt + FC(64));
        else if (!prev) PAUSE(bt);
        prev = v;
    }
#undef PAUSE
    return last;
}

static uint64_t add_reader(uint64_t t, const uint8_t *framed, uint32_t nf, uint32_t width_fc)
{
    return add_reader_ex(t, framed, nf, width_fc, -1, 0);
}

/* reader frame of data bytes / bits: framing, the expected record; returns the last pause */
static uint64_t reader_frame(uint64_t t, const uint8_t *d, uint32_t nbits, uint32_t width_fc)
{
    uint8_t fb[400], par[40];
    uint32_t nf = frame14(d, nbits, 8, -1, fb, par);
    expect(t, 0, d, nbits, par);
    return add_reader(t, fb, nf, width_fc);
}

/* card frame; returns its end (SOF + frame length) */
static uint64_t card_frame(uint64_t t, const uint8_t *d, uint32_t nbits, uint32_t first, int head_byte,
                           uint32_t jitter, uint32_t drop_pm, uint32_t seed)
{
    uint8_t fb[400], par[40];
    uint32_t nf = frame14(d, nbits, first, head_byte, fb, par);
    exp_t *x = expect(t, 1, d, nbits, par);
    if (first != 8u) x->crc = 0;
    add_card(t, fb, nf, jitter, drop_pm, seed);
    return t + FC((nf + 2) * 128);
}

static int cmp_dip(const void *a, const void *b)
{
    const dip_t *x = a, *y = b;
    return (x->s > y->s) - (x->s < y->s);
}
static int cmp_u64(const void *a, const void *b)
{
    const uint64_t *x = a, *y = b;
    return (*x > *y) - (*x < *y);
}
static int cmp_exp(const void *a, const void *b)
{
    const exp_t *x = a, *y = b;
    return (x->sof > y->sof) - (x->sof < y->sof);
}

typedef struct { uint32_t w; uint64_t t; } ev_t;
#define MAXW (2 * MAXDIPS + 4)
static ev_t g_env[MAXW];
static uint32_t g_nenv;
static ev_t g_pw[MAXDIPS / 4];
static uint32_t g_npw;

static void push_env(uint64_t *q, int start, uint64_t target)
{
    const uint64_t cc = RF_RX_ENV_COUNT_CYCLES;
    const uint64_t off = start ? RF_RX_ENV_OFFSET_START : RF_RX_ENV_OFFSET_END;
    int64_t d = (int64_t)target - (int64_t)*q - (int64_t)off;
    uint64_t cnt = d <= 0 ? 0 : start ? ((uint64_t)d + cc - 1) / cc : (uint64_t)d / cc;
    if (cnt > RF_RX_ENV_COUNT_MASK) cnt = RF_RX_ENV_COUNT_MASK;
    *q += cc * cnt + off;
    g_env[g_nenv].w = (start ? RF_RX_ENV_KIND_START : 0u) | (uint32_t)cnt;
    g_env[g_nenv].t = *q;
    g_nenv++;
}

/* dips -> env words, pauses -> pause words (both meters enabled at 0) */
static void make_words(void)
{
    qsort(g_dips, g_nd, sizeof g_dips[0], cmp_dip);
    qsort(g_pauses, g_np, sizeof g_pauses[0], cmp_u64);
    qsort(g_exp, g_nexp, sizeof g_exp[0], cmp_exp);
    g_nenv = 0;
    uint64_t q = 0;
    push_env(&q, 1, 0);
    uint64_t run_from = 0;
    for (uint32_t i = 0; i < g_nd; i++) {
        dip_t d = g_dips[i];
        while (i + 1 < g_nd && g_dips[i + 1].s <= d.e) {
            if (g_dips[i + 1].e > d.e) d.e = g_dips[i + 1].e;
            i++;
        }
        if (d.e - d.s <= G_EFF || d.s < run_from) continue;
        push_env(&q, 0, d.s + G_EFF);
        push_env(&q, 1, d.e);
        run_from = d.e;
    }
    g_npw = 0;
    uint64_t tq = 0;   /* ticks */
    for (uint32_t i = 0; i < g_np; i++) {
        uint64_t target = g_pauses[i] / CPT;
        uint64_t iv = target > tq ? target - tq : 0;
        uint32_t w = iv <= 5 ? 0u : (uint32_t)((iv - 5 + 1) / 2);
        tq += 2ull * w + 5u;
        g_pw[g_npw].w = w;
        g_pw[g_npw].t = g_pauses[i];
        g_npw++;
    }
}

/* ---- decoder driver -------------------------------------------------------- */

typedef struct { rf_sniff_rec_t h; uint8_t data[300], par[40]; } got_t;
static got_t g_got[MAXREC * 2];
static uint32_t g_ngot;

static uint32_t g_envring[1u << 15], g_pwring[1u << 12];
static uint32_t g_edges[8192];
static uint8_t g_tbits[1024];
static uint32_t g_rwords[128];
static uint8_t g_pkd[RF_SNIFF_NBITS_MAX / 8], g_pkp[RF_SNIFF_NBITS_MAX / 64];
static uint8_t g_recbuf[16384];
static rf_sniff_ring_t g_ring;
static rf_sniff_dec_t g_dec;

static void drain(uint32_t max)
{
    static uint8_t out[512];
    for (;;) {
        uint32_t n = rf_sniff_rec_get(&g_ring, out, max);
        if (n == 0) break;
        uint32_t o = 0;
        while (o < n) {
            rf_sniff_rec_t h;
            const uint8_t *d, *p;
            uint32_t k = rf_sniff_rec_parse(out + o, n - o, &h, &d, &p);
            CHECK(k != 0, "parse");
            if (k == 0) return;
            got_t *g = &g_got[g_ngot < MAXREC * 2 - 1 ? g_ngot++ : g_ngot];
            g->h = h;
            uint32_t nb = (h.nbits + 7u) / 8u;
            memset(g->data, 0, sizeof g->data);
            memset(g->par, 0, sizeof g->par);
            memcpy(g->data, d, nb);
            memcpy(g->par, p, (nb + 7u) / 8u);
            o += k;
        }
    }
}

static void dec_setup(uint32_t env_words, uint32_t pw_words, uint32_t rbits, uint32_t ringcap)
{
    rf_sniff_dec_cfg_t c;
    memset(&c, 0, sizeof c);
    c.cycles_per_fc = CPF;
    c.cycles_per_tick = CPT;
    c.env_count_cycles = RF_RX_ENV_COUNT_CYCLES;
    c.env_off_start = RF_RX_ENV_OFFSET_START;
    c.env_off_end = RF_RX_ENV_OFFSET_END;
    c.env = g_envring;
    c.env_words = env_words;
    c.pw = g_pwring;
    c.pw_words = pw_words;
    c.edges = g_edges;
    c.edges_max = 8192;
    c.tbits = g_tbits;
    c.tbits_max = sizeof g_tbits * 8;
    c.rwords = g_rwords;
    c.rbits_max = rbits;
    c.pk_data = g_pkd;
    c.pk_par = g_pkp;
    c.ring = &g_ring;
    CHECK(rf_sniff_ring_init(&g_ring, g_recbuf, ringcap), "ring init");
    CHECK(rf_sniff_dec_init(&g_dec, &c), "dec init");
    g_ngot = 0;
}

/* Run the whole capture: chunked = random time steps, positions, max_words and fetch sizes; the "DMA"
 * never overruns (it stalls; then `now` is limited to before the stalled word). */
static void run(int chunked, uint32_t env_words, uint32_t pw_words, uint64_t t_end)
{
    uint32_t ei = 0, pi = 0;           /* next word to write */
    uint32_t ewr = 0, pwr = 0;         /* absolute write positions */
    uint64_t T = 0;
    uint32_t guard = 0;
    for (;;) {
        T += chunked ? FC(1 + rnd() % 3000) : FC(100000000);
        if (T > t_end) T = t_end;
        while (ei < g_nenv && g_env[ei].t <= T && ewr - g_dec.env_rd < env_words) {
            g_envring[ewr & (env_words - 1)] = g_env[ei++].w;
            ewr++;
        }
        while (pi < g_npw && g_pw[pi].t <= T && pwr - g_dec.pw_rd < pw_words) {
            g_pwring[pwr & (pw_words - 1)] = g_pw[pi++].w;
            pwr++;
        }
        uint64_t now = T;
        if (ei < g_nenv && g_env[ei].t <= now) now = g_env[ei].t - 1;
        if (pi < g_npw && g_pw[pi].t <= now) now = g_pw[pi].t - 1;
        uint32_t mx = chunked ? 1 + rnd() % 200 : 0xFFFFFFFFu;
        uint32_t k;
        do {
            k = rf_sniff_dec_poll(&g_dec, ewr, pwr, now, mx);
            if (chunked && (rnd() & 3) == 0) drain(48 + rnd() % 300);
        } while (k != 0 && (!chunked || (rnd() & 1)));
        if (ei == g_nenv && pi == g_npw && T >= t_end && g_dec.env_rd == ewr && g_dec.pw_rd == pwr && k == 0)
            break;
        if (++guard > 50000000u) { CHECK(0, "run stuck"); break; }
    }
    drain(256);
}

static int rec_eq(const got_t *g, const exp_t *x, uint32_t tol_fc)
{
    if (((g->h.flags & RF_SNIFF_F_DIR_T2R) != 0) != (x->dir != 0)) return 0;
    if (g->h.proto != RF_SNIFF_PROTO_14A || g->h.nbits != x->nbits) return 0;
    if (memcmp(g->data, x->data, (x->nbits + 7) / 8) != 0) return 0;
    uint32_t nb = (x->nbits + 7) / 8;
    for (uint32_t i = 0; i < nb; i++)
        if (getbit(g->par, i) != getbit(x->par, i)) return 0;
    if (((g->h.flags & RF_SNIFF_F_CRC_OK) != 0) != (x->crc != 0)) return 0;
    if (g->h.flags & (RF_SNIFF_F_PAR_ERR | RF_SNIFF_F_ERR | RF_SNIFF_F_COLL | RF_SNIFF_F_TRUNC |
                      RF_SNIFF_F_OVERFLOW)) return 0;
    uint32_t want = (uint32_t)(x->sof / CPF);
    int32_t d = (int32_t)(g->h.t_nfc - want);
    return d >= -(int32_t)tol_fc && d <= (int32_t)tol_fc;
}

static int all_match(uint32_t *first_bad)
{
    if (g_ngot != g_nexp) { *first_bad = g_ngot < g_nexp ? g_ngot : g_nexp; return 0; }
    for (uint32_t k = 0; k < g_nexp; k++)
        if (!rec_eq(&g_got[k], &g_exp[k], 16)) { *first_bad = k; return 0; }
    return 1;
}

static void dump_mismatch(uint32_t k)
{
    if (getenv("SNIFF_DUMP")) {
        for (uint32_t i = 0; i < g_ngot || i < g_nexp; i++)
            printf("   %3u got t %10u f %02x n %4u %02x %02x | want t %10u d %u n %4u %02x %02x\n", i,
                   i < g_ngot ? g_got[i].h.t_nfc : 0, i < g_ngot ? g_got[i].h.flags : 0,
                   i < g_ngot ? g_got[i].h.nbits : 0, i < g_ngot ? g_got[i].data[0] : 0,
                   i < g_ngot ? g_got[i].data[1] : 0, i < g_nexp ? (uint32_t)(g_exp[i].sof / CPF) : 0,
                   i < g_nexp ? g_exp[i].dir : 0, i < g_nexp ? g_exp[i].nbits : 0,
                   i < g_nexp ? g_exp[i].data[0] : 0, i < g_nexp ? g_exp[i].data[1] : 0);
    }
    printf("  records got %u want %u; at %u:\n", g_ngot, g_nexp, k);
    if (k < g_ngot)
        printf("   got  t %u flags %02x nbits %u data %02x %02x %02x %02x %02x par %02x\n", g_got[k].h.t_nfc,
               g_got[k].h.flags, g_got[k].h.nbits, g_got[k].data[0], g_got[k].data[1], g_got[k].data[2],
               g_got[k].data[3], g_got[k].data[4], g_got[k].par[0]);
    if (k < g_nexp)
        printf("   want t %u dir %u nbits %u data %02x %02x %02x %02x %02x par %02x crc %u\n",
               (uint32_t)(g_exp[k].sof / CPF), g_exp[k].dir, g_exp[k].nbits, g_exp[k].data[0], g_exp[k].data[1],
               g_exp[k].data[2], g_exp[k].data[3], g_exp[k].data[4], g_exp[k].par[0], g_exp[k].crc);
}

/* ---- tests ------------------------------------------------------------------ */

static const uint8_t UID[5] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xDE ^ 0xAD ^ 0xBE ^ 0xEF };

/* split = 1: the anticollision is split at NVB 0x25. Returns the end time. */
static uint64_t build_exchange(uint64_t t, uint32_t width_fc, int split)
{
    uint8_t d[20];
    uint64_t lp;
    d[0] = 0x26;
    lp = reader_frame(t, d, 7, width_fc);
    d[0] = 0x04; d[1] = 0x00;
    t = card_frame(lp + FC(1236), d, 16, 8, -1, 0, 0, 11) + FC(3000);
    if (split) {
        /* 93 25 + the low 5 bits of uid0; the card answers the high 3 bits (+ parity of uid0) .. BCC */
        d[0] = 0x93; d[1] = 0x25; d[2] = UID[0];
        lp = reader_frame(t, d, 21, width_fc);
        uint8_t a[5];
        memset(a, 0, sizeof a);
        uint32_t k = 0;
        for (uint32_t i = 5; i < 40; i++) setbit(a, k++, getbit(UID, i));
        t = card_frame(lp + FC(1236), a, 35, 3, UID[0], 0, 0, 12) + FC(3000);
    } else {
        d[0] = 0x93; d[1] = 0x20;
        lp = reader_frame(t, d, 16, width_fc);
        t = card_frame(lp + FC(1236), UID, 40, 8, -1, 0, 0, 12) + FC(3000);
    }
    d[0] = 0x93; d[1] = 0x70; memcpy(d + 2, UID, 5);
    uint16_t c = crc_a(d, 7); d[7] = (uint8_t)c; d[8] = (uint8_t)(c >> 8);
    lp = reader_frame(t, d, 72, width_fc);
    d[0] = 0x08; c = crc_a(d, 1); d[1] = (uint8_t)c; d[2] = (uint8_t)(c >> 8);
    t = card_frame(lp + FC(1236), d, 24, 8, -1, 0, 0, 13) + FC(3000);
#if RF_SYS_PER_FC == 10
    d[0] = 0x30; d[1] = 0x04; c = crc_a(d, 2); d[2] = (uint8_t)c; d[3] = (uint8_t)(c >> 8);
    lp = reader_frame(t, d, 32, width_fc);
    for (uint32_t i = 0; i < 16u; i++) d[i] = (uint8_t)i;
    c = crc_a(d, 16); d[16] = (uint8_t)c; d[17] = (uint8_t)(c >> 8);
    return card_frame(lp + FC(1236), d, 144, 8, -1, 0, 0, 14);
#else
    d[0] = 0x60; d[1] = 0x04; c = crc_a(d, 2); d[2] = (uint8_t)c; d[3] = (uint8_t)(c >> 8);
    lp = reader_frame(t, d, 32, width_fc);
    d[0] = 0x01; d[1] = 0x23; d[2] = 0x45; d[3] = 0x67;
    return card_frame(lp + FC(1236), d, 32, 8, -1, 0, 0, 14);
#endif
}

static void test_exchange(void)
{
    static const uint32_t widths[] = { 28, 40 };
    for (int split = 0; split < 2; split++)
        for (int wi = 0; wi < 2; wi++) {
            reset_scn();
            uint64_t t_end = build_exchange(FC(3000), widths[wi], split) + FC(20000);
            make_words();
            uint32_t bad = 0;
            dec_setup(1u << 15, 1u << 12, 4096, 16384);
            run(0, 1u << 15, 1u << 12, t_end);
            int ok = all_match(&bad);
            CHECK(ok, "exchange split %d width %u: one record per frame", split, widths[wi]);
            if (!ok) dump_mismatch(bad);
            CHECK(g_dec.st.r_frames == 4 && g_dec.st.t_frames == 4 && g_dec.st.t_noframe == 1 &&
                  g_dec.es.pause_lost == 0 && g_dec.es.kind_err == 0,
                  "stats r %u t %u noframe %u lost %u", g_dec.st.r_frames, g_dec.st.t_frames,
                  g_dec.st.t_noframe, g_dec.es.pause_lost);
            if (split) {
                /* the split card record rebuilt: reader's 5 low bits + the card's 3 high bits = uid0 */
                const got_t *g = &g_got[3];
                CHECK(g->h.nbits == 35 && (uint8_t)((g_got[2].data[2] & 0x1F) | (g->data[0] << 5)) == UID[0],
                      "split head rebuilds uid0 (nbits %u)", g->h.nbits);
            }
            /* chunked, small rings wrapping many times */
            for (int rep = 0; rep < 12; rep++) {
                dec_setup(256, 16, 4096, 16384);
                run(1, 256, 16, t_end);
                ok = all_match(&bad);
                CHECK(ok, "chunked rep %d split %d width %u", rep, split, widths[wi]);
                if (!ok) { dump_mismatch(bad); break; }
            }
        }
}

static void test_silence(void)
{
    /* a reader frame, then nothing: the record appears only once now passes last pause + 288/fc */
    reset_scn();
    uint8_t d[4] = { 0x30, 0x04, 0, 0 };
    uint16_t c = crc_a(d, 2); d[2] = (uint8_t)c; d[3] = (uint8_t)(c >> 8);
    uint64_t lp = reader_frame(FC(2000), d, 32, 30);
    make_words();
    dec_setup(1u << 15, 1u << 12, 4096, 16384);
    for (uint32_t i = 0; i < g_nenv; i++) g_envring[i] = g_env[i].w;
    for (uint32_t i = 0; i < g_npw; i++) g_pwring[i] = g_pw[i].w;
    uint64_t eof = FC(RF_TAG14A_EOF_SILENCE_NFC);
    /* the pause meter quantises to 2 ticks (<= 0.4/fc): +-1/fc around the close time */
    (void)rf_sniff_dec_poll(&g_dec, g_nenv, g_npw, lp + eof - FC(1), 1u << 20);
    drain(256);
    CHECK(g_ngot == 0 && g_dec.r_open, "reader frame open at last + 288/fc");
    (void)rf_sniff_dec_poll(&g_dec, g_nenv, g_npw, lp + eof + FC(1), 1u << 20);
    drain(256);
    uint32_t bad;
    CHECK(all_match(&bad) && !g_dec.r_open, "reader frame closed after 288/fc");
    /* a card frame, then steady carrier: closes once now > last edge + 384/fc */
    reset_scn();
    uint8_t a[2] = { 0x44, 0x00 };
    const uint8_t reqa = 0x26;
    reader_frame(FC(2000), &reqa, 7, 30);
    card_frame(FC(5000), a, 16, 8, -1, 0, 0, 3);
    make_words();
    dec_setup(1u << 15, 1u << 12, 4096, 16384);
    for (uint32_t i = 0; i < g_nenv; i++) g_envring[i] = g_env[i].w;
    for (uint32_t i = 0; i < g_npw; i++) g_pwring[i] = g_pw[i].w;
    uint64_t last = g_env[g_nenv - 1].t;
    uint64_t gp = FC(RF_ENV_BURST_GAP_NFC), pre = FC(RF_ENV_GATE_PRE_NFC);
    /* `now` closes through the pause horizon (now - gate_pre) */
    (void)rf_sniff_dec_poll(&g_dec, g_nenv, g_npw, last + gp + pre, 1u << 20);
    drain(256);
    CHECK(g_ngot == 1 && g_dec.es.open, "only REQA while card burst open at last + gap");
    (void)rf_sniff_dec_poll(&g_dec, g_nenv, g_npw, last + gp + pre + 1u, 1u << 20);
    drain(256);
    CHECK(all_match(&bad) && !g_dec.es.open, "card frame closed after 384/fc");
    CHECK(!rf_sniff_dec_busy(&g_dec), "idle");
}

static void test_restart(void)
{
    /* two captures with a meter restart between them; the second enable lies t0 after the sniff
     * start (t0 past 2^32 clk_sys: 400 s) */
    static const uint64_t t0s[2] = { 1000000ull, 400ull * 13560000ull };
    for (int k = 0; k < 2; k++) {
        reset_scn();
        uint64_t t_end = build_exchange(FC(3000), 32, 0) + FC(20000);
        make_words();
        dec_setup(1u << 15, 1u << 12, 4096, 16384);
        /* first run: only up to the middle of the ATQA burst (an open frame), then restart */
        uint64_t cut = g_exp[1].sof + FC(200);
        uint32_t ne = 0, np = 0;
        while (ne < g_nenv && g_env[ne].t <= cut) { g_envring[ne] = g_env[ne].w; ne++; }
        while (np < g_npw && g_pw[np].t <= cut) { g_pwring[np] = g_pw[np].w; np++; }
        (void)rf_sniff_dec_poll(&g_dec, ne, np, cut, 1u << 20);
        CHECK(rf_sniff_dec_busy(&g_dec), "open frame before the restart");
        drain(256);
        CHECK(g_ngot == 1, "REQA recorded before the restart (%u)", g_ngot);
        uint64_t t0 = FC(t0s[k]);
        rf_sniff_dec_restart(&g_dec, t0);
        CHECK(!rf_sniff_dec_busy(&g_dec) && g_dec.st.restarts == 1, "restart drops open frames");
        g_ngot = 0;
        /* second run: the whole capture again from the new enable */
        run(0, 1u << 15, 1u << 12, t_end);
        for (uint32_t i = 0; i < g_nexp; i++) g_exp[i].sof += t0;
        uint32_t bad;
        int ok = all_match(&bad);
        CHECK(ok, "after restart (t0 %llu): t_nfc includes t0", (unsigned long long)t0);
        if (!ok) dump_mismatch(bad);
    }
}

static void test_flags(void)
{
    uint8_t d[40], fb[400], par[40];
    uint32_t nf;
    /* parity error in a reader frame */
    reset_scn();
    d[0] = 0x30; d[1] = 0x08;
    nf = frame14(d, 16, 8, -1, fb, par);
    setbit(fb, 8, !getbit(fb, 8));
    add_reader(FC(2000), fb, nf, 30);
    /* Miller lattice error: one pause 30/fc off */
    uint8_t e[2] = { 0x50, 0x00 };
    nf = frame14(e, 16, 8, -1, fb, par);
    uint32_t slot = 0;
    while (!getbit(fb, slot)) slot++;
    add_reader_ex(FC(20000), fb, nf, 30, (int32_t)slot, FC(30));
    /* a card collision at bit 5 */
#if RF_SYS_PER_FC == 10
    const uint8_t ac[2] = { 0x93, 0x20 };
    reader_frame(FC(35000), ac, 16, 30);
#endif
    uint8_t u[5] = { 0x11, 0x22, 0x33, 0x44, 0x11 ^ 0x22 ^ 0x33 ^ 0x44 };
    nf = frame14(u, 40, 8, -1, fb, par);
    add_card_ex(FC(40000), fb, nf, 5, 0, 0, 7);
    /* a 12-byte reader frame against a 64-bit reader buffer */
    for (int i = 0; i < 12; i++) d[i] = (uint8_t)(0xA0 + i);
    nf = frame14(d, 96, 8, -1, fb, par);
    add_reader(FC(60000), fb, nf, 30);
    make_words();
    dec_setup(1u << 15, 1u << 12, 64, 16384);
    run(0, 1u << 15, 1u << 12, FC(100000));
#if RF_SYS_PER_FC == 10
    CHECK(g_ngot == 2 && g_got[0].data[0] == 0x93, "only the public anticollision exchange (%u)", g_ngot);
    CHECK((g_got[1].h.flags & RF_SNIFF_F_COLL) && (g_got[1].h.flags & RF_SNIFF_F_DIR_T2R) &&
          g_got[1].h.nbits == 40 && (g_got[1].data[0] & 0x20), "card collision");
    CHECK(g_dec.st.r_err >= 1 && g_dec.st.t_coll == 1, "rejected traffic counted before filtering");
#else
    CHECK(g_ngot == 4, "4 records (%u)", g_ngot);
    if (g_ngot == 4) {
        CHECK((g_got[0].h.flags & RF_SNIFF_F_PAR_ERR) && !(g_got[0].h.flags & RF_SNIFF_F_DIR_T2R) &&
              g_got[0].h.nbits == 16, "reader parity error: flags %02x", g_got[0].h.flags);
        CHECK(g_got[1].h.flags & RF_SNIFF_F_ERR, "Miller lattice error: flags %02x", g_got[1].h.flags);
        CHECK((g_got[2].h.flags & RF_SNIFF_F_COLL) && (g_got[2].h.flags & RF_SNIFF_F_DIR_T2R) &&
              g_got[2].h.nbits == 40 && (g_got[2].data[0] & 0x20), "card collision: flags %02x nbits %u",
              g_got[2].h.flags, g_got[2].h.nbits);
        CHECK((g_got[3].h.flags & RF_SNIFF_F_TRUNC) && g_got[3].h.nbits < 96, "reader TRUNC: flags %02x nbits %u",
              g_got[3].h.flags, g_got[3].h.nbits);
        CHECK(g_dec.st.r_err >= 1 && g_dec.st.t_coll == 1, "stats");
    }
#endif
    /* full record ring: records are dropped, the next stored one carries OVERFLOW */
    reset_scn();
    uint64_t t = FC(2000);
    for (int i = 0; i < 12; i++) {
        d[0] = 0x26;
        t = reader_frame(t, d, 7, 30) + FC(3000);
    }
    make_words();
    dec_setup(1u << 15, 1u << 12, 4096, 64);
    run(0, 1u << 15, 1u << 12, t + FC(1000));   /* run() drains only at the end */
    CHECK(g_ring.dropped > 0 && g_ngot > 0 && g_ngot < 12, "ring full: %u stored, %u dropped", g_ngot,
          g_ring.dropped);
    /* drain, then one more frame: it carries OVERFLOW */
    reset_scn();
    t = FC(2000);
    d[0] = 0x52;
    reader_frame(t, d, 7, 30);
    make_words();
    rf_sniff_dec_restart(&g_dec, 0);
    g_ngot = 0;
    run(0, 1u << 15, 1u << 12, FC(20000));
    CHECK(g_ngot == 1 && (g_got[0].h.flags & RF_SNIFF_F_OVERFLOW) && g_got[0].data[0] == 0x52,
          "next record flags OVERFLOW (%u, %02x)", g_ngot, g_ngot ? g_got[0].h.flags : 0);
}

static void test_math(void)
{
    for (int i = 0; i < 200000; i++) {
        uint64_t v = ((uint64_t)rnd() << 32) | rnd();
        if (i < 64) v = 1ull << i;
        if (i == 64) v = ~0ull;
        if (i == 65) v = 0;
        uint32_t cpf = (i & 1) ? 25u : 10u;
        if ((i % 7) == 0) cpf = 1 + rnd() % 60;
        uint32_t want = (uint32_t)(v / cpf);
        if (rf_sniff_cyc_to_nfc(v, cpf) != want) {
            CHECK(0, "cyc_to_nfc %llu / %u", (unsigned long long)v, cpf);
            break;
        }
    }
    CHECK(rf_sniff_cyc_to_nfc(12345, 0) == 0, "div 0");
    const uint8_t z[2] = { 0, 0 };
    CHECK(rf_sniff_crc_a(z, 2) == 0x1EA0, "CRC_A(00 00) = A0 1E");
    const uint8_t r[2] = { 0x30, 0x00 };
    CHECK(rf_sniff_crc_a(r, 2) == crc_a(r, 2) && rf_sniff_crc_a(r, 0) == 0x6363, "CRC_A");
    /* init parameter checks */
    rf_sniff_dec_cfg_t c;
    memset(&c, 0, sizeof c);
    rf_sniff_dec_t d;
    CHECK(!rf_sniff_dec_init(&d, &c) && !rf_sniff_dec_init(&d, NULL) && !rf_sniff_dec_init(NULL, &c), "bad cfg");
    CHECK(rf_sniff_dec_poll(&d, 10, 10, 1000, 100) == 0, "poll after a failed init");
    dec_setup(1u << 15, 1u << 12, 4096, 16384);
    c = g_dec.c;
    c.env_words = 300;
    CHECK(!rf_sniff_dec_init(&d, &c), "env ring not a power of two");
    c = g_dec.c; c.pw_words = 0;
    CHECK(!rf_sniff_dec_init(&d, &c), "pw ring 0");
    c = g_dec.c; c.rbits_max = 31;
    CHECK(!rf_sniff_dec_init(&d, &c), "reader buffer < 32 bits");
    c = g_dec.c; c.env_count_cycles = 3;
    CHECK(!rf_sniff_dec_init(&d, &c), "env count cycles 3");
    c = g_dec.c; c.rbits_max = 100;
    CHECK(rf_sniff_dec_init(&d, &c) && d.c.rbits_max == 96, "rbits_max rounded down to whole words");
}

static void test_random(void)
{
    reset_scn();
    uint64_t t = FC(2000);
    uint32_t nr = 0, nc = 0;
    for (int f = 0; f < 300; f++) {
        uint8_t r[24], d[24];
#if RF_SYS_PER_FC == 10
        const uint32_t pages = 1u + rnd() % 5u, rb = 5u, cb = 4u * pages + 2u;
        r[0] = 0x3a; r[1] = (uint8_t)(rnd() % 32u); r[2] = (uint8_t)(r[1] + pages - 1u);
        uint16_t c = crc_a(r, 3);
        r[3] = (uint8_t)c; r[4] = (uint8_t)(c >> 8);
        for (uint32_t i = 0; i < cb - 2u; i++) d[i] = (uint8_t)rnd();
        c = crc_a(d, cb - 2u);
        d[cb - 2u] = (uint8_t)c; d[cb - 1u] = (uint8_t)(c >> 8);
#else
        uint32_t rb = 1 + rnd() % 20, cb = 1 + rnd() % 20;
        for (uint32_t i = 0; i < rb; i++) r[i] = (uint8_t)rnd();
        for (uint32_t i = 0; i < cb; i++) d[i] = (uint8_t)rnd();
        if (r[0] == 0x93 || r[0] == 0x95 || r[0] == 0x97) r[0] ^= 1;   /* no accidental split */
#endif
        uint64_t lp = reader_frame(t, r, rb * 8, 28 + rnd() % 13);
        nr++;
        uint64_t ct = lp + FC(1172 + 64 + rnd() % 2000);
        t = card_frame(ct, d, cb * 8, 8, -1, CPF, 3, rnd()) + FC(1300 + rnd() % 20000);
        nc++;
    }
    uint64_t t_end = t + FC(5000);
    make_words();
    for (int pass = 0; pass < 2; pass++) {
        if (pass == 0) { dec_setup(1u << 15, 1u << 12, 4096, 16384); run(0, 1u << 15, 1u << 12, t_end); }
        else { dec_setup(512, 32, 4096, 16384); run(1, 512, 32, t_end); }
        uint32_t exact_r = 0, exact_c = 0, other = 0, j = 0;
        for (uint32_t k = 0; k < g_ngot; k++) {
            while (j < g_nexp && g_exp[j].sof + FC(16) < (uint64_t)g_got[k].h.t_nfc * CPF) j++;
            if (j < g_nexp && rec_eq(&g_got[k], &g_exp[j], 16)) {
                if (g_exp[j].dir) exact_c++; else exact_r++;
                j++;
            } else {
                if (other < 3 && getenv("SNIFF_DUMP")) {
                    const got_t *g = &g_got[k];
                    printf("  other k %u t %u f %02x n %u; j %u exp t %u d %u n %u\n", k, g->h.t_nfc, g->h.flags,
                           g->h.nbits, j, j < g_nexp ? (uint32_t)(g_exp[j].sof / CPF) : 0, j < g_nexp ? g_exp[j].dir : 9,
                           j < g_nexp ? g_exp[j].nbits : 0);
                }
                other++;
            }
        }
        if (getenv("SNIFF_DUMP"))
            printf("  stats: gated %u lost %u kind %u r_err %u t_err %u t_noframe %u r_noframe %u\n", g_dec.es.gated,
                   g_dec.es.pause_lost, g_dec.es.kind_err, g_dec.st.r_err, g_dec.st.t_err, g_dec.st.t_noframe,
                   g_dec.st.r_noframe);
        printf("  random (%s): %u reader + %u card frames, %u env + %u pause words: %u + %u exact, %u other\n",
               pass ? "chunked" : "whole", nr, nc, g_nenv, g_npw, exact_r, exact_c, other);
        CHECK(exact_r == nr, "reader frames %u of %u", exact_r, nr);
        CHECK(exact_c * 100 >= nc * 99, "card frames %u of %u", exact_c, nc);
        if (exact_c * 100 < nc * 99 && getenv("SNIFF_DUMP")) dump_mismatch(0);
        CHECK(exact_r + exact_c + other == g_ngot && other <= nc - exact_c, "no extra records (%u other)", other);
    }
}

static void test_batch_order(void)
{
    const uint8_t reqa = 0x26, atqa[] = { 0x44, 0 }, other[] = { 0x04, 0 };
    reset_scn();
    const uint64_t lp = reader_frame(FC(2000), &reqa, 7, 30);
    card_frame(lp + FC(1236), atqa, 16, 8, -1, 0, 0, 1);
    card_frame(lp + FC(7000), other, 16, 8, -1, 0, 0, 2);
    make_words();
    for (int chunked = 0; chunked <= 1; chunked++) {
        dec_setup(512, 32, 4096, 16384);
        run(chunked, 512, 32, FC(20000));
        CHECK(g_ngot == (CPF == 10 ? 2u : 3u) && rec_eq(&g_got[0], &g_exp[0], 16) &&
              rec_eq(&g_got[1], &g_exp[1], 16), "request precedes first response (chunked %d)", chunked);
    }
}

#if RF_SYS_PER_FC == 10
static void test_public_only(void)
{
    const uint8_t reqa = 0x26, atqa[] = { 0x44, 0 };
    uint8_t unsupported[] = { 0x60, 0, 0, 0 };
    uint16_t c = crc_a(unsupported, 2);
    unsupported[2] = (uint8_t)c;
    unsupported[3] = (uint8_t)(c >> 8);
    reset_scn();
    /* A reply with no request, an unsupported request with valid CRC, then a reply
     * that would have fit a previous REQA. None can create or reuse a pairing. */
    card_frame(FC(3000), atqa, 16, 8, -1, 0, 0, 1);
    reader_frame(FC(10000), &reqa, 7, 30);
    reader_frame(FC(15000), unsupported, 32, 30);
    card_frame(FC(22000), atqa, 16, 8, -1, 0, 0, 1);
    /* One valid pair, a duplicate reply, and a reply later than 5 ms. */
    reader_frame(FC(30000), &reqa, 7, 30);
    card_frame(FC(33000), atqa, 16, 8, -1, 0, 0, 1);
    card_frame(FC(40000), atqa, 16, 8, -1, 0, 0, 1);
    reader_frame(FC(50000), &reqa, 7, 30);
    card_frame(FC(130000), atqa, 16, 8, -1, 0, 0, 1);
    const uint8_t bad_read[] = { 0x30, 0, 0, 0 };
    reader_frame(FC(140000), bad_read, 32, 30);
    make_words();
    for (int chunked = 0; chunked <= 1; chunked++) {
        dec_setup(512, 32, 4096, 16384);
        run(chunked, 512, 32, FC(160000));
        CHECK(g_ngot == 4u && rec_eq(&g_got[0], &g_exp[1], 16) &&
              rec_eq(&g_got[1], &g_exp[4], 16) && rec_eq(&g_got[2], &g_exp[5], 16) &&
              rec_eq(&g_got[3], &g_exp[7], 16), "public-only pairing (%u records)", g_ngot);
    }
    reset_scn();
    reader_frame(FC(2000), &reqa, 7, 30);
    uint64_t lp = reader_frame(FC(6000), unsupported, 32, 30);
    card_frame(lp + FC(1236), atqa, 16, 8, -1, 0, 0, 1);
    card_frame(lp + FC(7000), atqa, 16, 8, -1, 0, 0, 1);
    lp = reader_frame(FC(25000), &reqa, 7, 30);
    card_frame(lp + FC(540), atqa, 16, 8, -1, 0, 0, 1);
    make_words();
    for (int chunked = 0; chunked <= 1; chunked++) {
        dec_setup(512, 32, 4096, 16384);
        run(chunked, 512, 32, FC(40000));
        CHECK(g_ngot == 2u && rec_eq(&g_got[0], &g_exp[0], 16) &&
              rec_eq(&g_got[1], &g_exp[4], 16), "drop stale and early replies (chunked %d)", chunked);
    }
    /* A meter restart also forgets a pending reply. */
    reset_scn();
    reader_frame(FC(2000), &reqa, 7, 30);
    make_words();
    rf_sniff_dec_restart(&g_dec, 0);
    run(0, 512, 32, FC(4000));
    CHECK(g_dec.reply_bits == 16u, "REQA expects ATQA");
    rf_sniff_dec_restart(&g_dec, 0);
    CHECK(g_dec.reply_bits == 0u, "pending reply cleared by restart");
}

static void test_external_carrier(void)
{
    /* A fixed half-bit grid would drift by over two whole bits over this reply. */
    for (int slow = 0; slow <= 1; slow++) {
        reset_scn();
        uint8_t cmd[5] = { 0x3a, 4, 35, 0, 0 }, d[130];
        uint16_t c = crc_a(cmd, 3);
        cmd[3] = (uint8_t)c; cmd[4] = (uint8_t)(c >> 8);
        for (uint32_t i = 0; i < 128; i++) d[i] = (uint8_t)rnd();
        c = crc_a(d, 128);
        d[128] = (uint8_t)c; d[129] = (uint8_t)(c >> 8);
        const uint64_t sof = reader_frame(FC(2000), cmd, 40, 30) + FC(1236);
        const uint32_t k = g_nd;
        const uint64_t end = card_frame(sof, d, 1040, 8, -1, CPF, 0, 11);
        for (uint32_t i = k; i < g_nd; i++) {
            const uint64_t dt = (g_dips[i].e - sof) / 500u;   /* +/- 0.2% */
            g_dips[i].s = slow ? g_dips[i].s + dt : g_dips[i].s - dt;
            g_dips[i].e = slow ? g_dips[i].e + dt : g_dips[i].e - dt;
        }
        make_words();
        dec_setup(512, 32, 4096, 16384);
        run(0, 512, 32, end + FC(5000));
        uint32_t bad;
        CHECK(all_match(&bad), "track %s external carrier through 128-byte reply", slow ? "slow" : "fast");
    }
}
#endif

/* SNIFF_CAPTURE=<file>: write the m0sim sniff decode bench's capture (tools/m0sim/check_sniff.py,
 * §8.2 budget gate, D-S6.6) and exit. A dense READ loop at the §8.2 sustained rate: per exchange a reader
 * READ (30 blk + CRC_A) and the card's 16-byte block + CRC_A (18 bytes, ~1300 env words), every 8th
 * exchange preceded by REQA / ATQA; reader pause widths 28..40/fc, card edges +-1/fc jitter, no lost
 * edge, exchanges ~3.3 ms apart (~300 answers/s). File (little-endian): "SNF1", u32 ratio, u32 n_env,
 * u32 n_pw, u32 n_exp, n_env x {u64 t, u32 w}, n_pw x {u64 t, u32 w}, n_exp x {u64 sof, u8 dir, u8 crc,
 * u16 nbits, data[(nbits + 7) / 8]} in air order; t / sof in clk_sys since the meters' enable.
 * SNIFF_CAPTURE_BYTES=<n> (M3-S6 review fix, default 16): the card answers n data bytes + CRC_A instead of
 * a 16-byte block (NTAG FAST_READ / ISO-DEP chaining sized answers, back to back at the same pace): the
 * bench of the decode-latency limit. At r10 a non-default size uses FAST_READ for 1..32 whole pages.
 * The env ring absorbs the next exchange during burst decode (docs/m3-design.md §15.14 review fixes). */
static int write_capture(const char *path, uint32_t nx, uint32_t nbytes)
{
    if (nbytes < 1u || nbytes > 254u) nbytes = 16u;
    reset_scn();
    uint64_t t = FC(2000);
    for (uint32_t f = 0; f < nx; f++) {
        if ((f & 7u) == 0u) {
            const uint8_t reqa = 0x26u, atqa[2] = { 0x04u, 0x00u };
            uint64_t lp = reader_frame(t, &reqa, 7, 28 + rnd() % 13);
            t = card_frame(lp + FC(1236), atqa, 16, 8, -1, CPF, 0, rnd()) + FC(1500);
        }
        uint8_t r[5] = { 0x30u, (uint8_t)(f & 63u), 0, 0, 0 }, d[256];
        uint32_t cmd = 2u;
#if RF_SYS_PER_FC == 10
        if (nbytes != 16u) {
            if (nbytes > 128u || (nbytes & 3u)) return 1;
            r[0] = 0x3au;
            r[2] = (uint8_t)(r[1] + nbytes / 4u - 1u);
            cmd = 3u;
        }
#endif
        uint16_t c = crc_a(r, cmd);
        r[cmd] = (uint8_t)c;
        r[cmd + 1u] = (uint8_t)(c >> 8);
        for (uint32_t i = 0; i < nbytes; i++) d[i] = (uint8_t)rnd();
        c = crc_a(d, nbytes);
        d[nbytes] = (uint8_t)c;
        d[nbytes + 1u] = (uint8_t)(c >> 8);
        uint64_t lp = reader_frame(t, r, (cmd + 2u) * 8u, 28 + rnd() % 13);
        t = card_frame(lp + FC(1172 + 64 + rnd() % 64), d, (nbytes + 2u) * 8u, 8, -1, CPF, 0, rnd()) +
            FC(1300 + rnd() % 2000);
    }
    make_words();
    FILE *fp = fopen(path, "wb");
    if (!fp) return 1;
    const uint32_t hdr[5] = { 0x31464E53u, CPF, g_nenv, g_npw, g_nexp };
    fwrite(hdr, 4, 5, fp);
    for (uint32_t i = 0; i < g_nenv; i++) { fwrite(&g_env[i].t, 8, 1, fp); fwrite(&g_env[i].w, 4, 1, fp); }
    for (uint32_t i = 0; i < g_npw; i++) { fwrite(&g_pw[i].t, 8, 1, fp); fwrite(&g_pw[i].w, 4, 1, fp); }
    for (uint32_t i = 0; i < g_nexp; i++) {
        const exp_t *x = &g_exp[i];
        const uint16_t nb = (uint16_t)x->nbits;
        fwrite(&x->sof, 8, 1, fp);
        fputc(x->dir, fp);
        fputc(x->crc, fp);
        fwrite(&nb, 2, 1, fp);
        fwrite(x->data, 1, (nb + 7u) / 8u, fp);
    }
    fclose(fp);
    printf("  capture %s: %u exchanges (answers %u + 2 bytes), %u env + %u pause words, %u frames, %.1f ms of air\n",
           path, nx, nbytes, g_nenv, g_npw, g_nexp, (double)t / (CPF * 13560.0));
    return 0;
}

int main(void)
{
    if (getenv("SNIFF_CAPTURE")) {
        const char *n = getenv("SNIFF_CAPTURE_N");
        const char *nb = getenv("SNIFF_CAPTURE_BYTES");
        return write_capture(getenv("SNIFF_CAPTURE"), n ? (uint32_t)atoi(n) : 40u, nb ? (uint32_t)atoi(nb) : 16u);
    }
    printf("  ratio %u, G_eff %u clk\n", CPF, G_EFF);
    test_math();
    test_exchange();
    test_silence();
    test_restart();
    test_flags();
    test_random();
    test_batch_order();
#if RF_SYS_PER_FC == 10
    test_public_only();
    test_external_carrier();
#endif
    printf("test_sniff14a_dec: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
