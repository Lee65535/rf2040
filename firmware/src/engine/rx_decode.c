// SPDX-License-Identifier: MIT
/* Reader-RX decode (docs/m1-design.md §3.3; BEH-CAP-1, BEH-CAP-5,
 * behaviors.md §6.3): period words -> edge timeline -> ISO/IEC 14443-2
 * Type A PICC->PCD Manchester bits. Pure C. The app places the decoder
 * in SRAM for reader and sniffer sessions at both clock rates.
 *
 * Physical model (106 kbit/s, clk_sys = cycles_per_fc * fc):
 *   subcarrier period P = 16/fc, half-bit H = 64/fc = 4 P, bit = 2 H.
 *   A modulated half yields ~one comparator rising edge per subcarrier
 *   period at a fixed but unknown phase phi in [0, P) of each period;
 *   an unmodulated half yields none (or sparse noise).
 *
 * Algorithm (subcarrier-presence integration per half-bit, arch. §5.2):
 *   0. Deglitch: an edge closer than deglitch_cycles (default P/2) to the
 *      previously ACCEPTED edge is ignored, so carrier-rate chatter around a
 *      subcarrier edge counts once and continuous chatter counts ~2/P.
 *   1. SOF search: the first accepted edge t0 that opens a window
 *      [t0, t0 + H) holding >= halfbit_min_edges edges.
 *   2. Lattice phase: over the edges in [t0, t0 + H + 3P) pick the edge
 *      with the most others within +-P/4 (mod P) — a mode/consensus search
 *      that ignores off-lattice noise — and refine the lattice point to the
 *      mean wrapped residue of its inliers. L0 = lattice point of the
 *      earliest inlier. This is independent of where inside the first
 *      subcarrier period the first edge lands.
 *   3. Grid: the half-bit grid is placed so every lattice edge sits in the
 *      MIDDLE of a P-slot (s = L0 - P/2 + k P), which gives +-P/2 timing
 *      margin for any phi. Among k in -3..3 whose grid shows a D symbol
 *      (first half >= thr, second < thr) the one with the largest
 *      Manchester contrast sum |count(1st half) - count(2nd half)| over
 *      the SOF and the next RX_ALIGN_BITS bits wins (ties: k nearest 0).
 *      A grid one slot off spills an edge of every modulated half into
 *      its neighbour, so this re-aligns when the first real edges were
 *      dropped or a noise edge on the lattice preceded the SOF.
 *      sof_cycle = s, i.e. true modulation start + (phi - P/2): within
 *      +-P/2 of the true SOF start.
 *   4. Bits: per bit count the edges of both halves; 1 = D, 0 = E,
 *      both = collision (stored as 1), none = EOF. Collision additionally
 *      needs >= thr on-lattice edges in both halves (else the half that
 *      has them wins); >= thr + 1 edges coherent among themselves also
 *      count (a second PICC answering a few 1/fc later, ISO allows
 *      0.4 us). Unless RF_RX14A_STRICT, a lone on-lattice edge
 *      against an empty half is a weak bit, except when the next bit is
 *      silent (then it is EOF noise). A slow phase tracker (gain 1/4,
 *      step <= P/8) follows the mean residue of inlier edges.
 *   5. A "frame" of zero data bits (SOF immediately followed by F) is taken
 *      as a noise cluster and the search resumes after t0.
 */
#include "rx_decode.h"

#include <stdint.h>
#include <string.h>

/* M3-S6 (docs/m3-design.md §8.2 budget, D-S6.6): in the app image the sniffer's per-word decode path runs
 * from SRAM (RF_SNIFF_DECODE_RAM=1 for this file, CMakeLists.txt app branch); every other build (the demos,
 * the host tests) compiles exactly the code it compiled before. */
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
#define SNIFF_RAM(name) __attribute__((section(".time_critical.sniff." #name))) name
#else
#define SNIFF_RAM(name) name
#endif

/* M3-S6 (D-S6.6): the SRAM build must not call the SDK's flash-resident division / 64-bit multiply
 * helpers on its per-edge path (an XIP miss each, m3-design.md §8.2 "--xip always-miss"). With
 * RF_SNIFF_DECODE_RAM the few `%`, `/` and 64-bit products below are exact helper-free versions (same
 * results as the C operators for every input; only INT32_MIN / a product past 2^31 fall back to the
 * operator); without it they ARE the C operators, so every other build compiles what it compiled before.
 * p (16 cycles_per_fc <= 16000) and 8 p cannot overflow. */
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
#include "rx_arith.h"   /* rx_udiv / rx_div / rx_mod / rx_mul64 (unit test: tests/host/test_rx_arith.c) */
#define RX_MOD(x, p)   rx_mod((x), (p))
#define RX_DIV(x, p)   rx_div((x), (p))
#define RX_MUL64(a, b) rx_mul64((a), (b))
#else
#define RX_MOD(x, p)   ((x) % (p))
#define RX_DIV(x, p)   ((x) / (p))
#define RX_MUL64(a, b) ((int64_t)(a) * (b))
#endif

#define RX_MAX_CPF     1000u /* sanity bound on cycles_per_fc (P*... fits int32) */
#define RX_CLUSTER_MAX 16u
#define RX_HALF_REC    8u    /* edge times recorded per half for tracking */
#define RX_ALIGN_BITS  8u    /* data bits scored when choosing the grid */

uint32_t rf_rx_edges(const uint32_t *words, uint32_t n, const rf_rx_cfg_t *c,
                     uint32_t *edges_out)
{
    if (words == NULL || c == NULL || edges_out == NULL)
        return 0;
    uint64_t t = 0;
    for (uint32_t k = 0; k < n; k++) {
        uint32_t w = words[k]; /* read before write: edges_out may alias */
        t += (uint64_t)c->count_cycles * w + c->count_offset;
        if (t > UINT32_MAX)
            return k;
        edges_out[k] = (uint32_t)t;
    }
    return n;
}

/* ---- deglitching forward cursor over the edge array ------------------ */

typedef struct {
    const uint32_t *e;
    uint32_t        n;
    uint32_t        i;       /* next raw index */
    int64_t         last;    /* last accepted edge time */
    int64_t         spacing; /* deglitch distance */
} dg_t;

static void SNIFF_RAM(dg_init)(dg_t *d, const uint32_t *e, uint32_t n, int64_t spacing)
{
    d->e = e;
    d->n = n;
    d->i = 0;
    d->last = -((int64_t)1 << 40); /* far before any edge */
    d->spacing = spacing;
}

/* Next accepted edge without consuming it (skips rejected raw edges). */
static bool SNIFF_RAM(dg_peek)(dg_t *d, int64_t *t)
{
    while (d->i < d->n) {
        int64_t x = d->e[d->i];
        if (x - d->last >= d->spacing) {
            *t = x;
            return true;
        }
        d->i++;
    }
    return false;
}

static void SNIFF_RAM(dg_take)(dg_t *d)
{
    d->last = d->e[d->i];
    d->i++;
}

/* Consume accepted edges < b; count (and record up to rmax of) those >= a. */
static uint32_t SNIFF_RAM(dg_count)(dg_t *d, int64_t a, int64_t b, int64_t *rec, uint32_t rmax)
{
    uint32_t k = 0;
    int64_t t;
    while (dg_peek(d, &t) && t < b) {
        dg_take(d);
        if (t >= a) {
            if (rec != NULL && k < rmax)
                rec[k] = t;
            k++;
        }
    }
    return k;
}

/* ---- lattice helpers ------------------------------------------------- */

/* d mod P wrapped to [-P/2, P/2). |d| must fit int32 (callers pass small
 * differences between nearby edges). */
static int32_t SNIFF_RAM(wrap_p)(int64_t d, int32_t p)
{
    int32_t r = RX_MOD((int32_t)d, p);
    if (r < 0)
        r += p;
    if (r >= p / 2)
        r -= p;
    return r;
}

/* round(d / p) for small d, half away from zero */
static int32_t SNIFF_RAM(round_div)(int32_t d, int32_t p)
{
    return d >= 0 ? RX_DIV(d + p / 2, p) : -RX_DIV(-d + p / 2, p);
}

/* Residue of edge t from the centre of its P-slot in a grid starting at a
 * (t >= a, t - a small): in [-P/2, P/2). */
static int32_t SNIFF_RAM(slot_residue)(int64_t t, int64_t a, int32_t p)
{
    return RX_MOD((int32_t)(t - a), p) - p / 2;
}

static int32_t SNIFF_RAM(iabs32)(int32_t x) { return x < 0 ? -x : x; }

/* Step 2: lattice point of the earliest inlier of the cluster. */
static int64_t SNIFF_RAM(lattice_first)(const int64_t *cl, uint32_t ncl, int32_t p, int32_t tol)
{
    uint32_t best_j = 0, best_sup = 0;
    for (uint32_t j = 0; j < ncl; j++) {
        uint32_t sup = 0;
        for (uint32_t k = 0; k < ncl; k++)
            if (iabs32(wrap_p(cl[k] - cl[j], p)) <= tol)
                sup++;
        if (sup > best_sup) {
            best_sup = sup;
            best_j = j;
        }
    }
    int32_t sum = 0; /* <= 16 residues of <= P/4 */
    int32_t nin = 0;
    int64_t first = -1;
    for (uint32_t k = 0; k < ncl; k++) {
        int32_t r = wrap_p(cl[k] - cl[best_j], p);
        if (iabs32(r) <= tol) {
            sum += r;
            nin++;
            if (first < 0)
                first = cl[k];
        }
    }
    int64_t ref = cl[best_j] + RX_DIV(sum, nin); /* nin >= 1 (best_j itself) */
    return ref + RX_MUL64(p, round_div((int32_t)(first - ref), p));
}

/* ---- decode ----------------------------------------------------------- */

typedef struct {
    int64_t  P, H;
    int32_t  p, tol;
    uint32_t thr;
    bool     strict;
    int64_t  end;   /* 0 = unknown */
} rx_par_t;

static void SNIFF_RAM(put_bit)(uint8_t *bits, uint32_t i, bool v)
{
    uint8_t m = (uint8_t)(1u << (i & 7u));
    if (v)
        bits[i >> 3] |= m;
    else
        bits[i >> 3] &= (uint8_t)~m;
}

/* Recorded edges of a half starting at a that sit within +-tol of a slot
 * centre. */
static uint32_t SNIFF_RAM(lattice_inliers)(const int64_t *t, uint32_t h, int64_t a, const rx_par_t *q)
{
    uint32_t k = 0;
    for (uint32_t i = 0; i < h && i < RX_HALF_REC; i++)
        if (iabs32(slot_residue(t[i], a, q->p)) < q->tol)
            k++;
    return k;
}

/* Largest number of recorded edges of a half that share ONE subcarrier
 * lattice of their own (pairwise within +-tol modulo P), whatever its phase
 * relative to the frame lattice. In a collided bit each half is modulated
 * by a different PICC, and ISO/IEC 14443-3 lets PICCs answer up to 0.4 us
 * (~5.4/fc) apart: the later PICC's half is coherent but can sit more than
 * tol off the frame lattice (found by tests/host/test_air14a.c). */
static uint32_t SNIFF_RAM(half_coherent)(const int64_t *t, uint32_t h, const rx_par_t *q)
{
    uint32_t best = 0, m = h < RX_HALF_REC ? h : RX_HALF_REC;
    for (uint32_t j = 0; j < m; j++) {
        uint32_t k = 0;
        for (uint32_t i = 0; i < m; i++)
            if (iabs32(wrap_p(t[i] - t[j], q->p)) <= q->tol)
                k++;
        if (k > best)
            best = k;
    }
    return best;
}

/* Step 4: decode data bits after the SOF that starts at s. */
static rf_status_t SNIFF_RAM(decode_frame)(dg_t w, int64_t s, const rx_par_t *q, uint8_t *bits_out,
                                uint32_t max_bits, uint32_t *nbits, int32_t *coll)
{
    int64_t g = s + 2 * q->H; /* bit 0 start */
    uint32_t nb = 0;
    *coll = -1;
    *nbits = 0;
    if (q->end != 0 && s + 2 * q->H > q->end)
        return RF_FRAMEERR; /* SOF itself truncated */
    for (;;) {
        if (q->end != 0 && g + 2 * q->H > q->end) {
            *nbits = nb;
            return RF_FRAMEERR; /* window closed before EOF was seen */
        }
        int64_t t1[RX_HALF_REC], t2[RX_HALF_REC];
        uint32_t h1 = dg_count(&w, g, g + q->H, t1, RX_HALF_REC);
        uint32_t h2 = dg_count(&w, g + q->H, g + 2 * q->H, t2, RX_HALF_REC);
        bool m1 = h1 >= q->thr, m2 = h2 >= q->thr;
        if (!m1 && !m2 && !q->strict) {
            /* weak half: Manchester has exactly one modulated half, so a
             * single on-lattice edge against an empty half is a bit whose
             * other subcarrier edges were lost. */
            if (h1 == 1 && h2 == 0 && iabs32(slot_residue(t1[0], g, q->p)) < q->tol)
                m1 = true;
            else if (h2 == 1 && h1 == 0 &&
                     iabs32(slot_residue(t2[0], g + q->H, q->p)) < q->tol)
                m2 = true;
            /* ...but not right before silence: inside a frame noise cannot
             * make a weak bit (a real bit is there), at the frame end a
             * lone noise edge in the EOF would append a bogus bit. */
            if (m1 || m2) {
                dg_t la = w;
                int64_t a = g + 2 * q->H;
                if (dg_count(&la, a, a + q->H, NULL, 0) < q->thr &&
                    dg_count(&la, a + q->H, a + 2 * q->H, NULL, 0) < q->thr)
                    m1 = m2 = false;
            }
        }
        if (!m1 && !m2)
            break; /* F = EOF */
        if (m1 && m2) {
            /* collision must be on a subcarrier lattice in BOTH halves:
             * a pair of random noise edges in the idle half of a bit is
             * only ~1/4 as likely to pass as to reach the raw count. A half
             * off the frame lattice still counts when >= thr + 1 of its
             * edges are coherent among themselves (a skewed second PICC;
             * three noise edges in one idle half are far rarer). */
            uint32_t i1 = lattice_inliers(t1, h1, g, q), i2 = lattice_inliers(t2, h2, g + q->H, q);
            if (i1 < q->thr && half_coherent(t1, h1, q) >= q->thr + 1u)
                i1 = q->thr;
            if (i2 < q->thr && half_coherent(t2, h2, q) >= q->thr + 1u)
                i2 = q->thr;
            if (i1 >= q->thr && i2 < q->thr)
                m2 = false;
            else if (i2 >= q->thr && i1 < q->thr)
                m1 = false;
        }
        if (nb >= max_bits) {
            *nbits = nb;
            return RF_PARAM; /* bits_out too small */
        }
        if (m1 && m2 && *coll < 0)
            *coll = (int32_t)nb;
        put_bit(bits_out, nb, m1); /* D -> 1, E -> 0, collision -> 1 */
        nb++;

        /* phase tracking on inlier edges of the modulated half/halves */
        int32_t sum = 0;
        int32_t nin = 0;
        for (uint32_t k = 0; m1 && k < h1 && k < RX_HALF_REC; k++) {
            int32_t r = slot_residue(t1[k], g, q->p);
            if (iabs32(r) < q->tol) { sum += r; nin++; }
        }
        for (uint32_t k = 0; m2 && k < h2 && k < RX_HALF_REC; k++) {
            int32_t r = slot_residue(t2[k], g + q->H, q->p);
            if (iabs32(r) < q->tol) { sum += r; nin++; }
        }
        int64_t step = 0;
        if (nin >= 2) {
            step = RX_DIV(sum, nin) / 4; /* 32-bit: no libgcc ldivmod */
            if (step > q->P / 8) step = q->P / 8;
            if (step < -q->P / 8) step = -q->P / 8;
        }
        g += 2 * q->H + step;
    }
    *nbits = nb;
    return *coll >= 0 ? RF_COLLISION : RF_OK;
}

rf_status_t SNIFF_RAM(rf_rx14a_decode)(const uint32_t *edges, uint32_t n, const rf_rx_cfg_t *c,
                            uint8_t *bits_out, uint32_t max_bits, rf_rx14a_info_t *info)
{
    if (info == NULL)
        return RF_PARAM;
    info->nbits = 0;
    info->coll_bit = -1;
    info->sof_cycle = 0;
    if ((edges == NULL && n != 0) || c == NULL || (bits_out == NULL && max_bits != 0) ||
        c->cycles_per_fc == 0 || c->cycles_per_fc > RX_MAX_CPF)
        return RF_PARAM;
    for (uint32_t i = 1; i < n; i++)
        if (edges[i] < edges[i - 1])
            return RF_PARAM;

    rx_par_t q;
    q.p = (int32_t)(16u * c->cycles_per_fc);
    q.P = q.p;
    q.H = 4 * q.P;
    q.tol = q.p / 4;
    q.thr = c->halfbit_min_edges ? c->halfbit_min_edges : 2u;
    q.strict = (c->flags & RF_RX14A_STRICT) != 0;
    q.end = c->end_cycle;
    int64_t spacing = c->deglitch_cycles ? (int64_t)c->deglitch_cycles : q.P / 2;

    dg_t cs, cb; /* search cursor; trailing cursor (>= 4P behind) for lookback */
    dg_init(&cs, edges, n, spacing);
    cb = cs;
    static const int8_t ks[7] = {0, -1, 1, -2, 2, -3, 3};
    int64_t t0, x;

    while (dg_peek(&cs, &t0)) {
        while (dg_peek(&cb, &x) && x < t0 - 4 * q.P)
            dg_take(&cb);

        /* 1. SOF candidate cluster */
        dg_t w = cs;
        if (dg_count(&w, t0, t0 + q.H, NULL, 0) < q.thr) {
            dg_take(&cs);
            continue;
        }
        int64_t cl[RX_CLUSTER_MAX];
        w = cs;
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
        uint32_t ncl = dg_count(&w, t0, t0 + q.H + q.P + q.P + q.P, cl, RX_CLUSTER_MAX); /* -Os: no lmul */
#else
        uint32_t ncl = dg_count(&w, t0, t0 + q.H + 3 * q.P, cl, RX_CLUSTER_MAX);
#endif
        if (ncl > RX_CLUSTER_MAX)
            ncl = RX_CLUSTER_MAX;

        /* 2. lattice, 3. grid choice */
        int64_t l0 = lattice_first(cl, ncl, q.p, q.tol);
        int64_t best_s = 0;
        int32_t best_score = -1;
        for (unsigned j = 0; j < sizeof ks / sizeof ks[0]; j++) {
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
            int64_t s = l0 - q.P / 2 + RX_MUL64(ks[j], (int32_t)q.P);
#else
            int64_t s = l0 - q.P / 2 + ks[j] * q.P;
#endif
            w = cb;
            uint32_t f = dg_count(&w, s, s + q.H, NULL, 0);
            uint32_t g2 = dg_count(&w, s + q.H, s + 2 * q.H, NULL, 0);
            if (f < q.thr || g2 >= q.thr)
                continue; /* not a D symbol on this grid */
            /* Manchester contrast over SOF + RX_ALIGN_BITS bits: a grid
             * that is one slot off moves edges into the neighbour half */
            int32_t score = (int32_t)(f - g2);
            for (uint32_t b = 1; b <= RX_ALIGN_BITS; b++) {
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
                int64_t a = s + RX_MUL64((int32_t)(2u * b), (int32_t)q.H);
#else
                int64_t a = s + 2 * (int64_t)b * q.H;
#endif
                int32_t h1 = (int32_t)dg_count(&w, a, a + q.H, NULL, 0);
                int32_t h2 = (int32_t)dg_count(&w, a + q.H, a + 2 * q.H, NULL, 0);
                score += h1 > h2 ? h1 - h2 : h2 - h1;
            }
            if (score > best_score) {
                best_score = score;
                best_s = s;
            }
        }
        if (best_score < 0) {
            dg_take(&cs);
            continue;
        }

        /* 4. bits */
        uint32_t nb;
        int32_t coll;
        rf_status_t st = decode_frame(cb, best_s, &q, bits_out, max_bits, &nb, &coll);
        if (st == RF_OK && nb == 0) { /* 5. SOF + immediate EOF: noise */
            dg_take(&cs);
            continue;
        }
        info->nbits = nb;
        info->coll_bit = coll;
        info->sof_cycle = best_s < 0 ? 0u
                        : best_s > (int64_t)UINT32_MAX ? UINT32_MAX : (uint32_t)best_s;
        return st;
    }
    return RF_NORESP;
}
