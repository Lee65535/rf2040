// SPDX-License-Identifier: MIT
/* Deterministic ISO/IEC 15693 air synthesiser (see synth15693.h). Written
 * fresh from the ISO/IEC 15693-2 coding rules and the rf2040 meter format
 * documented in src/pio/rf_rx_env.pio. Test-only. */
#include "synth15693.h"

#include <stdlib.h>

#include "rf_ratio.h"

#define MAXS (1u << 19)   /* waveform steps */

uint32_t synth15693_rand(uint32_t *s)
{
    uint32_t x = *s ? *s : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

static int64_t sym(uint32_t *s, uint32_t j)   /* uniform in [-j, +j] */
{
    if (j == 0u)
        return 0;
    return (int64_t)(synth15693_rand(s) % (2u * j + 1u)) - (int64_t)j;
}

static int64_t scale_ppm(int64_t off, int32_t ppm)
{
    int64_t num = off * (1000000 + (int64_t)ppm);
    return num >= 0 ? (num + 500000) / 1000000 : -((-num + 500000) / 1000000);
}

/* ============================ references ============================ */

uint16_t synth15693_crc(const uint8_t *d, uint32_t n)
{
    uint32_t r = 0xFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t k = 0; k < 8u; k++) {
            uint32_t fb = (r ^ (uint32_t)(d[i] >> k)) & 1u;
            r >>= 1;
            if (fb)
                r ^= 0x8408u;
        }
    }
    return (uint16_t)(~r & 0xFFFFu);
}

uint32_t synth15693_frame(const uint8_t *data, uint32_t n, uint16_t crc_xor, uint8_t *wire, uint32_t max)
{
    if (n + 2u > max)
        return 0;
    for (uint32_t i = 0; i < n; i++)
        wire[i] = data[i];
    uint16_t crc = (uint16_t)(synth15693_crc(data, n) ^ crc_xor);
    wire[n] = (uint8_t)(crc & 0xFFu);
    wire[n + 1u] = (uint8_t)(crc >> 8);
    return n + 2u;
}

uint32_t synth15693_vcd_falls(const uint8_t *wire, uint32_t n, uint32_t coding, uint32_t *fall_nfc,
                              uint32_t max, uint32_t *end_nfc)
{
    uint32_t k = 0, o = 1024u;
#define PUT(x) do { if (k >= max) return 0; fall_nfc[k++] = (x); } while (0)
    PUT(0u);
    PUT(coding == 4u ? 640u : 896u);
    for (uint32_t i = 0; i < n; i++) {
        if (coding == 4u) {
            for (uint32_t j = 0; j < 4u; j++) {
                PUT(o + 256u * ((wire[i] >> (2u * j)) & 3u) + 128u);
                o += 1024u;
            }
        } else {
            PUT(o + 256u * wire[i] + 128u);
            o += 65536u;
        }
    }
    PUT(o + 256u);
#undef PUT
    if (end_nfc)
        *end_nfc = o + 512u;
    return k;
}

static int q_put(uint8_t *lv, uint32_t *k, uint32_t max, uint32_t level, uint32_t cnt)
{
    for (uint32_t i = 0; i < cnt; i++) {
        if (*k >= max)
            return 0;
        lv[(*k)++] = (uint8_t)level;
    }
    return 1;
}

uint32_t synth15693_pcd_q(const uint8_t *wire, uint32_t n, uint32_t coding, uint32_t pause_q, uint8_t *lv,
                          uint32_t max)
{
    uint32_t f[600], end;
    uint32_t nf = synth15693_vcd_falls(wire, n, coding, f, 600, &end);
    if (nf == 0 || end / 32u > max)
        return 0;
    uint32_t nq = end / 32u, k = 0;
    if (!q_put(lv, &k, max, 1, nq))
        return 0;
    for (uint32_t i = 0; i < nf; i++)
        for (uint32_t j = 0; j < pause_q; j++)
            lv[f[i] / 32u + j] = 0;
    return nq;
}

uint32_t synth15693_actions_q(const rf_action_t *a, uint32_t na, uint8_t *lv, uint32_t max)
{
    uint32_t k = 0;
    for (uint32_t i = 0; i < na; i++)
        if (!q_put(lv, &k, max, a[i].level ? 1u : 0u, a[i].ticks))
            return 0;
    return k;
}

uint32_t synth15693_actions_pauses(const rf_action_t *a, uint32_t na, uint32_t *fall_nfc, uint32_t *width_nfc,
                                   uint32_t max, uint32_t *total_nfc)
{
    uint32_t t = 0, k = 0;
    for (uint32_t i = 0; i < na; i++) {
        if (!a[i].level) {
            if (k >= max)
                return 0;
            fall_nfc[k] = t;
            width_nfc[k] = a[i].ticks * SYNTH15693_Q_NFC;
            k++;
        }
        t += a[i].ticks * SYNTH15693_Q_NFC;
    }
    if (total_nfc)
        *total_nfc = t;
    return k;
}

/* periods: 'f' = fs period (chips 1, 0), 'n' = no subcarrier (0, 0) */
static int per_put(uint8_t *chips, uint32_t *k, uint32_t max, char p, uint32_t cnt)
{
    for (uint32_t i = 0; i < cnt; i++) {
        if (*k + 2u > max)
            return 0;
        chips[(*k)++] = (uint8_t)(p == 'f');
        chips[(*k)++] = 0;
    }
    return 1;
}

uint32_t synth15693_vicc_ref(const uint8_t *wire, uint32_t n, int low_rate, uint32_t tail, uint8_t *chips,
                             uint32_t max)
{
    const uint32_t x = low_rate ? 4u : 1u;
    uint32_t k = 0;
    if (!per_put(chips, &k, max, 'n', 24u * x) || !per_put(chips, &k, max, 'f', 24u * x) ||
        !per_put(chips, &k, max, 'n', 8u * x) || !per_put(chips, &k, max, 'f', 8u * x))
        return 0;
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t b = 0; b < 8u; b++) {
            const int one = (wire[i] >> b) & 1u;
            if (!per_put(chips, &k, max, one ? 'n' : 'f', 8u * x) ||
                !per_put(chips, &k, max, one ? 'f' : 'n', 8u * x))
                return 0;
        }
    }
    if (!per_put(chips, &k, max, 'f', 8u * x) || !per_put(chips, &k, max, 'n', 8u * x) ||
        !per_put(chips, &k, max, 'f', 24u * x))
        return 0;
    for (uint32_t i = 0; i < tail; i++) {
        if (k >= max)
            return 0;
        chips[k++] = 0;
    }
    return k;
}

void synth15693_unpack(const uint32_t *words, uint32_t nchips, uint8_t *chips)
{
    for (uint32_t i = 0; i < nchips; i++)
        chips[i] = (uint8_t)((words[i >> 5] >> (i & 31u)) & 1u);
}

/* ============================ meter ============================ */

uint32_t synth15693_geff(uint32_t gap_cyc)
{
    uint32_t g = gap_cyc <= RF_RX_ENV_GAP_BASE_CYCLES ? 0u :
        (gap_cyc - RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES / 2u) / RF_RX_ENV_GAP_STEP_CYCLES;
    return RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES * g;
}

static void meter_common(synth15693_meter_t *m)
{
    m->count_cycles = RF_RX_ENV_COUNT_CYCLES;
    m->off_start = RF_RX_ENV_OFFSET_START;
    m->off_end = RF_RX_ENV_OFFSET_END;
    m->mode = SYNTH15693_DENSE;
    m->edge_phase = 0;
    m->edge_jitter = 0;
    m->drop_pm = 0;
    m->split_pm = 0;
    m->seed = 1;
}

void synth15693_meter_rd(synth15693_meter_t *m)
{
    meter_common(m);
    m->cycles_per_fc = RF_SYS_PER_FC;
    m->gap_cyc = synth15693_geff(4u * RF_SYS_PER_FC);
    m->high_cyc = RF_SYS_PER_FC / 2u;
}

void synth15693_meter_tag(synth15693_meter_t *m)
{
    meter_common(m);
    m->cycles_per_fc = SYNTH15693_TAG_TICKS_PER_FC;
    m->gap_cyc = synth15693_geff(200u);
    m->high_cyc = 2u;
}

typedef struct {
    const synth15693_meter_t *c;
    uint32_t *words, *t_true;
    uint32_t max, n;
    int overflow;
    int64_t q;          /* quantised time of the last word */
    int in_run;
    int64_t last;       /* end of the last HIGH stretch of the open run */
    int64_t last_raw;   /* last edge (monotonic clamp) */
    uint32_t rj, rd;    /* jitter / drop streams */
} meter_t;

static void m_word(meter_t *m, int start, int64_t t)
{
    if (m->n >= m->max) {
        m->overflow = 1;
        return;
    }
    int64_t off = start ? m->c->off_start : m->c->off_end;
    int64_t d = t - m->q - off;
    int64_t cc = (int64_t)m->c->count_cycles;
    uint32_t cnt = d < 0 ? 0u : (uint32_t)(start ? (d + cc - 1) / cc : d / cc);
    m->q += cc * cnt + off;
    if (m->t_true)
        m->t_true[m->n] = (uint32_t)m->q;
    m->words[m->n++] = (start ? 0x80000000u : 0u) | (cnt & 0x7FFFFFFFu);
}

static void m_edge(meter_t *m, int64_t e, int64_t high)
{
    if (e <= m->last_raw)
        e = m->last_raw + 1;          /* jitter must not reorder edges */
    if (e < 0)
        e = 0;
    m->last_raw = e;
    if (!m->in_run) {
        m_word(m, 1, e);
        m->in_run = 1;
        m->last = e + high;
        return;
    }
    if (e - m->last >= (int64_t)m->c->gap_cyc) {
        m_word(m, 0, m->last + m->c->gap_cyc);
        m_word(m, 1, e);
        m->last = e + high;
        return;
    }
    if (e + high > m->last)
        m->last = e + high;
}

static void m_stretch(meter_t *m, int64_t s, int64_t e)
{
    const synth15693_meter_t *c = m->c;
    if (e <= s)
        return;
    const int64_t cpf = c->cycles_per_fc, ph = c->edge_phase;
    if (c->mode == SYNTH15693_STEADY) {
        m_edge(m, s, e - s);
        return;
    }
    int64_t k = (s - ph + cpf - 1) >= 0 ? (s - ph + cpf - 1) / cpf : 0;
    int64_t g0 = ph + k * cpf;
    if (c->mode == SYNTH15693_SPARSE) {
        if (g0 < e)
            m_edge(m, g0, c->high_cyc);
        return;
    }
    /* split: lose edges 1..ms so that the silence just exceeds G and the
     * next START comes 0..2/fc after the END */
    uint32_t ms = 0;
    if (c->split_pm && synth15693_rand(&m->rd) % 1000u < c->split_pm) {
        int64_t mm = (c->gap_cyc + c->high_cyc + cpf - 1) / cpf - 1;
        mm += synth15693_rand(&m->rd) & 1u;
        if (g0 + (mm + 2) * cpf <= e)
            ms = (uint32_t)mm;
    }
    uint32_t idx = 0;
    for (int64_t g = g0; g < e; g += cpf, idx++) {
        if (ms && idx >= 1u && idx <= ms)
            continue;
        if (c->drop_pm && synth15693_rand(&m->rd) % 1000u < c->drop_pm)
            continue;
        int64_t x = g + sym(&m->rj, c->edge_jitter);
        if (x >= e)
            x = e - 1;
        m_edge(m, x, c->high_cyc);
    }
}

/* ---- waveform: steps (t, level), level holds until the next step ---- */
static int64_t g_wt[MAXS], g_tt[MAXS];
static uint8_t g_wl[MAXS], g_tl[MAXS];
static uint32_t g_ns;

static int st_push(int64_t t, uint8_t lv)
{
    if (g_ns && g_wl[g_ns - 1u] == lv)
        return 1;
    if (g_ns && t <= g_wt[g_ns - 1u]) {
        /* a zero-length (or reordered) step: drop the previous one */
        g_ns--;
        if (g_ns && g_wl[g_ns - 1u] == lv)
            return 1;
        if (g_ns && t <= g_wt[g_ns - 1u])
            t = g_wt[g_ns - 1u] + 1;
    }
    if (g_ns >= MAXS)
        return 0;
    g_wt[g_ns] = t;
    g_wl[g_ns] = lv;
    g_ns++;
    return 1;
}

/* force level lv on [t0, t1) */
static int st_force(int64_t t0, int64_t t1, uint8_t lv)
{
    if (t1 <= t0)
        return 1;
    uint32_t n = g_ns, k = 0;
    for (uint32_t i = 0; i < n; i++) {
        g_tt[i] = g_wt[i];
        g_tl[i] = g_wl[i];
    }
    uint8_t after = g_tl[0];
    for (uint32_t i = 0; i < n && g_tt[i] <= t1; i++)
        after = g_tl[i];
    g_ns = 0;
    for (; k < n && g_tt[k] < t0; k++)
        if (!st_push(g_tt[k], g_tl[k]))
            return 0;
    if (!st_push(t0, lv) || !st_push(t1, after))
        return 0;
    for (; k < n; k++)
        if (g_tt[k] > t1 && !st_push(g_tt[k], g_tl[k]))
            return 0;
    return 1;
}

static uint32_t run_meter(const synth15693_meter_t *mc, int64_t T, uint32_t *words, uint32_t max,
                          uint32_t *t_true)
{
    meter_t m = { mc, words, t_true, max, 0, 0, 0, 0, 0, -1, 0, 0 };
    uint32_t seed = mc->seed ? mc->seed : 0x2545F491u;
    m.rj = seed;
    m.rd = (seed ^ 0x5bd1e995u) | 1u;
    for (uint32_t i = 0; i < g_ns; i++) {
        if (!g_wl[i])
            continue;
        int64_t s = g_wt[i];
        int64_t e = i + 1u < g_ns ? g_wt[i + 1u] : T;
        if (e > T)
            e = T;
        m_stretch(&m, s, e);
    }
    if (m.in_run && m.last + (int64_t)mc->gap_cyc <= T)
        m_word(&m, 0, m.last + mc->gap_cyc);
    return m.overflow ? 0 : m.n;
}

/* ============================ VICC -> reader ============================ */

void synth15693_rd_defaults(synth15693_rd_cfg_t *c)
{
    synth15693_meter_rd(&c->m);
    c->present_load_on = 0;
    c->skew_cyc = 0;
    c->bound_jitter = 0;
    c->drift_ppm = 0;
    c->lead_cyc = 160u * RF_SYS_PER_FC;
    c->tail_cyc = 900u * RF_SYS_PER_FC;
    c->noise_n = 0;
}

int64_t synth15693_rd_chip_time(const synth15693_rd_cfg_t *c, int32_t off, uint32_t k)
{
    const int64_t chip = (int64_t)SYNTH15693_CHIP_NFC * c->m.cycles_per_fc;
    int64_t x = (int64_t)k * chip + ((k & 1u) ? c->skew_cyc : 0);
    return (int64_t)c->lead_cyc + off + scale_ppm(x, c->drift_ppm);
}

typedef struct { int64_t t; int d; } ev_t;
static ev_t g_ev[MAXS];

static int ev_cmp(const void *a, const void *b)
{
    const ev_t *x = a, *y = b;
    if (x->t != y->t)
        return x->t < y->t ? -1 : 1;
    return x->d - y->d;    /* -1 (load off) before +1 at the same instant */
}

uint32_t synth15693_rd_words(const synth15693_rd_cfg_t *c, const synth15693_src_t *src, uint32_t nsrc,
                             uint32_t *words, uint32_t max, uint32_t *t_true, uint32_t *end_cyc)
{
    const int64_t cpf = c->m.cycles_per_fc;
    const uint8_t idle = c->present_load_on ? 0u : 1u;
    uint32_t rj = (c->m.seed ? c->m.seed : 1u) ^ 0xA5A5A5A5u;
    uint32_t ne = 0;
    int64_t T = (int64_t)c->lead_cyc;
    for (uint32_t s = 0; s < nsrc; s++) {
        const synth15693_src_t *q = &src[s];
        for (uint32_t k = 0; k < q->nchips; k++) {
            if (!q->chips[k])
                continue;
            if (ne + 2u > MAXS)
                return 0;
            int64_t a = synth15693_rd_chip_time(c, q->offset_cyc, k) + sym(&rj, c->bound_jitter);
            int64_t b = synth15693_rd_chip_time(c, q->offset_cyc, k + 1u) + sym(&rj, c->bound_jitter);
            if (b <= a)
                b = a + 1;
            g_ev[ne].t = a;
            g_ev[ne++].d = 1;
            g_ev[ne].t = b;
            g_ev[ne++].d = -1;
        }
        int64_t e = synth15693_rd_chip_time(c, q->offset_cyc, q->nchips);
        if (e > T)
            T = e;
    }
    qsort(g_ev, ne, sizeof g_ev[0], ev_cmp);
    g_ns = 0;
    st_push(0, idle);
    if (c->noise_n) {
        const int64_t span = (int64_t)c->lead_cyc - 64 * cpf;
        int64_t t = 0;
        for (uint32_t i = 0; i < c->noise_n && span > 0; i++) {
            int64_t step = span / (int64_t)c->noise_n;
            int64_t x = t + (int64_t)(synth15693_rand(&rj) % (uint32_t)(step > 1 ? step / 2 : 1));
            int64_t len = (2 + (int64_t)(synth15693_rand(&rj) % 39u)) * cpf;
            if (x + len >= t + step)
                len = t + step - x - 1;
            if (len > 0 && x > 0) {
                st_push(x, (uint8_t)!idle);
                st_push(x + len, idle);
            }
            t += step;
        }
    }
    int load = 0;
    for (uint32_t i = 0; i < ne; i++) {
        load += g_ev[i].d;
        if (i + 1u < ne && g_ev[i + 1u].t == g_ev[i].t)
            continue;
        const uint8_t p = c->present_load_on ? (uint8_t)(load >= 1) : (uint8_t)(load == 0);
        if (!st_push(g_ev[i].t, p))
            return 0;
    }
    T += (int64_t)c->tail_cyc;
    if (end_cyc)
        *end_cyc = (uint32_t)T;
    return run_meter(&c->m, T, words, max, t_true);
}

/* ============================ VCD -> tag ============================ */

void synth15693_tag_defaults(synth15693_tag_cfg_t *c)
{
    synth15693_meter_tag(&c->m);
    c->start_tick = 3000u;
    c->drift_ppm = 0;
    c->bound_jitter = 0;
    c->ask10 = 0;
    c->slow_ticks = 60u;
    c->ripple_n = 2u;
    c->gl = 0;
    c->ngl = 0;
    c->chat = 0;
    c->nchat = 0;
    c->field_off_tick = 0;
    c->tail_ticks = 30000u;
}

int64_t synth15693_tag_time(const synth15693_tag_cfg_t *c, uint32_t off)
{
    return (int64_t)c->start_tick + scale_ppm((int64_t)off, c->drift_ppm);
}

typedef struct { int64_t a, b; } lo_t;   /* a low interval [a, b) */
static lo_t g_lo[MAXS];

static int lo_cmp(const void *x, const void *y)
{
    const lo_t *p = x, *q = y;
    return p->a < q->a ? -1 : p->a > q->a ? 1 : 0;
}

uint32_t synth15693_tag_words(const synth15693_tag_cfg_t *c, const uint32_t *fall, const uint32_t *width,
                              uint32_t np, uint32_t end_off, uint32_t *words, uint32_t max, uint32_t *t_true,
                              uint32_t *end_tick)
{
    uint32_t rj = (c->m.seed ? c->m.seed : 1u) ^ 0x3C3C3C3Cu;
    uint32_t nl = 0;
#define LO(x, y) do { if (nl >= MAXS) return 0; g_lo[nl].a = (x); g_lo[nl].b = (y); nl++; } while (0)
    for (uint32_t i = 0; i < np; i++) {
        int64_t a = synth15693_tag_time(c, fall[i]) + sym(&rj, c->bound_jitter);
        int64_t b = synth15693_tag_time(c, fall[i] + width[i]) + sym(&rj, c->bound_jitter);
        if (c->ask10) {
            a += (int64_t)(synth15693_rand(&rj) % (c->slow_ticks + 1u));
            b -= (int64_t)(synth15693_rand(&rj) % (c->slow_ticks + 1u));
        }
        if (b <= a)
            continue;
        if (!c->ask10 || c->ripple_n == 0u) {
            LO(a, b);
            continue;
        }
        /* chatter next to each crossing: short highs inside the low */
        int64_t x = a;
        for (uint32_t r = 0; r < c->ripple_n; r++) {
            int64_t lo = 4 + (int64_t)(synth15693_rand(&rj) % 27u);
            int64_t hi = 4 + (int64_t)(synth15693_rand(&rj) % 27u);
            if (x + lo + hi + 260 >= b)
                break;
            LO(x, x + lo);
            x += lo + hi;
        }
        int64_t y = b, stack[16];
        uint32_t ns = 0;
        for (uint32_t r = 0; r < c->ripple_n && ns + 2u <= 16u; r++) {
            int64_t lo = 4 + (int64_t)(synth15693_rand(&rj) % 27u);
            int64_t hi = 4 + (int64_t)(synth15693_rand(&rj) % 27u);
            if (y - lo - hi - 260 <= x)
                break;
            stack[ns++] = y - lo;
            stack[ns++] = y;
            y -= lo + hi;
        }
        LO(x, y);
        while (ns) {
            int64_t e2 = stack[--ns], s2 = stack[--ns];
            LO(s2, e2);
        }
    }
    for (uint32_t i = 0; i < c->nchat; i++)
        for (int64_t t = c->chat[i].t0; t + 80 <= (int64_t)c->chat[i].t1; t += 160)
            LO(t, t + 80);
#undef LO
    qsort(g_lo, nl, sizeof g_lo[0], lo_cmp);
    g_ns = 0;
    st_push(0, 1);
    int64_t open_a = -1, open_b = -1;
    for (uint32_t i = 0; i < nl; i++) {
        if (open_b >= 0 && g_lo[i].a <= open_b) {
            if (g_lo[i].b > open_b)
                open_b = g_lo[i].b;
            continue;
        }
        if (open_b >= 0 && (!st_push(open_a, 0) || !st_push(open_b, 1)))
            return 0;
        open_a = g_lo[i].a;
        open_b = g_lo[i].b;
    }
    if (open_b >= 0 && (!st_push(open_a, 0) || !st_push(open_b, 1)))
        return 0;
    const int64_t T = synth15693_tag_time(c, end_off) + (int64_t)c->tail_ticks;
    for (uint32_t i = 0; i < c->ngl; i++)
        if (!st_force(c->gl[i].t, (int64_t)c->gl[i].t + c->gl[i].len, c->gl[i].level))
            return 0;
    if (c->field_off_tick && !st_force(c->field_off_tick, T + 1, 0))
        return 0;
    if (end_tick)
        *end_tick = (uint32_t)T;
    return run_meter(&c->m, T, words, max, t_true);
}
