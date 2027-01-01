// SPDX-License-Identifier: MIT
/* Deterministic ISO 14443 Type B air synthesiser (see synth14b.h). Written
 * fresh from the Type B coding rules and the rf2040 meter format documented
 * in src/pio/rf_rx_env.pio. Test-only. */
#include "synth14b.h"

#include "rf_ratio.h"

#define MAXS (1u << 18)   /* waveform steps */

uint32_t synth14b_rand(uint32_t *s)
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
    return (int64_t)(synth14b_rand(s) % (2u * j + 1u)) - (int64_t)j;
}

/* ============================ references ============================ */

uint16_t synth14b_crc(const uint8_t *d, uint32_t n)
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

uint32_t synth14b_frame(const uint8_t *data, uint32_t n, uint16_t crc_xor, uint8_t *wire,
                        uint32_t max)
{
    if (n + 2u > max)
        return 0;
    for (uint32_t i = 0; i < n; i++)
        wire[i] = data[i];
    uint16_t crc = (uint16_t)(synth14b_crc(data, n) ^ crc_xor);
    wire[n] = (uint8_t)(crc & 0xFFu);
    wire[n + 1u] = (uint8_t)(crc >> 8);
    return n + 2u;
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

uint32_t synth14b_pcd_q(const uint8_t *wire, uint32_t n, uint32_t sof_low_q, uint32_t sof_high_q,
                        uint32_t egt_q, uint32_t eof_q, uint8_t *lv, uint32_t max)
{
    uint32_t k = 0;
    if (!q_put(lv, &k, max, 0, sof_low_q) || !q_put(lv, &k, max, 1, sof_high_q))
        return 0;
    for (uint32_t i = 0; i < n; i++) {
        if (!q_put(lv, &k, max, 0, 4))                       /* start */
            return 0;
        for (uint32_t b = 0; b < 8u; b++)
            if (!q_put(lv, &k, max, (wire[i] >> b) & 1u, 4))
                return 0;
        if (!q_put(lv, &k, max, 1, 4) || !q_put(lv, &k, max, 1, egt_q))   /* stop, EGT */
            return 0;
    }
    if (!q_put(lv, &k, max, 0, eof_q))
        return 0;
    return k;
}

uint32_t synth14b_actions_q(const rf_action_t *a, uint32_t na, uint8_t *lv, uint32_t max)
{
    uint32_t k = 0;
    for (uint32_t i = 0; i < na; i++)
        if (!q_put(lv, &k, max, a[i].level ? 1u : 0u, a[i].ticks))
            return 0;
    return k;
}

static int chip_put(uint8_t *chips, uint8_t *logic, uint32_t *k, uint32_t max, uint32_t v,
                    uint32_t cnt)
{
    for (uint32_t i = 0; i < cnt; i++) {
        if (*k >= max)
            return 0;
        uint32_t even = (*k & 1u) == 0u;
        chips[*k] = (uint8_t)(v == 2u ? 0u : (even == v));   /* logic 1: load on in the even chip */
        if (logic)
            logic[*k] = (uint8_t)v;
        (*k)++;
    }
    return 1;
}

uint32_t synth14b_picc_chips(const uint8_t *wire, uint32_t n, const synth14b_picc_fmt_t *f,
                             uint8_t *chips, uint8_t *logic, uint32_t max)
{
    uint32_t k = 0;
    if (!chip_put(chips, logic, &k, max, 1, f->tr1) || !chip_put(chips, logic, &k, max, 0, f->sof0) ||
        !chip_put(chips, logic, &k, max, 1, f->sof1))
        return 0;
    for (uint32_t i = 0; i < n; i++) {
        if (!chip_put(chips, logic, &k, max, 0, 16))
            return 0;
        for (uint32_t b = 0; b < 8u; b++)
            if (!chip_put(chips, logic, &k, max, (wire[i] >> b) & 1u, 16))
                return 0;
        if (!chip_put(chips, logic, &k, max, 1, 16 + f->egt))
            return 0;
    }
    if (!chip_put(chips, logic, &k, max, 0, f->eof) || !chip_put(chips, logic, &k, max, 2, f->tail))
        return 0;
    return k;
}

void synth14b_unpack(const uint32_t *words, uint32_t nchips, uint8_t *chips)
{
    for (uint32_t i = 0; i < nchips; i++)
        chips[i] = (uint8_t)((words[i >> 5] >> (i & 31u)) & 1u);
}

/* ============================ meter ============================ */

uint32_t synth14b_geff(uint32_t gap_cyc)
{
    uint32_t g = gap_cyc <= RF_RX_ENV_GAP_BASE_CYCLES ? 0u :
        (gap_cyc - RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES / 2u) / RF_RX_ENV_GAP_STEP_CYCLES;
    return RF_RX_ENV_GAP_BASE_CYCLES + RF_RX_ENV_GAP_STEP_CYCLES * g;
}

static void meter_common(synth14b_meter_t *m)
{
    m->count_cycles = RF_RX_ENV_COUNT_CYCLES;
    m->off_start = RF_RX_ENV_OFFSET_START;
    m->off_end = RF_RX_ENV_OFFSET_END;
    m->mode = SYNTH14B_DENSE;
    m->edge_phase = 0;
    m->edge_jitter = 0;
    m->drop_pm = 0;
    m->split_pm = 0;
    m->seed = 1;
}

void synth14b_meter_rd(synth14b_meter_t *m)
{
    meter_common(m);
    m->cycles_per_fc = RF_SYS_PER_FC;
    m->gap_cyc = synth14b_geff(4u * RF_SYS_PER_FC);
    m->high_cyc = RF_SYS_PER_FC / 2u;
}

void synth14b_meter_tag(synth14b_meter_t *m)
{
    meter_common(m);
    m->cycles_per_fc = SYNTH14B_TAG_TICKS_PER_FC;
    m->gap_cyc = synth14b_geff(80u);
    m->high_cyc = 2u;
}

typedef struct {
    const synth14b_meter_t *c;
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
    const synth14b_meter_t *c = m->c;
    if (e <= s)
        return;
    const int64_t cpf = c->cycles_per_fc, ph = c->edge_phase;
    if (c->mode == SYNTH14B_STEADY) {
        m_edge(m, s, e - s);
        return;
    }
    int64_t k = (s - ph + cpf - 1) >= 0 ? (s - ph + cpf - 1) / cpf : 0;
    int64_t g0 = ph + k * cpf;
    if (c->mode == SYNTH14B_SPARSE) {
        if (g0 < e)
            m_edge(m, g0, c->high_cyc);
        return;
    }
    /* split: lose edges 1..ms so that the silence just exceeds G and the
     * next START comes 0..2/fc after the END */
    uint32_t ms = 0;
    if (c->split_pm && synth14b_rand(&m->rd) % 1000u < c->split_pm) {
        int64_t mm = (c->gap_cyc + c->high_cyc + cpf - 1) / cpf - 1;
        mm += synth14b_rand(&m->rd) & 1u;
        if (g0 + (mm + 2) * cpf <= e)
            ms = (uint32_t)mm;
    }
    uint32_t idx = 0;
    for (int64_t g = g0; g < e; g += cpf, idx++) {
        if (ms && idx >= 1u && idx <= ms)
            continue;
        if (c->drop_pm && synth14b_rand(&m->rd) % 1000u < c->drop_pm)
            continue;
        m_edge(m, g + sym(&m->rj, c->edge_jitter), c->high_cyc);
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
    if (g_ns && t <= g_wt[g_ns - 1u])
        t = g_wt[g_ns - 1u] + 1;      /* keep strictly increasing */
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

static uint32_t run_meter(const synth14b_meter_t *mc, int64_t T, int64_t drop_below,
                          uint32_t stretch_drop_pm, uint32_t *words, uint32_t max, uint32_t *t_true)
{
    meter_t m = { mc, words, t_true, max, 0, 0, 0, 0, 0, -1, 0, 0 };
    uint32_t seed = mc->seed ? mc->seed : 0x2545F491u;
    m.rj = seed;
    m.rd = (seed ^ 0x5bd1e995u) | 1u;
    uint32_t rs = (seed * 2654435761u) | 1u;
    for (uint32_t i = 0; i < g_ns; i++) {
        if (!g_wl[i])
            continue;
        int64_t s = g_wt[i];
        int64_t e = i + 1u < g_ns ? g_wt[i + 1u] : T;
        if (e > T)
            e = T;
        if (stretch_drop_pm && e - s < drop_below && synth14b_rand(&rs) % 1000u < stretch_drop_pm)
            continue;
        m_stretch(&m, s, e);
    }
    if (m.in_run && m.last + (int64_t)mc->gap_cyc <= T)
        m_word(&m, 0, m.last + mc->gap_cyc);
    return m.overflow ? 0 : m.n;
}

/* ============================ PICC -> reader ============================ */

void synth14b_rd_defaults(synth14b_rd_cfg_t *c)
{
    synth14b_meter_rd(&c->m);
    c->present_load_on = 0;
    c->skew_cyc = 0;
    c->bound_jitter = 0;
    c->drift_ppm = 0;
    c->stretch_drop_pm = 0;
    c->lead_cyc = 200u * RF_SYS_PER_FC;
    c->tail_cyc = 400u * RF_SYS_PER_FC;
    c->noise_n = 0;
}

int64_t synth14b_rd_chip_time(const synth14b_rd_cfg_t *c, uint32_t k)
{
    const int64_t chip = (int64_t)SYNTH14B_CHIP_NFC * c->m.cycles_per_fc;
    int64_t off = (int64_t)k * chip + ((k & 1u) ? c->skew_cyc : 0);
    int64_t num = off * (1000000 + (int64_t)c->drift_ppm);
    off = num >= 0 ? (num + 500000) / 1000000 : -((-num + 500000) / 1000000);
    return (int64_t)c->lead_cyc + off;
}

uint32_t synth14b_rd_words(const synth14b_rd_cfg_t *c, const uint8_t *chips, uint32_t nchips,
                           uint32_t *words, uint32_t max, uint32_t *t_true, uint32_t *end_cyc)
{
    const int64_t cpf = c->m.cycles_per_fc;
    const uint8_t idle = c->present_load_on ? 0u : 1u;
    uint32_t rj = (c->m.seed ? c->m.seed : 1u) ^ 0xA5A5A5A5u;
    g_ns = 0;
    st_push(0, idle);
    /* noise flips in the lead */
    if (c->noise_n) {
        const int64_t span = (int64_t)c->lead_cyc - 64 * cpf;
        int64_t t = 0;
        for (uint32_t i = 0; i < c->noise_n && span > 0; i++) {
            int64_t step = span / (int64_t)c->noise_n;
            int64_t x = t + (int64_t)(synth14b_rand(&rj) % (uint32_t)(step > 1 ? step / 2 : 1));
            int64_t len = (2 + (int64_t)(synth14b_rand(&rj) % 39u)) * cpf;
            if (x + len >= t + step)
                len = t + step - x - 1;
            if (len > 0 && x > 0) {
                st_push(x, (uint8_t)!idle);
                st_push(x + len, idle);
            }
            t += step;
        }
    }
    uint8_t cur = idle;
    for (uint32_t k = 0; k <= nchips; k++) {
        uint8_t p = k < nchips ? (uint8_t)((chips[k] ? 1u : 0u) == c->present_load_on) : idle;
        if (p == cur)
            continue;
        if (!st_push(synth14b_rd_chip_time(c, k) + sym(&rj, c->bound_jitter), p))
            return 0;
        cur = p;
    }
    const int64_t T = synth14b_rd_chip_time(c, nchips) + (int64_t)c->tail_cyc;
    if (end_cyc)
        *end_cyc = (uint32_t)T;
    return run_meter(&c->m, T, 4 * 16 * cpf, c->stretch_drop_pm, words, max, t_true);
}

/* ============================ reader -> tag ============================ */

void synth14b_tag_defaults(synth14b_tag_cfg_t *c)
{
    synth14b_meter_tag(&c->m);
    c->start_tick = 2000u;
    c->drift_ppm = 0;
    c->bound_jitter = 0;
    c->gl = 0;
    c->ngl = 0;
    c->field_off_tick = 0;
    c->tail_ticks = 20000u;
}

int64_t synth14b_tag_q_time(const synth14b_tag_cfg_t *c, uint32_t k)
{
    int64_t off = (int64_t)k * SYNTH14B_Q_TICKS;
    int64_t num = off * (1000000 + (int64_t)c->drift_ppm);
    off = num >= 0 ? (num + 500000) / 1000000 : -((-num + 500000) / 1000000);
    return (int64_t)c->start_tick + off;
}

uint32_t synth14b_tag_words(const synth14b_tag_cfg_t *c, const uint8_t *q, uint32_t nq,
                            uint32_t *words, uint32_t max, uint32_t *t_true, uint32_t *end_tick)
{
    uint32_t rj = (c->m.seed ? c->m.seed : 1u) ^ 0x3C3C3C3Cu;
    g_ns = 0;
    st_push(0, 1);
    uint8_t cur = 1;
    for (uint32_t k = 0; k <= nq; k++) {
        uint8_t lv = k < nq ? (q[k] ? 1u : 0u) : 1u;
        if (lv == cur)
            continue;
        if (!st_push(synth14b_tag_q_time(c, k) + sym(&rj, c->bound_jitter), lv))
            return 0;
        cur = lv;
    }
    const int64_t T = synth14b_tag_q_time(c, nq) + (int64_t)c->tail_ticks;
    for (uint32_t i = 0; i < c->ngl; i++)
        if (!st_force(c->gl[i].t, (int64_t)c->gl[i].t + c->gl[i].len, c->gl[i].level))
            return 0;
    if (c->field_off_tick && !st_force(c->field_off_tick, T + 1, 0))
        return 0;
    if (end_tick)
        *end_tick = (uint32_t)T;
    return run_meter(&c->m, T, 0, 0, words, max, t_true);
}
