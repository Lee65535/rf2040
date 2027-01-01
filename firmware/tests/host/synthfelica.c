// SPDX-License-Identifier: MIT
/* Deterministic FeliCa air synthesiser (see synthfelica.h). Written fresh
 * from the FeliCa coding rules and the rf2040 meter formats of
 * docs/m2c-felica-design.md §5.1 / §6. Test-only. */
#include "synthfelica.h"

#include "rf_ratio.h"

#define HALF_NFC   32u
#define HALF_TICKS 160u

uint32_t synthfelica_rand(uint32_t *s)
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
    return (int64_t)(synthfelica_rand(s) % (2u * j + 1u)) - (int64_t)j;
}

uint16_t synthfelica_crc(const uint8_t *p, uint32_t n)
{
    /* bit-serial long division of the message (MSB first) by x^16+x^12+x^5+1 */
    uint32_t r = 0u;
    for (uint32_t i = 0; i < n; i++) {
        for (int k = 7; k >= 0; k--) {
            uint32_t in = (p[i] >> k) & 1u;
            uint32_t top = ((r >> 15) & 1u) ^ in;
            r = (r << 1) & 0xFFFFu;
            if (top)
                r ^= 0x1021u;
        }
    }
    return (uint16_t)r;
}

uint32_t synthfelica_wire(const uint8_t *pkt, uint32_t preamble_bytes, uint16_t crc_xor,
                          uint8_t *out, uint32_t max)
{
    uint32_t len = pkt[0];
    uint32_t n = preamble_bytes + 2u + len + 2u;
    if (n > max)
        return 0;
    uint32_t k = 0;
    for (uint32_t i = 0; i < preamble_bytes; i++)
        out[k++] = 0x00;
    out[k++] = 0xB2;
    out[k++] = 0x4D;
    for (uint32_t i = 0; i < len; i++)
        out[k++] = pkt[i];
    uint16_t crc = (uint16_t)(synthfelica_crc(pkt, len) ^ crc_xor);
    out[k++] = (uint8_t)(crc >> 8);
    out[k++] = (uint8_t)crc;
    return k;
}

uint32_t synthfelica_tag_halves(const uint8_t *bytes, uint32_t nbytes, uint32_t preamble_bits,
                                uint32_t tail, uint8_t *halves, uint32_t max)
{
    uint32_t nh = 2u * (preamble_bits + 8u * nbytes) + tail;
    if (nh > max)
        return 0;
    uint32_t k = 0;
    for (uint32_t i = 0; i < preamble_bits; i++) {
        halves[k++] = 1;
        halves[k++] = 0;
    }
    for (uint32_t i = 0; i < nbytes; i++) {
        for (int b = 7; b >= 0; b--) {
            unsigned v = (bytes[i] >> b) & 1u;
            halves[k++] = v ? 0 : 1;
            halves[k++] = v ? 1 : 0;
        }
    }
    for (uint32_t i = 0; i < tail; i++)
        halves[k++] = 0;
    return nh;
}

uint32_t synthfelica_pcd_halves(const uint8_t *bytes, uint32_t nbytes, uint8_t *halves,
                                uint32_t max)
{
    uint32_t nh = 16u * nbytes;
    if (nh > max)
        return 0;
    uint32_t k = 0;
    for (uint32_t i = 0; i < nbytes; i++) {
        for (int b = 7; b >= 0; b--) {
            unsigned v = (bytes[i] >> b) & 1u;
            halves[k++] = v ? 1 : 0;
            halves[k++] = v ? 0 : 1;
        }
    }
    return nh;
}

uint32_t synthfelica_actions_halves(const rf_action_t *a, uint32_t na, uint8_t *halves,
                                    uint32_t max)
{
    uint32_t k = 0;
    for (uint32_t i = 0; i < na; i++) {
        for (uint32_t t = 0; t < a[i].ticks; t++) {
            if (k >= max)
                return 0;
            halves[k++] = a[i].level ? 1 : 0;
        }
    }
    return k;
}

void synthfelica_unpack(const uint32_t *words, uint32_t nhalves, uint8_t *halves)
{
    for (uint32_t i = 0; i < nhalves; i++)
        halves[i] = (uint8_t)((words[i >> 5] >> (i & 31u)) & 1u);
}

void synthfelica_env_defaults(synthfelica_env_cfg_t *c)
{
    c->cycles_per_fc = RF_SYS_PER_FC;
    c->half_nfc = HALF_NFC;
    c->count_cycles = SYNTHFELICA_ENV_COUNT_CYCLES;
    c->off_start = SYNTHFELICA_ENV_OFF_START;
    c->off_end = SYNTHFELICA_ENV_OFF_END;
    c->gap_cyc = 4u * RF_SYS_PER_FC;
    c->high_cyc = RF_SYS_PER_FC / 2u;
    c->present_load_on = 0;
    c->sparse = 0;
    c->edge_phase = 0;
    c->edge_jitter = 0;
    c->bound_jitter = 0;
    c->drop_pm = 0;
    c->tail_cyc = 64u * RF_SYS_PER_FC;
    c->seed = 1;
}

/* ---- meter model ---- */
typedef struct {
    const synthfelica_env_cfg_t *c;
    uint32_t *words, *t_true;
    uint32_t max, n;
    int overflow;
    int64_t q;          /* quantised time of the last word */
    int in_run;
    int64_t last;       /* end of the last HIGH stretch of the open run (edge + high_cyc) */
    int64_t last_raw;   /* last edge emitted (monotonic clamp) */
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
    /* START: the PIO reports the first high sample, i.e. at/after the rise
     * (ceil); END: within +-3 clk of last high + G_eff (floor). */
    uint32_t cnt = d < 0 ? 0u : (uint32_t)(start ? (d + cc - 1) / cc : d / cc);
    m->q += (int64_t)m->c->count_cycles * cnt + off;
    if (m->t_true)
        m->t_true[m->n] = (uint32_t)m->q;
    m->words[m->n++] = (start ? 0x80000000u : 0u) | (cnt & 0x7FFFFFFFu);
}

static void m_edge(meter_t *m, int64_t e)
{
    if (e <= m->last_raw)
        e = m->last_raw + 1;          /* jitter must not reorder edges */
    if (e < 0)
        e = 0;
    m->last_raw = e;
    if (!m->in_run) {
        m_word(m, 1, e);
        m->in_run = 1;
    } else if (e - m->last >= (int64_t)m->c->gap_cyc) {
        m_word(m, 0, m->last + m->c->gap_cyc);
        m_word(m, 1, e);
    }
    m->last = e + (int64_t)m->c->high_cyc;
}

static void stretch(meter_t *m, int64_t s, int64_t e, int jit_s, int jit_e)
{
    const synthfelica_env_cfg_t *c = m->c;
    if (jit_s)
        s += sym(&m->rj, c->bound_jitter);
    if (jit_e)
        e += sym(&m->rj, c->bound_jitter);
    if (e <= s)
        return;
    int64_t cpf = c->cycles_per_fc;
    int64_t ph = c->edge_phase;
    int64_t k = (s - ph + cpf - 1) >= 0 ? (s - ph + cpf - 1) / cpf : 0;
    for (int64_t g = ph + k * cpf; g < e; g += cpf) {
        if (!c->sparse && c->drop_pm && synthfelica_rand(&m->rd) % 1000u < c->drop_pm)
            continue;
        m_edge(m, g + sym(&m->rj, c->edge_jitter));
        if (c->sparse)
            break;
    }
}

uint32_t synthfelica_env_words(const synthfelica_env_cfg_t *c, const synthfelica_burst_t *b,
                               uint32_t nb, uint32_t *words, uint32_t max, uint32_t *end_cyc,
                               uint32_t *t_true)
{
    meter_t m = { c, words, t_true, max, 0, 0, 0, 0, 0, -1, 0, 0 };
    uint32_t seed = c->seed ? c->seed : 0x2545F491u;
    m.rj = seed;
    m.rd = (seed ^ 0x5bd1e995u) | 1u;
    const int64_t H = (int64_t)c->half_nfc * c->cycles_per_fc;
    int64_t T = nb ? (int64_t)b[nb - 1].start_cyc + (int64_t)b[nb - 1].nhalves * H : 0;
    T += c->tail_cyc;

    const int idle_p = c->present_load_on ? 0 : 1;
    int cur = idle_p;
    int64_t ss = 0;               /* open stretch start */
    int ss_jit = 0;               /* stretch started at cycle 0: no jitter */
    for (uint32_t i = 0; i < nb; i++) {
        for (uint32_t k = 0; k <= b[i].nhalves; k++) {
            int64_t t = (int64_t)b[i].start_cyc + (int64_t)k * H;
            int p = k < b[i].nhalves ? ((b[i].halves[k] ? 1 : 0) == (c->present_load_on ? 1 : 0))
                                     : idle_p;
            if (p == cur)
                continue;
            if (cur)
                stretch(&m, ss, t, ss_jit, 1);
            else {
                ss = t;
                ss_jit = 1;
            }
            cur = p;
        }
    }
    if (cur)
        stretch(&m, ss, T, ss_jit, 0);
    if (m.in_run && m.last + (int64_t)c->gap_cyc <= T)
        m_word(&m, 0, m.last + c->gap_cyc);
    if (end_cyc)
        *end_cyc = (uint32_t)T;
    return m.overflow ? 0 : m.n;
}

uint32_t synthfelica_pcd_edges(const synthfelica_pcd_cfg_t *c, const uint8_t *halves,
                               uint32_t nhalves, uint32_t *ticks, uint32_t max)
{
    uint32_t rj = c->seed ? c->seed : 0x6D2B79F5u;
    uint32_t n = 0;
    int prev = 1;
    for (uint32_t k = 0; k < nhalves; k++) {
        int lv = halves[k] ? 1 : 0;
        if (prev == 1 && lv == 0) {
            int64_t T = (int64_t)k * HALF_TICKS;
            int64_t num = T * (1000000 + (int64_t)c->drift_ppm);
            T = num >= 0 ? (num + 500000) / 1000000 : -((-num + 500000) / 1000000);
            T += sym(&rj, c->jitter);
            if (n >= max)
                return 0;
            ticks[n++] = c->start_tick + (uint32_t)T;
        }
        prev = lv;
    }
    return n;
}

uint32_t synthfelica_pause_words(const uint32_t *ticks, uint32_t n, uint32_t *words, uint32_t *q)
{
    uint32_t t = 0;
    for (uint32_t k = 0; k < n; k++) {
        int32_t iv = (int32_t)(ticks[k] - t);
        uint32_t w = iv < 5 ? 0u : ((uint32_t)iv - 5u) >> 1;
        words[k] = w;
        t += 2u * w + 5u;
        if (q)
            q[k] = t;
    }
    return n;
}
