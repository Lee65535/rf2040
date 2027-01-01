// SPDX-License-Identifier: MIT
/* Deterministic 14A PICC->PCD capture synthesiser (see synth14a.h).
 * Written fresh from ISO/IEC 14443-2 Type A framing (behaviors.md §6.3):
 * subcarrier fs = fc/16, half-bit = 64/fc = 4 subcarrier periods,
 * D = 1st half modulated, E = 2nd half, F = none; SOF = D, EOF = F. */
#include "synth14a.h"

#include <stdlib.h>

uint32_t synth14a_rand(uint32_t *state)
{
    uint32_t x = *state ? *state : 0x9E3779B9u;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

uint32_t synth14a_halves(const uint8_t *bits, uint32_t nbits, int32_t coll_bit,
                         uint8_t *halves, uint32_t max)
{
    uint32_t need = 2u * (nbits + 2u);
    if (need > max)
        return 0;
    uint32_t h = 0;
    halves[h++] = 1; /* SOF = D */
    halves[h++] = 0;
    for (uint32_t i = 0; i < nbits; i++) {
        bool one = (bits[i >> 3] >> (i & 7u)) & 1u;
        bool coll = (int32_t)i == coll_bit;
        halves[h++] = (uint8_t)(one || coll);
        halves[h++] = (uint8_t)(!one || coll);
    }
    halves[h++] = 0; /* EOF = F */
    halves[h++] = 0;
    return h;
}

static int cmp_i64(const void *a, const void *b)
{
    int64_t x = *(const int64_t *)a, y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

uint32_t synth14a_words(const synth14a_cfg_t *s, const uint8_t *halves, uint32_t nhalves,
                        uint32_t *words, uint32_t max_words, uint32_t *end_cycle,
                        uint32_t *edges_true)
{
    uint32_t rng = s->seed ? s->seed : 1u;
    const double scale = 1.0 + (double)s->drift_ppm * 1e-6;
    const int64_t p = 16 * (int64_t)s->cycles_per_fc;   /* subcarrier period */
    const int64_t hb = 64 * (int64_t)s->cycles_per_fc;  /* half-bit */
    const int64_t bit = 2 * hb;
    int64_t frame_end = s->start_cycle + (int64_t)((double)(nhalves * hb) * scale);
    int64_t end = frame_end + s->tail_cycles;

    uint64_t lam_num = (uint64_t)s->noise_per_kbit * (uint64_t)end;
    uint64_t lam_den = 1000u * (uint64_t)bit;
    uint32_t nnoise = (uint32_t)(lam_num / lam_den);
    if ((synth14a_rand(&rng) % lam_den) < lam_num % lam_den) /* fractional part */
        nnoise++;

    size_t cap = (size_t)nhalves * 4u * (1u + s->chatter) + nnoise + 1u;
    int64_t *ev = malloc(cap * sizeof *ev);
    if (ev == NULL)
        return 0;
    size_t ne = 0;

    for (uint32_t h = 0; h < nhalves; h++) {
        if (!halves[h])
            continue;
        for (int64_t m = 0; m < 4; m++) {
            double rel = (double)(h * hb + (int64_t)s->edge_phase + m * p) * scale;
            int64_t t = s->start_cycle + (int64_t)rel;
            if (s->jitter)
                t += (int64_t)(synth14a_rand(&rng) % (2u * s->jitter + 1u)) - (int64_t)s->jitter;
            for (uint32_t c = 0; c <= s->chatter; c++) {
                if (s->drop_pm && synth14a_rand(&rng) % 1000u < s->drop_pm)
                    continue;
                int64_t tc = t + (int64_t)c * s->cycles_per_fc;
                ev[ne++] = tc < 1 ? 1 : tc;
            }
        }
    }
    for (uint32_t k = 0; k < nnoise; k++)
        ev[ne++] = 1 + (int64_t)(synth14a_rand(&rng) % (uint32_t)(end - 1));
    qsort(ev, ne, sizeof *ev, cmp_i64);

    /* PIO period meter: an edge is seen at the first count boundary at or
     * after it; consecutive edges closer than count_offset merge into one
     * zero-count word (the SM is still in its per-period overhead). */
    const int64_t cc = s->count_cycles ? s->count_cycles : 1;
    const int64_t off = s->count_offset;
    int64_t r = 0;
    uint32_t nw = 0;
    for (size_t k = 0; k < ne; k++) {
        int64_t d = ev[k] - r;
        if (d < 0)
            continue; /* swallowed by the previous word's quantisation */
        int64_t w = d <= off ? 0 : (d - off + cc - 1) / cc;
        if (nw >= max_words) {
            free(ev);
            return 0;
        }
        r += off + cc * w;
        words[nw] = (uint32_t)w;
        if (edges_true)
            edges_true[nw] = (uint32_t)r;
        nw++;
    }
    free(ev);
    if (end_cycle)
        *end_cycle = (uint32_t)end;
    return nw;
}
