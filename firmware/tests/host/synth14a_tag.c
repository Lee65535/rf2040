// SPDX-License-Identifier: MIT
/* Deterministic 14A PCD->PICC pause synthesiser (see synth14a_tag.h).
 * Written fresh from ISO/IEC 14443-2 Type A PCD->PICC coding (modified
 * Miller, pause = 32/fc) via iso14a_miller_encode(), and the rf_rx_pause.pio
 * word format (interval = 2 * word + 5 ticks). */
#include "synth14a_tag.h"

#include <stdlib.h>

#include "iso14a.h"

static uint32_t xs32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *s = x;
    return x;
}

/* uniform in [0, n) for small n (bias negligible for tests) */
static uint32_t urand(uint32_t *s, uint32_t n)
{
    return n ? xs32(s) % n : 0u;
}

/* nominal offset T (ticks after SOF) -> drifted offset, round half away */
static int64_t drifted(int64_t T, int32_t ppm)
{
    int64_t num = T * (1000000 + (int64_t)ppm);
    return num >= 0 ? (num + 500000) / 1000000 : -((-num + 500000) / 1000000);
}

uint32_t synth14a_tag_pauses(const synth14a_tag_cfg_t *c, const uint8_t *bits, uint32_t nbits,
                             uint32_t *ticks, uint32_t max)
{
    /* SOF + bits + EOF(2 symbols) = nbits + 3 symbols, <= 2 actions each */
    size_t amax = 2u * ((size_t)nbits + 3u) + 1u;
    rf_action_t *a = malloc(amax * sizeof *a);
    if (a == NULL)
        return 0;
    size_t na = iso14a_miller_encode(bits, nbits, a, amax, NULL);
    if (na == 0) {
        free(a);
        return 0;
    }
    uint32_t seed = c->seed ? c->seed : 0x6D2B79F5u;
    uint32_t rj = seed;                        /* jitter stream */
    uint32_t rs = (seed ^ 0xA5A5F00Du) | 1u;   /* split stream (independent) */
    uint32_t cnt = 0;
    uint64_t pos = 0;                          /* Miller ticks since SOF start */
    for (size_t i = 0; i < na; i++) {
        if (a[i].level == 0) {
            int64_t T = drifted((int64_t)pos * SYNTH14A_TAG_MILLER_TICKS, c->drift_ppm);
            if (c->jitter)
                T += (int64_t)urand(&rj, 2u * c->jitter + 1u) - (int64_t)c->jitter;
            uint32_t tk = c->start_tick + (uint32_t)T;   /* mod 2^32 */
            bool split = c->split_pm && urand(&rs, 1000u) < c->split_pm;
            uint32_t gap = 20u + urand(&rs, 41u) + c->split_late;   /* drawn always: stable stream */
            if (cnt >= max)
                goto fail;
            ticks[cnt++] = tk;
            if (split) {
                if (cnt >= max)
                    goto fail;
                ticks[cnt++] = tk + gap;
            }
        }
        pos += a[i].ticks;
    }
    free(a);
    return cnt;
fail:
    free(a);
    return 0;
}

uint32_t synth14a_tag_words(const uint32_t *ticks, uint32_t n, uint32_t *words,
                            uint32_t *ticks_quantised)
{
    uint32_t q = 0; /* SM enable */
    for (uint32_t k = 0; k < n; k++) {
        int32_t iv = (int32_t)(ticks[k] - q);
        uint32_t w = iv < 5 ? 0u : ((uint32_t)iv - 5u) >> 1;
        words[k] = w;
        q += 2u * w + 5u;
        if (ticks_quantised)
            ticks_quantised[k] = q;
    }
    return n;
}
