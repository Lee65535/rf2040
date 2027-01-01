// SPDX-License-Identifier: MIT
/* Threshold search (docs/m2c-felica-design.md §8): see rf_thresh_search.h.
 * Written fresh for rf2040. */
#include "rf_thresh_search.h"

uint16_t rf_thresh_search(bool (*probe)(void *ctx, uint16_t duty), void *ctx,
                          uint16_t lo, uint16_t hi)
{
    /* Boundary b in [lo, hi + 1]: probe true for every duty < b (monotone).
     * Invariant: probe(l - 1) true (or l == lo), probe(h) false (or h ==
     * hi + 1). */
    uint32_t l = lo;
    uint32_t h = (hi >= lo) ? (uint32_t)hi + 1u : (uint32_t)lo;
    while (probe != 0 && l < h) {
        const uint32_t m = l + ((h - l) >> 1);
        if (probe(ctx, (uint16_t)m)) {
            l = m + 1u;
        } else {
            h = m;
        }
    }
    return (uint16_t)(l - 1u);   /* lo - 1 (UINT16_MAX for lo == 0) if none */
}

uint16_t rf_thresh_below(uint16_t peak, uint32_t pct, uint16_t floor)
{
    if (peak == RF_THRESH_NONE) {
        return floor;
    }
    if (pct > 100u) {
        pct = 100u;
    }
    const uint32_t w = ((uint32_t)peak * (100u - pct)) / 100u;
    return (w < floor) ? floor : (uint16_t)w;
}

uint32_t rf_thresh_settle_us(uint32_t step, uint32_t full_scale)
{
    uint32_t e = full_scale >> 11;
    if (e == 0u) {
        e = 1u;
    }
    if (step > full_scale) {
        step = full_scale;
    }
    if (step > 0x10000u) {
        step = 0x10000u;   /* no uint32 overflow below */
    }
    /* q = ceil(1.171 * step / e); k = ceil(log2(q)); t = tau * k * ln2 (710 / 1024 >= ln2) */
    const uint32_t q = (step * 1171u + 1000u * e - 1u) / (1000u * e);
    uint32_t k = 0u;
    while (k < 31u && (1u << k) < q) {
        k++;
    }
    const uint32_t t = (RF_THRESH_TAU_US * 710u * k) >> 10;
    return t < RF_THRESH_SETTLE_MIN_US ? RF_THRESH_SETTLE_MIN_US : t;
}
