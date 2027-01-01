// SPDX-License-Identifier: MIT
/* LED frame composition and current-budget scaling (rf_led_budget.h).
 * Pure C, SDK-free. Clean-room: fresh implementation. */
#include <stddef.h>

#include "rf_led_budget.h"

uint32_t rf_led_frame_sum(const uint8_t *ch, unsigned n)
{
    uint32_t s = 0;
    for (unsigned i = 0; i < n; i++) {
        s += ch[i];
    }
    return s;
}

uint32_t rf_led_budget_scale(uint8_t *ch, unsigned n, uint32_t max_sum)
{
    const uint32_t s = rf_led_frame_sum(ch, n);
    if (s <= max_sum) {
        return s;
    }
    /* s > max_sum >= 0, so s >= 1. c * max_sum: c <= 255 and max_sum < s
     * <= 255 * n, so the product fits 64 bits for any n; 32 bits whenever
     * n * 255 * 255 < 2^32 (n < 66051), i.e. always for this chain. The
     * floors make the new sum <= sum(c) * max_sum / s = max_sum. */
    uint32_t out = 0;
    for (unsigned i = 0; i < n; i++) {
        const uint8_t v = (uint8_t)(((uint64_t)ch[i] * max_sum) / s);
        ch[i] = v;
        out += v;
    }
    return out;
}

void rf_led_dim(uint8_t *ch, unsigned n, uint8_t level)
{
    if (level == 255u) {
        return;
    }
    for (unsigned i = 0; i < n; i++) {
        ch[i] = (uint8_t)(((uint32_t)ch[i] * level) / 255u);
    }
}

static void put_rgb(uint8_t *grb, rf_rgb_t c)
{
    grb[0] = c.g;
    grb[1] = c.r;
    grb[2] = c.b;
}

uint32_t rf_led_frame_compose(uint8_t *grb, unsigned count, rf_rgb_t panel,
                              const rf_rgb_t *role_rgb, const bool *role_on,
                              unsigned roles, uint8_t level, uint32_t max_sum)
{
    rf_rgb_t colour = panel;
    for (unsigned k = 0; k < roles; k++) {   /* lowest index = highest priority */
        if (role_on[k]) {
            colour = role_rgb[k];
            break;
        }
    }
    for (unsigned i = 0; i < count; i++) {
        put_rgb(&grb[i * RF_LED_CH_PER_LED], colour);
    }
    const unsigned n = count * RF_LED_CH_PER_LED;
    rf_led_dim(grb, n, level);
    return rf_led_budget_scale(grb, n, max_sum);
}
