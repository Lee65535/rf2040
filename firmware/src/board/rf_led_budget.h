// SPDX-License-Identifier: MIT
/* LED frame composition and current-budget scaling (docs/board-design.md
 * §4, hardware.md §3.6). Pure and SDK-free: used by src/hal/leds.c for
 * every frame it sends, and host-tested (tests/host/test_led_budget.c).
 *
 * A frame is `count` LEDs x 3 channel values (0..255) in WIRE order
 * G, R, B per LED, LED 0 first (the chain order of config/rf2040_pins.h).
 * The budget rule: the sum of all channel values of a frame must be
 * <= max_sum (RF_RGB_SUM_MAX = 6375 = 300 mA at 12 mA per full channel) before
 * the frame is transmitted. Not time-critical (LEDs never are). */
#ifndef RF_LED_BUDGET_H
#define RF_LED_BUDGET_H

#include <stdbool.h>
#include <stdint.h>

#define RF_LED_CH_PER_LED   3u   /* G, R, B */

typedef struct {
    uint8_t r, g, b;
} rf_rgb_t;

/* Sum of n channel values. */
uint32_t rf_led_frame_sum(const uint8_t *ch, unsigned n);

/* Budget scaler. If the sum s of the n channel values exceeds max_sum,
 * every channel c becomes floor(c * max_sum / s); otherwise the frame is
 * left untouched. Guarantees, for any input:
 *   - result sum <= max_sum;
 *   - no change at all when the input sum is already <= max_sum;
 *   - c' <= c for every channel (never brighter);
 *   - order-preserving within the frame: c_i <= c_j  =>  c'_i <= c'_j;
 *   - monotonic in max_sum: a larger max_sum never makes a channel darker;
 *   - zero channels stay zero.
 * ch may be NULL only when n == 0. Returns the frame sum after scaling. */
uint32_t rf_led_budget_scale(uint8_t *ch, unsigned n, uint32_t max_sum);

/* Brightness: c' = floor(c * level / 255) for each of n channels
 * (255 = unchanged, 0 = all off). Monotonic in level and in c. */
void rf_led_dim(uint8_t *ch, unsigned n, uint8_t level);

/* Compose one frame of `count` LEDs into grb[count * 3] (wire order).
 * Status roles are WHOLE-PANEL (the light guide mixes the LEDs):
 *   1. the colour is role_rgb[k] for the lowest k < roles with role_on[k]
 *      (k = 0 has the highest priority: IND > NFC > RSSI in rf_led_t order);
 *      with no role on it is `panel`; every LED gets that colour;
 *   2. rf_led_dim(level);
 *   3. rf_led_budget_scale(max_sum).
 * role_rgb / role_on may be NULL when roles == 0.
 * Returns the frame sum (<= max_sum). */
uint32_t rf_led_frame_compose(uint8_t *grb, unsigned count, rf_rgb_t panel,
                              const rf_rgb_t *role_rgb, const bool *role_on,
                              unsigned roles, uint8_t level, uint32_t max_sum);

#endif /* RF_LED_BUDGET_H */
