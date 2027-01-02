// SPDX-License-Identifier: MIT
/* BEH-DIAG-2: indicator LEDs — a chain of RF_RGB_COUNT WS2812-class
 * RGB LEDs on the board's RGB pin (rf_board.rgb), hardware.md §3.6.
 * The LEDs edge-light a light guide, so status is WHOLE-PANEL colour: while
 * any role is on, every LED shows the highest-priority role's colour
 * (IND > NFC > RSSI); otherwise the panel colour. Every frame is scaled to
 * the active current budget before it is sent (rf_led_budget.h).
 * Not time-critical: never call these from RF_RAMFUNC code. */
#ifndef RF_LEDS_H
#define RF_LEDS_H

#include <stdbool.h>
#include <stdint.h>
#include "rf2040_carrier.h"

typedef enum {
    RF_LED_IND = 0,   /* indicator    -> whole panel yellow (highest priority) */
    RF_LED_NFC = 1,   /* NFC activity -> whole panel blue */
    RF_LED_RSSI = 2,  /* field/RSSI   -> whole panel green (lowest priority) */
} rf_led_t;
#define RF_LED_ROLES 3

#if RF2040_CARRIER_V1_0_0
/* Core0 reports the reader field session even during a bench override. */
bool rf_leds_reader_hold(bool on);
/* Core0 offers a gap while the console reader is idle. Retry closing
 * before taking another request if a status frame is still on the wire. */
bool rf_leds_reader_gap(bool idle);
/* Core1 only. Defer RGB frames during reader sessions by default. */
bool rf_leds_hold_enabled(void);
/* Core1 bench pattern, expires after 15 seconds. The completed FIFO
 * submission counter is shared read-only with the core0 noise meter. */
typedef enum { RF_STRESS_OFF, RF_STRESS_DATA, RF_STRESS_LOAD } rf_led_stress_t;
void rf_leds_stress(rf_led_stress_t mode);
rf_led_stress_t rf_leds_stress_mode(void);
uint32_t rf_leds_frames(void);
void rf_leds_set_hold_enabled(bool enabled);
/* Core1 only. Nominal LED drive, excluding idle and the level shifter. */
uint8_t rf_leds_budget_ma(void);
bool rf_leds_set_budget_ma(uint8_t ma);
#endif
/* Core1 console overlay. Clearing it restores the panel colour or effect. */
typedef enum { RF_LED_RESTORE, RF_LED_SCANNING, RF_LED_CARD, RF_LED_ERROR } rf_reader_led_t;
void rf_leds_reader(rf_reader_led_t state);
void rf_leds_init(void);   /* idempotent; all roles off, panel off */
void rf_led_set(rf_led_t led, bool on);
void rf_led_toggle(rf_led_t led);
/* Whole-panel colour (0..255 per channel; 0,0,0 = off). Roles keep working
 * on top: while any role is on the whole panel shows that role's colour. */
void rf_leds_panel(uint8_t r, uint8_t g, uint8_t b);
/* Core1 animations. Breathe, chase and wave use the supplied colour. */
typedef enum { RF_LED_STATIC = 0, RF_LED_BREATHE = 1, RF_LED_CYCLE = 2,
               RF_LED_CHASE = 3, RF_LED_WAVE = 4, RF_LED_RAINBOW = 5 } rf_led_effect_t;
void rf_leds_effect(rf_led_effect_t effect, uint8_t r, uint8_t g, uint8_t b);
/* Underlying panel, excluding temporary reader and self-test frames. */
rf_led_effect_t rf_leds_get_effect(uint8_t rgb[3]);
/* Live animation rate in percent. Zero pauses without losing phase. */
void rf_leds_set_speed(uint8_t percent);
uint8_t rf_leds_speed(void);
/* Global brightness 0..255 (default 255 = colours as given), applied
 * before budget scaling, including the self-test. A live change redraws
 * the current step without restarting the walk. */
void rf_leds_brightness(uint8_t level);
uint8_t rf_leds_level(void);
/* Each role as whole-panel colour ~100 ms in turn (BEH-DIAG-2), then a chain-order walk:
 * every chain index 0..RF_RGB_COUNT-1 lit white ~50 ms in turn (bench
 * check of the DO->DI order, hardware.md §3.6). */
void rf_leds_selftest(void);   /* blocking (polls the timer; no sleep): rf_leds_selftest_start + steps */
/* M3-S1b (§3.4): the same walk without blocking, for core1: start shows the first frame, rf_leds_step
 * (now = time_us_32()) advances it when due and returns true while the walk runs. Never sleeps. */
void rf_leds_selftest_start(void);
bool rf_leds_step(uint32_t now_us);

#endif /* RF_LEDS_H */
