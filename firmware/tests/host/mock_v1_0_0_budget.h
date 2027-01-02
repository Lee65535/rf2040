// SPDX-License-Identifier: MIT
/* Shared by the 1.0.0 USB fixtures. fwtest_leds tests the actual wire values. */
#ifndef MOCK_V1_0_0_BUDGET_H
#define MOCK_V1_0_0_BUDGET_H
#include "hal/rf_leds.h"
#include "mock_v1_0_0_diag.h"
static rf_led_stress_t g_stress;
void rf_leds_stress(rf_led_stress_t mode) { g_stress = mode; }
rf_led_stress_t rf_leds_stress_mode(void) { return g_stress; }
uint32_t rf_leds_frames(void) { return 17u; }
#include "rf2040_pins.h"
bool rf_leds_reader_gap(bool idle) { (void)idle; return true; }
static bool g_hold_enabled = true;
bool rf_leds_hold_enabled(void) { return g_hold_enabled; }
void rf_leds_set_hold_enabled(bool enabled) { g_hold_enabled = enabled; }
static uint8_t g_budget_ma = RF_RGB_BUDGET_MA;
uint8_t rf_leds_budget_ma(void) { return g_budget_ma; }
bool rf_leds_set_budget_ma(uint8_t ma)
{
    if (ma > RF_RGB_FULL_MA) return false;
    g_budget_ma = ma;
    return true;
}
#endif
