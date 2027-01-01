// SPDX-License-Identifier: MIT
/* RSSI on the free-running ADC (rf_rssi.h; docs/c2-fix-contract.md §2 T1). Flash, core0, init only. */
#include "rf_rssi.h"

#if RF2040_TAG_RSSI
bool rf_rssi_on;

#if defined(RF_FIRMWARE)
#include "hardware/adc.h"
#include "rf_board.h"

void rf_rssi_init(void)
{
    adc_init();
    adc_gpio_init(rf_board.rssi);   /* function NULL, digital input off, pulls off (the reset pull-down divides ENV) */
    adc_select_input(rf_board.rssi_adc);
    adc_run(true);                  /* free-running: RESULT always holds the latest conversion (2 us each) */
    rf_rssi_on = true;
}
#else
uint16_t rf_rssi_test_value;

void rf_rssi_init(void) { rf_rssi_on = true; }
void rf_rssi_test_set(uint16_t v)
{
    rf_rssi_test_value = v;
    rf_rssi_on = true;
}
void rf_rssi_test_off(void)
{
    rf_rssi_test_value = 0u;
    rf_rssi_on = false;
}
#endif
#endif /* RF2040_TAG_RSSI */
