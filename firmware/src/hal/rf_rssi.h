// SPDX-License-Identifier: MIT
/* RSSI (ENV via R11 100k / C11 10 nF -> GP26 ADC0 on the Zero, GP28 ADC2 on the Pico; rf_board.rssi /
 * rssi_adc) on a free-running ADC (docs/c2-fix-contract.md §2 T1). Firmware: rf_rssi_init() once on core0
 * after rf_board_init(); then rf_rssi_read() is one APB read of the latest conversion (no wait, no FIFO, no
 * IRQ; safe between tag chunks). Host (no RF_FIRMWARE): rf_rssi.c's stub, set by rf_rssi_test_set().
 * Built only with RF2040_TAG_RSSI (CMake option, app default ON); rf_rssi_ready() is false until the init,
 * and callers treat the reading as unavailable then. 12-bit counts of 3.3 V, ratio-independent. */
#ifndef RF_RSSI_H
#define RF_RSSI_H

#include <stdbool.h>
#include <stdint.h>

#ifndef RF2040_TAG_RSSI
#define RF2040_TAG_RSSI 0
#endif

#if RF2040_TAG_RSSI
void rf_rssi_init(void);
extern bool rf_rssi_on;   /* set by rf_rssi_init */
static inline bool rf_rssi_ready(void) { return rf_rssi_on; }
#if defined(RF_FIRMWARE)
#include "hardware/structs/adc.h"
static inline uint16_t rf_rssi_read(void) { return (uint16_t)(adc_hw->result & 0xFFFu); }
#else
extern uint16_t rf_rssi_test_value;
static inline uint16_t rf_rssi_read(void) { return rf_rssi_test_value; }
void rf_rssi_test_set(uint16_t v);   /* host: the next readings (and ready) */
void rf_rssi_test_off(void);         /* host: back to "not initialised" */
#endif
#endif

#endif /* RF_RSSI_H */
