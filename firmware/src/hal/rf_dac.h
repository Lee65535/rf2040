// SPDX-License-Identifier: MIT
/* BEH-RF-5: comparator threshold via PWM-DAC (41.4 kHz / 13-bit at ratio
 * 25, 33.1 kHz / 12-bit at ratio 10; RC-filtered externally),
 * programmable — rf2040's X_NFCSetRef-class API. Raw duty is on the
 * RF_DAC_TOP + 1 scale (8192 | 4096), never a literal 8192. */
#ifndef RF_DAC_H
#define RF_DAC_H

#include <stdint.h>

void rf_dac_init(void);
void rf_threshold_set(uint16_t duty);   /* 0 .. RF_DAC_TOP+1 (= 100 %) */
void rf_threshold_set_mv(uint16_t mv);  /* 0 .. 3300 (clamped) */

#endif /* RF_DAC_H */
