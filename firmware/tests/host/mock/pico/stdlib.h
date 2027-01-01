/* SPDX-License-Identifier: MIT
 * Host mock of "pico/stdlib.h" (see tests/host/mock/pico.h). */
#pragma once
#include "pico.h"
#include <stdint.h>
/* defined by the fwtest that needs it (fwtest_iso15693_reader_rf: the binding's delay and field guard) */
void busy_wait_us_32(uint32_t delay_us);
/* defined by the fwtest that needs it (fwtest_pers_switch: the personality runtime's clock) */
uint32_t time_us_32(void);
/* defined by the fwtests that link rf_core1.c (its ms clock, rf_fa_ms(time_us_64()), M3-S2 review fix) */
uint64_t time_us_64(void);
