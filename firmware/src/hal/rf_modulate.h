// SPDX-License-Identifier: MIT
/* BEH-RF-4: tag-mode load modulation output (SIO, 12 mA) on the MOD pin,
 * rf_board.modulate (board tables: config/rf2040_pins.h). rf_modulate_init() reads the pin from rf_board
 * (call after rf_board_init()) and caches its SIO mask; before that the
 * switches below are no-ops. */
#ifndef RF_MODULATE_H
#define RF_MODULATE_H

#include "pico.h"

void rf_modulate_init(void);
void __time_critical_func(rf_load_on)(void);
void __time_critical_func(rf_load_off)(void);

#endif /* RF_MODULATE_H */
