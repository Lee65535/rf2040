// SPDX-License-Identifier: MIT
/* BEH-MET-1/2: hardware pacing metronome. Tick period = n/fc via
 * TOP = RF_SYS_PER_FC*n - 1 at clkdiv 1 (architecture.md §4.3). All protocol timing must derive
 * from this class of hardware source, never from CPU cycle counts. */
#ifndef RF_METRONOME_H
#define RF_METRONOME_H

#include <stdbool.h>
#include <stdint.h>
#include "pico.h"   /* __time_critical_func */

void rf_metronome_init(void);

/* Arm for ticks of n/fc (e.g. 32 -> 2.36 us, 64 -> 4.72 us, 16 -> 1.18 us).
 * Refuses (returns false, slice left stopped) unless
 * 1 <= n_fc <= RF_METRONOME_MAX_NFC (16-bit TOP) — never truncates. */
bool __time_critical_func(rf_metronome_arm)(uint32_t n_fc);

/* Stop the slice (no further wraps). */
void __time_critical_func(rf_metronome_stop)(void);

/* Block until the next wrap; W1C the raw wrap flag. Metronome must be armed. */
void __time_critical_func(rf_metronome_wait)(void);

/* As rf_metronome_wait, but gives up after timeout_us (bounded wait,
 * NFR-4). Returns false on timeout. */
bool __time_critical_func(rf_metronome_wait_timeout)(uint32_t timeout_us);

#endif /* RF_METRONOME_H */
