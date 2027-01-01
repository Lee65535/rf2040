/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/structs/timer.h": timer_hw->timerawl reads the
 * test's simulated 1 MHz timer (sim_timer() is defined by the test and may
 * advance simulated time on every read). */
#pragma once
#include <stdint.h>

typedef struct {
    uint32_t timerawl;
} sim_timer_t;

sim_timer_t *sim_timer(void);
#define timer_hw (sim_timer())
