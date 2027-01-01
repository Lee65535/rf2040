/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/structs/sio.h": sio_hw->gpio_in reads the test's pin model (sim_sio() is
 * defined by the test and may advance simulated time on every read). */
#pragma once
#include <stdint.h>

typedef struct {
    uint32_t gpio_in;
} sim_sio_t;

sim_sio_t *sim_sio(void);
#define sio_hw (sim_sio())
