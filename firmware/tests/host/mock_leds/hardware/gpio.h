// SPDX-License-Identifier: MIT
#pragma once
#include <assert.h>
#include <stdlib.h>
#include "pico.h"
#include "rf_board.h"

enum { GPIO_OVERRIDE_NORMAL, GPIO_OVERRIDE_INVERT, GPIO_OUT };
static inline void gpio_set_outover(uint pin, uint mode)
{
    assert(pin == rf_board.rgb && mode == GPIO_OVERRIDE_INVERT);
}

/* The real 1.0.0 hold code shares a translation unit with the comparator.
 * Its GPIO calls are outside this test and must never be reached. */
#define gpio_init(pin)             ((void)(pin), abort())
#define gpio_disable_pulls(pin)    ((void)(pin), abort())
#define gpio_put(pin, value)       ((void)(pin), (void)(value), abort())
#define gpio_set_inover(pin, mode) ((void)(pin), (void)(mode), abort())
#define gpio_set_dir(pin, out)     ((void)(pin), (void)(out), abort())
#define gpio_get(pin)              ((void)(pin), abort(), false)
