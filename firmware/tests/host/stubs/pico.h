/* SPDX-License-Identifier: MIT
 * Minimal host stub of "pico.h", just enough to compile the Pico SDK's
 * hardware/pio_instructions.h with a plain host C compiler. */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <assert.h>

typedef unsigned int uint;

#ifndef PICO_PIO_VERSION
#define PICO_PIO_VERSION 0          /* RP2040 */
#endif

#define valid_params_if(group, cond) ((void)0)
#define PARAM_ASSERTIONS_ENABLED(x) 0
