/* SPDX-License-Identifier: MIT
 * Host mock of the Pico SDK "pico.h" for host tests that compile REAL
 * firmware files (src/engine/tag_engine.c, src/proto/iso14a_reader.c)
 * against mocked HAL functions (tests/host/fwtest_*.c). Only what those
 * files use. Not for the PIO encoder cross-check, which keeps
 * tests/host/stubs/pico.h. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef unsigned int uint;

#define __time_critical_func(x) x

/* fwtest_carrier.c compiles src/hal/carrier.c, whose rf_field_on/off are
 * naked Thumb assembly: the host build drops the assembly (and is given
 * -Dnaked=noinline), those two functions are not exercised there. */
#define pico_default_asm_volatile(...) ((void)0)
