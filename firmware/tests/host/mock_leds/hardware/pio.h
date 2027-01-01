// SPDX-License-Identifier: MIT
/* LED test only. Check the PIO setup and capture FIFO writes in fwtest_leds.c.
 * This model does not execute PIO instructions. */
#pragma once
#include <assert.h>
#include "pico.h"
#include "rf_board.h"
#include "rf2040_carrier.h"

typedef unsigned PIO;
enum { pio0 = 0, pio1 = 1, PIO_FIFO_JOIN_TX = 1 };
typedef struct { uint pin; } pio_sm_config;
void pio_sm_put_blocking(PIO p, uint sm, uint32_t word);
void tight_loop_contents(void);

static inline uint led_pin(PIO p)
{
    if (p == pio1) return rf_board.rgb;
    assert(p == pio0 && rf_board.id == RF_BOARD_ZERO && rf_board.status_rgb == 16);
    return rf_board.status_rgb;
}
static inline bool pio_sm_is_claimed(PIO p, uint sm)
{
    assert(p <= pio1 && sm == 3);
    return false;
}
static inline bool pio_can_add_program(PIO p, const uint *program)
{
    assert(*program == (p == pio0 ? 2 : RF_RGB_PIO_C3));
    return true;
}
static inline uint pio_add_program(PIO p, const uint *program)
{
    assert(pio_can_add_program(p, program));
    return 7;
}
static inline void pio_sm_claim(PIO p, uint sm) { assert(p <= pio1 && sm == 3); }
static inline void pio_gpio_init(PIO p, uint pin) { assert(pin == led_pin(p)); }
static inline void pio_sm_set_consecutive_pindirs(PIO p, uint sm, uint pin, uint n, bool out)
{
    assert(p <= pio1 && sm == 3 && pin == led_pin(p) && n == 1 && out);
}
static inline pio_sm_config rf_ws2812_program_get_default_config(uint off)
{
    assert(off == 7);
    return (pio_sm_config){0};
}
static inline void sm_config_set_sideset_pins(pio_sm_config *c, uint pin) { c->pin = pin; }
static inline void sm_config_set_out_shift(pio_sm_config *c, bool right, bool pull, uint bits)
{
    assert(c && !right && pull && bits == 24);
}
static inline void sm_config_set_fifo_join(pio_sm_config *c, uint mode) { assert(c && mode == PIO_FIFO_JOIN_TX); }
static inline void sm_config_set_clkdiv(pio_sm_config *c, float div)
{
    assert(c && div == (float)(13560000u * RF_SYS_PER_FC) / 12500000.0f);
}
static inline void pio_sm_init(PIO p, uint sm, uint off, const pio_sm_config *c)
{
    assert(p <= pio1 && sm == 3 && off == 7 && c->pin == led_pin(p));
}
static inline void pio_sm_set_enabled(PIO p, uint sm, bool enabled) { assert(p <= pio1 && sm == 3 && enabled); }
