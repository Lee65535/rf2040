// SPDX-License-Identifier: MIT
/* Clean-room: fresh implementation against behaviors.md BEH-RF-4.
 *
 * Board (docs/board-design.md §3): the MOD pin is rf_board.modulate, read
 * once at rf_modulate_init() (after rf_board_init()); the SRAM switches use
 * the SIO mask cached here in RAM (no per-call shift, no rf_board read). */
#include "pico/stdlib.h"
#include "hardware/structs/sio.h"

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_modulate.h"

static uint32_t s_mask;   /* 1u << rf_board.modulate; 0 until init (no-op switches) */

void rf_modulate_init(void)
{
    const uint pin = rf_board.modulate;
    if (pin >= NUM_BANK0_GPIOS) {
        return;   /* rf_board_init() first: leave every pin alone */
    }
    gpio_init(pin);
#if RF_MODULATE_HIZ_OFF
    // Hi-Z = load off: OUT stays 0, only the output enable is toggled.
    gpio_disable_pulls(pin);
    // Input buffer off: the tank-side swing must not toggle it while Hi-Z.
    gpio_set_input_enabled(pin, false);
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_put(pin, 0);
    sio_hw->gpio_oe_clr = 1u << pin;
#else
    gpio_set_dir(pin, GPIO_OUT);
    gpio_set_drive_strength(pin, GPIO_DRIVE_STRENGTH_12MA);
    gpio_put(pin, 0);   // load off
#endif
    s_mask = 1u << pin;
}

// SRAM-resident (FR-ARCH-2): only direct SIO register writes, cached mask.
void __time_critical_func(rf_load_on)(void)
{
#if RF_MODULATE_HIZ_OFF
    sio_hw->gpio_oe_set = s_mask;   // drive low: load on
#else
    sio_hw->gpio_set = s_mask;
#endif
}

void __time_critical_func(rf_load_off)(void)
{
#if RF_MODULATE_HIZ_OFF
    sio_hw->gpio_oe_clr = s_mask;   // Hi-Z: load off
#else
    sio_hw->gpio_clr = s_mask;
#endif
}
