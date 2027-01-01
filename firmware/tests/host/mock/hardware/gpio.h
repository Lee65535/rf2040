/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/gpio.h" for tests/host/fwtest_carrier.c: the
 * pad / function calls src/hal/carrier.c makes, with the pico-sdk's
 * register semantics on the mock blocks of hardware/carrier_regs.h.
 * M3-S4: gpio_set_function / gpio_pull_up for src/host/uart_host.c (fwtest_uart_host), same semantics. */
#pragma once
#include <stdbool.h>
#include "hardware/carrier_regs.h"

enum gpio_function { GPIO_FUNC_UART = 2, GPIO_FUNC_PWM = 4, GPIO_FUNC_SIO = 5, GPIO_FUNC_NULL = 0x1f };
enum gpio_override { GPIO_OVERRIDE_NORMAL = 0, GPIO_OVERRIDE_INVERT = 1, GPIO_OVERRIDE_LOW = 2,
                     GPIO_OVERRIDE_HIGH = 3 };
enum gpio_drive_strength { GPIO_DRIVE_STRENGTH_2MA = 0, GPIO_DRIVE_STRENGTH_4MA = 1,
                           GPIO_DRIVE_STRENGTH_8MA = 2, GPIO_DRIVE_STRENGTH_12MA = 3 };
enum gpio_slew_rate { GPIO_SLEW_RATE_SLOW = 0, GPIO_SLEW_RATE_FAST = 1 };

static inline void gpio_disable_pulls(uint gpio)
{
    hw_write_masked(&pads_bank0_hw->io[gpio], 0u, PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS);
}
static inline void gpio_set_drive_strength(uint gpio, enum gpio_drive_strength d)
{
    hw_write_masked(&pads_bank0_hw->io[gpio], (uint32_t)d << PADS_BANK0_GPIO0_DRIVE_LSB,
                    PADS_BANK0_GPIO0_DRIVE_BITS);
}
static inline void gpio_set_slew_rate(uint gpio, enum gpio_slew_rate s)
{
    hw_write_masked(&pads_bank0_hw->io[gpio], (uint32_t)s, PADS_BANK0_GPIO0_SLEWFAST_BITS);
}

/* SDK: pad input on, output disable off, then CTRL = FUNCSEL (every override NORMAL) */
static inline void gpio_set_function(uint gpio, enum gpio_function fn)
{
    hw_write_masked(&pads_bank0_hw->io[gpio], PADS_BANK0_GPIO0_IE_BITS,
                    PADS_BANK0_GPIO0_IE_BITS | PADS_BANK0_GPIO0_OD_BITS);
    io_bank0_hw->io[gpio].ctrl = (uint32_t)fn << IO_BANK0_GPIO0_CTRL_FUNCSEL_LSB;
}
static inline void gpio_pull_up(uint gpio)
{
    hw_write_masked(&pads_bank0_hw->io[gpio], PADS_BANK0_GPIO0_PUE_BITS,
                    PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS);
}
