/* SPDX-License-Identifier: MIT
 * Host mock of "hardware/pwm.h" for tests/host/fwtest_carrier.c: the
 * pico-sdk inline functions src/hal/carrier.c calls, with their register
 * semantics on the mock PWM block (hardware/carrier_regs.h). */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "hardware/carrier_regs.h"

typedef struct {
    uint32_t csr, div, top;
} pwm_config;

static inline pwm_config pwm_get_default_config(void)
{
    pwm_config c = { 0u, 1u << 4, 0xffffu };   /* free-running, divider 1.0, polarity normal */
    return c;
}
static inline void pwm_config_set_output_polarity(pwm_config *c, bool a, bool b)
{
    c->csr = (c->csr & ~(PWM_CH0_CSR_A_INV_BITS | PWM_CH0_CSR_B_INV_BITS)) |
             (a ? PWM_CH0_CSR_A_INV_BITS : 0u) | (b ? PWM_CH0_CSR_B_INV_BITS : 0u);
}
static inline void pwm_init(uint slice, pwm_config *c, bool start)
{
    pwm_hw->slice[slice].csr = 0u;
    pwm_hw->slice[slice].ctr = 0u;
    pwm_hw->slice[slice].cc = 0u;
    pwm_hw->slice[slice].top = 0xffffu;
    pwm_hw->slice[slice].div = c->div;
    pwm_hw->slice[slice].top = c->top;
    pwm_hw->slice[slice].csr = c->csr | (start ? PWM_CH0_CSR_EN_BITS : 0u);
}
static inline void pwm_set_wrap(uint slice, uint16_t wrap)
{
    pwm_hw->slice[slice].top = wrap;
}
static inline void pwm_set_both_levels(uint slice, uint16_t level_a, uint16_t level_b)
{
    pwm_hw->slice[slice].cc = ((uint32_t)level_b << 16) | level_a;
}
static inline void pwm_set_counter(uint slice, uint16_t c)
{
    pwm_hw->slice[slice].ctr = c;
}
static inline void pwm_set_enabled(uint slice, bool enabled)
{
    hw_write_masked(&pwm_hw->slice[slice].csr, enabled ? PWM_CH0_CSR_EN_BITS : 0u, PWM_CH0_CSR_EN_BITS);
}
