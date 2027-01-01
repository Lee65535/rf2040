/* SPDX-License-Identifier: MIT
 * Host mock of the RP2040 register blocks src/hal/carrier.c touches (PWM,
 * IO_BANK0, PADS_BANK0) for tests/host/fwtest_carrier.c. Layouts, bit
 * values and the hw_write_masked / pwm_* / gpio_* semantics follow the
 * RP2040 datasheet (§2.19.6, §4.5.3) and the pico-sdk inline functions;
 * carrier.c static-asserts the offsets / bits it relies on, so a layout
 * slip here fails the build. Every block is backed by a buffer twice the
 * block's 4 KB page: the XOR alias (hw_xor_alias, +0x1000) lands in the
 * second half, where the test reads what was written there. */
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "pico.h"

typedef volatile uint32_t io_rw_32;
typedef volatile uint32_t io_ro_32;

#define hw_xor_alias(addr) ((__typeof__(addr))((uintptr_t)(addr) + 0x1000u))
static inline void hw_write_masked(io_rw_32 *addr, uint32_t values, uint32_t write_mask)
{
    *addr = (*addr & ~write_mask) | (values & write_mask);
}

/* PWM (datasheet §4.5.3) */
#define NUM_PWM_SLICES 8u
#define PWM_CH0_CSR_EN_BITS    0x00000001u
#define PWM_CH0_CSR_A_INV_BITS 0x00000004u
#define PWM_CH0_CSR_B_INV_BITS 0x00000008u
typedef struct {
    io_rw_32 csr, div, ctr, cc, top;
} pwm_slice_hw_t;
typedef struct {
    pwm_slice_hw_t slice[NUM_PWM_SLICES];
    io_rw_32 en, intr, inte, intf, ints;
} pwm_hw_t;

/* IO_BANK0 (§2.19.6.1) */
typedef struct {
    struct {
        io_ro_32 status;
        io_rw_32 ctrl;
    } io[30];
    io_rw_32 intr[4];       /* raw edge latches, 4 bits per GPIO (M3-S4 review fix: fwtest_host_detect) */
} io_bank0_hw_t;
#define IO_BANK0_GPIO0_CTRL_FUNCSEL_LSB 0u
#define IO_BANK0_GPIO0_CTRL_FUNCSEL_BITS 0x1fu
#define IO_BANK0_GPIO0_CTRL_OUTOVER_LSB 8u
#define IO_BANK0_GPIO0_CTRL_OUTOVER_BITS 0x300u
#define IO_BANK0_GPIO0_CTRL_OEOVER_LSB 12u
#define IO_BANK0_GPIO0_CTRL_OEOVER_BITS 0x3000u

/* PADS_BANK0 (§2.19.6.3) */
typedef struct {
    io_rw_32 voltage_select;
    io_rw_32 io[30];
} pads_bank0_hw_t;
#define PADS_BANK0_GPIO0_SLEWFAST_BITS 0x01u
#define PADS_BANK0_GPIO0_PDE_BITS      0x04u
#define PADS_BANK0_GPIO0_PUE_BITS      0x08u
#define PADS_BANK0_GPIO0_DRIVE_LSB     4u
#define PADS_BANK0_GPIO0_DRIVE_BITS    0x30u
#define PADS_BANK0_GPIO0_IE_BITS       0x40u
#define PADS_BANK0_GPIO0_OD_BITS       0x80u

/* the register blocks: defined by the test (each in a 2-page buffer) */
extern pwm_hw_t *const mock_pwm_hw;
extern io_bank0_hw_t *const mock_io_bank0_hw;
extern pads_bank0_hw_t *const mock_pads_bank0_hw;
#define pwm_hw mock_pwm_hw
#define io_bank0_hw mock_io_bank0_hw
#define pads_bank0_hw mock_pads_bank0_hw
