// SPDX-License-Identifier: MIT
/* Host test (docs/board-design.md "Rev B6 pin map"): the REAL
 * src/hal/carrier.c rf_carrier_init() on mock PWM / IO_BANK0 / PADS_BANK0
 * register blocks (tests/host/mock/hardware, pico-sdk semantics), for
 * every rf_board_table row. What init leaves in the registers and in
 * rf_carrier_hw is turned into the per-NET waveform with the datasheet PWM
 * rule (output high while CTR < CC of the channel, XOR its CSR INV bit;
 * channel = GPIO bit 0, slice = GPIO >> 1 & 7, §4.5.2) and the LITERAL
 * hardware.md §2.1 net GPIOs (Pico CARR_A GP18 / CARR_B GP19, Zero CARR_A
 * GP29 / CARR_B GP28), not the firmware's tables:
 *  - nominal (the CC register after init) and ASK (rf_carrier_hw.cc_ask,
 *    the word the engine stores): net CARR_A high on 0..LEVEL-1 / 0..A-1,
 *    net CARR_B the complement / low on 0..B-1 (differential) or in phase
 *    (single-ended, -DRF_CARRIER_DIFFERENTIAL=0: fwtest_carrier_se);
 *  - Pico and Zero identical per net;
 *  - slice stopped, TOP = RF_CARRIER_TOP, divider 1, CTR 0; both pads
 *    routed to the PWM with OE forced and OUTOVER low (field off), pulls
 *    off, 12 mA; rf_carrier_hw pointers / field_on.
 * Covers what test_board's rf_carrier_derive() check cannot see: the CSR
 * polarity carrier.c actually programs, the nominal CC write, and
 * rf_carrier_hw.cc_ask. The engine's use of .cc_ask is checked on the ELFs
 * by tools/m0sim/check_carrier.py. rf_field_on/off (naked assembly) are not
 * compiled for the host. */
#include <stdio.h>
#include <string.h>

#include "hardware/carrier_regs.h"
#include "hardware/gpio.h"
#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_carrier.h"
#include "rf_metronome.h"

static int g_fail, g_checks;
#define CHECK(c, ...)                                                    \
    do {                                                                 \
        g_checks++;                                                      \
        if (!(c)) {                                                      \
            g_fail++;                                                    \
            if (g_fail <= 40) {                                          \
                printf("FAIL %s:%d: ", __FILE__, __LINE__);              \
                printf(__VA_ARGS__);                                     \
                printf("\n");                                            \
            }                                                            \
        }                                                                \
    } while (0)

/* register blocks, each with its XOR-alias page (+0x1000) behind it */
static union { pwm_hw_t hw; uint8_t raw[0x2000]; } s_pwm;
static union { io_bank0_hw_t hw; uint8_t raw[0x2000]; } s_io;
static union { pads_bank0_hw_t hw; uint8_t raw[0x2000]; } s_pads;
pwm_hw_t *const mock_pwm_hw = &s_pwm.hw;
io_bank0_hw_t *const mock_io_bank0_hw = &s_io.hw;
pads_bank0_hw_t *const mock_pads_bank0_hw = &s_pads.hw;

/* carrier.c's rf_carrier_pause (not called here) */
bool rf_metronome_wait_timeout(uint32_t timeout_us)
{
    (void)timeout_us;
    return false;
}

/* hardware.md §2.1 (Rev B6), literal: net CARR_A, net CARR_B GPIO */
static const unsigned k_net_gpio[RF_BOARD_COUNT][2] = {
    [RF_BOARD_PICO] = { 18u, 19u },
    [RF_BOARD_ZERO] = { 29u, 28u },
};

static int pwm_out(uint32_t csr, uint32_t cc, unsigned chan, unsigned ctr)
{
    const uint32_t c = chan ? (cc >> 16) : (cc & 0xFFFFu);
    const bool inv = (csr & (chan ? PWM_CH0_CSR_B_INV_BITS : PWM_CH0_CSR_A_INV_BITS)) != 0u;
    return (int)((ctr < c) != inv);
}

int main(void)
{
    const unsigned L = RF_CARRIER_LEVEL, A = RF_CARRIER_ASK_CC_A, B = RF_CARRIER_ASK_CC_B;
    const bool diff = RF_CARRIER_DIFFERENTIAL != 0;
    int w[RF_BOARD_COUNT][2][2][RF_SYS_PER_FC];   /* [board][ask][net][ctr] */
    memset(w, 0, sizeof w);

    for (int id = 0; id < RF_BOARD_COUNT; id++) {
        memset(&s_pwm, 0, sizeof s_pwm);
        memset(&s_io, 0, sizeof s_io);
        memset(&s_pads, 0, sizeof s_pads);
        for (unsigned g = 0; g < 30u; g++) {
            s_io.hw.io[g].ctrl = GPIO_FUNC_NULL;   /* reset values */
            s_pads.hw.io[g] = 0x56u;
        }
        rf_board_select((rf_board_id_t)id, RF_BOARD_SRC_DETECTED);
        const char *bn = rf_board.name;
        CHECK(rf_carrier_init(), "%s: rf_carrier_init false", bn);

        const unsigned slice = (k_net_gpio[id][0] >> 1) & 7u;
        CHECK(((k_net_gpio[id][1] >> 1) & 7u) == slice && slice == rf_board.carrier_slice,
              "%s: nets GP%u/GP%u on slice %u, board slice %u", bn, k_net_gpio[id][0], k_net_gpio[id][1], slice,
              (unsigned)rf_board.carrier_slice);
        const pwm_slice_hw_t *s = &s_pwm.hw.slice[slice];
        const uint32_t csr = s->csr;
        CHECK((csr & PWM_CH0_CSR_EN_BITS) == 0u, "%s: slice running after init (CSR 0x%x)", bn, (unsigned)csr);
        CHECK((csr & ~(PWM_CH0_CSR_A_INV_BITS | PWM_CH0_CSR_B_INV_BITS)) == 0u, "%s: CSR 0x%x (mode bits)", bn,
              (unsigned)csr);
        CHECK(s->top == RF_CARRIER_TOP && s->div == (1u << 4) && s->ctr == 0u, "%s: TOP %u DIV 0x%x CTR %u", bn,
              (unsigned)s->top, (unsigned)s->div, (unsigned)s->ctr);
        CHECK(s->cc == RF_CARRIER_CC_NOMINAL, "%s: CC after init 0x%08x, want nominal 0x%08x", bn, (unsigned)s->cc,
              (unsigned)RF_CARRIER_CC_NOMINAL);
        for (unsigned k = 0; k < 8u; k++)
            CHECK(k == slice || (s_pwm.hw.slice[k].csr == 0u && s_pwm.hw.slice[k].cc == 0u),
                  "%s: slice %u touched", bn, k);

        /* rf_carrier_hw: what the hot paths and the engine use */
        CHECK(rf_carrier_hw.slice == &s->csr && rf_carrier_hw.csr_xor == hw_xor_alias(&s_pwm.hw.slice[slice].csr) &&
                  rf_carrier_hw.cc == &s->cc,
              "%s: rf_carrier_hw slice / csr_xor / cc pointers", bn);
        CHECK(rf_carrier_hw.ctrl_a == &s_io.hw.io[rf_board.carrier_a].ctrl &&
                  rf_carrier_hw.ctrl_a_xor == hw_xor_alias(&s_io.hw.io[rf_board.carrier_a].ctrl) &&
                  rf_board.carrier_b == rf_board.carrier_a + 1u,
              "%s: rf_carrier_hw ctrl_a / ctrl_a_xor", bn);
        CHECK(!rf_carrier_hw.field_on, "%s: field_on after init", bn);

        /* both pads: PWM, OE forced, OUTOVER low (XOR-alias write applied), pulls off, 12 mA */
        for (unsigned n = 0; n < 2u; n++) {
            const unsigned g = k_net_gpio[id][n];
            const uint32_t ctrl = s_io.hw.io[g].ctrl ^ *hw_xor_alias(&s_io.hw.io[g].ctrl);
            CHECK((ctrl & IO_BANK0_GPIO0_CTRL_FUNCSEL_BITS) == GPIO_FUNC_PWM &&
                      ((ctrl & IO_BANK0_GPIO0_CTRL_OUTOVER_BITS) >> IO_BANK0_GPIO0_CTRL_OUTOVER_LSB) ==
                          GPIO_OVERRIDE_LOW &&
                      ((ctrl & IO_BANK0_GPIO0_CTRL_OEOVER_BITS) >> IO_BANK0_GPIO0_CTRL_OEOVER_LSB) ==
                          GPIO_OVERRIDE_HIGH,
                  "%s: net %s GP%u CTRL 0x%x (want PWM, OUTOVER low, OE forced)", bn, n ? "CARR_B" : "CARR_A", g,
                  (unsigned)ctrl);
            const uint32_t pad = s_pads.hw.io[g];
            CHECK((pad & (PADS_BANK0_GPIO0_PUE_BITS | PADS_BANK0_GPIO0_PDE_BITS | PADS_BANK0_GPIO0_OD_BITS)) == 0u &&
                      (pad & PADS_BANK0_GPIO0_IE_BITS) != 0u &&
                      ((pad & PADS_BANK0_GPIO0_DRIVE_BITS) >> PADS_BANK0_GPIO0_DRIVE_LSB) ==
                          GPIO_DRIVE_STRENGTH_12MA,
                  "%s: GP%u pad 0x%x", bn, g, (unsigned)pad);
        }

        /* per-net waveform, nominal and ASK */
        for (int ask = 0; ask < 2; ask++) {
            const uint32_t cc = ask ? rf_carrier_hw.cc_ask : s->cc;
            for (unsigned n = 0; n < 2u; n++)
                for (unsigned k = 0; k < RF_SYS_PER_FC; k++)
                    w[id][ask][n][k] = pwm_out(csr, cc, k_net_gpio[id][n] & 1u, k);
        }
        for (unsigned k = 0; k < RF_SYS_PER_FC; k++) {
            CHECK(w[id][0][0][k] == (k < L), "%s: nominal CARR_A ctr %u = %d", bn, k, w[id][0][0][k]);
            CHECK(w[id][0][1][k] == (diff ? (k >= L) : (k < L)), "%s: nominal CARR_B ctr %u = %d", bn, k,
                  w[id][0][1][k]);
            CHECK(w[id][1][0][k] == (k < A), "%s: ASK CARR_A ctr %u = %d (cc_ask 0x%08x, CSR 0x%x)", bn, k,
                  w[id][1][0][k], (unsigned)rf_carrier_hw.cc_ask, (unsigned)csr);
            CHECK(w[id][1][1][k] == (diff ? (k >= B) : (k < B)), "%s: ASK CARR_B ctr %u = %d (cc_ask 0x%08x, CSR 0x%x)",
                  bn, k, w[id][1][1][k], (unsigned)rf_carrier_hw.cc_ask, (unsigned)csr);
        }
        printf("  %-11s CSR 0x%x, CC 0x%08x, cc_ask 0x%08x\n", bn, (unsigned)csr, (unsigned)s->cc,
               (unsigned)rf_carrier_hw.cc_ask);
    }
    CHECK(memcmp(w[RF_BOARD_PICO], w[RF_BOARD_ZERO], sizeof w[0]) == 0, "per-net waveforms differ Pico vs Zero");

    /* contract: B != A + 1 -> false, nothing programmed */
    {
        memset(&s_pwm, 0, sizeof s_pwm);
        rf_board_select(RF_BOARD_PICO, RF_BOARD_SRC_DETECTED);
        rf_board.carrier_b = (uint8_t)(rf_board.carrier_a + 2u);
        CHECK(!rf_carrier_init() && s_pwm.hw.slice[rf_board.carrier_slice].top == 0u, "init with B != A + 1");
    }

    printf("fwtest_carrier r%d %s: %d checks, %d failures\n", RF_SYS_PER_FC, diff ? "differential" : "single-ended",
           g_checks, g_fail);
    return g_fail ? 1 : 0;
}
