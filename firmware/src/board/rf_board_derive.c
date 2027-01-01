// SPDX-License-Identifier: MIT
/* Board-derived pin state (rf_board_derive.h). SDK-free: linked into the
 * firmware and into the host tests. Init-time only (flash is fine): the hot
 * paths use the RAM caches their inits fill from these.
 *
 * Clean-room: fresh implementation. */
#include <stddef.h>
#include <string.h>

#include "rf2040_pins.h"
#include "rf_board_derive.h"
#include "rp2040_gpio_fn.h"

bool rf_tag_pins_derive(const rf_board_t *b, rf_tag_pins_t *out)
{
    memset(out, 0, sizeof *out);
    if (b == NULL || b->tag_rx >= RP2040_NUM_GPIO || b->modulate >= RP2040_NUM_GPIO) {
        return false;
    }
    const uint32_t rx = b->tag_rx;
    out->pe_sh = 31u - rx;
    out->pe_intr_reg = RP2040_INTR_REG(rx);
    out->pe_fell = RF_IRQ_EDGE_LOW << RP2040_INTR_SHIFT(rx);
    out->pe_dip = (RF_IRQ_EDGE_LOW | RF_IRQ_LEVEL_LOW) << RP2040_INTR_SHIFT(rx);
    out->mod_pin = b->modulate;
    out->mod_mask = 1u << b->modulate;
    return true;
}

void rf_host_pins(const rf_board_t *b, unsigned out[RF_HOST_PIN_COUNT])
{
    out[RF_HOST_PIN_UART_RX] = b->uart_rx;
    out[RF_HOST_PIN_I2C_SDA] = b->i2c_sda;
    out[RF_HOST_PIN_I2C_SCL] = b->i2c_scl;
    out[RF_HOST_PIN_SPI_CS] = b->spi_cs;
    out[RF_HOST_PIN_SPI_SCK] = b->spi_sck;
}

uint32_t rf_board_hiz_inputs(const rf_board_t *b)
{
    if (b == NULL) {
        return 0u;
    }
    switch (b->id) {
    case RF_BOARD_PICO: return RF_PICO_SHARED_INPUT_MASK;
    case RF_BOARD_ZERO: return RF_ZERO_SHARED_INPUT_MASK;
    default: return 0u;
    }
}

bool rf_carrier_derive(const rf_board_t *b, bool differential, uint32_t level, uint32_t ask_a,
                       uint32_t ask_b, rf_carrier_cfg_t *out)
{
    memset(out, 0, sizeof *out);
    if (b == NULL || b->carrier_net_a_chan > 1u || level == 0u || level > 0xFFFFu ||
        ask_a > 0xFFFFu || ask_b > 0xFFFFu) {
        return false;
    }
    const uint32_t ch_a = b->carrier_net_a_chan;   /* channel on net CARR_A */
    uint32_t cc[2];
    cc[ch_a] = ask_a;
    cc[ch_a ^ 1u] = ask_b;
    out->csr_inv = !differential ? 0u : (ch_a == 0u ? RF_PWM_CSR_B_INV : RF_PWM_CSR_A_INV);
    out->cc_nominal = (level << 16) | level;
    out->cc_ask = (cc[1] << 16) | cc[0];
    return true;
}

bool rf_carrier_derive_build(const rf_board_t *b, rf_carrier_cfg_t *out)
{
    return rf_carrier_derive(b, RF_CARRIER_DIFFERENTIAL != 0, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A,
                             RF_CARRIER_ASK_CC_B, out);
}
