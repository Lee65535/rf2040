// SPDX-License-Identifier: MIT
/* Host-link lock policy (docs/m3-design.md §6.5, §6.6). Pure; see host_lock.h. */
#include "host_lock.h"

static void lock(hl_lock_t *h, rf_transport_t t)
{
    if (t == RF_TRANSPORT_SPI) {             /* §9: no SPI transport in M3 */
        t = RF_TRANSPORT_UART;
        h->spi_fallback = 1u;
    }
    h->st = HL_LOCKED;
    h->t = (uint8_t)t;
    h->just_locked = 1u;
}

void hl_init(hl_lock_t *h, uint8_t transport_setting, uint8_t diag, rf_transport_t strap)
{
    h->st = HL_LISTEN;
    h->t = RF_TRANSPORT_NONE;
    h->diag = diag;
    h->uart_rx_seen = 0u;
    h->spi_fallback = 0u;
    h->just_locked = 0u;
    if (strap != RF_TRANSPORT_NONE) {
        lock(h, strap);
    } else if (transport_setting >= RF_TRANSPORT_UART && transport_setting <= RF_TRANSPORT_SPI) {
        lock(h, (rf_transport_t)transport_setting);
    }
}

rf_transport_t hl_on_uart_frame(hl_lock_t *h)
{
    h->uart_rx_seen = 1u;
    if (h->st == HL_LISTEN && h->diag != 2u) lock(h, RF_TRANSPORT_UART);
    return (rf_transport_t)h->t;
}

rf_transport_t hl_on_i2c_trigger(hl_lock_t *h)
{
    if (h->st == HL_LISTEN) lock(h, RF_TRANSPORT_I2C);
    return (rf_transport_t)h->t;
}

void hl_on_uart_rx(hl_lock_t *h)
{
    h->uart_rx_seen = 1u;
}

rf_transport_t hl_take_locked(hl_lock_t *h)
{
    if (!h->just_locked) return RF_TRANSPORT_NONE;
    h->just_locked = 0u;
    return (rf_transport_t)h->t;
}

bool hl_uart_pn532(const hl_lock_t *h)
{
    if (h->diag == 2u) return false;
    return h->st == HL_LISTEN || h->t == RF_TRANSPORT_UART;
}

bool hl_i2c_enabled(const hl_lock_t *h)
{
    return h->st == HL_LISTEN || h->t == RF_TRANSPORT_I2C;
}

bool hl_diag_uart(const hl_lock_t *h)
{
    if (h->diag == 2u) return true;
    if (h->diag == 1u) return false;
    /* locked to UART: a PN532 host owns the UART. Locked to I2C: off too (review fix, §15.11 D-S4.12): rf_log
     * has one consumer cursor, so the UART drain would consume the text the I2C host reads at the LogPort */
    if (h->st == HL_LOCKED) return false;
    return h->uart_rx_seen == 0u;
}

bool hl_boot_diag_uart(uint8_t transport_setting, uint8_t diag)
{
    if (transport_setting == 0xFFu) return diag != 1u;     /* USB only: no PN532 host on the UART */
    hl_lock_t h;
    hl_init(&h, transport_setting, diag, RF_TRANSPORT_NONE);
    return hl_diag_uart(&h);
}
