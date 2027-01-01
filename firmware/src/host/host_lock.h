// SPDX-License-Identifier: MIT
/* Host-link lock policy, pure part (docs/m3-design.md §6.5 FR-HOST-1, §6.6 diagnostics UART policy
 * [G-46]; M3-S4 pure subset; deviation D-S4.12, §15.11). host_link.c (core1, S4, not in this commit) owns the pins, the UART
 * ring and rf_host_lock(); it asks this module what to do.
 *
 * Lock rules (§6.5):
 *   - A pin strap / boot detection result (rf_host_detect_boot, not NONE) takes precedence.
 *   - Else a fixed settings `transport` 1 (UART) / 2 (I2C) / 3 (SPI) skips listening.
 *   - SPI (3) is not built in M3 (§9): it falls back to UART and sets spi_fallback (one log line).
 *   - Else LISTEN on UART and I2C at once: the first valid PN532 frame on the UART locks UART, the
 *     first I2C trigger locks I2C. First lock wins; there is no unlock (as rf_host_lock).
 *   - Locked UART: the I2C slave is disabled. Locked I2C: the UART keeps listening for diagnostics
 *     commands but never answers PN532 frames.
 *   - CDC is always active and never part of the lock (§6.4).
 * Diagnostics on the UART TX (§6.6):
 *   diag 2: always on (and no PN532 answers on the UART: debug); diag 1: off;
 *   diag 0: on while listening with no UART RX seen; off forever once UART RX was seen or when locked
 *   to UART; also off when locked to I2C (D-S4.12, review fix §15.11, deviating from the §6.6 row "locked
 *   to I2C: on"): rf_log has one consumer cursor shared by the UART drain and the I2C LogPort (0x2080),
 *   so a drain under an I2C lock would take the I2C host's text within a tick and both readers would see
 *   torn lines; the LogPort owns the text then (diag 2 still drains to the UART, for debugging). Before
 *   a lock (listening, no RX) the drain is on and an I2C host's LogPort reads compete with it; diag 1
 *   gives the LogPort all of it. */
#ifndef HOST_LOCK_H
#define HOST_LOCK_H

#include <stdbool.h>
#include <stdint.h>

#include "host_select.h"   /* rf_transport_t (src/proto, pure) */

typedef enum { HL_LISTEN = 0, HL_LOCKED } hl_state_t;

typedef struct {
    uint8_t  st;            /* hl_state_t */
    uint8_t  t;             /* rf_transport_t locked (NONE while listening) */
    uint8_t  diag;          /* settings diag 0 / 1 / 2 */
    uint8_t  uart_rx_seen;  /* any UART RX activity (bytes, errors) seen: §6.6 "off forever" */
    uint8_t  spi_fallback;  /* SPI requested (strap or setting) -> UART; log once */
    uint8_t  just_locked;   /* set by the call that locked; cleared by hl_take_locked */
} hl_lock_t;

void           hl_init(hl_lock_t *h, uint8_t transport_setting, uint8_t diag, rf_transport_t strap);
rf_transport_t hl_on_uart_frame(hl_lock_t *h);    /* a valid PN532 frame on the UART; returns the lock */
rf_transport_t hl_on_i2c_trigger(hl_lock_t *h);   /* a committed I2C trigger transaction */
void           hl_on_uart_rx(hl_lock_t *h);       /* any UART RX byte or error */
rf_transport_t hl_take_locked(hl_lock_t *h);      /* the transport locked since the last call, else NONE:
                                                     host_link calls rf_host_lock() with it once */

bool hl_uart_pn532(const hl_lock_t *h);   /* the UART parser answers PN532 frames */
bool hl_i2c_enabled(const hl_lock_t *h);  /* the I2C slave is enabled */
bool hl_diag_uart(const hl_lock_t *h);    /* rf_log drains to the UART TX (with the "# " prefix) */
/* core0's boot lines before core1's launch (main.c, D-S4.5): the policy core1's host_link starts with,
 * from the settings alone (no strap: it is sampled later): hl_init(transport, diag, NONE) +
 * hl_diag_uart, and for transport 0xFF (USB only, D-S4.6) diag != 1. One rule for both cores, so a
 * fixed UART transport (1), the SPI fallback to UART (3) and a fixed I2C transport (2, D-S4.12) are quiet
 * with diag 0 (review fixes §15.11). */
bool hl_boot_diag_uart(uint8_t transport_setting, uint8_t diag);
static inline rf_transport_t hl_transport(const hl_lock_t *h) { return (rf_transport_t)h->t; }

#endif /* HOST_LOCK_H */
