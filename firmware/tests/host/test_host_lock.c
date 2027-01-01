// SPDX-License-Identifier: MIT
/* Host test of the host-link lock policy (docs/m3-design.md §6.5, §6.6, §11 S4 "host-link lock
 * tests"; src/host/host_lock.[ch]):
 *  - listen: UART and I2C both served; the first valid PN532 frame locks UART (I2C off), the first I2C
 *    trigger locks I2C (UART keeps listening, no PN532 answers); first lock wins, never unlocks;
 *  - fixed transport setting 1/2 skips listening; 3 (SPI) falls back to UART with the log flag;
 *  - a strap / boot-detection result takes precedence over the setting;
 *  - hl_take_locked reports the lock once (rf_host_lock is called once);
 *  - the §6.6 diagnostics table for diag 0/1/2 in every state.
 * Pure: links src/host/host_lock.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>

#include "host_lock.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 60) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

int main(void)
{
    hl_lock_t h;

    /* listen, UART wins */
    hl_init(&h, 0, 0, RF_TRANSPORT_NONE);
    CHECK(h.st == HL_LISTEN && hl_transport(&h) == RF_TRANSPORT_NONE, "listen");
    CHECK(hl_uart_pn532(&h) && hl_i2c_enabled(&h) && hl_diag_uart(&h), "listen: both, diag on");
    CHECK(hl_take_locked(&h) == RF_TRANSPORT_NONE, "nothing locked");
    CHECK(hl_on_uart_frame(&h) == RF_TRANSPORT_UART && h.st == HL_LOCKED, "UART frame locks");
    CHECK(hl_take_locked(&h) == RF_TRANSPORT_UART && hl_take_locked(&h) == RF_TRANSPORT_NONE, "reported once");
    CHECK(hl_uart_pn532(&h) && !hl_i2c_enabled(&h) && !hl_diag_uart(&h), "UART: I2C off, diag off");
    CHECK(hl_on_i2c_trigger(&h) == RF_TRANSPORT_UART && hl_take_locked(&h) == RF_TRANSPORT_NONE, "first lock wins");

    /* listen, I2C wins */
    hl_init(&h, 0, 0, RF_TRANSPORT_NONE);
    CHECK(hl_on_i2c_trigger(&h) == RF_TRANSPORT_I2C && hl_take_locked(&h) == RF_TRANSPORT_I2C, "I2C trigger locks");
    /* review fix 1 (§15.11, D-S4.12): locked to I2C the LogPort owns rf_log (one consumer cursor): drain off */
    CHECK(!hl_uart_pn532(&h) && hl_i2c_enabled(&h) && !hl_diag_uart(&h), "I2C: no PN532 on UART, diag off");
    CHECK(hl_on_uart_frame(&h) == RF_TRANSPORT_I2C && !hl_uart_pn532(&h), "a later UART frame changes nothing");
    hl_on_uart_rx(&h);
    CHECK(!hl_diag_uart(&h), "locked I2C: diag stays off after UART RX");

    /* diag 0: UART RX seen while listening -> diag off forever, PN532 still possible */
    hl_init(&h, 0, 0, RF_TRANSPORT_NONE);
    hl_on_uart_rx(&h);
    CHECK(!hl_diag_uart(&h) && hl_uart_pn532(&h) && h.st == HL_LISTEN, "RX seen: diag off, still listening");

    /* fixed settings */
    hl_init(&h, 1, 0, RF_TRANSPORT_NONE);
    CHECK(h.st == HL_LOCKED && hl_transport(&h) == RF_TRANSPORT_UART && !hl_i2c_enabled(&h) && !hl_diag_uart(&h),
          "setting 1 UART");
    CHECK(hl_take_locked(&h) == RF_TRANSPORT_UART, "setting lock reported");
    hl_init(&h, 2, 0, RF_TRANSPORT_NONE);
    CHECK(hl_transport(&h) == RF_TRANSPORT_I2C && !hl_uart_pn532(&h) && !hl_diag_uart(&h), "setting 2 I2C");
    hl_init(&h, 0, 0, RF_TRANSPORT_I2C);
    CHECK(hl_transport(&h) == RF_TRANSPORT_I2C && !hl_diag_uart(&h), "I2C strap: diag off");
    hl_init(&h, 3, 0, RF_TRANSPORT_NONE);
    CHECK(hl_transport(&h) == RF_TRANSPORT_UART && h.spi_fallback, "setting 3 SPI -> UART + log");
    hl_init(&h, 9, 0, RF_TRANSPORT_NONE);
    CHECK(h.st == HL_LISTEN, "unknown setting: listen");
    /* strap precedence */
    hl_init(&h, 1, 0, RF_TRANSPORT_I2C);
    CHECK(hl_transport(&h) == RF_TRANSPORT_I2C, "strap over setting");
    hl_init(&h, 2, 0, RF_TRANSPORT_SPI);
    CHECK(hl_transport(&h) == RF_TRANSPORT_UART && h.spi_fallback, "SPI strap -> UART");

    /* diag 1 / 2 in every state */
    for (int d = 1; d <= 2; d++) {
        hl_init(&h, 0, (uint8_t)d, RF_TRANSPORT_NONE);
        CHECK(hl_diag_uart(&h) == (d == 2), "diag %d listen", d);
        CHECK(hl_uart_pn532(&h) == (d != 2), "diag %d: PN532 on UART only without debug", d);
        hl_on_uart_frame(&h);
        CHECK(hl_diag_uart(&h) == (d == 2), "diag %d after UART frame", d);
        CHECK((h.st == HL_LISTEN) == (d == 2), "diag 2: a UART frame never locks");
        hl_init(&h, 2, (uint8_t)d, RF_TRANSPORT_NONE);
        CHECK(hl_diag_uart(&h) == (d == 2), "diag %d locked I2C", d);
    }
    /* review fix (§15.11): core0's boot lines (main.c) follow hl_boot_diag_uart: quiet with diag 1, and with
     * diag 0 when the setting locks at once (1, and 3: SPI falls back to UART; 2: I2C, the LogPort owns the
     * text, review fix 1); USB only (0xFF) prints unless diag 1; it equals hl_init + hl_diag_uart (core1's
     * initial policy) for every setting */
    for (unsigned t = 0; t <= 0xFFu; t++) {
        for (uint8_t d = 0; d <= 2u; d++) {
            const bool quiet_want = d == 1u || (d == 0u && (t == 1u || t == 2u || t == 3u));
            CHECK(hl_boot_diag_uart((uint8_t)t, d) == !quiet_want, "boot lines transport %u diag %u", t, d);
            if (t != 0xFFu) {
                hl_init(&h, (uint8_t)t, d, RF_TRANSPORT_NONE);
                CHECK(hl_boot_diag_uart((uint8_t)t, d) == hl_diag_uart(&h), "same rule as core1 (%u, %u)", t, d);
            }
        }
    }
    printf("test_host_lock: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
