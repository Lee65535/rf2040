// SPDX-License-Identifier: MIT
/* Host transport auto-detection (FR-HOST-1, BEH-HOST-1) — pure logic, no SDK.
 *
 * Replaces the GP21 boot strap. UART, I2C and SPI sit on disjoint pins on
 * both boards (rf_board.uart_* / i2c_* / spi_*, tables in
 * config/rf2040_pins.h), so the firmware can tell which one a host is
 * wired to:
 *
 *  1. Static phase (boot, pins pulled DOWN, >= 10 ms settle): an attached
 *     host holds its idle level high — UART host TX idles high (-> UART RX),
 *     I2C bus has pull-ups (-> SDA and SCL), SPI host drives CS high
 *     (-> SPI CSn). Exactly one interface high -> lock it.
 *  2. Activity phase (otherwise, pins pulled UP): lock on the first
 *     interface that shows its own signature of traffic — I2C: edges on
 *     both SDA and SCL; SPI: CS falling + SCK edges; UART: falling edges on
 *     RX with no clock activity anywhere. Ambiguous windows are discarded.
 *
 * Shield Rev A5 puts a TXS0108E translator between J2 and these pins; its
 * internal A-side pull-ups hold every line high, so phase 1 always reads
 * "ambiguous" there and phase 2 decides (hosts always talk first in the
 * PN532 / register protocols). Phase 1 still serves untranslated boards.
 *
 * Once a transport (M2+) has parsed a valid frame it calls the HAL lock
 * directly; detection is only the pre-transport arbiter. */
#ifndef RF_HOST_SELECT_H
#define RF_HOST_SELECT_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    RF_TRANSPORT_NONE = 0,   // not decided yet
    RF_TRANSPORT_UART = 1,
    RF_TRANSPORT_I2C = 2,
    RF_TRANSPORT_SPI = 3,
} rf_transport_t;

/* Static levels sampled with pull-downs enabled. */
typedef struct {
    bool uart_rx;   // rf_board.uart_rx
    bool i2c_sda;   // rf_board.i2c_sda
    bool i2c_scl;   // rf_board.i2c_scl
    bool spi_cs;    // rf_board.spi_cs
} rf_host_levels_t;

/* Edge latches collected over one activity window (pull-ups enabled). */
typedef struct {
    bool uart_rx_fall;
    bool i2c_sda_edge;
    bool i2c_scl_edge;
    bool spi_cs_fall;
    bool spi_sck_edge;
} rf_host_edges_t;

rf_transport_t rf_host_classify_static(const rf_host_levels_t *lv);
rf_transport_t rf_host_classify_activity(const rf_host_edges_t *ed);
const char *rf_transport_str(rf_transport_t t);

#endif /* RF_HOST_SELECT_H */
