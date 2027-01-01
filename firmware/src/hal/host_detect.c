// SPDX-License-Identifier: MIT
/* Clean-room: host transport auto-detection pins (FR-HOST-1, BEH-HOST-1).
 * Pins per board (rf_board: UART RX, I2C SDA/SCL, SPI CSn/SCK; Pico and
 * RP2040-Zero maps in config/rf2040_pins.h), taken at rf_host_detect_boot().
 * The bus instances (rf_board.uart_index / i2c_index / spi_index) belong to
 * the transports that claim the pins when they land (M2); detection itself
 * only reads pad levels and IO_BANK0 edge latches. */
#include "pico/stdlib.h"
#include "hardware/structs/iobank0.h"

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_board_derive.h"
#include "rf_host_detect.h"

/* Sampled pins, in this order (rf_host_pins(&rf_board) at boot: the pure
 * derivation the host tests link too, src/board/rf_board_derive.c). UART TX
 * is ours (diagnostics) and not sampled. */
enum {
    P_UART_RX = RF_HOST_PIN_UART_RX,
    P_I2C_SDA = RF_HOST_PIN_I2C_SDA,
    P_I2C_SCL = RF_HOST_PIN_I2C_SCL,
    P_SPI_CS = RF_HOST_PIN_SPI_CS,
    P_SPI_SCK = RF_HOST_PIN_SPI_SCK,
    P_COUNT = RF_HOST_PIN_COUNT
};
static unsigned s_pins[P_COUNT];

static rf_transport_t s_locked = RF_TRANSPORT_NONE;

/* M3-S1b (§1.2): polled delays, no sleep_ms / default alarm pool (core1 runs host detection). */
static void wait_us(uint32_t us)
{
    const uint32_t t0 = time_us_32();
    while ((uint32_t)(time_us_32() - t0) < us) {
        tight_loop_contents();
    }
}

/* Raw INTR latches (set by edges even with the IRQ disabled). */
static uint32_t raw_events(unsigned gpio)
{
    return (io_bank0_hw->intr[gpio / 8u] >> (4u * (gpio % 8u))) & 0xfu;
}

static void clear_edges(void)
{
    for (unsigned i = 0; i < P_COUNT; i++) {
        gpio_acknowledge_irq(s_pins[i], GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE);
    }
}

rf_transport_t rf_host_detect_boot(void)
{
    rf_host_pins(&rf_board, s_pins);
    for (unsigned i = 0; i < P_COUNT; i++) {
        // UART RX keeps its UART function (stdio, BEH-CLK-4): pad level and
        // the INTR edge latches are readable whatever the FUNCSEL is.
        if (i != P_UART_RX) {
            gpio_init(s_pins[i]);      // SIO input
            gpio_set_dir(s_pins[i], GPIO_IN);
        }
        gpio_pull_down(s_pins[i]);     // ~50-80 kOhm: any host idle-high wins
    }
    wait_us(10000u);
    rf_host_levels_t lv = {
        .uart_rx = gpio_get(s_pins[P_UART_RX]),
        .i2c_sda = gpio_get(s_pins[P_I2C_SDA]),
        .i2c_scl = gpio_get(s_pins[P_I2C_SCL]),
        .spi_cs = gpio_get(s_pins[P_SPI_CS]),
    };
    rf_transport_t t = rf_host_classify_static(&lv);
    if (t != RF_TRANSPORT_NONE) {
#if !RF2040_APP
        rf_host_lock(t);
#endif
        // M3 app (docs/m3-design.md §15.11 review fix): host_link records the lock (host_lock.c maps an
        // SPI strap to UART, §9: no SPI transport in M3), so rf_host_transport() names what is served.
        return t;
    }
    // Activity phase: idle-high everywhere so unconnected pins cannot
    // produce edges; a host's drivers / pull-ups override these.
    for (unsigned i = 0; i < P_COUNT; i++) {
        gpio_pull_up(s_pins[i]);
    }
    wait_us(1000u);
    clear_edges();
    return RF_TRANSPORT_NONE;
}

rf_transport_t rf_host_detect_poll(void)
{
    if (s_locked != RF_TRANSPORT_NONE) {
        return s_locked;
    }
    const uint32_t any = GPIO_IRQ_EDGE_FALL | GPIO_IRQ_EDGE_RISE;
    rf_host_edges_t ed = {
        .uart_rx_fall = raw_events(s_pins[P_UART_RX]) & GPIO_IRQ_EDGE_FALL,
        .i2c_sda_edge = raw_events(s_pins[P_I2C_SDA]) & any,
        .i2c_scl_edge = raw_events(s_pins[P_I2C_SCL]) & any,
        .spi_cs_fall = raw_events(s_pins[P_SPI_CS]) & GPIO_IRQ_EDGE_FALL,
        .spi_sck_edge = raw_events(s_pins[P_SPI_SCK]) & any,
    };
    clear_edges();
    rf_transport_t t = rf_host_classify_activity(&ed);
    if (t != RF_TRANSPORT_NONE) {
        rf_host_lock(t);
    }
    return t;
}

void rf_host_lock(rf_transport_t t)
{
    if (s_locked == RF_TRANSPORT_NONE) {
        s_locked = t;
        // Pin functions (UART/I2C/SPI peripheral or PIO, instance from
        // rf_board) are claimed by the transport itself when it lands (M2);
        // until then pins stay SIO inputs. UART RX is re-muxed to the stdio
        // UART by main.c.
    }
}

rf_transport_t rf_host_transport(void)
{
    return s_locked;
}
