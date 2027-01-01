// SPDX-License-Identifier: MIT
/* Board tables and the pure board-ID decision (docs/board-design.md §1-§2).
 * SDK-free: linked into the firmware and into host tests. The GPIO side
 * (rf_board_init) lives in src/hal/board_hw.c.
 *
 * Every number below comes from the RF_PICO_* / RF_ZERO_* macros of
 * config/rf2040_pins.h (hardware.md §2.1); slices, channels, instances and
 * the ADC input are DERIVED with the RP2040_* function-matrix macros
 * (rp2040_gpio_fn.h), never retyped. The compile-time checks in
 * rf2040_pins.h guarantee the roles; this file only assembles the rows.
 *
 * Clean-room: fresh implementation. */
#include <stddef.h>

#include "rf2040_pins.h"
#include "rf_board.h"

#define RF_BOARD_ROW(B, ID, NAME)                                         \
    {                                                                     \
        .id = (ID),                                                       \
        .name = (NAME),                                                   \
        .carrier_a = RF_##B##_CARRIER_A,                                  \
        .carrier_b = RF_##B##_CARRIER_B,                                  \
        .carrier_slice = RP2040_PWM_SLICE(RF_##B##_CARRIER_A),            \
        .dac = RF_##B##_DAC,                                              \
        .dac_slice = RP2040_PWM_SLICE(RF_##B##_DAC),                      \
        .dac_chan = RP2040_PWM_CHAN(RF_##B##_DAC),                        \
        .rssi = RF_##B##_RSSI,                                            \
        .rssi_adc = RP2040_ADC_CH(RF_##B##_RSSI),                         \
        .reader_rx = RF_##B##_READER_RX,                                  \
        .tag_rx = RF_##B##_TAG_RX,                                        \
        .modulate = RF_##B##_MODULATE,                                    \
        .uart_tx = RF_##B##_UART_TX,                                      \
        .uart_rx = RF_##B##_UART_RX,                                      \
        .uart_index = RP2040_UART_INDEX(RF_##B##_UART_TX),                \
        .i2c_sda = RF_##B##_I2C_SDA,                                      \
        .i2c_scl = RF_##B##_I2C_SCL,                                      \
        .i2c_index = RP2040_I2C_INDEX(RF_##B##_I2C_SDA),                  \
        .spi_mosi = RF_##B##_SPI_MOSI,                                    \
        .spi_cs = RF_##B##_SPI_CS,                                        \
        .spi_sck = RF_##B##_SPI_SCK,                                      \
        .spi_miso = RF_##B##_SPI_MISO,                                    \
        .spi_index = RP2040_SPI_INDEX(RF_##B##_SPI_MOSI),                 \
        .busy = RF_##B##_BUSY,                                            \
        .status_rgb = RF_##B##_STATUS_RGB,                                \
        .rgb = RF_##B##_RGB,                                              \
        .carrier_net_a_chan = RF_##B##_CARRIER_NET_A_CHAN,                \
    }

#define RF_BOARD_ROW_PICO RF_BOARD_ROW(PICO, RF_BOARD_PICO, "Pico")
#define RF_BOARD_ROW_ZERO RF_BOARD_ROW(ZERO, RF_BOARD_ZERO, "RP2040-Zero")

const rf_board_t rf_board_table[RF_BOARD_COUNT] = {
    [RF_BOARD_PICO] = RF_BOARD_ROW_PICO,
    [RF_BOARD_ZERO] = RF_BOARD_ROW_ZERO,
};

/* Carrier revision of this image (config/rf2040_carrier.h; docs/c2-fix-contract.md §3 C3). The name is
 * fixed: tools/m0sim reads this byte from the ELF. Nothing in the firmware reads it (the `info` line
 * uses RF_CARRIER_NAME); CMakeLists.txt links with --require-defined=rf_carrier_id, which keeps it
 * through --gc-sections (this GCC ignores __attribute__((retain))). */
const uint8_t rf_carrier_id = RF_CARRIER_ID;

/* RAM copy of the active row. Statically the Pico row, so code that runs
 * before rf_board_init()/rf_board_select() (host tests written before the
 * board slice) still sees a consistent, contract-checked board; the
 * firmware overwrites it as the first statement of main(). */
rf_board_t rf_board = RF_BOARD_ROW_PICO;
rf_board_src_t rf_board_src = RF_BOARD_SRC_DETECTED;
uint8_t rf_board_id_low_samples;
uint8_t rf_board_id2_low_samples;

_Static_assert(RF_BOARD_ID_SAMPLES >= 1u && RF_BOARD_ID_SAMPLES <= 255u,
               "rf_board_id_low_samples is a uint8_t count of samples");
_Static_assert(RF_BOARD_ID_PIN == 2u && RF_BOARD_ID2_PIN == 7u,
               "board ID pins are GP2 and GP7 (hardware.md §2.1: Pico pins 18 / 13)");
_Static_assert(RF_ZERO_GROUNDED_MASK == ((1u << RF_BOARD_ID_PIN) | (1u << RF_BOARD_ID2_PIN)),
               "the board ID pins are exactly the Zero's shield-GND pads");
_Static_assert((RF_BOARD_USED_MASK(PICO) & RF_ZERO_GROUNDED_MASK) == 0u,
               "the board ID pins are unconnected spares on a Pico");

rf_board_id_t rf_board_decide(unsigned low_gp2, unsigned low_gp7, unsigned n, int forced,
                              rf_board_src_t *src)
{
    /* defensive: more lows than samples counts as all low */
    if (low_gp2 > n) {
        low_gp2 = n;
    }
    if (low_gp7 > n) {
        low_gp7 = n;
    }
    rf_board_id_t id;
    rf_board_src_t s;
    if (n != 0u && low_gp2 == n && low_gp7 == n) {
        id = RF_BOARD_ZERO;            /* both pads on shield GND */
        s = RF_BOARD_SRC_DETECTED;
    } else if (n != 0u && low_gp2 == 0u && low_gp7 == 0u) {
        id = RF_BOARD_PICO;            /* both pads unconnected */
        s = RF_BOARD_SRC_DETECTED;
    } else {
        /* Inconsistent (e.g. an open GP2 joint on a Zero: GP2 high, GP7
         * low), or no samples. With the pull-up on, a low sample needs a
         * GND contact, which only a Zero has on these pads: at least half
         * low on either pin -> ZERO (ties included), else PICO; n = 0 ->
         * PICO (2 * 0 >= 0 must not count). */
        const bool zero = n != 0u && (2u * low_gp2 >= n || 2u * low_gp7 >= n);
        id = zero ? RF_BOARD_ZERO : RF_BOARD_PICO;
        s = RF_BOARD_SRC_MAJORITY;
    }
    if (forced == (int)RF_BOARD_PICO || forced == (int)RF_BOARD_ZERO) {
        id = (rf_board_id_t)forced;
        s = RF_BOARD_SRC_FORCED;
    }
    if (src != NULL) {
        *src = s;
    }
    return id;
}

void rf_board_select(rf_board_id_t id, rf_board_src_t src)
{
    if ((unsigned)id >= (unsigned)RF_BOARD_COUNT) {
        id = RF_BOARD_PICO;   /* defensive: never index past the table */
    }
    rf_board = rf_board_table[id];
    rf_board_src = src;
}
