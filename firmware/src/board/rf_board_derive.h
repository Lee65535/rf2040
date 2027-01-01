// SPDX-License-Identifier: MIT
/* Board-derived pin state of the board-dependent HAL modules, as pure
 * (SDK-free) functions of an rf_board_t row (docs/board-design.md §3, §5).
 *
 * The firmware computes its RAM caches with these (src/hal/tag.c
 * rf_tag_init: tag-RX probe shift / INTR register / latch masks, MOD mask;
 * src/hal/host_detect.c rf_host_detect_boot: the sampled host pins), and
 * the host tests link the SAME functions and drive them from rf_board, while
 * the modelled hardware side takes its GPIO numbers from literal per-board
 * values (hardware.md §2.1). A wrong derivation, or an rf_board_select that
 * does not switch the row, then fails the tests instead of passing on both
 * sides of the same mistake.
 *
 * Clean-room: fresh implementation. */
#ifndef RF_BOARD_DERIVE_H
#define RF_BOARD_DERIVE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_board.h"

/* IO_BANK0 INTR nibble bits of one GPIO (RP2040 datasheet §2.19.6;
 * the SDK's GPIO_IRQ_*: src/hal/tag.c static-asserts the equality). */
#define RF_IRQ_LEVEL_LOW   0x1u
#define RF_IRQ_LEVEL_HIGH  0x2u
#define RF_IRQ_EDGE_LOW    0x4u
#define RF_IRQ_EDGE_HIGH   0x8u

/* Tag path (src/hal/tag.c s_hw): pause-end probe and MOD pin. */
typedef struct {
    uint32_t pe_sh;        /* 31 - tag_rx: GPIO_IN bit -> sign bit (lsls t, sh) */
    uint32_t pe_intr_reg;  /* IO_BANK0 INTR register index of tag_rx (0..3) */
    uint32_t pe_fell;      /* EDGE_LOW of tag_rx in that register (W1C / test) */
    uint32_t pe_dip;       /* EDGE_LOW | LEVEL_LOW of tag_rx in that register */
    uint32_t mod_pin;      /* MOD GPIO (IO_BANK0 CTRL index) */
    uint32_t mod_mask;     /* 1u << mod_pin (SIO) */
} rf_tag_pins_t;

/* false (and *out zeroed) if a pin is not a GPIO (>= 30). */
bool rf_tag_pins_derive(const rf_board_t *b, rf_tag_pins_t *out);

/* Host auto-detection (src/hal/host_detect.c): the sampled pins, in this
 * order. UART TX is ours (diagnostics) and not sampled. */
enum {
    RF_HOST_PIN_UART_RX,
    RF_HOST_PIN_I2C_SDA,
    RF_HOST_PIN_I2C_SCL,
    RF_HOST_PIN_SPI_CS,
    RF_HOST_PIN_SPI_SCK,
    RF_HOST_PIN_COUNT
};
void rf_host_pins(const rf_board_t *b, unsigned out[RF_HOST_PIN_COUNT]);

/* Boot pad plan (src/hal/board_hw.c rf_board_init, right after the board is
 * selected): GPIO mask of Hi-Z inputs with NO pull at boot
 * (RF_<B>_SHARED_INPUT_MASK, config/rf2040_pins.h). Zero: GP3 shares
 * UART_RX with GP9 on B6/C2/C3 and stays Hi-Z. Only 1.0.0 changes GP3 to
 * RD_POL after checking both straps. Pico or an unknown id: none. */
uint32_t rf_board_hiz_inputs(const rf_board_t *b);

/* Carrier drive (src/hal/carrier.c rf_carrier_init; config/rf2040_pins.h
 * "Carrier: firmware A/B vs board nets"). PWM CSR polarity bits (RP2040
 * datasheet §4.5.3 CHn_CSR; carrier.c static-asserts the SDK's
 * PWM_CH0_CSR_*_INV_BITS against them). */
#define RF_PWM_CSR_A_INV   0x4u
#define RF_PWM_CSR_B_INV   0x8u

typedef struct {
    uint32_t csr_inv;      /* CSR A_INV / B_INV bits of the carrier slice */
    uint32_t cc_nominal;   /* CC word, nominal carrier: (level << 16) | level */
    uint32_t cc_ask;       /* CC word, ASK level (rf_carrier_hw.cc_ask) */
} rf_carrier_cfg_t;

/* Per-NET drive, identical on every board: the channel on net CARR_A
 * (b->carrier_net_a_chan) is non-inverted with compare value ask_a at the
 * ASK level; the channel on net CARR_B is inverted when `differential`
 * (else in phase) with compare value ask_b. Nominal: level on both
 * channels. So net CARR_A is high on counts 0..level-1 (ASK 0..ask_a-1) and
 * net CARR_B, differential, low on 0..level-1 (ASK 0..ask_b-1), whichever
 * channel carries it. Pico (chan 0): CSR B_INV, ASK word (ask_b << 16) |
 * ask_a; Zero (chan 1): CSR A_INV, (ask_a << 16) | ask_b.
 * false (and *out zeroed) for b == NULL, carrier_net_a_chan > 1, level 0,
 * or a compare value > 0xFFFF. */
bool rf_carrier_derive(const rf_board_t *b, bool differential, uint32_t level, uint32_t ask_a,
                       uint32_t ask_b, rf_carrier_cfg_t *out);

/* rf_carrier_derive with this build's config/rf2040_pins.h settings
 * (RF_CARRIER_DIFFERENTIAL, RF_CARRIER_LEVEL, RF_CARRIER_ASK_CC_A/_B). */
bool rf_carrier_derive_build(const rf_board_t *b, rf_carrier_cfg_t *out);

#endif /* RF_BOARD_DERIVE_H */
