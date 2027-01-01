// SPDX-License-Identifier: MIT
/* Board selection: Pico-layout (U1) or Waveshare RP2040-Zero (U6) on the
 * Rev B shield (docs/board-design.md). One
 * firmware image serves both; the board is identified at boot from GP2 and
 * GP7 (pull-up on: low = Zero, whose GP2 and GP7 both sit on shield GND
 * pads, Pico pins 18 / 13; high = Pico, whose GP2 and GP7 are left
 * unconnected) BEFORE any other pin is configured. Two independent pads, so
 * one open castellation joint on a Zero cannot pass as a clean Pico.
 *
 * SDK-free (pure): the tables and the ID decision are host-testable. The
 * GPIO read lives in src/hal/board_hw.c (rf_board_init).
 *
 * Rules (contract, docs/board-design.md §1-§3):
 *   - rf_board (RAM, .data/.bss) is the ONLY run-time source of pin and
 *     peripheral numbers. The const tables are read only by rf_board_init.
 *   - Time-critical code (RF_RAMFUNC / __time_critical_func) never reads a
 *     flash table; it caches the masks/pointers/shifts it needs in its own
 *     RAM state at its init (after rf_board_init), so the hot path costs the
 *     same as with compile-time pins.
 *   - RF_BOARD_ID_PIN / RF_BOARD_ID2_PIN are read once at boot and never
 *     driven, on either board. */
#ifndef RF_BOARD_H
#define RF_BOARD_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    RF_BOARD_PICO = 0,   /* Raspberry Pi Pico layout (incl. USB-C variants) */
    RF_BOARD_ZERO = 1,   /* Waveshare RP2040-Zero, rotated (hardware.md §2.1) */
    RF_BOARD_COUNT
} rf_board_id_t;

#define RF_BOARD_ID_PIN        2u   /* same GPIO number on both boards */
#define RF_BOARD_ID2_PIN       7u   /* second, independent ID pad (Zero: shield GND) */

/* How the ID was obtained (reported in the boot banner). */
typedef enum {
    RF_BOARD_SRC_DETECTED = 0,   /* GP2 and GP7: every sample of both pins equal */
    RF_BOARD_SRC_MAJORITY = 1,   /* anything else (inconsistent): rule below, warn */
    RF_BOARD_SRC_FORCED   = 2,   /* build-time RF2040_BOARD=PICO|ZERO */
} rf_board_src_t;

typedef struct {
    rf_board_id_t id;
    const char   *name;          /* "Pico" | "RP2040-Zero" (banner only) */
    /* RF path */
    uint8_t carrier_a, carrier_b, carrier_slice;   /* slice A / B channels */
    uint8_t dac, dac_slice, dac_chan;
    uint8_t rssi, rssi_adc;
    uint8_t reader_rx, tag_rx;                     /* PIO0 / PIO1 inputs */
    uint8_t modulate;                              /* SIO push-pull */
    /* host interfaces */
    uint8_t uart_tx, uart_rx, uart_index;          /* uart0 | uart1 */
    uint8_t i2c_sda, i2c_scl, i2c_index;           /* i2c0 | i2c1 */
    uint8_t spi_mosi, spi_cs, spi_sck, spi_miso, spi_index; /* slave RX/CSn/SCK/TX */
    uint8_t busy;
    /* indicators */
    uint8_t rgb;                                   /* WS2812 chain DIN (PIO) */
    /* carrier nets (hardware.md §2.1): the PWM channel of carrier_slice
     * (0 = A = carrier_a, 1 = B = carrier_b) that drives board net CARR_A;
     * net CARR_B is on the other one. Pico 0, Zero 1 (Rev B6 swap). The
     * drive polarity and the ASK CC word follow from it (rf_carrier_derive).
     * The offsets of the fields above are unchanged. */
    uint8_t carrier_net_a_chan;
    uint8_t status_rgb;                            /* on-module DIN, 255 if absent */
} rf_board_t;

/* The two compile-time-checked tables (built from config/rf2040_pins.h). */
extern const rf_board_t rf_board_table[RF_BOARD_COUNT];

/* Carrier revision built into the image: 6 = B6, 2 = C2, 3 = C3, 4 = 1.0.0 (config/rf2040_carrier.h).
 * One flash byte; the symbol name is fixed (tools/m0sim reads it). */
extern const uint8_t rf_carrier_id;

/* Active board: a RAM copy of one table entry, valid after rf_board_init()
 * (or rf_board_select() in host tests). */
extern rf_board_t rf_board;
extern rf_board_src_t rf_board_src;
extern uint8_t rf_board_id_low_samples;    /* GP2, of RF_BOARD_ID_SAMPLES (banner) */
extern uint8_t rf_board_id2_low_samples;   /* GP7, of RF_BOARD_ID_SAMPLES (banner) */

#define RF_BOARD_ID_SAMPLES    8u   /* per pin */

/* Pure ID decision from n samples per pin, of which low_gp2 / low_gp7 read
 * low. forced is -1 (auto) or an rf_board_id_t.
 *   both pins unanimous low  -> ZERO, *src = DETECTED
 *   both pins unanimous high -> PICO, *src = DETECTED
 *   anything else (the pins disagree, or either is mixed; n = 0) -> *src =
 *   MAJORITY (the banner warns): ZERO if at least half the samples of
 *   EITHER pin read low (a pulled-up pin reads low only through a GND pad,
 *   and only a Zero has GND on these pads), else PICO. n = 0 -> PICO.
 * Forced wins with *src = FORCED (the samples are still reported). */
rf_board_id_t rf_board_decide(unsigned low_gp2, unsigned low_gp7, unsigned n, int forced,
                              rf_board_src_t *src);

/* Copy table entry `id` into rf_board (host tests and rf_board_init). */
void rf_board_select(rf_board_id_t id, rf_board_src_t src);

/* Firmware only (src/hal/board_hw.c): read GP2 and GP7 per docs/board-design.md §1,
 * decide, select. Must be the first thing main() does. */
void rf_board_init(void);

#endif /* RF_BOARD_H */
