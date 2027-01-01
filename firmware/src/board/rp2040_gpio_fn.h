// SPDX-License-Identifier: MIT
/* RP2040 GPIO function matrix (datasheet §2.19.2, "Function Select" table),
 * as integer-constant macros so the board tables in config/rf2040_pins.h can
 * be checked at compile time (docs/board-design.md §2). SDK-free.
 *
 *   F1 SPI   instance = (g >> 3) & 1       role g % 4: 0 RX, 1 CSn, 2 SCK, 3 TX
 *   F2 UART  instance = ((g >> 2) ^ (g >> 3)) & 1
 *                                          role g % 4: 0 TX, 1 RX, 2 CTS, 3 RTS
 *   F3 I2C   instance = (g >> 1) & 1       role g & 1: 0 SDA, 1 SCL
 *   F4 PWM   slice    = (g >> 1) & 7       channel g & 1: 0 A, 1 B
 *   ADC      GP26..GP29 -> input g - 26
 *
 * tests/host/test_board.c checks these against an independently typed copy
 * of the datasheet table (never derive one from the other). */
#ifndef RP2040_GPIO_FN_H
#define RP2040_GPIO_FN_H

#define RP2040_NUM_GPIO          30u

#define RP2040_SPI_INDEX(g)      ((((unsigned)(g)) >> 3) & 1u)
#define RP2040_SPI_ROLE(g)       (((unsigned)(g)) & 3u)
#define RP2040_SPI_ROLE_RX       0u
#define RP2040_SPI_ROLE_CSN      1u
#define RP2040_SPI_ROLE_SCK      2u
#define RP2040_SPI_ROLE_TX       3u

#define RP2040_UART_INDEX(g)     (((((unsigned)(g)) >> 2) ^ (((unsigned)(g)) >> 3)) & 1u)
#define RP2040_UART_ROLE(g)      (((unsigned)(g)) & 3u)
#define RP2040_UART_ROLE_TX      0u
#define RP2040_UART_ROLE_RX      1u

#define RP2040_I2C_INDEX(g)      ((((unsigned)(g)) >> 1) & 1u)
#define RP2040_I2C_ROLE(g)       (((unsigned)(g)) & 1u)
#define RP2040_I2C_ROLE_SDA      0u
#define RP2040_I2C_ROLE_SCL      1u

#define RP2040_PWM_SLICE(g)      ((((unsigned)(g)) >> 1) & 7u)
#define RP2040_PWM_CHAN(g)       (((unsigned)(g)) & 1u)

#define RP2040_IS_ADC(g)         (((unsigned)(g)) >= 26u && ((unsigned)(g)) <= 29u)
#define RP2040_ADC_CH(g)         (((unsigned)(g)) - 26u)

/* IO_BANK0 raw interrupt latches: INTR0..3, 8 GPIOs per register, 4 bits
 * per GPIO (LEVEL_LOW, LEVEL_HIGH, EDGE_LOW, EDGE_HIGH). */
#define RP2040_INTR_REG(g)       (((unsigned)(g)) >> 3)
#define RP2040_INTR_SHIFT(g)     (4u * (((unsigned)(g)) & 7u))

#endif /* RP2040_GPIO_FN_H */
