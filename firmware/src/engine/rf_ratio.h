// SPDX-License-Identifier: MIT
/* Clock ratio (docs/clk-ratio-design.md): clk_sys = RF_SYS_PER_FC x fc,
 * fc = 13.56 MHz. Supported builds:
 *   RF_SYS_PER_FC 25 -> 339 MHz   (default; vreg 1.30 V, boot2 SSI CLKDIV 4)
 *   RF_SYS_PER_FC 10 -> 135.6 MHz (vreg 1.15 V, boot2 SSI CLKDIV 2)
 * Both come from the same PLL VCO (12 MHz x 113 = 1356 MHz; postdiv 4x1 or
 * 5x2). Set it with -DRF_SYS_PER_FC=<n> (CMake: RF2040_SYS_PER_FC; host
 * tests: run.sh loops over both). EVERY clk_sys <-> fc / tick / us
 * relation in firmware, tests and tools derives from this header — never
 * write a literal 25, 339 or "/5 clk per tick" again.
 *
 * Unit domains:
 *   clk_sys cycles      CPU work, PIO at /1 (reader RX meter)
 *   1/fc ("nfc")        protocol timing (ISO FDT, bit periods)
 *   tag ticks           pause meter + tag time base, always 5 per 1/fc
 *                       (67.8 MHz at both ratios: divider = RF_SYS_PER_TAG_TICK)
 * CPU work is constant in cycles, so it costs 2.5x more fc at ratio 10.
 *
 * SDK-free: included by firmware, pure modules and host tests. */
#ifndef RF_RATIO_H
#define RF_RATIO_H

#include <stdint.h>

#ifndef RF_SYS_PER_FC
#define RF_SYS_PER_FC 25
#endif
#if (RF_SYS_PER_FC != 25) && (RF_SYS_PER_FC != 10)
#error "RF_SYS_PER_FC must be 25 (339 MHz) or 10 (135.6 MHz)"
#endif

#define RF_FC_HZ               13560000u
#define RF_FC_KHZ              13560u
#define RF_SYSCLK_KHZ_NOMINAL  (RF_FC_KHZ * (uint32_t)RF_SYS_PER_FC)   /* 339000 / 135600 */

/* Tag tick domain: 5 ticks per 1/fc at both ratios. */
#define RF_TAG_TICKS_PER_FC_RATIO 5u
#define RF_SYS_PER_TAG_TICK    ((uint32_t)RF_SYS_PER_FC / RF_TAG_TICKS_PER_FC_RATIO) /* 5 / 2 */
#if (RF_SYS_PER_FC % 5) != 0
#error "RF_SYS_PER_FC must be a multiple of 5 (integer tag-tick divider)"
#endif

/* Integer clock dividers. */
#define RF_RX_PAUSE_CLKDIV       RF_SYS_PER_TAG_TICK        /* rf_rx_pause.pio  -> 67.8 MHz */
#define RF_TAG_TIMEBASE_DIV      RF_SYS_PER_TAG_TICK        /* PWM tag time base -> 67.8 MHz */
#define RF_TX_MANCHESTER_CLKDIV  ((uint32_t)RF_SYS_PER_FC)  /* rf_tx_manchester.pio -> fc */
#define RF_RX_PERIOD_CLKDIV      1u                         /* reader RX meter: clk_sys */
/* FeliCa (docs/m2c-felica-design.md §5.1, §7.2). */
#define RF_TX_FELICA_CLKDIV      ((uint32_t)RF_SYS_PER_FC)  /* rf_tx_felica.pio -> fc: 32 SM cycles = 32/fc half */
#define RF_RX_ENV_CLKDIV         1u                         /* rf_rx_env.pio: clk_sys counts */
/* ISO 14443B (docs/m2c-iso14b-design.md §6.1, §7.2). */
#define RF_TX_CHIP_CLKDIV        ((uint32_t)RF_SYS_PER_FC)  /* rf_tx_chip.pio -> fc: 8 SM cycles = 8/fc chip */
#define RF_TAG_ENV_CLKDIV        RF_SYS_PER_TAG_TICK        /* rf_rx_env.pio on PIO0 SM2: 1 SM cycle = 1 tag tick */
_Static_assert(8u * RF_TX_CHIP_CLKDIV == 40u * RF_SYS_PER_TAG_TICK,
               "rf_tx_chip: one chip (8 SM cycles) = 8/fc = 40 tag ticks");
_Static_assert(RF_TAG_ENV_CLKDIV == RF_SYS_PER_TAG_TICK && RF_TAG_ENV_CLKDIV == RF_TAG_TIMEBASE_DIV &&
                   RF_TAG_ENV_CLKDIV * RF_TAG_TICKS_PER_FC_RATIO == (uint32_t)RF_SYS_PER_FC,
               "tag env meter: one SM cycle = one tag tick (the time base's unit)");
/* ISO 15693 (docs/m2c-iso15693-design.md §7.2, C7): the same rf_tx_chip
 * program on PIO1 SM2 at twice the divider, so one chip (8 SM cycles) is
 * 16/fc = 80 tag ticks, half a fc/32 subcarrier period. Integer at both
 * ratios (50 | 20). */
#define RF_TX_CHIP16_CLKDIV      (2u * (uint32_t)RF_SYS_PER_FC)  /* rf_tx_chip -> fc/2: 8 SM cycles = 16/fc chip */
_Static_assert(8u * RF_TX_CHIP16_CLKDIV == 80u * RF_SYS_PER_TAG_TICK && RF_TX_CHIP16_CLKDIV <= 0xFFFFu,
               "rf_tx_chip at RF_TX_CHIP16_CLKDIV: one chip (8 SM cycles) = 16/fc = 80 tag ticks, "
               "16-bit integer divider");
_Static_assert(RF_TX_CHIP16_CLKDIV == 2u * RF_TX_CHIP_CLKDIV,
               "the 15693 chip is exactly twice the 14B chip (same program, divider doubled)");
#define RF_BOOT2_SPI_CLKDIV      ((RF_SYS_PER_FC == 25) ? 4u : 2u) /* 84.75 / 67.8 MHz QSPI */

/* Conversions (all integer, no division at run time when used with
 * constants). */
#define RF_CYC_PER_NFC(n)        ((uint32_t)(n) * (uint32_t)RF_SYS_PER_FC)
#define RF_NFC_CEIL_OF_CYC(c)    (((uint32_t)(c) + (uint32_t)RF_SYS_PER_FC - 1u) / (uint32_t)RF_SYS_PER_FC)
#define RF_TICKS_CEIL_OF_CYC(c)  (((uint32_t)(c) + RF_SYS_PER_TAG_TICK - 1u) / RF_SYS_PER_TAG_TICK)
/* A CPU-time bound that was calibrated in cycles at ratio 25 and must keep
 * its WALL-CLOCK meaning: scale by ratio/25 (e.g. spin counts). */
#define RF_SCALE_FROM_25(x)      (((uint32_t)(x) * (uint32_t)RF_SYS_PER_FC + 24u) / 25u)
/* us <-> cycles (135.6 MHz is not an integer MHz). Compile-time constants
 * only: 64-bit division must never run on the M0+ (no divider, flash helper). */
#define RF_CYC_OF_US(us)         ((uint32_t)(((uint64_t)(us) * RF_SYSCLK_KHZ_NOMINAL + 999u) / 1000u))

#endif /* RF_RATIO_H */
