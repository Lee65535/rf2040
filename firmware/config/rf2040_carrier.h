// SPDX-License-Identifier: MIT
/*
 * rf2040 carrier revision (docs/c2-fix-contract.md §3): which shield PCB the
 * module sits on. The GP2/GP7 straps identify the MCU module (Pico or Zero,
 * src/board/rf_board.h), not the carrier, so the carrier is a build option:
 * CMake RF2040_CARRIER=B6|C2|C3|1.0.0 (default C2) defines exactly one of
 * RF2040_CARRIER_B6 / _C2 / _C3 / _V1_0_0 as 1 (the others 0).
 *
 *   B6  Rev B6 shield: 12 SK6812-EC20 (LED1-12), legacy WS2812 timing.
 *   C2  C2 carrier: 4 SK6812-EC20 (LED1-4 at y 12/22/32/42 mm,
 *       hardware/C2/assembly-CPL.csv), legacy timing, the C3 four-pixel role
 *       mapping (whole-panel roles, chain index 0 = LED1).
 *   C3  Legacy: 4 side-emitting SK6812D-EC3210R from bottom to top, the
 *       C3 PIO program (rf_ws2812_sk6812d.pio: 800 ns T1H).
 *   1.0.0  Zero app, C3 LED timing at 100 mA, GP3 reader polarity, tag-only DAC.
 *
 * Pure preprocessor (no SDK): included by config/rf2040_pins.h and by host
 * tests. Without any RF2040_CARRIER_* (host builds) the carrier defaults to
 * C2, or C3 when the deprecated RF2040_C3_LEDS=1 is given.
 */
#ifndef RF2040_CARRIER_H
#define RF2040_CARRIER_H

#if !defined(RF2040_CARRIER_B6) && !defined(RF2040_CARRIER_C2) && !defined(RF2040_CARRIER_C3) && !defined(RF2040_CARRIER_V1_0_0)
#if defined(RF2040_C3_LEDS) && RF2040_C3_LEDS
#define RF2040_CARRIER_C3 1
#else
#define RF2040_CARRIER_C2 1
#endif
#endif
#ifndef RF2040_CARRIER_B6
#define RF2040_CARRIER_B6 0
#endif
#ifndef RF2040_CARRIER_C2
#define RF2040_CARRIER_C2 0
#endif
#ifndef RF2040_CARRIER_C3
#define RF2040_CARRIER_C3 0
#endif
#ifndef RF2040_CARRIER_V1_0_0
#define RF2040_CARRIER_V1_0_0 0
#endif
#if RF2040_CARRIER_B6 + RF2040_CARRIER_C2 + RF2040_CARRIER_C3 + RF2040_CARRIER_V1_0_0 != 1
#error "rf2040: exactly one of RF2040_CARRIER_B6 / _C2 / _C3 / _V1_0_0 must be 1"
#endif

/* Both side-emitter carriers use the same PIO waveform. */
#ifndef RF2040_C3_LEDS
#define RF2040_C3_LEDS (RF2040_CARRIER_C3 || RF2040_CARRIER_V1_0_0)
#elif RF2040_C3_LEDS != (RF2040_CARRIER_C3 || RF2040_CARRIER_V1_0_0)
#error "rf2040: RF2040_C3_LEDS contradicts the carrier"
#endif

/* rf_carrier_id (src/board/rf_board.c, one flash byte read by tools/m0sim)
 * and the name in the USB `info` line ("carrier=<name>"). */
#define RF_CARRIER_ID_B6 6u
#define RF_CARRIER_ID_C2 2u
#define RF_CARRIER_ID_C3 3u
#define RF_CARRIER_ID_V1_0_0 4u
#if RF2040_CARRIER_B6
#define RF_CARRIER_ID   RF_CARRIER_ID_B6
#define RF_CARRIER_NAME "B6"
#elif RF2040_CARRIER_C2
#define RF_CARRIER_ID   RF_CARRIER_ID_C2
#define RF_CARRIER_NAME "C2"
#elif RF2040_CARRIER_C3
#define RF_CARRIER_ID   RF_CARRIER_ID_C3
#define RF_CARRIER_NAME "C3"
#else
#define RF_CARRIER_ID   RF_CARRIER_ID_V1_0_0
#define RF_CARRIER_NAME "1.0.0"
#endif

/* LED chain (docs/board-design.md §4): pixel count and driver. RF_RGB_PIO_C3 1 =
 * rf_ws2812_sk6812d.pio (C3 timing; CMake selects the same .pio from the
 * carrier), 0 = rf_ws2812.pio (legacy SK6812-EC20 timing: T0H 320 ns,
 * T1H 640 ns). Both: GRB, 16 SM cycles (1.28 us) per bit, Q2-inverted pad. */
#if RF2040_CARRIER_B6
#define RF_RGB_COUNT  12   /* legacy SK6812-EC20 frame, LED1-12 */
#define RF_RGB_PIO_C3 0
#elif RF2040_CARRIER_C2
#define RF_RGB_COUNT  4    /* LED1-4, chain order = C3 role mapping */
#define RF_RGB_PIO_C3 0
#else
#define RF_RGB_COUNT  4    /* Side emitters from bottom to top */
#define RF_RGB_PIO_C3 1
#endif
/* Wire time of one frame: RF_RGB_COUNT x 24 bits x 1.28 us, rounded up
 * (369 us for 12, 123 us for 4); the chain latches after >= 280 us of low
 * (SK6812: > 80 us typical; WS2812B parts > 280 us; 300 us used). */
#define RF_RGB_FRAME_US ((RF_RGB_COUNT * 24u * 128u + 99u) / 100u)
#define RF_RGB_LATCH_US 300u
/* Hold DIN low for one latch time after the SM starts, even on a warm boot
 * (C3/1.0.0; the legacy chains start at once). */
#define RF_RGB_INIT_LATCH RF_RGB_PIO_C3

/* The stepped NFC-A / NFC-V tag threshold policy of the C2 bench packages
 * (src/app/rf_pers.c c2_tag_a(); the runtime Zero check stays there). */
#if defined(RF2040_APP) && RF2040_APP && RF2040_CARRIER_C2
#define RF_CARRIER_TAG_STEPPED 1
#else
#define RF_CARRIER_TAG_STEPPED 0
#endif

/* GP3 starts high-impedance on every carrier. Only 1.0.0 may drive it
 * after verifying both Zero straps at runtime. */
#define RF_CARRIER_GP3_HIZ (!RF2040_CARRIER_V1_0_0)

#endif /* RF2040_CARRIER_H */
