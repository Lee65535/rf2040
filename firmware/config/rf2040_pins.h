// SPDX-License-Identifier: MIT
/* Pin assignments for the Pico and RP2040-Zero module layouts.
 * The carrier is selected at build time. On 1.0.0 the Zero uses GP3 for
 * RD_POL and GP9 for UART RX. Earlier boards tie both pins to UART RX.
 * See docs/board-design.md for strap detection and the signal table.
 */
#ifndef RF2040_PINS_H
#define RF2040_PINS_H

/* clk_sys = RF_SYS_PER_FC x fc (25 -> 339 MHz default, 10 -> 135.6 MHz):
 * the one clock-ratio constant and its SDK-free derivations
 * (docs/clk-ratio-design.md). Every clk_sys-count value below follows it. */
#include "rf_ratio.h"

#include "rp2040_gpio_fn.h"

/* Carrier revision B6 / C2 / C3 / 1.0.0: LED chain, tag policy scope, GP3 rule. */
#include "rf2040_carrier.h"

/* ---- board tables (docs/board-design.md §2; Peripheral column = Pico / Zero) ----
 *                       Pico  Zero   peripheral (Pico / Zero)            */
#define RF_PICO_CARRIER_A    18   /* PWM slice 1 A   (BEH-RF-1) = net CARR_A */
#define RF_PICO_CARRIER_B    19   /* PWM slice 1 B (inverted)    = net CARR_B */
#define RF_PICO_DAC          26   /* PWM slice 5 A   (BEH-RF-5)            */
#define RF_PICO_RSSI         28   /* ADC2            (BEH-RF-6)            */
#define RF_PICO_READER_RX    14   /* PIO0 in         (BEH-CAP-1)           */
#define RF_PICO_TAG_RX       15   /* PIO1 in + IO_BANK0 edge latch (BEH-CAP-2) */
#define RF_PICO_MODULATE      9   /* SIO             (BEH-RF-4)            */
#define RF_PICO_UART_TX      12   /* UART0 TX        (BEH-CLK-4)           */
#define RF_PICO_UART_RX      13   /* UART0 RX (Pico pin 17 = Zero GP3 pad)  */
#define RF_PICO_I2C_SDA      10   /* I2C1 SDA                              */
#define RF_PICO_I2C_SCL      27   /* I2C1 SCL                              */
#define RF_PICO_SPI_MOSI      4   /* SPI0 RX  (host -> rf2040)             */
#define RF_PICO_SPI_CS        1   /* SPI0 CSn                              */
#define RF_PICO_SPI_SCK       6   /* SPI0 SCK                              */
#define RF_PICO_SPI_MISO      3   /* SPI0 TX  (rf2040 -> host)             */
#define RF_PICO_BUSY         11   /* SIO             (BEH-I2C-8)           */
#define RF_PICO_RGB          20   /* PIO1 SM3 WS2812 (BEH-DIAG-2)          */
#define RF_PICO_STATUS_RGB   255  /* absent */
/* Pico: GP2 and GP7 are reserved as the board-ID pins (no-connect on the
 * shield, read high with the pull-up; docs/board-design.md §2) — never spares.
 * Spares: GP0, 5, 8, 16, 17, 21, 22. GP23/24/25/29 are Pico-internal. */

#define RF_ZERO_CARRIER_A    28   /* PWM slice 6 A (inverted)    = net CARR_B */
#define RF_ZERO_CARRIER_B    29   /* PWM slice 6 B               = net CARR_A */
#define RF_ZERO_DAC          14   /* PWM slice 7 A                         */
#define RF_ZERO_RSSI         26   /* ADC0                                  */
#define RF_ZERO_READER_RX     1   /* PIO0 in                               */
#define RF_ZERO_TAG_RX        0   /* PIO1 in + IO_BANK0 edge latch         */
#define RF_ZERO_MODULATE      8   /* SIO                                   */
#define RF_ZERO_UART_TX       4   /* UART1 TX                              */
#define RF_ZERO_UART_RX       9   /* UART1 RX (net UART_RX, also on GP3)   */
#define RF_ZERO_I2C_SDA       6   /* I2C1 SDA                              */
#define RF_ZERO_I2C_SCL      15   /* I2C1 SCL                              */
#define RF_ZERO_SPI_MOSI     12   /* SPI1 RX                               */
#define RF_ZERO_SPI_CS       13   /* SPI1 CSn                              */
#define RF_ZERO_SPI_SCK      10   /* SPI1 SCK                              */
#define RF_ZERO_SPI_MISO     11   /* SPI1 TX                               */
#define RF_ZERO_BUSY          5   /* SIO                                   */
#define RF_ZERO_RGB          27   /* PIO1 SM3 WS2812                       */
#define RF_ZERO_STATUS_RGB   16   /* on-module WS2812, PIO0 SM3 */
/* Carrier: firmware A/B vs board nets (docs/board-design.md §2, Rev B6). The
 * pin naming is fixed: RF_<B>_CARRIER_A = the pin on PWM channel A,
 * RF_<B>_CARRIER_B = channel B (= A + 1, one slice). Which channel drives
 * which board NET is per-board DATA (RF_<B>_CARRIER_NET_A_CHAN, checked
 * below against RP2040_PWM_CHAN and the docs/board-design.md §2 literals):
 *   Pico: channel A GP18 -> net CARR_A, channel B GP19 -> net CARR_B (0).
 *   Zero: channel A GP28 -> net CARR_B, channel B GP29 -> net CARR_A (1)
 *         (the Rev B6 routing swapped the Zero's carrier nets).
 * The drive is defined per NET, identically on both boards (decision
 * 2026-12-11: equalise in firmware, no PCB crossover):
 *   - the channel on net CARR_A is non-inverted, the one on net CARR_B is
 *     inverted (differential build; CSR A_INV / B_INV, set once by
 *     rf_carrier_init, not timed);
 *   - CC word = (CC of channel B << 16) | CC of channel A. Nominal is
 *     LEVEL | LEVEL on both halves (symmetric: the same word on both boards,
 *     static-asserted below because the per-board swap relies on it). ASK:
 *     net CARR_A gets RF_CARRIER_ASK_CC_A, net CARR_B RF_CARRIER_ASK_CC_B,
 *     so the word is RF_CARRIER_CC_ASK = (B << 16) | A on a Pico and the
 *     halves swapped, RF_CARRIER_CC_ASK_NET_A_ON_B = (A << 16) | B, on a
 *     Zero. rf_board_derive.c rf_carrier_derive() computes the CSR bits and
 *     the word from the board row; rf_carrier_init() stores the word in
 *     rf_carrier_hw.cc_ask, the engine loads it before its timed region.
 * Result: every steady state (init, field off once rf_field_off returns,
 * field on, nominal, ASK, tag mode) puts the identical per-count waveform
 * on each NET on both boards: net
 * CARR_A high on counts 0..LEVEL-1 (ASK 0..A-1), net CARR_B low on
 * 0..LEVEL-1 (ASK 0..B-1), both low A..B-1 at the ASK level. The ASK depth
 * is therefore the same on both boards by construction (first-order phasor
 * model, C1 ∥ C33 = 57 pF: 10.5 % at ratio 25, 13.4 % at ratio 10 on both;
 * before the swap the Zero modelled 9.1 / 10.5 %). Bench gate: Pico vs
 * Zero ASK depth equal within bench tolerance (docs/board-design.md "Rev B6
 * pin map"). Residual (rf_field_on/off assembly unchanged, it releases /
 * forces the pads in GPIO order): the first partial carrier period after
 * rf_field_on and the last before rf_field_off differ between the boards
 * by which net's pad switches first (9 / 10 asm cycles between the two
 * pad writes; 13 / 14 clk_sys with APB waits in m0sim check_carrier).
 * That covers field up / down and every OOK pause edge (14A reader, the
 * default OOK 15693 reader); accepted (rf_field_on/off stay cycle-exact,
 * docs/board-design.md "Rev B6 pin map"), the 10 % ASK path is not
 * affected (it never switches the pads). */
#define RF_PICO_CARRIER_NET_A_CHAN  0   /* net CARR_A on channel A (GP18) */
#define RF_ZERO_CARRIER_NET_A_CHAN  1   /* net CARR_A on channel B (GP29) */
#define RF_BOARD_NET_CARR_A_PIN(B) (RF_##B##_CARRIER_A + RF_##B##_CARRIER_NET_A_CHAN)
#define RF_BOARD_NET_CARR_B_PIN(B) (RF_##B##_CARRIER_A + 1 - RF_##B##_CARRIER_NET_A_CHAN)
/* Zero: GP2 and GP7 sit on shield GND pads (the two board-ID pins, read low)
 * and must never be driven; GP17..25 have no pads on this shield (underside
 * pads removed, docs/board-design.md §2). Zero GP3 shares a pad with Pico pin 17 =
 * Pico GP13 = UART_RX, so on a Zero the UART_RX net reaches GP3 AND GP9:
 * GP3 must stay a Hi-Z input with NO pull (the reset pull-down would load
 * the host's TX line and fight the host-detect pull-up on GP9) and is never
 * driven; UART1 RX on GP9 receives. rf_board_init() sets this up
 * (src/hal/board_hw.c; rf_board_hiz_inputs()). No Zero spare left. */
#define RF_ZERO_GROUNDED_MASK ((1u << 2) | (1u << 7))
#define RF_ZERO_NO_PAD_MASK   (0x1FFu << 17)          /* GP17..GP25 */
#define RF_PICO_INTERNAL_MASK ((1u << 23) | (1u << 24) | (1u << 25) | (1u << 29))
/* Pins on a board net whose signal another GPIO of the same board carries:
 * kept Hi-Z, no pull, never driven (rf_board_hiz_inputs, board_hw.c). */
#define RF_ZERO_SHARED_INPUT_MASK (1u << 3)            /* GP3 on UART_RX */
#define RF_PICO_SHARED_INPUT_MASK 0u

/* ---- RF path settings (pins: board tables above) ---- */
/* Carrier PWM at clkdiv 1: clk_sys / (TOP + 1) = fc exactly. Channel high
 * for counts 0..LEVEL-1: LEVEL/(TOP+1) = 12/25 = 48 % at ratio 25 (50 % is
 * impossible with an odd period), 5/10 = 50 % at ratio 10. */
#define RF_CARRIER_TOP      ((uint32_t)RF_SYS_PER_FC - 1u)   /* 24 | 9 */
#define RF_CARRIER_LEVEL    ((uint32_t)RF_SYS_PER_FC / 2u)   /* 12 | 5 */

/* Drive topology. 1 = hypothesis A: coil
 * pin-to-pin between nets CARR_A/CARR_B, the CARR_B channel inverted (B on
 * a Pico, A on a Zero: per-net rule above) so the nets are exact
 * complements (CARR_A high 0..LEVEL-1, CARR_B high LEVEL..TOP: 0..11 /
 * 12..24 at ratio 25, 0..4 / 5..9 at ratio 10). 0 = hypothesis B:
 * single-ended, no channel inverted, both pins in phase. Equal CC alone is
 * NOT complementary. */
#ifndef RF_CARRIER_DIFFERENTIAL   /* -DRF_CARRIER_DIFFERENTIAL=0: host fwtest_carrier */
#define RF_CARRIER_DIFFERENTIAL 1
#endif
/* Pad slew for CARR_A/CARR_B: 1 = fast edges (cleaner 13.56 MHz square),
 * 0 = reset default (slow). Bench knob: compare edge quality / EMI. */
#define RF_CARRIER_SLEW_FAST    1

/* FeliCa / 14B 10 % ASK (and the 15693 reader only when built with
 * ISO15693_RD_TX_MOD = RF_TX_MOD_ASK; its default is OOK, rf_field_on/off;
 * behaviors §9.1, docs/m2c-felica-design.md
 * §4.2): during an L half the carrier CC is the board's ASK word instead of
 * LEVEL|LEVEL (one store to the double-buffered CC: it latches at the next
 * carrier wrap, so the level changes on a 1/fc boundary). A and B name the
 * NETS (= the channels on a Pico): net CARR_A is high for counts 0..A-1,
 * the inverted net CARR_B for B..TOP, both low between. Ideal-square modulation
 * index m = (1-r)/(1+r): ratio 25: A=9, B=16 -> 9.9 %; ratio 10: A=3, B=6
 * -> 12.1 % (bench gate §14; ISO/IEC 18092 range 8..30 %). Override with
 * -DRF_CARRIER_ASK_CC_A=.. -DRF_CARRIER_ASK_CC_B=..
 * Single-ended build (RF_CARRIER_DIFFERENTIAL 0, no channel inverted,
 * both pins in phase): B defaults to A, so the ASK level is the A duty on
 * both pins (as-built decision O-S3-1, §15) and the Zero's half swap is a
 * no-op. */
#ifndef RF_CARRIER_ASK_CC_A
#if RF_SYS_PER_FC == 25
#define RF_CARRIER_ASK_CC_A  9u
#else
#define RF_CARRIER_ASK_CC_A  3u
#endif
#endif
#ifndef RF_CARRIER_ASK_CC_B
#if !RF_CARRIER_DIFFERENTIAL
#define RF_CARRIER_ASK_CC_B  RF_CARRIER_ASK_CC_A
#elif RF_SYS_PER_FC == 25
#define RF_CARRIER_ASK_CC_B  16u
#else
#define RF_CARRIER_ASK_CC_B  6u
#endif
#endif
/* CC word from the two channels' compare values (PWM CHn_CC: A [15:0],
 * B [31:16]). */
#define RF_CARRIER_CC_WORD(cc_chan_a, cc_chan_b) \
    (((uint32_t)(cc_chan_b) << 16) | (uint32_t)(cc_chan_a))
#define RF_CARRIER_CC_NOMINAL RF_CARRIER_CC_WORD(RF_CARRIER_LEVEL, RF_CARRIER_LEVEL)
/* ASK word, net CARR_A on channel A (Pico): the compile-time definition. */
#define RF_CARRIER_CC_ASK     RF_CARRIER_CC_WORD(RF_CARRIER_ASK_CC_A, RF_CARRIER_ASK_CC_B)
/* ASK word, net CARR_A on channel B (Zero): halves swapped. Run-time code
 * takes the board's word from rf_carrier_derive() / rf_carrier_hw.cc_ask. */
#define RF_CARRIER_CC_ASK_NET_A_ON_B RF_CARRIER_CC_WORD(RF_CARRIER_ASK_CC_B, RF_CARRIER_ASK_CC_A)

/* Load-modulation drive. 1 = "load off" is Hi-Z and
 * "load on" drives low (OE toggle) — only for direct GPIO loading (series R
 * to the tank). 0 = push-pull: high = load on, low = load off — the shield
 * (Rev A4) drives a 2N7002 switch (Q1 + D3 + R10 to the tank), so the MOD pin never
 * sees the tank swing; the reset pull-down keeps Q1 off before init. */
#define RF_MODULATE_HIZ_OFF  0

/* Threshold PWM-DAC at clkdiv 1, RC-filtered externally (hardware RC is the
 * same for both ratios): ratio 25: TOP 8191 -> 339 MHz / 8192 = 41.38 kHz
 * (13-bit); ratio 10: TOP 4095 -> 135.6 MHz / 4096 = 33.11 kHz (12-bit; 8191
 * would drop the ripple to 16.6 kHz). The lower ripple frequency at ratio
 * 10 is a known trade-off (hardware docs). Default 15/128 = 11.7 % of full
 * scale -> ~387 mV (bench-tune): 960 | 480. */
#if RF_SYS_PER_FC == 25
#define RF_DAC_TOP          8191u
#else
#define RF_DAC_TOP          4095u
#endif
#define RF_DAC_DEFAULT      (((RF_DAC_TOP + 1u) * 15u) / 128u)   /* 960 | 480 */
/* ---- metronome (BEH-MET-1): headless pacing slice, no pin routed ---- */
#define RF_METRONOME_SLICE   2
/* Tick of n/fc at clkdiv 1: TOP = RF_SYS_PER_FC * n - 1. Largest tick
 * length (in 1/fc) that fits the 16-bit PWM TOP: N*n - 1 <= 65535, i.e.
 * 2621/fc (193 us) at ratio 25, 6553/fc (483 us) at ratio 10. Timeouts that
 * must cover one tick derive from this (carrier.c). */
#define RF_METRONOME_MAX_NFC (65536u / (uint32_t)RF_SYS_PER_FC)   /* 2621 | 6553 */
/* clk_sys per 1/fc is RF_SYS_PER_FC (rf_ratio.h); the old name
 * RF_TICKS_PER_FC was removed (clk-ratio slice). */

/* ---- host interfaces (pins: board tables above) ---- */
#define RF_UART_BAUD     921600
/* SPI slave (PN532 SPI framing, LSB-first mode 0). Transport lands later
 * (PIO slave: the PL022 needs CS toggles per byte in mode 0); the pins are
 * reserved and used now for auto-detection (FR-HOST-1, BEH-HOST-1). The
 * pins are NOT consecutive on either board: checked per pin below. */

/* The Zero GPIO straps identify the module, not the carrier. The carrier
 * (RF2040_CARRIER, config/rf2040_carrier.h) selects the fitted LED chain
 * (RF_RGB_COUNT) and its PIO program (RF_RGB_PIO_C3) when building the
 * image. All chains use GRB, 1.28 us/bit and the inverting Q2 level shifter. */
#define RF_RGB_PAD_INVERT   1
/* Scale all physically present channels before sending. The 300 mA budget
 * covers LED drive (12 mA per full channel); the USB configuration requests
 * 500 mA (USB_DESC_POWER_MA), leaving room for the MCU, LED idle current
 * and the R21 pull-up. Lower RF_RGB_BUDGET_MA if the supply (for example
 * host VSYS on J2) cannot provide it. */
#define RF_RGB_MA_PER_CH_FULL 12u
#if RF2040_CARRIER_V1_0_0
#define RF_V1_0_0_RD_POL          3u
#define RF_RGB_BUDGET_MA      100u   /* 1.0.0 boot default, tricolour cap enabled */
#define RF_RGB_FULL_MA        (RF_RGB_COUNT * 3u * RF_RGB_MA_PER_CH_FULL)
#else
#define RF_RGB_BUDGET_MA      300u
#endif
#define RF_RGB_SUM_MAX ((RF_RGB_BUDGET_MA * 255u) / RF_RGB_MA_PER_CH_FULL)

/* ---- contract self-checks (a pin-only remap must not silently break) ----
 * Per board B in {PICO, ZERO}, against the RP2040 function matrix
 * (src/board/rp2040_gpio_fn.h). RF_TAG_TIMEBASE_SLICE (3, rf_tag.h) and
 * RF_METRONOME_SLICE (2) are headless and must stay free on both boards. */
#ifndef __cplusplus
#define RF_BOARD_BIT_(B, sig) (1u << RF_##B##_##sig)
#define RF_BOARD_USED_MASK(B)                                                     \
    (RF_BOARD_BIT_(B, CARRIER_A) | RF_BOARD_BIT_(B, CARRIER_B) | RF_BOARD_BIT_(B, DAC) | \
     RF_BOARD_BIT_(B, RSSI) | RF_BOARD_BIT_(B, READER_RX) | RF_BOARD_BIT_(B, TAG_RX) |   \
     RF_BOARD_BIT_(B, MODULATE) | RF_BOARD_BIT_(B, UART_TX) | RF_BOARD_BIT_(B, UART_RX) | \
     RF_BOARD_BIT_(B, I2C_SDA) | RF_BOARD_BIT_(B, I2C_SCL) | RF_BOARD_BIT_(B, SPI_MOSI) | \
     RF_BOARD_BIT_(B, SPI_CS) | RF_BOARD_BIT_(B, SPI_SCK) | RF_BOARD_BIT_(B, SPI_MISO) | \
     RF_BOARD_BIT_(B, BUSY) | RF_BOARD_BIT_(B, RGB))
#define RF_BOARD_SIGNALS 17
#define RF_BOARD_CHECKS(B)                                                                    \
    _Static_assert(__builtin_popcount(RF_BOARD_USED_MASK(B)) == RF_BOARD_SIGNALS,             \
                   #B ": two signals share a GPIO");                                          \
    _Static_assert((RF_BOARD_USED_MASK(B) >> RP2040_NUM_GPIO) == 0u, #B ": GPIO > 29");      \
    _Static_assert((RF_BOARD_USED_MASK(B) & (1u << 2)) == 0u, #B ": GP2 is the board ID");    \
    _Static_assert((RF_BOARD_USED_MASK(B) & (1u << 7)) == 0u, #B ": GP7 is the 2nd board ID");\
    _Static_assert(RP2040_PWM_CHAN(RF_##B##_CARRIER_A) == 0u &&                               \
                   RF_##B##_CARRIER_B == RF_##B##_CARRIER_A + 1,                              \
                   #B ": carrier = channels A/B of one PWM slice");                           \
    _Static_assert((RF_##B##_CARRIER_NET_A_CHAN == 0 || RF_##B##_CARRIER_NET_A_CHAN == 1) &&  \
                   RP2040_PWM_CHAN(RF_BOARD_NET_CARR_A_PIN(B)) == RF_##B##_CARRIER_NET_A_CHAN && \
                   RP2040_PWM_CHAN(RF_BOARD_NET_CARR_B_PIN(B)) == 1u - RF_##B##_CARRIER_NET_A_CHAN && \
                   RP2040_PWM_SLICE(RF_BOARD_NET_CARR_A_PIN(B)) ==                            \
                       RP2040_PWM_SLICE(RF_BOARD_NET_CARR_B_PIN(B)),                          \
                   #B ": nets CARR_A / CARR_B = the two channels of the carrier slice");      \
    _Static_assert(RP2040_PWM_CHAN(RF_##B##_DAC) == 0u, #B ": DAC on a channel A");           \
    _Static_assert(RP2040_PWM_SLICE(RF_##B##_CARRIER_A) != RP2040_PWM_SLICE(RF_##B##_DAC),   \
                   #B ": carrier and DAC need their own slices");                             \
    _Static_assert(RP2040_PWM_SLICE(RF_##B##_CARRIER_A) != RF_METRONOME_SLICE &&             \
                   RP2040_PWM_SLICE(RF_##B##_DAC) != RF_METRONOME_SLICE &&                    \
                   RP2040_PWM_SLICE(RF_##B##_CARRIER_A) != 3u &&                              \
                   RP2040_PWM_SLICE(RF_##B##_DAC) != 3u,                                      \
                   #B ": slices 2 (metronome) and 3 (tag time base) stay headless");          \
    _Static_assert(RP2040_IS_ADC(RF_##B##_RSSI), #B ": RSSI on an ADC pin");                  \
    _Static_assert(RP2040_UART_ROLE(RF_##B##_UART_TX) == RP2040_UART_ROLE_TX &&              \
                   RP2040_UART_ROLE(RF_##B##_UART_RX) == RP2040_UART_ROLE_RX &&              \
                   RP2040_UART_INDEX(RF_##B##_UART_TX) == RP2040_UART_INDEX(RF_##B##_UART_RX),\
                   #B ": UART TX/RX of one instance");                                        \
    _Static_assert(RP2040_I2C_ROLE(RF_##B##_I2C_SDA) == RP2040_I2C_ROLE_SDA &&               \
                   RP2040_I2C_ROLE(RF_##B##_I2C_SCL) == RP2040_I2C_ROLE_SCL &&               \
                   RP2040_I2C_INDEX(RF_##B##_I2C_SDA) == RP2040_I2C_INDEX(RF_##B##_I2C_SCL), \
                   #B ": I2C SDA/SCL of one instance");                                       \
    _Static_assert(RP2040_SPI_ROLE(RF_##B##_SPI_MOSI) == RP2040_SPI_ROLE_RX &&               \
                   RP2040_SPI_ROLE(RF_##B##_SPI_CS) == RP2040_SPI_ROLE_CSN &&                \
                   RP2040_SPI_ROLE(RF_##B##_SPI_SCK) == RP2040_SPI_ROLE_SCK &&               \
                   RP2040_SPI_ROLE(RF_##B##_SPI_MISO) == RP2040_SPI_ROLE_TX &&               \
                   RP2040_SPI_INDEX(RF_##B##_SPI_MOSI) == RP2040_SPI_INDEX(RF_##B##_SPI_CS) && \
                   RP2040_SPI_INDEX(RF_##B##_SPI_MOSI) == RP2040_SPI_INDEX(RF_##B##_SPI_SCK) && \
                   RP2040_SPI_INDEX(RF_##B##_SPI_MOSI) == RP2040_SPI_INDEX(RF_##B##_SPI_MISO), \
                   #B ": SPI slave RX/CSn/SCK/TX of one instance")
RF_BOARD_CHECKS(PICO);
RF_BOARD_CHECKS(ZERO);
_Static_assert((RF_BOARD_USED_MASK(PICO) & RF_PICO_INTERNAL_MASK) == 0u,
               "PICO: GP23/24/25/29 are Pico-internal");
_Static_assert((RF_BOARD_USED_MASK(ZERO) & (1u << RF_ZERO_STATUS_RGB)) == 0u,
               "Zero status LED overlaps a carrier signal");
_Static_assert((RF_BOARD_USED_MASK(ZERO) & (RF_ZERO_GROUNDED_MASK | RF_ZERO_NO_PAD_MASK)) == 0u,
               "ZERO: GP2/GP7 are shield GND, GP17..25 have no pads");
/* Shared shield pads (Zero GP0..GP8 on Pico pins 20..12): the same net must
 * carry the same signal on both boards. Pico pin 20..12 = GP15, GP14, GND,
 * GP13, GP12, GP11, GP10, GND, GP9 (Zero GP0, 1, 2, 3, 4, 5, 6, 7, 8). */
_Static_assert(RF_ZERO_TAG_RX == 0 && RF_PICO_TAG_RX == 15 &&
               RF_ZERO_READER_RX == 1 && RF_PICO_READER_RX == 14 &&
               RF_ZERO_UART_TX == 4 && RF_PICO_UART_TX == 12 &&
               RF_ZERO_BUSY == 5 && RF_PICO_BUSY == 11 &&
               RF_ZERO_I2C_SDA == 6 && RF_PICO_I2C_SDA == 10 &&
               RF_ZERO_MODULATE == 8 && RF_PICO_MODULATE == 9,
               "shared-pad signals must match docs/board-design.md §2");
/* The seventh shared pad: Zero GP3 <-> Pico pin 17 = GP13 = UART_RX. The
 * Zero receives on GP9 (UART1 RX; GP3 has no UART RX function), so GP3 is
 * the Zero's Hi-Z, pull-less input on that net (RF_ZERO_SHARED_INPUT_MASK),
 * never a signal and never driven. */
_Static_assert(RF_PICO_UART_RX == 13 && RF_ZERO_SHARED_INPUT_MASK == (1u << 3) &&
                   RF_ZERO_UART_RX != 3 && RF_PICO_SHARED_INPUT_MASK == 0u,
               "Zero GP3 shares Pico pin 17 (GP13 = UART_RX): Hi-Z input on the Zero");
_Static_assert(!RF_CARRIER_GP3_HIZ || (RF_ZERO_SHARED_INPUT_MASK & (1u << 3)) != 0u,
               "carrier: GP3 Hi-Z needs GP3 in RF_ZERO_SHARED_INPUT_MASK");
_Static_assert((RF_BOARD_USED_MASK(ZERO) & RF_ZERO_SHARED_INPUT_MASK) == 0u &&
                   (RF_ZERO_SHARED_INPUT_MASK & (RF_ZERO_GROUNDED_MASK | RF_ZERO_NO_PAD_MASK)) == 0u &&
                   (RF_BOARD_USED_MASK(PICO) & RF_PICO_SHARED_INPUT_MASK) == 0u &&
                   (RF_PICO_SHARED_INPUT_MASK & RF_PICO_INTERNAL_MASK) == 0u,
               "a shared Hi-Z input is no signal, ID, GND or no-pad pin");
/* Carrier nets, literal from docs/board-design.md §2 (Rev B6): "CARR_A / CARR_B |
 * 18 / 19 | 29 / 28 | PWM slice 1 A / B; slice 6 B / A (swapped on the
 * Zero)". The per-board channel of net CARR_A is the data the carrier
 * drive is derived from (rf_carrier_derive). */
_Static_assert(RF_BOARD_NET_CARR_A_PIN(PICO) == 18 && RF_BOARD_NET_CARR_B_PIN(PICO) == 19 &&
                   RF_PICO_CARRIER_NET_A_CHAN == 0,
               "PICO: net CARR_A = GP18 (slice 1 A), CARR_B = GP19 (docs/board-design.md §2)");
_Static_assert(RF_BOARD_NET_CARR_A_PIN(ZERO) == 29 && RF_BOARD_NET_CARR_B_PIN(ZERO) == 28 &&
                   RF_ZERO_CARRIER_NET_A_CHAN == 1,
               "ZERO: net CARR_A = GP29 (slice 6 B), CARR_B = GP28 (docs/board-design.md §2)");
_Static_assert(RF_RGB_SUM_MAX == (RF2040_CARRIER_V1_0_0 ? 2125u : 6375u), "LED current budget (docs/board-design.md §4)");
_Static_assert(RF_CARRIER_LEVEL <= RF_CARRIER_TOP && RF_DAC_DEFAULT <= RF_DAC_TOP,
               "PWM levels out of range");
/* FeliCa ASK carrier levels (docs/m2c-felica-design.md §4.2). */
_Static_assert(RF_CARRIER_ASK_CC_A > 0u && RF_CARRIER_ASK_CC_A < RF_CARRIER_LEVEL,
               "ASK: 0 < A < LEVEL (A duty below nominal, never zero)");
#if RF_CARRIER_DIFFERENTIAL
_Static_assert(RF_CARRIER_ASK_CC_B >= RF_CARRIER_LEVEL && RF_CARRIER_ASK_CC_B <= RF_CARRIER_TOP,
               "ASK (differential, CARR_B inverted): LEVEL <= B <= TOP");
#else
_Static_assert(RF_CARRIER_ASK_CC_B == RF_CARRIER_ASK_CC_A ||
                   (RF_CARRIER_ASK_CC_B >= RF_CARRIER_LEVEL && RF_CARRIER_ASK_CC_B <= RF_CARRIER_TOP),
               "ASK (single-ended): A == B (A duty on both pins) or LEVEL <= B <= TOP");
#endif
_Static_assert((RF_CARRIER_CC_ASK & 0xFFFFu) == RF_CARRIER_ASK_CC_A &&
                   (RF_CARRIER_CC_ASK >> 16) == RF_CARRIER_ASK_CC_B,
               "Pico ASK word (net CARR_A on channel A): CC = (B << 16) | A");
_Static_assert((RF_CARRIER_CC_ASK_NET_A_ON_B & 0xFFFFu) == RF_CARRIER_ASK_CC_B &&
                   (RF_CARRIER_CC_ASK_NET_A_ON_B >> 16) == RF_CARRIER_ASK_CC_A &&
                   RF_CARRIER_CC_ASK_NET_A_ON_B ==
                       ((RF_CARRIER_CC_ASK << 16) | (RF_CARRIER_CC_ASK >> 16)),
               "Zero ASK word (net CARR_A on channel B): the Pico word's halves swapped");
/* The nominal word is the same on both boards ONLY because its halves are
 * equal: the engine writes RF_CARRIER_CC_NOMINAL as a constant, while the
 * ASK word is per board (rf_carrier_hw.cc_ask). */
_Static_assert((RF_CARRIER_CC_NOMINAL & 0xFFFFu) == RF_CARRIER_LEVEL &&
                   (RF_CARRIER_CC_NOMINAL >> 16) == RF_CARRIER_LEVEL &&
                   (RF_CARRIER_CC_NOMINAL & 0xFFFFu) == (RF_CARRIER_CC_NOMINAL >> 16),
               "nominal CC = LEVEL | LEVEL: symmetric, board-independent");
/* Clock-ratio derivations (docs/clk-ratio-design.md §1). */
_Static_assert(RF_CARRIER_TOP + 1u == (uint32_t)RF_SYS_PER_FC && RF_CARRIER_LEVEL >= 1u,
               "carrier period must be exactly RF_SYS_PER_FC clk_sys = 1/fc");
_Static_assert(RF_SYSCLK_KHZ_NOMINAL / (RF_DAC_TOP + 1u) >= 33u && RF_DAC_TOP <= 0xFFFFu,
               "threshold DAC ripple must stay >= 33 kHz (external RC)");
_Static_assert(RF_DAC_DEFAULT * 1000u >= (RF_DAC_TOP + 1u) * 116u &&
               RF_DAC_DEFAULT * 1000u <= (RF_DAC_TOP + 1u) * 118u,
               "RF_DAC_DEFAULT must stay ~11.7 % of full scale (~387 mV)");
_Static_assert((uint64_t)RF_METRONOME_MAX_NFC * RF_SYS_PER_FC - 1u <= 0xFFFFu &&
               ((uint64_t)RF_METRONOME_MAX_NFC + 1u) * RF_SYS_PER_FC - 1u > 0xFFFFu,
               "RF_METRONOME_MAX_NFC must be the largest n with N*n - 1 in 16 bits");
_Static_assert(RF_SYSCLK_KHZ_NOMINAL / RF_BOOT2_SPI_CLKDIV <= 133000u,
               "boot2 QSPI SCK must stay <= 133 MHz (BEH-CLK-5)");
#endif

#endif /* RF2040_PINS_H */
