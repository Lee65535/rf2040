// SPDX-License-Identifier: MIT
/* BEH-RF-1..3: PWM-synthesized 13.56 MHz carrier into the LC tank (PWM
 * period RF_SYS_PER_FC clk_sys, config/rf2040_pins.h);
 * field on/off is the OOK gate used by all reader-side modulation. */
#ifndef RF_CARRIER_H
#define RF_CARRIER_H

#include <stdbool.h>
#include <stdint.h>
#include "pico.h"   /* __time_critical_func */
#include "rf2040_carrier.h"
#if RF2040_CARRIER_V1_0_0
#include "rf_leds.h"
#endif

/* Hot-path register cache (RAM, .data), filled by rf_carrier_init() from
 * rf_board (docs/board-design.md §3): the SRAM paths (rf_field_on/off, the
 * engine's field check) reach the carrier slice and pads only through
 * these pointers, never through rf_board or a slice/pin number. Until
 * rf_carrier_init() every pointer aims at a RAM dummy (a stray call touches
 * no hardware; the field reads as off). Plain volatile uint32_t (= the SDK's
 * io_rw_32), so the host mocks need no SDK types. carrier.c's assembly
 * depends on this exact layout (static-asserted there). */
typedef struct {
    volatile uint32_t *slice;        /* +0  &pwm_hw->slice[carrier_slice].csr
                                      *     (CSR at +0, CTR at +8) */
    volatile uint32_t *csr_xor;      /* +4  XOR alias of that CSR */
    volatile uint32_t *ctrl_a;       /* +8  &io_bank0_hw->io[carrier_a].ctrl;
                                      *     carrier_b's CTRL at +8 (B = A + 1) */
    volatile uint32_t *ctrl_a_xor;   /* +12 XOR alias of ctrl_a (B's at +8) */
    bool field_on;                   /* +16 rf_field_is_on() (+17..19 padding) */
    volatile uint32_t *cc;           /* +20 &pwm_hw->slice[carrier_slice].cc: the
                                      *     engine's ASK step writes .cc_ask /
                                      *     .cc_nominal here
                                      *     (docs/m2c-felica-design.md §4.2);
                                      *     not used by rf_field_on/off */
    uint32_t cc_ask;                 /* +24 this board's ASK CC word
                                      *     (rf_carrier_derive: per-net drive,
                                      *     halves swapped on a Zero); the
                                      *     engine loads it before its timed
                                      *     region; not used by rf_field_on/off */
    uint32_t cc_nominal;             /* +28 active carrier, restored after ASK */
} rf_carrier_hw_t;
extern rf_carrier_hw_t rf_carrier_hw;

/* Configure the board's carrier pads (rf_board.carrier_a/_b) and PWM slice
 * (rf_board.carrier_slice), fill rf_carrier_hw; leaves the field OFF (both
 * pads forced low). Polarity and ASK word per board from
 * rf_carrier_derive_build(&rf_board): the channel on net CARR_A
 * non-inverted, the one on net CARR_B inverted (differential), so each net
 * carries the same waveform on a Pico and a Zero. Needs rf_board_init()
 * first. false (nothing touched) on a board row that breaks the contract. */
bool rf_carrier_init(void);

/* BEH-RF-1: field on (counter restarted, pad override released). */
void __time_critical_func(rf_field_on)(void);

/* BEH-RF-2: field off within one carrier period; both pads forced low. */
void __time_critical_func(rf_field_off)(void);

/* Session boundary on a reset or takeover by the tag/sniffer. The engine's
 * timed OOK pauses use rf_field_off directly and must keep LEDs quiet. */
static inline void rf_field_release(void)
{
    rf_field_off();
#if RF2040_CARRIER_V1_0_0
    (void)rf_leds_reader_hold(false);
#endif
}

bool rf_field_is_on(void);

/* OOK pause (architecture.md §4.2): aligns to the next metronome tick, then
 * field off for exactly `ticks` ticks of the unit the caller armed, then
 * field on. Bounded (NFR-4): returns false if the metronome is not
 * running (field is restored on). ticks == 0 -> no-op, true. */
bool __time_critical_func(rf_carrier_pause)(uint32_t ticks);

#endif /* RF_CARRIER_H */
