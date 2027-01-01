// SPDX-License-Identifier: MIT
/* Clean-room: fresh implementation against behaviors.md BEH-RF-1..3.
 * Pins and slice per board (rf_board, docs/board-design.md §3): Pico GP18/19
 * on PWM slice 1, RP2040-Zero GP28/29 on slice 6 (config/rf2040_pins.h).
 * Polarity and ASK word per board NET (rf_carrier_derive): the Zero's nets
 * are swapped (GP29 = channel B = net CARR_A), so its channel A is the
 * inverted one and its ASK word has the halves swapped. */
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/gpio.h"
#include "hardware/structs/iobank0.h"
#include "hardware/structs/padsbank0.h"

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_board_derive.h"
#include "rf_carrier.h"
#include "rf_metronome.h"
#include "rf_tx.h"

#include <stddef.h>
#include <stdint.h>

/* Before rf_carrier_init() every cached register pointer aims here (3 words:
 * the hot code also touches pointer + 8). */
static uint32_t s_unset_sink[3];

rf_carrier_hw_t rf_carrier_hw = {
    .slice = s_unset_sink,
    .csr_xor = s_unset_sink,
    .ctrl_a = s_unset_sink,
    .ctrl_a_xor = s_unset_sink,
    .field_on = false,
    .cc = s_unset_sink,
    .cc_ask = RF_CARRIER_CC_ASK,
    .cc_nominal = RF_CARRIER_CC_NOMINAL,
};

/* The layout the assembly below relies on (32-bit pointers: the target;
 * the 64-bit host build of tests/host/fwtest_carrier.c skips it). */
#if UINTPTR_MAX == 0xFFFFFFFFu
_Static_assert(offsetof(rf_carrier_hw_t, slice) == 0 && offsetof(rf_carrier_hw_t, csr_xor) == 4 &&
               offsetof(rf_carrier_hw_t, ctrl_a) == 8 && offsetof(rf_carrier_hw_t, ctrl_a_xor) == 12 &&
               offsetof(rf_carrier_hw_t, field_on) == 16 && sizeof(bool) == 1,
               "rf_carrier_hw layout is hard-coded in rf_field_on/off");
/* FeliCa ASK (docs/m2c-felica-design.md §4.2): the CC pointer sits AFTER the
 * fields the assembly uses, so their offsets (and rf_field_on/off) are
 * unchanged. */
_Static_assert(offsetof(rf_carrier_hw_t, cc) == 20 && offsetof(rf_carrier_hw_t, cc_ask) == 24 &&
                   offsetof(rf_carrier_hw_t, cc_nominal) == 28 && sizeof(rf_carrier_hw_t) == 32,
               "rf_carrier_hw.cc at +20 (after field_on + padding), .cc_ask at +24");
#endif
_Static_assert(RF_PWM_CSR_A_INV == PWM_CH0_CSR_A_INV_BITS && RF_PWM_CSR_B_INV == PWM_CH0_CSR_B_INV_BITS,
               "rf_board_derive.h CSR polarity bits = the SDK's");
_Static_assert(offsetof(pwm_slice_hw_t, cc) == 12, "PWM slice: CC at +12");
_Static_assert(offsetof(pwm_slice_hw_t, csr) == 0 && offsetof(pwm_slice_hw_t, ctr) == 8,
               "PWM slice: CSR at +0, CTR at +8");
_Static_assert(offsetof(io_bank0_hw_t, io[1].ctrl) - offsetof(io_bank0_hw_t, io[0].ctrl) == 8,
               "IO_BANK0: next GPIO's CTRL 8 bytes on");
_Static_assert(PWM_CH0_CSR_EN_BITS == 1u, "PWM CSR EN is bit 0");
_Static_assert(IO_BANK0_GPIO0_CTRL_OUTOVER_LSB == 8u && IO_BANK0_GPIO0_CTRL_OUTOVER_BITS == 0x300u &&
                   GPIO_OVERRIDE_NORMAL == 0 && GPIO_OVERRIDE_LOW == 2,
               "OUTOVER field [9:8]: NORMAL 0, LOW 2");

/* hw_write_masked() through cached pointers (init only; the hot paths
 * below do the same in assembly). */
static void cached_write_masked(volatile uint32_t *reg, volatile uint32_t *reg_xor,
                                uint32_t values, uint32_t mask)
{
    *reg_xor = (*reg ^ values) & mask;
}

/* Route one carrier pad to the PWM already forced low, in ONE CTRL write.
 * gpio_set_function() would write CTRL = FUNCSEL only (OUTOVER = NORMAL),
 * so a pad routed by it follows the PWM output until the next override
 * write: on a stopped slice the inverted channel (B on a Pico, A on a Zero)
 * is high, then the other once the levels are set (DC across the coil, ~1-2 us; review
 * finding, m0sim check_budget traces it). The pad setup gpio_set_function()
 * does first (input enable on, output disable off) is done here too, while
 * the pad is still unrouted (FUNCSEL NULL: OE off, no drive). */
static void carrier_route_low(uint pin)
{
    hw_write_masked(&pads_bank0_hw->io[pin], PADS_BANK0_GPIO0_IE_BITS,
                    PADS_BANK0_GPIO0_IE_BITS | PADS_BANK0_GPIO0_OD_BITS);
    io_bank0_hw->io[pin].ctrl =
        ((uint32_t)GPIO_FUNC_PWM << IO_BANK0_GPIO0_CTRL_FUNCSEL_LSB) |
        ((uint32_t)GPIO_OVERRIDE_LOW << IO_BANK0_GPIO0_CTRL_OUTOVER_LSB) |
        ((uint32_t)GPIO_OVERRIDE_HIGH << IO_BANK0_GPIO0_CTRL_OEOVER_LSB);
}

static void carrier_override(uint32_t ovr)
{
    const uint32_t v = ovr << IO_BANK0_GPIO0_CTRL_OUTOVER_LSB;
    cached_write_masked(&rf_carrier_hw.ctrl_a[0], &rf_carrier_hw.ctrl_a_xor[0], v,
                        IO_BANK0_GPIO0_CTRL_OUTOVER_BITS);
    cached_write_masked(&rf_carrier_hw.ctrl_a[2], &rf_carrier_hw.ctrl_a_xor[2], v,
                        IO_BANK0_GPIO0_CTRL_OUTOVER_BITS);
}

#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
static uint32_t net_cc(uint32_t a, uint32_t b)
{
    return rf_board.carrier_net_a_chan ? RF_CARRIER_CC_WORD(b, a) : RF_CARRIER_CC_WORD(a, b);
}

void rf_tx_apply(void)
{
    const rf_tx_profile_t p = rf_tx_profile(rf_tx_requested());
    /* A change in ASK alone leaves both nominal compare counts intact. */
    rf_carrier_hw.cc_ask = net_cc(p.ask_a, p.ask_b);
    const uint32_t nominal = net_cc(p.a, p.b);
    if (nominal == rf_carrier_hw.cc_nominal) return;
    rf_carrier_hw.cc_nominal = nominal;
    *rf_carrier_hw.cc = nominal;
}
#endif

bool rf_carrier_init(void)
{
    const uint pin_a = rf_board.carrier_a;
    const uint pin_b = rf_board.carrier_b;
    const uint slice = rf_board.carrier_slice;
    rf_carrier_cfg_t drive;   // per-board polarity + ASK word (per-net rule)
    if (pin_b != pin_a + 1u || slice >= NUM_PWM_SLICES || !rf_carrier_derive_build(&rf_board, &drive) ||
        drive.cc_nominal != RF_CARRIER_CC_NOMINAL) {
        return false;   // B = A + 1 on one slice, full drive at startup
    }
    rf_carrier_hw.slice = &pwm_hw->slice[slice].csr;
    rf_carrier_hw.csr_xor = hw_xor_alias(&pwm_hw->slice[slice].csr);
    rf_carrier_hw.ctrl_a = &io_bank0_hw->io[pin_a].ctrl;
    rf_carrier_hw.ctrl_a_xor = hw_xor_alias(&io_bank0_hw->io[pin_a].ctrl);
    rf_carrier_hw.cc = &pwm_hw->slice[slice].cc;
    rf_carrier_hw.cc_ask = drive.cc_ask;
    rf_carrier_hw.cc_nominal = drive.cc_nominal;
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    rf_tx_reset();
#endif

    // Route both pads to the PWM with OUTOVER = LOW and OEOVER = HIGH in one
    // CTRL write each (carrier_route_low): from the routing on, no pad ever
    // follows the PWM output during setup (e.g. the inverted channel on a
    // stopped slice would drive high). Both pads are ALWAYS driven outputs, never
    // Hi-Z (shield Rev A5: the series-LC loop closes only through
    // CARR_A/CARR_B via R1/R2, so in tag mode they must be driven low or the
    // coil does not resonate — no tag RX envelope on TAG_RX, nothing for MOD
    // to load). Field off = OE forced + OUTOVER low; field on = OE forced +
    // PWM output. Not left to the PWM block's own OE (deasserted for channel
    // B in its input modes).
    carrier_route_low(pin_a);
    carrier_route_low(pin_b);
    gpio_disable_pulls(pin_a);
    gpio_disable_pulls(pin_b);
    // 12 mA pads on both coil drive pins (BEH-RF-1).
    gpio_set_drive_strength(pin_a, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_drive_strength(pin_b, GPIO_DRIVE_STRENGTH_12MA);
#if RF_CARRIER_SLEW_FAST
    gpio_set_slew_rate(pin_a, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(pin_b, GPIO_SLEW_RATE_FAST);
#endif

    pwm_config cfg = pwm_get_default_config();   // clkdiv = 1
    // Differential: the channel on net CARR_B inverted (B on a Pico, A on a
    // Zero), the exact complement of net CARR_A; single-ended: neither.
    pwm_config_set_output_polarity(&cfg, (drive.csr_inv & RF_PWM_CSR_A_INV) != 0u,
                                   (drive.csr_inv & RF_PWM_CSR_B_INV) != 0u);
    pwm_init(slice, &cfg, false);
    // clk_sys / (TOP + 1) = fc (TOP + 1 = RF_SYS_PER_FC); duty LEVEL/(TOP+1)
    // on both channels: 12/25 = 48 % at ratio 25, 5/10 = 50 % at ratio 10.
    pwm_set_wrap(slice, RF_CARRIER_TOP);
    pwm_set_both_levels(slice, (uint16_t)(drive.cc_nominal & 0xFFFFu),   /* = RF_CARRIER_CC_NOMINAL, */
                        (uint16_t)(drive.cc_nominal >> 16));                /* symmetric: either board */
    pwm_set_counter(slice, 0);
    pwm_set_enabled(slice, false);
    carrier_override(GPIO_OVERRIDE_LOW);   // field-off idle: both pads low
    rf_carrier_hw.field_on = false;
    return true;
}

/* rf_field_on / rf_field_off: the OOK gate of every reader TX edge.
 *
 * Board-independent timing: with compile-time pins these were C, each
 * register address a literal-pool load. With run-time pins the addresses
 * come from rf_carrier_hw (RAM); in C, GCC then keeps the struct base live
 * and spills (+5 / +7 cycles). Hand-scheduled instead, so that every store
 * issues at EXACTLY the clk_sys cycle (after entry) it did in the C version
 * the engine timing (rf_engine.h error budget, L_set) was measured on, and
 * each call takes the same total — on both boards, at both ratios:
 *   rf_field_on : CTR @6, CSR @17, CTRL_A @26, CTRL_B @35, flag @39; 43 total
 *   rf_field_off: CSR @10, CTRL_A @22, CTRL_B @32, flag @37; 41 total
 * (M0+: LDR/STR 2, LDM 1+N, BX 2, others 1; SRAM, zero wait states;
 * call/return overhead excluded). The nops fill the slots the old code
 * spent on literal loads. Semantics are hw_write_masked()'s: read the
 * register, write (value ^ want) & mask to its XOR alias.
 * Leaf, no stack, clobbers r0-r3 only (AAPCS caller-saved). */
__attribute__((naked)) void __time_critical_func(rf_field_on)(void)   // BEH-RF-1
{
    pico_default_asm_volatile(
        "ldr   r3, 1f            \n"   //  0 r3 = &rf_carrier_hw
        "ldr   r2, [r3, #0]      \n"   //  2 r2 = slice CSR address (CTR at +8)
        "movs  r1, #0            \n"   //  4
        "nop                     \n"   //  5
        "str   r1, [r2, #8]      \n"   //  6 CTR = 0: carrier restarts at phase 0
        "ldr   r0, [r2, #0]      \n"   //  8 r0 = CSR
        "movs  r1, #1            \n"   // 10 EN
        "bics  r1, r0            \n"   // 11 r1 = (CSR ^ EN) & EN
        "ldr   r0, [r3, #4]      \n"   // 12 r0 = CSR XOR alias
        "ldr   r2, [r3, #8]      \n"   // 14 r2 = CTRL_A (CTRL_B at +8)
        "nop                     \n"   // 16
        "str   r1, [r0, #0]      \n"   // 17 slice enabled
        "ldr   r0, [r2, #0]      \n"   // 19 r0 = CTRL_A
        "movs  r1, #192          \n"   // 21
        "lsls  r1, r1, #2        \n"   // 22 r1 = OUTOVER mask 0x300
        "ands  r0, r1            \n"   // 23 (CTRL_A ^ NORMAL << 8) & mask
        "ldr   r3, [r3, #12]     \n"   // 24 r3 = CTRL_A XOR alias (B's at +8)
        "str   r0, [r3, #0]      \n"   // 26 pad A: OUTOVER normal (PWM)
        "ldr   r0, [r2, #8]      \n"   // 28 r0 = CTRL_B
        "ands  r0, r1            \n"   // 30
        "ldr   r2, 1f            \n"   // 31 r2 = &rf_carrier_hw
        "movs  r1, #1            \n"   // 33
        "nop                     \n"   // 34
        "str   r0, [r3, #8]      \n"   // 35 pad B: OUTOVER normal (PWM)
        "nop                     \n"   // 37
        "nop                     \n"   // 38
        "strb  r1, [r2, #16]     \n"   // 39 field_on = true
        "bx    lr                \n"   // 41 -> 43
        ".align 2                \n"
        "1: .word rf_carrier_hw  \n");
}

__attribute__((naked)) void __time_critical_func(rf_field_off)(void)  // BEH-RF-2
{
    // A stopped slice latches its output wherever it halted; forcing both
    // pads low gives a deterministic idle (zero differential). The PWM
    // disable is the first store (10 clk_sys after entry, inside one
    // carrier period at both ratios); pads low at 22 / 32 — identical for
    // every edge, so OOK pause widths are unaffected (engine error budget:
    // rf_engine.h).
    pico_default_asm_volatile(
        "ldr   r3, 1f            \n"   //  0 r3 = &rf_carrier_hw
        "ldmia r3!, {r0, r1, r2} \n"   //  2 slice CSR, CSR XOR, CTRL_A; r3 -> .ctrl_a_xor
        "ldr   r0, [r0, #0]      \n"   //  6 r0 = CSR
        "lsls  r0, r0, #31       \n"   //  8
        "lsrs  r0, r0, #31       \n"   //  9 r0 = (CSR ^ 0) & EN
        "str   r0, [r1, #0]      \n"   // 10 slice disabled
        "ldr   r0, [r2, #0]      \n"   // 12 r0 = CTRL_A
        "movs  r1, #128          \n"   // 14
        "lsls  r1, r1, #2        \n"   // 15 r1 = LOW << 8 = 0x200
        "eors  r0, r1            \n"   // 16
        "lsls  r0, r0, #22       \n"   // 17 & 0x300 (OUTOVER [9:8]) by shifts:
        "lsrs  r0, r0, #30       \n"   // 18   no spare register for the mask
        "lsls  r0, r0, #8        \n"   // 19
        "ldr   r3, [r3, #0]      \n"   // 20 r3 = CTRL_A XOR alias (B's at +8)
        "str   r0, [r3, #0]      \n"   // 22 pad A: OUTOVER low
        "ldr   r0, [r2, #8]      \n"   // 24 r0 = CTRL_B
        "eors  r0, r1            \n"   // 26
        "lsls  r0, r0, #22       \n"   // 27
        "lsrs  r0, r0, #30       \n"   // 28
        "lsls  r0, r0, #8        \n"   // 29
        "nop                     \n"   // 30
        "nop                     \n"   // 31
        "str   r0, [r3, #8]      \n"   // 32 pad B: OUTOVER low
        "ldr   r2, 1f            \n"   // 34 r2 = &rf_carrier_hw
        "movs  r1, #0            \n"   // 36
        "strb  r1, [r2, #16]     \n"   // 37 field_on = false
        "bx    lr                \n"   // 39 -> 41
        ".align 2                \n"
        "1: .word rf_carrier_hw  \n");
}

bool rf_field_is_on(void)
{
    return rf_carrier_hw.field_on;
}

/* Bound per metronome wait: the longest legal tick, RF_METRONOME_MAX_NFC/fc
 * rounded up to us (2621/fc = 194 us at ratio 25, 6553/fc = 484 us at
 * ratio 10), + 56 us margin for the 1 us timer granularity and the poll
 * (250 us at ratio 25, as before; 540 us at ratio 10). */
#define PAUSE_WAIT_MARGIN_US  56u
#define PAUSE_WAIT_TIMEOUT_US \
    ((RF_METRONOME_MAX_NFC * 1000u + RF_FC_KHZ - 1u) / RF_FC_KHZ + PAUSE_WAIT_MARGIN_US)
_Static_assert((uint64_t)PAUSE_WAIT_TIMEOUT_US * RF_FC_KHZ >= (uint64_t)RF_METRONOME_MAX_NFC * 1000u,
               "PAUSE_WAIT_TIMEOUT_US must cover the longest metronome tick");

bool __time_critical_func(rf_carrier_pause)(uint32_t ticks)
{
    if (ticks == 0) {
        return true;
    }
    // Start on a tick edge (this also consumes a stale wrap flag), so the
    // gap is exactly `ticks` metronome periods.
    if (!rf_metronome_wait_timeout(PAUSE_WAIT_TIMEOUT_US)) {
        return false;   // metronome not running: field left as it was
    }
    rf_field_off();
    bool ok = true;
    for (uint32_t i = 0; i < ticks && ok; i++) {
        ok = rf_metronome_wait_timeout(PAUSE_WAIT_TIMEOUT_US);
    }
    rf_field_on();   // never leave the field off on a timeout
    return ok;
}
