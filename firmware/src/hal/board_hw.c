// SPDX-License-Identifier: MIT
/* Board identification at boot (docs/board-design.md §1): GP2 and GP7 with
 * the pull-up on both read low on the RP2040-Zero (both sit on Rev B shield
 * GND pads, Pico pins 18 / 13) and high on a Pico-layout board (both left
 * unconnected). Two independent pads: an open or cold GP2 joint on a Zero
 * reads GP2 high but GP7 still low, which rf_board_decide() reports as
 * inconsistent (MAJORITY, banner warning) and resolves to ZERO instead of
 * a clean Pico detection.
 *
 * Must run as the first statement of main(), before uart_diag_init() and
 * before any other GPIO, PWM, PIO or peripheral pin is configured: the
 * board decides which pins those are. GP2 and GP7 are read once here and
 * never driven, on either board. Once the board is known, its shared-net
 * inputs (Zero GP3 on UART_RX, rf_board_hiz_inputs) become Hi-Z, no pull.
 *
 * Clean-room: fresh implementation. */
#include "pico/stdlib.h"
#include "hardware/gpio.h"

#include "rf_board.h"
#include "rf_board_derive.h"

/* CMake cache RF2040_BOARD = AUTO | PICO | ZERO -> -1 | 0 | 1. */
#ifndef RF2040_BOARD_FORCED
#define RF2040_BOARD_FORCED (-1)
#endif
_Static_assert(RF2040_BOARD_FORCED == -1 || RF2040_BOARD_FORCED == (int)RF_BOARD_PICO ||
                   RF2040_BOARD_FORCED == (int)RF_BOARD_ZERO,
               "RF2040_BOARD_FORCED must be -1 (auto), 0 (Pico) or 1 (Zero)");

/* busy_wait_us_32 waits until >= n timer ticks have elapsed, i.e. at least
 * n - 1 us of real time: the extra margin keeps the contract minimums
 * (settle >= 100 us, samples >= 10 us apart) with the 1 us granularity. */
#define BOARD_ID_SETTLE_US   120u
#define BOARD_ID_SPACING_US   12u
_Static_assert(BOARD_ID_SETTLE_US >= 100u + 1u && BOARD_ID_SPACING_US >= 10u + 1u,
               "board-ID timing below the docs/board-design.md §1 minimums");

static void id_pin_input_pull_up(uint pin)
{
    // SIO input (gpio_init: OE off, output latch 0), pull-up on; every other
    // pad setting stays at its reset default.
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_IN);
    gpio_set_pulls(pin, true, false);
}

static void hiz_inputs(uint32_t mask)
{
    for (uint pin = 0; pin < NUM_BANK0_GPIOS; pin++) {
        if ((mask >> pin) & 1u) {
            // Pulls off first (the reset default is pull-down), then FUNCSEL
            // NULL: output enable off for good, input buffer on (pad IE),
            // no output / input overrides.
            gpio_disable_pulls(pin);
            gpio_set_function(pin, GPIO_FUNC_NULL);
        }
    }
}

void rf_board_init(void)
{
    const uint p2 = RF_BOARD_ID_PIN;
    const uint p7 = RF_BOARD_ID2_PIN;
    // 1. Both ID pins: SIO inputs with the pull-up on.
    id_pin_input_pull_up(p2);
    id_pin_input_pull_up(p7);

    // 2. Settle, then RF_BOARD_ID_SAMPLES spaced samples of each pin,
    //    interleaved (the timer runs from clk_ref, so this is valid at the
    //    boot clock).
    busy_wait_us_32(BOARD_ID_SETTLE_US);
    unsigned low2 = 0;
    unsigned low7 = 0;
    for (unsigned i = 0; i < RF_BOARD_ID_SAMPLES; i++) {
        if (i != 0u) {
            busy_wait_us_32(BOARD_ID_SPACING_US);
        }
        if (!gpio_get(p2)) {
            low2++;
        }
        if (!gpio_get(p7)) {
            low7++;
        }
    }

    // 3. Decide (forced build wins; the samples are still reported).
    rf_board_src_t src;
    const rf_board_id_t id = rf_board_decide(low2, low7, RF_BOARD_ID_SAMPLES,
                                             RF2040_BOARD_FORCED, &src);

    // 4. Leave both pins as inputs. Per pin, from what it MEASURED (not from
    //    the decided or forced board): unanimously low = tied to a GND pad ->
    //    pull off (it would only waste ~60 uA); anything else = unconnected
    //    or an open joint -> keep the pull-up so the input never floats. This
    //    is right on both boards, for forced builds (e.g. forced ZERO on a
    //    bare Pico) and with one open ID joint.
    if (low2 == RF_BOARD_ID_SAMPLES) {
        gpio_disable_pulls(p2);
    }
    if (low7 == RF_BOARD_ID_SAMPLES) {
        gpio_disable_pulls(p7);
    }

    // 5. Activate the board's RAM row.
    rf_board_id_low_samples = (uint8_t)low2;
    rf_board_id2_low_samples = (uint8_t)low7;
    rf_board_select(id, src);

    // 6. Boot-safe inputs (Zero: GP3, shared with UART_RX through the
    //    Pico pin 17 pad on B6/C2/C3): Hi-Z with no pull, so
    //    the reset pull-down neither loads the host's TX line nor fights the
    //    host-detect pull-up on the UART RX pin (GP9). Before
    //    uart_diag_init() and rf_host_detect_boot(). The pin keeps the reset
    //    pull-down only from reset to here (~0.2 ms after boot2). On 1.0.0
    //    only, capture later validates both straps and enables RD_POL.
    hiz_inputs(rf_board_hiz_inputs(&rf_board));
}
