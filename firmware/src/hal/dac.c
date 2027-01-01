// SPDX-License-Identifier: MIT
/* Clean-room: fresh implementation against behaviors.md BEH-RF-5. */
#include "pico/stdlib.h"
#include "hardware/pwm.h"

#include "rf2040_pins.h"
#include "rf_board.h"
#include "rf_dac.h"

/* Pin, slice and channel per board (rf_board.dac / dac_slice / dac_chan:
 * Pico slice 5 A, RP2040-Zero slice 7 A), cached at rf_dac_init(). */
static uint s_slice;
static uint s_chan;
static bool s_ready;   /* before init, s_slice 0 is not the DAC slice */

void rf_dac_init(void)
{
    s_slice = rf_board.dac_slice;
    s_chan = rf_board.dac_chan;
    gpio_set_function(rf_board.dac, GPIO_FUNC_PWM);

    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_int_frac(&cfg, 1u, 0u);
    pwm_init(s_slice, &cfg, false);
    // BEH-RF-5: clk_sys / (RF_DAC_TOP + 1): TOP 8191 -> 41.4 kHz at ratio
    // 25, TOP 4095 -> 33.1 kHz at ratio 10 (config/rf2040_pins.h).
    pwm_set_wrap(s_slice, RF_DAC_TOP);
    pwm_set_chan_level(s_slice, s_chan, RF_DAC_DEFAULT);
    pwm_set_enabled(s_slice, true);
    s_ready = true;
}

void rf_threshold_set(uint16_t duty)
{
    // RF_DAC_TOP+1 (= level above wrap) is a valid 100 % duty.
    if (duty > RF_DAC_TOP + 1u) {
        duty = RF_DAC_TOP + 1u;
    }
    if (s_ready) {
        pwm_set_chan_level(s_slice, s_chan, duty);
    }
}

void rf_threshold_set_mv(uint16_t mv)
{
    if (mv > 3300u) {
        mv = 3300u;   // clamp before scaling: no uint16 wrap
    }
    rf_threshold_set((uint16_t)(((uint32_t)mv * (RF_DAC_TOP + 1u)) / 3300u));
}
