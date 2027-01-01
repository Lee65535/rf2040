// SPDX-License-Identifier: MIT
/* Clean-room: fresh implementation against behaviors.md BEH-MET-1..2.
 * Reference data (slice-2 headless PWM, TOP 799/1599/399) is *observation*;
 * the RF_SYS_PER_FC*n - 1 formula replaces the magic constants (those were
 * 25*n - 1 at 339 MHz; 10*n - 1 at 135.6 MHz).
 *
 * The wrap flag is polled in the RAW interrupt register (PWM INTR).
 * PWM INTS is INTR & INTE | INTF: with INTE clear (we never route this
 * slice to the NVIC) INTS never sets, so polling it would hang forever. */
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/timer.h"

#include "rf2040_pins.h"
#include "rf_metronome.h"

#define MET_MASK (1u << RF_METRONOME_SLICE)

void rf_metronome_init(void)
{
    const uint slice = RF_METRONOME_SLICE;   // headless: no pin routed
    pwm_config cfg = pwm_get_default_config();
    pwm_config_set_clkdiv_int_frac(&cfg, 1u, 0u);   // divide-by-1 (BEH-MET-1)
    pwm_init(slice, &cfg, false);
    pwm_set_irq_enabled(slice, false);   // polled mode; NVIC never involved
    pwm_set_enabled(slice, false);
    pwm_hw->intr = MET_MASK;
}

bool __time_critical_func(rf_metronome_arm)(uint32_t n_fc)
{
    const uint slice = RF_METRONOME_SLICE;
    pwm_set_enabled(slice, false);
    if (n_fc < 1u || n_fc > RF_METRONOME_MAX_NFC) {
        pwm_hw->intr = MET_MASK;   // no stale wrap for a later bare wait
        return false;   // refuse, don't degrade (architecture.md principle 4)
    }
    pwm_set_clkdiv_int_frac(slice, 1u, 0u);
    pwm_set_wrap(slice, (uint16_t)((uint32_t)RF_SYS_PER_FC * n_fc - 1u));
    pwm_set_counter(slice, 0);
    pwm_hw->intr = MET_MASK;   // W1C any stale wrap
    pwm_set_enabled(slice, true);
    return true;
}

void __time_critical_func(rf_metronome_stop)(void)
{
    pwm_set_enabled(RF_METRONOME_SLICE, false);
    pwm_hw->intr = MET_MASK;
}

void __time_critical_func(rf_metronome_wait)(void)
{
    while (!(pwm_hw->intr & MET_MASK)) {
        tight_loop_contents();
    }
    pwm_hw->intr = MET_MASK;   // write-1-to-clear
}

bool __time_critical_func(rf_metronome_wait_timeout)(uint32_t timeout_us)
{
    const uint32_t t0 = timer_hw->timerawl;
    while (!(pwm_hw->intr & MET_MASK)) {
        if ((uint32_t)(timer_hw->timerawl - t0) > timeout_us) {
            return false;
        }
    }
    pwm_hw->intr = MET_MASK;
    return true;
}
