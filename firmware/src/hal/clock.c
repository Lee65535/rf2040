// SPDX-License-Identifier: MIT
/* Configure clk_sys for the selected carrier ratio. */
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"

#include "rf2040_pins.h"
#include "rf_clock.h"

/* Core voltage for the selected ratio (docs/clk-ratio-design.md §1):
 * 339 MHz needs the SDK maximum, 1.30 V; 135.6 MHz is ~2 % above the
 * RP2040's 133 MHz rating at the 1.10 V default, so it gets 1.15 V (the
 * voltage the SDK itself uses for its 200 MHz mode). */
#if RF_SYS_PER_FC == 25
#define RF_CLOCK_VREG VREG_VOLTAGE_1_30
#else
#define RF_CLOCK_VREG VREG_VOLTAGE_1_15
#endif
#define RF_CLOCK_VREG_SETTLE_MS 10u   /* BEH-CLK-3: >= 10 ms before the switch */

/* The boot2 QSPI divider CMake cloned into this image (check_boot2.py
 * verifies the binary) must be the one rf_ratio.h names for this ratio. */
#ifdef RF2040_FLASH_SPI_CLKDIV
_Static_assert(RF2040_FLASH_SPI_CLKDIV == RF_BOOT2_SPI_CLKDIV,
               "CMake RF2040_FLASH_SPI_CLKDIV disagrees with RF_BOOT2_SPI_CLKDIV");
#endif

bool rf_clock_init(void)
{
    // FR-CLK-2 / T1.3: an overridden target that the PLL CAN make must
    // still never come up (it is not 13.56 MHz x RF_SYS_PER_FC); refuse it
    // before touching the core voltage. An unachievable override takes the
    // SDK failure path below, as before.
    if (RF_SYSCLK_KHZ != RF_SYSCLK_KHZ_NOMINAL) {
        uint vco, pd1, pd2;
        if (check_sys_clock_khz(RF_SYSCLK_KHZ, &vco, &pd1, &pd2)) {
            return false;
        }
    }

    // BEH-CLK-3: core voltage for the ratio with >= 10 ms settle before the
    // PLL switch.
    vreg_set_voltage(RF_CLOCK_VREG);
    sleep_ms(RF_CLOCK_VREG_SETTLE_MS);

    // BEH-CLK-1: exact 13.56 MHz x RF_SYS_PER_FC from the same 1356 MHz VCO
    // (12 MHz x 113): postdiv 4x1 -> 339 MHz, 5x2 -> 135.6 MHz.
    // BEH-CLK-2: false => caller refuses to run; no silent fallback.
    if (!set_sys_clock_khz(RF_SYSCLK_KHZ, false)) {
        // Failure path: do not leave the core at elevated voltage.
        vreg_set_voltage(VREG_VOLTAGE_DEFAULT);
        return false;
    }
    // Belt and braces: the configured clk_sys must be exactly the nominal.
    return clock_get_hz(clk_sys) == RF_SYSCLK_KHZ_NOMINAL * 1000u;
}

uint32_t rf_sysclk_hz(void)
{
    return clock_get_hz(clk_sys);
}

uint32_t rf_sysclk_measured_khz(void)
{
    // Frequency counter, ~1 kHz resolution: sanity only, cannot prove
    // "exact" (BEH-CLK-1).
    return frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS);
}

// BEH-CLK-4: after set_sys_clock_khz the SDK keeps clk_peri on PLL_USB at
// 48 MHz (PICO_CLOCK_ADJUST_PERI_CLOCK_WITH_SYS_CLOCK=0, see
// hardware_clocks/clocks.c) at both ratios. RP2040 clk_peri has no divider,
// so the 125 MHz named in BEH-CLK-4 is not reachable; 48 MHz is stable and
// independent of sysclk. clk_usb, clk_ref and the 1 us timer are likewise
// ratio-independent.
uint32_t rf_periclk_hz(void)
{
    return clock_get_hz(clk_peri);
}
