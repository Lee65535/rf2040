// SPDX-License-Identifier: MIT
/* Feed diagnostic commands to the app over the TinyUSB model.
 * Reuse the three-host fixture and its real dispatcher and stats providers. */
#define main app_e2e_main
#include "fwtest_app_e2e.c"
#undef main

#if RF2040_CARRIER_V1_0_0
#include "mock_v1_0_0_budget.h"
void rf_capture_polarity(bool high) { (void)high; }
bool rf_capture_idle(void) { return true; }
bool rf_leds_reader_hold(bool on) { (void)on; return true; }
#endif

int main(void)
{
    rf_core1_boot_args.sys_hz = RF_SYSCLK_KHZ_NOMINAL * 1000u;
    rf_core1_boot_args.peri_hz = 48000000u;
    rf_core1_boot_args.met_elapsed_us = 23601u;
    uboot(0u, false);
    char text[128];
    while (fgets(text, sizeof text, stdin)) {
        g_ctext_n = 0;
        cline(text);
        crun(100u);
        if (g_fail || g_field || g_ctext_n == 0u ||
            fwrite(g_ctext, 1, g_ctext_n, stdout) != g_ctext_n || fflush(stdout) != 0)
            return 1;
    }
    return ferror(stdin) || g_fail;
}
