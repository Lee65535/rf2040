// SPDX-License-Identifier: MIT
#include "carrier/v1_0_0_diag.h"
static bool g_capture_fail;
bool rf_v1_0_0_noise(bool field, bool high, rf_v1_0_0_noise_t *out)
{
    (void)field;
    (void)high;
    *out = (rf_v1_0_0_noise_t){.us = 2000u, .frames = 2u, .samples = 500u};
    return !g_capture_fail;
}
rf_v1_0_0_rx_t rf_v1_0_0_last_rx(char proto)
{
    (void)proto;
    return (rf_v1_0_0_rx_t){.words = 36u, .size = 1u};
}
