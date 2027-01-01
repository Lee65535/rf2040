// SPDX-License-Identifier: MIT
/* Firmware tests without a tag radio can override individual hooks. */
#include "pn532_target.h"

__attribute__((weak)) rf_status_t pn532_tg_start(const iso14a_picc_cfg_t *cfg)
{
    (void)cfg;
    return RF_PARAM;
}
__attribute__((weak)) rf_status_t pn532_tg_listen(void) { return RF_PARAM; }
__attribute__((weak)) rf_status_t pn532_tg_send(const uint8_t *data, uint16_t n, bool crc,
                                              uint8_t last_bits)
{
    (void)crc;
    (void)last_bits;
    (void)data;
    (void)n;
    return RF_PARAM;
}
__attribute__((weak)) uint32_t pn532_tg_now_us(void) { return 0; }
__attribute__((weak)) void pn532_tg_stop(void) {}
