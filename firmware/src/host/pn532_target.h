// SPDX-License-Identifier: MIT
/* PN532 target, passive Type A at 106 or FeliCa at 212/424 kbit/s. Core 0 owns the single radio
 * and this state, including between loans of the host command instance. */
#ifndef PN532_TARGET_H
#define PN532_TARGET_H

#include "pn532_cmd.h"
#include "iso14a_picc.h"

static inline bool pn532_is_target_cmd(uint8_t cmd)
{
    return cmd >= PN532_CMD_TG_FIRST && cmd <= PN532_CMD_TG_LAST && !(cmd & 1u);
}

bool pn532_target_init_valid(const pn532_t *pn, const uint8_t *in, uint16_t n);
uint16_t pn532_target_exec(pn532_t *pn, const uint8_t *in, uint16_t n, uint8_t *out, uint32_t *attempt);
void pn532_target_stop(void);
bool pn532_target_running(void);
void pn532_target_step(void);

/* FeliCa packets include LEN and exclude CRC. cmd has passed framing and
 * CRC checks. resp has room for 255 bytes. Zero means no immediate reply. */
bool pn532_target_felica_enabled(void);
bool pn532_target_a_enabled(void);
bool pn532_target_selected(void);
uint8_t pn532_target_felica_frame_at(const uint8_t *cmd, uint8_t *resp, bool fast);
static inline uint8_t pn532_target_felica_frame(const uint8_t *cmd, uint8_t *resp)
{
    return pn532_target_felica_frame_at(cmd, resp, false);
}

/* Platform hooks. start takes a copy of cfg. listen runs up to one
 * bounded slice, reports late replies as errors. crc and last_bits apply to NFC-A. */
rf_status_t pn532_tg_start(const iso14a_picc_cfg_t *cfg);
rf_status_t pn532_tg_listen(void);
rf_status_t pn532_tg_send(const uint8_t *data, uint16_t n, bool crc, uint8_t last_bits);
uint32_t pn532_tg_now_us(void);
void pn532_tg_stop(void);

#endif
