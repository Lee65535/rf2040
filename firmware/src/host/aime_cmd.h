// SPDX-License-Identifier: MIT
/* USB CDC Aime reader frames and synchronous command processor. See docs/aime-cmd.md. */
#ifndef RF2040_AIME_CMD_H
#define RF2040_AIME_CMD_H

#include <stdbool.h>
#include <stdint.h>
#include "pn532_cmd.h"

#define AIME_SYNC              0xE0u
#define AIME_ESC               0xD0u
#define AIME_RX_GAP_MS         200u
#define AIME_FRAME_MAX         256u /* one-byte LEN plus checksum */
#define AIME_RESP_PAYLOAD_MAX  249
#define AIME_RESP_WIRE_MAX(n)  (1 + 2 * ((n) + 7))
#define AIME_THRU_RESP_MAX     120
#define AIME_TX_MAX            AIME_RESP_WIRE_MAX(AIME_THRU_RESP_MAX)

#define AIME_STATUS_OK         0x00u
#define AIME_STATUS_CARD_ERR   0x01u
#define AIME_STATUS_NOT_ACCEPT 0x02u
#define AIME_STATUS_INVALID    0x03u

#define AIME_CMD_FW_VERSION    0x30u
#define AIME_CMD_HW_VERSION    0x32u
#define AIME_CMD_RADIO_ON      0x40u
#define AIME_CMD_RADIO_OFF     0x41u
#define AIME_CMD_POLL          0x42u
#define AIME_CMD_MIFARE_SELECT 0x43u
#define AIME_CMD_MIFARE_DESEL  0x44u
#define AIME_CMD_SET_KEY_A     0x50u
#define AIME_CMD_AUTH_A        0x51u
#define AIME_CMD_MIFARE_READ   0x52u
#define AIME_CMD_MIFARE_WRITE  0x53u
#define AIME_CMD_SET_KEY_B     0x54u
#define AIME_CMD_AUTH_B        0x55u
#define AIME_CMD_RESET         0x62u
#define AIME_CMD_FELICA_THRU   0x71u
#define AIME_CMD_LED_SET       0x81u
#define AIME_CMD_LED_INFO      0xF0u
#define AIME_CMD_LED_VERSION   0xF5u

typedef struct {
    uint8_t buf[AIME_FRAME_MAX];    /* LEN, address, sequence, command, PLEN, payload, sum */
    uint16_t have, at;
    bool in_frame, esc;
} aime_rx_t;

void aime_rx_init(aime_rx_t *rx);
/* True only for a complete, valid request. The accessors then refer to that frame. */
bool aime_rx_byte(aime_rx_t *rx, uint8_t b);
static inline void aime_rx_seen(aime_rx_t *rx, uint16_t now_ms) { rx->at = now_ms; }
/* Call only after draining pending input, so local scheduling delays do not drop frames. */
bool aime_rx_expire(aime_rx_t *rx, uint16_t now_ms);
static inline uint8_t aime_addr(const aime_rx_t *rx) { return rx->buf[1]; }
static inline uint8_t aime_seq(const aime_rx_t *rx) { return rx->buf[2]; }
static inline uint8_t aime_cmd(const aime_rx_t *rx) { return rx->buf[3]; }
static inline uint8_t aime_plen(const aime_rx_t *rx) { return rx->buf[4]; }
static inline const uint8_t *aime_payload(const aime_rx_t *rx) { return rx->buf + 5; }

typedef struct {
    uint8_t keys[2][6], key_mask;
    uint8_t uid[4], uid_len, sector;
    bool radio_requested;  /* successful RADIO_ON until RADIO_OFF, close or takeover */
    bool radio_on, active_a, authenticated;
    rf_rd_proto_t proto;
} aime_cmd_t;

/* Reset the entire reader session including both volatile key slots. */
void aime_cmd_init(aime_cmd_t *s);
/* On CDC close, turn off this session's field through the backend before clearing the slots. */
void aime_cmd_close(aime_cmd_t *s, const pn532_be_t *be);
bool aime_is_local(uint8_t cmd);
/* Return wire bytes or -1 on insufficient space. Supply AIME_TX_MAX bytes for handle.
 * A NULL backend allows local commands only. The board's backend uses a NULL context. */
int aime_encode_resp(uint8_t addr, uint8_t seq, uint8_t cmd, uint8_t status,
                     const uint8_t *payload, int plen, uint8_t *out, int out_cap);
int aime_busy(const aime_rx_t *rx, uint8_t *out, int out_cap);
int aime_cmd_handle(aime_cmd_t *s, const aime_rx_t *rx, const pn532_be_t *be,
                    uint8_t *out, int out_cap);

#endif /* RF2040_AIME_CMD_H */
