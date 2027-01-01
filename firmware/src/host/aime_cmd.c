// SPDX-License-Identifier: MIT
/* Aime USB reader. Wire format and compatibility replies follow FeLeeCa aime_proto / aime_cmd. */
#include "aime_cmd.h"

#include <string.h>
#include "mf1_card.h"
#include "mf1_reader.h"

void aime_rx_init(aime_rx_t *rx)
{
    memset(rx, 0, sizeof *rx);
}

bool aime_rx_expire(aime_rx_t *rx, uint16_t now_ms)
{
    if (!rx->in_frame || (uint16_t)(now_ms - rx->at) < AIME_RX_GAP_MS) return false;
    aime_rx_init(rx);
    return true;
}

bool aime_rx_byte(aime_rx_t *rx, uint8_t b)
{
    if (b == AIME_SYNC) {               /* even in the middle of an escape */
        rx->have = 0;
        rx->esc = false;
        rx->in_frame = true;
        return false;
    }
    if (!rx->in_frame) return false;
    if (rx->esc) {
        b++;
        rx->esc = false;
    } else if (b == AIME_ESC) {
        rx->esc = true;
        return false;
    }
    /* LEN is a byte and counts itself. The last possible write is SUM at index 255. */
    rx->buf[rx->have++] = b;
    const unsigned len = rx->buf[0];
    if (len >= 5u && rx->have <= len) return false;
    rx->in_frame = false;
    if (len < 5u || aime_plen(rx) != len - 5u) return false;
    uint8_t sum = 0;
    for (unsigned i = 0; i < len; i++) sum += rx->buf[i];
    return sum == b;
}

int aime_encode_resp(uint8_t addr, uint8_t seq, uint8_t cmd, uint8_t status,
                     const uint8_t *payload, int plen, uint8_t *out, int out_cap)
{
    if (plen < 0 || plen > AIME_RESP_PAYLOAD_MAX || (plen && !payload) || out_cap < 1 || !out)
        return -1;
    const uint8_t hdr[] = { (uint8_t)(plen + 6), addr, seq, cmd, status, (uint8_t)plen };
    uint8_t sum = 0;
    out[0] = AIME_SYNC;
    int n = 1;
    for (int i = 0; i <= hdr[0]; i++) {
        uint8_t b = i == hdr[0] ? sum : i < 6 ? hdr[i] : payload[i - 6];
        sum += b;
        if (b == AIME_SYNC || b == AIME_ESC) {
            if (n >= out_cap) return -1;
            out[n++] = AIME_ESC;
            b--;
        }
        if (n >= out_cap) return -1;
        out[n++] = b;
    }
    return n;
}

int aime_busy(const aime_rx_t *rx, uint8_t *out, int out_cap)
{
    return aime_encode_resp(aime_addr(rx), aime_seq(rx), aime_cmd(rx), AIME_STATUS_CARD_ERR,
                            NULL, 0, out, out_cap);
}

void aime_cmd_init(aime_cmd_t *s)
{
    memset(s, 0, sizeof *s);
}

bool aime_is_local(uint8_t cmd)
{
    return !(cmd >= AIME_CMD_RADIO_ON && cmd <= AIME_CMD_MIFARE_DESEL) &&
           !(cmd >= AIME_CMD_SET_KEY_A && cmd <= AIME_CMD_AUTH_B) && cmd != AIME_CMD_FELICA_THRU;
}

static void forget_card(aime_cmd_t *s)
{
    s->uid_len = 0;
    s->authenticated = false;
}

/* A failed profile switch may drop the carrier without ending the host session.
 * Keep RADIO_ON intent for the next discovery, never the old card selection. */
static void field_down(aime_cmd_t *s)
{
    forget_card(s);
    s->active_a = false;
    s->radio_on = false;
    s->proto = RF_RD_NONE;
}

/* Give each backend callback a stable caller name in tools/stack_depth_app.cfg. */
#if defined(RF_FIRMWARE) && defined(__GNUC__) && !defined(__clang__)
#define AIME_RF_CALL __attribute__((noinline, noclone))
#else
#define AIME_RF_CALL
#endif

/* The field callback sets the receive threshold for the protocol. A selected Type A card, possibly in
 * encrypted mode, needs a fresh activation before another selection or poll. The backend
 * observes the minimum field-off time on the next field-on. */
static AIME_RF_CALL bool aime_field(aime_cmd_t *s, const pn532_be_t *be, rf_rd_proto_t proto)
{
    if (!be->field) return false;
    if (proto == RF_RD_NONE || s->active_a) {
        forget_card(s);
        if (be->field(NULL, s->proto, false) != RF_OK) return false;
        field_down(s);
    }
    if (s->proto == proto) return true;
    if (be->field(NULL, proto, true) != RF_OK) {
        field_down(s);
        return false;
    }
    s->proto = proto;
    s->radio_on = true;
    return true;
}

void aime_cmd_close(aime_cmd_t *s, const pn532_be_t *be)
{
    if (s->radio_on && be) (void)aime_field(s, be, RF_RD_NONE);
    aime_cmd_init(s);
}

static AIME_RF_CALL rf_status_t aime_activate(aime_cmd_t *s, const pn532_be_t *be, uint8_t *uid)
{
    uint8_t atqa[2], sak, ats_len, n = 0;
    if (!be->a_activate || !aime_field(s, be, RF_RD_14A)) return RF_PARAM;
    /* Even without RATS the board backend writes *ats_len. uid has room for ten bytes. */
    rf_status_t st = be->a_activate(NULL, true, uid, &n, atqa, &sak, NULL, &ats_len);
    /* A lost anticollision or SELECT reply can leave the card READY or ACTIVE
     * even on a timeout. Only setup failures are known not to have reached RF. */
    if (st == RF_FIELD_OFF) field_down(s);
    s->active_a = st != RF_PARAM && st != RF_FIELD_OFF;
    if (st != RF_OK) return st;
    if (n != 4 && n != 7) return RF_FRAMEERR;
    s->uid_len = n;
    if (n == 4) memcpy(s->uid, uid, 4);
    return RF_OK;
}

static AIME_RF_CALL uint8_t aime_poll(aime_cmd_t *s, const pn532_be_t *be, uint8_t *p, int *len)
{
    p[0] = 0;
    if (s->radio_requested) {
        if (!be->f_poll || !aime_field(s, be, RF_RD_FELICA212)) return AIME_STATUS_CARD_ERR;
        /* Store LEN and response code in the space later used for technology and ID length. */
        uint16_t n = 20;
        rf_status_t st = be->f_poll(NULL, 0xFFFFu, 0, 0, p + 1, &n);
        if (st == RF_FIELD_OFF) field_down(s);
        if (st == RF_OK) {
            if ((n != 18 && n != 20) || p[1] != n || p[2] != 1) return AIME_STATUS_CARD_ERR;
            p[0] = 1;
            p[1] = 0x20;
            p[2] = 16;
        } else if (st == RF_NORESP || st == RF_TIMEOUT) {
            st = aime_activate(s, be, p + 3);
            if (st == RF_OK) {
                p[0] = 1;
                p[1] = 0x10;
                p[2] = s->uid_len;
            } else if (st != RF_NORESP && st != RF_TIMEOUT) {
                return AIME_STATUS_CARD_ERR;
            }
        } else {
            return AIME_STATUS_CARD_ERR;
        }
    }
    *len = p[0] ? 3 + p[2] : 1;
    return AIME_STATUS_OK;
}

static AIME_RF_CALL uint8_t aime_mifare(aime_cmd_t *s, const pn532_be_t *be, const aime_rx_t *rx,
                                      uint8_t *p, int *len)
{
    const uint8_t cmd = aime_cmd(rx);
    const uint8_t *pl = aime_payload(rx);
    const bool halt = cmd == AIME_CMD_MIFARE_DESEL;
    const bool write = cmd == AIME_CMD_MIFARE_WRITE;
    const bool auth = cmd == AIME_CMD_AUTH_A || cmd == AIME_CMD_AUTH_B;
    if (aime_plen(rx) != (halt ? 4 : write ? 21 : 5)) return AIME_STATUS_INVALID;
    if (!be->mf1 || s->uid_len != 4 || memcmp(pl, s->uid, 4)) return AIME_STATUS_CARD_ERR;

    uint8_t req[18];
    uint16_t n, got = 16;
    if (halt) {
        req[0] = MF1_CMD_HALT;
        n = 1;
        forget_card(s);
    } else if (auth) {
        const unsigned key = cmd == AIME_CMD_AUTH_B ? MF1_KEY_B : MF1_KEY_A;
        s->authenticated = false;
        if (!(s->key_mask & (1u << key))) return AIME_STATUS_CARD_ERR;
        req[0] = key == MF1_KEY_B ? MF1_CMD_AUTH_B : MF1_CMD_AUTH_A;
        req[1] = pl[4];
        memcpy(req + 2, s->keys[key], 6);
        memcpy(req + 8, pl, 4);
        n = 12;
    } else {
        if (mf1_is_trailer(pl[4]) || (write && pl[4] == 0)) return AIME_STATUS_NOT_ACCEPT;
        if (!s->authenticated || mf1_block_sector(pl[4]) != s->sector) return AIME_STATUS_CARD_ERR;
        req[0] = write ? MF1_CMD_WRITE : MF1_CMD_READ;
        req[1] = pl[4];
        if (write) memcpy(req + 2, pl + 5, 16);
        n = write ? 18 : 2;
    }
    const rf_status_t st = be->mf1(NULL, req, n, p, &got);
    if (st == RF_FIELD_OFF) field_down(s);
    if (st != RF_OK || (cmd == AIME_CMD_MIFARE_READ && got != 16)) {
        s->authenticated = false;
        return AIME_STATUS_CARD_ERR;
    }
    if (auth) {
        s->authenticated = true;
        s->sector = (uint8_t)mf1_block_sector(pl[4]);
    }
    if (halt) s->active_a = false;
    if (cmd == AIME_CMD_MIFARE_READ) *len = 16;
    return AIME_STATUS_OK;
}

static AIME_RF_CALL uint8_t aime_thru(aime_cmd_t *s, const pn532_be_t *be, const aime_rx_t *rx,
                                     uint8_t *p, int *len)
{
    const uint8_t *pl = aime_payload(rx);
    if (aime_plen(rx) < 10 || pl[8] != aime_plen(rx) - 8) return AIME_STATUS_INVALID;
    const uint8_t *tx = pl + 8;    /* the outer IDm is host metadata */
    switch (tx[1]) {
    case 0x00:                    /* Polling */
        if (tx[0] != 6) return AIME_STATUS_INVALID;
        break;
    case 0x02: case 0x04:         /* Request Service, Request Response */
    case 0x06: case 0x08:         /* Read / Write Without Encryption */
    case 0x0A: case 0x0C:         /* Search Service Code, Request System Code */
        if (tx[0] < 10) return AIME_STATUS_INVALID;
        break;
    default:
        return AIME_STATUS_NOT_ACCEPT;
    }
    /* Only FeliCa Polling may restart a dropped field. A data exchange
     * must never be retried automatically against a newly powered card. */
    if (!(tx[1] == 0 ? s->radio_requested : s->radio_on) ||
        !be->xfer || !aime_field(s, be, RF_RD_FELICA212))
        return AIME_STATUS_CARD_ERR;
    const rf_xfer_job_t job = {
        .proto = RF_RD_FELICA212, .flags = RF_XF_TX_CRC | RF_XF_RX_CRC,
        .slot = tx[1] == 0 ? tx[5] : 0, .tx = tx, .tx_len = tx[0],
        .rx = p, .rx_max = AIME_THRU_RESP_MAX + 2, /* space for CRC, excluded from rx_len */
    };
    rf_xfer_out_t result = {0};
    const rf_status_t st = be->xfer(NULL, &job, &result);
    if (st == RF_FIELD_OFF) field_down(s);
    if (st != RF_OK || result.rx_len < 2 ||
        result.rx_len > AIME_THRU_RESP_MAX || p[0] != result.rx_len) return AIME_STATUS_CARD_ERR;
    *len = result.rx_len;
    return AIME_STATUS_OK;
}

int aime_cmd_handle(aime_cmd_t *s, const aime_rx_t *rx, const pn532_be_t *be,
                    uint8_t *out, int out_cap)
{
    const uint8_t cmd = aime_cmd(rx);
    const uint8_t *pl = aime_payload(rx);
    if ((!be || !s) && !aime_is_local(cmd)) return aime_busy(rx, out, out_cap);
    uint8_t p[AIME_THRU_RESP_MAX + 2], status = AIME_STATUS_OK;
    int len = 0;
    switch (cmd) {
    case AIME_CMD_FW_VERSION:
        p[0] = 0x94;
        len = 1;
        break;
    case AIME_CMD_HW_VERSION:
        memcpy(p, "837-15396", 9);
        len = 9;
        break;
    case AIME_CMD_RADIO_ON:
        if (!s->radio_on && !aime_field(s, be, RF_RD_FELICA212)) status = AIME_STATUS_CARD_ERR;
        else s->radio_requested = true;
        break;
    case AIME_CMD_RADIO_OFF:
        if (s->radio_on && !aime_field(s, be, RF_RD_NONE)) status = AIME_STATUS_CARD_ERR;
        else s->radio_requested = false;
        break;
    case AIME_CMD_POLL:
        status = aime_poll(s, be, p, &len);
        break;
    case AIME_CMD_MIFARE_SELECT:
        if (aime_plen(rx) != 4) {
            status = AIME_STATUS_INVALID;
        } else if (!s->radio_requested || aime_activate(s, be, p) != RF_OK ||
                   s->uid_len != 4 || memcmp(s->uid, pl, 4)) {
            forget_card(s);
            status = AIME_STATUS_CARD_ERR;
        }
        break;
    case AIME_CMD_SET_KEY_A:
    case AIME_CMD_SET_KEY_B:
        if (aime_plen(rx) != 6) {
            status = AIME_STATUS_INVALID;
        } else {
            const unsigned key = cmd == AIME_CMD_SET_KEY_A ? MF1_KEY_A : MF1_KEY_B;
            memcpy(s->keys[key], pl, 6);
            s->key_mask |= (uint8_t)(1u << key);
        }
        break;
    case AIME_CMD_MIFARE_DESEL:
    case AIME_CMD_AUTH_A:
    case AIME_CMD_AUTH_B:
    case AIME_CMD_MIFARE_READ:
    case AIME_CMD_MIFARE_WRITE:
        status = aime_mifare(s, be, rx, p, &len);
        break;
    case AIME_CMD_FELICA_THRU:
        status = aime_thru(s, be, rx, p, &len);
        break;
    case AIME_CMD_RESET:
    case AIME_CMD_LED_SET:
    case AIME_CMD_LED_INFO:
    case AIME_CMD_LED_VERSION:
        break;  /* FeLeeCa compatibility acknowledgements, no hardware action */
    default:
        status = AIME_STATUS_NOT_ACCEPT;
        break;
    }
    return aime_encode_resp(aime_addr(rx), aime_seq(rx), cmd, status, p, len, out, out_cap);
}
