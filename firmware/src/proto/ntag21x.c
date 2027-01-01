// SPDX-License-Identifier: MIT
/* NTAG213/215/216 personality (docs/m2a-design.md §6). See ntag21x.h. */
#include "ntag21x.h"

#include "iso14a.h"
#include "rf_types.h"

/* Command bytes */
#define CMD_GET_VERSION 0x60u
#define CMD_READ        0x30u
#define CMD_FAST_READ   0x3Au
#define CMD_WRITE       0xA2u
#define CMD_COMPAT_WRITE 0xA0u
#define CMD_READ_CNT    0x39u
#define CMD_READ_SIG    0x3Cu
#define CMD_PWD_AUTH    0x1Bu

#define NAK_ARG 0x0u
#define NAK_CRC 0x1u
#define ACK     0xAu

uint16_t ntag21x_npages(ntag21x_type_t type)
{
    switch (type) {
    case NTAG213: return 45u;
    case NTAG215: return 135u;
    case NTAG216: return 231u;
    default:      return 0u;
    }
}

uint16_t ntag21x_cfg_page(ntag21x_type_t type)
{
    switch (type) {
    case NTAG213: return 0x29u;
    case NTAG215: return 0x83u;
    case NTAG216: return 0xE3u;
    default:      return 0u;
    }
}

static void RF_RAMFUNC(clear_session)(ntag21x_t *t)
{
    t->authenticated = false;
    t->compat_pending = false;
    t->compat_page = 0;
}

bool ntag21x_init(ntag21x_t *t, ntag21x_type_t type, const uint8_t uid7[7])
{
    uint16_t n = ntag21x_npages(type);
    if (!t || !uid7 || n == 0 || uid7[0] == 0x88u || uid7[3] == 0x88u) return false;

    for (size_t i = 0; i < NTAG21X_MAX_PAGES; i++)
        for (size_t j = 0; j < 4; j++) t->pages[i][j] = 0;
    for (size_t i = 0; i < sizeof t->sig; i++) t->sig[i] = 0;
    t->nfc_counter = 0;
    t->type = type;
    t->npages = n;
    clear_session(t);

    t->pages[0][0] = uid7[0];
    t->pages[0][1] = uid7[1];
    t->pages[0][2] = uid7[2];
    t->pages[0][3] = (uint8_t)(0x88u ^ uid7[0] ^ uid7[1] ^ uid7[2]);
    for (size_t i = 0; i < 4; i++) t->pages[1][i] = uid7[3 + i];
    t->pages[2][0] = (uint8_t)(uid7[3] ^ uid7[4] ^ uid7[5] ^ uid7[6]);
    t->pages[2][1] = 0x48u;   /* internal */
    /* CC */
    t->pages[3][0] = 0xE1u;
    t->pages[3][1] = 0x10u;
    t->pages[3][2] = (type == NTAG213) ? 0x12u : (type == NTAG215) ? 0x3Eu : 0x6Du;
    /* empty NDEF TLV */
    t->pages[4][0] = 0x03u;
    t->pages[4][2] = 0xFEu;

    uint16_t c = ntag21x_cfg_page(type);
    t->pages[c - 1u][3] = 0xBDu;      /* dynamic lock page: byte 3 RFUI reads 0xBD */
    t->pages[c][0] = 0x04u;
    t->pages[c][3] = 0xFFu;           /* AUTH0: no protection */
    t->pages[c + 1u][1] = 0x05u;
    for (size_t i = 0; i < 4; i++) t->pages[c + 2u][i] = 0xFFu;   /* PWD */
    return true;
}

bool ntag21x_load(ntag21x_t *t, const uint8_t *image, size_t len)
{
    ntag21x_type_t type;
    if (!t || !image) return false;
    if (len == 45u * 4u)       type = NTAG213;
    else if (len == 135u * 4u) type = NTAG215;
    else if (len == 231u * 4u) type = NTAG216;
    else return false;

    if (image[3] != (uint8_t)(0x88u ^ image[0] ^ image[1] ^ image[2])) return false;
    if (image[8] != (uint8_t)(image[4] ^ image[5] ^ image[6] ^ image[7])) return false;
    if (image[0] == 0x88u || image[4] == 0x88u) return false;

    for (size_t i = 0; i < NTAG21X_MAX_PAGES; i++)
        for (size_t j = 0; j < 4; j++) t->pages[i][j] = 0;
    for (size_t i = 0; i < len; i++) t->pages[i >> 2][i & 3u] = image[i];
    for (size_t i = 0; i < sizeof t->sig; i++) t->sig[i] = 0;
    t->nfc_counter = 0;
    t->type = type;
    t->npages = ntag21x_npages(type);
    clear_session(t);
    return true;
}

void ntag21x_picc_cfg(const ntag21x_t *t, iso14a_picc_cfg_t *cfg)
{
    for (size_t i = 0; i < sizeof cfg->uid; i++) cfg->uid[i] = 0;
    cfg->uid[0] = t->pages[0][0];
    cfg->uid[1] = t->pages[0][1];
    cfg->uid[2] = t->pages[0][2];
    for (size_t i = 0; i < 4; i++) cfg->uid[3 + i] = t->pages[1][i];
    cfg->uid_len = 7;
    cfg->atqa[0] = 0x44u;
    cfg->atqa[1] = 0x00u;
    cfg->sak = 0x00u;
    cfg->ops = &ntag21x_ops;
    cfg->ctx = (void *)(uintptr_t)t;
}

/* ---- command handling ---- */

static void reply_nibble(uint8_t *tx, iso14a_pers_reply_t *r, uint8_t v, bool is_nak)
{
    tx[0] = v;
    r->len = 1;       /* tx[0] holds the 4 bit frame */
    r->crc = false;
    r->nibble = true;
    r->next = is_nak ? ISO14A_PERS_IDLE : ISO14A_PERS_STAY;
}

static void send_nak(uint8_t *tx, iso14a_pers_reply_t *r, uint8_t code)
{
    reply_nibble(tx, r, code, true);
}

static void send_ack(uint8_t *tx, iso14a_pers_reply_t *r)
{
    reply_nibble(tx, r, ACK, false);
}

static uint16_t cfg0(const ntag21x_t *t) { return ntag21x_cfg_page(t->type); }
static uint8_t  auth0(const ntag21x_t *t) { return t->pages[cfg0(t)][3]; }
static bool     prot(const ntag21x_t *t) { return (t->pages[cfg0(t) + 1u][0] & 0x80u) != 0; }

/* Page is covered by password protection (AUTH0 <= last page). */
static bool page_protected(const ntag21x_t *t, uint16_t page)
{
    uint8_t a = auth0(t);
    return a < t->npages && page >= a;
}

static bool read_allowed(const ntag21x_t *t, uint16_t page)
{
    return !(prot(t) && page_protected(t, page) && !t->authenticated);
}

static bool write_allowed(const ntag21x_t *t, uint16_t page)
{
    return !(page_protected(t, page) && !t->authenticated);
}

/* Copy one page as read on air: PWD and PACK read as zero. */
static void read_page(const ntag21x_t *t, uint16_t page, uint8_t *out)
{
    uint16_t c = cfg0(t);
    if (page == c + 2u || page == c + 3u) {
        out[0] = out[1] = out[2] = out[3] = 0;
    } else {
        for (size_t i = 0; i < 4; i++) out[i] = t->pages[page][i];
    }
}

/* Write per the datasheet semantics. Caller checked range (2..last). */
static void write_page(ntag21x_t *t, uint16_t page, const uint8_t *d)
{
    if (page == 2u) {                 /* only lock bytes 2,3, OR'ed */
        t->pages[2][2] |= d[2];
        t->pages[2][3] |= d[3];
    } else if (page == 3u) {          /* OTP: OR'ed */
        for (size_t i = 0; i < 4; i++) t->pages[3][i] |= d[i];
    } else {
        for (size_t i = 0; i < 4; i++) t->pages[page][i] = d[i];
    }
}

static void data_reply(iso14a_pers_reply_t *r, size_t n)
{
    r->len = n;
    r->crc = true;
    r->nibble = false;
    r->next = ISO14A_PERS_STAY;
}

static void on_frame(void *ctx, const uint8_t *rx, size_t len, bool parity_ok,
                     uint8_t *tx, size_t tx_max, iso14a_pers_reply_t *r)
{
    ntag21x_t *t = (ntag21x_t *)ctx;
    bool was_compat = t->compat_pending;
    uint16_t last = (uint16_t)(t->npages - 1u);
    uint8_t cmd;

    t->compat_pending = false;   /* any frame ends a pending COMPAT_WRITE */

    if (!parity_ok || len < 3u || !iso14a_check_crc(rx, len)) {
        send_nak(tx, r, NAK_CRC);
        return;
    }
    len -= 2u;                    /* strip CRC */

    if (was_compat && len == 16u) {
        write_page(t, t->compat_page, rx);
        send_ack(tx, r);
        return;
    }

    cmd = rx[0];
    switch (cmd) {
    case CMD_GET_VERSION: {
        static const uint8_t ver[8] = {0x00, 0x04, 0x04, 0x02, 0x01, 0x00, 0, 0x03};
        if (len != 1u || tx_max < 8u) { send_nak(tx, r, NAK_ARG); return; }
        for (size_t i = 0; i < 8; i++) tx[i] = ver[i];
        tx[6] = (t->type == NTAG213) ? 0x0Fu : (t->type == NTAG215) ? 0x11u : 0x13u;
        data_reply(r, 8);
        return;
    }
    case CMD_READ: {
        uint16_t a;
        if (len != 2u || rx[1] > last || tx_max < 16u) { send_nak(tx, r, NAK_ARG); return; }
        a = rx[1];
        for (size_t i = 0; i < 4; i++) {
            uint16_t p = (uint16_t)(a + i);
            if (p > last) p = (uint16_t)(p - t->npages);
            if (!read_allowed(t, p)) { send_nak(tx, r, NAK_ARG); return; }
            read_page(t, p, tx + 4u * i);
        }
        data_reply(r, 16);
        return;
    }
    case CMD_FAST_READ: {
        uint16_t s, e, n;
        if (len != 3u) { send_nak(tx, r, NAK_ARG); return; }
        s = rx[1];
        e = rx[2];
        if (s > e || e > last) { send_nak(tx, r, NAK_ARG); return; }
        n = (uint16_t)(e - s + 1u);
        if (n > 16u || (size_t)n * 4u > tx_max) { send_nak(tx, r, NAK_ARG); return; }
        for (uint16_t i = 0; i < n; i++) {
            if (!read_allowed(t, (uint16_t)(s + i))) { send_nak(tx, r, NAK_ARG); return; }
        }
        for (uint16_t i = 0; i < n; i++) read_page(t, (uint16_t)(s + i), tx + 4u * i);
        data_reply(r, (size_t)n * 4u);
        return;
    }
    case CMD_WRITE: {
        uint16_t a;
        if (len != 6u) { send_nak(tx, r, NAK_ARG); return; }
        a = rx[1];
        if (a < 2u || a > last || !write_allowed(t, a)) { send_nak(tx, r, NAK_ARG); return; }
        write_page(t, a, rx + 2);
        send_ack(tx, r);
        return;
    }
    case CMD_COMPAT_WRITE: {
        uint16_t a;
        if (len != 2u) { send_nak(tx, r, NAK_ARG); return; }
        a = rx[1];
        if (a < 2u || a > last || !write_allowed(t, a)) { send_nak(tx, r, NAK_ARG); return; }
        t->compat_pending = true;
        t->compat_page = (uint8_t)a;
        send_ack(tx, r);
        return;
    }
    case CMD_READ_CNT: {
        bool en = (t->pages[cfg0(t) + 1u][0] & 0x10u) != 0;
        bool pw = (t->pages[cfg0(t) + 1u][0] & 0x08u) != 0;
        uint32_t c = en ? t->nfc_counter : 0u;
        if (len != 2u || rx[1] != 0x02u || tx_max < 3u || (en && pw && !t->authenticated)) {
            send_nak(tx, r, NAK_ARG);
            return;
        }
        tx[0] = (uint8_t)c;
        tx[1] = (uint8_t)(c >> 8);
        tx[2] = (uint8_t)(c >> 16);
        data_reply(r, 3);
        return;
    }
    case CMD_READ_SIG:
        if (len != 2u || rx[1] != 0x00u || tx_max < 32u) { send_nak(tx, r, NAK_ARG); return; }
        for (size_t i = 0; i < 32; i++) tx[i] = t->sig[i];
        data_reply(r, 32);
        return;
    case CMD_PWD_AUTH: {
        uint16_t c = (uint16_t)(cfg0(t) + 2u);
        uint8_t diff = 0;
        if (len != 5u || tx_max < 2u) { send_nak(tx, r, NAK_ARG); return; }
        for (size_t i = 0; i < 4; i++) diff |= (uint8_t)(rx[1 + i] ^ t->pages[c][i]);
        if (diff != 0) { send_nak(tx, r, NAK_ARG); return; }
        t->authenticated = true;
        tx[0] = t->pages[c + 1u][0];
        tx[1] = t->pages[c + 1u][1];
        data_reply(r, 2);
        return;
    }
    default:
        r->len = 0;
        r->crc = false;
        r->nibble = false;
        r->next = ISO14A_PERS_IDLE;
        return;
    }
}

static void RF_RAMFUNC(on_select)(void *ctx)   { clear_session((ntag21x_t *)ctx); }
static void RF_RAMFUNC(on_deselect)(void *ctx) { clear_session((ntag21x_t *)ctx); }

const iso14a_pers_ops_t ntag21x_ops = {
    .on_frame = on_frame,
    .on_select = on_select,
    .on_deselect = on_deselect,
};
