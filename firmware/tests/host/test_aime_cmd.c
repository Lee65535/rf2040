// SPDX-License-Identifier: MIT
/* Byte stream -> command -> fake board backend -> exact reply bytes. No SDK or RF hardware. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "aime_cmd.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(1); \
} } while (0)
#define BYTES(...) (const uint8_t[]){ __VA_ARGS__ }, sizeof((const uint8_t[]){ __VA_ARGS__ })
#define EMPTY NULL, 0

/* Independent wire builder. A negative status builds the shorter request header. */
static int packet(uint8_t *wire, uint8_t cmd, int status, const uint8_t *pl, int len)
{
    const int header = status < 0 ? 5 : 6;
    const int n = header + len;
    uint8_t buf[256] = { (uint8_t)n, 0xE0, 0xD0, cmd, (uint8_t)status };
    CHECK(n < 256);
    buf[header - 1] = (uint8_t)len;
    if (len) memcpy(buf + header, pl, len);
    for (int i = 0; i < n; i++) buf[n] += buf[i];
    wire[0] = 0xE0;
    int k = 1;
    for (int i = 0; i <= n; i++) {
        if (buf[i] == 0xE0 || buf[i] == 0xD0) {
            wire[k++] = 0xD0;
            wire[k++] = (uint8_t)(buf[i] - 1);
        } else {
            wire[k++] = buf[i];
        }
    }
    return k;
}

static bool feed(aime_rx_t *r, const uint8_t *p, int n)
{
    for (int i = 0; i < n - 1; i++) CHECK(!aime_rx_byte(r, p[i]));
    return aime_rx_byte(r, p[n - 1]);
}

static void framing(void)
{
    aime_rx_t r;
    aime_rx_init(&r);
    CHECK(!feed(&r, BYTES(0x01, 0xD0, 0xE0, 4)) && !r.in_frame); /* short LEN */
    CHECK(!feed(&r, BYTES(0xE0, 5, 0, 1, 0x30, 1, 0x37)) && !r.in_frame); /* bad PLEN */
    CHECK(!feed(&r, BYTES(0xE0, 5, 0, 1, 0x30, 0, 0x37)) && !r.in_frame); /* bad SUM */
    CHECK(!feed(&r, BYTES(0xE0, 0xFF, 0xD0)) && r.in_frame && r.esc);
    aime_rx_seen(&r, 65530);
    CHECK(!aime_rx_expire(&r, 193) && aime_rx_expire(&r, 194) && !r.in_frame);
    CHECK(!aime_rx_expire(&r, 195));
    /* Independent reference vectors for the guide, including re-sync after a dangling escape. */
    CHECK(feed(&r, BYTES(0xE0, 8, 0xD0, 0xE0, 5, 0, 1, 0x30, 0, 0x36)));
    uint8_t out[514], expected[513], pl[250];
    const uint8_t fw[] = { 0xE0, 7, 0, 1, 0x30, 0, 1, 0x94, 0xCD };
    CHECK(aime_cmd_handle(NULL, &r, NULL, out, sizeof out) == sizeof fw);
    CHECK(!memcmp(out, fw, sizeof fw));
    CHECK(feed(&r, BYTES(0xE0, 5, 0, 2, 0x32, 0, 0x39)));
    const uint8_t hw[] = { 0xE0, 15, 0, 2, 0x32, 0, 9, '8','3','7','-','1','5','3','9','6', 0x23 };
    CHECK(aime_cmd_handle(NULL, &r, NULL, out, sizeof out) == sizeof hw);
    CHECK(!memcmp(out, hw, sizeof hw));

    for (int i = 0; i < 250; i++) pl[i] = i & 1 ? 0xD0 : 0xE0;
    for (int n = 0; n <= 250; n++) {
        int k = packet(expected, 0xE0, -1, pl, n);
        CHECK(feed(&r, expected, k) && !r.in_frame);
        CHECK(aime_addr(&r) == 0xE0 && aime_seq(&r) == 0xD0 && aime_cmd(&r) == 0xE0);
        CHECK(aime_plen(&r) == n && !memcmp(aime_payload(&r), pl, n));
        if (n == 250) break;
        k = packet(expected, 0xD0, 0xE0, pl, n);
        CHECK(aime_encode_resp(0xE0, 0xD0, 0xD0, 0xE0, pl, n, out, k) == k);
        CHECK(!memcmp(out, expected, k));
        out[k - 1] = 0xA5;
        CHECK(aime_encode_resp(0xE0, 0xD0, 0xD0, 0xE0, pl, n, out, k - 1) == -1);
        CHECK(out[k - 1] == 0xA5);
    }
    CHECK(aime_encode_resp(0, 0, 0, 0, pl, 250, out, sizeof out) == -1);
    CHECK(aime_encode_resp(0, 0, 0, 0, pl, -1, out, sizeof out) == -1);
    CHECK(aime_encode_resp(0, 0, 0, 0, EMPTY, out, 0) == -1);
}

static aime_cmd_t session;
static struct {
    int off, on, polls, activations, mifare, thru;
    rf_rd_proto_t proto;
    rf_status_t field_st, poll_st, activate_st, mifare_st, thru_st;
    uint8_t uid_len, poll[20], mf_req[18], block[16], tx[242], slot;
    uint16_t poll_len, mf_len, read_len, tx_len, answer_len;
    uint8_t answer[122];
} fake;
static const uint8_t uid[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 };

static rf_status_t field(void *ctx, rf_rd_proto_t proto, bool on)
{
    CHECK(!ctx);
    if (on) fake.on++; else fake.off++;
    if (fake.field_st == RF_OK) fake.proto = on ? proto : RF_RD_NONE;
    return fake.field_st;
}

static rf_status_t activate(void *ctx, bool wupa, uint8_t *u, uint8_t *n, uint8_t *atqa,
                            uint8_t *sak, uint8_t *ats, uint8_t *ats_len)
{
    CHECK(!ctx && wupa && !ats && ats_len && atqa && sak && fake.proto == RF_RD_14A);
    fake.activations++;
    *ats_len = 0;
    *n = fake.uid_len;
    memcpy(u, uid, *n);
    return fake.activate_st;
}

static rf_status_t poll_f(void *ctx, uint16_t sc, uint8_t rc, uint8_t tsn, uint8_t *out, uint16_t *n)
{
    CHECK(!ctx && sc == 0xFFFF && !rc && !tsn && fake.proto == RF_RD_FELICA212);
    fake.polls++;
    CHECK(*n >= fake.poll_len);
    *n = fake.poll_len;
    memcpy(out, fake.poll, *n);
    return fake.poll_st;
}

static rf_status_t mf1(void *ctx, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *len)
{
    CHECK(!ctx && fake.proto == RF_RD_14A && n <= sizeof fake.mf_req);
    fake.mifare++;
    fake.mf_len = n;
    memcpy(fake.mf_req, in, n);
    CHECK(*len >= 16);
    *len = in[0] == 0x30 ? fake.read_len : 0;
    memcpy(out, fake.block, *len);
    return fake.mifare_st;
}

static rf_status_t xfer(void *ctx, const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    CHECK(!ctx && j->proto == RF_RD_FELICA212 && fake.proto == j->proto);
    CHECK(j->flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && j->rx_max == sizeof fake.answer);
    CHECK(j->tx_len <= sizeof fake.tx && j->tx_len == j->tx[0]);
    fake.thru++;
    fake.slot = j->slot;
    fake.tx_len = j->tx_len;
    memcpy(fake.tx, j->tx, j->tx_len);
    memcpy(j->rx, fake.answer, sizeof fake.answer);  /* includes space for the CRC */
    o->rx_len = fake.answer_len;                    /* full length, may exceed capacity */
    return fake.thru_st;
}

static const pn532_be_t be = {
    .field = field, .a_activate = activate, .f_poll = poll_f, .mf1 = mf1, .xfer = xfer,
};

static void setup(void)
{
    aime_cmd_init(&session);
    memset(&fake, 0, sizeof fake);
    fake.poll_st = RF_NORESP;
    fake.uid_len = 4;
    fake.read_len = 16;
}

static void exchange(uint8_t cmd, const uint8_t *request, int n, uint8_t status,
                     const uint8_t *answer, int len)
{
    uint8_t wire[513], out[AIME_TX_MAX];
    aime_rx_t r;
    aime_rx_init(&r);
    CHECK(feed(&r, wire, packet(wire, cmd, -1, request, n)));
    int got = aime_cmd_handle(&session, &r, aime_is_local(cmd) ? NULL : &be, out, sizeof out);
    int want = packet(wire, cmd, status, answer, len);
    if (got != want || memcmp(out, wire, want)) {
        fprintf(stderr, "cmd %02X expected status %02X and %d payload bytes\n", cmd, status, len);
        exit(1);
    }
}

static void queries_and_poll(void)
{
    setup();
    exchange(0x30, EMPTY, 0, BYTES(0x94));
    exchange(0x32, EMPTY, 0, (const uint8_t *)"837-15396", 9);
    exchange(0x62, EMPTY, 0, EMPTY);
    exchange(0x81, BYTES(1, 2, 3), 0, EMPTY);
    exchange(0xF0, EMPTY, 0, EMPTY);
    exchange(0xF5, EMPTY, 0, EMPTY);
    exchange(0x7F, EMPTY, 2, EMPTY);
    exchange(0x42, EMPTY, 0, BYTES(0));
    CHECK(!fake.on && !fake.polls);
    aime_rx_t r;
    aime_rx_init(&r);
    uint8_t wire[513], out[AIME_TX_MAX];
    CHECK(feed(&r, wire, packet(wire, 0x40, -1, EMPTY)));
    int n = packet(wire, 0x40, 1, EMPTY);
    CHECK(aime_cmd_handle(&session, &r, NULL, out, sizeof out) == n && !memcmp(out, wire, n));
    CHECK(aime_busy(&r, out, sizeof out) == n && !memcmp(out, wire, n));
    CHECK(!session.radio_on);
    fake.field_st = RF_PARAM;
    exchange(0x40, EMPTY, 1, EMPTY);
    fake.field_st = RF_OK;
    exchange(0x40, BYTES(3), 0, EMPTY);
    CHECK(session.radio_on && fake.proto == RF_RD_FELICA212);
    fake.activate_st = RF_TIMEOUT;
    exchange(0x42, EMPTY, 0, BYTES(0));
    CHECK(fake.polls == 1 && fake.activations == 1);
    fake.activate_st = RF_OK;
    fake.uid_len = 7;
    exchange(0x42, EMPTY, 0, BYTES(1, 0x10, 7, 1, 2, 3, 4, 5, 6, 7));
    CHECK(fake.off == 1); /* timed-out SELECT may still have activated a card */
    exchange(0x44, uid, 4, 1, EMPTY);
    fake.uid_len = 10;
    exchange(0x42, EMPTY, 1, EMPTY);
    CHECK(fake.off == 2 && !session.uid_len);
    fake.poll_st = RF_CRCERR;
    exchange(0x42, EMPTY, 1, EMPTY);
    fake.poll_st = RF_OK;
    fake.poll_len = fake.poll[0] = 20;
    fake.poll[1] = 1;
    uint8_t ans[19] = { 1, 0x20, 16 };
    for (int i = 0; i < 16; i++) ans[3 + i] = fake.poll[2 + i] = (uint8_t)(0xD0 + i);
    exchange(0x42, EMPTY, 0, ans, sizeof ans);
    fake.poll_len = fake.poll[0] = 18;
    exchange(0x42, EMPTY, 0, ans, sizeof ans);
    fake.poll[0] = 19;
    exchange(0x42, EMPTY, 1, EMPTY);
    CHECK(fake.activations == 3);
    /* A failed switch from FeliCa to Type A invalidates the old field. */
    fake.field_st = RF_TIMEOUT;
    exchange(AIME_CMD_MIFARE_SELECT, uid, 4, 1, EMPTY);
    CHECK(!session.radio_on && session.proto == RF_RD_NONE && !session.uid_len);
    const int before = fake.on;
    fake.field_st = RF_OK;
    exchange(0x40, EMPTY, 0, EMPTY);
    CHECK(fake.on == before + 1 && session.radio_on && fake.proto == RF_RD_FELICA212);
    exchange(0x41, EMPTY, 0, EMPTY);
    CHECK(!session.radio_on && fake.proto == RF_RD_NONE);
}

static void field_recovery(void)
{
    setup();
    /* An unsuccessful initial RADIO_ON does not authorize future polls. */
    fake.field_st = RF_TIMEOUT;
    exchange(0x40, EMPTY, 1, EMPTY);
    fake.field_st = RF_OK;
    exchange(0x42, EMPTY, 0, BYTES(0));
    CHECK(fake.on == 1 && !fake.polls);

    /* FeliCa missed. A transient field-start failure while switching to
     * Type A must not turn every subsequent poll into a false empty result. */
    exchange(0x40, EMPTY, 0, EMPTY);
    fake.field_st = RF_TIMEOUT;
    exchange(0x42, EMPTY, 1, EMPTY);
    CHECK(fake.polls == 1 && !fake.activations && !session.radio_on);
    exchange(0x42, EMPTY, 1, EMPTY); /* still unavailable */
    CHECK(fake.polls == 1 && fake.on == 4);
    fake.field_st = RF_OK;
    exchange(0x42, EMPTY, 0, BYTES(1, 0x10, 4, 1, 2, 3, 4));
    CHECK(fake.polls == 2 && fake.activations == 1 && session.radio_on);

    /* A field loss in the exchange itself also invalidates the cached
     * profile. The next discovery must physically restart that profile. */
    fake.poll_st = RF_FIELD_OFF;
    exchange(0x42, EMPTY, 1, EMPTY);
    CHECK(!session.uid_len && !session.radio_on);
    int starts = fake.on;
    fake.poll_st = RF_NORESP;
    exchange(0x42, EMPTY, 0, BYTES(1, 0x10, 4, 1, 2, 3, 4));
    CHECK(fake.on == starts + 2);

    /* A disconnect, RF takeover or explicit off cancels any pending retry. */
    for (int i = 0; i < 3; ++i) {
        exchange(0x40, EMPTY, 0, EMPTY);
        fake.poll_st = RF_FIELD_OFF;
        exchange(0x42, EMPTY, 1, EMPTY);
        starts = fake.on;
        if (i == 0) aime_cmd_close(&session, &be);
        if (i == 1) aime_cmd_init(&session);
        if (i == 2) exchange(0x41, EMPTY, 0, EMPTY);
        exchange(0x42, EMPTY, 0, BYTES(0));
        exchange(0x43, uid, 4, 1, EMPTY);
        CHECK(fake.on == starts);
    }
}

static void activation_retry(void)
{
    static const rf_status_t failures[] = { RF_TIMEOUT, RF_NORESP, RF_FRAMEERR, RF_PARAM, RF_FIELD_OFF };
    for (unsigned i = 0; i < sizeof failures / sizeof failures[0]; ++i) {
        setup();
        exchange(0x40, EMPTY, 0, EMPTY);
        fake.activate_st = failures[i];
        exchange(0x43, uid, 4, 1, EMPTY);
        fake.activate_st = RF_OK;
        exchange(0x43, uid, 4, 0, EMPTY);
        CHECK(fake.off == (failures[i] != RF_PARAM && failures[i] != RF_FIELD_OFF));
        CHECK(fake.on == (failures[i] == RF_PARAM ? 2 : 3));
    }
}

static void mifare(void)
{
    setup();
    const uint8_t test_key[6] = { 0xE0, 1, 0xD0, 2, 3, 4 };
    uint8_t req[21] = { 1, 2, 3, 4, 1 };
    for (int i = 0; i < 16; i++) req[5 + i] = fake.block[i] = (uint8_t)(0xD0 + i);
    exchange(0x50, test_key, 5, 3, EMPTY);
    exchange(0x50, test_key, 6, 0, EMPTY); /* keys can precede RadioOn */
    exchange(0x43, uid, 4, 1, EMPTY);
    exchange(0x40, EMPTY, 0, EMPTY);
    exchange(0x42, EMPTY, 0, BYTES(1, 0x10, 4, 1, 2, 3, 4));
    exchange(0x43, uid, 3, 3, EMPTY);
    exchange(0x43, uid + 1, 4, 1, EMPTY);
    CHECK(fake.off == 1 && !session.uid_len);
    exchange(0x43, uid, 4, 0, EMPTY);
    CHECK(fake.off == 2); /* reset the physically active card after a mismatched UID */
    exchange(0x51, req, 4, 3, EMPTY);
    exchange(0x51, uid + 1, 5, 1, EMPTY);
    exchange(0x55, req, 5, 1, EMPTY); /* no key B */
    exchange(0x52, req, 5, 1, EMPTY);
    exchange(0x53, req, 20, 3, EMPTY);
    exchange(0x53, req, 21, 1, EMPTY);
    CHECK(fake.mifare == 0);
    exchange(0x51, req, 5, 0, EMPTY);
    CHECK(fake.mf_len == 12 && fake.mf_req[0] == 0x60 && fake.mf_req[1] == 1);
    CHECK(!memcmp(fake.mf_req + 2, test_key, 6) && !memcmp(fake.mf_req + 8, uid, 4));
    exchange(0x52, req, 5, 0, fake.block, 16);
    CHECK(fake.mf_len == 2 && fake.mf_req[0] == 0x30 && fake.mf_req[1] == 1);
    exchange(0x53, req, 21, 0, EMPTY);
    CHECK(fake.mf_len == 18 && fake.mf_req[0] == 0xA0 && !memcmp(fake.mf_req + 1, req + 4, 17));
    req[4] = 4;
    exchange(0x52, req, 5, 1, EMPTY); /* different sector */
    req[4] = 3;
    exchange(0x52, req, 5, 2, EMPTY);
    exchange(0x53, req, 21, 2, EMPTY);
    req[4] = 0;
    exchange(0x53, req, 21, 2, EMPTY);
    CHECK(fake.mifare == 3);
    req[4] = 128;
    exchange(0x54, test_key, 6, 0, EMPTY);
    exchange(0x55, req, 5, 0, EMPTY);
    CHECK(fake.mf_req[0] == 0x61 && fake.mf_req[1] == 128);
    req[4] = 143;
    exchange(0x52, req, 5, 2, EMPTY);
    req[4] = 142;
    exchange(0x52, req, 5, 0, fake.block, 16);
    fake.mifare_st = RF_NAK;
    exchange(0x53, req, 21, 1, EMPTY);
    CHECK(!session.authenticated);
    fake.mifare_st = RF_AUTHERR;
    exchange(0x55, req, 5, 1, EMPTY);
    fake.mifare_st = RF_OK;
    exchange(0x55, req, 5, 0, EMPTY);
    fake.read_len = 15;
    exchange(0x52, req, 5, 1, EMPTY);
    exchange(0x44, uid, 4, 0, EMPTY);
    CHECK(fake.mf_len == 1 && fake.mf_req[0] == 0x50 && !session.uid_len);
    exchange(0x44, uid, 4, 1, EMPTY);
    exchange(0x43, uid, 4, 0, EMPTY);
    exchange(0x51, req, 5, 0, EMPTY);
    fake.mifare_st = RF_FIELD_OFF;
    exchange(0x53, req, 21, 1, EMPTY);
    CHECK(!session.radio_on && !session.uid_len && !session.authenticated);
    const int attempts = fake.mifare;
    fake.mifare_st = RF_OK;
    exchange(0x53, req, 21, 1, EMPTY);
    exchange(0x51, req, 5, 1, EMPTY);
    CHECK(fake.mifare == attempts); /* must select again after field loss */
    exchange(0x43, uid, 4, 0, EMPTY);
    exchange(0x51, req, 5, 0, EMPTY);
    fake.activate_st = RF_TIMEOUT;
    exchange(0x42, EMPTY, 0, BYTES(0));
    CHECK(!session.authenticated && !session.uid_len);
    exchange(0x41, EMPTY, 0, EMPTY);
    CHECK(!session.radio_on && session.key_mask == 3);
    exchange(0x40, EMPTY, 0, EMPTY);
    int off = fake.off;
    aime_cmd_close(&session, &be);
    CHECK(fake.off == off + 1 && !session.radio_on && fake.proto == RF_RD_NONE);
    CHECK(!session.key_mask && !memcmp(session.keys, (uint8_t[12]){0}, 12));
    aime_cmd_close(&session, &be);
    CHECK(fake.off == off + 1); /* a stale close cannot switch off a new owner's field */
    exchange(0x50, test_key, 6, 0, EMPTY);
    aime_cmd_close(&session, NULL);
    CHECK(!session.key_mask);
}

static void felica(void)
{
    setup();
    uint8_t req[14] = { 0,0,0,0,0,0,0,0, 6,0,0xFF,0xFF,1,15 };
    exchange(0x71, req, 14, 1, EMPTY);
    exchange(0x40, EMPTY, 0, EMPTY);
    exchange(0x71, req, 9, 3, EMPTY);
    exchange(0x71, req, 13, 3, EMPTY);
    req[9] = 0xFF;
    exchange(0x71, req, 14, 2, EMPTY);
    CHECK(!fake.thru);
    req[9] = 0;
    fake.answer_len = fake.answer[0] = 20;
    fake.answer[1] = 1;
    exchange(0x71, req, 14, 0, fake.answer, 20);
    CHECK(fake.slot == 15 && fake.tx_len == 6 && !memcmp(fake.tx, req + 8, 6));
    uint8_t read[24] = { 0,0,0,0,0,0,0,0, 16,6,1,2,3,4,5,6,7,8,1,0x0B,0,1,0x80,0 };
    memset(fake.answer, 0xE0, sizeof fake.answer);
    fake.answer_len = fake.answer[0] = 120;
    exchange(0x71, read, sizeof read, 0, fake.answer, 120);
    CHECK(fake.slot == 0 && fake.tx_len == 16 && !memcmp(fake.tx, read + 8, 16));
    fake.answer_len = fake.answer[0] = 121;
    exchange(0x71, read, sizeof read, 1, EMPTY);
    fake.answer_len = 77;
    exchange(0x71, read, sizeof read, 1, EMPTY);
    fake.answer[0] = 77;
    fake.thru_st = RF_TIMEOUT;
    exchange(0x71, read, sizeof read, 1, EMPTY);
    fake.thru_st = RF_FIELD_OFF;
    exchange(0x71, read, sizeof read, 1, EMPTY);
    const int starts = fake.on, transfers = fake.thru;
    fake.thru_st = RF_OK;
    exchange(0x71, read, sizeof read, 1, EMPTY);
    CHECK(fake.on == starts && fake.thru == transfers);
    fake.answer_len = fake.answer[0] = 20;
    fake.answer[1] = 1;
    exchange(0x71, req, sizeof req, 0, fake.answer, 20);
    CHECK(fake.on == starts + 1 && fake.thru == transfers + 1);
}

int main(void)
{
    framing();
    queries_and_poll();
    field_recovery();
    activation_retry();
    mifare();
    felica();
    puts("Aime framing, commands and fake reader exchanges passed");
    return 0;
}
