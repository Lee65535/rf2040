// SPDX-License-Identifier: MIT
/* A PCD on one side of the actual 14A PICC, a PN532 host on the other.
 * Exercise the tag callback with framed parity and CRC, including delayed
 * host responses, immediate RF replies and command continuations. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pn532_target.h"
#include "pn532_isodep.h"
#include "pn532_glue.h"

static pn532_t p;
static const pn532_be_t be;
static iso14a_picc_t picc;
static uint32_t now, attempt;
static rf_status_t tx_status, listen_status;
static uint8_t resp[PN532_BODY_MAX], tx[255];
static unsigned tx_n;
static bool tx_crc;
static uint8_t tx_last;

rf_status_t pn532_tg_start(const iso14a_picc_cfg_t *cfg)
{
    if (!pn532_target_a_enabled()) return pn532_target_felica_enabled() ? RF_OK : RF_PARAM;
    assert(cfg->uid_len == 4 && cfg->uid[0] == 8 && cfg->uid[3] == 3 && cfg->atqa[0] == 4);
    return iso14a_picc_init(&picc, cfg) ? RF_OK : RF_PARAM;
}

uint32_t pn532_tg_now_us(void) { return now; }
rf_status_t pn532_tg_listen(void) { return listen_status; }
void pn532_tg_stop(void) { iso14a_picc_reset(&picc); }

rf_status_t pn532_tg_send(const uint8_t *b, uint16_t n, bool crc, uint8_t last_bits)
{
    tx_crc = crc;
    tx_last = last_bits;
    assert(n && n <= sizeof tx);
    tx_n = n;
    memcpy(tx, b, n);
    return tx_status;
}

static unsigned host(const uint8_t *cmd, unsigned n)
{
    unsigned len = pn532_exec(&p, &be, NULL, cmd, n, resp, &attempt);
    if (len != PN532_EXEC_AGAIN) {
        assert(!len || (len >= 3 && resp[0] == 0xD5 && resp[1] == cmd[1] + 1));
        attempt = 0;
    }
    return len;
}

#define HOST(...) host((const uint8_t[]){0xD4, __VA_ARGS__}, sizeof((uint8_t[]){0xD4, __VA_ARGS__}))
#define EQ(b,n,...) ((n) == sizeof((uint8_t[]){__VA_ARGS__}) && !memcmp(b,(uint8_t[]){__VA_ARGS__},n))
#define TX(...) assert(EQ(tx,tx_n,__VA_ARGS__))
#define AIR(...) air((const uint8_t[]){__VA_ARGS__}, sizeof((uint8_t[]){__VA_ARGS__}))

static void air(const uint8_t *b, unsigned n)
{
    uint8_t data[ISO14A_PICC_MAX_BYTES], bits[(ISO14A_PICC_RESP_MAX_BITS+7u)/8u];
    assert(n + 2 <= sizeof data);
    memcpy(data, b, n);
    iso14a_append_crc(data, n);
    size_t count = iso14a_frame_bits(data, (n+2)*8, true, bits, sizeof bits * 8);
    iso14a_picc_resp_t r;
    iso14a_picc_rx(&picc, bits, count, RF_OK, &r);
    tx_n = 0;
    if (!r.nbits) return;
    assert(!(r.nbits % 9));
    size_t size;
    assert(iso14a_unframe_split(r.bits, r.nbits, 0, data, sizeof data, &size, NULL) == RF_OK);
    const unsigned bytes = size / 8;
    assert(iso14a_check_crc(data, bytes));
    tx_n = bytes - 2;
    memcpy(tx, data, tx_n);
}

static uint8_t init[43] = {0xD4, 0x8C, 1, 4, 0, 1, 2, 3, 0x60,
                           [27] = 0x23, [37] = 2, 0x46, 0x66, 2, 0xAA, 0xBB};

static void select_a(void)
{
    assert(pn532_target_running() && p.target_mode);
    iso14a_picc_resp_t r;
    iso14a_picc_rx(&picc, (uint8_t[]){0x26}, 7, RF_OK, &r);
    assert(r.nbits == 18 && picc.state == ISO14A_PICC_READY);
    AIR(0x93,0x70,8,1,2,3,8);
    TX(0x60);
    assert(picc.state == ISO14A_PICC_ACTIVE);
}

static void start(uint8_t mode)
{
    pn532_init(&p);
    init[2] = mode;
    p.params |= PN532_PAR_PICC;
    assert(host(init, sizeof init) == PN532_EXEC_AGAIN);
    select_a();
}

static void activation_retry(void)
{
    start(1);
    const rf_status_t errors[] = { RF_TIMEOUT, RF_OVERFLOW, RF_OK };
    for (unsigned i = 0; i < 3; i++) {
        AIR(0x30,0x04);
        listen_status = errors[i];
        if (i == 2) iso14a_picc_reset(&picc);
        assert(host(init,sizeof init) == PN532_EXEC_AGAIN);
        listen_status = RF_OK;
        select_a();
    }
    AIR(0x30,0x08);
    assert(host(init,sizeof init) == 5 && EQ(resp,5,0xD5,0x8D,0,0x30,8));
    pn532_target_stop();
    start(1);
    pn532_target_stop();
    assert(!pn532_exec_finish(&p,init,sizeof init,resp) && !p.target_mode && p.last_err == PN532_ST_TIMEOUT);
    attempt = 0;
}

static void raw(void)
{
    assert(HOST(0x8A) == 4 && !resp[2] && !resp[3]);
    assert(HOST(0x86) == 3 && resp[2] == 0x29);
    assert(host(init, sizeof init - 1) == 0);
    init[2] = 7;
    assert(!host(init, sizeof init));
    init[2] = 5;
    assert(!host(init, sizeof init));  /* PICC bit not enabled */
    start(1);
    AIR(0x30,0x04);
    assert(!tx_n && host(init, sizeof init) == 5 && EQ(resp,5,0xD5,0x8D,0,0x30,4));
    assert(HOST(0x8A) == 4 && resp[2] == 1);
    assert(HOST(0x86) == 3 && resp[2] == 0x25);
    assert(HOST(0x90,0x90,0) == 3 && !resp[2]);
    assert(tx_crc && !tx_last);
    TX(0x90,0);
    assert(HOST(0x88) == PN532_EXEC_AGAIN);
    AIR(0xCA,0xFE);
    assert(HOST(0x88) == 5 && EQ(resp,5,0xD5,0x89,0,0xCA,0xFE));
    tx_status = RF_TIMEOUT;
    assert(HOST(0x90,5) == 3 && resp[2] == 1 && !pn532_target_running());
    assert(!p.target_mode && p.last_err == PN532_ST_TIMEOUT);
    tx_status = RF_OK;
}

static void raw_manual(void)
{
    pn532_init(&p);
    init[2] = 1;
    p.ciu[PN532_CIU_TXMODE] = p.ciu[PN532_CIU_RXMODE] = 0;
    p.ciu[PN532_CIU_CONTROL] = 0x17;
    assert(host(init,sizeof init) == PN532_EXEC_AGAIN);
    picc.state = ISO14A_PICC_ACTIVE;
    AIR(0x30,0x04);
    assert(host(init,sizeof init) == 7 && !resp[2] && iso14a_check_crc(resp+3,4));
    assert(p.ciu[PN532_CIU_CONTROL] == 0x10);
    p.ciu[PN532_CIU_BITFRAMING] = 3;
    assert(HOST(0x90,0xA) == 3 && resp[2] == 0x10);
    p.ciu[PN532_CIU_BITFRAMING] = 4;
    assert(HOST(0x90,0xA,0) == 3 && resp[2] == 0x10);
    assert(HOST(0x90,0xA) == 3 && !resp[2] && tx_last == 4 && !tx_crc);
    TX(0xA);
    uint8_t bits[2];
    iso14a_picc_resp_t r;
    size_t n = iso14a_frame_bits((uint8_t[]){0xA5},8,true,bits,16);
    iso14a_picc_rx(&picc,bits,n,RF_OK,&r);
    assert(HOST(0x88) == 4 && !resp[2] && resp[3] == 0xA5);
    p.ciu[PN532_CIU_BITFRAMING] = 0;
    p.ciu[PN532_CIU_RXMODE] = 0x92;
    assert(HOST(0x90,1,2) == 3 && resp[2] == 0x10);
    p.ciu[PN532_CIU_RXMODE] = 0x80;
    assert(HOST(0x90,1,2) == 3 && !resp[2] && !tx_crc && !tx_last);
    TX(1,2);
    AIR(0x30,5);
    assert(HOST(0x88) == 5 && EQ(resp+3,2,0x30,5));
    assert(HOST(0x88) == PN532_EXEC_AGAIN);  /* ignore this command, receive another */
    AIR(0x30,6);
    assert(HOST(0x88) == 5 && EQ(resp+3,2,0x30,6));
}

/* firmware/docs/pn532-target.md: run the exact APDU and parameter set. */
static void example(void)
{
    const uint8_t cmd[39] = {0xD4,0x8C,5,4,0,1,2,3,0x20};
    pn532_init(&p);
    assert(pn532_local_exec(&p,NULL,NULL,(uint8_t[]){0xD4,0x12,0x34},3,resp) == 2);
    assert(host(cmd,sizeof cmd) == PN532_EXEC_AGAIN);
    iso14a_picc_resp_t r;
    iso14a_picc_rx(&picc, (uint8_t[]){0x26}, 7, RF_OK, &r);
    AIR(0x93,0x70,8,1,2,3,8);
    TX(0x20);
    AIR(0xE0,0x50);
    TX(4,0x65,0x90,2);
    assert(host(cmd,sizeof cmd) == 5 && EQ(resp,5,0xD5,0x8D,8,0xE0,0x50));
    assert(HOST(0x8A) == 4 && EQ(resp,4,0xD5,0x8B,0x81,0));
    AIR(0xB2);
    TX(0xA3);
    assert(HOST(0x86) == PN532_EXEC_AGAIN);
    AIR(2,0,0xA4,4,0,5,0xF0,0x12,0x34,0x56,0x78);
    TX(0xF2,2);
    assert(HOST(0x86) == 13 && EQ(resp,13,0xD5,0x87,0,0,0xA4,4,0,5,0xF0,0x12,0x34,0x56,0x78));
    assert(HOST(0x8E,0x90,0) == PN532_EXEC_AGAIN);
    AIR(0xF2,2);
    assert(HOST(0x8E,0x90,0) == 3 && EQ(resp,3,0xD5,0x8F,0));
    TX(2,0x90,0);
    AIR(0xB3);
    TX(0xA2);  /* presence probe */
    AIR(0xB2);
    TX(2,0x90,0);
    iso14a_picc_reset(&picc);
    pn532_target_step();
    assert(!pn532_target_running() && HOST(0x8A) == 4 && resp[2] == 0x80);
}

/* Run two independent PN532 instances against one another. The first
 * command fragment never reaches the PICC, then its ACK is lost. */
static uint8_t request[153] = {0xD4,0x40,1}, response[142] = {0xD4,0x8E};
static rf_status_t loopback(void *ctx, const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    static const uint8_t expected[] = {0x12,0xB2,0x12,0xB2,0x13,2,0xF2,0xA3,0xA2};
    const unsigned step = (*(unsigned *)ctx)++;
    assert(step < sizeof expected && j->tx[0] == expected[step]);
    if (!step) return RF_TIMEOUT;
    air(j->tx,j->tx_len);
    if (step == 1) TX(0xA3);
    if (step == 2) { TX(0xA2); return RF_TIMEOUT; }
    if (step == 3) TX(0xA2);
    if (step == 6) {
        assert(!tx_n && HOST(0x86) == sizeof request && !resp[2]);
        assert(!memcmp(resp+3,request+3,sizeof request-3));
        assert(host(response,sizeof response) == PN532_EXEC_AGAIN);
    }
    assert(tx_n && tx_n <= j->rx_max);
    memcpy(j->rx,tx,tx_n);
    o->rx_len = tx_n;
    o->rx_last_bits = 0;
    return RF_OK;
}

static void two_boards(void)
{
    start(5);
    AIR(0xE0,0x50);
    pn532_t reader;
    pn532_init(&reader);
    reader.field_on = true;
    reader.tg_active = 1u;
    reader.tg_proto = reader.field_proto = RF_RD_14A;
    reader.tg_iso_dep = pn532_iso_ats(&reader,tx,tx_n);
    assert(reader.tg_iso_dep && host(init,sizeof init) == 5);
    for (unsigned i=3; i<sizeof request; ++i) request[i] = i;
    for (unsigned i=2; i<sizeof response; ++i) response[i] = 255-i;
    unsigned step = 0;
    uint32_t tries = 0;
    uint8_t out[PN532_BODY_MAX];
    const pn532_be_t reader_be = { .xfer = loopback };
    assert(pn532_exec(&reader,&reader_be,&step,request,sizeof request,out,&tries) == sizeof response+1);
    assert(step == 9 && !out[2] && !memcmp(out+3,response+2,sizeof response-2));
    assert(host(response,sizeof response) == 3 && !resp[2]);
}

static void rats_limits(void)
{
    start(1);
    AIR(0xE0,0x0F);
    assert(!tx_n && picc.state == ISO14A_PICC_IDLE);
    assert(host(init,sizeof init) == PN532_EXEC_AGAIN);
    select_a();
    AIR(0xE0);
    assert(!tx_n && picc.state == ISO14A_PICC_IDLE);
    pn532_target_stop();
    attempt = 0;

    uint8_t longer[53] = {0};
    memcpy(longer, init, sizeof init);
    longer[2] = 5;
    longer[40] = 12;
    assert(host(longer,sizeof longer) == PN532_EXEC_AGAIN);
    select_a();
    AIR(0xE0,0);
    assert(tx_n == 14 && tx[0] == 14); /* FSD 16 includes CRC_A */
    assert(host(longer,sizeof longer) == 5);
    AIR(2,0x88);
    TX(0xF2,2);
    assert(HOST(0x86) == 4);
    AIR(0xF2,1); /* ISO 14443-4 Fig. 22: must echo the requested WTXM */
    assert(HOST(0x8E,0x90,0) == PN532_EXEC_AGAIN);
    AIR(0xF2,2);
    assert(HOST(0x8E,0x90,0) == 3 && !resp[2]);
}

static void iso(void)
{
    start(5);
    AIR(0xE0,0);
    TX(6,0x65,0x90,2,0xAA,0xBB);
    /* An APDU can arrive before the TgInitAsTarget reply reaches the host. */
    /* ISO 14443-4 Fig. 23, including a lost acknowledgment. */
    AIR(0x12,0,0xA4);
    TX(0xA2);
    AIR(0xB2);
    TX(0xA2);
    AIR(0x12,0,0xA4);
    TX(0xA2);
    AIR(0x13,0x04);
    TX(0xA3);
    AIR(0x02,0x00);
    TX(0xF2,2);
    assert(host(init,sizeof init) == 5 && EQ(resp,5,0xD5,0x8D,8,0xE0,0));
    assert(HOST(0x86) == 7 && EQ(resp,7,0xD5,0x87,0,0,0xA4,0x04,0));
    assert(HOST(0x94,0) == 0 && HOST(0x92) == 0);
    uint8_t answer[32] = {0xD4,0x8E};
    for (unsigned i = 2; i < sizeof answer; i++) answer[i] = i;
    assert(host(answer,sizeof answer) == PN532_EXEC_AGAIN);   /* WTX outstanding */
    AIR(0xF2,2);
    assert(host(answer,sizeof answer) == PN532_EXEC_AGAIN);
    assert(tx_n == 14 && tx[0] == 0x12 && tx[13] == 14);
    AIR(0xB2);   /* retransmit */
    assert(tx_n == 14 && tx[0] == 0x12 && tx[13] == 14);
    AIR(0xA3);
    assert(tx_n == 14 && tx[0] == 0x13 && tx[13] == 27);
    AIR(0xA2);
    TX(0x02,28,29,30,31);
    assert(host(answer,sizeof answer) == 3 && !resp[2]);
    AIR(3,0xF1);
    TX(0xF2,2);
    AIR(0xB3);
    TX(0xF2,2);  /* never replay the previous APDU */
    AIR(0xF2,2);
    now += 30000;
    pn532_target_step();
    TX(0xF2,2);
    AIR(0xF2,2);
    assert(HOST(0x86) == 4 && resp[3] == 0xF1);
    assert(HOST(0x8E,0x90,0) == 3 && !resp[2]);
    TX(3,0x90,0);
    AIR(0xC2);
    TX(0xC2);
    assert(HOST(0x86) == 3 && resp[2] == 0x29);
    assert(HOST(0x8A) == 4 && resp[2] == 0x82 && !pn532_target_running());

    start(5);
    AIR(0xE0,0xC1);
    assert(host(init,sizeof init) == 5);
    iso14a_picc_resp_t bad;
    const uint8_t truncated[] = {3,0};
    iso14a_picc_rx(&picc, truncated, 10, RF_OK, &bad);
    assert(!bad.nbits && picc.state == ISO14A_PICC_ACTIVE);
    iso14a_picc_rx(&picc, truncated, 8, RF_PARITYERR, &bad);
    assert(!bad.nbits && picc.state == ISO14A_PICC_ACTIVE);
    AIR(0xBA,1);
    TX(0xAB,1);
    AIR(0x0A,1,2);
    TX(0xFA,1,2);
    now += 160000;
    pn532_target_step();
    assert(HOST(0x86) == 3 && resp[2] == 1 && !pn532_target_running());
}

static void dep(void)
{
    const uint8_t atr[] = {0xF0,17,0xD4,0, 1,2,3,4,5,6,7,8,9,10, 0,0,0,0};
    start(3);
    air(atr,sizeof atr);
    assert(tx_n == 21 && tx[1] == 20 && tx[3] == 1 && tx[4] == 0x23 && tx[20] == 0x66);
    assert(host(init,sizeof init) == 19 && resp[2] == 4 && resp[3] == 0xD4);
    AIR(0xF0,5,0xD4,6,0x10,0xDE);
    TX(0xF0,5,0xD5,7,0x90,2);
    AIR(0xF0,5,0xD4,6,0x90,2);
    assert(HOST(0x86) == 4 && resp[2] == 0x40 && resp[3] == 0xDE);
    TX(0xF0,4,0xD5,7,0x40);
    AIR(0xF0,4,0xD4,6,0x50);
    TX(0xF0,4,0xD5,7,0x40);
    AIR(0xF0,5,0xD4,6,0x10,0xDE);
    TX(0xF0,4,0xD5,7,0x40);
    AIR(0xF0,5,0xD4,6,1,0xAD);
    AIR(0xF0,4,0xD4,6,0x51);
    TX(0xF0,5,0xD5,7,0x90,2);
    AIR(0xF0,5,0xD4,6,0x90,2);
    assert(HOST(0x86) == 4 && !resp[2] && resp[3] == 0xAD);
    assert(HOST(0x94,0xBE) == PN532_EXEC_AGAIN);
    TX(0xF0,5,0xD5,7,0x11,0xBE);
    AIR(0xF0,4,0xD4,6,0x41);
    assert(HOST(0x94,0xBE) == 3 && !resp[2]);
    now += 110000;  /* keep the first WT window open after the MetaData ACK */
    pn532_target_step();
    TX(0xF0,5,0xD5,7,0x90,2);
    AIR(0xF0,5,0xD4,6,0x90,2);
    assert(HOST(0x8E,0xEF) == 3 && !resp[2]);
    TX(0xF0,5,0xD5,7,2,0xEF);
    /* LRt=0: CMD1, CMD2, PFB and 61 data bytes, plus F0, LEN and CRC_A. */
    uint8_t full[66] = {0xF0,65,0xD4,6,3,[65]=0x87};
    air(full,sizeof full);
    TX(0xF0,5,0xD5,7,0x90,2);
    AIR(0xF0,5,0xD4,6,0x90,2);
    assert(HOST(0x86) == 64 && resp[63] == 0x87);
    uint8_t answer[63] = {0xD4,0x8E,[62]=0xAB};
    assert(host(answer,sizeof answer) == 3 && !resp[2]);
    assert(tx_n == 66 && tx[1] == 65 && tx[65] == 0xAB);
    AIR(0xF0,3,0xD4,10);
    TX(0xF0,3,0xD5,11);
    assert(HOST(0x86) == 3 && resp[2] == 0x29);

    p.params = 0;
    assert(host(init,sizeof init) == PN532_EXEC_AGAIN);
    picc.state = ISO14A_PICC_ACTIVE;
    air(atr,sizeof atr);
    assert(!tx_n && host(init,sizeof init) == 19);
    assert(HOST(0x92,0x11) == 3 && !resp[2]);
    assert(tx_n == 20 && tx[19] == 0x11 && tx[1] == 19);
    assert(HOST(0x92) == 3 && resp[2] == 0x25);
}

/* Same parameters as the FeliCa example in docs/pn532-target.md. */
static const uint8_t init_f[39] = {
    0xD4, 0x8C, 1, 0,0,0,0,0,0, 1,2,3,4,5,6,7,8, 0,1,2,3,4,5,6,7, 0x12,0xFC
};

#define F_RX(...) pn532_target_felica_frame_at((uint8_t[]){__VA_ARGS__}, rf, fast)
static void tunnel_overflow(void)
{
    uint8_t scratch[PN532_BODY_MAX], out[RM_DATA_MAX];
    const uint8_t get[] = {0xD4,0x86};
    rf_pn532_job_t job = { .pn = &p, .in = get, .n = sizeof get, .out = out, .out_max = sizeof out };
    const unsigned sizes[] = {253,254,262};
    for (unsigned i = 0; i < 3; i++) {
        start(5);
        AIR(0xE0,0x50);
        assert(host(init,sizeof init) == 5);
        job.attempt = 0;
        assert(pn532_job_step(&job,&be,NULL,scratch) == PN532_EXEC_AGAIN);
        unsigned left = sizes[i];
        uint8_t block[62] = {0x12};
        while (left > 61) {
            air(block,sizeof block);
            block[0] ^= 1;
            left -= 61;
        }
        block[0] &= ~0x10u;
        air(block,1 + left);
        TX(0xF2,2);
        const unsigned n = pn532_job_step(&job,&be,NULL,scratch);
        if (!i) {
            assert(n == sizeof out && !out[2] && p.target_mode && pn532_target_running());
            pn532_target_stop();
        } else {
            assert(EQ(out,n,0xD5,0x87,0x0E));
            assert(!p.target_mode && !pn532_target_running() && p.last_err == PN532_ST_BUF_OVERFLOW);
            assert(HOST(0x86) == 3 && resp[2] == 0x29);
        }
    }

    /* Raw NFC-F can also exceed the tunnel bound in either receive command. */
    uint8_t rf[255], packet[255] = {255,6,1,2,3,4,5,6,7,8};
    const uint8_t raw[] = {0xD4,0x88};
    const bool fast = false;
    for (unsigned first = 0; first < 2; ++first) {
        pn532_init(&p);
        job.in = init_f;
        job.n = sizeof init_f;
        job.attempt = 0;
        assert(pn532_job_step(&job,&be,NULL,scratch) == PN532_EXEC_AGAIN);
        assert(F_RX(6,0,0xFF,0xFF,0,0) == 18);
        if (!first) {
            assert(!F_RX(10,12,1,2,3,4,5,6,7,8));
            assert(pn532_job_step(&job,&be,NULL,scratch) == 13);
            job.in = raw;
            job.n = sizeof raw;
            job.attempt = 0;
            assert(pn532_job_step(&job,&be,NULL,scratch) == PN532_EXEC_AGAIN);
        }
        assert(!pn532_target_felica_frame(packet, rf));
        const unsigned n = pn532_job_step(&job,&be,NULL,scratch);
        if (first) assert(!n);
        else assert(EQ(out,n,0xD5,0x89,0x0E));
        assert(!p.target_mode && !pn532_target_running());
    }
}

static void dual_poll(bool fast)
{
    uint8_t both[39], rf[255];
    memcpy(both,init_f,sizeof both);
    memcpy(both+3,init+3,6);
    pn532_init(&p);
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN);
    assert(pn532_target_a_enabled() && pn532_target_felica_enabled());
    now = UINT32_MAX - 10000u;
    assert(F_RX(6,0,0xFF,0xFF,0,15) == 18);
    now += 22000u; /* reader waited for all 16 slots, across timer wrap */
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN && pn532_target_selected());
    assert(!F_RX(10,12,8,7,6,5,4,3,2,1)); /* another IDm was chosen */
    now += 10000u;
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN && !pn532_target_selected());
    assert(!F_RX(10,12,1,2,3,4,5,6,7,8)); /* need another Polling first */
    select_a();
    AIR(0x30,4);
    assert(host(both,sizeof both) == 5 && EQ(resp,5,0xD5,0x8D,0,0x30,4));
    pn532_target_stop();

    /* Repeated discovery alone must eventually yield a window for A. */
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN);
    for (unsigned i = 0; i < 8; ++i) {
        assert(F_RX(6,0,0xFF,0xFF,0,0) == (i < 4 ? 18 : 0));
        now += 8000u;
        assert(host(both,sizeof both) == PN532_EXEC_AGAIN);
        if (!pn532_target_selected()) break;
    }
    assert(!pn532_target_selected());
    select_a();
    AIR(0x30,8);
    assert(host(both,sizeof both) == 5 && EQ(resp,5,0xD5,0x8D,0,0x30,8));
    pn532_target_stop();

    /* A packet addressed to us after the last Polling still activates F. */
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN);
    assert(F_RX(6,0,0xFF,0xFF,0,0) == 18);
    now += 20000u;
    assert(F_RX(6,0,0xFF,0xFF,0,15) == 18);
    now += 22000u;
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN && pn532_target_selected());
    assert(!F_RX(10,12,1,2,3,4,5,6,7,8));
    assert(host(both,sizeof both) == 13 && resp[2] == (fast ? 0x22 : 0x12));
    now += 1000000u;
    pn532_target_step();
    assert(pn532_target_selected() && HOST(0x90,2,13) == 3 && !resp[2]);
    assert(!F_RX(10,12,1,2,3,4,5,6,7,8));
    assert(HOST(0x88) == 13 && !resp[2]);
    pn532_target_stop();
}

static void felica(bool fast)
{
    uint8_t rf[255];
    pn532_init(&p);
    assert(host(init_f,sizeof init_f) == PN532_EXEC_AGAIN);
    assert(!pn532_target_a_enabled() && pn532_target_felica_enabled());
    assert(!F_RX(10,12,1,2,3,4,5,6,7,8)); /* before polling */
    assert(!F_RX(6,0,0xFF,0xFF,1,2) && !F_RX(6,0,0xFF,0xFF,3,1));
    assert(!F_RX(6,0,0x12,0x34,1,0) && !pn532_target_selected());
    assert(F_RX(6,0,0x12,0xFF,2,3) == 20 && rf[18] == 0 && rf[19] == 3);
    assert(F_RX(6,0,0xFF,0xFF,1,0) == 20 && rf[0] == 20 && rf[1] == 1 && !memcmp(rf+2, init_f+9, 18));
    now += 1000000u; /* F-only discovery stays on F for as long as the field remains */
    assert(host(init_f,sizeof init_f) == PN532_EXEC_AGAIN && pn532_target_selected());
    assert(!F_RX(10,12,8,7,6,5,4,3,2,1) && host(init_f,sizeof init_f) == PN532_EXEC_AGAIN);
    assert(!F_RX(10,12,1,2,3,4,5,6,7,8));
    assert(host(init_f,sizeof init_f) == 13 && EQ(resp,13,0xD5,0x8D,fast?0x22:0x12,10,12,1,2,3,4,5,6,7,8));
    assert(HOST(0x8A) == 4 && EQ(resp,4,0xD5,0x8B,1,fast?0x22:0x11));
    assert(p.ciu[PN532_CIU_TXMODE] == (fast?0xA2:0x92) && p.ciu[PN532_CIU_RXMODE] == p.ciu[PN532_CIU_TXMODE]);
    assert(HOST(0x90,3,1) == 3 && resp[2] == 0x10);
    p.ciu[PN532_CIU_BITFRAMING] = 1;
    assert(HOST(0x90,2,1) == 3 && resp[2] == 0x10);
    p.ciu[PN532_CIU_BITFRAMING] = 0;
    assert(HOST(0x90,13,13,1,2,3,4,5,6,7,8,1,0x12,0xFC) == 3 && !resp[2]);
    TX(13,13,1,2,3,4,5,6,7,8,1,0x12,0xFC);
    assert(HOST(0x88) == PN532_EXEC_AGAIN);
    uint8_t max[257] = {0xD4,0x90,255,6,1,2,3,4,5,6,7,8,[256]=0xB7};
    assert(!pn532_target_felica_frame_at(max+2, rf, !fast) && HOST(0x88) == PN532_EXEC_AGAIN);
    assert(!pn532_target_felica_frame_at(max+2, rf, fast) && HOST(0x88) == 258 && !memcmp(resp+3,max+2,255));
    max[3] = 7;
    assert(host(max,sizeof max) == 3 && !resp[2] && tx_n == 255 && !memcmp(tx,max+2,255));
    pn532_target_stop();

    /* ModeDetOff forces one technology even with both parameter blocks. */
    uint8_t both[39];
    memcpy(both,init_f,sizeof both);
    memcpy(both+3,init+3,6);
    p.ciu[PN532_CIU_MODE] |= 4;
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN && !pn532_target_a_enabled());
    pn532_target_stop();
    attempt = 0;
    p.ciu[PN532_CIU_TXMODE] = p.ciu[PN532_CIU_RXMODE] = 0x80;
    assert(host(both,sizeof both) == PN532_EXEC_AGAIN && !pn532_target_felica_enabled());
    pn532_target_stop();
    attempt = 0;
}

static void dep_f(bool fast)
{
    uint8_t req[39], rf[255];
    memcpy(req,init_f,sizeof req);
    req[2] = 3;
    req[27] = 0xAD;
    pn532_init(&p);
    assert(host(req,sizeof req) == PN532_EXEC_AGAIN);
    assert(F_RX(6,0,0xFF,0xFF,0,0) == 18);
    assert(!F_RX(10,12,1,2,3,4,5,6,7,8) && !pn532_target_selected());
    assert(F_RX(6,0,0xFF,0xFF,0,0) == 18);
    assert(!F_RX(17,0xD4,0,1,2,3,4,5,6,7,9,0,1,0,0,0,0) && !pn532_target_selected());
    assert(F_RX(6,0,0xFF,0xFF,0,0) == 18);
    assert(F_RX(17,0xD4,0,1,2,3,4,5,6,7,8,0xBA,0xBE,0,0,0,0) == 18);
    assert(rf[0]==18 && rf[1]==0xD5 && rf[2]==1 && rf[3]==0xAD);
    assert(host(req,sizeof req)==19 && resp[2]==(fast?0x26:0x16) && resp[3]==0xD4);
    assert(F_RX(5,0xD4,6,0,0xCA)==5 && EQ(rf,5,5,0xD5,7,0x90,2));
    assert(!F_RX(5,0xD4,6,0x90,2));
    assert(HOST(0x86)==4 && resp[3]==0xCA);
    assert(HOST(0x8E,0xFE)==3 && !resp[2]);
    TX(5,0xD5,7,0,0xFE);
    uint8_t full[65] = {65,0xD4,6,1,[64]=0x78};
    assert(pn532_target_felica_frame_at(full,rf,fast) == 5);
    assert(!F_RX(5,0xD4,6,0x90,2));
    assert(HOST(0x86) == 64 && resp[63] == 0x78);
    assert(F_RX(3,0xD4,10)==3 && EQ(rf,3,3,0xD5,11));
    pn532_target_step();
    assert(!pn532_target_running() && HOST(0x86)==3 && resp[2]==0x29);
}

int main(void)
{
    raw();
    activation_retry();
    tunnel_overflow();
    raw_manual();
    example();
    iso();
    two_boards();
    rats_limits();
    dep();
    dual_poll(false);
    dual_poll(true);
    felica(false);
    felica(true);
    dep_f(false);
    dep_f(true);
    pn532_target_stop();
    puts("PN532 target: A106, F212, F424, ISO-DEP and NFC-DEP passed");
    return 0;
}
