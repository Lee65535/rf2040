// SPDX-License-Identifier: MIT
/* PN532 reader-facing ISO-DEP. Each script specifies every RF block, not
 * just the final APDU. Backend CRC and receive length follow pn532_be_t. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "pn532_isodep.h"

typedef struct {
    uint8_t tx[64], rx[64];
    uint16_t tn, rn;
    rf_status_t st;
    uint32_t wait;
} block_t;

static block_t blocks[64];
static unsigned used, pos;
static bool cancel;
static uint8_t proto, reply[PN532_BODY_MAX];
static pn532_t p;

static block_t *step(const uint8_t *tx, uint16_t tn, const uint8_t *rx, uint16_t rn)
{
    assert(used < sizeof blocks / sizeof blocks[0]);
    block_t *b = &blocks[used++];
    *b = (block_t){ .tn = tn, .rn = rn, .st = RF_OK };
    assert(tn <= sizeof b->tx && rn <= sizeof b->rx);
    memcpy(b->tx, tx, tn);
    if (rn) memcpy(b->rx, rx, rn);
    return b;
}

#define BYTES(...) (const uint8_t[]){__VA_ARGS__}, sizeof((const uint8_t[]){__VA_ARGS__})
#define REPLY(...) assert(!memcmp(reply, BYTES(__VA_ARGS__)))

static rf_status_t xfer(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    (void)c;
    assert(pos < used && !cancel);
    const block_t *b = &blocks[pos++];
    assert(j->flags == (RF_XF_TX_CRC | RF_XF_RX_CRC));
    assert(!j->tx_last_bits && j->proto == proto && j->tx_len == b->tn);
    assert(j->rx_max == (proto == RF_RD_14A ? 64u : 32u));
    assert(!memcmp(j->tx, b->tx, b->tn));
    assert(j->wait_nfc && j->wait_nfc <= PN532_WAIT_CAP_NFC);
    assert(!b->wait || j->wait_nfc == b->wait);
    assert(b->rn <= j->rx_max);
    memcpy(j->rx, b->rx, b->rn);
    o->rx_len = b->rn;
    return b->st;
}

static bool cancelled(void *c) { (void)c; return cancel; }
static const pn532_be_t be = { .xfer = xfer, .abort = cancelled };

static void setup(uint8_t tech)
{
    assert(pos == used);
    pos = used = 0;
    cancel = false;
    pn532_init(&p);
    proto = p.tg_proto = p.field_proto = tech;
    p.tg_active = p.field_on = true;
    if (tech == RF_RD_14A) {
        p.tg_sak = 0x20;
        p.tg_iso_dep = pn532_iso_ats(&p, BYTES(4,0x65,0x40,2));
        assert(p.tg_iso_dep && p.iso_seq == 0 && p.iso_fsc == 64 && p.iso_fwi == 4);
    }
}

static unsigned apdu(const uint8_t *in, uint16_t n)
{
    uint32_t attempt = 0;
    memset(reply, 0xcc, sizeof reply);
    const unsigned r = pn532_exec(&p, &be, NULL, in, n, reply, &attempt);
    assert(pos == used && r >= 3 && r <= sizeof reply);
    return r;
}

static void probe(uint8_t st)
{
    assert(pn532_iso_presence(&p, &be, NULL, reply) == 3u && pos == used);
    REPLY(0xd5,0x01,st);
}

static void activation(void)
{
    setup(RF_RD_14A);
    assert(!pn532_iso_ats(&p, NULL, 0));
    assert(!pn532_iso_ats(&p, BYTES(2,0x78)));
    assert(!pn532_iso_ats(&p, BYTES(3,0x72,0)));
    assert(!pn532_iso_ats(&p, BYTES(4,0x35,0)));
    assert(pn532_iso_ats(&p, BYTES(1)) && p.iso_fsc == 32 && p.iso_fwi == 4);
    assert(pn532_iso_ats(&p, BYTES(5,0x78,0x80,0x81,2)) && p.iso_fsc == 64 && p.iso_fwi == 8);
    assert(pn532_iso_ats(&p, BYTES(3,0x20,0xF0)) && p.iso_fsc == 16 && p.iso_fwi == 4);

    setup(RF_RD_14B);
    uint8_t atqb[] = { 0x50,1,2,3,4,0,0,0,0,0,0x20,0x71 };
    assert(pn532_iso_attrib(&p,&be,NULL,atqb,sizeof atqb,reply) == 1 && !reply[0] && !p.tg_iso_dep);
    probe(0x27);
    atqb[10] = 0x21;
    step(BYTES(0x1d,1,2,3,4,0,2,1,0), BYTES(1)); /* wrong CID */
    assert(pn532_iso_attrib(&p,&be,NULL,atqb,sizeof atqb,reply) == 1 && !p.tg_iso_dep);
    step(BYTES(0x1d,1,2,3,4,0,2,1,0), BYTES(0x10,0xab));
    assert(pn532_iso_attrib(&p,&be,NULL,atqb,sizeof atqb,reply) == 3 && p.tg_iso_dep);
    REPLY(2,0x10,0xab);
    assert(!p.iso_seq && p.iso_fsc == 32 && p.iso_fwi == 7);
    step(BYTES(2,0,0x84,0,0,8), BYTES(2,0x90,0))->wait = 4480u << 7;
    assert(apdu(BYTES(0xd4,0x40,1,0,0x84,0,0,8)) == 5);
    REPLY(0xd5,0x41,0,0x90,0);
    assert(p.iso_seq == 1);
    step(BYTES(0xb3), BYTES(2,0x90,0));
    probe(0);
    step(BYTES(3,0x31), BYTES(3,0x6a,0x82));
    assert(apdu(BYTES(0xd4,0x40,1,0x31)) == 5);
    REPLY(0xd5,0x41,0,0x6a,0x82);
}

static void chaining(void)
{
    setup(RF_RD_14A);
    /* 261-byte C-APDU split to match the smallest supported FSC. */
    uint8_t in[264] = {0xd4,0x40,1};
    for (unsigned i = 3; i < sizeof in; ++i) in[i] = (uint8_t)i;
    p.iso_fsc = 16;
    for (unsigned i = 0; i < 20; ++i) {
        uint8_t tx[14] = {0x12u | (i & 1u)};
        memcpy(tx+1, in+3+i*13, 13);
        if (!i) { /* Lost command: do not advance before retransmitting it. */
            step(tx,sizeof tx,NULL,0)->st = RF_TIMEOUT;
            step(BYTES(0xb2),BYTES(0xa3));
        } else if (i == 1u) { /* Lost ACK: the card already accepted block 1. */
            step(tx,sizeof tx,NULL,0)->st = RF_TIMEOUT;
            step(BYTES(0xb3),BYTES(0xa3));
            continue;
        }
        step(tx,sizeof tx,BYTES(0xa2u ^ (i & 1u)));
    }
    step(BYTES(2,7), BYTES(0xf2,2))->wait = 4480u << 4;
    step(BYTES(0xf2,2), BYTES(0xf2,59))->wait = 4480u << 5;
    step(BYTES(0xf2,59), BYTES(0x12,0xa1))->wait = PN532_WAIT_CAP_NFC;
    step(BYTES(0xa3), BYTES(0x12,0xa1)); /* duplicate */
    step(BYTES(0xa3), NULL,0)->st = RF_TIMEOUT;
    step(BYTES(0xa3), BYTES(0x13,0xa2));
    step(BYTES(0xa2), BYTES(2,0x90,0));
    assert(apdu(in,sizeof in) == 7);
    REPLY(0xd5,0x41,0,0xa1,0xa2,0x90,0);
    assert(p.iso_seq == 1);
}

static void errors(void)
{
    setup(RF_RD_14A);
    step(BYTES(0xb2), BYTES(0xa3));
    probe(0);
    step(BYTES(0xb2), BYTES(0xb3));
    probe(PN532_ST_FRAMING);
    step(BYTES(0xb2), NULL,0)->st = RF_NORESP;
    probe(PN532_ST_TIMEOUT);
    assert(p.iso_seq == 0);
    step(BYTES(2,0xba), NULL,0)->st = RF_CRCERR;
    step(BYTES(0xb2), BYTES(2,0x90,0));
    assert(apdu(BYTES(0xd4,0x40,1,0xba)) == 5);
    REPLY(0xd5,0x41,0,0x90,0);
    step(BYTES(3,0x11), NULL,0)->st = RF_NORESP;
    for (unsigned i=0; i<3; i++) step(BYTES(0xb3), NULL,0)->st = RF_NORESP;
    step(BYTES(0xc2), BYTES(0xc2));
    assert(apdu(BYTES(0xd4,0x40,1,0x11)) == 3);
    REPLY(0xd5,0x41,1);
    assert(!p.tg_active && !p.tg_iso_dep && p.tg_released);
    probe(PN532_ST_NOT_ACCEPT);
    assert(apdu(BYTES(0xd4,0x40,1,0x22)) == 3);
    REPLY(0xd5,0x41,0x29);

    setup(RF_RD_14A);
    step(BYTES(2,0xaa), BYTES(0xf2,60));
    step(BYTES(0xc2), BYTES(0xc2));
    assert(apdu(BYTES(0xd4,0x40,1,0xaa)) == 3);
    REPLY(0xd5,0x41,PN532_ST_FRAMING);

    setup(RF_RD_14A);
    step(BYTES(2,0xaa), BYTES(0xf2,2));
    for (unsigned i=0; i<32; i++) step(BYTES(0xf2,2), BYTES(0xf2,2));
    step(BYTES(0xc2), BYTES(0xc2));
    assert(apdu(BYTES(0xd4,0x40,1,0xaa)) == 3);
    assert(!p.tg_active);

    setup(RF_RD_14A);
    uint8_t large[62] = {0x12};
    step(BYTES(2,0xaa),large,sizeof large);
    for (unsigned i=0; i<4; i++) {
        large[0] ^= 1;
        step(BYTES(0xa2 | (large[0]&1u)),large,sizeof large);
    }
    step(BYTES(0xc2), BYTES(0xc2));
    assert(apdu(BYTES(0xd4,0x40,1,0xaa)) == 3);
    REPLY(0xd5,0x41,PN532_ST_BUF_OVERFLOW);

    setup(RF_RD_14A);
    cancel = true;
    assert(apdu(BYTES(0xd4,0x40,1,0x44)) == 3);
    REPLY(0xd5,0x41,PN532_ST_TIMEOUT);
    setup(RF_RD_14A);
    step(BYTES(2,0x44), NULL,0)->st = RF_FIELD_OFF;
    assert(apdu(BYTES(0xd4,0x40,1,0x44)) == 3);
    REPLY(0xd5,0x41,PN532_ST_FIELD);
    assert(!p.field_on && !p.tg_active);
}

int main(void)
{
    activation();
    chaining();
    errors();
    assert(pos == used);
    puts("ISO-DEP reader: Type A/B, presence, chaining, WTX and recovery passed");
    return 0;
}
