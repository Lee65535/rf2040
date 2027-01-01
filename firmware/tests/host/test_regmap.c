// SPDX-License-Identifier: MIT
/* Host test of the S10 I2C register map engine (docs/m3-design.md §5.1-§5.4, §5.7-§5.10, §3.1/§3.2
 * rules as the regmap applies them; §12.1 test_regmap) against src/host/regmap.[ch].
 *
 * Harness: the bus is driven through the ISR half exactly as the DW_apb_i2c driver will (START,
 * FIRST_DATA_BYTE-flagged AH, AL, data, RESTART, RD_REQ reads, STOP). A fake rm_backend_t records every
 * rf_req_t in two bounded lanes (capacity scriptable: lane full); a "core0" model pops the flash lane
 * first, checks aborts by sequence, executes a scripted result per op (field state, a 14A PICC that
 * answers REQA/WUPA, MF1 activation, flash slots, sniff records, PN532 answers), publishes through the
 * §3.2 status slot (tests/host/m3_fake_status.c) and pushes one rf_rsp_t per request, which the
 * "core1" side feeds to rm_thread_complete.
 *
 * Cases: byte order (address BE, values LE), RO registers, START/RESTART read index (G-7), misc
 * reads (G-8), window and settings shadow, unmapped reads, data port <= 256 (G-9), NFCStatus clear
 * (G-11), every §5.4 trigger, the S11 example scripts (T2 as amended), seq-based BUSY incl. "RFOn then
 * data", early BUSY (§5.10), write admission while lent, EpWrite by stored value (block write
 * 0x0020-0x0029), EpWrite 2 stays 2, FILE-mode EpWrite -> FILE_PROGRAM, both MF1-reader field
 * sequences (§5.9), sniff start / fetch row / quit, tunnel cursor isolation and the tunnel data path,
 * local completions ordered behind outstanding work, wait_flash ordering (EpWrite 1 then Mode),
 * flash_allowed gate, lane full / hold with the same seq, txq overflow, coalesced writes (implicit
 * STOP at FIRST_DATA_BYTE and at RD_REQ).
 * Pure: links src/host/regmap.c, nfcstatus.c, tests/host/m3_fake_status.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m3_fake_status.h"
#include "nfcstatus.h"
#include "regmap.h"
#include "rf_log.h"
#include "rf_ratio.h"
#include "sniff14a.h"   /* rf_sniff_mode_built */

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ======================================================================== fake backend + core0 */
#define LOGN 512
typedef struct { rf_req_t rq; rf_lane_t lane; } posted_t;
static struct {
    posted_t log[LOGN]; int nlog;                 /* every successful post, in order */
    rf_req_t lane[2][64]; int lh[2], lt[2];       /* FIFO per lane */
    int cap[2];                                    /* lane capacity (8 = RF_MB_REQ_DEPTH) */
    uint16_t seq;                                  /* rf_mb_next_seq(I2C) model */
    uint16_t abort_upto; int n_abort;
    int n_post_fail, n_local, n_clear;
    uint16_t last_local_st, last_local_rx;
    bool flash_ok;
    rf_rsp_t rsp[256]; int rh, rt;
} B;

/* core0 world */
static struct {
    int field_on; uint8_t field_proto;
    uint8_t flash[16][4096];
    uint8_t settings[32]; int settings_saves;
    int hold;
    int fetch_avail;          /* sniff record bytes pending */
    int executed;             /* requests executed (not aborted) */
    rf_xfer_job_t last_job; uint8_t last_tx[256]; int n_xfer;
    uint8_t last_mf1[32]; int n_mf1;
    int n_pn532;
    int session_pers;         /* mode of the running tag session, 0 none */
    rf_status_t xfer_st_override; int use_override;
    int fail_tag_start;       /* TAG_START answers 0x0040 (unsupported / invalid image) */
    /* final-review fixes 1/2 (§15.20): an I2C PN532 job that never ends by itself (InListPassiveTarget,
     * MaxRetries 0xFF) runs as a continuation: it answers only once an abort covers it, and while it runs
     * every later I2C request waits (rf_dispatch def_needed) */
    int pn_endless; int cont_on; rf_req_t cont; int n_cont_aborted;
} C0;

static uint8_t g_win[RM_WINDOW_LEN];
static rm_t M;
static int g_pn_dummy;        /* stands in for the tunnel's pn532_t */

static uint16_t be_next_seq(void *c) { (void)c; B.seq++; if (B.seq == 0) B.seq = 1; return B.seq; }
static void be_abort(void *c, uint16_t s)
{
    (void)c;
    if (B.n_abort == 0 || rf_seq_gt(s, B.abort_upto)) B.abort_upto = s;
    B.n_abort++;
}
static bool be_busy_post(void *c, uint16_t seq, uint8_t ep) { (void)c; return rf_status_busy_post(seq, ep); }
static void be_busy_undo(void *c, uint16_t seq) { (void)c; rf_status_busy_undo(seq); }
static bool be_post(void *c, rf_lane_t l, const rf_req_t *rq)
{
    (void)c;
    if (B.lh[l] - B.lt[l] >= B.cap[l]) { B.n_post_fail++; return false; }
    B.lane[l][B.lh[l]++ % 64] = *rq;
    if (B.nlog < LOGN) { B.log[B.nlog].rq = *rq; B.log[B.nlog].lane = l; B.nlog++; }
    return true;
}
static void be_local(void *c, uint16_t st, uint16_t rx)
{
    (void)c;
    /* the regmap must only publish directly when nothing I2C is outstanding (§3.2) */
    CHECK(rf_status_i2c_quiet(&m3_fake_slot), "status_local while I2C work is outstanding");
    rf_status_publish(st, rx);
    B.n_local++; B.last_local_st = st; B.last_local_rx = rx;
}
static void be_clear(void *c) { (void)c; rf_status_clear(); B.n_clear++; }
static const rf_pers_desc_t *be_lookup(void *c, uint16_t mode, uint16_t rfc, rf_pers_desc_t *d)
{
    (void)c;
    memset(d, 0, sizeof *d);
    uint8_t hi = (uint8_t)(mode >> 8), lo = (uint8_t)mode;
    d->tag_type = lo;
    if (hi == 0x00 || hi == 0x02) {
        d->src = RF_PERS_SRC_SLOT;
        if (lo >= 1 && lo <= 3) { d->kind = RF_PERS_NTAG; return d; }
        if (lo >= 4 && lo <= 7) { d->kind = RF_PERS_MF1; return d; }
        if (lo == 0x20) { d->kind = RF_PERS_CHINA2; return d; }
        if (hi == 0x02 && lo == 0x00 && (rfc & 0xFF) == 0x09) { d->kind = RF_PERS_FELICA; return d; }
        return NULL;
    }
    if (hi == 0x04) {
        d->src = RF_PERS_SRC_FILE;
        if (lo == 3) { d->kind = RF_PERS_NTAG; d->rec_size = 1024; return d; }
        if (lo >= 4 && lo <= 7) { d->kind = RF_PERS_MF1; d->rec_size = lo >= 6 ? 4096 : 1024; return d; }
        if (lo == 0x20) { d->kind = RF_PERS_CHINA2; d->rec_size = 8; return d; }
        return NULL;
    }
    return NULL;
}
static bool be_flash_allowed(void *c) { (void)c; return B.flash_ok; }
static bool be_settings_ctl(void *c, uint8_t code, uint8_t sh[RM_SET_LEN])
{
    (void)c;
    for (int i = 0; i < (int)RM_SET_LEN; i++) sh[i] = code == 2 ? C0.settings[i] : (uint8_t)(0xA0 + i);
    return true;
}
static uint16_t be_tunnel_local(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t max)
{
    (void)c; (void)max;
    if (n >= 2 && in[0] == 0xD4 && in[1] == 0x02) {          /* GetFirmwareVersion: local on core1 */
        static const uint8_t a[] = { 0xD5, 0x03, 0x32, 0x01, 0x06, 0x07 };
        memcpy(out, a, sizeof a);
        return sizeof a;
    }
    return RM_TUNNEL_NOT_LOCAL;
}

static const rm_backend_t BE = {
    .post = be_post, .busy_post = be_busy_post, .busy_undo = be_busy_undo, .status_local = be_local,
    .status_clear = be_clear, .lookup = be_lookup, .next_seq = be_next_seq, .abort_upto = be_abort,
    .flash_allowed = be_flash_allowed, .settings_ctl = be_settings_ctl, .tunnel_local = be_tunnel_local,
};

static void rsp_push(const rf_req_t *rq, uint16_t st, uint16_t rx, int32_t rc)
{
    rf_rsp_t r = { .op = rq->op, .src = rq->src, .seq = rq->seq, .nfc_status = st, .rx_len = rx, .rc = rc };
    B.rsp[B.rh++ % 256] = r;
}

/* the 14A PICC model behind the data port: REQA/WUPA -> ATQA 04 00 when the field is on */
static void c0_xfer(const rf_req_t *rq)
{
    const rf_xfer_job_t *j = rq->p;
    C0.last_job = *j;
    memcpy(C0.last_tx, j->tx, j->tx_len);
    C0.n_xfer++;
    rf_xfer_out_t o = { .st = RF_NORESP };
    if (C0.use_override) {
        o.st = C0.xfer_st_override;
    } else if (!C0.field_on) {
        o.st = RF_FIELD_OFF;
    } else if (j->proto == RF_RD_14A && j->tx_len == 1 && (j->tx[0] == 0x26 || j->tx[0] == 0x52) &&
               j->tx_last_bits == 7) {
        j->rx[0] = 0x04; j->rx[1] = 0x00; o.st = RF_OK; o.rx_len = 2;
    } else if (j->proto == RF_RD_14A && (j->flags & RF_XF_TX_CRC) && j->tx[0] == 0x30) {
        for (int i = 0; i < 18; i++) j->rx[i] = (uint8_t)(0x10 + i);
        o.st = RF_OK; o.rx_len = 18;
    }
    uint16_t rl;
    uint16_t st = nfcstatus_from_job(j, &o, &rl);
    rf_status_done(RF_SRC_I2C, rq->seq, true, st, rl, o.rx_last_bits);
    rsp_push(rq, st, rl, RF_RC_OK);
}

static void c0_exec(const rf_req_t *rq, rf_lane_t lane)
{
    bool aborted = lane == RF_LANE_REQ && B.n_abort > 0 && rf_seq_ge(B.abort_upto, rq->seq);
    if (aborted) {
        rf_status_done(RF_SRC_I2C, rq->seq, false, 0, 0, 0);
        rsp_push(rq, 0, 0, RF_RC_ABORTED);
        return;
    }
    C0.executed++;
    switch (rq->op) {
    case RF_OP_NOP:
        rf_status_done(RF_SRC_I2C, rq->seq, true, (uint16_t)rq->a[0], (uint16_t)rq->a[1], 0);
        rsp_push(rq, (uint16_t)rq->a[0], (uint16_t)rq->a[1], RF_RC_OK);
        return;
    case RF_OP_FIELD:
        C0.field_on = (int)rq->a[0]; C0.field_proto = (uint8_t)rq->a[1];
        if (rq->a[0]) C0.session_pers = 0;
        break;
    case RF_OP_XFER: c0_xfer(rq); return;
    case RF_OP_MF1: {
        const rf_mf1_job_t *j = rq->p;
        memcpy(C0.last_mf1, j->in, j->n < 32 ? j->n : 32);
        C0.n_mf1++;
        uint16_t rl, st;
        if (!C0.field_on) {
            st = nfcstatus_from_mf1(j->in[0], RF_FIELD_OFF, 0, &rl);
        } else if (j->in[0] == 0x26 || j->in[0] == 0x52) {
            static const uint8_t a[] = { 0x04, 0x00, 0x08, 4, 0xDE, 0xAD, 0xBE, 0xEF };
            memcpy(j->out, a, sizeof a);
            st = nfcstatus_from_mf1(j->in[0], RF_OK, sizeof a, &rl);
        } else {
            st = nfcstatus_from_mf1(j->in[0], RF_OK, 0, &rl);
        }
        rf_status_done(RF_SRC_I2C, rq->seq, true, st, rl, 0);
        rsp_push(rq, st, rl, RF_RC_OK);
        return;
    }
    case RF_OP_PN532: {
        const rf_pn532_job_t *j = rq->p;
        CHECK(j->pn == (struct pn532 *)&g_pn_dummy, "tunnel pn532_t lent");
        C0.n_pn532++;
        if (C0.pn_endless) { C0.cont = *rq; C0.cont_on = 1; return; }
        j->out[0] = 0xD5; j->out[1] = (uint8_t)(j->in[1] + 1u); j->out[2] = 0x00;
        rf_status_done(RF_SRC_I2C, rq->seq, true, RM_ST_PN532_DONE, 3, 0);
        rsp_push(rq, RM_ST_PN532_DONE, 3, RF_RC_OK);
        return;
    }
    case RF_OP_TAG_START: {
        CHECK(rq->p == g_win, "TAG_START lends staging");
        if (C0.fail_tag_start) {
            rf_status_done(RF_SRC_I2C, rq->seq, true, RM_ST_NOTEXEC, 0, 0);
            rsp_push(rq, RM_ST_NOTEXEC, 0, RF_RC_OK);
            return;
        }
        C0.session_pers = (int)rq->a[0]; C0.field_on = 0;
        break;
    }
    case RF_OP_TAG_STOP: C0.session_pers = 0; C0.hold = 0; rf_status_hold(false); break;
    case RF_OP_RESET: C0.session_pers = 0; C0.field_on = 0; C0.hold = 0; rf_status_hold(false); break;
    case RF_OP_SLOT_LOAD:
        memcpy(rq->p, C0.flash[(rq->a[0] >> 12) & 15], 4096);
        break;
    case RF_OP_SLOT_PROGRAM:
        memcpy(C0.flash[(rq->a[0] >> 12) & 15], rq->p, 4096);
        m3_fake_slot.ep_write = 0;                 /* core0: EpWrite 0 after 1 (§3.3) */
        break;
    case RF_OP_FILE_PROGRAM: m3_fake_slot.ep_write = 0; break;
    case RF_OP_SETTINGS_SAVE: memcpy(C0.settings, rq->p, 32); C0.settings_saves++; break;
    case RF_OP_SNIFF_START: C0.hold = 1; rf_status_hold(true); C0.fetch_avail = 40; break;
    case RF_OP_SNIFF_STOP:
        C0.hold = 0; rf_status_hold(false);
        rf_status_done(RF_SRC_I2C, rq->seq, true, RM_ST_DONE, 0, 0);
        rsp_push(rq, RM_ST_DONE, 0, RF_RC_OK);
        return;
    case RF_OP_SNIFF_FETCH: {
        uint16_t n = (uint16_t)(C0.fetch_avail > (int)rq->a[0] ? (int)rq->a[0] : C0.fetch_avail);
        for (uint16_t i = 0; i < n; i++) ((uint8_t *)rq->p)[i] = (uint8_t)(0x80 + i);
        C0.fetch_avail -= n;
        rf_status_done(RF_SRC_I2C, rq->seq, true, RM_ST_DONE, n, 0);
        rsp_push(rq, RM_ST_DONE, n, (int32_t)n);
        return;
    }
    default: break;
    }
    rf_status_done(RF_SRC_I2C, rq->seq, false, 0, 0, 0);
    rsp_push(rq, 0, 0, RF_RC_OK);
}

/* core0: run up to n requests (flash lane first); returns how many ran */
static int c0_run(int n)
{
    int k = 0;
    while (k < n) {
        if (C0.cont_on) {                          /* between attempts: its abort, else I2C work waits */
            if (B.n_abort > 0 && rf_seq_ge(B.abort_upto, C0.cont.seq)) {
                C0.cont_on = 0;
                C0.n_cont_aborted++;
                rf_status_done(RF_SRC_I2C, C0.cont.seq, false, 0, 0, 0);
                rsp_push(&C0.cont, 0, 0, RF_RC_ABORTED);
                k++;
                continue;
            }
            break;
        }
        rf_lane_t l;
        if (B.lh[RF_LANE_FLASH] != B.lt[RF_LANE_FLASH]) l = RF_LANE_FLASH;
        else if (B.lh[RF_LANE_REQ] != B.lt[RF_LANE_REQ]) l = RF_LANE_REQ;
        else break;
        rf_req_t rq = B.lane[l][B.lt[l]++ % 64];
        c0_exec(&rq, l);
        k++;
    }
    return k;
}
/* core1: pop responses into the regmap */
static void c1_rsp(void)
{
    while (B.rt != B.rh) {
        rf_rsp_t r = B.rsp[B.rt++ % 256];
        rm_thread_complete(&M, &r);
    }
}
/* everything to quiescence */
static void pump(void)
{
    for (int i = 0; i < 64; i++) {
        rm_thread_poll(&M);
        int k = c0_run(1000);
        c1_rsp();
        rm_thread_poll(&M);
        if (k == 0 && B.rt == B.rh) break;
    }
}

static void setup(void)
{
    memset(&B, 0, sizeof B);
    memset(&C0, 0, sizeof C0);
    memset(g_win, 0, sizeof g_win);
    B.cap[0] = B.cap[1] = (int)RF_MB_REQ_DEPTH;
    B.flash_ok = true;
    m3_fake_status_reset();
    rm_init(&M, g_win, &BE, NULL);
    rm_set_tunnel_pn(&M, (struct pn532 *)&g_pn_dummy);
    B.n_clear = 0;
}

/* ======================================================================== bus helpers (ISR half) */
static void bw(uint16_t addr, const uint8_t *d, int n)
{
    rm_isr_start(&M);
    rm_isr_write_byte(&M, (uint8_t)(addr >> 8), true);
    rm_isr_write_byte(&M, (uint8_t)addr, false);
    for (int i = 0; i < n; i++) rm_isr_write_byte(&M, d[i], false);
    rm_isr_stop(&M);
}
static void bw8(uint16_t addr, uint8_t v) { bw(addr, &v, 1); }
static void bw16(uint16_t addr, uint16_t v) { uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) }; bw(addr, b, 2); }
static void br(uint16_t addr, uint8_t *out, int n)   /* combined: W AH AL, RESTART, R ... */
{
    rm_isr_start(&M);
    rm_isr_write_byte(&M, (uint8_t)(addr >> 8), true);
    rm_isr_write_byte(&M, (uint8_t)addr, false);
    rm_isr_restart(&M);
    for (int i = 0; i < n; i++) out[i] = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
}
static void br_cur(uint8_t *out, int n)              /* separate START, 0x48+R */
{
    rm_isr_start(&M);
    for (int i = 0; i < n; i++) out[i] = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
}
static uint16_t br16(uint16_t addr) { uint8_t b[2]; br(addr, b, 2); return (uint16_t)(b[0] | (b[1] << 8)); }
static uint8_t br8(uint16_t addr) { uint8_t b; br(addr, &b, 1); return b; }
static uint16_t st_now(void) { return br16(RM_A_NFCSTATUS); }

static int nlog_op(uint8_t op) { int k = 0; for (int i = 0; i < B.nlog; i++) k += B.log[i].rq.op == op; return k; }
static const posted_t *last_post(void) { return B.nlog ? &B.log[B.nlog - 1] : NULL; }
static bool busy_consistent(void)
{
    uint16_t st = m3_fake_nfc_read();
    return ((st & 0x8000u) != 0) == (m3_fake_busy_pin != 0);
}

/* ======================================================================== §5.1/§5.2 register file */
static void test_regfile(void)
{
    setup();
    uint8_t b[16];
    br(RM_A_HWVER, b, 4);
    CHECK(b[0] == 0x23 && b[1] == 0x61 && b[2] == 0x30 && b[3] == 0x69, "versions LE: %02X %02X %02X %02X",
          b[0], b[1], b[2], b[3]);
    CHECK(br16(RM_A_FWI) == 9, "FWI default 9");
    CHECK(br16(RM_A_MODE) == 0 && br16(RM_A_TAGADDR) == 0 && br16(RM_A_RFCONFIG) == 0, "defaults");
    /* RO: versions, RxLen, RxLastBits */
    bw16(RM_A_HWVER, 0x1234);
    bw16(RM_A_FWVER, 0x5678);
    CHECK(br16(RM_A_HWVER) == 0x6123 && br16(RM_A_FWVER) == 0x6930, "RO versions (G-10)");
    rf_status_publish(0x0001, 7);
    m3_fake_slot.rx_last_bits = 4;
    bw16(RM_A_RXLEN, 0x0102);
    bw8(RM_A_RXLASTBITS, 0x55);
    CHECK(br16(RM_A_RXLEN) == 7, "RxLen RO, from the status slot");
    CHECK(br8(RM_A_RXLASTBITS) == 4, "RxLastBits RO, from the slot");
    /* byte order: Mode = 0x0100 is sent as 00 04 00 01 */
    { const uint8_t w[] = { 0x00, 0x01 }; bw(RM_A_MODE, w, 2); }
    CHECK(rm_reg16(&M, RM_A_MODE) == 0x0100, "LE on the wire");
    br(RM_A_MODE, b, 2);
    CHECK(b[0] == 0x00 && b[1] == 0x01, "read back LE");
    /* block write through the struct: TagAddr, RFConfig, FWI in one write (no trigger: start 0x0006) */
    int n0 = B.nlog;
    { const uint8_t w[] = { 0x00, 0x30, 0x01, 0x01, 0x20, 0x00 }; bw(RM_A_TAGADDR, w, 6); }
    pump();
    CHECK(rm_reg16(&M, RM_A_TAGADDR) == 0x3000 && rm_reg16(&M, RM_A_RFCONFIG) == 0x0101 &&
          rm_reg16(&M, RM_A_FWI) == 0x0020, "block write auto-increment");
    CHECK(B.nlog == n0, "start 0x0006 is no trigger");
    /* reserved and unmapped */
    bw8(0x0018, 0x77);
    br(0x0016, b, 10);
    { int z = 0; for (int i = 0; i < 10; i++) z |= b[i]; CHECK(z == 0, "0x0016-0x001F read 0"); }
    CHECK(br8(0x0050) == 0 && br8(0x0FFF) == 0 && br8(0x3000) == 0, "unmapped reads 0");
    bw8(0x0050, 0x11);
    CHECK(br8(0x0050) == 0, "unmapped writes ignored");
    /* misc: the right register (G-8), auto-increment through misc */
    { const uint8_t w[] = { 7, 1, 3, 2 }; bw(RM_A_TXLASTBIT, w, 4); }   /* TxLastBit Thru EGT Slot */
    CHECK(br8(RM_A_TXLASTBIT) == 7 && br8(RM_A_THRU) == 1 && br8(RM_A_EGT) == 3 && br8(RM_A_SLOT) == 2,
          "misc read the right register");
    bw8(0x0026, 0x5A);
    CHECK(br8(0x0026) == 0x5A, "Resv1 stored");
    /* START / RESTART read index (G-7): a separate read starts again at the pointer */
    br(RM_A_TXLASTBIT, b, 2);
    br_cur(b + 2, 2);
    CHECK(b[0] == 7 && b[1] == 1 && b[2] == 7 && b[3] == 1, "index reset at START");
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x21, false);
    rm_isr_restart(&M);
    b[0] = rm_isr_read_byte(&M); b[1] = rm_isr_read_byte(&M);
    rm_isr_restart(&M);
    b[2] = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
    CHECK(b[0] == 7 && b[1] == 1 && b[2] == 7, "index reset at RESTART");
    /* window: writes land at addr - 0x1000 + i, reads return staging */
    { const uint8_t w[] = { 0xAA, 0xBB, 0xCC }; bw(0x1005, w, 3); }
    CHECK(g_win[5] == 0xAA && g_win[7] == 0xCC, "window write");
    br(0x1004, b, 5);
    CHECK(b[0] == 0 && b[1] == 0xAA && b[3] == 0xCC && b[4] == 0, "window read");
    {
        for (int i = 0; i < 32; i++) M.set_shadow[i] = (uint8_t)(0x40 + i);
        uint32_t d0 = M.dropped;
        const uint8_t w[] = { 1, 2, 3 };
        bw(0x1FFF, w, 3);
        CHECK(g_win[4095] == 1, "window end");
        CHECK(M.set_shadow[0] == 0x40 && M.set_shadow[1] == 0x41 && M.dropped == d0 + 1,
              "bytes past the window are dropped and counted, never stored in the shadow");
        br(0x1FFF, b, 2);
        CHECK(b[0] == 1 && b[1] == 0, "a window read stops at the window end");
        const uint8_t u[] = { 0x77, 0x78 };
        bw(0x0FFF, u, 2);
        CHECK(g_win[0] == 0, "a write starting below the window does not enter it");
        g_win[0] = 0x31;
        br(0x0FFF, b, 2);
        CHECK(b[0] == 0 && b[1] == 0, "a read starting below the window does not enter it");
        static uint8_t big[0x1030];
        memset(big, 0x01, sizeof big);
        bw(0x0FFF, big, (int)sizeof big);       /* unmapped start, runs over window, shadow, SettingsCtl */
        pump();
        CHECK(g_win[0] == 0x31 && M.set_shadow[2] == 0x42 && M.set_ctl == 0 && nlog_op(RF_OP_SETTINGS_SAVE) == 0,
              "a long write from an unmapped start stores nothing past its region");
        g_win[0] = 0;
        uint8_t c0 = M.set_ctl;
        int n0 = B.nlog;
        const uint8_t v[] = { 0x99, 0x01 };
        bw(RM_A_SET + 31, v, 2);
        pump();
        CHECK(M.set_shadow[31] == 0x99 && M.set_ctl == c0 && B.nlog == n0 && M.dropped == d0 + 2,
              "a shadow write past 0x201F never reaches SettingsCtl");
    }
    /* settings shadow 0x2000-0x201F, version string 0x2040 */
    { uint8_t w[32]; for (int i = 0; i < 32; i++) w[i] = (uint8_t)(i * 3); bw(RM_A_SET, w, 32); }
    br(RM_A_SET, b, 16);
    CHECK(b[0] == 0 && b[15] == 45 && M.set_shadow[31] == 93, "settings shadow");
    br(RM_A_VER, b, 16);
    char want[16];
    snprintf(want, sizeof want, "rf2040 M3 r%d", RF_SYS_PER_FC);
    CHECK(memcmp(b, want, strlen(want)) == 0 && b[15] == 0, "version '%.16s'", (const char *)b);
    rf_log_reset();
    CHECK(br8(RM_A_LOGPORT) == 0, "LogPort 0 while the log rings are empty");
    /* M3-S1b: LogPort drains the log rings one byte per read (core0's ring first) */
    rf_log_host_core = 1u;
    CHECK(rf_log_write("c1", 2) == 2, "core1 log line");
    rf_log_host_core = 0u;
    CHECK(rf_log_write("c0", 2) == 2, "core0 log line");
    CHECK(br8(RM_A_LOGPORT) == 'c' && br8(RM_A_LOGPORT) == '0' && br8(RM_A_LOGPORT) == 'c' &&
          br8(RM_A_LOGPORT) == '1' && br8(RM_A_LOGPORT) == 0, "LogPort stream: core0 ring, then core1, then 0");
    /* NFCStatus write clears (G-11), BUSY kept */
    rf_status_publish(0x2000, 3);
    bw16(RM_A_NFCSTATUS, 0xFFFF);
    pump();
    CHECK(st_now() == 0 && B.n_clear == 1, "NFCStatus write clears");
    /* snapshot: NFCStatus + RxLen read in one transaction are not torn */
    rf_status_publish(0x0001, 0x0102);
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x10, false);
    rm_isr_restart(&M);
    b[0] = rm_isr_read_byte(&M); b[1] = rm_isr_read_byte(&M);
    rf_status_publish(0x4000, 0);                       /* core0 publishes mid-read */
    b[2] = rm_isr_read_byte(&M); b[3] = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
    CHECK(b[0] == 1 && b[1] == 0 && b[2] == 2 && b[3] == 1, "snapshot at the first read byte");
}

/* ======================================================================== T2 + seq-based BUSY */
static void test_t2_script(void)
{
    setup();
    /* T2 as amended (§12.1): Mode 0x0100 -> RFConfig 0x0101 -> RFOn 1 -> TxLastBit 7 -> data 0x26 ->
     * poll NFCStatus/RxLen -> read */
    bw16(RM_A_MODE, 0x0100); pump();
    CHECK(B.nlog == 0, "Mode 0x0100 without a session posts nothing");
    CHECK(st_now() == 0, "no BUSY after the Mode write (early released)");
    bw16(RM_A_RFCONFIG, 0x0101);
    bw8(RM_A_RFON, 1); pump();
    CHECK(B.nlog == 1 && B.log[0].rq.op == RF_OP_FIELD && B.log[0].rq.a[0] == 1 && B.log[0].rq.a[1] == 1,
          "RFOn 1 -> FIELD on 14A");
    CHECK(C0.field_on == 1, "field on");
    bw8(RM_A_TXLASTBIT, 7);
    bw8(RM_A_DATA, 0x26);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_XFER && last_post()->lane == RF_LANE_REQ, "data -> XFER");
    CHECK((st_now() & 0x8000u) != 0 && m3_fake_busy_pin == 1, "BUSY while the XFER is outstanding");
    const rf_xfer_job_t *j = last_post()->rq.p;
    CHECK(j->proto == RF_RD_14A && j->flags == 0 && j->tx_last_bits == 7 && j->tx_len == 1 && j->tx[0] == 0x26 &&
          j->rx_max == 256 && j->fwi == 9 && j->wait_nfc == 0, "XFER job");
    pump();
    CHECK(st_now() == RM_ST_DONE && br16(RM_A_RXLEN) == 2, "NFCStatus DONE, RxLen 2 (%04X)", st_now());
    uint8_t b[2];
    br(RM_A_DATA, b, 2);
    CHECK(b[0] == 0x04 && b[1] == 0x00, "ATQA from the data port");
    CHECK(busy_consistent() && m3_fake_busy_pin == 0, "BUSY low");
    /* READ 0 with CRC: TxCrcEn 1, RxCrcEn 1 -> 16 data bytes */
    bw16(RM_A_TXCRCEN, 1); bw16(RM_A_RXCRCEN, 1); bw8(RM_A_TXLASTBIT, 0);
    { const uint8_t w[] = { 0x30, 0x00 }; bw(RM_A_DATA, w, 2); }
    pump();
    CHECK(C0.last_job.flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && C0.last_job.tx_len == 2, "CRC job");
    CHECK(st_now() == RM_ST_DONE && br16(RM_A_RXLEN) == 16, "READ -> 16 bytes");
    /* field off: data -> NORESP in the CRC path */
    bw8(RM_A_RFON, 0); pump();
    CHECK(C0.field_on == 0 && last_post()->rq.op == RF_OP_FIELD && last_post()->rq.a[0] == 0, "RFOn 0 -> off");
    { const uint8_t w[] = { 0x30, 0x00 }; bw(RM_A_DATA, w, 2); }
    pump();
    CHECK(st_now() == RM_ST_NORESP && br16(RM_A_RXLEN) == 0, "field off, CRC path -> NORESP (G-5, G-12)");
}

static void test_busy_seq(void)
{
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); pump();
    /* "RFOn = 1, then a data write": BUSY covers both; the FIELD completion cannot drop it */
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);
    CHECK(m3_fake_busy_pin == 1, "BUSY after RFOn");
    bw8(RM_A_TXLASTBIT, 7);
    bw8(RM_A_DATA, 0x26);                 /* S11-legal: RFOn lends nothing (G-49) */
    rm_thread_poll(&M);
    CHECK(nlog_op(RF_OP_FIELD) == 1 && nlog_op(RF_OP_XFER) == 1, "both posted");
    c0_run(1);                             /* FIELD done */
    CHECK(m3_fake_busy_pin == 1 && (m3_fake_nfc_read() & 0x8000u), "BUSY stays: XFER outstanding");
    c1_rsp();
    CHECK(m3_fake_busy_pin == 1, "still BUSY after the FIELD response");
    c0_run(1);                             /* XFER done; response not popped yet */
    CHECK(m3_fake_busy_pin == 0 && busy_consistent(), "BUSY drops with the XFER");
    /* a data write right after BUSY drops is accepted (seq_done in the slot, before the pop) */
    uint32_t d0 = M.dropped;
    bw8(RM_A_DATA, 0x52);
    CHECK(M.dropped == d0, "write after BUSY drop accepted before the response pop");
    rm_thread_poll(&M);
    CHECK(nlog_op(RF_OP_XFER) == 2, "second XFER posted");
    /* a data write while TX is lent is dropped, NFCStatus stays BUSY */
    bw8(RM_A_DATA, 0x99);
    CHECK(M.dropped == d0 + 1, "write while lent dropped");
    rm_thread_poll(&M);
    CHECK(nlog_op(RF_OP_XFER) == 2 && (st_now() & 0x8000u), "no third XFER; BUSY");
    pump();
    CHECK(C0.last_tx[0] == 0x52 && st_now() == RM_ST_DONE, "the accepted write was sent");
    /* a second data write while the first is committed but not yet decoded (tx_hold) is dropped */
    bw8(RM_A_DATA, 0x26);
    bw8(RM_A_DATA, 0x27);
    CHECK(M.dropped == d0 + 2, "pending data write protects TX");
    pump();
    CHECK(C0.last_tx[0] == 0x26, "the first write is the one sent");
    /* early BUSY (§5.10): rises at the first data byte of a trigger write, before STOP */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x14, false);
    CHECK(m3_fake_busy_pin == 0, "not yet");
    rm_isr_write_byte(&M, 0x01, false);
    CHECK(m3_fake_busy_pin == 1, "BUSY at the first data byte of a trigger write");
    rm_isr_write_byte(&M, 0x00, false);
    rm_isr_stop(&M);
    CHECK(m3_fake_busy_pin == 1, "BUSY after STOP, before the thread decodes");
    rm_thread_poll(&M);                    /* Shortcut 0x0001: local, nothing outstanding */
    CHECK(m3_fake_busy_pin == 0 && st_now() == RM_ST_UNSUPPORTED, "early released; 0x0041");
    /* a non-trigger write never raises it */
    bw16(RM_A_FWI, 9);
    CHECK(m3_fake_busy_pin == 0, "no early BUSY for FWI");
    /* window write raises no BUSY either */
    bw8(0x1000, 1);
    CHECK(m3_fake_busy_pin == 0, "no early BUSY for the window");
}

/* ======================================================================== §5.4 triggers */
static void test_console_mode(void)
{
    setup();
    CHECK(rm_try_mode(&M, 0u, 0u, 0x0403u, 5u), "queued console record");
    CHECK(!rm_try_mode(&M, 0x0403u, 5u, 0x0430u, 0u), "second request refused while first is pending");
    CHECK(!M.console_seq && !M.session && M.console_tag == 5u, "no early success");
    const int n = B.nlog;
    bw16(RM_A_TAGADDR, 4u);
    pump();
    CHECK(M.console_seq == 0u && !M.session && B.nlog == n && rm_idle(&M),
          "a newer TagAddr cannot redirect a pending selection");
    CHECK(rm_try_mode(&M, 0x0403u, 4u, 0u, 0u), "clear selection");
    pump();
    CHECK(M.console_seq == last_post()->rq.seq && last_post()->rq.op == RF_OP_RESET,
          "stop ticket is the RESET sequence");
    CHECK(rm_try_mode(&M, 0u, 0u, 0x0403u, 5u), "retry");
    bw16(RM_A_MODE, RM_MODE_READER);
    pump();
    CHECK(M.console_seq == 0u && !M.session && rm_reg16(&M, RM_A_MODE) == RM_MODE_READER,
          "a superseding Mode does not start the old tag");
    CHECK(rm_try_mode(&M, RM_MODE_READER, 5u, 0x0403u, 12u), "select a fresh record");
    pump();
    CHECK(M.console_seq != 0u && M.console_seq == M.sess_seq && M.session &&
          last_post()->rq.op == RF_OP_TAG_START && last_post()->rq.a[2] == 12u,
          "start ticket is the matching TAG_START sequence");
    CHECK(rm_try_mode(&M, 0x0403u, 12u, 0u, 0u), "stop a running tag");
    B.cap[RF_LANE_REQ] = 0;
    rm_thread_poll(&M);
    CHECK(M.hold_seq && M.session && !M.console_seq, "RESET held by a full lane");
    bw16(RM_A_TAGADDR, 7u);
    B.cap[RF_LANE_REQ] = (int)RF_MB_REQ_DEPTH;
    pump();
    CHECK(M.console_seq == last_post()->rq.seq && last_post()->rq.op == RF_OP_RESET &&
          !M.session && !C0.session_pers && rm_reg16(&M, RM_A_TAGADDR) == 7u,
          "a later address does not cancel a committed stop or get overwritten by it");
    CHECK(rm_try_mode(&M, 0u, 7u, 0x0403u, 1u), "select while request lane fills");
    B.cap[RF_LANE_REQ] = 0;
    rm_thread_poll(&M);
    CHECK(M.hold_seq && !M.console_seq, "start held");
    bw16(RM_A_TAGADDR, 2u);
    B.cap[RF_LANE_REQ] = (int)RF_MB_REQ_DEPTH;
    pump();
    CHECK(!M.console_seq && !M.session && !C0.session_pers && !M.hold_seq && rm_idle(&M) &&
          !m3_fake_busy_pin && !M.lent_win.seq, "held start cannot load the wrong record on retry");
}

static void test_mode_triggers(void)
{
    setup();
    /* tag Mode (flash slot) -> TAG_START {mode, rfconfig, tagaddr}, staging lent, abort seq-1 */
    bw16(RM_A_TAGADDR, 0x2000);
    bw16(RM_A_MODE, 0x0004);
    rm_thread_poll(&M);
    const posted_t *p = last_post();
    CHECK(p->rq.op == RF_OP_TAG_START && p->rq.a[0] == 0x0004 && p->rq.a[2] == 0x2000 && p->rq.p == g_win,
          "TAG_START");
    CHECK(B.n_abort == 1 && B.abort_upto == (uint16_t)(p->rq.seq - 1u), "Mode raises abort_upto = seq - 1");
    CHECK(m3_fake_busy_pin == 1, "BUSY while TAG_START outstanding (G-58)");
    /* window lent: a window write is dropped until done */
    uint32_t d0 = M.dropped;
    bw8(0x1000, 0x42);
    CHECK(M.dropped == d0 + 1 && g_win[0] == 0, "window write while lent dropped");
    pump();
    CHECK(C0.session_pers == 0x0004 && M.session == 1, "session running");
    bw8(0x1000, 0x42);
    CHECK(g_win[0] == 0x42, "window write after done");
    /* Reader Mode with a session -> TAG_STOP (field kept) */
    bw16(RM_A_MODE, 0x0100);
    pump();
    CHECK(last_post()->rq.op == RF_OP_TAG_STOP && M.session == 0 && C0.session_pers == 0, "TAG_STOP");
    /* G-1: 0x02tt accepted too */
    bw16(RM_A_MODE, 0x0207); pump();
    CHECK(last_post()->rq.op == RF_OP_TAG_START && last_post()->rq.a[0] == 0x0207, "0x02tt");
    /* FeliCa: Mode 0x0200 + RFConfig low 0x09 */
    bw16(RM_A_RFCONFIG, 0x0009); bw16(RM_A_MODE, 0x0200); pump();
    CHECK(last_post()->rq.op == RF_OP_TAG_START && last_post()->rq.a[1] == 0x0009, "FeliCa tag");
    /* FILE tag: TagAddr = record index, no slot alignment needed */
    bw16(RM_A_TAGADDR, 3); bw16(RM_A_MODE, 0x0404); pump();
    CHECK(last_post()->rq.op == RF_OP_TAG_START && last_post()->rq.a[0] == 0x0404 && last_post()->rq.a[2] == 3,
          "FILE tag record 3");
    /* misaligned slot address -> 0x0040 */
    int n = B.nlog;
    bw16(RM_A_MODE, 0x0001); pump();
    CHECK(st_now() == RM_ST_NOTEXEC, "misaligned slot -> 0x0040");
    CHECK(B.nlog == n || last_post()->rq.op == RF_OP_NOP, "no TAG_START for a misaligned slot");
    /* unsupported Mode -> 0x0040 */
    bw16(RM_A_TAGADDR, 0);
    static const uint16_t bad[] = { 0x0500, 0x000A, 0x0099, 0x0408, 0xFFFF, 0x0200 };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        bw16(RM_A_NFCSTATUS, 0);
        bw16(RM_A_RFCONFIG, 0x0000);
        bw16(RM_A_MODE, bad[i]); pump();
        CHECK(st_now() == RM_ST_NOTEXEC, "unsupported Mode %04X -> 0x0040", bad[i]);
    }
    /* Mode 0x0000 -> RESET + register reset (TagAddr kept) */
    bw16(RM_A_TAGADDR, 0x5000); bw16(RM_A_FWI, 0x33); bw16(RM_A_TXCRCEN, 1); bw8(RM_A_RFON, 1);
    { const uint8_t w[] = { 7, 1, 3, 2 }; bw(RM_A_TXLASTBIT, w, 4); }
    rf_status_publish(0x0001, 4);
    pump();
    bw16(RM_A_MODE, 0x0000); pump();
    CHECK(last_post()->rq.op == RF_OP_RESET, "Mode 0 -> RESET");
    CHECK(rm_reg16(&M, RM_A_FWI) == 9 && rm_reg16(&M, RM_A_TXCRCEN) == 0 && br8(RM_A_RFON) == 0 &&
          br8(RM_A_TXLASTBIT) == 0 && br8(RM_A_THRU) == 0 && br8(RM_A_EGT) == 0 && br8(RM_A_SLOT) == 0,
          "registers reset (X_InitI2cReg)");
    CHECK(rm_reg16(&M, RM_A_TAGADDR) == 0x5000, "TagAddr kept");
    CHECK(st_now() == 0, "NFCStatus reset");
    /* a Mode write aborts the earlier session only, not itself */
    setup();
    bw16(RM_A_MODE, 0x0004); rm_thread_poll(&M);
    uint16_t s1 = last_post()->rq.seq;
    bw16(RM_A_MODE, 0x0005); rm_thread_poll(&M);
    uint16_t s2 = last_post()->rq.seq;
    CHECK(B.abort_upto == (uint16_t)(s2 - 1u) && rf_seq_ge(B.abort_upto, s1) && !rf_seq_ge(B.abort_upto, s2),
          "second Mode aborts the first TAG_START only");
    pump();
    CHECK(C0.session_pers == 0x0005, "second session runs");
    /* Mode write leaves the tunnel */
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    CHECK(M.pn532_tunnel == 1, "tunnel on");
    bw16(RM_A_MODE, 0x0100); pump();
    CHECK(M.pn532_tunnel == 0, "Mode leaves the tunnel");
}

static void test_shortcuts(void)
{
    setup();
    for (uint16_t c = 1; c <= 0x0F; c++) {
        if (c >= 5 && c <= 8) continue;
        bw16(RM_A_NFCSTATUS, 0);
        int n = B.nlog;
        bw16(RM_A_SHORTCUT, c); pump();
        CHECK(st_now() == RM_ST_UNSUPPORTED && br16(RM_A_RXLEN) == 0, "Shortcut %04X -> 0x0041", c);
        CHECK(B.nlog == n, "answered locally (no core0 round trip) %04X", c);
    }
    static const uint16_t other[] = { 0x0000, 0x0010, 0x001F, 0x0021, 0x00FF, 0x8000 };
    for (unsigned i = 0; i < sizeof other / sizeof other[0]; i++) {
        bw16(RM_A_SHORTCUT, other[i]); pump();
        CHECK(st_now() == RM_ST_NOTEXEC, "Shortcut %04X -> 0x0040", other[i]);
    }
}

static void test_rfon(void)
{
    setup();
    struct { uint16_t mode; uint8_t v; uint32_t on; } cs[] = {
        { 0x0100, 1, 1 }, { 0x0300, 1, 1 }, { 0x0100, 0, 0 }, { 0x0100, 2, 0 }, { 0x0000, 1, 0 }, { 0x0004, 1, 0 },
    };
    bw16(RM_A_RFCONFIG, 0x0505);
    for (unsigned i = 0; i < sizeof cs / sizeof cs[0]; i++) {
        bw16(RM_A_MODE, cs[i].mode); pump();
        bw16(RM_A_RFCONFIG, 0x0505);
        bw8(RM_A_RFON, cs[i].v); pump();
        const posted_t *p = last_post();
        CHECK(p->rq.op == RF_OP_FIELD && p->rq.a[0] == cs[i].on && p->rq.a[1] == 0x05,
              "RFOn %u in Mode %04X -> FIELD %u", cs[i].v, cs[i].mode, cs[i].on);
    }
}

/* ======================================================================== EpWrite (§5.8) */
static void test_epwrite(void)
{
    setup();
    for (int i = 0; i < 4096; i++) g_win[i] = (uint8_t)(i * 7);
    bw16(RM_A_TAGADDR, 0x3000);
    /* by stored value, block write 0x0020-0x0029: RFOn (start) + EpWrite 1 (covered) */
    uint8_t blk[10] = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 1 };
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x20, false);
    for (int i = 0; i < 10; i++) rm_isr_write_byte(&M, blk[i], false);
    CHECK(m3_fake_busy_pin == 1, "early BUSY");
    rm_isr_stop(&M);
    rm_thread_poll(&M);
    CHECK(B.nlog == 1 && B.log[0].rq.op == RF_OP_FIELD && br8(RM_A_EPWRITE) == 1,
          "RFOn first; the EpWrite part waits for it (flash op behind I2C work)");
    c0_run(1); c1_rsp();
    rm_thread_poll(&M);
    CHECK(B.nlog == 2 && B.log[0].rq.op == RF_OP_FIELD && B.log[1].rq.op == RF_OP_SLOT_PROGRAM &&
          B.log[1].lane == RF_LANE_FLASH && B.log[1].rq.a[0] == 0x3000 && B.log[1].rq.p == g_win,
          "block write -> FIELD + SLOT_PROGRAM (flash lane)");
    CHECK(br8(RM_A_EPWRITE) == 1 && m3_fake_slot.ep_write == 1, "EpWrite reads 1 while running");
    CHECK(M.wait_flash == 1, "wait_flash");
    c0_run(1);                              /* flash lane first: SLOT_PROGRAM */
    CHECK(memcmp(C0.flash[3], g_win, 4096) == 0, "slot programmed");
    CHECK(br8(RM_A_EPWRITE) == 0, "EpWrite reads 0 once done (before the pop)");
    pump();
    CHECK(br8(RM_A_EPWRITE) == 0 && M.misc[9] == 0 && M.wait_flash == 0 && m3_fake_busy_pin == 0, "EpWrite 0");
    CHECK(st_now() == 0, "NFCStatus unchanged by EpWrite (S11 sets none)");
    /* writing EpWrite alone: start 0x0029 */
    int n = B.nlog;
    bw8(RM_A_EPWRITE, 1); pump();
    CHECK(B.nlog == n + 1 && last_post()->rq.op == RF_OP_SLOT_PROGRAM, "EpWrite 1 alone");
    /* misaligned TagAddr -> EpWrite 0, 0x0040 */
    bw16(RM_A_TAGADDR, 0x3800);
    n = B.nlog;
    bw8(RM_A_EPWRITE, 1); pump();
    CHECK(B.nlog == n && br8(RM_A_EPWRITE) == 0 && st_now() == RM_ST_NOTEXEC, "misaligned -> 0x0040, EpWrite 0");
    /* EpWrite 2: SLOT_LOAD, stays 2 */
    bw16(RM_A_TAGADDR, 0x3000);
    memset(g_win, 0, 4096);
    bw16(RM_A_NFCSTATUS, 0);
    bw8(RM_A_EPWRITE, 2);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SLOT_LOAD && last_post()->lane == RF_LANE_REQ && last_post()->rq.a[0] == 0x3000,
          "EpWrite 2 -> SLOT_LOAD");
    CHECK(br8(RM_A_EPWRITE) == 2, "reads 2 while loading");
    pump();
    CHECK(memcmp(g_win, C0.flash[3], 4096) == 0, "staging loaded");
    CHECK(br8(RM_A_EPWRITE) == 2 && M.misc[9] == 2, "EpWrite stays 2 (G-20)");
    /* other values: stored, no action */
    n = B.nlog;
    bw8(RM_A_EPWRITE, 5); pump();
    CHECK(B.nlog == n && br8(RM_A_EPWRITE) == 5, "EpWrite 5 stored, no action");
    bw8(RM_A_EPWRITE, 0); pump();
    CHECK(B.nlog == n && br8(RM_A_EPWRITE) == 0, "EpWrite 0 no action");
    /* a block covering 0x0029 with a non-trigger start (0x0025..): still EpWrite by value */
    { const uint8_t w[] = { 0, 0, 0, 0, 1 }; bw(0x0025, w, 5); }
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SLOT_PROGRAM, "covering block from 0x0025");
    pump();
    /* FILE mode: EpWrite 1 -> FILE_PROGRAM {mode, record index}, never a slot write */
    bw16(RM_A_TAGADDR, 2);
    bw16(RM_A_MODE, 0x0406); pump();
    n = B.nlog;
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    CHECK(B.nlog == n + 1 && last_post()->rq.op == RF_OP_FILE_PROGRAM && last_post()->lane == RF_LANE_FLASH &&
          last_post()->rq.a[0] == 0x0406 && last_post()->rq.a[1] == 2 && last_post()->rq.p == g_win,
          "FILE-mode EpWrite -> FILE_PROGRAM");
    pump();
    CHECK(br8(RM_A_EPWRITE) == 0, "FILE EpWrite back to 0");
    /* FILE mode EpWrite 2 -> SLOT_LOAD with the Mode (core0 reads the FAT record) */
    bw8(RM_A_EPWRITE, 2);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SLOT_LOAD && last_post()->rq.a[0] == 2 && last_post()->rq.a[1] == 0x0406,
          "FILE EpWrite 2");
    pump();
}

static void test_wait_flash(void)
{
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    g_win[0] = 0x5A;
    /* EpWrite 1, then Mode 0x0004 immediately: TAG_START only after the flash response */
    bw8(RM_A_EPWRITE, 1);
    bw16(RM_A_MODE, 0x0004);
    rm_thread_poll(&M);
    CHECK(B.nlog == 1 && B.log[0].rq.op == RF_OP_SLOT_PROGRAM, "only the flash op is posted");
    CHECK(B.n_abort == 0, "the Mode abort is raised only when the Mode request is posted");
    CHECK(m3_fake_busy_pin == 1, "BUSY");
    c0_run(1);
    rm_thread_poll(&M);
    CHECK(B.nlog == 1, "still held: the flash response is not popped yet");
    c1_rsp();
    rm_thread_poll(&M);
    CHECK(B.nlog == 2 && B.log[1].rq.op == RF_OP_TAG_START, "TAG_START after the flash response");
    CHECK(B.n_abort == 1 && B.abort_upto == (uint16_t)(B.log[1].rq.seq - 1u), "abort at post time");
    pump();
    CHECK(C0.flash[1][0] == 0x5A && C0.session_pers == 4, "new slot written, then loaded");
    /* request-lane triggers queued behind it keep their order */
    bw8(RM_A_EPWRITE, 1);
    bw16(RM_A_SHORTCUT, 0x0001);
    bw16(RM_A_MODE, 0x0100);
    pump();
    /* the Shortcut decodes after the flash response, when nothing is outstanding: published directly
     * (no NOP), then the Mode's TAG_STOP; the final status is the Shortcut's */
    CHECK(B.nlog == 4 && B.log[2].rq.op == RF_OP_SLOT_PROGRAM && B.log[3].rq.op == RF_OP_TAG_STOP,
          "order kept behind the flash op (%d %d)", B.log[2].rq.op, B.log[3].rq.op);
    CHECK(st_now() == RM_ST_UNSUPPORTED && m3_fake_busy_pin == 0, "0x0041 after the flash op");
    /* the reverse: an I2C flash op behind outstanding request-lane work waits for it (in-order
     * completion keeps seq_done monotonic; flash lane is popped first by core0) */
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); pump();
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);
    int nf = B.nlog;
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    CHECK(B.nlog == nf && m3_fake_busy_pin == 1, "EpWrite waits for the FIELD");
    c0_run(1); c1_rsp();
    rm_thread_poll(&M);
    CHECK(B.nlog == nf + 1 && last_post()->rq.op == RF_OP_SLOT_PROGRAM, "then posted");
    pump();
    CHECK(m3_fake_busy_pin == 0 && busy_consistent() && br8(RM_A_EPWRITE) == 0, "BUSY not stuck");
    /* flash_allowed gate (§4.1 rule 6): the trigger waits in txq with BUSY set */
    setup();
    B.flash_ok = false;
    bw8(RM_A_EPWRITE, 1);
    pump();
    CHECK(B.nlog == 0 && m3_fake_busy_pin == 1 && !rm_idle(&M), "held while flash not allowed, BUSY");
    CHECK(br8(RM_A_EPWRITE) == 1, "reads 1 while waiting");
    B.flash_ok = true;
    pump();
    CHECK(B.nlog == 1 && B.log[0].rq.op == RF_OP_SLOT_PROGRAM && m3_fake_busy_pin == 0 && br8(RM_A_EPWRITE) == 0,
          "posted once allowed");
    /* SettingsCtl 1 -> SETTINGS_SAVE (flash lane, shadow lent), then a held Mode */
    for (int i = 0; i < 32; i++) M.set_shadow[i] = (uint8_t)(0x10 + i);
    bw8(RM_A_SETCTL, 1);
    bw16(RM_A_MODE, 0x0004);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SETTINGS_SAVE && last_post()->lane == RF_LANE_FLASH &&
          last_post()->rq.p == M.set_shadow, "SETTINGS_SAVE");
    uint32_t d0 = M.dropped;
    bw8(RM_A_SET, 0xEE);
    CHECK(M.dropped == d0 + 1 && M.set_shadow[0] == 0x10, "shadow write while lent dropped");
    pump();
    CHECK(C0.settings_saves == 1 && C0.settings[31] == 0x2F && last_post()->rq.op == RF_OP_TAG_START,
          "saved, then the Mode");
    /* SettingsCtl 2 / 3 local through the backend hook */
    bw8(RM_A_SETCTL, 3); pump();
    CHECK(M.set_shadow[0] == 0xA0 && st_now() == RM_ST_DONE, "SettingsCtl 3 -> defaults, DONE");
    bw8(RM_A_SETCTL, 2); pump();
    CHECK(M.set_shadow[0] == 0x10 && st_now() == RM_ST_DONE, "SettingsCtl 2 -> reload");
    int n = B.nlog;
    bw8(RM_A_SETCTL, 9); pump();
    CHECK(B.nlog == n, "SettingsCtl 9: nothing");
}

/* ======================================================================== MF1 reader (§5.9) */
static void test_mf1_sequences(void)
{
    /* sequence 1: Mode 0x0300, RFConfig 0x0101, RFOn 1 (G-26, inf) */
    setup();
    bw16(RM_A_MODE, 0x0300); bw16(RM_A_RFCONFIG, 0x0101); bw8(RM_A_RFON, 1); pump();
    CHECK(C0.field_on == 1, "RFOn in Mode 0x0300 turns the field on");
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(nlog_op(RF_OP_MF1) == 1 && C0.last_mf1[0] == 0x26, "data -> RF_OP_MF1");
    CHECK(st_now() == RM_ST_DONE && br16(RM_A_RXLEN) == 8, "activate DONE, 8 bytes");
    uint8_t b[8];
    br(RM_A_DATA, b, 8);
    CHECK(b[0] == 0x04 && b[2] == 0x08 && b[3] == 4 && b[4] == 0xDE, "ATQA SAK uid_len UID");
    { const uint8_t w[] = { 0x60, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF }; bw(RM_A_DATA, w, 8); }
    pump();
    CHECK(st_now() == RM_ST_AUTHOK && C0.last_mf1[1] == 0x04, "auth -> AUTHOK");
    /* sequence 2: Mode 0x0100, RFConfig 0x0101, RFOn 1, then Mode 0x0300 keeps the field */
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); bw8(RM_A_RFON, 1); pump();
    bw16(RM_A_MODE, 0x0300); pump();
    CHECK(C0.field_on == 1 && nlog_op(RF_OP_FIELD) == 1 && nlog_op(RF_OP_TAG_STOP) == 0, "field kept");
    bw8(RM_A_DATA, 0x52); pump();
    CHECK(st_now() == RM_ST_DONE, "WUPA in MF1 mode DONE");
    /* sequence 2 back to back: Mode 0x0300 decoded while the FIELD is still queued (S11 sets no BUSY for
     * RFOn, so S11-style hosts do not wait). With no session the Mode write aborts nothing. */
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); pump();
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);
    bw16(RM_A_MODE, 0x0300);
    rm_thread_poll(&M);
    CHECK(B.n_abort == 0, "Reader -> MF1 Mode with no session raises no abort");
    pump();
    CHECK(C0.field_on == 1 && nlog_op(RF_OP_FIELD) == 1, "back-to-back: the queued FIELD still runs");
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(st_now() == RM_ST_DONE && br16(RM_A_RXLEN) == 8, "back-to-back: MF1 activate DONE (%04X)", st_now());
    /* without RFOn: TIMEOUT */
    setup();
    bw16(RM_A_MODE, 0x0300); pump();
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(st_now() == RM_ST_TIMEOUT, "field off -> TIMEOUT");
    { const uint8_t w[] = { 0x30, 0x04 }; bw(RM_A_DATA, w, 2); }
    pump();
    CHECK(st_now() == RM_ST_TIMEOUT, "read with field off -> TIMEOUT");
}

/* ======================================================================== data port (§5.4 row) */
static void test_data_rows(void)
{
    setup();
    /* default Mode: 0x0040 (G-27) */
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(st_now() == RM_ST_NOTEXEC && B.nlog == 0, "data in Mode 0 -> 0x0040");
    /* tag Mode: 0x0040 */
    bw16(RM_A_MODE, 0x0004); pump();
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(st_now() == RM_ST_NOTEXEC, "data in tag Mode -> 0x0040");
    /* unbuilt reader profile -> 0x4040 locally */
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0201); pump();
    int n = B.nlog;
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(st_now() == RM_ST_PARAM && B.nlog == n, "14A 212k -> 0x4040");
    bw16(RM_A_RFCONFIG, 0x0B0B); pump();
    bw8(RM_A_DATA, 0x26); pump();
#if defined(RF2040_HAVE_ISO15693) && RF2040_HAVE_ISO15693
    CHECK(nlog_op(RF_OP_XFER) == 1, "15693 built");
#else
    CHECK(st_now() == RM_ST_PARAM, "15693 not built (RF2040_HAVE_ISO15693 0) -> 0x4040");
#endif
    /* job fields from the registers: 14B EGT clamp, FeliCa slot only with bit2, 15693 eof */
    bw16(RM_A_RFCONFIG, 0x0505); bw16(RM_A_TXCRCEN, 0x0002); bw8(RM_A_EGT, 9); bw16(RM_A_FWI, 7); pump();
    bw8(RM_A_RFON, 1); pump();
    { const uint8_t w[] = { 0x05, 0x00, 0x08 }; bw(RM_A_DATA, w, 3); }
    pump();
    CHECK(C0.last_job.proto == RF_RD_14B && C0.last_job.egt == 6 && C0.last_job.fwi == 7 &&
          C0.last_job.flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && C0.last_job.tx_len == 3, "14B job");
    bw16(RM_A_RFCONFIG, 0x0909); bw8(RM_A_SLOT, 3); bw16(RM_A_TXCRCEN, 0x0004); pump();
    { const uint8_t w[] = { 0x00, 0xFF, 0xFF, 0x01, 0x00 }; bw(RM_A_DATA, w, 5); }
    pump();
    CHECK(C0.last_job.proto == RF_RD_FELICA212 && C0.last_job.slot == 3, "FeliCa slot with bit2");
    bw16(RM_A_TXCRCEN, 0); pump();
    { const uint8_t w[] = { 0x00 }; bw(RM_A_DATA, w, 1); }
    pump();
    CHECK(C0.last_job.slot == 0, "FeliCa slot 0 without bit2");
    /* 14A FWI > 255: explicit window */
    bw16(RM_A_RFCONFIG, 0x0101); bw16(RM_A_TXCRCEN, 1); bw16(RM_A_FWI, 0x1000); pump();
    bw8(RM_A_DATA, 0x30); pump();
    CHECK(C0.last_job.fwi == 255 && C0.last_job.wait_nfc == nfc_window_14a(0x1000, true, 0), "FWI 0x1000");
    bw16(RM_A_FWI, 0xFFFF); pump();
    bw8(RM_A_DATA, 0x30); pump();
    CHECK(C0.last_job.wait_nfc == NFC_ENGINE_CAP_NFC, "FWI FFFF -> cap");
    bw16(RM_A_FWI, 200); pump();
    bw8(RM_A_DATA, 0x30); pump();
    CHECK(C0.last_job.fwi == 200 && C0.last_job.wait_nfc == 0, "FWI 200 rule");
    /* RxCrcEn high byte -> RAW_PAR */
    bw16(RM_A_RXCRCEN, 0x0100); pump();
    bw8(RM_A_DATA, 0x30); pump();
    CHECK(C0.last_job.flags == (RF_XF_TX_CRC | RF_XF_RX_RAW_PAR), "RxCrcEn bits 8-15");
    /* <= 256 bytes: excess dropped and counted (G-9) */
    uint8_t big[300];
    for (int i = 0; i < 300; i++) big[i] = (uint8_t)i;
    uint32_t d0 = M.dropped;
    bw(RM_A_DATA, big, 300); pump();
    CHECK(C0.last_job.tx_len == 256 && C0.last_tx[255] == 255 && M.dropped == d0 + 1, "data port 256 max");
}

/* ======================================================================== sniff (§5.7, §8.3) */
static void test_sniff(void)
{
    setup();
    bw16(RM_A_TAGADDR, 2);
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SNIFF_START && last_post()->rq.a[0] == 6 && last_post()->rq.a[1] == 2,
          "SNIFF_START tag-off");
    CHECK(rm_reg16(&M, RM_A_MODE) == 0x0404 && br16(RM_A_MODE) == 0x0404, "Mode := 0x0404 mirrored");
    pump();
    CHECK(m3_fake_slot.busy_hold == 1 && (st_now() & 0x8000u) && m3_fake_busy_pin == 1, "BUSY held");
    /* fetch row: byte 0 == 0x00 */
    bw8(RM_A_DATA, 0x00);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SNIFF_FETCH && last_post()->rq.p == M.rx && last_post()->rq.a[0] == 256,
          "SNIFF_FETCH into the data port");
    pump();
    CHECK(br16(RM_A_RXLEN) == 40, "RxLen = bytes (host polls RxLen, not BUSY)");
    uint8_t b[4];
    br(RM_A_DATA, b, 4);
    CHECK(b[0] == 0x80 && b[3] == 0x83, "records");
    bw8(RM_A_DATA, 0x00); pump();
    CHECK(br16(RM_A_RXLEN) == 0, "none pending -> 0");
    /* data byte 0 != 0 in a sniff: 0x0040 */
    bw8(RM_A_DATA, 0x01); pump();
    CHECK((st_now() & 0x7FFFu) == RM_ST_NOTEXEC, "non-fetch data in a sniff -> 0x0040");
    /* quit: SNIFF_STOP, abort the session (seq - 1), Mode 0, DONE, hold released */
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF_Q);
    rm_thread_poll(&M);
    const posted_t *p = last_post();
    CHECK(p->rq.op == RF_OP_SNIFF_STOP && p->rq.a[0] == 8 && B.abort_upto == (uint16_t)(p->rq.seq - 1u),
          "SNIFF_STOP + abort");
    CHECK(rm_reg16(&M, RM_A_MODE) == 0, "Mode := 0");
    pump();
    CHECK(st_now() == RM_ST_DONE && m3_fake_busy_pin == 0, "DONE, BUSY released");
    /* after the quit a data 0x00 is no fetch */
    bw8(RM_A_DATA, 0x00); pump();
    CHECK(st_now() == RM_ST_NOTEXEC && nlog_op(RF_OP_SNIFF_FETCH) == 2, "no fetch after quit");
    /* tag-on sniff + quit 0x0007 */
    if (rf_sniff_mode_built(RM_SC_TAGONSNIFF)) {
        bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF); pump();
        CHECK(last_post()->rq.op == RF_OP_SNIFF_START && last_post()->rq.a[0] == 5, "tag-on");
    } else {
        /* M3-S6 review fix (D-S6.7, ratio 10): 0x0041 locally, nothing posted, no Mode mirror */
        bw16(RM_A_MODE, 0x0100); pump();
        const int n0 = B.nlog;
        bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF); pump();
        CHECK(st_now() == RM_ST_UNSUPPORTED && B.nlog == n0 && nlog_op(RF_OP_SNIFF_START) == 1 &&
              rm_reg16(&M, RM_A_MODE) == 0x0100 && M.sniff == 0,
              "deferred tag-on: 0x0041 locally, not posted, Mode kept (%04X, Mode %04X)", st_now(),
              rm_reg16(&M, RM_A_MODE));
    }
    bw16(RM_A_SHORTCUT, RM_SC_TAGONSNIFF_Q); pump();
    CHECK(last_post()->rq.op == RF_OP_SNIFF_STOP && last_post()->rq.a[0] == 7 && st_now() == RM_ST_DONE, "quit 7");
}

/* ======================================================================== tunnel (§5.7, §6.2) */
static void test_tunnel(void)
{
    setup();
    rf_status_publish(0x0001, 0x0033);
    /* the bus master sets its pointer to RxLen (address-only write) ... */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x12, false);
    rm_isr_stop(&M);
    /* ... a CDC host's WriteRegister RFConfig 0x0505 (00 08 05, 00 09 05) and ReadRegister run on the
     * tunnel cursor in between ... */
    rm_cursor_t c = { 0 };
    c.addr = RM_A_RFCONFIG; c.idx = 0; c.flags = 0;
    rm_write_at(&M, &c, 0x05);
    rm_write_at(&M, &c, 0x05);
    rm_commit_at(&M, &c, RM_A_RFCONFIG, 2);
    rm_thread_poll(&M);
    CHECK(rm_reg16(&M, RM_A_RFCONFIG) == 0x0505, "work mode via the tunnel (T5.3)");
    rm_cursor_t r = { .addr = RM_A_RFCONFIG };
    uint8_t lo = rm_read_at(&M, &r), hi = rm_read_at(&M, &r);
    CHECK(lo == 0x05 && hi == 0x05, "tunnel read back");
    /* ... and the master's read still comes from RxLen */
    uint8_t b[2];
    br_cur(b, 2);
    CHECK(b[0] == 0x33 && b[1] == 0x00, "bus cursor isolated from the tunnel cursor");
    CHECK(M.bus.addr == RM_A_RXLEN, "bus address untouched");
    /* tunnel read of NFCStatus takes a fresh value */
    rf_status_publish(0x4000, 0);
    rm_cursor_t s = { .addr = RM_A_NFCSTATUS };
    CHECK(rm_read_at(&M, &s) == 0x00 && rm_read_at(&M, &s) == 0x40, "tunnel NFCStatus");
    /* a tunnel write to a trigger address fires it: Mode 0x0100 (00 04 00, 00 05 01), RFOn 1 */
    rm_cursor_t w = { .addr = RM_A_MODE };
    rm_write_at(&M, &w, 0x00); rm_write_at(&M, &w, 0x01);
    rm_commit_at(&M, &w, RM_A_MODE, 2);
    rm_thread_poll(&M);
    w.addr = RM_A_RFON; w.idx = 0;
    rm_write_at(&M, &w, 0x01);
    rm_commit_at(&M, &w, RM_A_RFON, 1);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_FIELD && last_post()->rq.a[0] == 1 && last_post()->rq.a[1] == 5,
          "tunnel RFOn fires FIELD 14B");
    pump();
    /* a tunnel write during an open bus write does not disturb it */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x0A, false);
    rm_isr_write_byte(&M, 0x21, false);
    w.addr = RM_A_EGT; w.idx = 0;
    rm_write_at(&M, &w, 4);
    rm_commit_at(&M, &w, RM_A_EGT, 1);
    rm_isr_write_byte(&M, 0x00, false);
    rm_isr_stop(&M);
    CHECK(rm_reg16(&M, RM_A_FWI) == 0x0021 && br8(RM_A_EGT) == 4, "interleaved bus + tunnel writes");
    /* Shortcut 0x0020: the I2C tunnel; local and core0 PN532 commands */
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    CHECK(M.pn532_tunnel == 1 && st_now() == RM_ST_DONE, "tunnel entered");
    int n = B.nlog;
    { const uint8_t q[] = { 0xD4, 0x02 }; bw(RM_A_DATA, q, 2); }
    pump();
    CHECK(B.nlog == n && st_now() == RM_ST_PN532_DONE && br16(RM_A_RXLEN) == 6, "GetFirmwareVersion local");
    uint8_t a[6];
    br(RM_A_DATA, a, 6);
    CHECK(a[0] == 0xD5 && a[1] == 0x03 && a[2] == 0x32, "answer body in the data port");
    { const uint8_t q[] = { 0xD4, 0x4A, 0x01, 0x00 }; bw(RM_A_DATA, q, 4); }
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_PN532, "InListPassiveTarget -> RF_OP_PN532");
    const rf_pn532_job_t *pj = last_post()->rq.p;
    CHECK(pj->n == 4 && pj->in == M.tx && pj->out == M.rx && pj->out_max == 256, "PN532 job");
    pump();
    CHECK(st_now() == RM_ST_PN532_DONE && br16(RM_A_RXLEN) == 3 && C0.n_pn532 == 1, "PN532 answer");
    /* no pn532_t -> 0x0040 */
    rm_set_tunnel_pn(&M, NULL);
    { const uint8_t q[] = { 0xD4, 0x4A }; bw(RM_A_DATA, q, 2); }
    pump();
    CHECK(st_now() == RM_ST_NOTEXEC, "tunnel without instance -> 0x0040");
    /* tunnel data writes respect the lend */
    rm_set_tunnel_pn(&M, (struct pn532 *)&g_pn_dummy);
    { const uint8_t q[] = { 0xD4, 0x4A }; bw(RM_A_DATA, q, 2); }
    rm_thread_poll(&M);
    uint32_t d0 = M.dropped;
    rm_cursor_t t = { .addr = RM_A_DATA };
    rm_write_at(&M, &t, 0x77);
    rm_commit_at(&M, &t, RM_A_DATA, 1);
    CHECK(M.dropped == d0 + 1 && M.tx[0] == 0xD4, "tunnel data write while lent dropped");
    pump();
}

/* ======================================================================== local completions (§3.2) */
static void test_local_order(void)
{
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101);
    bw8(RM_A_RFON, 1); pump();
    bw8(RM_A_TXLASTBIT, 7);
    /* an XFER outstanding, then an unsupported Shortcut: its 0x0041 must land after the XFER's DONE */
    bw8(RM_A_DATA, 0x26);
    rm_thread_poll(&M);
    bw16(RM_A_SHORTCUT, 0x0003);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_NOP && last_post()->rq.a[0] == RM_ST_UNSUPPORTED, "NOP posted behind it");
    CHECK(B.n_local == 0, "not published directly");
    c0_run(1);                               /* XFER publishes DONE */
    CHECK((m3_fake_nfc_read() & 0x7FFFu) == RM_ST_DONE && m3_fake_busy_pin == 1, "XFER result, still BUSY");
    c0_run(1);                               /* NOP publishes 0x0041 */
    c1_rsp();
    CHECK(st_now() == RM_ST_UNSUPPORTED && m3_fake_busy_pin == 0, "0x0041 lands last");
    /* with nothing outstanding the same Shortcut publishes at once */
    int n = B.nlog;
    bw16(RM_A_NFCSTATUS, 0);
    bw16(RM_A_SHORTCUT, 0x0004);
    rm_thread_poll(&M);
    CHECK(B.nlog == n && B.n_local >= 1 && st_now() == RM_ST_UNSUPPORTED, "direct when quiet");
    /* unsupported Mode behind a FIELD */
    bw8(RM_A_RFON, 0);
    bw16(RM_A_MODE, 0x0077);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_NOP && last_post()->rq.a[0] == RM_ST_NOTEXEC, "Mode 0x0040 as NOP");
    pump();
    CHECK(st_now() == RM_ST_NOTEXEC, "0x0040 after the FIELD");
}

/* ======================================================================== lanes, txq, coalescing */
static void test_lane_full(void)
{
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); pump();
    B.cap[RF_LANE_REQ] = 0;                  /* lane full */
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);
    CHECK(B.nlog == 0 && B.n_post_fail == 1, "post refused");
    CHECK(m3_fake_slot.i2c_posted == m3_fake_slot.seq_done[RF_SRC_I2C], "busy_undo restored i2c_posted");
    CHECK(m3_fake_busy_pin == 1, "BUSY early kept while the trigger is held");
    uint16_t held = M.hold_seq;
    rm_thread_poll(&M);
    CHECK(B.n_post_fail == 2 && M.hold_seq == held, "retry keeps the seq");
    B.cap[RF_LANE_REQ] = 8;
    pump();
    CHECK(B.nlog == 1 && B.log[0].rq.seq == held && C0.field_on == 1 && m3_fake_busy_pin == 0, "posted later");
    /* a burnt seq never leaves BUSY stuck: hold, then a local completion path */
    B.cap[RF_LANE_REQ] = 0;
    bw16(RM_A_SHORTCUT, 0x0001);             /* quiet -> direct, no seq */
    rm_thread_poll(&M);
    CHECK(st_now() == RM_ST_UNSUPPORTED, "direct");
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);                      /* seq allocated, post fails */
    B.cap[RF_LANE_REQ] = 8;
    pump();
    CHECK(m3_fake_busy_pin == 0 && busy_consistent(), "not stuck");
    /* a seq burnt by a hold whose decision changes (TAG_STOP held, then the session's TAG_START fails,
     * so the retry posts nothing): a later failed post must restore i2c_posted to the last seq that
     * was really posted, not to its own seq - 1 */
    setup();
    C0.fail_tag_start = 1;
    bw16(RM_A_MODE, 0x0004);
    rm_thread_poll(&M);                      /* TAG_START posted (seq 1), not run yet */
    B.cap[RF_LANE_REQ] = 1;                  /* lane now full */
    bw16(RM_A_MODE, 0x0100);
    rm_thread_poll(&M);                      /* TAG_STOP: seq 2 allocated, post refused, held */
    CHECK(M.hold_seq == 2 && B.n_post_fail == 1, "TAG_STOP held with seq 2");
    c0_run(1); c1_rsp();                     /* TAG_START fails -> no session */
    CHECK(M.session == 0, "session gone");
    B.cap[RF_LANE_REQ] = 0;
    rm_thread_poll(&M);                      /* retry: no session -> nothing to post; seq 2 burnt */
    CHECK(M.hold_seq == 0 && M.txq_head == M.txq_tail, "Mode decoded without a post");
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);                      /* FIELD: seq 3, refused */
    CHECK(m3_fake_slot.i2c_posted == 1 && m3_fake_slot.seq_done[RF_SRC_I2C] == 1,
          "undo restores the last posted seq (%u/%u)", m3_fake_slot.i2c_posted, m3_fake_slot.seq_done[0]);
    B.cap[RF_LANE_REQ] = 8;
    pump();
    CHECK(m3_fake_busy_pin == 0 && busy_consistent() && nlog_op(RF_OP_FIELD) == 1 && C0.field_on == 1,
          "FIELD posted later, BUSY clean");
    /* txq overflow: 17 trigger writes without a thread pass */
    setup();
    for (int i = 0; i < 20; i++) bw16(RM_A_SHORTCUT, 0x0001);
    CHECK(M.lost == 4 && M.dropped >= 4, "4 lost (%u)", (unsigned)M.lost);
    pump();
    CHECK(st_now() == RM_ST_UNSUPPORTED || st_now() == RM_ST_NOTEXEC, "status");
    CHECK(M.lost_seen == M.lost, "loss reported");
    /* the loss report itself is 0x0040 */
    setup();
    for (int i = 0; i < 17; i++) bw16(RM_A_MODE, 0x0100);
    pump();
    CHECK(st_now() == RM_ST_NOTEXEC && m3_fake_busy_pin == 0, "lost -> 0x0040, early released");
}

static void test_coalesced(void)
{
    setup();
    rf_status_publish(0x2000, 0);
    /* two writes, the first STOP never processed (sticky STOP_DET): FIRST_DATA_BYTE commits */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x10, false);
    rm_isr_write_byte(&M, 0x00, false); rm_isr_write_byte(&M, 0x00, false);
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x04, false);
    rm_isr_write_byte(&M, 0x04, false); rm_isr_write_byte(&M, 0x00, false);
    rm_isr_stop(&M);
    CHECK((uint8_t)(M.txq_head - M.txq_tail) == 2, "both committed");
    rm_thread_poll(&M);
    CHECK(B.n_clear >= 1 && last_post()->rq.op == RF_OP_TAG_START, "clear, then Mode, in order");
    pump();
    /* RD_REQ commits a pending write (RESTART after data) */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x14, false);
    rm_isr_write_byte(&M, 0x02, false); rm_isr_write_byte(&M, 0x00, false);
    rm_isr_restart(&M);
    uint8_t v = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
    CHECK(v == 0x02 && (uint8_t)(M.txq_head - M.txq_tail) == 1, "implicit STOP at RD_REQ; read from the start");
    pump();
    CHECK(st_now() == RM_ST_UNSUPPORTED, "Shortcut 2 decoded");
    /* address-only write: pointer set, no trigger (G-32) */
    int n = B.nlog;
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x04, false);
    rm_isr_stop(&M);
    pump();
    CHECK(B.nlog == n && M.txq_head == M.txq_tail && m3_fake_busy_pin == 0, "address only: no trigger");
    /* a stray byte without an address is ignored */
    uint32_t d0 = M.dropped;
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x55, false);
    rm_isr_stop(&M);
    CHECK(M.dropped == d0 + 1, "stray byte counted");
}

static void test_abort_response(void)
{
    /* an aborted request still unlends its buffers */
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); bw8(RM_A_RFON, 1); pump();
    bw8(RM_A_DATA, 0x26);
    rm_thread_poll(&M);
    bw16(RM_A_MODE, 0x0100);                 /* aborts the XFER (every Mode write raises the abort) */
    rm_thread_poll(&M);
    pump();
    CHECK(M.lent_tx.seq == 0 && M.lent_rx.seq == 0, "aborted response unlent the buffers");
    CHECK(m3_fake_busy_pin == 0, "BUSY released after the abort");
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(nlog_op(RF_OP_XFER) == 2, "next data write accepted");
}

/* ======================================================================== review fixes (§15.3) */
static void test_late_decode(void)
{
    /* a trigger held behind EpWrite 1 (wait_flash, 51-448 ms) while the host keeps writing: the Mode 0
     * register reset happens at its commit, in bus order, so later register writes survive */
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);                          /* SLOT_PROGRAM posted; the park keeps serving I2C */
    bw16(RM_A_FWI, 0x0033);
    bw16(RM_A_MODE, 0x0000);
    CHECK(rm_reg16(&M, RM_A_FWI) == 9, "Mode 0 resets the registers at its commit");
    bw16(RM_A_RFCONFIG, 0x0101);
    bw16(RM_A_MODE, 0x0100);
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);
    CHECK(B.nlog == 1, "all held behind the flash op");
    pump();
    CHECK(rm_reg16(&M, RM_A_MODE) == 0x0100 && rm_reg16(&M, RM_A_RFCONFIG) == 0x0101 && br8(RM_A_RFON) == 1,
          "late Mode 0 decode leaves later writes (Mode %04X RFConfig %04X RFOn %u)", rm_reg16(&M, RM_A_MODE),
          rm_reg16(&M, RM_A_RFCONFIG), br8(RM_A_RFON));
    CHECK(nlog_op(RF_OP_RESET) == 1 && C0.field_on == 1, "RESET, then the field on");
    bw8(RM_A_TXLASTBIT, 7);
    bw8(RM_A_DATA, 0x26); pump();
    CHECK(st_now() == RM_ST_DONE && br16(RM_A_RXLEN) == 2, "REQA after the late decode (%04X)", st_now());
    /* the sniff Shortcuts' Mode mirror likewise: sniff, quit, then Mode 0x0100, all held */
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF);
    CHECK(rm_reg16(&M, RM_A_MODE) == RM_MODE_SNIFF, "sniff Mode mirror at the commit");
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF_Q);
    CHECK(rm_reg16(&M, RM_A_MODE) == 0, "quit Mode mirror at the commit");
    bw16(RM_A_MODE, 0x0100);
    bw16(RM_A_RFCONFIG, 0x0101);
    bw8(RM_A_RFON, 1);
    pump();
    CHECK(rm_reg16(&M, RM_A_MODE) == 0x0100 && C0.field_on == 1 && nlog_op(RF_OP_SNIFF_START) == 1 &&
          nlog_op(RF_OP_SNIFF_STOP) == 1, "late sniff decode leaves the later Mode (%04X, field %d)",
          rm_reg16(&M, RM_A_MODE), C0.field_on);
    /* a held sniff start followed by a Mode write: the Mode write wins in the image */
    setup();
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF);
    bw16(RM_A_MODE, 0x0100);
    pump();
    CHECK(rm_reg16(&M, RM_A_MODE) == 0x0100 && last_post()->rq.op == RF_OP_TAG_STOP, "sniff then Mode");
    CHECK(M.sniff == 0 && m3_fake_busy_pin == 0, "sniff stopped, hold released");
}

/* ======================================================================== final-review fixes (§15.20) */
static int nlog_after(int from, uint8_t op)
{
    int n = 0;
    for (int i = from; i < B.nlog; i++) n += B.log[i].rq.op == op;
    return n;
}
/* Shortcut 0x0020, then a tunnel InListPassiveTarget that never ends; returns its seq */
static uint16_t tun_endless(void)
{
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    C0.pn_endless = 1;
    { const uint8_t w[] = { 0xD4, 0x4A, 0x01, 0x03, 0x00 }; bw(RM_A_DATA, w, 5); }
    pump();
    const posted_t *p = last_post();
    CHECK(p->rq.op == RF_OP_PN532 && C0.cont_on && M.tun_seq == p->rq.seq && m3_fake_busy_pin == 1,
          "tunnel InList runs as an endless continuation");
    return p->rq.seq;
}

static void test_tunnel_abort(void)
{
    /* fix 1: EpWrite 1 behind the endless tunnel command aborts exactly that command, then posts */
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    uint16_t pn = tun_endless();
    int a0 = B.n_abort, l0 = B.nlog;
    for (int i = 0; i < 4096; i++) g_win[i] = 0x3C;
    bw8(RM_A_EPWRITE, 1);
    pump();
    CHECK(B.n_abort > a0 && B.abort_upto == pn, "EpWrite 1 raised abort_upto = the tunnel seq (%u, %u)",
          B.abort_upto, pn);
    CHECK(C0.n_cont_aborted == 1 && !C0.cont_on && M.tun_seq == 0, "the continuation ended aborted");
    CHECK(nlog_after(l0, RF_OP_SLOT_PROGRAM) == 1 && C0.flash[1][7] == 0x3C && br8(RM_A_EPWRITE) == 0,
          "then the slot program ran");
    CHECK(m3_fake_busy_pin == 0 && rm_idle(&M), "BUSY released, nothing held");
    bw16(RM_A_MODE, 0x0000); pump();
    CHECK(m3_fake_busy_pin == 0 && rm_idle(&M), "Mode 0 after it completes");
    /* SettingsCtl 1 likewise */
    setup();
    pn = tun_endless();
    a0 = B.n_abort;
    bw8(RM_A_SETCTL, 1);
    pump();
    CHECK(B.n_abort > a0 && B.abort_upto == pn && C0.settings_saves == 1 && m3_fake_busy_pin == 0,
          "SettingsCtl 1 aborts the tunnel command, then saves");
    /* ordering: an earlier one-shot I2C op still outstanding is never aborted; the flash trigger waits
     * for it (bounded) and aborts the tunnel command only once that is the oldest outstanding request */
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    C0.pn_endless = 1;
    bw8(RM_A_RFON, 1);                            /* FIELD (off: no reader Mode), not run yet */
    { const uint8_t w[] = { 0xD4, 0x4A, 0x01, 0x03, 0x00 }; bw(RM_A_DATA, w, 5); }
    rm_thread_poll(&M);
    CHECK(B.nlog >= 2 && B.log[B.nlog - 2].rq.op == RF_OP_FIELD && last_post()->rq.op == RF_OP_PN532,
          "FIELD then PN532 posted, core0 has run neither");
    pn = last_post()->rq.seq;
    a0 = B.n_abort;
    const int ex0 = C0.executed;
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    CHECK(B.n_abort == a0, "EpWrite 1 held, no abort while the earlier FIELD is outstanding");
    CHECK(c0_run(1) == 1 && C0.executed == ex0 + 1, "core0 runs the FIELD (not aborted)");
    c1_rsp();
    rm_thread_poll(&M);
    CHECK(B.n_abort > a0 && B.abort_upto == pn, "now the tunnel command alone is aborted (%u, %u)", B.abort_upto, pn);
    pump();
    CHECK(C0.n_pn532 == 0 && nlog_op(RF_OP_SLOT_PROGRAM) == 1 && m3_fake_busy_pin == 0,
          "the tunnel command skipped at its pop, then the slot program, BUSY released");
    /* a tunnel command queued but not run yet when the flash trigger arrives: the host's next command
     * aborts it too (as a new frame does on UART / CDC, §3.1); core0 skips it at the pop */
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    { const uint8_t w[] = { 0xD4, 0x4A, 0x01, 0x03, 0x00 }; bw(RM_A_DATA, w, 5); }
    rm_thread_poll(&M);
    pn = last_post()->rq.seq;
    a0 = B.n_abort;
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    CHECK(B.n_abort == a0 + 1 && B.abort_upto == pn, "queued tunnel command: aborted by the held flash trigger");
    pump();
    CHECK(C0.n_pn532 == 0 && nlog_op(RF_OP_SLOT_PROGRAM) == 1 && m3_fake_busy_pin == 0,
          "skipped at the pop, then the slot program");
    /* a tunnel command answered before the flash trigger: nothing to abort */
    setup();
    bw16(RM_A_TAGADDR, 0x1000);
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    { const uint8_t w[] = { 0xD4, 0x4A, 0x01, 0x03, 0x00 }; bw(RM_A_DATA, w, 5); }
    pump();
    CHECK(M.tun_seq == 0 && C0.n_pn532 == 1 && st_now() == RM_ST_PN532_DONE, "tunnel command answered");
    a0 = B.n_abort;
    bw8(RM_A_EPWRITE, 1);
    pump();
    CHECK(B.n_abort == a0 && nlog_op(RF_OP_SLOT_PROGRAM) == 1 && m3_fake_busy_pin == 0,
          "answered tunnel command: EpWrite 1 aborts nothing (abort count +%d)", B.n_abort - a0);

    /* fix 2: Mode 0x0100 / 0x0300 leave the tunnel and abort its command alone; no TAG_STOP without a session */
    static const uint16_t modes[2] = { RM_MODE_READER, RM_MODE_MF1RD };
    for (int k = 0; k < 2; k++) {
        setup();
        pn = tun_endless();
        a0 = B.n_abort; l0 = B.nlog;
        bw16(RM_A_MODE, modes[k]);
        rm_thread_poll(&M);
        CHECK(B.n_abort == a0 + 1 && B.abort_upto == pn && B.nlog == l0 && M.pn532_tunnel == 0,
              "Mode %04X: abort_upto = the tunnel seq only, nothing posted", modes[k]);
        pump();
        CHECK(C0.n_cont_aborted == 1 && m3_fake_busy_pin == 0, "Mode %04X: the continuation ended, BUSY off", modes[k]);
        bw16(RM_A_RFCONFIG, 0x0101); bw8(RM_A_RFON, 1); pump();
        CHECK(C0.field_on == 1 && m3_fake_busy_pin == 0, "Mode %04X: RFOn runs after it", modes[k]);
    }
    /* Mode 0x0100 with an earlier one-shot outstanding: held (no abort) until that completed */
    setup();
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    C0.pn_endless = 1;
    bw16(RM_A_TAGADDR, 0x2000);
    bw8(RM_A_EPWRITE, 2);                         /* SLOT_LOAD, not run yet */
    { const uint8_t w[] = { 0xD4, 0x4A, 0x01, 0x03, 0x00 }; bw(RM_A_DATA, w, 5); }
    rm_thread_poll(&M);
    pn = last_post()->rq.seq;
    a0 = B.n_abort;
    bw16(RM_A_MODE, RM_MODE_READER);
    rm_thread_poll(&M);
    CHECK(B.n_abort == a0 && !rm_idle(&M), "Mode 0x0100 held while the SLOT_LOAD is outstanding");
    c0_run(1); c1_rsp(); rm_thread_poll(&M);
    CHECK(B.n_abort == a0 + 1 && B.abort_upto == pn, "then it aborts the tunnel command alone");
    pump();
    CHECK(C0.n_pn532 == 0 && nlog_op(RF_OP_SLOT_LOAD) == 1 && C0.executed == 1 && m3_fake_busy_pin == 0 &&
          rm_idle(&M), "SLOT_LOAD ran, the tunnel command skipped at its pop (pn532 %d, executed %d, busy %d, idle %d)",
          C0.n_pn532, C0.executed, m3_fake_busy_pin, (int)rm_idle(&M));
    /* a session and the tunnel: TAG_STOP aborts up to the newer of the two seqs */
    setup();
    bw16(RM_A_MODE, 0x0201); pump();
    const uint16_t ss = M.sess_seq;
    pn = tun_endless();
    CHECK(M.session == 1 && rf_seq_gt(pn, ss), "session (seq %u), then the tunnel command (seq %u)", ss, pn);
    bw16(RM_A_MODE, RM_MODE_READER);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_TAG_STOP && B.abort_upto == pn, "TAG_STOP with abort_upto = %u (%u)", pn,
          B.abort_upto);
    pump();
    CHECK(C0.n_cont_aborted == 1 && m3_fake_busy_pin == 0 && M.session == 0, "both stopped");
    /* an unsupported Mode leaves the tunnel too: the command is aborted, 0x0040 lands behind it */
    setup();
    pn = tun_endless();
    a0 = B.n_abort;
    bw16(RM_A_MODE, 0x0999);
    pump();
    CHECK(B.n_abort == a0 + 1 && B.abort_upto == pn && C0.n_cont_aborted == 1 && st_now() == RM_ST_NOTEXEC &&
          m3_fake_busy_pin == 0, "unsupported Mode: aborted, then 0x0040 (%04X)", st_now());
    /* the tag-off sniff start leaves the tunnel: SNIFF_START carries the abort of the tunnel command */
    setup();
    pn = tun_endless();
    bw16(RM_A_SHORTCUT, RM_SC_TAGOFFSNIFF);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SNIFF_START && B.abort_upto == pn, "SNIFF_START aborts the tunnel command");
    pump();
    CHECK(C0.n_cont_aborted == 1 && M.sniff == 1 && C0.hold == 1, "then the sniff runs");
    /* Mode 0 and a tag Mode: their abort_upto(seq - 1) covers it (unchanged) */
    setup();
    tun_endless();
    bw16(RM_A_MODE, 0x0000); pump();
    CHECK(C0.n_cont_aborted == 1 && m3_fake_busy_pin == 0, "Mode 0 aborts it (as before)");
    /* a completed tunnel command: a Mode write aborts nothing */
    setup();
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    { const uint8_t w[] = { 0xD4, 0x4A, 0x01, 0x03, 0x00 }; bw(RM_A_DATA, w, 5); }
    pump();
    a0 = B.n_abort;
    bw16(RM_A_MODE, RM_MODE_READER); pump();
    CHECK(B.n_abort == a0 && M.tun_seq == 0, "answered tunnel command: Mode 0x0100 aborts nothing");
}

/* fix 5: rm_quiet, the regmap part of core1's WFE condition */
static void test_quiet(void)
{
    setup();
    CHECK(rm_quiet(&M) && rm_idle(&M), "empty: quiet");
    B.flash_ok = false;                           /* the start gate / MSC gate holds flash-lane triggers */
    bw16(RM_A_TAGADDR, 0x1000);
    CHECK(rm_quiet(&M), "a plain register write: nothing to decode");
    bw8(RM_A_EPWRITE, 1);
    CHECK(!rm_quiet(&M), "a committed trigger not polled yet: not quiet");
    rm_thread_poll(&M);
    CHECK(B.nlog == 0 && !rm_idle(&M) && rm_quiet(&M), "held by the gate: quiet (core1 may sleep)");
    bw16(RM_A_MODE, 0x0000);
    CHECK(rm_quiet(&M), "a trigger committed behind the held head: still quiet");
    rm_thread_poll(&M);
    CHECK(rm_quiet(&M), "re-polled, still held: quiet");
    B.flash_ok = true;
    rm_thread_poll(&M);
    CHECK(B.nlog == 1 && M.wait_flash == 1 && rm_quiet(&M), "posted; Mode held behind wait_flash: quiet");
    c0_run(8); c1_rsp();
    CHECK(rm_quiet(&M), "a response popped by rm_thread_complete only: the head is unchanged");
    rm_thread_poll(&M);
    CHECK(nlog_op(RF_OP_RESET) == 1 && rm_quiet(&M), "Mode decoded");
    pump();
    /* wait_flash with an empty txq: rm_idle false, quiet */
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    CHECK(M.wait_flash == 1 && !rm_idle(&M) && rm_quiet(&M), "wait_flash, empty txq: quiet");
    pump();
    CHECK(rm_idle(&M) && rm_quiet(&M), "done");
}

static void test_mode_abort_scope(void)
{
    /* EpWrite 2 then Mode 0x0100 back to back: the SLOT_LOAD is not aborted (no session) */
    setup();
    for (int i = 0; i < 4096; i++) C0.flash[3][i] = 0x5A;
    bw16(RM_A_TAGADDR, 0x3000);
    bw8(RM_A_EPWRITE, 2);
    rm_thread_poll(&M);
    bw16(RM_A_MODE, 0x0100);
    rm_thread_poll(&M);
    pump();
    CHECK(g_win[0] == 0x5A && g_win[4095] == 0x5A && B.n_abort == 0, "EpWrite 2 then Mode: staging loaded");
    /* with a session: TAG_STOP aborts up to the seq that started it, not the work queued after it */
    setup();
    bw16(RM_A_MODE, 0x0004); rm_thread_poll(&M);
    uint16_t s1 = last_post()->rq.seq;
    pump();
    int na = B.n_abort;
    bw8(RM_A_RFON, 0);
    rm_thread_poll(&M);
    uint16_t sf = last_post()->rq.seq;
    bw16(RM_A_MODE, 0x0100);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_TAG_STOP && B.n_abort == na + 1 && B.abort_upto == s1 &&
          !rf_seq_ge(B.abort_upto, sf), "TAG_STOP aborts up to the session start only (%u, FIELD %u)",
          B.abort_upto, sf);
    int ex = C0.executed;
    pump();
    CHECK(C0.executed == ex + 2 && M.session == 0, "FIELD and TAG_STOP both ran");
    /* the session's TAG_START still queued: skipped */
    setup();
    bw16(RM_A_MODE, 0x0005); rm_thread_poll(&M);
    s1 = last_post()->rq.seq;
    bw16(RM_A_MODE, 0x0300); rm_thread_poll(&M);
    CHECK(rf_seq_ge(B.abort_upto, s1), "queued TAG_START aborted");
    pump();
    CHECK(C0.session_pers == 0 && M.session == 0 && m3_fake_busy_pin == 0, "no session left");
    /* unsupported Mode: 0x0040, no abort, a running session keeps running; the same when quiet and
     * when the 0x0040 goes out as a NOP behind outstanding work */
    setup();
    bw16(RM_A_MODE, 0x0004); pump();
    na = B.n_abort;
    bw16(RM_A_MODE, 0x0077); pump();
    CHECK(st_now() == RM_ST_NOTEXEC && B.n_abort == na && M.session == 1 && C0.session_pers == 4,
          "unsupported Mode, quiet: session kept, no abort");
    bw8(RM_A_RFON, 0);
    rm_thread_poll(&M);                          /* FIELD (off) outstanding */
    bw16(RM_A_MODE, 0x0078);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_NOP && B.n_abort == na, "unsupported Mode as NOP: no abort");
    ex = C0.executed;
    pump();
    CHECK(C0.executed == ex + 2 && st_now() == RM_ST_NOTEXEC && M.session == 1 && C0.session_pers == 4,
          "unsupported Mode, outstanding: FIELD ran, session kept");
    bw16(RM_A_MODE, 0x0100); pump();
    CHECK(last_post()->rq.op == RF_OP_TAG_STOP && C0.session_pers == 0, "a later Reader Mode stops it");
}

static void test_isr_edges(void)
{
    /* early BUSY is not released while a trigger write is still open on the bus (§5.10) */
    setup();
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x14, false);
    rm_isr_write_byte(&M, 0x01, false);
    rm_thread_poll(&M);                          /* the thread runs between data byte and STOP */
    CHECK(m3_fake_busy_pin == 1 && (m3_fake_nfc_read() & 0x8000u), "BUSY stays high mid trigger write");
    rm_isr_write_byte(&M, 0x00, false);
    rm_isr_stop(&M);
    rm_thread_poll(&M);
    CHECK(m3_fake_busy_pin == 0 && st_now() == RM_ST_UNSUPPORTED, "released after the decode");
    /* separate-START polls of NFCStatus (G-7) take a fresh snapshot each START */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x10, false);
    rm_isr_stop(&M);                             /* pointer set */
    uint8_t b[4];
    rf_status_publish(0x0001, 0);
    br_cur(b, 2);
    rf_status_publish(0x4000, 0);
    br_cur(b + 2, 2);
    CHECK(b[0] == 0x01 && b[1] == 0x00 && b[2] == 0x00 && b[3] == 0x40, "fresh snapshot at START");
    /* ... and each RESTART */
    rf_status_publish(0x0001, 0);
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00, true); rm_isr_write_byte(&M, 0x10, false);
    rm_isr_restart(&M);
    b[0] = rm_isr_read_byte(&M); b[1] = rm_isr_read_byte(&M);
    rf_status_publish(0x2000, 0);
    rm_isr_restart(&M);
    b[2] = rm_isr_read_byte(&M); b[3] = rm_isr_read_byte(&M);
    rm_isr_stop(&M);
    CHECK(b[0] == 0x01 && b[1] == 0x00 && b[2] == 0x00 && b[3] == 0x20, "fresh snapshot at RESTART");
    /* a data write held (lane full) keeps TX protected: the second write is dropped */
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); bw8(RM_A_RFON, 1); bw8(RM_A_TXLASTBIT, 7); pump();
    B.cap[RF_LANE_REQ] = 0;
    bw8(RM_A_DATA, 0x26);
    rm_thread_poll(&M);                          /* XFER refused: held */
    uint32_t d0 = M.dropped;
    bw8(RM_A_DATA, 0x52);
    CHECK(M.dropped == d0 + 1 && M.tx[0] == 0x26, "second data write dropped while the first is held");
    B.cap[RF_LANE_REQ] = 8;
    pump();
    CHECK(C0.n_xfer == 1 && C0.last_tx[0] == 0x26 && st_now() == RM_ST_DONE, "the held write is the one sent");
    /* Mode 0x0000 leaves the PN532 tunnel (§5.7) */
    setup();
    bw16(RM_A_SHORTCUT, RM_SC_PN532KILLER); pump();
    bw16(RM_A_MODE, 0x0000); pump();
    CHECK(M.pn532_tunnel == 0, "Mode 0 leaves the tunnel");
    { const uint8_t q[] = { 0xD4, 0x02 }; bw(RM_A_DATA, q, 2); }
    pump();
    CHECK(st_now() == RM_ST_NOTEXEC, "data after Mode 0 is no tunnel command");
    /* a window write in progress when TAG_START lends the window: the later bytes are dropped */
    setup();
    B.cap[RF_LANE_REQ] = 0;
    bw16(RM_A_MODE, 0x0004);
    rm_thread_poll(&M);                          /* held: nothing lent */
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x10, true); rm_isr_write_byte(&M, 0x00, false);
    rm_isr_write_byte(&M, 0xA1, false);
    B.cap[RF_LANE_REQ] = 8;
    rm_thread_poll(&M);                          /* TAG_START posted, window lent mid-write */
    CHECK(last_post()->rq.op == RF_OP_TAG_START, "TAG_START posted mid-write");
    d0 = M.dropped;
    rm_isr_write_byte(&M, 0xA2, false);
    rm_isr_stop(&M);
    CHECK(g_win[0] == 0xA1 && g_win[1] == 0 && M.dropped == d0, "bytes after the lend are not stored");
    pump();
    /* wait_flash ends only with the flash op's own response, not an older one popped late */
    setup();
    bw16(RM_A_MODE, 0x0100); bw16(RM_A_RFCONFIG, 0x0101); pump();
    bw8(RM_A_RFON, 1);
    rm_thread_poll(&M);
    c0_run(1);                                   /* FIELD done; its response not popped yet */
    bw8(RM_A_EPWRITE, 1);
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_SLOT_PROGRAM && M.wait_flash == 1, "flash op posted (I2C quiet)");
    bw16(RM_A_MODE, 0x0004);
    rm_thread_poll(&M);
    c1_rsp();                                    /* only the FIELD response */
    rm_thread_poll(&M);
    CHECK(nlog_op(RF_OP_TAG_START) == 0 && M.wait_flash == 1, "Mode still held behind the flash op");
    c0_run(1); c1_rsp();
    rm_thread_poll(&M);
    CHECK(last_post()->rq.op == RF_OP_TAG_START, "then posted");
    pump();
}

/* M3-S3 (§5.10, §15.10): the trigger start set of the ISR half, exhaustively. The ISR raises early BUSY
 * at the first data byte of a write whose start address is 0x0004 Mode, 0x0014 Shortcut, 0x0020 RFOn,
 * 0x0100 Data or 0x2020 SettingsCtl, or at the byte that covers 0x0029 EpWrite -- and for no other
 * address (rm_trig_start_ tests Mode / Shortcut with one masked compare since S3). The job the regmap
 * lends for Mode 0x0300 is the one rf_mf1_exec reads: in = the data port, n = the bytes written, out =
 * the data-port RX buffer, out_max = RM_DATA_MAX. */
static bool trig_expect(uint32_t a)
{
    return a == RM_A_MODE || a == RM_A_SHORTCUT || a == RM_A_RFON || a == RM_A_EPWRITE || a == RM_A_DATA ||
           a == RM_A_SETCTL;
}
static void test_trigger_set(void)
{
    static const uint32_t extra[] = { 0x00FEu, 0x00FFu, 0x0100u, 0x0101u, 0x0104u, 0x0114u, 0x0FFFu, 0x1000u,
                                      0x1004u, 0x1014u, 0x1FFFu, 0x2000u, 0x2004u, 0x2014u, 0x201Fu, 0x2020u,
                                      0x2021u, 0x2024u, 0x2040u, 0x2080u, 0x3004u, 0x4004u, 0x8004u, 0x8014u,
                                      0xFFFFu, 0x0024u, 0x0034u, 0x0044u, 0x0084u, 0x0204u, 0x0404u };
    int bad = 0, n = 0;
    for (uint32_t k = 0; k < 0x30u + sizeof extra / sizeof extra[0]; k++) {
        const uint32_t a = k < 0x30u ? k : extra[k - 0x30u];
        setup();
        B.cap[RF_LANE_REQ] = B.cap[RF_LANE_FLASH] = 0;   /* nothing executes: only the ISR's early BUSY */
        rm_isr_start(&M);
        rm_isr_write_byte(&M, (uint8_t)(a >> 8), true);
        rm_isr_write_byte(&M, (uint8_t)a, false);
        CHECK(m3_fake_busy_pin == 0, "no BUSY at AH / AL (%04X)", (unsigned)a);
        rm_isr_write_byte(&M, 0x00u, false);
        const bool got = m3_fake_busy_pin == 1;
        rm_isr_stop(&M);
        n++;
        if (got != trig_expect(a)) {
            bad++;
            CHECK(0, "early BUSY at the first data byte of a write at %04X: %d, expected %d", (unsigned)a, got,
                  trig_expect(a));
        }
    }
    CHECK(bad == 0 && n > 0x40, "trigger start set: %d addresses, %d wrong", n, bad);
    /* a block that reaches EpWrite only with its later bytes: BUSY at the byte that covers 0x0029 */
    setup();
    B.cap[RF_LANE_REQ] = B.cap[RF_LANE_FLASH] = 0;
    rm_isr_start(&M);
    rm_isr_write_byte(&M, 0x00u, true);
    rm_isr_write_byte(&M, 0x26u, false);
    rm_isr_write_byte(&M, 0x00u, false);           /* 0x26 */
    rm_isr_write_byte(&M, 0x00u, false);           /* 0x27 */
    rm_isr_write_byte(&M, 0x00u, false);           /* 0x28 */
    CHECK(m3_fake_busy_pin == 0, "0x0026..0x0028: no BUSY yet");
    rm_isr_write_byte(&M, 0x02u, false);           /* 0x29 EpWrite = 2 */
    CHECK(m3_fake_busy_pin == 1, "BUSY at the byte that covers EpWrite");
    rm_isr_stop(&M);
    /* the MF1 job */
    setup();
    bw16(RM_A_MODE, 0x0300); bw16(RM_A_RFCONFIG, 0x0101); bw8(RM_A_RFON, 1); pump();
    { const uint8_t w[] = { 0x61, 0x08, 1, 2, 3, 4, 5, 6, 0xC3, 0x5A, 0x10, 0x7E }; bw(RM_A_DATA, w, 12); }
    rm_thread_poll(&M);
    const posted_t *p = last_post();
    CHECK(p->rq.op == RF_OP_MF1 && p->rq.src == RF_SRC_I2C && p->lane == RF_LANE_REQ, "RF_OP_MF1 on the request lane");
    const rf_mf1_job_t *j = (const rf_mf1_job_t *)p->rq.p;
    CHECK(j != NULL && j->in == M.tx && j->n == 12 && j->out == M.rx && j->out_max == RM_DATA_MAX &&
          j->in[0] == 0x61 && j->in[11] == 0x7E, "MF1 job: data port in / n 12 / RX out / out_max 256");
    pump();
    CHECK(st_now() == RM_ST_AUTHOK, "and it completes");
}

int main(void)
{
    test_regfile();
    test_t2_script();
    test_busy_seq();
    test_mode_triggers();
    test_console_mode();
    test_shortcuts();
    test_rfon();
    test_epwrite();
    test_wait_flash();
    test_mf1_sequences();
    test_data_rows();
    test_sniff();
    test_tunnel();
    test_local_order();
    test_lane_full();
    test_coalesced();
    test_abort_response();
    test_late_decode();
    test_mode_abort_scope();
    test_isr_edges();
    test_trigger_set();
    test_tunnel_abort();
    test_quiet();
    printf("test_regmap (r%d): %d checks, %d failed\n", RF_SYS_PER_FC, g_checks, g_fail);
    return g_fail ? 1 : 0;
}
