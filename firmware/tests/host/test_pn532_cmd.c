// SPDX-License-Identifier: MIT
/* Host test of the PN532 command layer (docs/m3-design.md §6.2, §12.1 test_pn532_cmd; §11 S4 row;
 * src/host/pn532_cmd.[ch]) against a fake pn532_be_t and the REAL regmap (src/host/regmap.c, integration §15.6):
 *  - every §6.2 row: Diagnose, GetFirmwareVersion, GetGeneralStatus, Read/WriteRegister (CIU shadow and
 *    the regmap tunnel), SetSerialBaudRate, SetParameters, SAMConfiguration, PowerDown, RFConfiguration
 *    items 1/2/4/5/0x0A-0x0D (+ other -> error frame), InListPassiveTarget (106A with/without RATS,
 *    UID filter, 212F, 106B, 424F/Jewel, retries per item 5 as continuations, abort between attempts),
 *    InDataExchange (MIFARE Classic via mf1, NTAG raw with CRC and 4-bit ACK/NAK, Ultralight A0 as two
 *    ACKed parts, FeliCa, ISO-DEP/14B
 *    0x27, no target 0x27, released 0x29, MaxRtyCOM), InCommunicateThru (CIU shadow -> rf_xfer_job_t
 *    flags matrix, RxLastBits/Error/Coll read-back, work-mode fallback), InDeselect/InRelease, the
 *    unsupported rows (0x27) and unknown codes (error frame);
 *  - status mapping incl. 0x06 / 0x09 / 0x0A / 0x14 / 0x27 / 0x29;
 *  - T5.3 work-mode WriteRegister vectors 0x0101 / 0x0505 / 0x0909 / 0x0B0B / 0x0B0C, read back, and an
 *    InCommunicateThru with no target on that protocol; tunnel triplets grouped into virtual
 *    transactions on the instance's own cursor (the bus cursor untouched);
 *  - the session: ACK first, local answers, lending the whole pn532_t, ACK-abort, NACK resend, a frame
 *    while lent (held + abort), lane full (0x27), disconnect (orphan, re-init, FIELD off), HSU wake-up,
 *    SetSerialBaudRate after the host's ACK;
 *  - a scripted libnfc-style session (wake-up -> SAMConfiguration -> Diagnose -> GetFirmwareVersion ->
 *    SetParameters -> RFConfiguration -> InListPassiveTarget -> InDataExchange auth/read -> InRelease)
 *    over the REAL mailbox (src/app/rf_mailbox.c) with a core0 loop running pn532_exec.
 *  - integration (§15.6): the I2C tunnel end to end (Shortcut 0x0020, data-port PN532 bodies answered by
 *    pn532_i2c_local or posted as RF_OP_PN532 and run by pn532_job_step, completion, host read-back) and
 *    the out_max rule (a 263-byte answer never overruns the 256-byte data port).
 * Pure: links src/host/pn532_frame.c, pn532_cmd.c, pn532_glue.c, regmap.c, nfcstatus.c,
 * src/app/rf_mailbox.c and tests/host/m3_fake_status.c (run.sh M3_PURE). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pn532_cmd.h"

static int g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail < 80) { \
    printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } } while (0)

#define B(...) ((const uint8_t[]){ __VA_ARGS__ }), (uint16_t)sizeof((const uint8_t[]){ __VA_ARGS__ })

static bool eqb(const uint8_t *a, uint32_t an, const uint8_t *b, uint32_t bn)
{
    return an == bn && memcmp(a, b, an) == 0;
}
#define EQ(out, n, ...) eqb(out, n, (const uint8_t[]){ __VA_ARGS__ }, sizeof((const uint8_t[]){ __VA_ARGS__ }))

/* ================================================================ the real regmap (M3-S3), integration
 * The tunnel tests run against src/host/regmap.c (linked through run.sh M3_PURE) with a recording
 * rm_backend_t and tests/host/m3_fake_status.c, not a stand-in: what a WriteRegister does is what the
 * real register file does with it (plain registers / window at once, actionable writes into txq,
 * lent buffers refused). Until the integration (§15.6) this was a narrow fake. */
#include "pn532_glue.h"
#include "nfcstatus.h"      /* RM_ST_* */
#include "m3_fake_status.h"

static rm_t g_rm;
static uint8_t g_win[RM_WINDOW_LEN];
static struct {
    rf_req_t rq[64]; rf_lane_t lane[64]; int n;   /* posted requests */
    uint16_t seq;
    int nlocal; uint16_t lst, lrx;                /* status_local */
    pn532_i2c_t *i2c;                             /* tunnel_local -> pn532_i2c_local; NULL = never */
} g_rb;
static bool rb_post(void *c, rf_lane_t l, const rf_req_t *rq)
{
    (void)c;
    if (g_rb.n < 64) { g_rb.rq[g_rb.n] = *rq; g_rb.lane[g_rb.n] = l; }
    g_rb.n++;
    return true;
}
static bool rb_busy_post(void *c, uint16_t seq, uint8_t ep) { (void)c; return rf_status_busy_post(seq, ep); }
static void rb_busy_undo(void *c, uint16_t seq) { (void)c; rf_status_busy_undo(seq); }
static void rb_local(void *c, uint16_t st, uint16_t rx)
{
    (void)c;
    rf_status_publish(st, rx);
    g_rb.nlocal++; g_rb.lst = st; g_rb.lrx = rx;
}
static void rb_clear(void *c) { (void)c; rf_status_clear(); }
static const rf_pers_desc_t *rb_lookup(void *c, uint16_t mode, uint16_t rfc, rf_pers_desc_t *d)
{
    (void)c; (void)mode; (void)rfc; (void)d;
    return NULL;
}
static uint16_t rb_next_seq(void *c) { (void)c; if (++g_rb.seq == 0u) g_rb.seq = 1u; return g_rb.seq; }
static void rb_abort(void *c, uint16_t seq) { (void)c; (void)seq; }
static uint16_t rb_tunnel_local(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t out_max)
{
    (void)c;
    if (g_rb.i2c == NULL) return RM_TUNNEL_NOT_LOCAL;
    return pn532_i2c_local(g_rb.i2c, in, n, out, out_max);
}
static const rm_backend_t RBE = {
    .post = rb_post, .busy_post = rb_busy_post, .busy_undo = rb_busy_undo, .status_local = rb_local,
    .status_clear = rb_clear, .lookup = rb_lookup, .next_seq = rb_next_seq, .abort_upto = rb_abort,
    .tunnel_local = rb_tunnel_local,
};
static void rm_fresh(void)
{
    m3_fake_status_reset();
    memset(&g_rb, 0, sizeof g_rb);
    memset(g_win, 0, sizeof g_win);
    rm_init(&g_rm, g_win, &RBE, NULL);
}
static uint8_t rm_img(uint16_t a)               /* a test-side read on its own cursor */
{
    rm_cursor_t c = { a, 0u, 0u };
    return rm_read_at(&g_rm, &c);
}
static uint32_t rm_ntxq(void) { return (uint8_t)(g_rm.txq_head - g_rm.txq_tail); }
static const rm_txn_t *rm_txq(uint32_t i) { return &g_rm.txq[(uint8_t)(g_rm.txq_tail + i) & (RM_TXQ_DEPTH - 1u)]; }
static void rm_bus_write(uint16_t a, const uint8_t *d, int n)   /* the I2C master: START AH AL data STOP */
{
    rm_isr_start(&g_rm);
    rm_isr_write_byte(&g_rm, (uint8_t)(a >> 8), true);
    rm_isr_write_byte(&g_rm, (uint8_t)a, false);
    for (int i = 0; i < n; i++) rm_isr_write_byte(&g_rm, d[i], false);
    rm_isr_stop(&g_rm);
}
static void rm_bus_read(uint16_t a, uint8_t *out, int n)        /* W AH AL, RESTART, R ... */
{
    rm_isr_start(&g_rm);
    rm_isr_write_byte(&g_rm, (uint8_t)(a >> 8), true);
    rm_isr_write_byte(&g_rm, (uint8_t)a, false);
    rm_isr_restart(&g_rm);
    for (int i = 0; i < n; i++) out[i] = rm_isr_read_byte(&g_rm);
    rm_isr_stop(&g_rm);
}

/* ================================================================ fake backend */
typedef struct {
    /* field */
    int field_calls; uint8_t field_proto; bool field_on; rf_status_t field_st;
    /* 14A activation: fails until attempt act_ok_at (0-based call count), then the card */
    int act_calls, act_ok_at; bool act_wupa, act_ats_req;
    uint8_t uid[10], ul, atqa[2], sak, ats[32], al; bool ats_always;   /* ats_always: a backend that ignores SAK */
    /* xfer: a status sequence (the last repeats) and an answer */
    int xfer_calls; rf_xfer_job_t job; uint8_t tx[300];
    rf_status_t xst[8]; int nxst; uint8_t xrx[300]; uint16_t xrn; uint8_t xrlb; uint16_t xcoll;
    /* per-call log, and per-call 4-bit answers (xack[k] for call k, the last repeats) when nxack > 0 */
    uint16_t txl_log[8]; uint8_t fl_log[8]; uint8_t tx_log[8][20]; uint8_t xack[8]; int nxack;
    /* mf1 */
    int mf1_calls; uint8_t mf1_in[300]; uint16_t mf1_n; rf_status_t mf1_st; uint8_t mf1_out[16]; uint16_t mf1_on;
    /* FeliCa / 14B */
    int f_calls; uint16_t f_sc; uint8_t f_rc, f_tsn; rf_status_t f_st; uint8_t f_res[20]; uint16_t f_n;
    int b_calls; uint8_t b_afi; rf_status_t b_st; uint8_t atqb[12];
    /* abort / beat */
    int abort_after;   /* abort() true from this many calls on; < 0 never */
    int abort_calls, beats;
    bool use_mb_abort; uint8_t mb_src; uint16_t mb_seq;
} fake_t;

static rf_status_t fk_field(void *c, rf_rd_proto_t p, bool on)
{
    fake_t *f = c;
    f->field_calls++;
    f->field_proto = (uint8_t)p;
    if (!on || f->field_st != RF_PARAM) f->field_on = on && f->field_st == RF_OK;
    return on ? f->field_st : RF_OK;
}
static rf_status_t fk_xfer(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    fake_t *f = c;
    f->job = *j;
    memcpy(f->tx, j->tx, j->tx_len);
    int k = f->xfer_calls;
    if (k < 8) {
        f->txl_log[k] = j->tx_len; f->fl_log[k] = j->flags;
        memcpy(f->tx_log[k], j->tx, j->tx_len < 20u ? j->tx_len : 20u);
    }
    rf_status_t st = f->nxst == 0 ? RF_NORESP : f->xst[f->xfer_calls < f->nxst ? f->xfer_calls : f->nxst - 1];
    f->xfer_calls++;
    o->st = st;
    o->rx_len = 0; o->rx_last_bits = 0; o->sync_ok = 0; o->coll_pos = st == RF_COLLISION ? f->xcoll : 0u;
    if (st == RF_OK && f->nxack > 0) {
        j->rx[0] = f->xack[k < f->nxack ? k : f->nxack - 1];
        o->rx_len = 1; o->rx_last_bits = 4;
        return st;
    }
    if (st == RF_OK || st == RF_COLLISION || st == RF_CRCERR) {
        uint16_t n = f->xrn < j->rx_max ? f->xrn : j->rx_max;
        memcpy(j->rx, f->xrx, n);
        o->rx_len = n;
        o->rx_last_bits = f->xrlb;
    }
    return st;
}
static rf_status_t fk_act(void *c, bool wupa, uint8_t *uid, uint8_t *uid_len, uint8_t atqa[2], uint8_t *sak,
                          uint8_t *ats, uint8_t *ats_len)
{
    fake_t *f = c;
    int n = f->act_calls++;
    f->act_wupa = wupa;
    f->act_ats_req = ats != NULL;
    *ats_len = 0;
    if (n < f->act_ok_at || f->ul == 0) { *uid_len = 0; return RF_NORESP; }
    memcpy(uid, f->uid, f->ul); *uid_len = f->ul;
    atqa[0] = f->atqa[0]; atqa[1] = f->atqa[1]; *sak = f->sak;
    if (ats && ((f->sak & 0x20u) || f->ats_always)) { memcpy(ats, f->ats, f->al); *ats_len = f->al; }
    return RF_OK;
}
static rf_status_t fk_mf1(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *out_n)
{
    fake_t *f = c;
    f->mf1_calls++;
    memcpy(f->mf1_in, in, n); f->mf1_n = n;
    if (f->mf1_st == RF_OK && in[0] == 0x30u) { memcpy(out, f->mf1_out, 16); *out_n = 16; }
    else *out_n = 0;
    return f->mf1_st;
}
static rf_status_t fk_fpoll(void *c, uint16_t sc, uint8_t rc, uint8_t tsn, uint8_t *out, uint16_t *out_n)
{
    fake_t *f = c;
    f->f_calls++; f->f_sc = sc; f->f_rc = rc; f->f_tsn = tsn;
    if (f->f_st != RF_OK) return f->f_st;
    memcpy(out, f->f_res, f->f_n); *out_n = f->f_n;
    return RF_OK;
}
static rf_status_t fk_reqb(void *c, uint8_t afi, uint8_t *atqb, uint16_t *n)
{
    fake_t *f = c;
    f->b_calls++; f->b_afi = afi;
    if (f->b_st != RF_OK) return f->b_st;
    memcpy(atqb, f->atqb, 12); *n = 12;
    return RF_OK;
}
static bool fk_abort(void *c)
{
    fake_t *f = c;
    f->abort_calls++;
    if (f->use_mb_abort) return rf_mb_abort_check((rf_src_t)f->mb_src, f->mb_seq);
    return f->abort_after >= 0 && f->abort_calls > f->abort_after;
}
static void fk_beat(void *c) { ((fake_t *)c)->beats++; }

static const pn532_be_t BE = { fk_field, fk_xfer, fk_act, fk_mf1, fk_fpoll, fk_reqb, fk_abort, fk_beat };

static void fake_init(fake_t *f)
{
    memset(f, 0, sizeof *f);
    f->abort_after = -1;
}
static void fake_card_mf1k(fake_t *f)
{
    static const uint8_t uid[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    memcpy(f->uid, uid, 4); f->ul = 4; f->atqa[0] = 0x04; f->atqa[1] = 0x00; f->sak = 0x08;
}

/* run an R command to completion like the dispatcher (continuation steps); returns the length */
static int g_steps;
static uint32_t poll_now;
uint32_t pn532_tg_now_us(void) { return poll_now; }
static uint16_t run(pn532_t *p, fake_t *f, const uint8_t *in, uint16_t n, uint8_t *out)
{
    uint32_t attempt = 0;
    g_steps = 0;
    for (;;) {
        g_steps++;
        uint16_t r = pn532_exec(p, &BE, f, in, n, out, &attempt);
        if (r != PN532_EXEC_AGAIN) return r;
        if (g_steps > 100000) return 0xEEEE;
    }
}
static uint16_t loc(pn532_t *p, const uint8_t *in, uint16_t n, uint8_t *out)
{
    static rm_cursor_t cur;
    return pn532_local_exec(p, &g_rm, &cur, in, n, out);
}

/* ================================================================ local commands */
static void test_local(void)
{
    pn532_t p;
    pn532_init(&p);
    uint8_t o[PN532_BODY_MAX];
    uint16_t n;

    /* Diagnose 06 is classified by its body, the rest by opcode. */
    int remote = 0;
    for (int c = 0; c < 256; c++) if (!pn532_is_local((uint8_t)c)) remote++;
    CHECK(remote == 17 && !pn532_is_local(0x16) && !pn532_is_local(0x54) && !pn532_is_local(0x60) &&
          !pn532_is_local(0x32) && !pn532_is_local(0x4A) && !pn532_is_local(0x40) &&
          !pn532_is_local(0x42) && !pn532_is_local(0x44) && !pn532_is_local(0x52), "R rows");

    n = loc(&p, B(0xD4, 0x00, 0x00, 'l', 'i', 'b', 'n', 'f', 'c'), o);   /* libnfc communication check */
    CHECK(EQ(o, n, 0xD5, 0x01, 0x00, 'l', 'i', 'b', 'n', 'f', 'c'), "Diagnose echo");
    n = loc(&p, B(0xD4, 0x00, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x01, 0x27), "Diagnose other");
    CHECK(loc(&p, B(0xD4, 0x00), o) == 0, "Diagnose no NumTst");

    n = loc(&p, B(0xD4, 0x02), o);
    CHECK(EQ(o, n, 0xD5, 0x03, 0x32, 0x01, 0x06, 0x07), "GetFirmwareVersion");

    n = loc(&p, B(0xD4, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x05, 0x00, 0x00, 0x00, 0x00), "GetGeneralStatus idle");

    n = loc(&p, B(0xD4, 0x10, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x11) && p.baud_code == 0x04, "baud 115200");
    n = loc(&p, B(0xD4, 0x10, 0x07), o);
    CHECK(EQ(o, n, 0xD5, 0x11) && p.baud_code == 0x07, "baud 921600");
    p.baud_code = 0xFF;
    for (int c = 0; c < 256; c++) {
        if (c == 4 || c == 7) continue;
        n = pn532_local_exec(&p, NULL, NULL, (const uint8_t[]){ 0xD4, 0x10, (uint8_t)c }, 3, o);
        CHECK(EQ(o, n, 0xD5, 0x11, 0x27) && p.baud_code == 0xFF, "baud code %02X refused", c);
    }
    CHECK(pn532_baud_from_code(4) == 115200u && pn532_baud_from_code(7) == 921600u && pn532_baud_from_code(5) == 0,
          "baud table");

    CHECK(p.params == 0x14, "SetParameters default 0x14 (AutoATR_RES, AutoRATS)");
    n = loc(&p, B(0xD4, 0x12, 0x24), o);
    CHECK(EQ(o, n, 0xD5, 0x13) && p.params == 0x24, "SetParameters stored");
    CHECK(loc(&p, B(0xD4, 0x12), o) == 0, "SetParameters short");

    n = loc(&p, B(0xD4, 0x14, 0x01, 0x14, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x15) && p.sam_done, "SAMConfiguration normal");
    n = loc(&p, B(0xD4, 0x14, 0x02), o);
    CHECK(EQ(o, n, 0xD5, 0x15, 0x27), "SAMConfiguration virtual");

    n = loc(&p, B(0xD4, 0x0C), o);
    CHECK(EQ(o, n, 0xD5, 0x0D, 0, 0, 0), "ReadGPIO defaults");
    n = loc(&p, B(0xD4, 0x0E, 0xA5, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x0F), "WriteGPIO P3");
    n = loc(&p, B(0xD4, 0x0E, 0x02, 0x83), o);
    CHECK(EQ(o, n, 0xD5, 0x0F), "WriteGPIO P7");
    CHECK(!loc(&p, B(0xD4, 0x0C, 0), o) && !loc(&p, B(0xD4, 0x0E, 0x80), o) &&
          !loc(&p, B(0xD4, 0x0E, 0x80, 0x80, 0), o), "GPIO length errors");
    n = loc(&p, B(0xD4, 0x0C), o);
    CHECK(EQ(o, n, 0xD5, 0x0D, 0x25, 3, 0), "virtual GPIO independent update masks");
    pn532_init(&p);
    n = loc(&p, B(0xD4, 0x0C), o);
    CHECK(EQ(o, n, 0xD5, 0x0D, 0, 0, 0), "GPIO reset");
    n = loc(&p, B(0xD4, 0x06, 0x63, 1, 0x63, 4, 0x63, 5, 0x63, 0x39), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0x3B, 0x80, 0x40, 0x26), "FeLeeCa CIU defaults");

    static const uint8_t unsup[] = { 0x46, 0x4E, 0x50, 0x56, 0x58 };
    for (unsigned i = 0; i < sizeof unsup; i++) {
        n = pn532_local_exec(&p, NULL, NULL, (const uint8_t[]){ 0xD4, unsup[i], 0x01 }, 3, o);
        CHECK(n == 3 && o[0] == 0xD5 && o[1] == unsup[i] + 1 && o[2] == 0x27, "unsupported %02X -> 27", unsup[i]);
    }
    static const uint8_t unknown[] = { 0x01, 0x03, 0x18, 0x20, 0x41, 0x87, 0x96, 0xFE, 0x32, 0x4A };
    for (unsigned i = 0; i < sizeof unknown; i++)
        CHECK(pn532_local_exec(&p, NULL, NULL, (const uint8_t[]){ 0xD4, unknown[i], 0x00 }, 3, o) == 0,
              "unknown/R %02X -> error frame", unknown[i]);
    CHECK(pn532_local_exec(&p, NULL, NULL, B(0xD5, 0x02), o) == 0, "TFI D5");
    CHECK(pn532_local_exec(&p, NULL, NULL, B(0xD4), o) == 0, "no command");

    /* CIU shadow: Status2 cannot be set by a host write alone. */
    n = pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06, 0x63, 0x02, 0x63, 0x03, 0x63, 0x0D, 0x63, 0x3D, 0x63, 0x3C), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0x80, 0x80, 0x00, 0x00, 0x10), "CIU defaults");
    n = pn532_local_exec(&p, NULL, NULL,
                         B(0xD4, 0x08, 0x63, 0x02, 0x00, 0x63, 0x03, 0x00, 0x63, 0x0D, 0x10, 0x63, 0x3D, 0x07,
                           0x63, 0x38, 0x08, 0xFF, 0x02, 0x55), o);
    CHECK(EQ(o, n, 0xD5, 0x09), "WriteRegister CIU");
    n = pn532_local_exec(&p, NULL, NULL,
                         B(0xD4, 0x06, 0x63, 0x02, 0x63, 0x03, 0x63, 0x0D, 0x63, 0x3D, 0x63, 0x38, 0xFF, 0x02), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0x00, 0x00, 0x10, 0x07, 0x00, 0x00), "CIU read back");
    CHECK(pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06, 0x63), o) == 0, "ReadRegister odd");
    CHECK(pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06), o) == 0, "ReadRegister empty");
    CHECK(pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x08, 0x63, 0x02), o) == 0, "WriteRegister short");
    CHECK(pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x08, 0x63, 0x02, 0x00, 0x63), o) == 0, "WriteRegister ragged");
    /* no regmap: regmap addresses read 0 and writes are ignored */
    n = pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x08, 0x00, 0x08, 0x05), o);
    CHECK(EQ(o, n, 0xD5, 0x09) && p.wm_proto == 0, "no regmap write ignored");
    n = pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06, 0x00, 0x08), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0x00), "no regmap read 0");
}

/* ================================================================ regmap tunnel, T5.3 (real regmap) */
static void test_tunnel(void)
{
    pn532_t p;
    uint8_t o[PN532_BODY_MAX];
    rm_cursor_t cur = { 0x7777, 9, 0 };
    uint16_t n;
    fake_t f;

    static const uint16_t codes[] = { 0x0101, 0x0505, 0x0909, 0x0B0B, 0x0B0C };
    for (unsigned k = 0; k < 5; k++) {
        rm_fresh();
        rf_status_publish(0x0001, 0x0033);
        rm_bus_write(RM_A_RXLEN, NULL, 0);           /* the I2C master parks its pointer at RxLen */
        pn532_init(&p);
        uint8_t lo = (uint8_t)codes[k], hi = (uint8_t)(codes[k] >> 8);
        n = pn532_local_exec(&p, &g_rm, &cur, (const uint8_t[]){ 0xD4, 0x08, 0x00, 0x08, lo, 0x00, 0x09, hi }, 8, o);
        CHECK(EQ(o, n, 0xD5, 0x09), "T5.3 %04X write", codes[k]);
        CHECK(rm_reg16(&g_rm, RM_A_RFCONFIG) == codes[k], "T5.3 %04X in RFConfig (LE)", codes[k]);
        CHECK(rm_ntxq() == 0, "T5.3 %04X: RFConfig is a plain register (no trigger)", codes[k]);
        CHECK(p.wm_proto == hi, "T5.3 %04X work mode %02X", codes[k], p.wm_proto);
        n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x06, 0x00, 0x08, 0x00, 0x09), o);
        CHECK(n == 4 && o[2] == lo && o[3] == hi, "T5.3 %04X read back", codes[k]);
        uint8_t bb[2];
        rm_isr_start(&g_rm);                         /* the master's next read continues at RxLen */
        bb[0] = rm_isr_read_byte(&g_rm); bb[1] = rm_isr_read_byte(&g_rm);
        rm_isr_stop(&g_rm);
        CHECK(g_rm.bus.addr == RM_A_RXLEN && bb[0] == 0x33 && bb[1] == 0x00, "bus cursor untouched");
        /* InCommunicateThru with no active target: the work-mode protocol */
        fake_init(&f);
        f.xst[0] = RF_OK; f.nxst = 1; f.xrx[0] = 0x55; f.xrn = 1;
        p.wm_proto = 0;   /* prove the snapshot comes from the regmap at lend time */
        pn532_prepare_lend(&p, &g_rm, &cur);
        n = run(&p, &f, B(0xD4, 0x42, 0x26), o);
        CHECK(f.xfer_calls == 1 && f.job.proto == hi, "T5.3 %04X InCommunicateThru proto %02X", codes[k], f.job.proto);
        CHECK(EQ(o, n, 0xD5, 0x43, 0x00, 0x55), "T5.3 %04X answer", codes[k]);
    }

    /* the full UART work-mode sequence of §6.2: RFConfig 0x0505, Mode 0x0100, RFOn 1 in one frame, decoded
     * by the real trigger table: Reader Mode (no session: nothing aborted), then FIELD on with 14B */
    rm_fresh();
    pn532_init(&p);
    n = pn532_local_exec(&p, &g_rm, &cur,
                         B(0xD4, 0x08, 0x00, 0x08, 0x05, 0x00, 0x09, 0x05, 0x00, 0x04, 0x00, 0x00, 0x05, 0x01,
                           0x00, 0x20, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x09), "work-mode frame");
    CHECK(rm_ntxq() == 2 && rm_txq(0)->start == RM_A_MODE && rm_txq(0)->len == 2 &&
          rm_txq(0)->first_val == RM_MODE_READER && (rm_txq(0)->flags & RM_TX_TUNNEL) &&
          rm_txq(1)->start == RM_A_RFON && rm_txq(1)->len == 1 && (rm_txq(1)->flags & RM_TX_TUNNEL),
          "Mode and RFOn committed in order as tunnel transactions (%u)", rm_ntxq());
    rm_thread_poll(&g_rm);
    CHECK(rm_ntxq() == 0 && g_rb.n == 1 && g_rb.rq[0].op == RF_OP_FIELD && g_rb.rq[0].a[0] == 1 &&
          g_rb.rq[0].a[1] == RF_RD_14B && g_rb.rq[0].src == RF_SRC_I2C, "-> FIELD on, 14B (%d posts)", g_rb.n);
    CHECK(rm_reg16(&g_rm, RM_A_MODE) == RM_MODE_READER && rm_img(RM_A_RFON) == 1, "Mode 0x0100 LE, RFOn 1");

    /* data port: same address streams into one transaction; a second write while the first is not
     * decoded is refused by the regmap's write admission (tx_hold), and the PN532 still answers D5 09 */
    rm_fresh();
    n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x08, 0x01, 0x00, 0x26, 0x01, 0x00, 0x27, 0x01, 0x00, 0x28), o);
    CHECK(n == 2 && rm_ntxq() == 1 && rm_txq(0)->start == RM_A_DATA && rm_txq(0)->len == 3 &&
          g_rm.tx[0] == 0x26 && g_rm.tx[2] == 0x28 && g_rm.tx_len == 3 && g_rm.tx_hold == 1, "data port stream");
    uint32_t d0 = g_rm.dropped;
    n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x08, 0x01, 0x00, 0x77), o);
    CHECK(EQ(o, n, 0xD5, 0x09) && rm_ntxq() == 1 && g_rm.tx[0] == 0x26 && g_rm.dropped == d0 + 1,
          "data port write while held: refused, counted");
    /* CIU / ignored triplets break a transaction; a lone Mode low byte is a Mode trigger (as on the bus),
     * a lone Mode high byte at 0x0005 and TagAddr 0x0006 are plain register writes */
    rm_fresh();
    n = pn532_local_exec(&p, &g_rm, &cur,
                         B(0xD4, 0x08, 0x00, 0x04, 0x00, 0x63, 0x02, 0x80, 0x00, 0x05, 0x01, 0xFF, 0x02, 0x00,
                           0x00, 0x06, 0x02), o);
    CHECK(EQ(o, n, 0xD5, 0x09) && p.ciu[0x02] == 0x80, "breaks: answer, CIU");
    CHECK(rm_ntxq() == 1 && rm_txq(0)->start == RM_A_MODE && rm_txq(0)->len == 1 && rm_txq(0)->first_val == 0x0000,
          "breaks: one Mode trigger (%u)", rm_ntxq());
    CHECK(rm_reg16(&g_rm, RM_A_MODE) == 0x0100 && rm_reg16(&g_rm, RM_A_TAGADDR) == 0x0002, "breaks: image");
    /* window: consecutive addresses form one transaction, straight into the staging buffer */
    rm_fresh();
    n = pn532_local_exec(&p, &g_rm, &cur,
                         B(0xD4, 0x08, 0x10, 0x00, 0xA1, 0x10, 0x01, 0xA2, 0x10, 0x02, 0xA3, 0x10, 0x04, 0xA4), o);
    CHECK(EQ(o, n, 0xD5, 0x09) && rm_ntxq() == 0 && g_win[0] == 0xA1 && g_win[2] == 0xA3 && g_win[3] == 0 &&
          g_win[4] == 0xA4, "window");
    n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x06, 0x10, 0x00, 0x10, 0x01, 0x10, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0xA1, 0xA2, 0xA4), "window read back");
    /* EpWrite: the regmap fires it */
    rm_fresh();
    n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x08, 0x00, 0x29, 0x01), o);
    CHECK(rm_ntxq() == 1 && rm_txq(0)->start == RM_A_EPWRITE && rm_txq(0)->len == 1 &&
          (rm_txq(0)->flags & RM_TX_EPWRITE_COVERED) && (rm_txq(0)->flags & RM_TX_TUNNEL) &&
          RM_TX_EPVAL(rm_txq(0)->flags) == 1, "EpWrite commit");
    /* reads: data port streams, other addresses re-anchor; RxLen from the status slot; version registers */
    rm_fresh();
    g_rm.rx[0] = 0x11; g_rm.rx[1] = 0x22; g_rm.rx[2] = 0x33;
    rf_status_publish(0x0001, 0x0007);
    n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x06, 0x01, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00, 0x13,
                                            0x01, 0x00, 0x00, 0x00, 0x00, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0x11, 0x22, 0x33, 0x07, 0x00, 0x11, 0x23, 0x61), "tunnel reads");
    CHECK(rm_ntxq() == 0, "reads commit nothing");
    /* above 0x2FFF: not the regmap */
    rm_fresh();
    n = pn532_local_exec(&p, &g_rm, &cur, B(0xD4, 0x08, 0x30, 0x00, 0x01), o);
    CHECK(n == 2 && rm_ntxq() == 0 && g_rm.dropped == 0, "0x3000 ignored");
}

/* ================================================================ I2C tunnel end to end (§5.7, glue) */
static void test_i2c_tunnel(void)
{
    static pn532_t tp;
    static pn532_i2c_t it;
    static uint8_t scratch[PN532_BODY_MAX];
    uint8_t b[PN532_BODY_MAX];
    fake_t f;

    rm_fresh();
    pn532_i2c_init(&it, &tp, &g_rm);
    g_rb.i2c = &it;
    CHECK(g_rm.tunnel_pn == &tp, "tunnel instance registered");
    rm_bus_write(RM_A_SHORTCUT, (const uint8_t[]){ 0x20, 0x00 }, 2);
    rm_thread_poll(&g_rm);
    CHECK(g_rm.pn532_tunnel == 1, "Shortcut 0x0020 enters the tunnel");

    /* a local command: answered on core1 by pn532_local_exec, NFCStatus 0x0080, RxLen = answer length */
    int np = g_rb.n;
    rm_bus_write(RM_A_DATA, (const uint8_t[]){ 0xD4, 0x02 }, 2);
    rm_thread_poll(&g_rm);
    CHECK(g_rb.n == np && g_rb.lst == RM_ST_PN532_DONE && g_rb.lrx == 6, "GetFirmwareVersion local (%04X %u)",
          g_rb.lst, g_rb.lrx);
    rm_bus_read(RM_A_DATA, b, 6);
    CHECK(eqb(b, 6, B(0xD5, 0x03, 0x32, 0x01, 0x06, 0x07)), "answer in the data port");

    /* WriteRegister through the I2C tunnel into its own regmap (T5.3 work mode), then ReadRegister */
    rm_bus_write(RM_A_DATA, (const uint8_t[]){ 0xD4, 0x08, 0x00, 0x08, 0x05, 0x00, 0x09, 0x05 }, 8);
    rm_thread_poll(&g_rm);
    CHECK(g_rb.lst == RM_ST_PN532_DONE && g_rb.lrx == 2 && rm_reg16(&g_rm, RM_A_RFCONFIG) == 0x0505 &&
          tp.wm_proto == 0x05, "I2C tunnel WriteRegister");
    rm_bus_write(RM_A_DATA, (const uint8_t[]){ 0xD4, 0x06, 0x00, 0x08, 0x00, 0x09 }, 6);
    rm_thread_poll(&g_rm);
    rm_bus_read(RM_A_DATA, b, 4);
    CHECK(g_rb.lrx == 4 && eqb(b, 4, B(0xD5, 0x07, 0x05, 0x05)), "I2C tunnel ReadRegister");

    /* a syntax error: no frame layer on I2C -> RxLen 0 (no answer) */
    rm_bus_write(RM_A_DATA, (const uint8_t[]){ 0xD4, 0x06, 0x00 }, 3);
    rm_thread_poll(&g_rm);
    CHECK(g_rb.lst == RM_ST_PN532_DONE && g_rb.lrx == 0, "syntax error -> RxLen 0");

    /* an R command: work-mode snapshot at lend, RF_OP_PN532 to core0 with the data port buffers */
    tp.wm_proto = 0;
    np = g_rb.n;
    rm_bus_write(RM_A_DATA, (const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4);
    rm_thread_poll(&g_rm);
    CHECK(g_rb.n == np + 1 && g_rb.rq[np].op == RF_OP_PN532 && g_rb.rq[np].src == RF_SRC_I2C,
          "InListPassiveTarget -> RF_OP_PN532");
    rf_pn532_job_t *j = g_rb.rq[np].p;
    CHECK(j == &g_rm.pjob && j->pn == (struct pn532 *)&tp && j->in == g_rm.tx && j->n == 4 && j->out == g_rm.rx &&
          j->out_max == RM_DATA_MAX, "PN532 job on the data port buffers");
    CHECK(tp.wm_proto == 0x05, "work mode snapshot before the lend (%02X)", tp.wm_proto);
    fake_init(&f);
    fake_card_mf1k(&f);
    uint16_t r;
    int steps = 0;
    do r = pn532_job_step(j, &BE, &f, scratch); while (r == PN532_EXEC_AGAIN && ++steps < 1000);
    CHECK(r == 12 && eqb(g_rm.rx, 12, B(0xD5, 0x4B, 0x01, 0x01, 0x00, 0x04, 0x08, 0x04, 0xDE, 0xAD, 0xBE, 0xEF)),
          "InList answer in the data port (%u)", r);
    /* the S1 dispatcher's completion: the status slot, then the regmap's bookkeeping */
    rf_status_done(RF_SRC_I2C, g_rb.rq[np].seq, true, RM_ST_PN532_DONE, r, 0);
    rf_rsp_t rs = { RF_OP_PN532, RF_SRC_I2C, g_rb.rq[np].seq, RM_ST_PN532_DONE, r, RF_RC_OK };
    rm_thread_complete(&g_rm, &rs);
    CHECK(rm_idle(&g_rm) && g_rm.tx_hold == 0, "tunnel idle after the completion");
    uint8_t rl[2];
    rm_bus_read(RM_A_RXLEN, rl, 2);
    rm_bus_read(RM_A_DATA, b, 12);
    CHECK(rl[0] == 12 && rl[1] == 0 && b[1] == 0x4B && b[11] == 0xEF, "host reads RxLen and the answer");

    /* out_max: an answer longer than the 256-byte data port never overruns it (canary), it becomes the
     * "buffer overflow" status answer; with out_max = PN532_BODY_MAX the same answer is delivered whole */
    static uint8_t big[PN532_BODY_MAX + 8];
    static uint8_t in3[3] = { 0xD4, 0x42, 0x26 };
    for (uint16_t want_max = RM_DATA_MAX; ; want_max = (uint16_t)PN532_BODY_MAX) {
        pn532_t q;
        pn532_init(&q);
        q.wm_proto = RF_RD_14A;
        memset(big, 0xA5, sizeof big);
        fake_init(&f);
        f.xst[0] = RF_OK; f.nxst = 1; f.xrn = 260;
        for (int i = 0; i < 260; i++) f.xrx[i] = (uint8_t)i;
        rf_pn532_job_t jj = { &q, in3, 3, big, want_max, 0 };
        steps = 0;
        do r = pn532_job_step(&jj, &BE, &f, scratch); while (r == PN532_EXEC_AGAIN && ++steps < 1000);
        if (want_max == RM_DATA_MAX) {
            CHECK(EQ(big, r, 0xD5, 0x43, PN532_ST_BUF_OVERFLOW), "263-byte answer, out_max 256 -> 0x0E (%u)", r);
            bool canary = true;
            for (unsigned i = 3; i < sizeof big; i++) canary = canary && big[i] == 0xA5;
            CHECK(canary, "nothing written past the status answer / out_max");
        } else {
            CHECK(r == 263 && big[2] == 0x00 && big[3] == 0x00 && big[262] == 0x03 && big[263] == 0xA5,
                  "out_max 265: the whole answer (%u)", r);
            break;
        }
    }
    /* pn532_job_finish (continuation ended by the dispatcher) through the same copy */
    {
        pn532_t q;
        pn532_init(&q);
        memset(big, 0xA5, sizeof big);
        rf_pn532_job_t jj = { &q, (const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4, big, 2, 0 };
        CHECK(pn532_job_finish(&jj, scratch) == 0 && big[0] == 0xA5, "finish: too small for any answer -> 0");
        jj.out_max = RM_DATA_MAX;
        r = pn532_job_finish(&jj, scratch);
        CHECK(EQ(big, r, 0xD5, 0x4B, 0x00) && big[3] == 0xA5, "finish: NbTg 0");
    }
    /* a local answer longer than out_max (Diagnose echo) */
    {
        uint8_t din[40] = { 0xD4, 0x00, 0x00 };
        for (int i = 3; i < 40; i++) din[i] = (uint8_t)i;
        memset(big, 0xA5, sizeof big);
        r = pn532_i2c_local(&it, din, 40, big, 16);
        CHECK(EQ(big, r, 0xD5, 0x01, PN532_ST_BUF_OVERFLOW) && big[3] == 0xA5, "local answer > out_max -> 0x0E");
        r = pn532_i2c_local(&it, din, 40, big, RM_DATA_MAX);
        CHECK(r == 40 && big[0] == 0xD5 && big[1] == 0x01 && big[39] == 39, "local Diagnose echo whole (%u)", r);
    }
    g_rb.i2c = NULL;
}

/* ================================================================ RFConfiguration */
static void test_rfconfig(void)
{
    pn532_t p;
    pn532_init(&p);
    fake_t f;
    fake_init(&f);
    uint8_t o[PN532_BODY_MAX];
    uint16_t n;

    n = run(&p, &f, B(0xD4, 0x32, 0x01, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x33) && f.field_calls == 1 && f.field_on && f.field_proto == RF_RD_14A && p.field_on,
          "field on (14A default)");
    n = loc(&p, B(0xD4, 0x04), o);
    CHECK(n == 6 && o[3] == 1, "GetGeneralStatus field 1");
    n = run(&p, &f, B(0xD4, 0x32, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x33) && !f.field_on && !p.field_on, "field off");
    p.wm_proto = RF_RD_14B;
    n = run(&p, &f, B(0xD4, 0x32, 0x01, 0x03), o);   /* AutoRFCA bit ignored */
    CHECK(n == 2 && f.field_proto == RF_RD_14B && p.field_proto == RF_RD_14B, "field on with the work mode");
    f.field_st = RF_PARAM;
    p.wm_proto = RF_RD_FELICA424;
    n = run(&p, &f, B(0xD4, 0x32, 0x01, 0x01), o);
    CHECK(n == 2 && p.field_on && p.field_proto == RF_RD_14B && p.last_err == PN532_ST_NOT_ACCEPT,
          "unsupported work mode leaves the previous field intact");
    p.wm_proto = RF_RD_14B;
    f.field_st = RF_FIELD_OFF;
    n = run(&p, &f, B(0xD4, 0x32, 0x01, 0x01), o);
    CHECK(n == 2 && !p.field_on && p.field_proto == RF_RD_NONE && p.last_err == 0x0A, "field failure recorded");
    f.field_st = RF_OK;

    CHECK(p.t_atr == 0x0B && p.t_retry == 0x0A, "item 2 defaults");
    n = run(&p, &f, B(0xD4, 0x32, 0x02, 0x00, 0x0B, 0x08), o);
    CHECK(EQ(o, n, 0xD5, 0x33) && p.t_atr == 0x0B && p.t_retry == 0x08, "item 2");
    n = run(&p, &f, B(0xD4, 0x32, 0x02, 0x00, 0x20, 0x14), o);
    CHECK(n == 2 && p.t_atr == 16 && p.t_retry == 16, "item 2 clamped to 16");
    CHECK(run(&p, &f, B(0xD4, 0x32, 0x02, 0x00, 0x0B), o) == 0, "item 2 short");
    CHECK(pn532_timeout_nfc(0) == PN532_WAIT_CAP_NFC && pn532_timeout_nfc(1) == 1356u &&
          pn532_timeout_nfc(8) == 1356u * 128u && pn532_timeout_nfc(9) == 1356u * 256u &&
          pn532_timeout_nfc(10) == PN532_WAIT_CAP_NFC && pn532_timeout_nfc(16) == PN532_WAIT_CAP_NFC &&
          pn532_timeout_nfc(200) == PN532_WAIT_CAP_NFC, "timeout codes");

    n = run(&p, &f, B(0xD4, 0x32, 0x04, 0x03), o);
    CHECK(EQ(o, n, 0xD5, 0x33) && p.max_rty_com == 3, "item 4");
    CHECK(p.max_retry_passive == 0xFF && p.max_retry_atr == 0xFF && p.max_retry_psl == 0x01, "item 5 defaults");
    n = run(&p, &f, B(0xD4, 0x32, 0x05, 0x02, 0x00, 0x05), o);
    CHECK(EQ(o, n, 0xD5, 0x33) && p.max_retry_atr == 2 && p.max_retry_psl == 0 && p.max_retry_passive == 5, "item 5");
    CHECK(run(&p, &f, B(0xD4, 0x32, 0x05, 0x02), o) == 0, "item 5 short");

    n = run(&p, &f, B(0xD4, 0x32, 0x0A, 0x5A, 0xF4, 0x3F, 0x11, 0x4D, 0x85, 0x61, 0x6F, 0x26, 0x62, 0x87), o);
    CHECK(EQ(o, n, 0xD5, 0x33) && p.an_a[0] == 0x5A && p.an_a[10] == 0x87, "item 0x0A");
    n = run(&p, &f, B(0xD4, 0x32, 0x0B, 0x69, 0xFF, 0x3F, 0x11, 0x41, 0x85, 0x61, 0x6F), o);
    CHECK(n == 2 && p.an_f[0] == 0x69 && p.an_f[7] == 0x6F, "item 0x0B");
    n = run(&p, &f, B(0xD4, 0x32, 0x0C, 0xFF, 0x04, 0x85), o);
    CHECK(n == 2 && p.an_b[0] == 0xFF && p.an_b[2] == 0x85, "item 0x0C");
    n = run(&p, &f, B(0xD4, 0x32, 0x0D, 0x85, 0x15, 0x8A, 0x85, 0x08, 0xB2, 0x85, 0x01, 0xDA), o);
    CHECK(n == 2 && p.an_dep[0] == 0x85 && p.an_dep[8] == 0xDA, "item 0x0D");
    int fc = f.field_calls;
    static const uint8_t bad_items[] = { 0x00, 0x03, 0x06, 0x09, 0x0E, 0x81, 0xFF };
    for (unsigned i = 0; i < sizeof bad_items; i++)
        CHECK(pn532_exec(&p, &BE, &f, (const uint8_t[]){ 0xD4, 0x32, bad_items[i], 0x00, 0x00, 0x00 }, 6, o,
                         &(uint32_t){ 0 }) == 0, "item %02X -> error frame", bad_items[i]);
    CHECK(f.field_calls == fc, "analog / bad items touch no RF");
    CHECK(run(&p, &f, B(0xD4, 0x32, 0x01), o) == 0, "item without data");
}

/* ================================================================ InListPassiveTarget */
static void test_inlist(void)
{
    pn532_t p;
    fake_t f;
    uint8_t o[PN532_BODY_MAX];
    uint16_t n;

    /* MIFARE Classic 1K: the UM0701 example layout D5 4B 01 01 00 04 08 04 UID */
    pn532_init(&p);
    fake_init(&f);
    fake_card_mf1k(&f);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x01, 0x01, 0x00, 0x04, 0x08, 0x04, 0xDE, 0xAD, 0xBE, 0xEF), "106A MF1K");
    CHECK(!f.act_wupa && f.act_ats_req && f.field_calls == 1 && f.field_proto == RF_RD_14A,
          "REQA (review fix 3), RATS allowed, field");
    CHECK(p.tg_active && p.tg_proto == RF_RD_14A && p.tg_sak == 0x08 && p.tg_uid_len == 4 && p.tg_uid[0] == 0xDE,
          "target recorded");
    n = loc(&p, B(0xD4, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x05, 0x00, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00), "GetGeneralStatus 1 target");
    /* again: field already on with 14A -> not switched again */
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12 && f.field_calls == 1, "field kept");
    /* an ATS from a backend for a SAK without bit5 is not appended */
    f.ats_always = true; f.al = 3; f.ats[0] = 3;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12, "no ATS without SAK bit5 (%u)", n);
    f.ats_always = false;
    /* another protocol on the same instance re-applies the field with its profile */
    static const uint8_t atqb0[12] = { 0x50, 1, 2, 3, 4, 0, 0, 0, 0, 0, 0x81, 0x71 };
    memcpy(f.atqb, atqb0, 12);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x03, 0x00), o);
    CHECK(n == 17 && f.field_calls == 2 && f.field_proto == RF_RD_14B, "field re-applied for 106B");
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12 && f.field_calls == 3 && f.field_proto == RF_RD_14A, "and back to 106A");
    f.field_st = RF_TIMEOUT;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x03, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0) && !p.field_on && p.field_proto == RF_RD_NONE && !p.tg_active,
          "failed 106B switch drops the old A field");
    n = loc(&p, B(0xD4, 0x04), o);
    CHECK(n == 6u && o[2] == PN532_ST_TIMEOUT && !o[3] && !o[4], "field timeout visible with no target");
    f.field_st = RF_OK;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12 && f.field_calls == 5 && f.field_on, "retry 106A explicitly restarts the field");
    f.field_st = RF_TIMEOUT;
    n = run(&p, &f, B(0xD4, 0x32, 0x01, 0x01), o);
    CHECK(n == 2 && !p.field_on && !p.tg_active && !p.tg_uid_len && p.tg_released,
          "failed field reapplication loses the selected card");
    const int before = f.xfer_calls;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x29) && f.xfer_calls == before, "field loss reported without a data exchange");

    /* ISO-DEP card: ATS appended with fAutomaticRATS; not with it off */
    fake_init(&f);
    static const uint8_t uid7[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    memcpy(f.uid, uid7, 7); f.ul = 7; f.atqa[0] = 0x44; f.atqa[1] = 0x03; f.sak = 0x20;
    static const uint8_t ats[6] = { 0x06, 0x75, 0x77, 0x81, 0x02, 0x80 };
    memcpy(f.ats, ats, 6); f.al = 6;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x01, 0x01, 0x03, 0x44, 0x20, 0x07, 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66,
             0x06, 0x75, 0x77, 0x81, 0x02, 0x80), "106A ISO-DEP + ATS (n %u)", n);
    p.params = 0x04;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 15 && !f.act_ats_req, "no RATS without fAutomaticRATS");
    p.params = PN532_PAR_DEFAULT;

    /* NTAG (7-byte UID, SAK 00) */
    fake_init(&f);
    memcpy(f.uid, uid7, 7); f.ul = 7; f.atqa[0] = 0x44; f.atqa[1] = 0x00; f.sak = 0x00;
    n = run(&p, &f, B(0xD4, 0x4A, 0x02, 0x00), o);   /* MaxTg 2 -> one target */
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x01, 0x01, 0x00, 0x44, 0x00, 0x07, 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66), "NTAG");

    /* UID filter (InitiatorData): another UID is "not found" */
    pn532_init(&p);
    p.max_retry_passive = 1;
    fake_init(&f);
    fake_card_mf1k(&f);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00, 0x01, 0x02, 0x03, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && f.act_calls == 2 && g_steps == 2 && !p.tg_active, "UID filter mismatch");
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00, 0xDE, 0xAD, 0xBE, 0xEF), o);
    CHECK(n == 12 && o[2] == 1, "UID filter match");

    /* retries per item 5: 0xFF = infinite (continuation), card at attempt 50 */
    pn532_init(&p);
    fake_init(&f);
    fake_card_mf1k(&f);
    f.act_ok_at = 50;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12 && g_steps == 51 && f.act_calls == 51 && f.beats == 51, "infinite retries: %d steps", g_steps);
    pn532_init(&p);
    fake_init(&f);
    fake_card_mf1k(&f);
    f.act_ok_at = 1000;                           /* 0xFF is "infinite", not 255 retries */
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12 && g_steps == 1001, "infinite beyond 255: %d steps", g_steps);
    pn532_init(&p);
    p.max_retry_passive = 0;
    fake_init(&f);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && g_steps == 1 && p.last_err == 0x01, "MxRtyPassive 0: one attempt");
    p.max_retry_passive = 3;
    fake_init(&f);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 3 && g_steps == 4 && f.act_calls == 4, "MxRtyPassive 3: four attempts");
    /* abort between attempts ends the continuation with NbTg 0 */
    p.max_retry_passive = 0xFF;
    fake_init(&f);
    f.abort_after = 5;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && f.act_calls == 6, "abort between attempts (%d)", f.act_calls);
    /* Zero means the first attempt, which skips the between-attempt abort check. */
    fake_init(&f);
    uint32_t retry = UINT32_MAX;
    n = pn532_exec(&p, &BE, &f, B(0xD4, 0x4A, 0x01, 0x00), o, &retry);
    CHECK(n == PN532_EXEC_AGAIN && retry != 0u, "unlimited retries cannot roll back to first attempt");
    f.abort_after = f.abort_calls;
    n = pn532_exec(&p, &BE, &f, B(0xD4, 0x4A, 0x01, 0x00), o, &retry);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && f.act_calls == 1, "abort still checked at retry counter limit");
    /* the dispatcher ending a continuation for another source */
    n = pn532_exec_finish(&p, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00), "finish InList");
    n = pn532_exec_finish(&p, B(0xD4, 0x40, 0x01, 0x30, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x01), "finish InDataExchange");
    /* field failure: NbTg 0 at once, no retry */
    pn532_init(&p);
    fake_init(&f);
    f.field_st = RF_FIELD_OFF;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && g_steps == 1 && f.act_calls == 0 && p.last_err == 0x0A, "field failure");

    /* FeliCa 212: polling payload, POL_RES copied (LEN first), RD present */
    pn532_init(&p);
    fake_init(&f);
    f.f_n = 20;
    f.f_res[0] = 20; f.f_res[1] = 0x01;
    for (int i = 0; i < 8; i++) { f.f_res[2 + i] = (uint8_t)(0x01 + i); f.f_res[10 + i] = (uint8_t)(0xA0 + i); }
    f.f_res[18] = 0x88; f.f_res[19] = 0xB4;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x01, 0x03), o);
    CHECK(n == 24 && o[2] == 1 && o[3] == 1 && memcmp(o + 4, f.f_res, 20) == 0, "212F answer");
    CHECK(f.f_sc == 0xFFFF && f.f_rc == 0x01 && f.f_tsn == 0x03 && f.field_proto == RF_RD_FELICA212, "212F params");
    CHECK(p.tg_proto == RF_RD_FELICA212 && p.tg_uid_len == 8 && p.tg_uid[0] == 0x01, "212F target");
    n = loc(&p, B(0xD4, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x05, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x10, 0x00), "GetGeneralStatus FeliCa");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x01), o) == 0, "212F short payload");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x06, 0xFF, 0xFF, 0x01, 0x00), o) == 0, "212F not a polling");

    /* 106B: REQB with the AFI, ATQB + ATTRIB_RES length 0 */
    pn532_init(&p);
    fake_init(&f);
    static const uint8_t atqb[12] = { 0x50, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0x00, 0x81, 0x71 };
    memcpy(f.atqb, atqb, 12);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x03, 0x00), o);
    CHECK(n == 17 && o[2] == 1 && memcmp(o + 4, atqb, 12) == 0 && o[16] == 0x00, "106B answer");
    CHECK(f.b_afi == 0x00 && f.field_proto == RF_RD_14B && p.tg_proto == RF_RD_14B && p.tg_uid[0] == 0x11, "106B");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x01, 0x03), o) == 17 && !f.b_afi, "106B defaults to AFI zero");

    /* review m29: found, then a failed InList releases the previous target */
    pn532_init(&p);
    fake_init(&f);
    fake_card_mf1k(&f);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(n == 12 && p.tg_active, "found first");
    f.ul = 0;                                     /* the card left */
    p.max_retry_passive = 0;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && !p.tg_active, "then not found: target dropped");
    n = loc(&p, B(0xD4, 0x04), o);
    CHECK(n == 6 && o[3] == 0x01 && o[4] == 0x00, "GetGeneralStatus NbTg 0 after a failed InList (n %u)", n);
    int xc = f.xfer_calls, mc = f.mf1_calls;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27) && f.xfer_calls == xc && f.mf1_calls == mc, "no exchange with the old target");

    /* review m21 / m22: a POL_RES without response code 01, an ATQB without 0x50 -> NbTg 0 */
    pn532_init(&p);
    p.max_retry_passive = 0;
    fake_init(&f);
    f.f_n = 18; f.f_res[0] = 18; f.f_res[1] = 0x07;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && !p.tg_active && p.last_err == 0x05, "212F bad response code");
    pn532_init(&p);
    p.max_retry_passive = 0;
    fake_init(&f);
    memcpy(f.atqb, atqb, 12);
    f.atqb[0] = 0x51;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x03, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && !p.tg_active && p.last_err == 0x05, "106B ATQB without 0x50");

    /* 424F goes over the fast profile. Jewel: NbTg 0, no RF. */
    fake_init(&f);
    f.nxst = 1;
    f.xst[0] = RF_OK;
    f.xrn = f.xrx[0] = 20;
    f.xrx[1] = 1;
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x02, 0x00, 0xFF, 0xFF, 0x01, 0x00), o);
    CHECK(n == 24u && o[2] == 1 && f.field_proto == RF_RD_FELICA424 && f.job.proto == RF_RD_FELICA424 &&
          f.xfer_calls == 1 && !f.f_calls && EQ(f.tx, f.job.tx_len, 6, 0, 0xFF, 0xFF, 1, 0), "424F");
    CHECK(p.ciu[PN532_CIU_TXMODE] == 0xA2 && p.ciu[PN532_CIU_RXMODE] == 0xA2, "424F CIU");
    fake_init(&f);
    n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x4B, 0x00) && f.field_calls == 0, "Jewel");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x01, 0x05), o) == 0, "BrTy 5");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x00, 0x00), o) == 0, "MaxTg 0");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x03, 0x00), o) == 0, "MaxTg 3");
    CHECK(run(&p, &f, B(0xD4, 0x4A, 0x01), o) == 0, "no BrTy");
}

static void test_poll_select(void)
{
    pn532_t p;
    fake_t f;
    uint8_t o[PN532_BODY_MAX];
    pn532_init(&p);
    fake_init(&f);
    CHECK(!run(&p,&f,B(0xD4,0x60,0,1,0),o) && !run(&p,&f,B(0xD4,0x60,1,0,0),o) &&
          !run(&p,&f,B(0xD4,0x60,1,16,0),o) && !run(&p,&f,B(0xD4,0x60,1,1),o) &&
          !run(&p,&f,B(0xD4,0x60,1,1,0,0x30),o) && !f.field_calls, "poll syntax checked before RF");
    fake_card_mf1k(&f);
    uint16_t n = run(&p,&f,B(0xD4,0x60,1,1,4,0x11,3,0x20,0x10),o);
    CHECK(EQ(o,n,0xD5,0x61,1,0x10,9,1,0,4,8,4,0xDE,0xAD,0xBE,0xEF), "specific type with Ln including Tg");
    CHECK(f.f_calls == 1 && !f.f_rc && !f.f_tsn && f.f_sc == 0xFFFF && f.b_calls == 1 &&
          f.act_calls == 2 && p.tg_active && p.field_on, "mixed poll, wrong A type reset");
    CHECK(run(&p,&f,B(0xD4,0x54,1),o) == 3 && !o[2] && f.act_calls == 2, "active target remains selected");
    run(&p,&f,B(0xD4,0x44,1),o);
    CHECK(p.tg_sleeping && !p.tg_active && !p.mf_authenticated, "deselected identity retained");
    f.uid[0]++;
    CHECK(run(&p,&f,B(0xD4,0x54,1),o) == 3 && o[2] && !p.tg_active && f.act_wupa, "different UID rejected");
    f.uid[0]--;
    n = run(&p,&f,B(0xD4,0x54,1),o);
    CHECK(EQ(o,n,0xD5,0x55,0) && p.tg_active && !p.tg_sleeping, "original card reselected");
    run(&p,&f,B(0xD4,0x44,1),o);
    run(&p,&f,B(0xD4,0x52,1),o);
    CHECK(run(&p,&f,B(0xD4,0x54,1),o) == 3 && o[2] == 0x2B && !p.tg_sleeping, "released identity forgotten");
    f.ul = 7;
    n = run(&p,&f,B(0xD4,0x4A,1,0,0x88,0xDE,0xAD,0xBE,0xEF,0,0,0),o);
    CHECK(n == 15 && o[2] && f.act_wupa, "UID filter with cascade tag");
    f.ul = 10;
    n = run(&p,&f,B(0xD4,0x4A,1,0,0x88,0xDE,0xAD,0xBE,0x88,0xEF,0,0,0,0,0,0),o);
    CHECK(n == 18 && o[2], "UID filter with two cascade tags");
    CHECK(!run(&p,&f,B(0xD4,0x4A,1,0,0x88,0xDE,0xAD,0xBE,0xEF,0,0,0,0,0,0,0),o),
          "malformed cascade tag");
    f.sak = 0x20; f.al = f.ats[0] = 2; f.ats[1] = 5;
    p.params = 0;
    n = run(&p,&f,B(0xD4,0x60,1,1,0x20),o);
    CHECK(n == 22 && o[3] == 0x20 && o[4] == 17 && p.tg_iso_dep && f.act_ats_req,
          "ISO-specific polling forces RATS");
    run(&p,&f,B(0xD4,0x44,1),o);
    CHECK(run(&p,&f,B(0xD4,0x54,1),o) == 3 && !o[2] && p.tg_iso_dep && f.act_ats_req,
          "InSelect restores ISO-DEP after a forced RATS");
    f.f_n = f.f_res[0] = 18; f.f_res[1] = 1;
    n = run(&p,&f,B(0xD4,0x60,1,1,1),o);
    CHECK(n == 24 && o[3] == 0x11 && o[4] == 19 && o[5] == 1 && o[6] == 18 && !p.tg_iso_dep,
          "FeliCa 212 autoselect");
    n = run(&p,&f,B(0xD4,0x4A,1,1),o);
    CHECK(n == 22 && f.f_rc == 1 && f.f_sc == 0xFFFF && !f.f_tsn, "no InitData defaults");
    run(&p,&f,B(0xD4,0x44,0),o);
    f.f_res[2] = 1;
    CHECK(run(&p,&f,B(0xD4,0x54,1),o) == 3 && o[2] && !p.tg_active, "different IDm rejected");
    f.f_res[2] = 0;
    CHECK(run(&p,&f,B(0xD4,0x54,1),o) == 3 && !o[2] && f.f_rc == 1, "FeliCa polling restored");
    n = run(&p,&f,B(0xD4,0x16,0x10),o);
    CHECK(EQ(o,n,0xD5,0x17,0) && !p.field_on && !f.field_on && !p.tg_active && !p.tg_sleeping,
          "PowerDown releases the reader");
    fake_init(&f);
    uint32_t attempt = 0;
    poll_now = UINT32_MAX - 10000u;
    n = pn532_exec(&p,&BE,&f,B(0xD4,0x60,2,15,0),o,&attempt);
    CHECK(n == PN532_EXEC_AGAIN && f.act_calls == 1, "poll retries ignore passive retries");
    poll_now += 2250000u - 1u;
    n = pn532_exec(&p,&BE,&f,B(0xD4,0x60,2,15,0),o,&attempt);
    CHECK(n == PN532_EXEC_AGAIN && f.act_calls == 1, "150 ms units across wrap");
    poll_now++;
    n = pn532_exec(&p,&BE,&f,B(0xD4,0x60,2,15,0),o,&attempt);
    CHECK(EQ(o,n,0xD5,0x61,0) && f.act_calls == 2, "two polls exhausted");
    attempt = 0;
    n = pn532_exec(&p,&BE,&f,B(0xD4,0x60,0xFF,1,0),o,&attempt);
    CHECK(n == PN532_EXEC_AGAIN, "endless poll continues");
    f.abort_after = f.abort_calls;
    n = pn532_exec(&p,&BE,&f,B(0xD4,0x60,0xFF,1,0),o,&attempt);
    CHECK(EQ(o,n,0xD5,0x61,0) && f.act_calls == 3, "abort while waiting");
    n = pn532_exec_finish(&p,B(0xD4,0x60,0xFF,1,0),o);
    CHECK(EQ(o,n,0xD5,0x61,0), "takeover returns empty result");
}

static void test_iso_poll_select(void)
{
    pn532_t p;
    fake_t f;
    uint8_t o[PN532_BODY_MAX];
    pn532_init(&p);
    p.params = 0;   /* only ISO-specific polling and reselect can request RATS */
    fake_init(&f);
    fake_card_mf1k(&f);
    f.sak = 0x20;
    uint16_t n = run(&p,&f,B(0xD4,0x60,1,1,0x20),o);
    CHECK(EQ(o,n,0xD5,0x61,0) && !p.tg_active && !f.field_on && f.act_ats_req,
          "ISO-A poll rejects missing ATS and resets the field");
    f.al = 2;
    f.ats[0] = 3;   /* wrong TL */
    f.ats[1] = 5;
    f.f_n = f.f_res[0] = 18;
    f.f_res[1] = 1;
    n = run(&p,&f,B(0xD4,0x60,1,1,0x20,0x11),o);
    CHECK(n == 24 && o[3] == 0x11 && f.f_calls == 1 && !p.tg_iso_dep,
          "invalid ATS leaves the next poll type eligible");
    f.ats[0] = 2;
    n = run(&p,&f,B(0xD4,0x60,1,1,0x20),o);
    CHECK(n == 16 && o[3] == 0x20 && p.tg_iso_dep, "ISO-A poll succeeds with ATS");
    run(&p,&f,B(0xD4,0x44,1),o);
    f.al = 0;
    n = run(&p,&f,B(0xD4,0x54,1),o);
    CHECK(n == 3 && o[2] && o[2] == p.last_err && p.tg_sleeping && !p.tg_active && f.act_ats_req,
          "InSelect cannot downgrade an ISO-A selection after a lost ATS");
    f.al = 2;
    n = run(&p,&f,B(0xD4,0x54,1),o);
    CHECK(EQ(o,n,0xD5,0x55,0) && p.tg_iso_dep && f.act_ats_req, "InSelect retries forced RATS");

    pn532_init(&p);
    fake_init(&f);
    static const uint8_t atqb[12] = { 0x50, 1, 2, 3, 4, 0, 0, 0, 0, 0, 0x80, 0x71 };
    memcpy(f.atqb, atqb, sizeof atqb);
    n = run(&p,&f,B(0xD4,0x60,1,1,0x23),o);
    CHECK(EQ(o,n,0xD5,0x61,0) && !p.tg_active && !f.xfer_calls, "ISO-B poll skips a raw B card");
    f.atqb[10] = 0x81;
    n = run(&p,&f,B(0xD4,0x60,1,1,0x23),o);
    CHECK(EQ(o,n,0xD5,0x61,0) && !p.tg_active && f.xfer_calls == 1, "ISO-B poll requires ATTRIB_RES");
    f.nxst = 1;
    f.xst[0] = RF_OK;
    f.xrn = 1;
    n = run(&p,&f,B(0xD4,0x60,1,1,0x23),o);
    CHECK(n == 20 && o[3] == 0x23 && p.tg_iso_dep, "ISO-B poll succeeds after ATTRIB");
    run(&p,&f,B(0xD4,0x44,1),o);
    f.xst[0] = RF_NORESP;
    n = run(&p,&f,B(0xD4,0x54,1),o);
    CHECK(n == 3 && o[2] && p.tg_sleeping && !p.tg_active, "InSelect rejects missing ATTRIB_RES");
    f.xst[0] = RF_OK;
    n = run(&p,&f,B(0xD4,0x54,1),o);
    CHECK(EQ(o,n,0xD5,0x55,0) && p.tg_iso_dep, "InSelect retries ATTRIB");
    f.xst[0] = RF_NORESP;
    n = run(&p,&f,B(0xD4,0x4A,1,3,7),o);
    CHECK(n == 17 && p.tg_active && !p.tg_iso_dep, "InList retains raw Type B support");
    run(&p,&f,B(0xD4,0x44,1),o);
    n = run(&p,&f,B(0xD4,0x54,1),o);
    CHECK(EQ(o,n,0xD5,0x55,0) && !p.tg_iso_dep && f.b_afi == 7, "raw B reselect restores AFI");
}

static void list_mf1k(pn532_t *p, fake_t *f, uint8_t sak)
{
    uint8_t o[PN532_BODY_MAX];
    pn532_init(p);
    fake_init(f);
    fake_card_mf1k(f);
    f->sak = sak;
    run(p, f, B(0xD4, 0x4A, 0x01, 0x00), o);
}

/* ================================================================ InDataExchange */
static void test_indata(void)
{
    pn532_t p;
    fake_t f;
    uint8_t o[PN532_BODY_MAX];
    uint16_t n;

    /* MIFARE Classic through mf1 (PN532 MIFARE layout passed verbatim) */
    list_mf1k(&p, &f, 0x08);
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x60, 0x04, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xDE, 0xAD, 0xBE, 0xEF), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x00) && f.mf1_calls == 1 && f.mf1_n == 12 && f.mf1_in[0] == 0x60 &&
          f.mf1_in[1] == 0x04 && f.mf1_in[8] == 0xDE, "auth OK");
    n = loc(&p, B(0xD4, 0x06, 0x63, 0x38), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 8), "Status2 after authentication");
    f.mf1_st = RF_AUTHERR;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x61, 0x04, 0, 0, 0, 0, 0, 0, 0xDE, 0xAD, 0xBE, 0xEF), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x14) && p.last_err == 0x14, "auth error 0x14");
    n = loc(&p, B(0xD4, 0x06, 0x63, 0x38), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0), "Status2 after failed authentication");
    f.mf1_st = RF_OK;
    for (int i = 0; i < 16; i++) f.mf1_out[i] = (uint8_t)(0x10 + i);
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(n == 19 && o[2] == 0 && o[3] == 0x10 && o[18] == 0x1F, "read 16 B");
    static const uint8_t ok_cmds[] = { 0xA0, 0xC0, 0xC1, 0xC2, 0xB0 };
    for (unsigned i = 0; i < sizeof ok_cmds; i++) {
        n = run(&p, &f, (const uint8_t[]){ 0xD4, 0x40, 0x01, ok_cmds[i], 0x04, 1, 2, 3, 4 }, 9, o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x00) && f.mf1_in[0] == ok_cmds[i], "classic %02X", ok_cmds[i]);
    }
    int calls = f.mf1_calls;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x50, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27) && f.mf1_calls == calls, "classic other -> 27");
    f.mf1_st = RF_NAK;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0xA0, 0x00, 1), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x14), "classic NAK");
    /* MaxRtyCOM: timeouts retried as continuation steps */
    f.mf1_st = RF_NORESP;
    p.max_rty_com = 2;
    calls = f.mf1_calls;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x01) && f.mf1_calls == calls + 3 && g_steps == 3, "MaxRtyCOM 2");
    f.mf1_st = RF_CRCERR;
    calls = f.mf1_calls;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x02) && f.mf1_calls == calls + 1, "CRC error not retried");
    /* SAK 0x88 / 0x18 / 0x09 are Classic too; 0x28 (bit5) is ISO-DEP */
    list_mf1k(&p, &f, 0x18);
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(n == 19 && f.mf1_calls == 1, "SAK 18 classic");
    list_mf1k(&p, &f, 0x28);
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27) && f.mf1_calls == 0 && f.xfer_calls == 0, "ISO-DEP -> 27");

    /* NTAG: raw with CRC; WRITE answers a 4-bit ACK */
    list_mf1k(&p, &f, 0x00);
    f.xst[0] = RF_OK; f.nxst = 1;
    for (int i = 0; i < 16; i++) f.xrx[i] = (uint8_t)i;
    f.xrn = 16;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(n == 19 && o[2] == 0 && o[18] == 15, "NTAG read");
    CHECK(f.job.proto == RF_RD_14A && f.job.flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && f.job.tx_len == 2 &&
          f.tx[0] == 0x30 && f.job.wait_nfc == pn532_timeout_nfc(p.t_retry) && f.job.tx_last_bits == 0,
          "NTAG read job");
    f.xrx[0] = 0x0A; f.xrn = 1; f.xrlb = 4;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0xA2, 0x04, 1, 2, 3, 4), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x00) && f.job.flags == RF_XF_TX_CRC, "NTAG write ACK");
    f.xrx[0] = 0x00;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0xA2, 0x04, 1, 2, 3, 4), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x14), "NTAG write NAK");
    f.xst[0] = RF_CRCERR; f.xrlb = 0; f.xrn = 4;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x02), "NTAG CRC error");
    f.xst[0] = RF_PARITYERR;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x03), "NTAG parity");
    f.xst[0] = RF_FRAMEERR;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x05), "NTAG framing");
    /* a legitimate 1-byte answer with 8 valid bits (CHECK_TEARING_EVENT) is data, not ACK/NAK (review m31) */
    f.xst[0] = RF_OK; f.xrx[0] = 0xBD; f.xrn = 1; f.xrlb = 0;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x3E, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x00, 0xBD) && f.job.flags == (RF_XF_TX_CRC | RF_XF_RX_CRC), "NTAG 1-byte data");

    /* COMPATIBILITY_WRITE (A0) on Ultralight/NTAG: two parts, each 4-bit ACKed (review fix) */
    {
        uint8_t w[21] = { 0xD4, 0x40, 0x01, 0xA0, 0x04 };
        for (int i = 0; i < 16; i++) w[5 + i] = (uint8_t)(0x30 + i);
        list_mf1k(&p, &f, 0x00);
        f.xst[0] = RF_OK; f.nxst = 1; f.xack[0] = 0x0A; f.nxack = 1;
        n = run(&p, &f, w, sizeof w, o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x00) && f.xfer_calls == 2 && f.mf1_calls == 0, "A0 compat write ACK ACK (%d)",
              f.xfer_calls);
        CHECK(f.txl_log[0] == 2 && f.tx_log[0][0] == 0xA0 && f.tx_log[0][1] == 0x04 && f.fl_log[0] == RF_XF_TX_CRC,
              "A0 part 1: A0 addr, TX CRC");
        CHECK(f.txl_log[1] == 16 && f.tx_log[1][0] == 0x30 && f.tx_log[1][15] == 0x3F && f.fl_log[1] == RF_XF_TX_CRC,
              "A0 part 2: 16 data bytes, TX CRC");
        /* NAK on part 1: no part 2 */
        list_mf1k(&p, &f, 0x00);
        f.xst[0] = RF_OK; f.nxst = 1; f.xack[0] = 0x00; f.nxack = 1;
        n = run(&p, &f, w, sizeof w, o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x14) && f.xfer_calls == 1, "A0 part 1 NAK");
        /* NAK on part 2 */
        list_mf1k(&p, &f, 0x00);
        f.xst[0] = RF_OK; f.nxst = 1; f.xack[0] = 0x0A; f.xack[1] = 0x01; f.nxack = 2;
        n = run(&p, &f, w, sizeof w, o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x14) && f.xfer_calls == 2, "A0 part 2 NAK");
        /* no answer to part 2 -> 0x01 (MaxRtyCOM 0) */
        list_mf1k(&p, &f, 0x00);
        p.max_rty_com = 0;
        f.xst[0] = RF_OK; f.xst[1] = RF_NORESP; f.nxst = 2; f.xack[0] = 0x0A; f.nxack = 1;
        n = run(&p, &f, w, sizeof w, o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x01) && f.xfer_calls == 2, "A0 part 2 no answer");
        /* a full-byte answer where only an ACK is legal is not an ACK */
        list_mf1k(&p, &f, 0x00);
        f.xst[0] = RF_OK; f.nxst = 1; f.xrx[0] = 0x0A; f.xrn = 1; f.xrlb = 0;
        n = run(&p, &f, w, sizeof w, o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x14) && f.xfer_calls == 1, "A0 full-byte answer");
        /* wrong length: 0x27, nothing sent */
        list_mf1k(&p, &f, 0x00);
        f.xst[0] = RF_OK; f.nxst = 1; f.xack[0] = 0x0A; f.nxack = 1;
        n = run(&p, &f, B(0xD4, 0x40, 0x01, 0xA0, 0x04, 1, 2, 3, 4), o);
        CHECK(EQ(o, n, 0xD5, 0x41, 0x27) && f.xfer_calls == 0, "A0 short -> 27");
    }

    /* Tg checks: MI bit, Tg 2, no target, released by field off */
    list_mf1k(&p, &f, 0x08);
    n = run(&p, &f, B(0xD4, 0x40, 0x41, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27), "MI chaining");
    n = run(&p, &f, B(0xD4, 0x40, 0x02, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27), "Tg 2");
    CHECK(run(&p, &f, B(0xD4, 0x40, 0x01), o) == 0, "no data");
    run(&p, &f, B(0xD4, 0x32, 0x01, 0x00), o);              /* field off under the target */
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x29), "released 0x29");
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27), "then no target 0x27");
    pn532_init(&p);
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27), "never listed 0x27");

    /* 14B target -> 27; FeliCa target -> raw with CRC, the bytes verbatim */
    pn532_init(&p);
    fake_init(&f);
    f.atqb[0] = 0x50;
    run(&p, &f, B(0xD4, 0x4A, 0x01, 0x03, 0x00), o);
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x00, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27) && f.xfer_calls == 0, "14B -> 27");
    pn532_init(&p);
    fake_init(&f);
    f.f_n = 18; f.f_res[0] = 18; f.f_res[1] = 1;
    run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00), o);
    f.xst[0] = RF_OK; f.nxst = 1; f.xrx[0] = 0x0C; f.xrx[1] = 0x07; f.xrn = 2;
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x0A, 0x06, 1, 2, 3, 4, 5, 6, 7, 8), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x00, 0x0C, 0x07) && f.job.proto == RF_RD_FELICA212 &&
          f.job.flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && f.job.tx_len == 10 && f.tx[0] == 0x0A, "FeliCa exchange");
}

/* ================================================================ InCommunicateThru */
static void test_incomm(void)
{
    pn532_t p;
    fake_t f;
    uint8_t o[PN532_BODY_MAX];
    uint16_t n;

    /* flags matrix: TxMode/RxMode bit7, ManualRCV bit4, BitFraming TxLastBits */
    for (int m = 0; m < 64; m++) {
        pn532_init(&p);
        uint8_t txm = (m & 1) ? 0x80 : 0x00, rxm = (m & 2) ? 0x80 : 0x00, man = (m & 4) ? 0x10 : 0x00;
        uint8_t bf = (uint8_t)((m >> 3) & 7);
        pn532_local_exec(&p, NULL, NULL, (const uint8_t[]){ 0xD4, 0x08, 0x63, 0x02, (uint8_t)(txm | 0x04),
                                                            0x63, 0x03, (uint8_t)(rxm | 0x0C), 0x63, 0x0D,
                                                            (uint8_t)(man | 0x01), 0x63, 0x3D, (uint8_t)(bf | 0x80) },
                         14, o);
        uint8_t want = (uint8_t)((txm ? RF_XF_TX_CRC : 0) | (rxm ? RF_XF_RX_CRC : 0) |
                                 (man ? RF_XF_PARITY_OFF | RF_XF_RX_RAW_PAR : 0));
        fake_init(&f);
        f.xst[0] = RF_OK; f.nxst = 1; f.xrn = 0;
        run(&p, &f, B(0xD4, 0x42, 0x93, 0x20), o);
        CHECK(f.job.proto == RF_RD_14A && f.job.flags == want && f.job.tx_last_bits == bf && f.job.tx_len == 2 &&
              f.tx[0] == 0x93, "matrix %d: flags %02X want %02X tlb %u", m, f.job.flags, want, f.job.tx_last_bits);
        uint8_t tl;
        CHECK(pn532_ciu_flags(&p, RF_RD_14B, &tl) == (want & (RF_XF_TX_CRC | RF_XF_RX_CRC)) && tl == 0,
              "14B: CRC flags only (%d)", m);
    }

    /* REQA 7 bits with CRC off, answer ATQA; RxLastBits read back after a 4-bit answer */
    pn532_init(&p);
    fake_init(&f);
    pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x08, 0x63, 0x02, 0x00, 0x63, 0x03, 0x00, 0x63, 0x3D, 0x07), o);
    f.xst[0] = RF_OK; f.nxst = 1; f.xrx[0] = 0x04; f.xrx[1] = 0x00; f.xrn = 2;
    n = run(&p, &f, B(0xD4, 0x42, 0x26), o);
    CHECK(p.field_on && f.field_on && f.field_calls == 1, "raw REQA starts the idle reader");
    CHECK(EQ(o, n, 0xD5, 0x43, 0x00, 0x04, 0x00) && f.job.flags == 0 && f.job.tx_last_bits == 7 &&
          f.job.wait_nfc == PN532_WAIT_CAP_NFC && f.job.rx_max == PN532_BODY_MAX - 3, "REQA");
    fake_init(&f);
    f.xst[0] = RF_OK; f.nxst = 1; f.xrx[0] = 0x0A; f.xrn = 1; f.xrlb = 4;
    n = run(&p, &f, B(0xD4, 0x42, 0xA2, 0x04), o);
    n = pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06, 0x63, 0x3C, 0x63, 0x36), o);
    CHECK(EQ(o, n, 0xD5, 0x07, 0x14, 0x00), "Control RxLastBits 4, Error 0");

    /* status mapping 0x06 / 0x09 / 0x0A / 0x27 / 0x01 and the CIU Error / Coll registers */
    struct { rf_status_t st; uint8_t want, err; bool data; } tab[] = {
        { RF_COLLISION, 0x06, 0x08, true }, { RF_OVERFLOW, 0x09, 0x10, false }, { RF_FIELD_OFF, 0x0A, 0x00, false },
        { RF_PARAM, 0x27, 0x00, false }, { RF_NORESP, 0x01, 0x00, false }, { RF_TIMEOUT, 0x01, 0x00, false },
        { RF_CRCERR, 0x02, 0x04, false }, { RF_PARITYERR, 0x03, 0x02, false }, { RF_FRAMEERR, 0x05, 0x01, false },
    };
    for (unsigned i = 0; i < sizeof tab / sizeof tab[0]; i++) {
        fake_init(&f);
        f.xst[0] = tab[i].st; f.nxst = 1; f.xrx[0] = 0x88; f.xrx[1] = 0x04; f.xrn = 2; f.xcoll = 5;
        n = run(&p, &f, B(0xD4, 0x42, 0x93, 0x20), o);
        CHECK(n == (tab[i].data ? 5 : 3) && o[2] == tab[i].want, "status %d -> %02X (got %02X n %u)", tab[i].st,
              tab[i].want, o[2], n);
        uint16_t r = pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06, 0x63, 0x36, 0x63, 0x3E), o);
        CHECK(r == 4 && o[2] == tab[i].err && (o[3] & 0x20) == (tab[i].st == RF_COLLISION ? 0 : 0x20),
              "Error/Coll after %d: %02X %02X", tab[i].st, o[2], o[3]);
    }
    /* CollPos from rf_xfer_out_t.coll_pos (M3-S1b): 1..31 as is, 32 -> 0, beyond 32 / 0 -> CollPosNotValid */
    {
        const struct { uint16_t pos; uint8_t coll; } cp[] = { { 13, 0x8D }, { 1, 0x81 }, { 32, 0x80 }, { 33, 0xA0 },
                                                              { 0, 0xA0 } };
        for (unsigned i = 0; i < sizeof cp / sizeof cp[0]; i++) {
            fake_init(&f);
            f.xst[0] = RF_COLLISION; f.nxst = 1; f.xrx[0] = 0x88; f.xrn = 1; f.xcoll = cp[i].pos;
            (void)run(&p, &f, B(0xD4, 0x42, 0x93, 0x20), o);
            uint16_t r = pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x06, 0x63, 0x3E), o);
            CHECK(r == 3 && o[2] == cp[i].coll, "CollPos %u -> %02X (got %02X)", cp[i].pos, cp[i].coll, o[2]);
        }
    }
    /* status table itself */
    CHECK(pn532_status_from_rf(RF_OK) == 0x00 && pn532_status_from_rf(RF_AUTHERR) == 0x14 &&
          pn532_status_from_rf(RF_NAK) == 0x14 && pn532_status_from_rf(RF_COLLISION) == 0x06 &&
          pn532_status_from_rf(RF_OVERFLOW) == 0x09 && pn532_status_from_rf(RF_FIELD_OFF) == 0x0A &&
          pn532_status_from_rf((rf_status_t)99) == 0x27, "status table");

    /* MaxRtyCOM on InCommunicateThru: NORESP, NORESP, OK -> 3 steps, OK */
    pn532_init(&p);
    p.max_rty_com = 5;
    fake_init(&f);
    f.xst[0] = RF_NORESP; f.xst[1] = RF_NORESP; f.xst[2] = RF_OK; f.nxst = 3; f.xrn = 1; f.xrx[0] = 0x33;
    n = run(&p, &f, B(0xD4, 0x42, 0x30, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x43, 0x00, 0x33) && g_steps == 3 && f.xfer_calls == 3, "MaxRtyCOM success on 3rd");
    fake_init(&f);
    f.abort_after = 1;   /* the second abort() call is true */
    f.xst[0] = RF_NORESP; f.nxst = 1;
    n = run(&p, &f, B(0xD4, 0x42, 0x30, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x43, 0x01) && f.xfer_calls == 2, "MaxRtyCOM stops on abort");
    /* timeout from item 2 */
    run(&p, &f, B(0xD4, 0x32, 0x02, 0x00, 0x0B, 0x05), o);
    fake_init(&f);
    run(&p, &f, B(0xD4, 0x42, 0x26), o);
    CHECK(f.job.wait_nfc == 1356u * 16u, "wait from item 2 (%u)", f.job.wait_nfc);
    /* with an active FeliCa target: its protocol, no parity flags */
    pn532_init(&p);
    fake_init(&f);
    f.f_n = 18; f.f_res[0] = 18; f.f_res[1] = 1;
    run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00), o);
    pn532_local_exec(&p, NULL, NULL, B(0xD4, 0x08, 0x63, 0x0D, 0x10, 0x63, 0x3D, 0x03), o);
    run(&p, &f, B(0xD4, 0x42, 0x06, 0x00, 0xFF, 0xFF, 0x01, 0x00), o);
    CHECK(f.job.proto == RF_RD_FELICA212 && f.job.flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && f.job.tx_last_bits == 0 &&
          f.job.tx_len == 6, "FeliCa thru");
    CHECK(run(&p, &f, B(0xD4, 0x42), o) == 0, "no data");
    n = loc(&p, B(0xD4, 0x08, 0x63, 2, 0xA2), o);
    CHECK(n == 2, "write 424 kbps TxMode");
    int prior = f.xfer_calls;
    n = run(&p, &f, B(0xD4, 0x42, 6, 0, 255, 255, 1, 0), o);
    CHECK(n == 3 && o[2] == 0x10 && f.xfer_calls == prior, "reject mismatched CIU rates without RF");
    loc(&p, B(0xD4, 0x08, 0x63, 3, 0xA2), o);
    run(&p, &f, B(0xD4, 0x42, 6, 0, 255, 255, 1, 0), o);
    CHECK(f.job.proto == RF_RD_FELICA424 && f.field_proto == RF_RD_FELICA424 && !p.tg_active,
          "changing the CIU rate invalidates the old card");
    loc(&p, B(0xD4, 0x08, 0x63, 2, 0x83, 0x63, 3, 0x83), o);
    run(&p, &f, B(0xD4, 0x42, 5, 0, 0), o);
    CHECK(f.job.proto == RF_RD_14B && f.field_proto == RF_RD_14B, "manual 106B framing");
}

/* ================================================================ InDeselect / InRelease */
static void test_release(void)
{
    pn532_t p;
    fake_t f;
    uint8_t o[PN532_BODY_MAX];
    uint16_t n;
    list_mf1k(&p, &f, 0x08);
    n = run(&p, &f, B(0xD4, 0x44, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x45, 0x00) && f.xfer_calls == 1 && f.tx[0] == 0x50 && f.tx[1] == 0x00 &&
          f.job.flags == RF_XF_TX_CRC && !p.tg_active, "InDeselect HLTA");
    n = run(&p, &f, B(0xD4, 0x44, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x45, 0x00) && f.xfer_calls == 1, "InDeselect nothing");
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27), "after deselect: no target");
    pn532_init(&p);
    fake_init(&f);
    f.f_n = 18; f.f_res[0] = 18; f.f_res[1] = 1;
    run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00), o);
    int fc = f.field_calls;
    n = run(&p, &f, B(0xD4, 0x52, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x53, 0x00) && f.field_calls == fc + 2 && f.field_on && !p.tg_active, "InRelease cycle");
    run(&p, &f, B(0xD4, 0x4A, 0x01, 0x01, 0x00, 0xFF, 0xFF, 0x00, 0x00), o);
    f.field_st = RF_TIMEOUT;
    n = run(&p, &f, B(0xD4, 0x52, 0x00), o);
    CHECK(EQ(o, n, 0xD5, 0x53, PN532_ST_TIMEOUT) && !p.field_on && !p.tg_active && !p.tg_released,
          "InRelease reports a failed field restart without leaving a phantom target");
    n = run(&p, &f, B(0xD4, 0x52, 0x02), o);
    CHECK(EQ(o, n, 0xD5, 0x53, 0x27), "InRelease Tg 2");
    CHECK(run(&p, &f, B(0xD4, 0x52), o) == 0, "InRelease no Tg");
    /* review s17: InRelease after a field-off clears "released": the next exchange is 0x27, not 0x29 */
    list_mf1k(&p, &f, 0x08);
    run(&p, &f, B(0xD4, 0x32, 0x01, 0x00), o);
    CHECK(p.tg_released, "released by field off");
    n = run(&p, &f, B(0xD4, 0x52, 0x01), o);
    CHECK(EQ(o, n, 0xD5, 0x53, 0x00), "InRelease after field off");
    n = run(&p, &f, B(0xD4, 0x40, 0x01, 0x30, 0x04), o);
    CHECK(EQ(o, n, 0xD5, 0x41, 0x27), "InRelease clears released: 0x27");
    CHECK(run(&p, &f, B(0xD4, 0x02), o) == 0 && run(&p, &f, B(0xD5, 0x4A, 0x01, 0x00), o) == 0,
          "exec: local / bad TFI -> error frame");

    /* review fix (§15.11): an ISO-DEP target that got an ATS is in 14443-4 PROTOCOL state, where HLTA is
     * ignored: InDeselect / InRelease send S(DESELECT) C2 (TX + RX CRC) and, without the C2 answer, cycle the
     * field; one listed without RATS (SAK 0x20, fAutomaticRATS off) still gets HLTA */
    static const uint8_t uid7[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    static const uint8_t ats[5] = { 0x05, 0x78, 0x80, 0x70, 0x02 };
    for (int k = 0; k < 4; k++) {
        pn532_init(&p);
        fake_init(&f);
        memcpy(f.uid, uid7, 7); f.ul = 7; f.atqa[0] = 0x44; f.atqa[1] = 0x03; f.sak = 0x20;
        memcpy(f.ats, ats, 5); f.al = 5;
        if (k == 3) p.params = 0x04;              /* no fAutomaticRATS: no ATS */
        n = run(&p, &f, B(0xD4, 0x4A, 0x01, 0x00), o);
        CHECK(n == (k == 3 ? 15 : 20) && p.tg_iso_dep == (k == 3 ? 0 : 1), "ISO-DEP listed (k %d n %u)", k, n);
        f.nxst = 1;
        f.xst[0] = k == 1 ? RF_NORESP : RF_OK;
        f.xrx[0] = k == 2 ? 0xA2 : 0xC2;          /* k 2: a wrong block answers */
        f.xrn = 1;
        fc = f.field_calls;
        n = k & 1 ? run(&p, &f, B(0xD4, 0x44, 0x01), o) : run(&p, &f, B(0xD4, 0x52, 0x01), o);
        CHECK(n == 3 && o[2] == 0x00 && !p.tg_active && !p.tg_iso_dep, "released (k %d)", k);
        if (k == 3) {
            CHECK(f.xfer_calls == 1 && f.txl_log[0] == 2 && f.tx_log[0][0] == 0x50 && f.tx_log[0][1] == 0x00 &&
                      f.fl_log[0] == RF_XF_TX_CRC && f.field_calls == fc,
                  "no ATS: HLTA as before");
            continue;
        }
        CHECK(f.xfer_calls == 1 && f.txl_log[0] == 1 && f.tx_log[0][0] == 0xC2 &&
                  f.fl_log[0] == (RF_XF_TX_CRC | RF_XF_RX_CRC) && f.job.wait_nfc >= 71680u && f.job.proto == RF_RD_14A,
              "S(DESELECT) C2 with TX + RX CRC, FWT_activation window (k %d)", k);
        CHECK(f.field_calls == (k == 0 ? fc : fc + 2) && f.field_on,
              "field cycle only without the C2 answer (k %d calls %d)", k, f.field_calls - fc);
    }
}

/* ================================================================ session (fake io) */
typedef struct {
    uint8_t tx[8192]; uint32_t txn;            /* bytes sent to the host */
    rf_req_t req[64]; uint32_t nreq;           /* posted requests */
    uint16_t abort_seq[16]; uint8_t abort_src[16]; uint32_t naborts;
    uint16_t seq;
    bool full;
} io_t;
static bool io_post(void *c, const rf_req_t *rq)
{
    io_t *x = c;
    if (x->full) return false;
    x->req[x->nreq++ & 63] = *rq;
    return true;
}
static void io_abort(void *c, uint8_t src, uint16_t seq)
{
    io_t *x = c;
    x->abort_src[x->naborts & 15] = src;
    x->abort_seq[x->naborts++ & 15] = seq;
}
static uint16_t io_seq(void *c, uint8_t src) { (void)src; return ++((io_t *)c)->seq; }
static bool io_send(void *c, uint8_t src, const uint8_t *b, uint16_t n)
{
    io_t *x = c;
    (void)src;
    memcpy(x->tx + x->txn, b, n);
    x->txn += n;
    return true;
}

/* parse what the session sent: count ACKs, collect response bodies */
typedef struct { uint32_t acks, errs, nb; uint16_t len[32]; uint8_t body[32][PN532_BODY_MAX]; } sent_t;
static void parse_sent(const io_t *x, sent_t *s)
{
    pn_rx_t r;
    pn_rx_init(&r);
    memset(s, 0, sizeof *s);
    for (uint32_t i = 0; i < x->txn; i++) {
        pn_rx_ev_t e = pn_rx_byte(&r, x->tx[i]);
        if (e == PN_RX_ACK) s->acks++;
        if (e == PN_RX_ERRFRAME) s->errs++;
        if (e == PN_RX_FRAME && s->nb < 32) { s->len[s->nb] = r.len; memcpy(s->body[s->nb], r.body, r.len); s->nb++; }
        CHECK(e != PN_RX_BAD, "session sent a bad frame");
    }
}

static void host_frame(pn532_sess_t *s, const uint8_t *body, uint16_t n)
{
    uint8_t f[PN532_FRAME_MAX];
    uint32_t fl = pn_build_frame(f, body, n);
    CHECK(pn532_sess_rx(s, f, fl) == fl, "frame consumed");
}
#define HOST(s, ...) host_frame(s, B(__VA_ARGS__))
static void host_ack(pn532_sess_t *s) { uint8_t a[6]; pn532_sess_rx(s, a, pn_build_ack(a)); }
static void host_nack(pn532_sess_t *s) { uint8_t a[6]; pn532_sess_rx(s, a, pn_build_nack(a)); }

/* core0 stand-in for one posted request (the fake backend); rc per §3.3 */
static rf_rsp_t core0_exec(const rf_req_t *rq, fake_t *f, bool aborted)
{
    rf_rsp_t rs = { rq->op, rq->src, rq->seq, 0, 0, 0 };
    if (aborted) { rs.rc = RF_RC_ABORTED; return rs; }
    if (rq->op == RF_OP_PN532) {
        rf_pn532_job_t *j = rq->p;
        CHECK(j->pn->lent == 1, "lent while executing");
        uint16_t r;
        do {
            r = pn532_exec(j->pn, &BE, f, j->in, j->n, j->out, &j->attempt);
        } while (r == PN532_EXEC_AGAIN && !fk_abort(f));
        rs.rc = r == PN532_EXEC_AGAIN ? RF_RC_ABORTED : r;
    } else if (rq->op == RF_OP_FIELD) {
        fk_field(f, (rf_rd_proto_t)rq->a[1], rq->a[0] != 0);
    }
    return rs;
}

static void test_session(void)
{
    static pn532_sess_t s;
    static io_t x;
    static sent_t st;
    fake_t f;
    pn532_sess_io_t io = { &x, io_post, io_abort, io_seq, io_send };

    /* local command: ACK then the answer, nothing posted; NACK resends the answer */
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
    HOST(&s, 0xD4, 0x02);
    parse_sent(&x, &st);
    CHECK(st.acks == 1 && st.nb == 1 && st.len[0] == 6 && st.body[0][1] == 0x03 && x.nreq == 0, "local GFV");
    CHECK(memcmp(x.tx, (const uint8_t[]){ 0, 0, 0xFF, 0, 0xFF, 0 }, 6) == 0, "ACK first");
    uint32_t before = x.txn;
    host_nack(&s);
    CHECK(x.txn == before + 13 && memcmp(x.tx + before, x.tx + 6, 13) == 0, "NACK resends the last answer");
    HOST(&s, 0xD5, 0x02);
    parse_sent(&x, &st);
    CHECK(st.errs == 1 && st.acks == 2, "TFI D5 -> ACK + error frame");
    HOST(&s, 0xD4, 0x77);
    parse_sent(&x, &st);
    CHECK(st.errs == 2, "unknown -> error frame");

    /* R command: lent with the whole pn532_t, answered on the response */
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_CDC, false, &io, NULL);
    fake_init(&f);
    fake_card_mf1k(&f);
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    CHECK(x.nreq == 1 && x.req[0].op == RF_OP_PN532 && x.req[0].src == RF_SRC_CDC && x.req[0].seq == 1 &&
          x.req[0].p == &s.job && s.job.pn == &s.pn && s.pn.lent == 1 && pn532_sess_busy(&s), "posted + lent");
    CHECK(s.job.n == 4 && s.job.in[1] == 0x4A && s.job.out == s.out && s.job.out_max == PN532_BODY_MAX, "job");
    parse_sent(&x, &st);
    CHECK(st.acks == 1 && st.nb == 0, "ACK only while in flight");
    host_nack(&s);
    CHECK(x.txn == 6, "NACK in flight: nothing");
    rf_rsp_t rs = core0_exec(&x.req[0], &f, false);
    rf_rsp_t other = rs;
    other.src = RF_SRC_UART;
    CHECK(!pn532_sess_rsp(&s, &other), "other source");
    other = rs; other.seq = 7;
    CHECK(!pn532_sess_rsp(&s, &other), "other seq");
    CHECK(pn532_sess_rsp(&s, &rs) && !pn532_sess_busy(&s) && s.pn.lent == 0, "response taken");
    parse_sent(&x, &st);
    CHECK(st.nb == 1 && st.len[0] == 12 && st.body[0][2] == 1 && st.body[0][8] == 0xDE, "InList answer sent");
    CHECK(s.pn.tg_active && s.pn.field_on, "core0 wrote the lent instance");

    /* ACK-abort: abort_upto(src, seq), no reply even if the answer raced in */
    HOST(&s, 0xD4, 0x40, 0x01, 0x30, 0x04);
    CHECK(x.nreq == 2 && x.req[1].seq == 2, "InDataExchange posted");
    uint32_t txn = x.txn;
    host_ack(&s);
    CHECK(x.naborts == 1 && x.abort_src[0] == RF_SRC_CDC && x.abort_seq[0] == 2 && s.orphan, "ACK abort");
    host_ack(&s);
    CHECK(x.naborts == 2 && s.aborts == 1, "second ACK: abort raised again, counted once");
    rs = core0_exec(&x.req[1], &f, false);   /* core0 finished before it saw the abort */
    CHECK(pn532_sess_rsp(&s, &rs) && x.txn == txn && s.orphans == 1, "raced answer dropped");
    HOST(&s, 0xD4, 0x40, 0x01, 0x30, 0x04);
    host_ack(&s);
    rs = core0_exec(&x.req[2], &f, true);
    CHECK(pn532_sess_rsp(&s, &rs) && s.orphans == 2, "aborted: no reply");
    parse_sent(&x, &st);
    CHECK(st.nb == 1, "no answers for aborted commands");

    /* a frame while lent: held (rest not consumed), abort, processed after the response */
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    uint32_t nreq = x.nreq;
    uint8_t two[64];
    uint32_t tl = pn_build_frame(two, (const uint8_t[]){ 0xD4, 0x02 }, 2);
    tl += pn_build_frame(two + tl, (const uint8_t[]){ 0xD4, 0x00, 0x00, 0x42 }, 4);
    uint32_t used = pn532_sess_rx(&s, two, tl);
    CHECK(used == 8 && s.held && s.orphan && x.abort_seq[(x.naborts - 1) & 15] == x.req[nreq - 1].seq,
          "held after the first frame (%u)", used);
    CHECK(pn532_sess_rx(&s, two + used, tl - used) == 0, "nothing consumed while held");
    rs = core0_exec(&x.req[nreq - 1], &f, true);
    txn = x.txn;
    CHECK(pn532_sess_rsp(&s, &rs) && !s.held, "held frame processed");
    CHECK(pn532_sess_rx(&s, two + used, tl - used) == tl - used, "rest consumed");
    io_t tmp;
    memcpy(tmp.tx, x.tx + txn, x.txn - txn); tmp.txn = x.txn - txn;
    parse_sent(&tmp, &st);
    CHECK(st.acks == 2 && st.nb == 2 && st.body[0][1] == 0x03 && st.body[1][1] == 0x01 && st.body[1][3] == 0x42,
          "GFV then Diagnose after the aborted InList");

    /* lane full: 0x27 at once (InList: NbTg 0; RFConfiguration: D5 33 27) */
    x.full = true;
    txn = x.txn;
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    HOST(&s, 0xD4, 0x32, 0x01, 0x01);
    x.full = false;
    memcpy(tmp.tx, x.tx + txn, x.txn - txn); tmp.txn = x.txn - txn;
    parse_sent(&tmp, &st);
    CHECK(st.nb == 2 && st.len[0] == 3 && st.body[0][2] == 0x00 && st.len[1] == 3 && st.body[1][1] == 0x33 &&
          st.body[1][2] == 0x27 && !pn532_sess_busy(&s) && s.pn.lent == 0 && s.posts_failed == 2, "lane full");
    /* REJECTED and rc 0 */
    HOST(&s, 0xD4, 0x42, 0x26);
    rs = (rf_rsp_t){ RF_OP_PN532, RF_SRC_CDC, x.req[x.nreq - 1].seq, 0, 0, RF_RC_REJECTED };
    txn = x.txn;
    pn532_sess_rsp(&s, &rs);
    memcpy(tmp.tx, x.tx + txn, x.txn - txn); tmp.txn = x.txn - txn;
    parse_sent(&tmp, &st);
    CHECK(st.nb == 1 && st.body[0][1] == 0x43 && st.body[0][2] == 0x27, "REJECTED -> 27");
    HOST(&s, 0xD4, 0x42, 0x26);
    rs = (rf_rsp_t){ RF_OP_PN532, RF_SRC_CDC, x.req[x.nreq - 1].seq, 0, 0, 0 };
    pn532_sess_rsp(&s, &rs);
    memcpy(tmp.tx, x.tx + txn, x.txn - txn); tmp.txn = x.txn - txn;
    parse_sent(&tmp, &st);
    CHECK(st.errs == 1, "rc 0 -> error frame");

    /* disconnect while in flight: orphan, re-init after the response, FIELD off (same source) */
    s.pn.params = 0x00;
    s.pn.field_on = true;
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    nreq = x.nreq;
    uint32_t nab = x.naborts;
    pn532_sess_disconnect(&s);
    CHECK(x.naborts == nab + 1 && s.orphan && s.reinit && s.last_n == 0, "disconnect in flight");
    txn = x.txn;
    rs = core0_exec(&x.req[nreq - 1], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs) && x.txn == txn, "orphaned reply dropped");
    CHECK(s.pn.params == PN532_PAR_DEFAULT && !s.pn.field_on && !s.pn.tg_active && !s.reinit, "re-initialised");
    CHECK(x.nreq == nreq + 1 && x.req[nreq].op == RF_OP_FIELD && x.req[nreq].src == RF_SRC_CDC && x.req[nreq].a[0] == 0,
          "FIELD off posted");
    rs = core0_exec(&x.req[nreq], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs) && s.field_seq == 0 && x.txn == txn, "FIELD response taken silently");
    host_nack(&s);
    CHECK(x.txn == txn, "no resend across a disconnect");
    /* disconnect when idle: immediate re-init; FIELD off only if the field was on */
    nreq = x.nreq;
    pn532_sess_disconnect(&s);
    CHECK(x.nreq == nreq, "idle, field off: nothing posted");
    s.pn.field_on = true;
    pn532_sess_disconnect(&s);
    CHECK(x.nreq == nreq + 1 && x.req[nreq].op == RF_OP_FIELD, "idle, field on: FIELD off");

    rs = core0_exec(&x.req[nreq], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs) && pn532_sess_poll(&s), "idle close complete");

    /* No post credit at disconnect. Repeat the line-state edge, then retry
     * without any RX and keep the next command behind the cleanup. */
    x.full = true;
    s.pn.field_on = true;
    const uint32_t failed = s.posts_failed;
    pn532_sess_disconnect(&s);
    pn532_sess_disconnect(&s);
    CHECK(s.field_pending && s.posts_failed == failed + 1u && !pn532_sess_poll(&s),
          "field-off survives a full request lane and another disconnect");
    nreq = x.nreq;
    const uint16_t held_seq = x.seq;
    for (int poll = 0; poll < 16; poll++) (void)pn532_sess_poll(&s);
    CHECK(x.seq == held_seq, "a full lane does not burn sequence numbers");
    x.full = false;
    CHECK(!pn532_sess_poll(&s) && !pn532_sess_poll(&s) && x.nreq == nreq + 1u &&
          x.req[nreq].a[2] == RF_FIELD_PN532_CLOSE && !s.field_pending &&
          !pn532_sess_rx(&s, (const uint8_t[]){0}, 1u), "one conditional cleanup before the next request");
    rs = core0_exec(&x.req[nreq], &f, true);
    CHECK(pn532_sess_rsp(&s, &rs) && !pn532_sess_poll(&s) && x.nreq == nreq + 2u,
          "an aborted release is still owed");
    rs = core0_exec(&x.req[nreq + 1u], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs) && pn532_sess_poll(&s), "release completed once");

    /* HSU wake-up while in flight = reconnect (UART only) */
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    pn532_sess_rx(&s, (const uint8_t[]){ 0x55, 0x55, 0x00, 0x00 }, 4);
    CHECK(s.disconnects == 1 && s.orphan && x.naborts == 1, "wake-up in flight (UART)");
    pn532_sess_rx(&s, (const uint8_t[]){ 0x55, 0x55, 0x00 }, 3);
    CHECK(s.disconnects == 2, "again");
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
    pn532_sess_rx(&s, (const uint8_t[]){ 0x55, 0x55, 0x00, 0x00 }, 4);
    CHECK(s.disconnects == 0, "wake-up idle: normal");
    pn532_sess_init(&s, RF_SRC_CDC, false, &io, NULL);
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    pn532_sess_rx(&s, (const uint8_t[]){ 0x55, 0x55, 0x00, 0x00 }, 4);
    CHECK(s.disconnects == 0 && !s.orphan, "CDC: 55 55 is not a reconnect");

    /* review s10: disconnect while a frame is held -> the held frame is never ACKed, answered or posted */
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
    fake_init(&f);
    fake_card_mf1k(&f);
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    nreq = x.nreq;
    {
        uint8_t hf[16];
        uint32_t hl = pn_build_frame(hf, (const uint8_t[]){ 0xD4, 0x4A, 0x01, 0x00 }, 4);
        (void)pn532_sess_rx(&s, hf, hl);
        CHECK(s.held, "frame held while in flight");
    }
    pn532_sess_disconnect(&s);
    CHECK(!s.held, "disconnect drops the held frame");
    txn = x.txn;
    rs = core0_exec(&x.req[nreq - 1], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs), "orphan taken");
    CHECK(x.txn == txn && s.frames == 1, "held frame never ACKed or answered (sent %u)", x.txn - txn);
    for (uint32_t i = nreq; i < x.nreq; i++)
        CHECK(x.req[i & 63].op != RF_OP_PN532, "held frame never posted");

    /* review s12: a partial frame of the old connection never completes with the new one's bytes */
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
    pn532_sess_rx(&s, (const uint8_t[]){ 0x00, 0x00, 0xFF, 0x02, 0xFE, 0xD4 }, 6);
    pn532_sess_disconnect(&s);
    pn532_sess_rx(&s, (const uint8_t[]){ 0x02, 0x2A, 0x00 }, 3);
    CHECK(x.txn == 0 && s.frames == 0, "old partial frame discarded on disconnect");
    HOST(&s, 0xD4, 0x02);
    parse_sent(&x, &st);
    CHECK(st.acks == 1 && st.nb == 1 && st.body[0][1] == 0x03, "new connection works");

    /* review m6: an RFConfig work mode written by the I2C host (straight into the regmap, not through the
     * tunnel) reaches the next UART/CDC R command: the session snapshots it at lend time */
    memset(&x, 0, sizeof x);
    rm_fresh();
    pn532_sess_init(&s, RF_SRC_CDC, false, &io, &g_rm);
    fake_init(&f);
    rm_bus_write(RM_A_RFCONFIG, (const uint8_t[]){ 0x05, 0x05 }, 2);   /* the I2C master's own write, 0x0505 */
    HOST(&s, 0xD4, 0x42, 0x26);
    CHECK(x.nreq == 1 && s.pn.wm_proto == 0x05, "work mode snapshot at lend (%02X)", s.pn.wm_proto);
    rs = core0_exec(&x.req[0], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs) && f.xfer_calls >= 1 && f.job.proto == 0x05, "R command on the I2C work mode");
    rm_bus_write(RM_A_RFCONFIG, (const uint8_t[]){ 0x01, 0x01 }, 2);
    HOST(&s, 0xD4, 0x42, 0x26);
    rs = core0_exec(&x.req[1], &f, false);
    CHECK(pn532_sess_rsp(&s, &rs) && f.job.proto == 0x01, "and its change");

    /* SetSerialBaudRate: applied only after the host's ACK */
    memset(&x, 0, sizeof x);
    pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
    HOST(&s, 0xD4, 0x10, 0x07);
    CHECK(pn532_sess_take_baud(&s) == 0, "not before the ACK");
    host_ack(&s);
    CHECK(pn532_sess_take_baud(&s) == 921600u && pn532_sess_take_baud(&s) == 0, "after the ACK");
    HOST(&s, 0xD4, 0x10, 0x04);
    HOST(&s, 0xD4, 0x02);
    host_ack(&s);
    CHECK(pn532_sess_take_baud(&s) == 0, "a new frame instead of the ACK cancels");
    HOST(&s, 0xD4, 0x10, 0x05);
    host_ack(&s);
    CHECK(pn532_sess_take_baud(&s) == 0, "refused code");
    pn532_sess_init(&s, RF_SRC_CDC, false, &io, NULL);
    for (uint8_t rate = 0; rate <= 8; rate++) {
        memset(&x, 0, sizeof x);
        HOST(&s, 0xD4, 0x10, rate);
        CHECK(s.last_n == 9u && s.out[0] == 0xD5 && s.out[1] == 0x11, "CDC baud %u", rate);
        host_ack(&s);
        CHECK(!pn532_sess_take_baud(&s), "no hardware baud change for USB");
    }
}

/* ================================================================ scripted libnfc-style session, real mailbox */
static bool mb_post(void *c, const rf_req_t *rq) { (void)c; return rf_mb_req_push(rf_mb_lane_for_op(rq->op), rq); }
static void mb_abort(void *c, uint8_t src, uint16_t seq) { (void)c; rf_mb_abort_upto((rf_src_t)src, seq); }
static uint16_t mb_seq(void *c, uint8_t src) { (void)c; return rf_mb_next_seq((rf_src_t)src); }

/* the dispatcher stand-in: pop every request, run it (continuations step by step), push the response */
static int core0_drain(fake_t *f)
{
    rf_req_t rq;
    int n = 0;
    while (rf_mb_req_pop(&rq)) {
        bool ab = rf_mb_req_aborted(&rq);
        f->use_mb_abort = true; f->mb_src = rq.src; f->mb_seq = rq.seq;
        rf_rsp_t rs = core0_exec(&rq, f, ab);
        CHECK(rf_mb_rsp_push(&rs), "rsp push");
        n++;
    }
    return n;
}
static void core1_drain(pn532_sess_t *s)
{
    rf_rsp_t rs;
    while (rf_mb_rsp_pop(&rs)) CHECK(pn532_sess_rsp(s, &rs), "response belongs to the session");
}

static void test_libnfc_script(void)
{
    static pn532_sess_t s;
    static io_t x;
    static sent_t st;
    fake_t f;
    pn532_sess_io_t io = { &x, mb_post, mb_abort, mb_seq, io_send };
    rf_mb_init();
    memset(&x, 0, sizeof x);
    fake_init(&f);
    fake_card_mf1k(&f);
    f.act_ok_at = 2;                              /* the card shows up at the third attempt */
    for (int i = 0; i < 16; i++) f.mf1_out[i] = (uint8_t)(0xB0 + i);
    rm_fresh();
    pn532_sess_init(&s, RF_SRC_UART, true, &io, &g_rm);

    /* wake-up preamble + SAMConfiguration (pn532_uart_wakeup + pn53x_SAMConfiguration) */
    uint8_t buf[64];
    uint32_t bl = 0;
    buf[bl++] = 0x55; buf[bl++] = 0x55;
    for (int i = 0; i < 14; i++) buf[bl++] = 0x00;
    bl += pn_build_frame(buf + bl, (const uint8_t[]){ 0xD4, 0x14, 0x01, 0x00 }, 4);
    CHECK(pn532_sess_rx(&s, buf, bl) == bl, "wake-up + SAM consumed");
    HOST(&s, 0xD4, 0x00, 0x00, 'l', 'i', 'b', 'n', 'f', 'c');     /* pn53x_check_communication */
    HOST(&s, 0xD4, 0x02);                                          /* GetFirmwareVersion */
    HOST(&s, 0xD4, 0x12, 0x14);                                    /* SetParameters */
    HOST(&s, 0xD4, 0x32, 0x05, 0xFF, 0x01, 0x05);                  /* RFConfiguration MaxRetries */
    CHECK(core0_drain(&f) == 1, "RFConfiguration via core0");
    core1_drain(&s);
    HOST(&s, 0xD4, 0x32, 0x01, 0x01);                              /* field on */
    core0_drain(&f);
    core1_drain(&s);
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);                              /* InListPassiveTarget 106A */
    core0_drain(&f);
    core1_drain(&s);
    CHECK(f.act_calls == 3, "InList attempts %d", f.act_calls);
    HOST(&s, 0xD4, 0x40, 0x01, 0x60, 0x07, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xDE, 0xAD, 0xBE, 0xEF);
    core0_drain(&f);
    core1_drain(&s);
    CHECK(f.mf1_calls == 1 && f.mf1_in[0] == 0x60 && f.mf1_in[1] == 0x07 && f.mf1_n == 12, "auth through mf1");
    HOST(&s, 0xD4, 0x40, 0x01, 0x30, 0x04);                        /* read block 4 */
    core0_drain(&f);
    core1_drain(&s);
    HOST(&s, 0xD4, 0x08, 0x00, 0x08, 0x05, 0x00, 0x09, 0x05);      /* T5.3 work mode 0x0505 */
    HOST(&s, 0xD4, 0x52, 0x00);                                    /* InRelease */
    core0_drain(&f);
    core1_drain(&s);
    f.xst[0] = RF_OK; f.nxst = 1; f.xrx[0] = 0x50; f.xrn = 1; f.xfer_calls = 0;
    HOST(&s, 0xD4, 0x42, 0x05, 0x00, 0x00);                        /* REQB raw on the work mode */
    core0_drain(&f);
    core1_drain(&s);
    CHECK(f.job.proto == RF_RD_14B, "work-mode thru proto %02X", f.job.proto);
    CHECK(rm_reg16(&g_rm, RM_A_RFCONFIG) == 0x0505, "the UART work mode is the regmap's RFConfig");
    HOST(&s, 0xD4, 0x32, 0x01, 0x00);                              /* field off */
    core0_drain(&f);
    core1_drain(&s);

    parse_sent(&x, &st);
    uint32_t want = 13u;
    CHECK(st.acks == want && st.nb == want && st.errs == 0, "one ACK + one answer per command (%u %u)", st.acks, st.nb);
    uint32_t k = 0;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x15)), "SAM"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x01, 0x00, 'l', 'i', 'b', 'n', 'f', 'c')), "Diagnose"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x03, 0x32, 0x01, 0x06, 0x07)), "GFV"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x13)), "SetParameters"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x33)), "MaxRetries"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x33)), "field on"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x4B, 0x01, 0x01, 0x00, 0x04, 0x08, 0x04, 0xDE, 0xAD, 0xBE, 0xEF)),
          "InList"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x41, 0x00)), "auth"); k++;
    CHECK(st.len[k] == 19 && st.body[k][2] == 0x00 && st.body[k][3] == 0xB0 && st.body[k][18] == 0xBF, "read"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x09)), "WriteRegister"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x53, 0x00)), "InRelease"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x43, 0x00, 0x50)), "thru"); k++;
    CHECK(eqb(st.body[k], st.len[k], B(0xD5, 0x33)) && !f.field_on, "field off"); k++;
    CHECK(rf_mb_inflight() == 0 && !pn532_sess_busy(&s) && s.pn.lent == 0, "nothing left in flight");

    /* the same session with an ACK-abort of an endless InList through the real abort_upto */
    fake_init(&f);                                /* no card */
    HOST(&s, 0xD4, 0x32, 0x05, 0xFF, 0x01, 0xFF);
    core0_drain(&f);
    core1_drain(&s);
    HOST(&s, 0xD4, 0x4A, 0x01, 0x00);
    rf_req_t rq;
    CHECK(rf_mb_req_pop(&rq) && rq.op == RF_OP_PN532, "InList popped");
    rf_pn532_job_t *j = rq.p;
    uint32_t steps = 0;
    uint16_t r;
    do {                                          /* core0 runs 20 attempts, then the host gives up */
        r = pn532_exec(j->pn, &BE, &f, j->in, j->n, j->out, &j->attempt);
        if (++steps == 20) host_ack(&s);
    } while (r == PN532_EXEC_AGAIN && !rf_mb_abort_check((rf_src_t)rq.src, rq.seq) && steps < 1000);
    CHECK(r == PN532_EXEC_AGAIN && steps == 20, "continuation stopped by the ACK-abort (%u)", steps);
    rf_rsp_t rs = { rq.op, rq.src, rq.seq, 0, 0, RF_RC_ABORTED };
    rf_mb_rsp_push(&rs);
    uint32_t txn = x.txn;
    core1_drain(&s);
    CHECK(x.txn == txn && !pn532_sess_busy(&s), "ABORTED: no reply");
    HOST(&s, 0xD4, 0x02);
    CHECK(x.txn > txn, "next command answered");
}

/* M3-S4 host_link contract: host_link feeds the UART ring to the session in chunks and, when
 * pn532_sess_rx consumes fewer bytes than offered (a frame held while the instance is lent), keeps the rest
 * and feeds it after the in-flight response. With a "slow" core0 (it answers only when the session holds a
 * frame, or at the end) the wire output must be the same for every chunk split. Stream: HSU wake-up +
 * SAMConfiguration, GetFirmwareVersion, InListPassiveTarget (R, lent), GetFirmwareVersion while lent (held,
 * aborts the InList: no InList answer), the host's ACK, a NACK (resend), an extended InDataExchange (R; no
 * target -> 0x27). */
static io_t g_cx;
static void chunk_respond(pn532_sess_t *s, fake_t *f)
{
    const rf_req_t *rq = &g_cx.req[(g_cx.nreq - 1u) & 63];
    bool ab = false;
    for (uint32_t i = 0; i < g_cx.naborts && i < 16u; i++) {
        if (g_cx.abort_seq[i] == rq->seq) ab = true;
    }
    rf_rsp_t rs = core0_exec(rq, f, ab);
    CHECK(pn532_sess_rsp(s, &rs), "response taken (seq %u)", rq->seq);
}
static void test_chunking(void)
{
    static uint8_t st[640];
    uint32_t n = 0;
    st[n++] = 0x55; st[n++] = 0x55;
    for (int i = 0; i < 14; i++) st[n++] = 0x00;
    n += pn_build_frame(st + n, B(0xD4, 0x14, 0x01, 0x14, 0x01));
    n += pn_build_frame(st + n, B(0xD4, 0x02));
    n += pn_build_frame(st + n, B(0xD4, 0x4A, 0x01, 0x00));
    n += pn_build_frame(st + n, B(0xD4, 0x02));
    n += pn_build_ack(st + n);
    n += pn_build_nack(st + n);
    uint8_t ext[262];
    ext[0] = 0xD4; ext[1] = 0x40; ext[2] = 0x01;
    for (unsigned i = 3; i < sizeof ext; i++) ext[i] = (uint8_t)i;
    n += pn_build_frame(st + n, ext, sizeof ext);
    static uint8_t ref[1024];
    uint32_t nref = 0;
    for (uint32_t c = 1; c <= 80; c++) {
        static pn532_sess_t s;
        fake_t f;
        pn532_sess_io_t io = { &g_cx, io_post, io_abort, io_seq, io_send };
        memset(&g_cx, 0, sizeof g_cx);
        pn532_sess_init(&s, RF_SRC_UART, true, &io, NULL);
        fake_init(&f);
        fake_card_mf1k(&f);
        bool stuck = false;
        for (uint32_t o = 0; o < n && !stuck;) {
            const uint32_t k = c < n - o ? c : n - o;
            uint8_t ch[80];
            memcpy(ch, st + o, k);
            o += k;
            for (uint32_t used = 0; used < k;) {
                used += pn532_sess_rx(&s, ch + used, k - used);
                if (used < k) {
                    if (!s.held) { stuck = true; break; }
                    chunk_respond(&s, &f);   /* the held frame's abort -> RF_RC_ABORTED, then it runs */
                }
            }
        }
        CHECK(!stuck, "chunk %u: not consumed without a held frame", c);
        while (pn532_sess_busy(&s)) chunk_respond(&s, &f);
        if (c == 1) {
            memcpy(ref, g_cx.tx, g_cx.txn);
            nref = g_cx.txn;
            sent_t sn;
            parse_sent(&g_cx, &sn);
            CHECK(sn.acks == 5 && sn.nb == 5 && sn.body[0][1] == 0x15 && sn.body[1][1] == 0x03 &&
                      sn.body[2][1] == 0x03 && sn.body[3][1] == 0x03 && sn.len[4] == 3 && sn.body[4][1] == 0x41 &&
                      sn.body[4][2] == 0x27 && s.aborts == 1 && s.disconnects == 0,
                  "reference: 5 ACKs; SAM, GFV, GFV, GFV (NACK), 0x27; InList aborted (acks %u nb %u)", sn.acks, sn.nb);
        } else {
            CHECK(g_cx.txn == nref && memcmp(g_cx.tx, ref, nref) == 0, "chunk %u: same wire output", c);
        }
    }
}

int main(void)
{
    rm_fresh();
    test_local();
    test_tunnel();
    test_i2c_tunnel();
    test_rfconfig();
    test_inlist();
    test_poll_select();
    test_iso_poll_select();
    test_indata();
    test_incomm();
    test_release();
    test_session();
    test_libnfc_script();
    test_chunking();
    printf("test_pn532_cmd: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? EXIT_FAILURE : EXIT_SUCCESS;
}
