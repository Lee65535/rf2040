// SPDX-License-Identifier: MIT
/* FeLeeCa-style `reader` console commands: the parser (core1) and the step machine (core0) over the PN532
 * backend. See reader_cmd.h and docs/reader-console.md (the contract; §9 "As built" lists the decisions taken
 * here). Pure C: no SDK headers; libc string functions only (flash code, not on a timed path).
 *
 * Shape of a step (reader_cmd_step): validate the lent job again, check the session, run ONE bounded piece of
 * the command through the helpers below and write that piece's text whole into job->out. Every exchange goes
 * through rd_gate() first (be->abort(): the request was aborted -> the step ends with RF_RC_ABORTED and no
 * text; be->beat(): the dispatcher's liveness beat), and every backend slot is called from exactly one small
 * noinline helper (rd_field, rd_activate, rd_fpoll, rd_xfer, rd_mf1, rd_reqb, rd_gate) so that
 * tools/stack_depth_app.cfg can name each indirect call site (as aime_cmd.c's AIME_RF_CALL helpers).
 *
 * Text is built with the small put_* appenders (no printf: its stack and flash cost on core0), CRLF line ends,
 * upper-case hex. Each appender clips at READER_OUT_MAX; the static asserts below prove the clip never acts. */
#include "reader_cmd.h"
#include "carrier/v1_0_0_diag.h"
#include "rf_tx.h"

#include <string.h>

#include "felica_cmd.h"
#include "iso15693_cmd.h"
#include "iso15693_frame.h"
#include "iso15693_vcd.h"
#include "mf1_reader.h"      /* MF1_CMD_* */
#include "rf2040_pins.h"     /* RF_DAC_TOP (reader dac) */
#include "rf_reader.h"       /* reader dac / bias controls and ISO 15693 poll hooks */

/* Give each backend callback a stable caller name in tools/stack_depth_app.cfg (aime_cmd.c's rule). */
#if defined(RF_FIRMWARE) && defined(__GNUC__) && !defined(__clang__)
#define RD_RF_CALL __attribute__((noinline, noclone))
#else
#define RD_RF_CALL
#endif

/* ---------------------------------------------------------------- limits and worst-case texts */

#define RD_V_BLOCK_MAX   32u     /* ISO/IEC 15693-3: blocks of up to 256 bits */
#define RD_INV_MAX       16u     /* tags `reader vinv` lists */
#define RD_F_RX          64u     /* FeliCa answers read here: Read (1 block) 29 B, RSC 11 + 2 x 16 = 43 B */
#define RD_UL_WAIT_NFC   16384u            /* Ultralight READ reply-start allowance in carrier cycles */
/* 15693 exchanges one step may make (contract §4 "one step is bounded"). The mask recursion of `vinv` pushes a
 * 16-slot child round for every slot it counts as collided, and CRC / framing noise counts: at depth
 * ISO15693_VCD_DEPTH_MAX a field of noise is 1 + 16 + 256 + 4096 + 65536 rounds (over a million exchanges, tens of
 * minutes with core0 in one request). 32 rounds of 16 slots separate 16 real tags with room to spare (each tag
 * subtree needs at most ISO15693_VCD_DEPTH_MAX rounds per branch); past it the inventory ends as a transport
 * error (`err rf` after the tag lines found). vinfo / vblk / vdump need at most 16 + 1 + 2. */
#define RD_V_XCH_MAX     (32u * 16u)

/* job->flags */
#define RD_FL_SIZED      0x01u   /* vdump: Get System Information gave the count and the block size */
#define RD_FL_RSC_NONE   0x02u   /* fsys: no (usable) Request System Code answer */

/* job->a1 for the DAC and bias controls */
enum { RD_SET = 0, RD_DAC_AUTO = 1, RD_QUERY = 2 };

#define SL(s) (sizeof(s) - 1u)
_Static_assert(RD_INV_MAX * SL("tag uid=E004015012345678 dsfid=00\r\n") + SL("ok tags=16 collisions=4294967295\r\n")
               <= READER_OUT_MAX, "vinv: 16 tags and the status line fit one step");
_Static_assert(READER_FREAD_MAX * SL("blk 255 00112233445566778899AABBCCDDEEFF\r\n") + SL("err status sf1=FF sf2=FF\r\n")
               <= READER_OUT_MAX, "fread: 6 blocks and the status line fit one step");
_Static_assert(SL("blk FF svc=000B 00112233445566778899AABBCCDDEEFF\r\nok\r\n") <= READER_OUT_MAX, "fblk");
_Static_assert(SL("sys 88B4 idm=0123456789ABCDEF pmm=0123456789ABCDEF name=amusement-ic\r\n") +
               SL("ok systems=16 rsc=none\r\n") <= READER_OUT_MAX, "fsys: one system and the status line");
_Static_assert(4u * SL("255 00112233\r\n") + SL("ok len=1024 crc=ABCD\r\n") <= READER_OUT_MAX &&
               4u * SL("255 00112233\r\n") + SL("err read len=1020 crc=ABCD\r\n") <= READER_OUT_MAX, "udump step");
_Static_assert(SL("blk 255 00112233445566778899AABBCCDDEEFF\r\nok\r\n") <= READER_OUT_MAX, "mblk");
_Static_assert(SL("card tech=nfca uid=00112233445566778899 sak=00 atqa=0000\r\nok cards=1\r\n") <= READER_OUT_MAX &&
               SL("card tech=iso14b pupi=00112233 atqb=00112233445566778899AABBCCDDEEFF\r\nok cards=1\r\n")
               <= READER_OUT_MAX, "poll");
_Static_assert(SL("ok uid=E004015012345678 mfr=nxp blocks=256 bsize=32 afi=00 dsfid=00 ic=00\r\n") <= READER_OUT_MAX,
               "vinfo");
_Static_assert(SL("255 ") + 2u * RD_V_BLOCK_MAX + 2u + SL("err reader-closed blk=255 blocks=256 len=8192 crc=ABCD\r\n")
               <= READER_OUT_MAX, "vblk / vdump step: one 32-byte block and the longest status line");
_Static_assert(SL("ok dac=65535 top=65535\r\n") <= READER_OUT_MAX, "dac");
_Static_assert(SL("ok bias=high\r\n") <= READER_OUT_MAX, "bias");
_Static_assert(SL("ok uid=04112233445566 version=0004040201001303 model=ntag216 pages=231\r\n") <= READER_OUT_MAX,
               "uinfo");
_Static_assert(READER_FSYS_MAX <= FELICA_CMD_SYSTEMS_MAX, "every system code a card lists fits job->sys");
_Static_assert(ISO15693_VCD_RX_MAX >= 1u + RD_V_BLOCK_MAX + 2u, "a 32-byte block answer fits the VCD window");

/* ---------------------------------------------------------------- core0 state (static: core0's stack is small) */

static iso15693_vcd_t s_vcd;               /* the VCD (its inventory DFS stack is ~250 B): one instance */
static iso15693_inv_t s_inv[RD_INV_MAX];   /* vinv / vinfo / vblk / vdump inventory results */
static uint8_t s_rx[RD_F_RX + 2u];         /* FeliCa / Ultralight / 15693 answers (+2: the CRC's room) */

/* ---------------------------------------------------------------- step context and text */

typedef struct {
    reader_sess_t    *s;
    reader_job_t     *j;
    const pn532_be_t *be;
    void             *ctx;
    uint16_t          n;         /* bytes written to j->out */
    uint16_t          vx;        /* 15693 exchanges this step (rd_v_xfer; the RD_V_XCH_MAX budget) */
    bool              aborted;   /* be->abort() said so: the step ends with RF_RC_ABORTED */
} rc_t;

static const char k_hex[] = "0123456789ABCDEF";

static void put_c(rc_t *c, char ch)
{
    if (c->n < READER_OUT_MAX) c->j->out[c->n++] = ch;
}

static void put(rc_t *c, const char *t)
{
    while (*t) put_c(c, *t++);
}

static void put_x8(rc_t *c, uint8_t v)
{
    put_c(c, k_hex[v >> 4]);
    put_c(c, k_hex[v & 0x0Fu]);
}

static void put_x16(rc_t *c, uint16_t v)
{
    put_x8(c, (uint8_t)(v >> 8));
    put_x8(c, (uint8_t)v);
}

static void put_hex(rc_t *c, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) put_x8(c, b[i]);
}

/* decimal, at least min digits (zero padded) */
static void put_dec(rc_t *c, uint32_t v, uint32_t min)
{
    char d[10];
    uint32_t k = 0;
    do {
        d[k++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v != 0u && k < sizeof d);
    while (k < min && k < sizeof d) d[k++] = '0';
    while (k) put_c(c, d[--k]);
}

/* `<nn>`: at least 2 digits (3 when >= 100: put_dec does that by itself) */
static void put_nn(rc_t *c, uint32_t v) { put_dec(c, v, 2u); }

static void put_nl(rc_t *c) { put(c, "\r\n"); }

static void put_line(rc_t *c, const char *t)
{
    put(c, t);
    put_nl(c);
}

/* ---------------------------------------------------------------- status classes (contract §4) */

static bool no_answer(rf_status_t st) { return st == RF_NORESP || st == RF_TIMEOUT; }
static bool setup_fail(rf_status_t st) { return st == RF_FIELD_OFF || st == RF_PARAM; }

/* ---------------------------------------------------------------- CRC (FeLeeCa §7) */

uint16_t reader_crc16(uint16_t crc, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)b[i] << 8);
        for (uint32_t k = 0; k < 8u; k++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

/* ---------------------------------------------------------------- backend slots (one helper each) */

/* Between exchanges: false (and c->aborted) when the request was aborted, else the liveness beat. */
static RD_RF_CALL bool rd_gate(rc_t *c)
{
    if (c->aborted) return false;
    if (c->be->abort && c->be->abort(c->ctx)) {
        c->aborted = true;
        return false;
    }
    if (c->be->beat) c->be->beat(c->ctx);
    return true;
}

/* aime_field (aime_cmd.c), as the contract §3 says: one protocol at a time; a Type A card that may be active
 * (selected, authenticated) makes the next switch a field cycle (off; the backend keeps it off for t_RESET
 * before the next on) so it returns to IDLE. RF_RD_NONE: off. */
static RD_RF_CALL bool rd_field(rc_t *c, rf_rd_proto_t proto)
{
    reader_sess_t *s = c->s;
    /* A cancelled scan still owes the field-off for its current trial. */
    if (!c->be->field || (c->aborted && !(c->j->cmd == RDC_FSCAN && proto == RF_RD_NONE))) return false;
    if (proto == RF_RD_NONE || s->active_a) {
        s->uid_len = 0u;
        if (s->radio_on && c->be->field(c->ctx, (rf_rd_proto_t)s->proto, false) != RF_OK) return false;
        s->active_a = false;
        s->radio_on = false;
        s->proto = RF_RD_NONE;
    }
    if (s->proto == proto) return true;
    if (c->be->field(c->ctx, proto, true) != RF_OK) {
        /* A failed switch can shut down the field (1.0.0 idle check).
         * Never reuse the previous protocol without starting it again. */
        s->radio_on = false;
        s->proto = RF_RD_NONE;
        s->uid_len = 0u;
        return false;
    }
    s->proto = (uint8_t)proto;
    s->radio_on = true;
    return true;
}

/* WUPA + anticollision + select (no RATS). The card is recorded in the session. Every attempt that reached the
 * air may have left a card READY / ACTIVE (also "no answer": the backend reports a lost anticollision or SELECT
 * frame after the ATQA as RF_NORESP / RF_TIMEOUT), and a card there ignores the next WUPA: active_a, so the next
 * 14A use cycles the field (~5 ms). Only a setup failure reached nothing. A UID length other than 4 / 7 / 10 is
 * a garbled answer. */
static RD_RF_CALL rf_status_t rd_activate(rc_t *c)
{
    reader_sess_t *s = c->s;
    uint8_t uid[10], atqa[2] = { 0u, 0u }, sak = 0u, ul = 0u, ats_len = 0u;
    if (!rd_gate(c)) return RF_TIMEOUT;
    if (!c->be->a_activate) return RF_PARAM;
    rf_status_t st = c->be->a_activate(c->ctx, true, uid, &ul, atqa, &sak, (uint8_t *)0, &ats_len);
    if (!setup_fail(st)) s->active_a = true;
    if (st == RF_OK && !(ul == 4u || ul == 7u || ul == 10u)) st = RF_FRAMEERR;
    if (st != RF_OK) return st;
    s->uid_len = ul;
    memcpy(s->uid, uid, ul);
    s->sak = sak;
    s->atqa[0] = atqa[0];
    s->atqa[1] = atqa[1];
    return RF_OK;
}

static RD_RF_CALL rf_status_t rd_fpoll(rc_t *c, uint16_t sc, uint8_t rc, uint8_t *out, uint16_t *n)
{
    if (!rd_gate(c)) return RF_TIMEOUT;
    if (!c->be->f_poll) return RF_PARAM;
    const uint16_t cap = *n;
    const rf_status_t st = c->be->f_poll(c->ctx, sc, rc, 0u, out, n);
    /* Polling has an optional two-byte request data field. The backend
     * strips CRC, so LEN must describe the entire remaining frame. */
    if (st == RF_OK && (*n > cap || (*n != 18u && *n != 20u) || out[0] != *n)) return RF_FRAMEERR;
    return st;
}

static RD_RF_CALL rf_status_t rd_xfer(rc_t *c, const rf_xfer_job_t *x, rf_xfer_out_t *o)
{
    if (!rd_gate(c)) return RF_TIMEOUT;
    if (!c->be->xfer) return RF_PARAM;
    return c->be->xfer(c->ctx, x, o);
}

static RD_RF_CALL rf_status_t rd_mf1(rc_t *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *out_n)
{
    if (!rd_gate(c)) return RF_TIMEOUT;
    if (!c->be->mf1) return RF_PARAM;
    return c->be->mf1(c->ctx, in, n, out, out_n);
}

static RD_RF_CALL rf_status_t rd_reqb(rc_t *c, uint8_t *atqb, uint16_t *n)
{
    if (!rd_gate(c)) return RF_TIMEOUT;
    if (!c->be->b_reqb) return RF_PARAM;
    return c->be->b_reqb(c->ctx, 0x00u, atqb, n);
}

/* `reader open` of a closed session (contract §3: no step assumes the previous owner's selection survived). The
 * front end comes from another owner (a PN532 host that left its field on with a card ACTIVE, an emulation, a
 * sniff session) or from nobody: the field state is unknown, so it is switched off here (rd_field's off leg,
 * with radio_on standing for "may be on"). The backend keeps it off for t_RESET before the next on, so the first
 * card command starts from a reset card (a card left ACTIVE / PROTOCOL by the old owner ignores WUPA). */
static void rd_field_reset(rc_t *c)
{
    reader_sess_t *s = c->s;
    s->radio_on = true;
    s->proto = RF_RD_NONE;
    (void)rd_field(c, RF_RD_NONE);
    s->radio_on = false;   /* also when the backend refused the off: nothing of this session is on */
    s->active_a = false;
    s->proto = RF_RD_NONE;
}

/* field 14A, then the activation; a field failure is RF_FIELD_OFF */
static rf_status_t a_card(rc_t *c)
{
    if (!rd_field(c, RF_RD_14A)) return RF_FIELD_OFF;
    return rd_activate(c);
}

static bool is_ultralight(const reader_sess_t *s)
{
    return s->uid_len == 7u && s->sak == 0x00u && s->atqa[0] == 0x44u && s->atqa[1] == 0x00u;
}

/* One exchange with TX + RX CRC (the backend strips the received CRC): FeliCa frames (tx[0] = LEN) and
 * Type 2 commands. rx = s_rx; RF_OVERFLOW when the answer did not fit (FeliCa: rx_len may exceed rx_max). */
static rf_status_t crc_xchg(rc_t *c, uint8_t proto, const uint8_t *tx, uint16_t tn, uint32_t wait, uint16_t cap,
                            uint16_t *rl)
{
    rf_xfer_job_t x;
    memset(&x, 0, sizeof x);
    x.proto = proto;
    x.flags = RF_XF_TX_CRC | RF_XF_RX_CRC;
    x.tx_len = tn;
    x.rx_max = cap;
    x.wait_nfc = wait;
    x.tx = tx;
    x.rx = s_rx;
    rf_xfer_out_t o;
    memset(&o, 0, sizeof o);
    *rl = 0u;
    const rf_status_t st = rd_xfer(c, &x, &o);
    /* A Type 2 four-bit invalid-command NAK has no CRC and can arrive
     * with RF_CRCERR. Other partial replies are never valid data. */
    if (proto == RF_RD_14A && (st == RF_OK || st == RF_CRCERR) && o.rx_last_bits != 0u) {
        if (o.rx_len == 1u && o.rx_last_bits == 4u && (s_rx[0] & 0x0Fu) == 0u) return RF_NAK;
        return RF_FRAMEERR;
    }
    if (st != RF_OK) return st;
    if ((uint32_t)o.rx_len + 2u > cap) return RF_OVERFLOW;
    *rl = o.rx_len;
    return RF_OK;
}

/* ---------------------------------------------------------------- FeliCa */

static void put_felica_card(rc_t *c, const uint8_t idm[8], const uint8_t pmm[8])
{
    put(c, "card tech=felica idm=");
    put_hex(c, idm, 8u);
    put(c, " pmm=");
    put_hex(c, pmm, 8u);
    put_nl(c);
}

/* The FeliCa card answering Polling sc (RC 0): true with idm / pmm. Else the err line is written: no answer
 * -> `no-card`, or (wild: no SC was given) `not-felica` when an NFC-A card activates instead. */
static bool f_card(rc_t *c, uint16_t sc, bool wild, uint8_t idm[8], uint8_t pmm[8])
{
    uint8_t rx[20];
    uint16_t n = sizeof rx;
    if (!rd_field(c, RF_RD_FELICA212)) {
        put_line(c, "err rf");
        return false;
    }
    rf_status_t st = rd_fpoll(c, sc, 0u, rx, &n);
    if (st == RF_OK && felica_cmd_parse_poll(rx, (int)n, idm, pmm) == 0) return true;
    if (!no_answer(st)) {
        put_line(c, "err rf");
        return false;
    }
    if (!wild) {
        put_line(c, "err no-card");
        return false;
    }
    st = a_card(c);
    put_line(c, st == RF_OK ? "err not-felica" : no_answer(st) ? "err no-card" : "err rf");
    return false;
}

/* Read Without Encryption of one block: true with d. Else the err line is appended (the lines before stay). */
static bool f_read1(rc_t *c, const uint8_t idm[8], uint16_t svc, uint8_t blk, uint8_t d[16])
{
    uint8_t tx[16];
    uint16_t rl = 0u;
    if (felica_cmd_build_read(idm, svc, &blk, 1, tx) != (int)sizeof tx) {
        put_line(c, "err rf");
        return false;
    }
    const rf_status_t st = crc_xchg(c, RF_RD_FELICA212, tx, sizeof tx, 0u, sizeof s_rx, &rl);
    uint8_t sf1 = 0u, sf2 = 0u;
    if (st != RF_OK || felica_cmd_parse_read(s_rx, (int)rl, 1, d, &sf1, &sf2) != 0 ||
        s_rx[0] != rl || rl != (sf1 ? 12u : 29u) || memcmp(s_rx + 2, idm, 8u) != 0) {
        put_line(c, no_answer(st) ? "err no-card" : "err rf");
        return false;
    }
    if (sf1 != 0u) {
        put(c, "err status sf1=");
        put_x8(c, sf1);
        put(c, " sf2=");
        put_x8(c, sf2);
        put_nl(c);
        return false;
    }
    return true;
}

static void cmd_fpoll(rc_t *c)
{
    uint8_t idm[8], pmm[8];
    if (!f_card(c, c->j->a0, false, idm, pmm)) return;
    put_felica_card(c, idm, pmm);
    put_line(c, "ok");
}

static void cmd_fblk(rc_t *c)
{
    uint8_t idm[8], pmm[8], d[16];
    const reader_job_t *j = c->j;
    if (!f_card(c, 0xFFFFu, true, idm, pmm) || !f_read1(c, idm, j->a1, (uint8_t)j->a0, d)) return;
    put(c, "blk ");
    put_x8(c, (uint8_t)j->a0);
    put(c, " svc=");
    put_x16(c, j->a1);
    put_c(c, ' ');
    put_hex(c, d, 16u);
    put_nl(c);
    put_line(c, "ok");
}

static void cmd_fread(rc_t *c)
{
    uint8_t idm[8], pmm[8], d[16];
    const reader_job_t *j = c->j;
    if (!f_card(c, j->has_sc ? j->sc : 0xFFFFu, !j->has_sc, idm, pmm)) return;
    for (uint32_t i = 0; i < j->nblk; i++) {
        const uint8_t blk = (uint8_t)(j->a1 + i);
        if (!f_read1(c, idm, j->a0, blk, d)) return;
        put(c, "blk ");
        put_nn(c, blk);
        put_c(c, ' ');
        put_hex(c, d, 16u);
        put_nl(c);
    }
    put_line(c, "ok");
}

/* FeLeeCa fsys_name(): only these four, where the code says it for certain */
static const char *fsys_name(uint16_t sc)
{
    switch (sc) {
    case 0x88B4u: return " name=amusement-ic";
    case 0x12FCu: return " name=ndef";
    case 0xFE00u: return " name=common-area";
    case 0x0003u: return " name=transit";
    default:      return "";
    }
}

/* One listed system: Polling with RC 1, its line (the code the card answers with, else the one asked), or
 * `sys <SC> idm=- pmm=-` when nothing answered it (any failure: FeLeeCa fsys_step). */
static void fsys_one(rc_t *c, uint16_t want)
{
    uint8_t rx[20], idm[8], pmm[8], sc[2];
    uint16_t n = sizeof rx;
    const rf_status_t st = rd_fpoll(c, want, 1u, rx, &n);
    put(c, "sys ");
    if (st == RF_OK && felica_cmd_parse_poll(rx, (int)n, idm, pmm) == 0) {
        const uint16_t got = felica_cmd_poll_sc(rx, (int)n, sc) == 0 ? (uint16_t)(sc[0] << 8 | sc[1]) : want;
        put_x16(c, got);
        put(c, " idm=");
        put_hex(c, idm, 8u);
        put(c, " pmm=");
        put_hex(c, pmm, 8u);
        put(c, fsys_name(got));
    } else {
        put_x16(c, want);
        put(c, " idm=- pmm=-");
        put(c, fsys_name(want));
    }
    put_nl(c);
}

/* paced: step 0 polls FFFF (RC 1), asks Request System Code and polls the first listed system; each later
 * step polls the next one. j->lines = systems printed, j->count = systems listed. */
static bool cmd_fsys(rc_t *c)
{
    reader_job_t *j = c->j;
    if (!rd_field(c, RF_RD_FELICA212)) {
        put_line(c, "err rf");
        return true;
    }
    if (j->step == 0u) {
        uint8_t rx[20], pmm[8], sc[2], tx[10];
        uint16_t n = sizeof rx, rl = 0u;
        const rf_status_t st = rd_fpoll(c, 0xFFFFu, 1u, rx, &n);
        if (st != RF_OK || felica_cmd_parse_poll(rx, (int)n, j->idm, pmm) != 0) {
            put_line(c, no_answer(st) ? "err no-card" : "err rf");
            return true;
        }
        const uint16_t polled = felica_cmd_poll_sc(rx, (int)n, sc) == 0 ? (uint16_t)(sc[0] << 8 | sc[1]) : 0xFFFFu;
        int k = -1;
        if (felica_cmd_build_rsc(j->idm, tx) == (int)sizeof tx &&
            crc_xchg(c, RF_RD_FELICA212, tx, sizeof tx, 0u, sizeof s_rx, &rl) == RF_OK &&
            rl >= 11u && s_rx[0] == rl && rl == 11u + 2u * s_rx[10] && memcmp(s_rx + 2, j->idm, 8u) == 0) {
            uint8_t codes[2u * READER_FSYS_MAX];
            k = felica_cmd_parse_rsc(s_rx, (int)rl, codes, (int)READER_FSYS_MAX);
            for (int i = 0; i < k; i++) j->sys[i] = (uint16_t)(codes[2 * i] << 8 | codes[2 * i + 1]);
        }
        if (k > 0) {
            j->count = (uint16_t)k;
        } else {
            j->flags |= RD_FL_RSC_NONE;
            j->count = polled != 0xFFFFu ? 1u : 0u;
            j->sys[0] = polled;
        }
    }
    if (j->lines < j->count) {
        fsys_one(c, j->sys[j->lines]);
        j->lines++;
    }
    if (j->lines < j->count) return false;
    put(c, "ok systems=");
    put_dec(c, j->count, 1u);
    if (j->flags & RD_FL_RSC_NONE) put(c, " rsc=none");
    put_nl(c);
    return true;
}

/* ---------------------------------------------------------------- NFC-A / 14B poll */

static void put_a_card(rc_t *c)
{
    const reader_sess_t *s = c->s;
    const char *tech = (s->uid_len == 4u && (s->sak & 0x18u) != 0u) ? "mifare" : is_ultralight(s) ? "ultralight" : "nfca";
    put(c, "card tech=");
    put(c, tech);
    put(c, " uid=");
    put_hex(c, s->uid, s->uid_len);
    put(c, " sak=");
    put_x8(c, s->sak);
    put(c, " atqa=");
    put_x8(c, s->atqa[0]);
    put_x8(c, s->atqa[1]);
    put_nl(c);
}

/* Print a card line only on a valid response. A technology-specific poll
 * never brings up a different front end or spends time searching its tap. */
static rf_status_t poll_one(rc_t *c, rf_rd_proto_t proto)
{
    if (proto == RF_RD_14A) {
        const rf_status_t st = rd_activate(c);
        if (st == RF_OK) put_a_card(c);
        return st;
    }
    if (proto == RF_RD_FELICA212) {
        uint8_t b[20], idm[8], pmm[8];
        uint16_t n = sizeof b;
        const rf_status_t st = rd_fpoll(c, 0xFFFFu, 0u, b, &n);
        if (st != RF_OK) return st;
        if (felica_cmd_parse_poll(b, (int)n, idm, pmm) != 0) return RF_FRAMEERR;
        put_felica_card(c, idm, pmm);
        return RF_OK;
    }
    uint8_t b[16];   /* 50 PUPI[4] AppData[4] ProtInfo[3] (+1: extended ATQB) */
    uint16_t n = sizeof b;
    const rf_status_t st = rd_reqb(c, b, &n);
    if (st != RF_OK) return st;
    if (n < 12u || n > sizeof b || b[0] != 0x50u) return RF_FRAMEERR;
    put(c, "card tech=iso14b pupi=");
    put_hex(c, b + 1, 4u);
    put(c, " atqb=");
    put_hex(c, b, n);
    put_nl(c);
    return RF_OK;
}

static void cmd_poll(rc_t *c)
{
    static const uint8_t order[] = { RF_RD_FELICA212, RF_RD_14A, RF_RD_14B };
    const char *result = "ok cards=0";
    for (unsigned i = 0; i < sizeof order && !c->aborted; i++) {
        if (c->j->a0 != RF_RD_NONE && c->j->a0 != order[i]) continue;
        const rf_rd_proto_t proto = (rf_rd_proto_t)order[i];
        if (!rd_field(c, proto)) {
            result = c->j->a0 == RF_RD_NONE ? "err rf" : "err rf stage=field";
            continue;
        }
        const rf_status_t st = poll_one(c, proto);
        if (st == RF_OK) {
            put_line(c, "ok cards=1");
            return;
        }
        if (!no_answer(st)) result = c->j->a0 == RF_RD_NONE ? "err rf" : "err rf stage=poll";
    }
    put_line(c, result);
}

/* ---------------------------------------------------------------- Ultralight */

/* The Ultralight card in the field (activated): true, else the err line. */
static bool ul_card(rc_t *c)
{
    const rf_status_t st = a_card(c);
    if (st == RF_OK && is_ultralight(c->s)) return true;
    put_line(c, st == RF_OK ? "err not-ultralight" : no_answer(st) ? "err no-card" : "err rf");
    return false;
}

/* GET_VERSION has a one-byte request and an eight-byte public response.
 * Recognize only the signatures emitted by src/proto/ntag21x.c. Report
 * unknown versions verbatim without guessing how many pages they have. */
static bool ul_version(rc_t *c, uint16_t *pages)
{
    *pages = 0u;
    static const uint8_t get_version = 0x60u;
    uint16_t n = 0u;
    const rf_status_t st = crc_xchg(c, RF_RD_14A, &get_version, 1u, RD_UL_WAIT_NFC, 8u + 2u, &n);
    if (st != RF_OK || n != 8u) {
        put_line(c, st == RF_NAK ? "err unsupported" : no_answer(st) ? "err no-response" : "err rf");
        return false;
    }
    static const uint8_t prefix[] = { 0x00u, 0x04u, 0x04u, 0x02u, 0x01u, 0x00u };
    if (memcmp(s_rx, prefix, sizeof prefix) == 0 && s_rx[7] == 0x03u) {
        if (s_rx[6] == 0x0Fu) *pages = 45u;
        if (s_rx[6] == 0x11u) *pages = 135u;
        if (s_rx[6] == 0x13u) *pages = 231u;
    }
    return true;
}

static void cmd_uinfo(rc_t *c)
{
    uint16_t pages;
    if (!ul_card(c) || !ul_version(c, &pages)) return;
    put(c, "ok uid=");
    put_hex(c, c->s->uid, c->s->uid_len);
    put(c, " version=");
    put_hex(c, s_rx, 8u);
    if (pages) {
        put(c, pages == 45u ? " model=ntag213" : pages == 135u ? " model=ntag215" : " model=ntag216");
        put(c, " pages=");
        put_dec(c, pages, 1u);
    }
    put_nl(c);
}

/* READ (30) page: 16 bytes into s_rx. RF_OK, or the failure (NAK = a short answer, no answer, bad CRC). */
static rf_status_t ul_read(rc_t *c, uint8_t page)
{
    const uint8_t tx[2] = { MF1_CMD_READ, page };
    uint16_t rl = 0u;
    const rf_status_t st = crc_xchg(c, RF_RD_14A, tx, sizeof tx, RD_UL_WAIT_NFC, 16u + 2u, &rl);
    if (st != RF_OK) return st;
    return rl == 16u ? RF_OK : RF_FRAMEERR;
}

static void put_page(rc_t *c, uint32_t page, const uint8_t *d)
{
    put_nn(c, page);
    put_c(c, ' ');
    put_hex(c, d, 4u);
    put_nl(c);
}

/* A READ can wrap to page zero on the same card. Only recognize known
 * memory ends, and check all UID/BCC bytes available in the reply. Keep
 * one READ per upage, including older tags without GET_VERSION. */
static uint32_t ul_before_wrap(uint32_t p, const uint8_t uid[7])
{
    for (uint32_t i = 1u; i < 4u; i++) {
        const uint32_t end = p + i;
        if (end == 256u) return i;
        if (end != 16u && end != 20u && end != 41u && end != 45u &&
            end != 48u && end != 135u && end != 231u) continue;
        const uint8_t *r = s_rx + 4u * i;
        if (memcmp(r, uid, 3u) || r[3] != (0x88u ^ uid[0] ^ uid[1] ^ uid[2])) continue;
        if (i <= 2u && memcmp(r + 4, uid + 3, 4u)) continue;
        if (i == 1u && r[8] != (uid[3] ^ uid[4] ^ uid[5] ^ uid[6])) continue;
        return i;
    }
    return 4u;
}

static void cmd_upage(rc_t *c)
{
    const uint8_t p = (uint8_t)c->j->a0;
    if (!ul_card(c)) return;
    const rf_status_t st = ul_read(c, p);
    if (st != RF_OK) {
        put_line(c, setup_fail(st) ? "err rf" : "err read");
        return;
    }
    const uint32_t wrap = ul_before_wrap(p, c->s->uid);
    for (uint32_t i = 0; i < 4u; i++) put_page(c, i < wrap ? p + i : i - wrap, s_rx + 4u * i);
    put_line(c, "ok");
}

static void put_len_crc(rc_t *c, uint32_t len, uint16_t crc)
{
    put(c, " len=");
    put_dec(c, len, 1u);
    put(c, " crc=");
    put_x16(c, crc);
}

/* The pages of a READ at page (>= 4) that exist on the card: 4, or i (1..3) when the card ends at page + i and
 * the READ rolled over to page 0 (NTAG21x / Ultralight EV1: a READ whose 4 pages pass the last one continues at
 * page 0). Only the memory sizes that end inside an aligned READ qualify (41: MF0UL21 / NTAG212, 45: NTAG213,
 * 135: NTAG215, 231: NTAG216; 16, 20, 48 end on a READ boundary, where the next READ NAKs), and only when the
 * rolled-over bytes equal pages 0.. as read at step 0 (pg0, 16 bytes): data that repeats the UID pages exactly at
 * one of those four addresses is the only false end. */
static uint32_t ul_pages_in(uint32_t page, const uint8_t *rx, const uint8_t *pg0)
{
    for (uint32_t i = 1u; i < 4u; i++) {
        const uint32_t end = page + i;
        if ((end == 41u || end == 45u || end == 135u || end == 231u) && memcmp(rx + 4u * i, pg0, 16u - 4u * i) == 0)
            return i;
    }
    return 4u;
}

/* paced: one READ per step (pages 4k .. 4k+3, those below count printed); j->lines = pages printed. Pages past
 * the card's end (a READ that rolled over, ul_pages_in) end the dump as a failed READ: `err read len= crc=`. */
static bool cmd_udump(rc_t *c)
{
    reader_job_t *j = c->j;
    uint8_t *pg0 = (uint8_t *)j->sys;   /* pages 0-3 as READ 0 returned them (command-private state) */
    _Static_assert(sizeof j->sys >= 16u, "pages 0-3 fit job->sys");
    if (j->step == 0u) {
        j->count = j->a0;
        j->crc = 0xFFFFu;
        if (!ul_card(c)) return true;
        if (j->a1) {
            /* Probe the SAME activation once. Never guess a length on a
             * legacy device or on a version we do not recognize. */
            if (!ul_version(c, &j->count)) return true;
            if (!j->count) {
                put_line(c, "err unsupported");
                return true;
            }
        }
    }
    const uint32_t page = 4u * (uint32_t)j->step;
    const rf_status_t st = ul_read(c, (uint8_t)page);
    /* A known geometry does not need the UID rollover heuristic. */
    const uint32_t have = st == RF_OK && page != 0u && !j->a1 ? ul_pages_in(page, s_rx, pg0) : 4u;
    if (st == RF_OK && page == 0u) memcpy(pg0, s_rx, 16u);
    for (uint32_t i = 0; st == RF_OK && i < have && page + i < j->count; i++) {
        put_page(c, page + i, s_rx + 4u * i);
        j->crc = reader_crc16(j->crc, s_rx + 4u * i, 4u);
        j->lines++;
    }
    j->len = 4u * (uint32_t)j->lines;
    if (st != RF_OK || (have < 4u && page + have < j->count)) {
        put(c, setup_fail(st) ? "err rf" : "err read");
        if (j->lines) put_len_crc(c, j->len, j->crc);
        put_nl(c);
        return true;
    }
    if (j->lines < j->count) return false;
    put(c, "ok");
    put_len_crc(c, j->len, j->crc);
    put_nl(c);
    return true;
}

/* ---------------------------------------------------------------- MIFARE Classic */

static void wipe(void *p, uint32_t n)
{
    volatile uint8_t *v = (volatile uint8_t *)p;
    while (n--) *v++ = 0u;
}

static void cmd_mblk(rc_t *c)
{
    const reader_job_t *j = c->j;
    rf_status_t st = a_card(c);
    if (st != RF_OK) {
        put_line(c, no_answer(st) ? "err no-card" : "err rf");
        return;
    }
    if ((c->s->sak & 0x18u) == 0u) {
        put_line(c, "err not-mifare");
        return;
    }
    /* §5.9 data-port layout: AUTH = 60|61 blk key[6] (the selected UID), READ = 30 blk -> 16 bytes */
    uint8_t rq[8], d[16];
    uint16_t dn = sizeof d;
    rq[0] = j->a1 ? MF1_CMD_AUTH_B : MF1_CMD_AUTH_A;
    rq[1] = (uint8_t)j->a0;
    memcpy(rq + 2, j->key, 6u);
    st = rd_mf1(c, rq, sizeof rq, d, &dn);
    wipe(rq, sizeof rq);   /* no step keeps the key (contract §4) */
    if (st != RF_OK) {
        put_line(c, setup_fail(st) ? "err rf" : "err auth");
        return;
    }
    rq[0] = MF1_CMD_READ;
    rq[1] = (uint8_t)j->a0;
    dn = sizeof d;
    st = rd_mf1(c, rq, 2u, d, &dn);
    if (st != RF_OK || dn != 16u) {
        put_line(c, setup_fail(st) ? "err rf" : "err read");
        return;
    }
    put(c, "blk ");
    put_nn(c, j->a0);
    put_c(c, ' ');
    put_hex(c, d, 16u);
    put_nl(c);
    put_line(c, "ok");
}

/* ---------------------------------------------------------------- ISO 15693 */

/* The VCD transport over be->xfer (contract §1): proto RF_RD_15693_ASK100, no CRC flags (the VCD appends and
 * checks the CRC), a lone EOF as RF_XF_EOF_ONLY; the window kind from wait (T1: the per-protocol rule; WRITE:
 * an explicit wait > t1max, rf_reader.c xfer_15693). rd_gate() before each exchange; an abort returns
 * RF_TIMEOUT, which the VCD treats as a transport error that ends the transaction at once; so does the step's
 * exchange budget (RD_V_XCH_MAX) once spent, without an exchange. A timeout of the backend itself is "no answer"
 * (§4): it becomes RF_NORESP so the inventory goes on with the next slot. */
static RD_RF_CALL rf_status_t rd_v_xfer(void *ctx, const uint8_t *wire, uint32_t n, uint32_t wait, uint8_t *rx,
                                        uint32_t rx_max, uint32_t *rx_len)
{
    rc_t *c = (rc_t *)ctx;
    *rx_len = 0u;
    if (n > ISO15693_VCD_TX_MAX || rx_max > 0xFFFFu) return RF_PARAM;
    if (c->vx >= RD_V_XCH_MAX) return RF_TIMEOUT;   /* the step's bound (§4): ends the inventory as `rf` */
    c->vx++;
    rf_xfer_job_t x;
    memset(&x, 0, sizeof x);
    x.proto = RF_RD_15693_ASK100;
    x.flags = n == 0u ? RF_XF_EOF_ONLY : 0u;
    x.tx_len = (uint16_t)n;
    x.tx = wire;
    x.wait_nfc = wait == ISO15693_WAIT_WRITE ? ISO15693_WRITE_MAX_NFC : 0u;
    if (wait != ISO15693_WAIT_NONE) {
        x.rx = rx;
        x.rx_max = (uint16_t)rx_max;
    }
    rf_xfer_out_t o;
    memset(&o, 0, sizeof o);
    rf_status_t st = rd_xfer(c, &x, &o);
    if (c->aborted) return RF_TIMEOUT;
    if (st == RF_OK || st == RF_OVERFLOW || st == RF_CRCERR) *rx_len = o.rx_len;
    if (st == RF_TIMEOUT) st = RF_NORESP;
    return st;
}

static iso15693_vcd_t *vcd(rc_t *c)
{
    s_vcd.xfer = rd_v_xfer;
    s_vcd.delay = (iso15693_vcd_delay_fn)0;
    s_vcd.ctx = c;
    s_vcd.last_err = 0u;
    return &s_vcd;
}

/* The V field, then the receive-window search of an unproven tap (rf_reader.h). rf_reader_xfer recognises only
 * single-frame discoveries, so the 16-slot inventories and the addressed commands of this file bracket
 * themselves; `reader dac` applies here too. An abort ends the search at once
 * (rf_reader_set_cancel) and the next rd_gate ends the step. False: field failure. */
static bool v_begin(rc_t *c)
{
    return rd_field(c, RF_RD_15693_ASK100) && rf_reader_poll_begin(RF_RD_15693_ASK100);
}

/* A decoded refusal is still a reply. Noise, including collisions that
 * exhaust the inventory budget, must allow the next command to retune. */
static void v_end(rc_t *c, rf_status_t st)
{
    if (c->aborted) return;
    if (st == RF_NAK) st = RF_OK;
    if (st == RF_COLLISION || st == RF_TIMEOUT || st == RF_OVERFLOW) st = RF_FRAMEERR;
    rf_reader_poll_end(RF_RD_15693_ASK100, st);
}

static void put_tag_uid(rc_t *c, const uint8_t msb[8])
{
    put(c, "uid=");
    put_hex(c, msb, 8u);
}

static void cmd_vinv(rc_t *c)
{
    uint32_t n = 0u, k = 0u;
    if (!v_begin(c)) {
        put_line(c, "err rf");
        return;
    }
    const rf_status_t st = iso15693_vcd_inventory(vcd(c), false, 0u, ISO15693_VCD_DEPTH_MAX, s_inv, RD_INV_MAX, &n, &k);
    v_end(c, n != 0u ? RF_OK : st);
    for (uint32_t i = 0; i < n && i < RD_INV_MAX; i++) {
        uint8_t msb[8];
        iso15693_uid_to_msb(s_inv[i].uid, msb);
        put(c, "tag ");
        put_tag_uid(c, msb);
        put(c, " dsfid=");
        put_x8(c, s_inv[i].dsfid);
        put_nl(c);
    }
    if (st != RF_OK && st != RF_COLLISION && st != RF_NORESP) {
        put_line(c, "err rf");
        return;
    }
    put(c, "ok tags=");
    put_dec(c, n, 1u);
    if (k) {
        put(c, " collisions=");
        put_dec(c, k, 1u);
    }
    put_nl(c);
}

/* The tag of vinfo / vblk / vdump into j->tag (MSB first): the UID given, else the one tag of one 16-slot
 * inventory round without mask recursion (several, or a collided slot: `collision`). Else the err line. */
static bool v_tag(rc_t *c)
{
    reader_job_t *j = c->j;
    if (!v_begin(c)) {
        put_line(c, "err rf");
        return false;
    }
    if (j->has_uid) {   /* no inventory: cmd_vinfo or the first v_block supplies the evidence */
        memcpy(j->tag, j->uid, 8u);
        return true;
    }
    uint32_t n = 0u, k = 0u;
    const rf_status_t st = iso15693_vcd_inventory(vcd(c), false, 0u, 0u, s_inv, RD_INV_MAX, &n, &k);
    v_end(c, n != 0u ? RF_OK : st);
    if (st == RF_OK && n == 1u && k == 0u) {
        iso15693_uid_to_msb(s_inv[0].uid, j->tag);
        return true;
    }
    put_line(c, (st == RF_OK || st == RF_COLLISION) ? "err collision" : st == RF_NORESP ? "err no-card" : "err rf");
    return false;
}

/* Get System Information of j->tag (addressed); RF_OK with si only for an answer about that tag. */
static rf_status_t v_sysinfo(rc_t *c, iso15693_sysinfo_t *si)
{
    uint8_t air[8];
    iso15693_uid_to_msb(c->j->tag, air);
    const rf_status_t st = iso15693_vcd_sysinfo(vcd(c), air, si);
    if (st == RF_OK && memcmp(si->uid, air, 8u) != 0) return RF_FRAMEERR;
    return st;
}

static void cmd_vinfo(rc_t *c)
{
    iso15693_sysinfo_t si;
    if (!v_tag(c)) return;
    const rf_status_t st = v_sysinfo(c, &si);
    if (c->j->has_uid) v_end(c, st);
    if (st == RF_NAK) {
        put(c, "err status code=");
        put_x8(c, s_vcd.last_err);
        put_nl(c);
        return;
    }
    if (st != RF_OK) {
        put_line(c, no_answer(st) ? "err no-card" : "err rf");
        return;
    }
    const uint8_t *t = c->j->tag;
    put(c, "ok ");
    put_tag_uid(c, t);
    if (t[0] == ISO15693_UID_MSB) {
        const char *m = t[1] == 0x04u ? " mfr=nxp" : t[1] == 0x02u ? " mfr=st" : t[1] == 0x07u ? " mfr=ti" : "";
        put(c, m);
    }
    if (si.has & ISO15693_SYSINFO_MEM) {
        put(c, " blocks=");
        put_dec(c, si.nblocks, 1u);
        put(c, " bsize=");
        put_dec(c, si.bsize, 1u);
    }
    if (si.has & ISO15693_SYSINFO_AFI) {
        put(c, " afi=");
        put_x8(c, si.afi);
    }
    if (si.has & ISO15693_SYSINFO_DSFID) {
        put(c, " dsfid=");
        put_x8(c, si.dsfid);
    }
    if (si.has & ISO15693_SYSINFO_ICREF) {
        put(c, " ic=");
        put_x8(c, si.ic_ref);
    }
    put_nl(c);
}

/* Read Single Block (20) of j->tag, addressed, sent once more after a lost or garbled answer (not after an
 * abort or a setup failure). RF_OK: the block at s_rx + 1, *dn bytes. RF_NAK: a decoded refusal in *code. */
static rf_status_t v_read1(rc_t *c, uint8_t blk, uint32_t *dn, uint8_t *code)
{
    uint8_t air[8], req[2u + 8u + 1u];
    uint32_t rl = 0u;
    iso15693_uid_to_msb(c->j->tag, air);
    const size_t rn = iso15693_build_req(req, sizeof req, ISO15693_VCD_FLAGS_BASE, ISO15693_CMD_READ1, air, &blk, 1u);
    rf_status_t st = RF_PARAM;
    for (uint32_t t = 0; t < 2u && rn != 0u; t++) {
        st = iso15693_vcd_raw(vcd(c), req, (uint32_t)rn, ISO15693_WAIT_T1, s_rx, 1u + RD_V_BLOCK_MAX, &rl);
        if (st == RF_OK || setup_fail(st) || c->aborted) break;
    }
    if (st != RF_OK) return st == RF_NAK ? RF_FRAMEERR : st;
    if (rl < 2u) return RF_FRAMEERR;
    if (s_rx[0] & ISO15693_RSP_ERROR) {
        if (rl != 2u) return RF_FRAMEERR;
        *code = s_rx[1];
        return RF_NAK;
    }
    *dn = rl - 1u;
    if (c->j->bsize && *dn != c->j->bsize) return RF_FRAMEERR;
    return RF_OK;
}

static void v_status(rc_t *c, const char *why, uint32_t blk)
{
    const reader_job_t *j = c->j;
    put(c, why);
    if (blk <= 255u) {
        put(c, " blk=");
        put_dec(c, blk, 3u);
    }
    if (why[0] == 'o' || j->lines) {
        put(c, " blocks=");
        put_dec(c, j->lines, 1u);
        put_len_crc(c, j->len, j->crc);
    }
    put_nl(c);
}

/* One block of vblk / vdump: its line (or the refused line), true to go on. sized: a refusal is a line (vblk
 * always; vdump with the system information), else (vdump without it) the end: `ok`. On the end / an error the
 * status line is written and *end set. */
static bool v_block(rc_t *c, uint8_t blk, bool sized, bool *end)
{
    reader_job_t *j = c->j;
    uint32_t dn = 0u;
    uint8_t code = 0u;
    const rf_status_t r = v_read1(c, blk, &dn, &code);
    /* An addressed dump's optional sysinfo may be unsupported. Use its
     * first block once, and invalidate a good tap on a later lost read. */
    if ((j->has_uid && j->step == 0u) || (r != RF_OK && r != RF_NAK)) v_end(c, r);
    *end = false;
    if (r == RF_NAK) {
        if (!sized) {
            v_status(c, "ok", 256u);
            *end = true;
            return false;
        }
        put_dec(c, blk, 3u);
        put(c, " -- code=");
        put_x8(c, code);
        put_nl(c);
        return true;
    }
    if (r != RF_OK) {
        v_status(c, no_answer(r) ? "err no-card" : "err rf", blk);
        *end = true;
        return false;
    }
    if (j->bsize == 0u) j->bsize = (uint8_t)dn;   /* v_read1 bounds dn to 1..RD_V_BLOCK_MAX */
    put_dec(c, blk, 3u);
    put_c(c, ' ');
    put_hex(c, s_rx + 1, dn);
    put_nl(c);
    j->crc = reader_crc16(j->crc, s_rx + 1, dn);
    j->lines++;
    j->len += dn;
    return true;
}

/* paced: one block per step, in the order given; step 0 also finds the tag. bsize from the first answer. */
static bool cmd_vblk(rc_t *c)
{
    reader_job_t *j = c->j;
    if (j->step == 0u) {
        j->crc = 0xFFFFu;
        j->count = j->nblk;
        if (!v_tag(c)) return true;
    }
    bool end = false;
    (void)v_block(c, j->blk[j->step], true, &end);
    if (end) return true;
    if ((uint32_t)j->step + 1u < j->count) return false;
    v_status(c, "ok", 256u);
    return true;
}

/* paced: block `step` per step; step 0 also finds the tag and asks Get System Information (count and size,
 * RD_FL_SIZED), else blocks from 0 until the first refusal (count 256, bsize from the first answer). */
static bool cmd_vdump(rc_t *c)
{
    reader_job_t *j = c->j;
    if (j->step == 0u) {
        j->crc = 0xFFFFu;
        if (!v_tag(c)) return true;
        iso15693_sysinfo_t si;
        const rf_status_t st = v_sysinfo(c, &si);
        if (st == RF_OK && (si.has & ISO15693_SYSINFO_MEM) && si.nblocks >= 1u && si.nblocks <= 256u &&
            si.bsize >= 1u && si.bsize <= RD_V_BLOCK_MAX) {
            j->flags |= RD_FL_SIZED;
            j->count = si.nblocks;
            j->bsize = si.bsize;
        } else {
            j->count = 256u;
            j->bsize = 0u;
        }
    }
    bool end = false;
    (void)v_block(c, (uint8_t)j->step, (j->flags & RD_FL_SIZED) != 0u, &end);
    if (end) return true;
    if ((uint32_t)j->step + 1u < j->count) return false;
    v_status(c, "ok", 256u);
    return true;
}

/* ---------------------------------------------------------------- core0: session + step */

void reader_cmd_init(reader_sess_t *s)
{
#if RF2040_CARRIER_V1_0_0
    /* Also called on close and ownership loss. Do not touch the new
     * owner's field or switch GP3 when dropping the session override. */
    rf_reader_set_bias(RF_RD_BIAS_AUTO);
#endif
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    rf_tx_reset();
#endif
    memset(s, 0, sizeof *s);
}

void reader_cmd_lost(reader_sess_t *s)
{
    reader_cmd_init(s);   /* no field call: the new owner has the front end */
}

void reader_cmd_close(reader_sess_t *s, const pn532_be_t *be, void *ctx)
{
    if (s->open && s->radio_on && be) {
        rc_t c;
        memset(&c, 0, sizeof c);
        c.s = s;
        c.be = be;
        c.ctx = ctx;
        (void)rd_field(&c, RF_RD_NONE);
    }
    reader_cmd_init(s);
}

/* At most 4 * (101 * 100 + 1) paced steps, including one optional
 * calibration per drive, or 401 * 100 + 1 for a single drive. */
static bool scan_valid(const reader_fscan_t *s)
{
    const uint32_t limit = s->pct ? 200u : RF_DAC_TOP;
    const unsigned points = s->target ? 401u : 101u;
    return s->target <= RF_TX_LOW + 1u && s->peak_only <= 1u &&
           (!s->peak_only || (s->target && s->pct)) &&
           s->pct <= 1u && s->trials && s->trials <= 100u &&
           s->lo && s->lo <= s->hi && s->hi <= limit && s->stride && s->stride <= limit &&
           (uint32_t)(s->hi - s->lo) < points * s->stride;
}

static uint32_t scan_steps(const reader_fscan_t *s)
{
    return s->pct + s->trials * (1u + (s->hi - s->lo) / s->stride);
}

/* The lent job's arguments and core0 state, checked again before anything indexes a buffer with them. */
static bool job_ok(const reader_job_t *j)
{
    if (j->cmd == RDC_FSCAN) {
        const reader_fscan_t *s = &j->scan;
        return scan_valid(s) && j->step < (s->target ? 1u : 4u) * scan_steps(s) &&
               (!s->peak_only || !j->step) &&
               s->hits < s->trials && s->peak <= RF_DAC_TOP &&
               s->best.tx <= RF_TX_LOW && s->best.hits <= s->trials &&
               s->run_count <= 401u && s->best_count <= 401u && s->run_start <= s->hi;
    }
    if (j->nblk > READER_VBLK_MAX || j->count > 256u || j->bsize > RD_V_BLOCK_MAX || j->lines > 256u ||
        j->step > 256u)
        return false;
    switch (j->cmd) {
    case RDC_OPEN: case RDC_CLOSE: case RDC_UINFO: case RDC_FPOLL: case RDC_VINV: case RDC_VINFO:
        return true;
    case RDC_POLL:
        return j->a0 == RF_RD_NONE || j->a0 == RF_RD_14A || j->a0 == RF_RD_FELICA212 || j->a0 == RF_RD_14B;
    case RDC_FBLK:
        return j->a0 <= 0xFFu && (j->a1 == FELICA_SVC_RO || (j->a1 == FELICA_SVC_RW && j->a0 <= 13u));
    case RDC_FREAD:
        return j->nblk >= 1u && j->nblk <= READER_FREAD_MAX && j->a1 <= 255u && (uint32_t)j->a1 + j->nblk <= 256u;
    case RDC_FSYS:
        return j->count <= READER_FSYS_MAX && j->lines <= j->count;
    case RDC_UPAGE:
        return j->a0 <= 255u;
    case RDC_UDUMP:
        if (j->a1 == 1u)
            return j->a0 == 0u && (j->step == 0u || 4u * (uint32_t)j->step < j->count);
        return !j->a1 && j->a0 >= 1u && j->a0 <= 256u && 4u * (uint32_t)j->step < j->a0;
    case RDC_MBLK:
        return j->a0 <= 255u && j->a1 <= 1u;
    case RDC_VBLK:
        return j->nblk >= 1u && j->step < j->nblk;
    case RDC_VDUMP:
        return j->step == 0u || j->step < j->count;
    case RDC_DAC:
        return j->a1 == RD_SET ? j->a0 >= 1u : (j->a1 == RD_DAC_AUTO || j->a1 == RD_QUERY) && j->a0 == 0u;
    case RDC_ASK:
        return j->a0 <= RF_TX_LOW && (j->a1 == RD_SET ?
            rf_ask_valid(j->a0, j->ask_a, j->ask_b) :
            (j->a1 == RD_QUERY || j->a1 == RD_DAC_AUTO) && !j->ask_a && !j->ask_b);
    case RDC_TX:
        return j->a1 == RD_SET ? j->a0 <= RF_TX_LOW : j->a1 == RD_QUERY && j->a0 == 0u;
    case RDC_NOISE: return j->a0 <= 1u;
    case RDC_RX: return j->a0 == 'a' || j->a0 == 'f' || j->a0 == 'b' || j->a0 == 'v';
    case RDC_BIAS:
        return j->a1 == RD_SET ? j->a0 <= RF_RD_BIAS_HIGH : j->a1 == RD_QUERY && j->a0 == 0u;
    default:
        return false;
    }
}

static bool paced(uint8_t cmd)
{
    return cmd == RDC_FSCAN || cmd == RDC_FSYS || cmd == RDC_UDUMP || cmd == RDC_VBLK || cmd == RDC_VDUMP;
}

/* The session went away (lost / never opened): `err reader-closed`; a vblk / vdump in its middle says where. */
static void closed_text(rc_t *c)
{
    const reader_job_t *j = c->j;
    if (j->step != 0u && (j->cmd == RDC_VBLK || j->cmd == RDC_VDUMP)) {
        const uint32_t blk = j->cmd == RDC_VBLK ? j->blk[j->step < READER_VBLK_MAX ? j->step : 0u] : j->step;
        v_status(c, "err reader-closed", blk);
        return;
    }
    put_line(c, "err reader-closed");
}

static const char *const tx_names[] = {
    [RF_TX_FULL] = "full", [RF_TX_HIGH] = "high", [RF_TX_MID] = "mid", [RF_TX_LOW] = "low",
};

#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
static unsigned scan_duty(const reader_fscan_t *s, unsigned value)
{
    return s->pct ? (s->peak * value + 50u) / 100u : value;
}

/* Targeted scans prefer the middle of the longest run tied for the
 * highest hit count. Repeated percentages mapping to one DAC count
 * are skipped, so they cannot inflate a window. */
static void scan_window(reader_fscan_t *s, reader_fscan_result_t row)
{
    if (!row.hits || row.hits < s->best.hits) {
        s->run_count = 0;
        return;
    }
    if (!s->run_count || row.hits > s->best.hits) {
        s->run_start = row.value;
        s->run_count = 0;
    }
    ++s->run_count;
    if (row.hits == s->best.hits && s->run_count <= s->best_count) return;
    s->best_count = s->run_count;
    s->best_lo = (uint16_t)scan_duty(s, s->run_start);
    s->best_hi = row.duty;
    /* Select a tested setting. Below one count per step the distinct
     * duties are consecutive. Use the first percentage for the midpoint. */
    if (s->pct && (uint32_t)s->peak * s->stride < 100u) {
        const unsigned mid = (s->best_lo + s->best_hi) / 2u;
        row.value = s->run_start;
        while (scan_duty(s, row.value) < mid) row.value += s->stride;
    } else {
        row.value = (uint16_t)(s->run_start + (s->run_count - 1u) / 2u * s->stride);
    }
    row.duty = (uint16_t)scan_duty(s, row.value);
    s->best = row;
}

static void scan_result(rc_t *c, const char *prefix, const reader_fscan_result_t *row)
{
    const reader_fscan_t *s = &c->j->scan;
    put(c, prefix);
    put(c, tx_names[row->tx]);
    if (s->pct) {
        put(c, " peak=");
        put_dec(c, row->peak, 1u);
        put(c, " pct=");
        put_dec(c, row->value, 1u);
    }
    put(c, " dac=");
    put_dec(c, row->duty, 1u);
    put(c, " hits=");
    put_dec(c, row->hits, 1u);
    put_c(c, '/');
    put_dec(c, s->trials, 1u);
    const unsigned rate = (1000u * row->hits + s->trials / 2u) / s->trials;
    put(c, " rate=");
    put_dec(c, rate / 10u, 1u);
    put_c(c, '.');
    put_dec(c, rate % 10u, 1u);
    put_line(c, "%");
}
#endif

/* Each post owns the temporary settings for exactly one field cycle.
 * Between posts core1 can discard the job on Ctrl-C or disconnect. */
static RD_RF_CALL bool cmd_fscan(rc_t *c)
{
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    reader_fscan_t *s = &c->j->scan;
    const uint32_t steps = scan_steps(s);
    const unsigned tx = s->target ? s->target - 1u : c->j->step / steps;
    const unsigned pos = c->j->step % steps;
    const bool calibrate = s->pct && pos == 0u;
    const unsigned trial = calibrate ? 0u : pos - s->pct;
    const unsigned value = s->lo + (trial / s->trials) * s->stride;
    const unsigned duty = calibrate ? RF_DAC_DEFAULT : scan_duty(s, value);
    if (!duty || duty > RF_DAC_TOP) {
        put(c, "err dac-range tx=");
        put_line(c, tx_names[tx]);
        return true;
    }
    if (!rd_field(c, RF_RD_NONE)) {
        put_line(c, "err rf stage=field");
        return true;
    }
    const rf_tx_level_t saved_tx = rf_tx_requested();
    const uint16_t saved_dac = rf_reader_override();
    rf_tx_request((rf_tx_level_t)tx);
    rf_reader_set_override((uint16_t)duty);
    const bool on = rd_field(c, RF_RD_FELICA212);
    rf_status_t st = RF_OK;
    if (on && calibrate) {
        s->peak = rf_reader_scan_peak();
    } else if (on) {
        uint8_t rx[20], idm[8], pmm[8];
        uint16_t n = sizeof rx;
        st = rd_fpoll(c, 0xFFFFu, 0u, rx, &n);
        if (st == RF_OK && felica_cmd_parse_poll(rx, (int)n, idm, pmm) == 0) s->hits++;
    }
    const bool off = rd_field(c, RF_RD_NONE);
    rf_reader_set_override(saved_dac);
    rf_tx_request(saved_tx);
    if (c->aborted) return true;
    if (!on || !off || st == RF_FIELD_OFF || st == RF_PARAM) {
        put_line(c, "err rf");
        return true;
    }
    if (calibrate) {
        if (s->peak && s->peak_only) {
            put(c, "ok tx=");
            put(c, tx_names[tx]);
            put(c, " peak=");
            put_dec(c, s->peak, 1u);
            put_nl(c);
            return true;
        }
        if (s->peak) return false;
        put(c, "err no-peak tx=");
        put_line(c, tx_names[tx]);
        return true;
    }
    if ((trial + 1u) % s->trials) return false;
    const reader_fscan_result_t row = {
        .tx = (uint8_t)tx, .hits = (uint8_t)s->hits, .peak = s->peak,
        .value = (uint16_t)value, .duty = (uint16_t)duty,
    };
    scan_result(c, "fscan tx=", &row);
    if (s->target) {
        scan_window(s, row);
        /* The dispatcher increments step once more if there is another row. */
        for (unsigned next = value + s->stride; next <= s->hi && scan_duty(s, next) == duty; next += s->stride)
            c->j->step += s->trials;
    } else if (row.hits > s->best.hits ||
        (row.hits && row.hits == s->best.hits && row.tx > s->best.tx))
        s->best = row;
    s->hits = 0u;
    if (c->j->step + 1u < (s->target ? 1u : 4u) * steps) return false;
    if (s->target && s->best.hits) {
        const unsigned last = s->lo + (s->hi - s->lo) / s->stride * s->stride;
        const bool left = s->best_lo == scan_duty(s, s->lo);
        const bool right = s->best_hi == scan_duty(s, last);
        put(c, "window tx=");
        put(c, tx_names[tx]);
        put(c, " lo=");
        put_dec(c, s->best_lo, 1u);
        put(c, " hi=");
        put_dec(c, s->best_hi, 1u);
        put(c, " points=");
        put_dec(c, s->best_count, 1u);
        put(c, " edge=");
        put_line(c, left ? (right ? "both" : "lo") : (right ? "hi" : "none"));
    }
    if (s->best.hits) scan_result(c, "best tx=", &s->best);
    else put_line(c, "best none");
    put_line(c, "ok");
#else
    put_line(c, "err unsupported");
#endif
    return true;
}

static void cmd_ask(rc_t *c)
{
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    const reader_job_t *j = c->j;
    const rf_tx_level_t level = (rf_tx_level_t)j->a0;
    if (j->a1 != RD_QUERY) {
        if (!c->s->open) {
            put_line(c, "err reader-closed");
            return;
        }
        if (!rd_field(c, RF_RD_NONE)) {
            put_line(c, "err rf");
            return;
        }
        rf_ask_request(level, j->ask_a, j->ask_b);
    }
    const rf_tx_profile_t p = rf_tx_profile(level);
    put(c, "ok tx=");
    put(c, tx_names[level]);
    put(c, rf_ask_manual(level) ? " ask=manual a=" : " ask=auto a=");
    put_dec(c, p.ask_a, 1u);
    put(c, " b=");
    put_dec(c, p.ask_b, 1u);
    put(c, " nom_a=");
    put_dec(c, p.a, 1u);
    put(c, " nom_b=");
    put_dec(c, p.b, 1u);
    put_nl(c);
#else
    put_line(c, "err unsupported");
#endif
}

static void cmd_tx(rc_t *c)
{
#if RF2040_CARRIER_C2 && RF_CARRIER_DIFFERENTIAL
    if (c->j->a1 == RD_SET) {
        if (!c->s->open) {
            put_line(c, "err reader-closed");
            return;
        }
        if (!rd_field(c, RF_RD_NONE)) {
            put_line(c, "err rf");
            return;
        }
        rf_tx_request((rf_tx_level_t)c->j->a0);
    }
    put(c, "ok tx=");
    put_line(c, tx_names[rf_tx_requested()]);
#else
    put_line(c, "err unsupported");
#endif
}

#if RF2040_CARRIER_V1_0_0
static void metric(rc_t *c, const char *key, uint32_t value)
{
    put(c, key);
    put_dec(c, value, 1u);
}

static void cmd_noise(rc_t *c)
{
    const bool on = c->j->a0 != 0u;
    const rf_reader_bias_t bias = rf_reader_bias();
    if (bias == RF_RD_BIAS_AUTO) {
        put_line(c, "err set-bias");
        return;
    }
    if (!rd_gate(c)) return;
    if (!rd_field(c, RF_RD_NONE) || (on && !rd_field(c, RF_RD_14A))) {
        put_line(c, "err rf stage=field");
        return;
    }
    rf_v1_0_0_noise_t d;
    const bool captured = rf_v1_0_0_noise(on, bias == RF_RD_BIAS_HIGH, &d);
    if (!rd_field(c, RF_RD_NONE)) {
        put_line(c, "err rf stage=release");
        return;
    }
    if (!captured) {
        put_line(c, "err rf stage=capture");
        return;
    }
    put(c, on ? "ok field=on" : "ok field=off");
    put(c, bias == RF_RD_BIAS_HIGH ? " bias=high" : " bias=low");
    metric(c, " us=", d.us);
    metric(c, " rgb=", d.frames);
    metric(c, " edges=", d.edges);
    metric(c, " lost=", d.lost);
    metric(c, " first_cyc=", d.first_cyc);
    metric(c, " min_cyc=", d.min_cyc);
    metric(c, " near_fc16=", d.near_fc16);
    metric(c, " active=", d.active);
    metric(c, " samples=", d.samples);
    metric(c, " start_active=", d.start_active);
    metric(c, " end_active=", d.end_active);
    put_nl(c);
}

static void cmd_rx(rc_t *c)
{
    const char proto = (char)c->j->a0;
    const rf_v1_0_0_rx_t d = rf_v1_0_0_last_rx(proto);
    put(c, "ok last=");
    put_c(c, proto);
    put(c, " xfer=");
    put(c, rf_status_str(d.xfer));
    metric(c, " words=", d.words);
    metric(c, " overflow=", d.overflow);
    metric(c, " start_nfc=", d.start_nfc);
    if (proto != 'f') {
        put(c, " decode=");
        put(c, d.xfer == RF_OK && d.words && !d.overflow ? rf_status_str(d.decode) : "na");
    }
    metric(c, proto == 'a' ? " bits=" : proto == 'f' ? " frames=" : " bytes=", d.size);
    metric(c, proto == 'a' ? " fdt_nfc=" : proto == 'f' ? " first_nfc=" : " sof_nfc=", d.sof_nfc);
    put_nl(c);
}
#endif

static void cmd_bias(rc_t *c)
{
#if RF2040_CARRIER_V1_0_0
    if (c->j->a1 != RD_QUERY) {
        if (!c->s->open) {
            put_line(c, "err reader-closed");
            return;
        }
        /* Even a repeated assignment starts a fresh bench trial. Invalidate
         * any selection and release the old field before changing policy. */
        if (!rd_field(c, RF_RD_NONE)) {
            put_line(c, "err rf");
            return;
        }
        rf_reader_set_bias((rf_reader_bias_t)c->j->a0);
    }
    const rf_reader_bias_t bias = rf_reader_bias();
    put_line(c, bias == RF_RD_BIAS_LOW ? "ok bias=low" : bias == RF_RD_BIAS_HIGH ? "ok bias=high" : "ok bias=auto");
#else
    put_line(c, "err unsupported");
#endif
}

int32_t reader_cmd_step(reader_sess_t *s, reader_job_t *job, const pn532_be_t *be, void *ctx)
{
    rc_t c;
    memset(&c, 0, sizeof c);
    c.s = s;
    c.j = job;
    c.be = be;
    c.ctx = ctx;
    bool done = true;
    if (!job_ok(job) || be == (const pn532_be_t *)0) {
        put_line(&c, "err parse");
    } else if (job->cmd == RDC_OPEN) {
        if (!job->owner_ok) {
            put_line(&c, "err busy");   /* core1 answers `busy owner=` itself; never posted so */
        } else {
            if (!s->open) rd_field_reset(&c);
            s->open = true;
            put_line(&c, "ok mode=reader");
        }
    } else if (job->cmd == RDC_CLOSE) {
        /* a0: the dispatcher's "a tag session runs after this close" (op_reader), or core1's own restart */
        reader_cmd_close(s, be, ctx);
        put_line(&c, job->a0 ? "ok mode=emulate" : "ok mode=idle");
    } else if (job->cmd == RDC_ASK) {
        cmd_ask(&c);
    } else if (job->cmd == RDC_TX) {
        cmd_tx(&c);
    } else if (job->cmd == RDC_BIAS) {
        cmd_bias(&c);
    } else if (job->cmd == RDC_DAC) {
#if RF2040_CARRIER_V1_0_0
        /* GP14 only biases the tag detector on this carrier. */
        put_line(&c, "err unsupported");
#else
        /* contract R4: no session needed, no field switch; the next field on / poll applies it */
        if (job->a1 != RD_QUERY) rf_reader_set_override(job->a1 == RD_DAC_AUTO ? 0u : job->a0);
        const uint16_t ov = rf_reader_override();
        put(&c, "ok dac=");
        if (ov != 0u) put_dec(&c, ov, 1u);
        else put(&c, "auto");
        put(&c, " top=");
        put_dec(&c, RF_DAC_TOP, 1u);
        put_nl(&c);
#endif
    } else if (!s->open) {
        closed_text(&c);
    } else if (job->cmd == RDC_FSCAN) {
        done = cmd_fscan(&c);
    } else {
        switch (job->cmd) {
#if RF2040_CARRIER_V1_0_0
        case RDC_NOISE: cmd_noise(&c); break;
        case RDC_RX:    cmd_rx(&c); break;
#endif
        case RDC_POLL:  cmd_poll(&c); break;
        case RDC_FPOLL: cmd_fpoll(&c); break;
        case RDC_FBLK:  cmd_fblk(&c); break;
        case RDC_FREAD: cmd_fread(&c); break;
        case RDC_FSYS:  done = cmd_fsys(&c); break;
        case RDC_UPAGE: cmd_upage(&c); break;
        case RDC_UINFO: cmd_uinfo(&c); break;
        case RDC_UDUMP: done = cmd_udump(&c); break;
        case RDC_MBLK:  cmd_mblk(&c); break;
        case RDC_VINV:  cmd_vinv(&c); break;
        case RDC_VINFO: cmd_vinfo(&c); break;
        case RDC_VBLK:  done = cmd_vblk(&c); break;
        case RDC_VDUMP: done = cmd_vdump(&c); break;
        default:        put_line(&c, "err parse"); break;
        }
    }
    job->sess_open = s->open ? 1u : 0u;
    if (c.aborted) {
        job->out_len = 0u;
        job->done = 1u;
        return (int32_t)RF_RC_ABORTED;
    }
    if (!done && paced(job->cmd)) job->step++;
    job->done = done ? 1u : 0u;
    job->out_len = c.n;
    return (int32_t)RF_RC_OK;
}

/* ---------------------------------------------------------------- core1: parse */

#define RD_WORDS_MAX 7u

typedef struct {
    const char *p;
    uint32_t    n;
} word_t;

static bool weq(const word_t *w, const char *t)
{
    const size_t k = strlen(t);
    return w->n == k && memcmp(w->p, t, k) == 0;
}

static int nyb(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}

/* exactly 2 * nb hex digits */
static bool p_hex(const word_t *w, uint8_t *out, uint32_t nb)
{
    if (w->n != 2u * nb) return false;
    for (uint32_t i = 0; i < nb; i++) {
        const int hi = nyb(w->p[2u * i]), lo = nyb(w->p[2u * i + 1u]);
        if (hi < 0 || lo < 0) return false;
        out[i] = (uint8_t)(hi << 4 | lo);
    }
    return true;
}

static bool p_hex16(const word_t *w, uint16_t *v)
{
    uint8_t b[2];
    if (!p_hex(w, b, 2u)) return false;
    *v = (uint16_t)(b[0] << 8 | b[1]);
    return true;
}

/* Allow four digits only for raw DAC ranges. */
static bool p_dec_s(const char *s, uint32_t n, uint32_t max, uint16_t *v)
{
    uint32_t x = 0u;
    if (n == 0u || n > (max > 999u ? 4u : 3u)) return false;
    for (uint32_t i = 0; i < n; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
        x = x * 10u + (uint32_t)(s[i] - '0');
    }
    if (x > max) return false;
    *v = (uint16_t)x;
    return true;
}

static bool p_dec(const word_t *w, uint32_t max, uint16_t *v)
{
    return p_dec_s(w->p, w->n, max, v);
}

/* FeLeeCa parse_felica_blkspec(): 0x<1-2 hex> any block via 000B; decimal 0-13 S_PAD via 0009 */
static bool p_blkspec(const word_t *w, uint16_t *blk, uint16_t *svc)
{
    if (w->n >= 2u && w->p[0] == '0' && (w->p[1] == 'x' || w->p[1] == 'X')) {
        if (w->n < 3u || w->n > 4u) return false;
        uint16_t v = 0u;
        for (uint32_t i = 2; i < w->n; i++) {
            const int d = nyb(w->p[i]);
            if (d < 0) return false;
            v = (uint16_t)(v << 4 | (uint16_t)d);
        }
        *blk = v;
        *svc = FELICA_SVC_RO;
        return true;
    }
    if (!p_dec(w, 13u, blk)) return false;
    *svc = FELICA_SVC_RW;
    return true;
}

/* FeLeeCa v_blocks(): "<n>[,<n>..]", 1 to READER_VBLK_MAX numbers 0-255 */
static bool p_list(const word_t *w, uint8_t *blk, uint8_t *nblk)
{
    uint32_t i = 0u, n = 0u;
    for (;;) {
        uint32_t k = 0u;
        while (i + k < w->n && w->p[i + k] != ',') k++;
        uint16_t v = 0u;
        if (n == READER_VBLK_MAX || !p_dec_s(w->p + i, k, 255u, &v)) return false;
        blk[n++] = (uint8_t)v;
        i += k;
        if (i == w->n) break;
        i++;   /* the comma: a number must follow */
        if (i == w->n) return false;
    }
    *nblk = (uint8_t)n;
    return true;
}

static int reply(char *r, uint32_t max, const char *t)
{
    if (r && max) {
        uint32_t i = 0u;
        for (; t[i] && i + 1u < max; i++) r[i] = t[i];
        r[i] = '\0';
    }
    return READER_PARSE_REPLY;
}

typedef struct {
    const char *name;
    uint8_t     cmd, min, max;
} sub_t;

static const sub_t k_subs[] = {
#if RF2040_CARRIER_V1_0_0
    { "noise", RDC_NOISE, 1u, 1u }, { "rx", RDC_RX, 1u, 1u },
#endif
    { "fscan", RDC_FSCAN, 0u, 6u },
    { "ask",   RDC_ASK,   1u, 3u },
    { "tx",    RDC_TX,    0u, 1u },
    { "open",  RDC_OPEN,  0u, 1u }, { "close", RDC_CLOSE, 0u, 1u }, { "stop",  RDC_NONE,  0u, 0u },
    { "watch", RDC_POLL, 0u, 1u },
    { "poll",  RDC_POLL,  0u, 1u }, { "fpoll", RDC_FPOLL, 1u, 1u }, { "fblk",  RDC_FBLK,  1u, 1u },
    { "fread", RDC_FREAD, 2u, 4u }, { "fsys",  RDC_FSYS,  0u, 0u }, { "upage", RDC_UPAGE, 1u, 1u },
    { "udump", RDC_UDUMP, 0u, 1u }, { "mblk",  RDC_MBLK,  3u, 3u }, { "vinv",  RDC_VINV,  0u, 0u },
    { "vinfo", RDC_VINFO, 0u, 1u }, { "vblk",  RDC_VBLK,  1u, 2u }, { "vdump", RDC_VDUMP, 0u, 1u },
    { "dac",   RDC_DAC,   0u, 1u }, { "uinfo", RDC_UINFO, 0u, 0u }, { "bias",  RDC_BIAS,  0u, 1u },
};

/* the arguments (a = the words after the sub-command, na of them) into job; false: `err parse` */
static bool parse_args(reader_job_t *j, const word_t *a, uint32_t na)
{
    switch (j->cmd) {
    case RDC_OPEN:
    case RDC_CLOSE:
        j->force = na == 1u;
        return na == 0u || weq(&a[0], "force");
    case RDC_POLL:
        if (!na) return true;
        if (weq(a, "a")) j->a0 = RF_RD_14A;
        else if (weq(a, "f")) j->a0 = RF_RD_FELICA212;
        else if (weq(a, "b")) j->a0 = RF_RD_14B;
        else if (weq(a, "v")) j->cmd = RDC_VINV;
        else return false;
        return true;
    case RDC_UINFO: case RDC_FSYS: case RDC_VINV:
        return true;
    case RDC_FPOLL:
        return p_hex16(&a[0], &j->a0);
    case RDC_FBLK:
        return p_blkspec(&a[0], &j->a0, &j->a1);
    case RDC_FREAD: {
        uint16_t n = 1u;
        if (!p_hex16(&a[0], &j->a0) || !p_dec(&a[1], 255u, &j->a1)) return false;
        if (na > 2u && (!p_dec(&a[2], READER_FREAD_MAX, &n) || n < 1u)) return false;
        if (na > 3u) {
            if (!p_hex16(&a[3], &j->sc)) return false;
            j->has_sc = 1u;
        }
        j->nblk = (uint8_t)n;
        return (uint32_t)j->a1 + n <= 256u;
    }
    case RDC_UPAGE:
        return p_dec(&a[0], 255u, &j->a0);
    case RDC_UDUMP:
        if (na && weq(a, "auto")) {
            j->a1 = 1u;
            return true;
        }
        j->a0 = 16u;
        return na == 0u || (p_dec(&a[0], 256u, &j->a0) && j->a0 >= 1u);
    case RDC_MBLK:
        if (!p_dec(&a[0], 255u, &j->a0)) return false;
        if (weq(&a[1], "a") || weq(&a[1], "A")) j->a1 = 0u;
        else if (weq(&a[1], "b") || weq(&a[1], "B")) j->a1 = 1u;
        else return false;
        return p_hex(&a[2], j->key, 6u);
    case RDC_VINFO:
    case RDC_VDUMP:
        j->has_uid = na == 1u;
        return na == 0u || p_hex(&a[0], j->uid, 8u);
    case RDC_VBLK:
        j->has_uid = na == 2u;
        if (na == 2u && !p_hex(&a[0], j->uid, 8u)) return false;
        return p_list(&a[na - 1u], j->blk, &j->nblk);
    case RDC_FSCAN: {
        reader_fscan_t *s = &j->scan;
        *s = (reader_fscan_t){ .trials = 10, .pct = 1, .lo = 80, .hi = 125, .stride = 5 };
        for (unsigned i = 0; na && i <= RF_TX_LOW; i++) {
            if (!weq(a, tx_names[i])) continue;
            s->target = (uint8_t)(i + 1u);
            ++a;
            --na;
            break;
        }
        if (s->target && na == 1u && weq(a, "peak")) {
            s->peak_only = 1u;
            return true;
        }
        if (na && !p_dec(a, 100u, &s->trials)) return false;
        if (na > 1u) {
            const bool single = s->target && na == 3u;
            if (!single && na != 5u) return false;
            if (weq(a + 1, "dac")) s->pct = 0;
            else if (!weq(a + 1, "pct")) return false;
            if (!p_dec(a + 2, RF_DAC_TOP, &s->lo)) return false;
            if (single) {
                s->hi = s->lo;
                s->stride = 1u;
            } else if (!p_dec(a + 3, RF_DAC_TOP, &s->hi) || !p_dec(a + 4, RF_DAC_TOP, &s->stride)) return false;
        }
        return scan_valid(s);
    }
    case RDC_ASK: {
        unsigned level = 0;
        while (level <= RF_TX_LOW && !weq(a, tx_names[level])) ++level;
        if (level > RF_TX_LOW) return false;
        j->a0 = (uint16_t)level;
        if (na == 1u) j->a1 = RD_QUERY;
        else if (na == 2u && weq(a + 1, "auto")) j->a1 = RD_DAC_AUTO;
        else {
            uint16_t x, y;
            if (na != 3u || !p_dec(a + 1, RF_CARRIER_TOP, &x) ||
                !p_dec(a + 2, RF_CARRIER_TOP, &y) || !rf_ask_valid(level, x, y)) return false;
            j->ask_a = (uint8_t)x;
            j->ask_b = (uint8_t)y;
        }
        return true;
    }
    case RDC_TX:
        if (!na) {
            j->a1 = RD_QUERY;
            return true;
        }
        for (uint16_t i = 0; i <= RF_TX_LOW; i++) {
            if (weq(a, tx_names[i])) {
                j->a0 = i;
                return true;
            }
        }
        return false;
    case RDC_NOISE:
        j->a0 = weq(a, "on");
        return j->a0 || weq(a, "off");
    case RDC_RX:
        if (weq(a, "a")) j->a0 = 'a';
        else if (weq(a, "f")) j->a0 = 'f';
        else if (weq(a, "b")) j->a0 = 'b';
        else if (weq(a, "v")) j->a0 = 'v';
        else return false;
        return true;
    case RDC_BIAS:
        if (!na) j->a1 = RD_QUERY;
        else if (weq(a, "auto")) j->a0 = RF_RD_BIAS_AUTO;
        else if (weq(a, "low")) j->a0 = RF_RD_BIAS_LOW;
        else if (weq(a, "high")) j->a0 = RF_RD_BIAS_HIGH;
        else return false;
        return true;
    case RDC_DAC: {
        if (!na) {
            j->a1 = RD_QUERY;
            return true;
        }
        /* `auto`, or a decimal duty 1..65535 (1-5 digits; clamped to RF_DAC_TOP by core0) */
        if (weq(&a[0], "auto")) {
            j->a1 = RD_DAC_AUTO;
            return true;
        }
        uint32_t v = 0u;
        if (a[0].n == 0u || a[0].n > 5u) return false;
        for (uint32_t i = 0; i < a[0].n; i++) {
            if (a[0].p[i] < '0' || a[0].p[i] > '9') return false;
            v = v * 10u + (uint32_t)(a[0].p[i] - '0');
        }
        if (v == 0u || v > 0xFFFFu) return false;
        j->a0 = (uint16_t)v;
        return true;
    }
    default:
        return false;
    }
}

int reader_cmd_parse(const char *words, reader_job_t *job, char *reply_buf, uint32_t reply_max)
{
    word_t w[RD_WORDS_MAX + 1u];
    uint32_t nw = 0u;
    memset(job, 0, sizeof *job);
    if (reply_buf && reply_max) reply_buf[0] = '\0';
    for (const char *p = words ? words : ""; *p;) {
        if (*p == ' ') {
            p++;
            continue;
        }
        const char *b = p;
        while (*p && *p != ' ') p++;
        if (nw == RD_WORDS_MAX + 1u) {   /* too many words: counted, not kept */
            nw++;
            break;
        }
        w[nw].p = b;
        w[nw].n = (uint32_t)(p - b);
        nw++;
    }
    if (nw == 0u) return reply(reply_buf, reply_max, "err unsupported\r\n");
    const sub_t *sub = (const sub_t *)0;
    for (uint32_t i = 0; i < sizeof k_subs / sizeof k_subs[0]; i++)
        if (weq(&w[0], k_subs[i].name)) sub = &k_subs[i];
    if (!sub) return reply(reply_buf, reply_max, "err unsupported\r\n");
    /* FeLeeCa's `udump emulate` (and its deprecated `udump load`) loads the dump as the emulated card: out of
     * scope, so `unsupported` as the other out-of-scope commands (whatever follows), not a syntax error */
    if (sub->cmd == RDC_UDUMP && nw >= 2u && (weq(&w[1], "emulate") || weq(&w[1], "load")))
        return reply(reply_buf, reply_max, "err unsupported\r\n");
    const uint32_t na = nw - 1u;
    if (na < sub->min || na > sub->max) return reply(reply_buf, reply_max, "err parse\r\n");
    if (sub->cmd == RDC_NONE) return reply(reply_buf, reply_max, "ok\r\n");   /* reader stop */
    job->cmd = sub->cmd;
    job->watch = weq(&w[0], "watch");
    if (!parse_args(job, w + 1, na)) {
        memset(job, 0, sizeof *job);   /* also wipes a key parsed before the bad word */
        return reply(reply_buf, reply_max, "err parse\r\n");
    }
    return READER_PARSE_JOB;
}
