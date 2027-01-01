// SPDX-License-Identifier: MIT
/* reader_cmd (docs/reader-console.md): the parser's full matrix and the step machine against a scripted fake
 * pn532_be_t with fake cards: FeliCa (1 and 3 systems, with and without Request System Code, status flags, a card
 * leaving mid-read), MIFARE Classic 1K (keys, a READ that fails), Ultralight and a 135-page NTAG215 (READ rollover,
 * NAK past the end, a READ failing mid-dump), ISO-DEP NFC-A cards, a 14B card and ISO 15693 tags (one, two colliding,
 * two that no mask round separates, system information with and without fields, refused blocks, lost and garbled
 * answers). Exact reply bytes, field call sequences, paced steps, lost / close, abort, CRC-16. No SDK, no RF. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "reader_cmd.h"
#include "rf2040_pins.h"
#include "rf_reader.h"
#include "felica_cmd.h"
#include "iso14b_frame.h"
#include "iso15693_cmd.h"
#include "iso15693_frame.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); exit(1); \
} } while (0)
#define CHECK_STR(got, want) do { const char *g_ = (got), *w_ = (want); if (strcmp(g_, w_) != 0) { \
    fprintf(stderr, "%s:%d: got\n---\n%s---\nwant\n---\n%s---\n", __FILE__, __LINE__, g_, w_); exit(1); \
} } while (0)

/* ---------------------------------------------------------------- rf_reader override (`reader dac`, contract R4) */

/* the real one is core0's src/app/rf_reader.c (clamp to [1, RF_DAC_TOP], 0 clears); this stub keeps its rules */
#include "rf_tx.h"

static uint16_t g_override;
static int g_override_sets;
void rf_reader_set_override(uint16_t duty)
{
    g_override = duty > RF_DAC_TOP ? (uint16_t)RF_DAC_TOP : duty;
    g_override_sets++;
}
uint16_t rf_reader_override(void) { return g_override; }
static uint16_t scan_peak;
uint16_t rf_reader_scan_peak(void) { return scan_peak; }

#if RF2040_CARRIER_V1_0_0
#include "mock_v1_0_0_diag.h"
#endif
static rf_reader_bias_t g_bias;
static int g_bias_sets;
void rf_reader_set_bias(rf_reader_bias_t bias)
{
    g_bias = bias;
    g_bias_sets++;
}
rf_reader_bias_t rf_reader_bias(void) { return g_bias; }

/* the V receive-window search brackets (rf_reader.h): logged as B<proto> / E<status> */
static char g_poll[256];
bool rf_reader_poll_begin(rf_rd_proto_t p)
{
    const size_t n = strlen(g_poll);
    snprintf(g_poll + n, sizeof g_poll - n, " B%02X", (unsigned)p);
    return true;
}
void rf_reader_poll_end(rf_rd_proto_t p, rf_status_t st)
{
    const size_t n = strlen(g_poll);
    snprintf(g_poll + n, sizeof g_poll - n, " E%02X:%s", (unsigned)p, st == RF_OK ? "ok" : st == RF_NORESP ? "miss" :
             st == RF_FRAMEERR ? "bad" : st == RF_CRCERR ? "crc" : "other");
}
static const char *polls(void)   /* the log since the last call */
{
    static char b[sizeof g_poll];
    memcpy(b, g_poll, sizeof b);
    g_poll[0] = 0;
    return b;
}

/* ---------------------------------------------------------------- independent CRC-16/CCITT-FALSE (table) */

static uint16_t ref_crc(uint16_t crc, const uint8_t *b, size_t n)
{
    static uint16_t t[256];
    static int init;
    if (!init) {
        for (unsigned i = 0; i < 256; i++) {
            uint16_t r = (uint16_t)(i << 8);
            for (int k = 0; k < 8; k++) r = (uint16_t)((r & 0x8000) ? (r << 1) ^ 0x1021 : r << 1);
            t[i] = r;
        }
        init = 1;
    }
    for (size_t i = 0; i < n; i++) crc = (uint16_t)((crc << 8) ^ t[((crc >> 8) ^ b[i]) & 0xFF]);
    return crc;
}

/* ---------------------------------------------------------------- the fake world */

typedef struct {                 /* a FeliCa card */
    int present, garbled, nsys, rsc, silent_sys, reads_left, refuse_from;
    int wrong_idm, extra_byte;
    uint16_t poll_bytes;
    uint16_t sc[3];
    uint8_t idm[3][8], pmm[8];
} fcard_t;

typedef struct {                 /* an NFC-A card */
    int present;
    rf_status_t act_st, nak_st;
    uint8_t uid[10], uid_len, sak, atqa[2];
    uint8_t key[2][6];
    int read_fail;               /* MIFARE READ fails */
    int npages, fail_page;       /* Ultralight: pages; a READ of fail_page NAKs */
    uint16_t ul_reply_len;       /* Ultralight READ payload length after CRC removal */
    uint8_t version[8], version_n, version_bits;
    rf_status_t version_st;
    uint8_t page[256][4];
    int selected, authed, auth_sector;
} acard_t;

typedef struct {                 /* an ISO 15693 tag */
    int present, sysinfo_err, refuse_blk, lose_blk, lose_n, garble_blk, garble_n, reads;
    int wrong_uid;
    uint8_t uid[8];              /* air order */
    uint8_t info, dsfid, afi, ic, bsize;
    uint16_t nblocks;
} vtag_t;

static struct {
    char log[512];               /* field calls: " +09" on, " -01" off */
    uint8_t proto;               /* field: rf_rd_proto_t, 0 off */
    rf_status_t field_st;
    int abort_at, gates, beats, xch;   /* abort() true from gate abort_at on (0: never); exchanges done */
    size_t log_at_abort;         /* strlen(log) when the abort gate answered true */
    int v_noise;                 /* 15693: every inventory slot a garbled answer (CRC error, 5 bytes) */
    int b_present, b_garbled;
    uint8_t mf_req[18];
    uint16_t mf_n;
    int mf_calls;
    /* 15693 inventory round */
    int in_round, slot, inv_rounds;
    uint8_t mask_len, mask[8];
} W;
static fcard_t F;
static acard_t A;
static vtag_t V[3];

static void logf_(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    size_t n = strlen(W.log);
    vsnprintf(W.log + n, sizeof W.log - n, fmt, ap);
    va_end(ap);
}

static void world_reset(void)
{
    memset(&W, 0, sizeof W);
    memset(&F, 0, sizeof F);
    memset(&A, 0, sizeof A);
    memset(V, 0, sizeof V);
    F.silent_sys = -1;
    F.reads_left = -1;
    F.refuse_from = 256;
    A.fail_page = -1;
    for (int i = 0; i < 3; i++) V[i].refuse_blk = V[i].lose_blk = V[i].garble_blk = -1;
}

static rf_status_t be_field(void *c, rf_rd_proto_t p, bool on)
{
    CHECK(!c);
    logf_(" %c%02X", on ? '+' : '-', (unsigned)p);
    if (W.field_st != RF_OK) return W.field_st;
    if (!on) {
        /* off with the protocol it was switched on with; RF_RD_NONE: `reader open`'s off of a field it does not
         * know (any state) */
        CHECK(W.proto == p || p == RF_RD_NONE);
        W.proto = 0;
        A.selected = A.authed = 0;
        W.in_round = 0;
    } else {
        W.proto = (uint8_t)p;
    }
    return RF_OK;
}

static bool be_abort(void *c)
{
    CHECK(!c);
    W.gates++;
    if (W.abort_at && W.gates == W.abort_at) W.log_at_abort = strlen(W.log);
    return W.abort_at && W.gates >= W.abort_at;
}

static void be_beat(void *c)
{
    CHECK(!c);
    W.beats++;
}

/* ---- NFC-A ---- */

static rf_status_t be_a_activate(void *c, bool wupa, uint8_t *uid, uint8_t *uid_len, uint8_t atqa[2], uint8_t *sak,
                                 uint8_t *ats, uint8_t *ats_len)
{
    CHECK(!c && wupa && !ats && ats_len && W.proto == RF_RD_14A);
    W.xch++;
    *uid_len = 0;
    *ats_len = 0;
    if (!A.present) return RF_NORESP;
    if (A.act_st != RF_OK) return A.act_st;
    memcpy(uid, A.uid, A.uid_len);
    *uid_len = A.uid_len;
    atqa[0] = A.atqa[0];
    atqa[1] = A.atqa[1];
    *sak = A.sak;
    A.selected = 1;
    A.authed = 0;
    return RF_OK;
}

static rf_status_t be_mf1(void *c, const uint8_t *in, uint16_t n, uint8_t *out, uint16_t *out_n)
{
    CHECK(!c && W.proto == RF_RD_14A && n <= sizeof W.mf_req);
    W.xch++;
    W.mf_calls++;
    memcpy(W.mf_req, in, n);
    W.mf_n = n;
    const uint16_t cap = *out_n;
    *out_n = 0;
    if (in[0] == 0x60 || in[0] == 0x61) {
        CHECK(n == 8);         /* §5.9: no UID: the selected card's */
        if (!A.selected) return RF_TIMEOUT;
        if (memcmp(in + 2, A.key[in[0] & 1], 6) != 0) {
            A.selected = A.authed = 0;
            return RF_AUTHERR;
        }
        A.authed = 1;
        A.auth_sector = in[1] / 4;
        return RF_OK;
    }
    CHECK(in[0] == 0x30 && n == 2 && cap >= 16);
    if (!A.authed || in[1] / 4 != A.auth_sector || A.read_fail) return RF_TIMEOUT;
    for (int k = 0; k < 16; k++) out[k] = (uint8_t)(in[1] + k);
    *out_n = 16;
    return RF_OK;
}

static rf_status_t xfer_14a(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    CHECK(j->flags == (RF_XF_TX_CRC | RF_XF_RX_CRC));
    CHECK(j->wait_nfc == 16384u);
    if (j->tx_len == 1u && j->tx[0] == 0x60u) {
        CHECK(A.selected && j->rx_max == 10u);
        memcpy(j->rx, A.version, sizeof A.version);
        o->rx_len = A.version_n;
        o->rx_last_bits = A.version_bits;
        return A.version_st;
    }
    CHECK(j->tx_len == 2 && j->tx[0] == 0x30);
    CHECK(j->rx_max == 18u);
    if (!A.selected) return RF_NORESP;
    const int p = j->tx[1];
    if (p >= A.npages || p == A.fail_page) {   /* 4-bit NAK: rx_len 1, rx_last_bits 4 (pn532_be_t.xfer) */
        A.selected = 0;
        j->rx[0] = 0x0;
        o->rx_len = 1;
        o->rx_last_bits = 4;
        return A.nak_st;
    }
    for (int i = 0; i < 4; i++) memcpy(j->rx + 4 * i, A.page[(p + i) % A.npages], 4);
    o->rx_len = A.ul_reply_len;
    return RF_OK;
}

/* ---- FeliCa ---- */

static int f_sys(uint16_t sc)
{
    if (sc == 0xFFFF) return 0;
    for (int i = 0; i < F.nsys; i++)
        if (F.sc[i] == sc) return i;
    return -1;
}

static rf_status_t be_f_poll(void *c, uint16_t sc, uint8_t rc, uint8_t tsn, uint8_t *out, uint16_t *n)
{
    CHECK(!c && W.proto == RF_RD_FELICA212 && tsn == 0 && (rc == 0 || rc == 1));
    W.xch++;
    const uint16_t cap = *n;
    *n = 0;
    if (!F.present) return RF_NORESP;
    if (F.garbled) return RF_CRCERR;
    const int s = f_sys(sc);
    if (s < 0 || (sc != 0xFFFF && s == F.silent_sys)) return RF_NORESP;
    const uint16_t len = rc == 1 ? 20 : 18;
    CHECK(cap >= len);
    out[0] = (uint8_t)len;
    out[1] = 0x01;
    memcpy(out + 2, F.idm[s], 8);
    memcpy(out + 10, F.pmm, 8);
    if (rc == 1) {
        out[18] = (uint8_t)(F.sc[s] >> 8);
        out[19] = (uint8_t)F.sc[s];
    }
    *n = F.poll_bytes ? F.poll_bytes : len;
    return RF_OK;
}

static rf_status_t xfer_felica(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    CHECK(j->flags == (RF_XF_TX_CRC | RF_XF_RX_CRC) && j->tx_len == j->tx[0] && j->wait_nfc == 0);
    if (!F.present || F.reads_left == 0) return RF_NORESP;
    int s = -1;
    for (int i = 0; i < F.nsys; i++)
        if (memcmp(j->tx + 2, F.idm[i], 8) == 0) s = i;
    if (s < 0) return RF_NORESP;
    uint8_t *r = j->rx;
    if (j->tx[1] == 0x06) {
        CHECK(j->tx_len == 16 && j->tx[10] == 1 && j->tx[13] == 1 && j->tx[14] == 0x80);
        if (F.reads_left > 0) F.reads_left--;
        const uint16_t svc = (uint16_t)(j->tx[11] | j->tx[12] << 8);
        const uint8_t blk = j->tx[15];
        r[1] = 0x07;
        memcpy(r + 2, F.idm[s], 8);
        if (blk >= F.refuse_from) {
            r[0] = 12;
            r[10] = 0x01;
            r[11] = 0xA8;
        } else {
            r[0] = 29;
            r[10] = r[11] = 0;
            r[12] = 1;
            r[13] = (uint8_t)(svc >> 8);
            r[14] = (uint8_t)svc;
            r[15] = blk;
            for (int k = 0; k < 13; k++) r[16 + k] = (uint8_t)(0xA0 + k);
        }
    } else {
        CHECK(j->tx[1] == 0x0C && j->tx_len == 10);
        if (!F.rsc) return RF_NORESP;
        r[0] = (uint8_t)(11 + 2 * F.nsys);
        r[1] = 0x0D;
        memcpy(r + 2, F.idm[s], 8);
        r[10] = (uint8_t)F.nsys;
        for (int i = 0; i < F.nsys; i++) {
            r[11 + 2 * i] = (uint8_t)(F.sc[i] >> 8);
            r[12 + 2 * i] = (uint8_t)F.sc[i];
        }
    }
    if (F.wrong_idm) r[2] ^= 0x01;
    if (F.extra_byte) {
        r[r[0]] = 0x55;
        r[0]++;
    }
    CHECK(r[0] + 2u <= j->rx_max);
    o->rx_len = r[0];
    return RF_OK;
}

/* ---- 14B ---- */

static rf_status_t be_b_reqb(void *c, uint8_t afi, uint8_t *atqb, uint16_t *n)
{
    static const uint8_t q[12] = { 0x50, 0x11, 0x22, 0x33, 0x44, 0, 0, 0, 0, 0x00, 0x71, 0x85 };
    CHECK(!c && afi == 0 && W.proto == RF_RD_14B && *n >= 12);
    W.xch++;
    if (!W.b_present) {
        *n = 0;
        return RF_NORESP;
    }
    memcpy(atqb, q, sizeof q);
    *n = W.b_garbled ? 11u : sizeof q;
    return RF_OK;
}

/* ---- ISO 15693 ---- */

static rf_status_t v_answer(const rf_xfer_job_t *j, rf_xfer_out_t *o, const uint8_t *a, size_t n)
{
    uint8_t w[64];
    memcpy(w, a, n);
    iso14b_crc_append(w, n);
    if (n + 2 > j->rx_max) {
        memcpy(j->rx, w, j->rx_max);
        o->rx_len = j->rx_max;
        return RF_OVERFLOW;
    }
    memcpy(j->rx, w, n + 2);
    o->rx_len = (uint16_t)(n + 2);    /* no RX_CRC: the CRC stays in */
    return RF_OK;
}

static rf_status_t v_slot(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    int hit = -1, k = 0;
    for (int i = 0; i < 3; i++) {
        if (V[i].present && iso15693_mask_match(V[i].uid, W.mask, W.mask_len) &&
            iso15693_inv_slot(V[i].uid, W.mask_len) == W.slot) {
            hit = i;
            k++;
        }
    }
    if (k == 0 && W.v_noise) {
        memset(j->rx, 0xA5, 5);
        o->rx_len = 5;
        return RF_CRCERR;
    }
    if (k == 0) return RF_NORESP;
    if (k > 1) return RF_COLLISION;
    uint8_t a[10] = { 0x00, V[hit].dsfid };
    memcpy(a + 2, V[hit].uid, 8);
    return v_answer(j, o, a, sizeof a);
}

static rf_status_t xfer_15693(const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    CHECK((j->flags & ~RF_XF_EOF_ONLY) == 0 && j->wait_nfc == 0 && j->rx && j->rx_max >= 3 && j->rx_max <= 56);
    if (j->flags & RF_XF_EOF_ONLY) {
        CHECK(j->tx_len == 0 && W.in_round && W.slot < 15);
        W.slot++;
        return v_slot(j, o);
    }
    CHECK(j->tx_len >= 3 && iso14b_crc_ok(j->tx, j->tx_len));
    iso15693_req_t r;
    CHECK(iso15693_parse_req(j->tx, j->tx_len - 2u, &r));
    CHECK((r.flags & ISO15693_REQ_DATA_RATE) != 0);
    if (r.inventory) {
        CHECK(r.cmd == ISO15693_CMD_INVENTORY && r.nslots == 16 && !r.afi_present);
        W.in_round = 1;
        W.inv_rounds++;
        W.slot = 0;
        W.mask_len = r.mask_len;
        memcpy(W.mask, r.mask, 8);
        return v_slot(j, o);
    }
    W.in_round = 0;
    CHECK(r.addressed);
    vtag_t *t = NULL;
    for (int i = 0; i < 3; i++)
        if (V[i].present && memcmp(V[i].uid, r.uid, 8) == 0) t = &V[i];
    if (!t) return RF_NORESP;
    if (r.cmd == ISO15693_CMD_SYSINFO) {
        if (t->sysinfo_err) {
            const uint8_t e[2] = { 0x01, (uint8_t)t->sysinfo_err };
            return v_answer(j, o, e, 2);
        }
        uint8_t a[15], n = 0;
        a[n++] = 0x00;
        a[n++] = t->info;
        memcpy(a + n, t->uid, 8);
        if (t->wrong_uid) a[n] ^= 1;
        n += 8;
        if (t->info & 1) a[n++] = t->dsfid;
        if (t->info & 2) a[n++] = t->afi;
        if (t->info & 4) {
            a[n++] = (uint8_t)(t->nblocks - 1);
            a[n++] = (uint8_t)(t->bsize - 1);
        }
        if (t->info & 8) a[n++] = t->ic;
        return v_answer(j, o, a, n);
    }
    CHECK(r.cmd == ISO15693_CMD_READ1 && r.par_len == 1 && !(r.flags & ISO15693_REQ_OPTION));
    const int blk = r.par[0];
    t->reads++;
    if (blk == t->lose_blk && t->lose_n > 0) {
        t->lose_n--;
        return RF_NORESP;
    }
    if (blk == t->garble_blk && t->garble_n > 0) {
        t->garble_n--;
        return RF_CRCERR;
    }
    if (blk >= t->nblocks || blk == t->refuse_blk) {
        const uint8_t e[2] = { 0x01, 0x10 };
        return v_answer(j, o, e, 2);
    }
    uint8_t a[33];
    a[0] = 0x00;
    for (int k = 0; k < t->bsize; k++) a[1 + k] = (uint8_t)(0x40 * (t - V) + blk + k);
    return v_answer(j, o, a, 1u + t->bsize);
}

static rf_status_t be_xfer(void *c, const rf_xfer_job_t *j, rf_xfer_out_t *o)
{
    CHECK(!c && j->proto == W.proto);
    W.xch++;
    memset(o, 0, sizeof *o);
    switch (j->proto) {
    case RF_RD_14A: return xfer_14a(j, o);
    case RF_RD_FELICA212: return xfer_felica(j, o);
    case RF_RD_15693_ASK100: return xfer_15693(j, o);
    default: CHECK(0); return RF_PARAM;
    }
}

static const pn532_be_t BE = {
    .field = be_field, .xfer = be_xfer, .a_activate = be_a_activate, .mf1 = be_mf1, .f_poll = be_f_poll,
    .b_reqb = be_b_reqb, .abort = be_abort, .beat = be_beat,
};

/* ---- cards ---- */

static void felica_one(void)
{
    static const uint8_t idm[8] = { 0x01, 0x2E, 0x3C, 0x4B, 0x5A, 0x69, 0x78, 0x87 };
    static const uint8_t pmm[8] = { 0x10, 0x0B, 0x4B, 0x42, 0x84, 0x85, 0xD0, 0xFF };
    F.present = 1;
    F.nsys = 1;
    F.rsc = 1;
    F.sc[0] = 0x88B4;
    memcpy(F.idm[0], idm, 8);
    memcpy(F.pmm, pmm, 8);
}

static void felica_three(void)
{
    felica_one();
    F.nsys = 3;
    F.sc[0] = 0xFE00;
    F.sc[1] = 0x0003;
    F.sc[2] = 0x8008;
    for (int s = 1; s < 3; s++) {
        memcpy(F.idm[s], F.idm[0], 8);
        F.idm[s][0] = (uint8_t)(F.idm[0][0] | s << 4);   /* the system number in the IDm's upper nibble */
    }
}

static void mifare_1k(void)
{
    static const uint8_t uid[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    A.present = 1;
    memcpy(A.uid, uid, 4);
    A.uid_len = 4;
    A.sak = 0x08;
    A.atqa[0] = 0x04;
    A.atqa[1] = 0x00;
    memset(A.key[0], 0xFF, 6);
    memcpy(A.key[1], (const uint8_t[]){ 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5 }, 6);
}

static void ultralight(int npages)
{
    static const uint8_t uid[7] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    A.present = 1;
    memcpy(A.uid, uid, 7);
    A.uid_len = 7;
    A.sak = 0x00;
    A.atqa[0] = 0x44;
    A.atqa[1] = 0x00;
    A.npages = npages;
    A.ul_reply_len = 16;
    A.nak_st = RF_OK;
    for (int p = 0; p < npages; p++) {
        A.page[p][0] = (uint8_t)p;
        A.page[p][1] = (uint8_t)~p;
        A.page[p][2] = 0x5A;
        A.page[p][3] = 0xC3;
    }
}

static void vtag(int i, const uint8_t msb[8])
{
    vtag_t *t = &V[i];
    t->present = 1;
    iso15693_uid_to_msb(msb, t->uid);   /* converts both ways: MSB first -> air order */
    t->info = 0x0F;
    t->dsfid = (uint8_t)(0x00 + i);
    t->afi = 0x00;
    t->ic = 0x01;
    t->nblocks = 8;
    t->bsize = 4;
}

static const uint8_t UID0[8] = { 0xE0, 0x04, 0x01, 0x50, 0x12, 0x34, 0x56, 0x78 };   /* NXP, slot 8 */
static const uint8_t UID1[8] = { 0xE0, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x18 };   /* ST, slot 8 too: a mask round */
static const uint8_t UID2[8] = { 0xE0, 0x07, 0x00, 0x00, 0x00, 0xA4, 0x56, 0x78 };   /* TI, low 20 bits = UID0's */

/* ---------------------------------------------------------------- driving */

static reader_sess_t S;
static reader_job_t J;
static char R[128];
static char OUT[24576];   /* vdump of 256 blocks of 32 bytes: 256 x 70 + status */

static int parse(const char *w)
{
    memset(R, 0x55, sizeof R);
    return reader_cmd_parse(w, &J, R, sizeof R);
}

static const char *out_str(void)
{
    static char b[READER_OUT_MAX + 1];
    CHECK(J.out_len <= READER_OUT_MAX);
    memcpy(b, J.out, J.out_len);
    b[J.out_len] = '\0';
    return b;
}

static void step1(void)
{
    CHECK(reader_cmd_step(&S, &J, &BE, NULL) == RF_RC_OK);
}

/* One console line end to end, as core1 drives it: parse; a job is stepped until done (each step's text
 * appended), then wiped. Local replies come back as they are. *steps: posts made. */
static const char *run_n(const char *line, int *steps)
{
    OUT[0] = '\0';
    *steps = 0;
    if (parse(line) == READER_PARSE_REPLY) {
        snprintf(OUT, sizeof OUT, "%s", R);
        return OUT;
    }
    if (J.cmd == RDC_OPEN) J.owner_ok = 1;
    for (;;) {
        CHECK(*steps < 400);
        const uint16_t before = J.step;
        step1();
        (*steps)++;
        strcat(OUT, out_str());
        CHECK(J.sess_open == (S.open ? 1 : 0));
        if (J.done) break;
        CHECK(J.step == before + 1);   /* paced: the step counter moves */
    }
    memset(&J, 0, sizeof J);
    return OUT;
}

static const char *run(const char *line)
{
    int n;
    return run_n(line, &n);
}

static void fresh(void)
{
    world_reset();
    reader_cmd_init(&S);
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    CHECK(S.open && !S.radio_on && !S.active_a && W.xch == 0);
    CHECK_STR(W.log, " -00");   /* the field state is unknown at open: off (review rf-1) */
    W.log[0] = '\0';
}

static void hexs(char *d, const uint8_t *b, int n)
{
    for (int i = 0; i < n; i++) sprintf(d + 2 * i, "%02X", b[i]);
}

/* ---------------------------------------------------------------- parser */

static void expect_reply(const char *w, const char *want)
{
    CHECK(parse(w) == READER_PARSE_REPLY);
    CHECK_STR(R, want);
    static const reader_job_t zero;
    CHECK(memcmp(&J, &zero, sizeof J) == 0);   /* zeroed (a key parsed before a bad word is gone too) */
}

static void expect_job(const char *w, uint8_t cmd)
{
    CHECK(parse(w) == READER_PARSE_JOB);
    CHECK(J.cmd == cmd);
}

static void test_parser(void)
{
    /* unsupported: out of scope, unknown, none */
    static const char *const unsup[] = { "fwblk 1 00112233445566778899AABBCCDDEEFF", "mwblk 1 a FFFFFFFFFFFF 00",
        "uwpage 4 00000000", "vwblk 1 00000000", "magic", "mdump", "mprng", "mnest 0 a FFFFFFFFFFFF 4 a",
        "mhard 0 a FFFFFFFFFFFF 4 a", "mdark 0", "fmac 00 0", "fsvc", "drive", "foo", "", "   ", "POLL", "udump2" };
    for (size_t i = 0; i < sizeof unsup / sizeof unsup[0]; i++) expect_reply(unsup[i], "err unsupported\r\n");
    /* FeLeeCa's `udump emulate|load` (the image load): out of scope, not a syntax error (review conf-4) */
    expect_reply("udump emulate", "err unsupported\r\n");
    expect_reply("udump load", "err unsupported\r\n");
    expect_reply("udump emulate 4", "err unsupported\r\n");
    expect_reply("stop", "ok\r\n");
    expect_reply("  stop  ", "ok\r\n");
    /* every parse error */
    static const char *const bad[] = {
        "stop now", "open forc", "open force x", "close x", "close force force", "poll 1", "fsys x", "vinv 1",
        "poll a b", "poll all", "poll A", "poll aa", "uinfo 1",
        "fpoll", "fpoll 88B", "fpoll 88B4F", "fpoll 88G4", "fpoll 88B4 1",
        "fblk", "fblk 14", "fblk -1", "fblk 0x", "fblk 0x123", "fblk 0xG", "fblk 1 2", "fblk 1000", "fblk a",
        "fread", "fread 008B", "fread 008B 256", "fread 08B 0", "fread 008B 0 0", "fread 008B 0 7", "fread 008B 251 6",
        "fread 008B 0 1 000", "fread 008B 0 1 0003 x", "fread 008B x", "fread 008B 0 x",
        "upage", "upage 256", "upage -1", "upage 1 2", "upage x",
        "udump 0", "udump 257", "udump auto 7", "udump Auto", "udump 1 2", "udump 0016", "udump -1",
        "mblk", "mblk 1 a", "mblk 256 a FFFFFFFFFFFF", "mblk 1 c FFFFFFFFFFFF", "mblk 1 a FFFFFFFFFFF",
        "mblk 1 a FFFFFFFFFFFFF", "mblk 1 a FFFFFFFFFFFG", "mblk 1 ab FFFFFFFFFFFF", "mblk 1 a FFFFFFFFFFFF x",
        "vinfo E00401501234567", "vinfo E004015012345678 1", "vinfo X004015012345678",
        "vblk", "vblk 256", "vblk 1,", "vblk ,1", "vblk 1,,2", "vblk 1,2,3,4,5,6,7,8,9", "vblk 1;2", "vblk 0001",
        "vblk E004015012345678", "vblk E00401501234567 1", "vblk E004015012345678 1 2",
        "vdump 1", "vdump E004015012345678 1", "fread 008B 0 1 0003 a b c d",
        "dac 0", "dac 00", "dac 65536", "dac 100000", "dac -1", "dac x", "dac Auto", "dac auto 1", "dac 1 2",
        "dac 0x10", "bias HIGH", "bias 1", "bias low high", "bias hi", "bias auto 1",
    };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        if (parse(bad[i]) != READER_PARSE_REPLY || strcmp(R, "err parse\r\n") != 0) {
            fprintf(stderr, "parse \"%s\" -> %s\n", bad[i], R);
            exit(1);
        }
        static const reader_job_t zero;
        CHECK(memcmp(&J, &zero, sizeof J) == 0);
    }
    /* a reply never exceeds reply_max - 1 (NUL-terminated) */
    char small[5];
    memset(small, 0x55, sizeof small);
    CHECK(reader_cmd_parse("foo", &J, small, sizeof small) == READER_PARSE_REPLY && strcmp(small, "err ") == 0);
    CHECK(reader_cmd_parse("foo", &J, NULL, 0) == READER_PARSE_REPLY);
    /* every command's job */
    expect_job("open", RDC_OPEN);
    CHECK(!J.force && !J.owner_ok);
    expect_job("open force", RDC_OPEN);
    CHECK(J.force);
    expect_job("close", RDC_CLOSE);
    CHECK(!J.force && J.a0 == 0);
    expect_job(" close  force ", RDC_CLOSE);
    CHECK(J.force);
    expect_job("watch", RDC_POLL);
    CHECK(J.watch && J.a0 == RF_RD_NONE);
    expect_job("watch f", RDC_POLL);
    CHECK(J.watch && J.a0 == RF_RD_FELICA212);
    expect_job("watch v", RDC_VINV);
    CHECK(J.watch);
    expect_job("poll", RDC_POLL);
    CHECK(!J.watch && J.a0 == RF_RD_NONE);
    expect_job("poll a", RDC_POLL);
    CHECK(J.a0 == RF_RD_14A);
    expect_job("poll f", RDC_POLL);
    CHECK(J.a0 == RF_RD_FELICA212);
    expect_job("poll b", RDC_POLL);
    CHECK(J.a0 == RF_RD_14B);
    expect_job("poll v", RDC_VINV);
    expect_job("uinfo", RDC_UINFO);
    expect_job("fpoll 88b4", RDC_FPOLL);
    CHECK(J.a0 == 0x88B4);
    expect_job("fblk 13", RDC_FBLK);
    CHECK(J.a0 == 13 && J.a1 == 0x0009);
    expect_job("fblk 0X8", RDC_FBLK);
    CHECK(J.a0 == 0x08 && J.a1 == 0x000B);
    expect_job("fblk 0x82", RDC_FBLK);
    CHECK(J.a0 == 0x82 && J.a1 == 0x000B);
    expect_job("fread 008B 0", RDC_FREAD);
    CHECK(J.a0 == 0x008B && J.a1 == 0 && J.nblk == 1 && !J.has_sc);
    expect_job("fread 090f 250 6", RDC_FREAD);
    CHECK(J.a0 == 0x090F && J.a1 == 250 && J.nblk == 6 && !J.has_sc);
    expect_job("fread 008B 255 1 0003", RDC_FREAD);
    CHECK(J.a1 == 255 && J.nblk == 1 && J.has_sc && J.sc == 0x0003);
    expect_job("fsys", RDC_FSYS);
    expect_job("upage 15", RDC_UPAGE);
    CHECK(J.a0 == 15);
    expect_job("upage 255", RDC_UPAGE);
    CHECK(J.a0 == 255u);
    expect_job("udump auto", RDC_UDUMP);
    CHECK(!J.a0 && J.a1 == 1u);
    expect_job("udump", RDC_UDUMP);
    CHECK(J.a0 == 16);
    expect_job("udump 256", RDC_UDUMP);
    CHECK(J.a0 == 256);
    expect_job("udump 001", RDC_UDUMP);
    CHECK(J.a0 == 1);
    expect_job("mblk 255 B a0A1a2A3A4A5", RDC_MBLK);
    CHECK(J.a0 == 255 && J.a1 == 1 && memcmp(J.key, (const uint8_t[]){ 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5 }, 6) == 0);
    expect_job("mblk 0 a FFFFFFFFFFFF", RDC_MBLK);
    CHECK(J.a0 == 0 && J.a1 == 0);
    expect_job("vinv", RDC_VINV);
    expect_job("vinfo", RDC_VINFO);
    CHECK(!J.has_uid);
    expect_job("vinfo e004015012345678", RDC_VINFO);
    CHECK(J.has_uid && memcmp(J.uid, UID0, 8) == 0);
    expect_job("vblk 7", RDC_VBLK);
    CHECK(!J.has_uid && J.nblk == 1 && J.blk[0] == 7);
    expect_job("vblk E004015012345678 0,255,3,3,10,11,12,013", RDC_VBLK);
    CHECK(J.has_uid && J.nblk == 8 && J.blk[1] == 255 && J.blk[3] == 3 && J.blk[7] == 13);
    expect_job("vdump", RDC_VDUMP);
    CHECK(!J.has_uid);
    expect_job("vdump E004015012345678", RDC_VDUMP);
    CHECK(J.has_uid);
    /* the core0 state starts at zero */
    CHECK(J.step == 0 && J.lines == 0 && J.done == 0 && J.out_len == 0);
}

/* ---------------------------------------------------------------- sessions, field, lost, close */

/* `reader dac <n>|auto` (docs/c2-fix-contract.md §1 R4): no session, no field call, the override set on core0,
 * the reply `ok dac=<n|auto> top=<RF_DAC_TOP>` */
static void test_dac(void)
{
    world_reset();
    reader_cmd_init(&S);
#if RF2040_CARRIER_V1_0_0
    g_override_sets = 0;
    CHECK_STR(run("dac"), "err unsupported\r\n");
    CHECK_STR(run("dac 245"), "err unsupported\r\n");
    CHECK_STR(run("dac auto"), "err unsupported\r\n");
    CHECK(g_override_sets == 0 && W.log[0] == '\0');
#else
    char want[64];
    expect_job("dac 245", RDC_DAC);
    CHECK(J.a0 == 245 && J.a1 == 0);
    expect_job("dac auto", RDC_DAC);
    CHECK(J.a1 == 1);
    expect_job("dac 65535", RDC_DAC);
    CHECK(J.a0 == 65535);
    memset(&J, 0, sizeof J);
    g_override_sets = 0;
    snprintf(want, sizeof want, "ok dac=auto top=%u\r\n", (unsigned)RF_DAC_TOP);
    CHECK_STR(run("dac"), want);
    CHECK(g_override_sets == 0);
    snprintf(want, sizeof want, "ok dac=245 top=%u\r\n", (unsigned)RF_DAC_TOP);
    CHECK_STR(run("dac 245"), want);
    CHECK(g_override == 245 && g_override_sets == 1 && !S.open && W.log[0] == '\0' && W.xch == 0);
    snprintf(want, sizeof want, "ok dac=%u top=%u\r\n", (unsigned)RF_DAC_TOP, (unsigned)RF_DAC_TOP);
    CHECK_STR(run("dac 65535"), want);   /* clamped by core0 */
    CHECK_STR(run("dac"), want);
    CHECK(g_override_sets == 2 && W.log[0] == '\0');
    snprintf(want, sizeof want, "ok dac=auto top=%u\r\n", (unsigned)RF_DAC_TOP);
    CHECK_STR(run("dac auto"), want);
    CHECK(g_override == 0);
    /* inside a session too; close does not clear it */
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    snprintf(want, sizeof want, "ok dac=7 top=%u\r\n", (unsigned)RF_DAC_TOP);
    CHECK_STR(run("dac 7"), want);
    CHECK_STR(run("close"), "ok mode=idle\r\n");
    CHECK(g_override == 7 && S.open == false);
    CHECK_STR(run("dac"), want);
    CHECK(g_override_sets == 4);
    /* a lent job with a bad argument (core0 re-checks): err parse, nothing set */
    CHECK(parse("dac 9") == READER_PARSE_JOB);
    J.a0 = 0;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(g_override == 7);
    memset(&J, 0, sizeof J);
    snprintf(want, sizeof want, "ok dac=auto top=%u\r\n", (unsigned)RF_DAC_TOP);
    CHECK_STR(run("dac auto"), want);
#endif
}

static void test_fscan(void)
{
    fresh();
    CHECK_STR(run("fscan 0"), "err parse\r\n");
    CHECK_STR(run("fscan 101"), "err parse\r\n");
    CHECK_STR(run("fscan 5 pct 1 200 1"), "err parse\r\n");
    CHECK_STR(run("fscan 5 dac 200 100 1"), "err parse\r\n");
    CHECK_STR(run("fscan 5 dac 1 100 0"), "err parse\r\n");
    CHECK_STR(run("fscan 5 pct 100"), "err parse\r\n");
    CHECK_STR(run("fscan 5 dac 1 9999 100"), "err parse\r\n");
#if RF2040_CARRIER_C2
    CHECK_STR(run("fscan low 2 dac 1 402 1"), "err parse\r\n");
    CHECK_STR(run("fscan low 1 pct 201"), "err parse\r\n");
    CHECK_STR(run("fscan bad 10 dac 60"), "err parse\r\n");
    CHECK_STR(run("fscan peak"), "err parse\r\n");
    CHECK_STR(run("fscan mid 5 dac 10 20"), "err parse\r\n");
    CHECK(parse("fscan mid 100 dac 1 401 1") == READER_PARSE_JOB);
    scan_peak = 39;
    CHECK_STR(run("fscan low peak"), "ok tx=low peak=39\r\n");
    CHECK(!W.xch && !S.radio_on && !rf_reader_override() && rf_tx_requested() == RF_TX_FULL);
    felica_one();
    CHECK_STR(run("fscan low 2 dac 60"),
              "fscan tx=low dac=60 hits=2/2 rate=100.0%\r\n"
              "window tx=low lo=60 hi=60 points=1 edge=both\r\n"
              "best tx=low dac=60 hits=2/2 rate=100.0%\r\nok\r\n");
    CHECK(W.xch == 2);
    CHECK(parse("fscan low 2 pct 108 130 1") == READER_PARSE_JOB);
    int posts = 0;
    do { step1(); CHECK(++posts <= 21); } while (!J.done);
    CHECK(posts == 21 && W.xch == 22);
    CHECK_STR(out_str(), "fscan tx=low peak=39 pct=130 dac=51 hits=2/2 rate=100.0%\r\n"
              "window tx=low lo=42 hi=51 points=10 edge=both\r\n"
              "best tx=low peak=39 pct=117 dac=46 hits=2/2 rate=100.0%\r\nok\r\n");
    CHECK(parse("fscan low 10 dac 45 77 1") == READER_PARSE_JOB);
    for (int d = 45; d <= 77; d++) {
        for (int n = 0; n < 10; n++) {
            F.present = (d >= 51 && d <= 70) || d == 73 || (d == 50 && n < 9);
            step1();
        }
    }
    CHECK(J.done && !S.radio_on && W.xch == 352);
    CHECK_STR(out_str(), "fscan tx=low dac=77 hits=0/10 rate=0.0%\r\n"
              "window tx=low lo=51 hi=70 points=20 edge=none\r\n"
              "best tx=low dac=60 hits=10/10 rate=100.0%\r\nok\r\n");
    fresh();
    CHECK(parse("fscan 100 dac 1234 1334 1") == READER_PARSE_JOB);
    CHECK(J.scan.lo == 1234u && J.scan.hi == 1334u && !J.scan.pct);
    J.scan.stride = 0;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    felica_one();
    scan_peak = 200;
    CHECK_STR(run("tx mid"), "ok tx=mid\r\n");
    rf_reader_set_override(333);
    CHECK(parse("fscan 3 pct 95 95 1") == READER_PARSE_JOB);
    step1();   /* peak only */
    CHECK(!J.done && !J.out_len && W.xch == 0 && W.proto == 0);
    step1();
    F.garbled = 1;
    step1();
    F.garbled = 0;
    step1();
    CHECK_STR(out_str(), "fscan tx=full peak=200 pct=95 dac=190 hits=2/3 rate=66.7%\r\n");
    CHECK(W.xch == 3 && !S.radio_on && g_override == 333 && rf_tx_requested() == RF_TX_MID);
    scan_peak = 0;
    step1();
    CHECK_STR(out_str(), "err no-peak tx=high\r\n");
    CHECK(J.done && !S.radio_on && g_override == 333 && rf_tx_requested() == RF_TX_MID);
    /* The high-drive result survives later calibrations and losing rows. */
    CHECK(parse("fscan 3 pct 95 95 1") == READER_PARSE_JOB);
    for (unsigned tx = 0; tx < 4; ++tx) {
        scan_peak = (uint16_t)(400 - 100 * tx);
        step1();
        for (unsigned k = 0; k < 3; ++k) {
            F.present = k < (tx == 1 ? 2u : 1u);
            step1();
        }
    }
    CHECK_STR(out_str(), "fscan tx=low peak=100 pct=95 dac=95 hits=1/3 rate=33.3%\r\n"
              "best tx=high peak=300 pct=95 dac=285 hits=2/3 rate=66.7%\r\nok\r\n");
    F.present = 1;
    CHECK(strstr(run("fscan 1 dac 350 351 1"), "best tx=low dac=350 hits=1/1 rate=100.0%\r\nok\r\n"));
    F.present = 0;
    CHECK_STR(run("fscan 1 dac 350 350 1"),
              "fscan tx=full dac=350 hits=0/1 rate=0.0%\r\n"
              "fscan tx=high dac=350 hits=0/1 rate=0.0%\r\n"
              "fscan tx=mid dac=350 hits=0/1 rate=0.0%\r\n"
              "fscan tx=low dac=350 hits=0/1 rate=0.0%\r\nbest none\r\nok\r\n");
    W.abort_at = W.gates + 1;
    CHECK(parse("fscan 1 dac 100 200 1") == READER_PARSE_JOB);
    CHECK(reader_cmd_step(&S, &J, &BE, NULL) == RF_RC_ABORTED);
    CHECK(W.proto == 0 && !S.radio_on && g_override == 333 && rf_tx_requested() == RF_TX_MID);
    rf_reader_set_override(0);
    fresh();
    scan_peak = 200;
    CHECK(parse("fscan") == READER_PARSE_JOB);
    for (int i = 0; i < 404; ++i) {
        step1();
        CHECK(J.done == (i == 403));
    }
    CHECK(W.xch == 400 && !S.radio_on);
    CHECK_STR(out_str(), "fscan tx=low peak=200 pct=125 dac=250 hits=0/10 rate=0.0%\r\nbest none\r\nok\r\n");
    reader_cmd_lost(&S);
    CHECK_STR(run("fscan"), "err reader-closed\r\n");
#else
    CHECK_STR(run("fscan"), "err unsupported\r\n");
#endif
}

static void test_ask(void)
{
    world_reset();
    reader_cmd_init(&S);
    CHECK_STR(run("ask bogus"), "err parse\r\n");
    CHECK_STR(run("ask mid 0 9"), "err parse\r\n");
    CHECK_STR(run("ask mid 1"), "err parse\r\n");
    CHECK_STR(run("ask mid 1 25"), "err parse\r\n");
#if RF2040_CARRIER_C2
    CHECK_STR(run("ask mid auto"), "err reader-closed\r\n");
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    const rf_tx_profile_t orig = rf_tx_profile(RF_TX_MID);
#if RF_SYS_PER_FC == 25
    CHECK_STR(run("ask mid 8 17"), "err parse\r\n");
    CHECK_STR(run("ask mid 9 18"), "err parse\r\n");
    CHECK_STR(run("ask mid 6 19"), "ok tx=mid ask=manual a=6 b=19 nom_a=8 nom_b=17\r\n");
#else
    CHECK_STR(run("ask mid 3 7"), "err parse\r\n");
    CHECK_STR(run("ask mid 4 8"), "err parse\r\n");
    CHECK_STR(run("ask mid 3 8"), "ok tx=mid ask=manual a=3 b=8 nom_a=3 nom_b=7\r\n");
#endif
    CHECK(rf_tx_requested() == RF_TX_FULL && rf_ask_manual(RF_TX_MID) && !rf_ask_manual(RF_TX_FULL));
    const rf_tx_profile_t changed = rf_tx_profile(RF_TX_MID);
    CHECK(changed.a == orig.a && changed.b == orig.b && changed.ask_b != orig.ask_b);
    CHECK(parse("ask mid") == READER_PARSE_JOB);
    J.a0 = 99;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(strstr(run("ask mid auto"), "ask=auto"));
    CHECK(!rf_ask_manual(RF_TX_MID) && rf_tx_profile(RF_TX_MID).ask_b == orig.ask_b);
    CHECK(strstr(run("ask full auto"), "ask=auto"));
    reader_cmd_lost(&S);
#else
    CHECK_STR(run("ask mid"), "err unsupported\r\n");
#endif
}

static void test_tx(void)
{
    world_reset();
    reader_cmd_init(&S);
    CHECK_STR(run("tx 0"), "err parse\r\n");
    CHECK_STR(run("tx mid low"), "err parse\r\n");
#if RF2040_CARRIER_C2
    CHECK_STR(run("tx"), "ok tx=full\r\n");
    CHECK_STR(run("tx low"), "err reader-closed\r\n");
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    CHECK_STR(run("tx high"), "ok tx=high\r\n");
    CHECK_STR(run("tx mid"), "ok tx=mid\r\n");
    CHECK_STR(run("tx low"), "ok tx=low\r\n");
    CHECK(parse("tx full") == READER_PARSE_JOB);
    J.a0 = RF_TX_LOW + 1u;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK_STR(run("tx"), "ok tx=low\r\n");
    reader_cmd_lost(&S);
    CHECK_STR(run("tx"), "ok tx=full\r\n");
#else
    CHECK_STR(run("tx low"), "err unsupported\r\n");
#endif
}

static void test_bias(void)
{
    world_reset();
    reader_cmd_init(&S);
    g_bias_sets = g_override_sets = 0;
#if RF2040_CARRIER_V1_0_0
    CHECK_STR(run("bias"), "ok bias=auto\r\n");
    CHECK_STR(run("bias high"), "err reader-closed\r\n");
    CHECK_STR(run("bias auto"), "err reader-closed\r\n");
    CHECK_STR(run("noise on"), "err reader-closed\r\n");
    CHECK(!g_bias_sets && W.log[0] == '\0');
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    W.log[0] = '\0';
    CHECK_STR(run("bias high"), "ok bias=high\r\n");
    CHECK_STR(run("bias"), "ok bias=high\r\n");
    CHECK(g_bias_sets == 1 && W.log[0] == '\0');
    CHECK_STR(run("noise off"), "ok field=off bias=high us=2000 rgb=2 edges=0 lost=0 first_cyc=0 min_cyc=0 near_fc16=0 active=0 samples=500 start_active=0 end_active=0\r\n");
    CHECK_STR(run("rx f"), "ok last=f xfer=OK words=36 overflow=0 start_nfc=0 frames=1 first_nfc=0\r\n");
    CHECK(!S.radio_on && !W.xch && !W.log[0]);
    g_capture_fail = true;
    CHECK_STR(run("noise on"), "err rf stage=capture\r\n");
    CHECK_STR(W.log, " +01 -01");
    CHECK(!S.radio_on && !W.xch);
    g_capture_fail = false;
    W.log[0] = '\0';
    ultralight(45);
    CHECK(strstr(run("poll a"), "tech=ultralight"));
    CHECK_STR(run("bias"), "ok bias=high\r\n");
    CHECK(S.radio_on && S.active_a && S.uid_len == 7 && W.xch == 1);
    CHECK_STR(W.log, " +01");
    CHECK_STR(run("bias low"), "ok bias=low\r\n");
    CHECK_STR(W.log, " +01 -01");
    CHECK(!S.radio_on && !S.active_a && !S.uid_len && S.open && W.proto == RF_RD_NONE);
    W.log[0] = '\0';
    CHECK_STR(run("poll f"), "ok cards=0\r\n");
    CHECK_STR(run("bias low"), "ok bias=low\r\n");   /* a fresh trial even when repeated */
    CHECK_STR(W.log, " +09 -09");
    CHECK_STR(run("poll f"), "ok cards=0\r\n");
    W.field_st = RF_TIMEOUT;
    CHECK_STR(run("bias high"), "err rf\r\n");
    CHECK_STR(run("bias"), "ok bias=low\r\n");
    CHECK(S.radio_on && S.open && g_bias_sets == 3);
    W.field_st = RF_OK;
    CHECK_STR(run("bias auto"), "ok bias=auto\r\n");
    CHECK(!S.radio_on && S.open);
    CHECK_STR(run("bias high"), "ok bias=high\r\n");
    CHECK_STR(run("close"), "ok mode=idle\r\n");
    CHECK_STR(run("bias"), "ok bias=auto\r\n");
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    CHECK_STR(run("bias low"), "ok bias=low\r\n");
    CHECK(strstr(run("poll a"), "tech=ultralight"));
    W.log[0] = '\0';
    CHECK(parse("bias high") == READER_PARSE_JOB);
    J.a0 = 3u;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(S.radio_on && S.active_a && g_bias == RF_RD_BIAS_LOW);
    reader_cmd_lost(&S);
    CHECK_STR(run("bias"), "ok bias=auto\r\n");
    CHECK(!S.open && W.proto == RF_RD_14A && W.log[0] == '\0');   /* new owner controls the field */
#else
    CHECK_STR(run("bias"), "err unsupported\r\n");
    CHECK_STR(run("bias low"), "err unsupported\r\n");
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    CHECK_STR(run("poll f"), "ok cards=0\r\n");
    W.log[0] = '\0';
    CHECK_STR(run("bias high"), "err unsupported\r\n");
    CHECK_STR(run("bias auto"), "err unsupported\r\n");
    CHECK(!g_bias_sets && S.radio_on && W.log[0] == '\0');
#endif
    CHECK(!g_override_sets);
}

static void test_session(void)
{
    world_reset();
    reader_cmd_init(&S);
    CHECK_STR(run("poll"), "err reader-closed\r\n");
    CHECK_STR(run("udump"), "err reader-closed\r\n");
    CHECK_STR(run("vblk 1,2"), "err reader-closed\r\n");
    CHECK(W.log[0] == '\0' && W.xch == 0);
    /* close without a session: nothing to switch off */
    CHECK_STR(run("close"), "ok mode=idle\r\n");
    CHECK(W.log[0] == '\0');
    /* a0 (op_reader: a tag session runs) -> mode=emulate, also without a session (review conf-1) */
    CHECK(parse("close") == READER_PARSE_JOB);
    J.a0 = 1;
    step1();
    CHECK_STR(out_str(), "ok mode=emulate\r\n");
    CHECK(J.done && !J.sess_open && W.log[0] == '\0');
    /* open refused when core1 did not clear it (owner_ok 0): defensive */
    CHECK(parse("open") == READER_PARSE_JOB);
    step1();
    CHECK_STR(out_str(), "err busy\r\n");
    CHECK(J.done && !J.sess_open && !S.open);
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    CHECK(S.open && !S.radio_on);
    CHECK_STR(W.log, " -00");                                /* the unknown field off (review rf-1) */
    W.log[0] = '\0';
    CHECK_STR(run("open force"), "ok mode=reader\r\n");     /* again: nothing changes */
    CHECK(S.open && W.log[0] == '\0');
    /* the first card command switches the field on lazily; an NFC-A attempt without an answer may have left a
     * card READY (a lost SELECT): the next switch cycles the field (review rf-2) */
    CHECK_STR(run("poll"), "ok cards=0\r\n");
    CHECK_STR(W.log, " +09 +01 -01 +05");
    CHECK(S.radio_on && S.proto == RF_RD_14B && !S.active_a);
    /* close: field off (the protocol it is on with), mode=idle; a0 = 1 (core1 restarts emulation) -> emulate */
    W.log[0] = '\0';
    CHECK(parse("close") == READER_PARSE_JOB);
    J.a0 = 1;
    step1();
    CHECK_STR(out_str(), "ok mode=emulate\r\n");
    CHECK(J.done && !J.sess_open && !S.open && !S.radio_on);
    CHECK_STR(W.log, " -05");
    /* lost: closed without a field call; next command err reader-closed, no field call */
    fresh();
    felica_one();
    CHECK(strstr(run("poll"), "tech=felica"));
    W.log[0] = '\0';
    reader_cmd_lost(&S);
    CHECK(!S.open && !S.radio_on && W.log[0] == '\0');
    CHECK_STR(run("fblk 1"), "err reader-closed\r\n");
    CHECK(W.log[0] == '\0');
    /* re-open: the field the new owner left (FeliCa here) is switched off, so the first NFC-A command starts from
     * reset cards (an ACTIVE card ignores WUPA; review rf-1); the backend then waits t_RESET before the next on */
    CHECK(W.proto == RF_RD_FELICA212);
    CHECK_STR(run("open"), "ok mode=reader\r\n");
    CHECK_STR(W.log, " -00");
    CHECK(W.proto == 0 && S.open && !S.radio_on && !S.active_a);
    W.log[0] = '\0';
    CHECK_STR(run("open"), "ok mode=reader\r\n");   /* already open: nothing */
    CHECK(W.log[0] == '\0');
    reader_cmd_lost(&S);
    /* the console close (p == NULL): field off only if this session switched it on */
    reader_cmd_close(&S, &BE, NULL);
    CHECK(W.log[0] == '\0');
    fresh();
    reader_cmd_close(&S, &BE, NULL);
    CHECK(W.log[0] == '\0' && !S.open);
    fresh();
    mifare_1k();
    CHECK(strstr(run("poll"), "tech=mifare"));
    W.log[0] = '\0';
    reader_cmd_close(&S, &BE, NULL);
    CHECK_STR(W.log, " -01");
    CHECK(!S.open && !S.radio_on && !S.active_a);
    /* a field that cannot be switched: err rf */
    fresh();
    W.field_st = RF_FIELD_OFF;
    CHECK_STR(run("poll"), "err rf\r\n");
    CHECK_STR(run("fblk 1"), "err rf\r\n");
    CHECK_STR(run("upage 0"), "err rf\r\n");
    CHECK_STR(run("vinv"), "err rf\r\n");
    CHECK_STR(run("fsys"), "err rf\r\n");
    CHECK(W.xch == 0);
    /* a job core0 must not trust: corrupted arguments / state, unknown cmd, no backend */
    fresh();
    CHECK(parse("poll a") == READER_PARSE_JOB);
    J.a0 = 0x101u;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(W.xch == 0 && W.log[0] == '\0');
    CHECK(parse("vblk 1,2") == READER_PARSE_JOB);
    J.nblk = 200;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(J.done);
    CHECK(parse("vblk 1,2") == READER_PARSE_JOB);
    J.step = 2;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(parse("udump 8") == READER_PARSE_JOB);
    J.step = 2;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(parse("fread 008B 0 6") == READER_PARSE_JOB);
    J.a1 = 252;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(parse("fsys") == READER_PARSE_JOB);
    J.count = 17;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(parse("vdump") == READER_PARSE_JOB);
    J.bsize = 33;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(parse("fblk 0x20") == READER_PARSE_JOB);
    J.a1 = 0x0009;   /* 0009 only for S_PAD 0-13 */
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    memset(&J, 0, sizeof J);
    J.cmd = RDC_N;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    J.cmd = RDC_NONE;
    step1();
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(parse("poll") == READER_PARSE_JOB);
    CHECK(reader_cmd_step(&S, &J, NULL, NULL) == RF_RC_OK);
    CHECK_STR(out_str(), "err parse\r\n");
    CHECK(W.xch == 0 && W.log[0] == '\0');
}

/* an NFC-A command after a FeliCa one cycles the field only when a Type A card may be active */
static void test_field_switching(void)
{
    fresh();
    felica_one();
    ultralight(16);
    CHECK(strstr(run("fblk 1"), "blk 01 svc=0009"));
    CHECK_STR(W.log, " +09");
    W.field_st = RF_TIMEOUT;
    CHECK_STR(run("upage 0"), "err rf\r\n");
    CHECK(!S.radio_on && S.proto == RF_RD_NONE);
    W.field_st = RF_OK;
    W.proto = RF_RD_NONE;
    W.log[0] = '\0';
    CHECK(strstr(run("fblk 1"), "blk 01 svc=0009"));
    CHECK_STR(W.log, " +09");   /* retry re-enables the field after a failed switch */
    W.log[0] = '\0';
    CHECK(strstr(run("upage 0"), "ok\r\n"));     /* FeliCa -> 14A: no Type A card active before: no cycle */
    CHECK_STR(W.log, " +01");
    CHECK(S.active_a);
    W.log[0] = '\0';
    CHECK(strstr(run("fblk 1"), "ok\r\n"));      /* active_a: off, then FeliCa */
    CHECK_STR(W.log, " -01 +09");
    CHECK(!S.active_a);
    W.log[0] = '\0';
    CHECK(strstr(run("upage 0"), "ok\r\n"));
    CHECK_STR(W.log, " +01");
    W.log[0] = '\0';
    CHECK(strstr(run("upage 4"), "ok\r\n"));     /* 14A again with a card active: a cycle (every command from WUPA) */
    CHECK_STR(W.log, " -01 +01");
    /* a garbled activation may have left a card active too */
    fresh();
    A.present = 1;
    A.act_st = RF_COLLISION;
    CHECK_STR(run("upage 0"), "err rf\r\n");
    CHECK(S.active_a);
    W.log[0] = '\0';
    CHECK_STR(run("vinv"), "ok tags=0\r\n");
    CHECK_STR(W.log, " -01 +0B");
    /* no answer: a card may still be READY / ACTIVE (an ATQA, then a lost anticollision or SELECT answer is
     * RF_NORESP too), so the next NFC-A command cycles the field (review rf-2) */
    fresh();
    CHECK_STR(run("upage 0"), "err no-card\r\n");
    CHECK(S.active_a);
    W.log[0] = '\0';
    CHECK_STR(run("upage 0"), "err no-card\r\n");
    CHECK_STR(W.log, " -01 +01");
    /* a setup failure reached no card: no cycle */
    fresh();
    A.present = 1;
    A.act_st = RF_PARAM;
    CHECK_STR(run("upage 0"), "err rf\r\n");
    CHECK(!S.active_a);
    W.log[0] = '\0';
    CHECK_STR(run("upage 0"), "err rf\r\n");
    CHECK_STR(W.log, "");
}

/* ---------------------------------------------------------------- poll */

static void test_poll_one(void)
{
    fresh();
    felica_one();
    ultralight(16);
    W.b_present = 1;
    CHECK_STR(run("poll a"), "card tech=ultralight uid=04112233445566 sak=00 atqa=4400\r\nok cards=1\r\n");
    CHECK(W.xch == 1 && S.active_a);
    CHECK_STR(W.log, " +01");
    CHECK_STR(run("poll b"), "card tech=iso14b pupi=11223344 atqb=501122334400000000007185\r\nok cards=1\r\n");
    CHECK_STR(W.log, " +01 -01 +05");
    CHECK_STR(run("poll f"), "card tech=felica idm=012E3C4B5A697887 pmm=100B4B428485D0FF\r\nok cards=1\r\n");
    CHECK(W.xch == 3);
    W.b_present = 0;
    CHECK_STR(run("poll b"), "ok cards=0\r\n");
    F.garbled = 1;
    CHECK_STR(run("poll f"), "err rf stage=poll\r\n");
    A.act_st = RF_NORESP;
    CHECK_STR(run("poll a"), "ok cards=0\r\n");
    CHECK(W.xch == 6);
    vtag(0, UID0);
    CHECK_STR(run("poll v"), "tag uid=E004015012345678 dsfid=00\r\nok tags=1\r\n");
    CHECK(W.inv_rounds == 1);
    W.b_present = W.b_garbled = 1;
    CHECK_STR(run("poll b"), "err rf stage=poll\r\n");
    fresh();
    A.present = 1;
    A.uid_len = 4;
    A.sak = 0x20;
    A.atqa[0] = 0x04;
    memcpy(A.uid, (uint8_t[]){ 0x08, 1, 2, 3, 4, 5, 6, 7, 8, 9 }, 10);
    CHECK_STR(run("poll a"), "card tech=nfca uid=08010203 sak=20 atqa=0400\r\nok cards=1\r\n");
    A.uid_len = 10;
    CHECK_STR(run("poll a"), "card tech=nfca uid=08010203040506070809 sak=20 atqa=0400\r\nok cards=1\r\n");
    A.uid_len = 5;
    CHECK_STR(run("poll a"), "err rf stage=poll\r\n");
    fresh();
    W.field_st = RF_TIMEOUT;
    CHECK_STR(run("poll f"), "err rf stage=field\r\n");
    CHECK_STR(run("poll a"), "err rf stage=field\r\n");
    CHECK_STR(run("poll b"), "err rf stage=field\r\n");
    CHECK_STR(run("poll v"), "err rf\r\n");
    CHECK_STR(W.log, " +09 +01 +05 +0B");
    CHECK(!W.xch);
    reader_cmd_lost(&S);
    CHECK_STR(run("poll a"), "err reader-closed\r\n");
    CHECK_STR(run("uinfo"), "err reader-closed\r\n");
}

static void test_poll(void)
{
    fresh();
    CHECK_STR(run("poll"), "ok cards=0\r\n");
    CHECK(W.xch == 3);
    /* FeliCa first: golden */
    fresh();
    felica_one();
    mifare_1k();
    CHECK_STR(run("poll"), "card tech=felica idm=012E3C4B5A697887 pmm=100B4B428485D0FF\r\nok cards=1\r\n");
    CHECK_STR(W.log, " +09");
    /* MIFARE Classic: golden; the next poll cycles the field (active_a) */
    fresh();
    mifare_1k();
    CHECK_STR(run("poll"), "card tech=mifare uid=DEADBEEF sak=08 atqa=0400\r\nok cards=1\r\n");
    CHECK_STR(W.log, " +09 +01");
    CHECK(S.active_a && S.uid_len == 4 && S.sak == 0x08);
    CHECK_STR(run("poll"), "card tech=mifare uid=DEADBEEF sak=08 atqa=0400\r\nok cards=1\r\n");
    CHECK_STR(W.log, " +09 +01 -01 +09 +01");
    /* Ultralight */
    fresh();
    ultralight(16);
    CHECK_STR(run("poll"), "card tech=ultralight uid=04112233445566 sak=00 atqa=4400\r\nok cards=1\r\n");
    /* ISO-DEP NFC-A cards (SAK 20): nfca, 4- and 7-byte UIDs; a 10-byte UID */
    fresh();
    A.present = 1;
    memcpy(A.uid, (const uint8_t[]){ 0x08, 0x01, 0x02, 0x03 }, 4);
    A.uid_len = 4;
    A.sak = 0x20;
    A.atqa[0] = 0x04;
    CHECK_STR(run("poll"), "card tech=nfca uid=08010203 sak=20 atqa=0400\r\nok cards=1\r\n");
    memcpy(A.uid, (const uint8_t[]){ 0x04, 0x5A, 0x3B, 0x21, 0x7C, 0x6D, 0x80 }, 7);
    A.uid_len = 7;
    A.atqa[0] = 0x44;
    A.atqa[1] = 0x03;
    CHECK_STR(run("poll"), "card tech=nfca uid=045A3B217C6D80 sak=20 atqa=4403\r\nok cards=1\r\n");
    A.sak = 0x00;
    A.atqa[1] = 0x00;
    A.uid_len = 10;
    memcpy(A.uid, (const uint8_t[]){ 1, 2, 3, 4, 5, 6, 7, 8, 9, 0x10 }, 10);
    CHECK_STR(run("poll"), "card tech=nfca uid=01020304050607080910 sak=00 atqa=4400\r\nok cards=1\r\n");
    /* a 7-byte UID with SAK 08 is not `mifare` (4-byte UIDs only), and SAK 00 + 4-byte UID is nfca */
    A.uid_len = 7;
    A.sak = 0x08;
    CHECK(strstr(run("poll"), "card tech=nfca uid=01020304050607 sak=08 atqa=4400\r\n"));
    A.uid_len = 4;
    A.sak = 0x00;
    CHECK(strstr(run("poll"), "card tech=nfca uid=01020304 sak=00"));
    /* 14B: golden (rf2040 extension) */
    fresh();
    W.b_present = 1;
    CHECK_STR(run("poll"), "card tech=iso14b pupi=11223344 atqb=501122334400000000007185\r\nok cards=1\r\n");
    CHECK_STR(W.log, " +09 +01 -01 +05");   /* the NFC-A attempt (no answer) sets active_a: 14B after a cycle */
    /* garbled: err rf only when no technology found a card */
    fresh();
    F.present = 1;
    F.garbled = 1;
    CHECK_STR(run("poll"), "err rf\r\n");
    W.b_present = 1;
    CHECK(strstr(run("poll"), "card tech=iso14b"));
    fresh();
    A.present = 1;
    A.act_st = RF_CRCERR;
    CHECK_STR(run("poll"), "err rf\r\n");
    A.act_st = RF_TIMEOUT;   /* no answer */
    CHECK_STR(run("poll"), "ok cards=0\r\n");
    /* a malformed UID length is garbled */
    fresh();
    A.present = 1;
    A.uid_len = 5;
    CHECK_STR(run("poll"), "err rf\r\n");
}

/* ---------------------------------------------------------------- FeliCa */

static void test_felica(void)
{
    fresh();
    felica_three();
    CHECK_STR(run("fpoll FFFF"), "card tech=felica idm=012E3C4B5A697887 pmm=100B4B428485D0FF\r\nok\r\n");
    CHECK_STR(run("fpoll 0003"), "card tech=felica idm=112E3C4B5A697887 pmm=100B4B428485D0FF\r\nok\r\n");
    CHECK_STR(run("fpoll 1234"), "err no-card\r\n");
    F.garbled = 1;
    CHECK_STR(run("fpoll 0003"), "err rf\r\n");
    F.garbled = 0;
    F.poll_bytes = 19;  /* incomplete request data */
    CHECK_STR(run("poll f"), "err rf stage=poll\r\n");
    F.poll_bytes = 20;  /* LEN says 18 */
    CHECK_STR(run("fpoll FFFF"), "err rf\r\n");
    F.poll_bytes = 21;  /* outside the receive window */
    CHECK_STR(run("fsys"), "err rf\r\n");
    F.poll_bytes = 0;
    F.wrong_idm = 1;
    CHECK_STR(run("fblk 5"), "err rf\r\n");
    F.refuse_from = 0;
    CHECK_STR(run("fread 000B 1"), "err rf\r\n");
    F.refuse_from = 256;
    F.wrong_idm = 0;
    F.extra_byte = 1;
    CHECK_STR(run("fread 000B 1"), "err rf\r\n");
    F.extra_byte = 0;
    /* fblk: golden for both services */
    CHECK_STR(run("fblk 5"), "blk 05 svc=0009 000905A0A1A2A3A4A5A6A7A8A9AAABAC\r\nok\r\n");
    CHECK_STR(run("fblk 0x82"), "blk 82 svc=000B 000B82A0A1A2A3A4A5A6A7A8A9AAABAC\r\nok\r\n");
    F.refuse_from = 0x80;
    CHECK_STR(run("fblk 0x82"), "err status sf1=01 sf2=A8\r\n");
    /* fread: decimal block numbers, the SC's card */
    F.refuse_from = 256;
    CHECK_STR(run("fread 008B 9 2"),
              "blk 09 008B09A0A1A2A3A4A5A6A7A8A9AAABAC\r\nblk 10 008B0AA0A1A2A3A4A5A6A7A8A9AAABAC\r\nok\r\n");
    CHECK_STR(run("fread 090F 254 2 0003"),
              "blk 254 090FFEA0A1A2A3A4A5A6A7A8A9AAABAC\r\nblk 255 090FFFA0A1A2A3A4A5A6A7A8A9AAABAC\r\nok\r\n");
    CHECK_STR(run("fread 090F 0 1 1234"), "err no-card\r\n");   /* with SC: no 14A fallback */
    /* a refused block mid-read keeps the lines before it */
    F.refuse_from = 2;
    CHECK_STR(run("fread 1000 0 6"),
              "blk 00 100000A0A1A2A3A4A5A6A7A8A9AAABAC\r\nblk 01 100001A0A1A2A3A4A5A6A7A8A9AAABAC\r\n"
              "err status sf1=01 sf2=A8\r\n");
    /* the card leaves mid-read */
    F.refuse_from = 256;
    F.reads_left = 3;
    const int x0 = W.xch;
    CHECK_STR(run("fread 1000 0 6"),
              "blk 00 100000A0A1A2A3A4A5A6A7A8A9AAABAC\r\nblk 01 100001A0A1A2A3A4A5A6A7A8A9AAABAC\r\n"
              "blk 02 100002A0A1A2A3A4A5A6A7A8A9AAABAC\r\nerr no-card\r\n");
    CHECK(W.xch - x0 == 1 + 4);   /* the poll, three reads, the one that failed: nothing after it */
    /* fblk / fread without SC: no FeliCa answer but an NFC-A card -> not-felica; nothing -> no-card */
    fresh();
    mifare_1k();
    CHECK_STR(run("fblk 1"), "err not-felica\r\n");
    CHECK_STR(W.log, " +09 +01");
    CHECK_STR(run("fread 008B 0"), "err not-felica\r\n");
    A.present = 0;
    CHECK_STR(run("fblk 1"), "err no-card\r\n");
    A.present = 1;
    A.act_st = RF_COLLISION;
    CHECK_STR(run("fblk 1"), "err rf\r\n");
    fresh();
    F.present = 1;
    F.garbled = 1;
    CHECK_STR(run("fblk 1"), "err rf\r\n");
}

static void test_fsys(void)
{
    /* one system, RSC answered: paced, step by step */
    fresh();
    felica_one();
    CHECK(parse("fsys") == READER_PARSE_JOB);
    step1();
    CHECK_STR(out_str(), "sys 88B4 idm=012E3C4B5A697887 pmm=100B4B428485D0FF name=amusement-ic\r\nok systems=1\r\n");
    CHECK(J.done && J.sess_open);
    /* three systems, the second does not answer its own poll */
    fresh();
    felica_three();
    F.silent_sys = 1;
    CHECK(parse("fsys") == READER_PARSE_JOB);
    step1();
    CHECK_STR(out_str(), "sys FE00 idm=012E3C4B5A697887 pmm=100B4B428485D0FF name=common-area\r\n");
    CHECK(!J.done && J.out_len == 69 && J.step == 1 && J.count == 3 && J.lines == 1);
    step1();
    CHECK_STR(out_str(), "sys 0003 idm=- pmm=- name=transit\r\n");
    CHECK(!J.done && J.step == 2);
    step1();
    CHECK_STR(out_str(), "sys 8008 idm=212E3C4B5A697887 pmm=100B4B428485D0FF\r\nok systems=3\r\n");
    CHECK(J.done);
    /* no RSC answer: the polled code alone, rsc=none */
    fresh();
    felica_three();
    F.rsc = 0;
    const char *fallback = "sys FE00 idm=012E3C4B5A697887 pmm=100B4B428485D0FF name=common-area\r\n"
                           "ok systems=1 rsc=none\r\n";
    CHECK_STR(run("fsys"), fallback);
    F.rsc = 1;
    F.wrong_idm = 1;
    CHECK_STR(run("fsys"), fallback);
    F.wrong_idm = 0;
    F.extra_byte = 1;
    CHECK_STR(run("fsys"), fallback);
    /* no card / garbled */
    fresh();
    CHECK_STR(run("fsys"), "err no-card\r\n");
    F.present = 1;
    F.garbled = 1;
    CHECK_STR(run("fsys"), "err rf\r\n");
    /* lost between steps */
    fresh();
    felica_three();
    CHECK(parse("fsys") == READER_PARSE_JOB);
    step1();
    CHECK(!J.done);
    W.log[0] = '\0';
    reader_cmd_lost(&S);
    step1();
    CHECK_STR(out_str(), "err reader-closed\r\n");
    CHECK(J.done && !J.sess_open && W.log[0] == '\0');
}

/* ---------------------------------------------------------------- Ultralight / NTAG */

static void test_uinfo(void)
{
    fresh();
    CHECK_STR(run("uinfo"), "err no-card\r\n");
    A.present = 1;
    A.uid_len = 4;
    A.sak = 0x20;
    CHECK_STR(run("uinfo"), "err not-ultralight\r\n");
    CHECK(W.xch == 2);   /* no GET_VERSION on an incompatible target */
    fresh();
    ultralight(135);
    memcpy(A.version, (uint8_t[]){ 0, 4, 4, 2, 1, 0, 0x11, 3 }, 8);
    A.version_n = 8;
    CHECK_STR(run("uinfo"), "ok uid=04112233445566 version=0004040201001103 model=ntag215 pages=135\r\n");
    CHECK(W.xch == 2 && W.beats == 2);   /* activation and GET_VERSION only */
    A.version[6] = 0x0Fu;
    CHECK_STR(run("uinfo"), "ok uid=04112233445566 version=0004040201000F03 model=ntag213 pages=45\r\n");
    A.version[6] = 0x13u;
    CHECK_STR(run("uinfo"), "ok uid=04112233445566 version=0004040201001303 model=ntag216 pages=231\r\n");
    A.version[2] = 3u;   /* a size code alone cannot identify a product */
    CHECK_STR(run("uinfo"), "ok uid=04112233445566 version=0004030201001303\r\n");
    A.version_n = 7u;
    CHECK_STR(run("uinfo"), "err rf\r\n");
    A.version_n = 9u;
    CHECK_STR(run("uinfo"), "err rf\r\n");
    A.version_n = 8u;
    A.version_bits = 4u;
    CHECK_STR(run("uinfo"), "err rf\r\n");
    A.version_bits = 0u;
    A.version_st = RF_CRCERR;
    CHECK_STR(run("uinfo"), "err rf\r\n");
    A.version_bits = 4u;
    A.version_n = 1u;
    CHECK_STR(run("uinfo"), "err unsupported\r\n");   /* invalid-command NAK without CRC */
    A.version[0] = 1u;
    CHECK_STR(run("uinfo"), "err rf\r\n");
    A.version_st = RF_NORESP;
    CHECK_STR(run("uinfo"), "err no-response\r\n");
}

static void test_auto_dump(void)
{
    static const uint16_t sizes[] = { 45u, 135u, 231u };
    for (unsigned i = 0; i < 3u; i++) {
        fresh();
        const int pages = sizes[i];
        ultralight(pages);
        memcpy(A.version, (uint8_t[]){ 0, 4, 4, 2, 1, 0, (uint8_t)(0x0Fu + 2u * i), 3 }, 8);
        A.version_n = 8u;
        /* Valid user data can repeat page 0 where a smaller tag would
         * end. An explicit version resolves that ambiguity. */
        if (pages > 45) memcpy(A.page[45], A.page[0], 4);
        const int reads = (pages + 3) / 4;
        int steps = 0;
        const char *text = run_n("udump auto", &steps);
        uint16_t crc = 0xFFFFu;
        for (int k = 0; k < pages; k++) crc = ref_crc(crc, A.page[k], 4);
        char suffix[64];
        snprintf(suffix, sizeof suffix, "ok len=%d crc=%04X\r\n", 4 * pages, crc);
        CHECK(steps == reads && W.xch == reads + 2 && strstr(text, suffix));
        int lines = 0;
        for (const char *line = text; (line = strstr(line, "\r\n")); line += 2) ++lines;
        CHECK(lines == pages + 1);
    }
    fresh();
    ultralight(135);
    A.version_n = 8u;
    CHECK_STR(run("udump auto"), "err unsupported\r\n");
    CHECK(W.xch == 2);                           /* no speculative READ */
    A.version_n = 1u;
    A.version_bits = 4u;
    CHECK_STR(run("udump auto"), "err unsupported\r\n");
    A.version_st = RF_NORESP;
    CHECK_STR(run("udump auto"), "err no-response\r\n");
    A.version_st = RF_CRCERR;
    A.version_bits = 0u;
    CHECK_STR(run("udump auto"), "err rf\r\n");
}

static void test_ultralight(void)
{
    fresh();
    ultralight(16);
    /* Real UID and BCC bytes at the start distinguish a 16-page rollover. */
    memcpy(A.page[0], (const uint8_t[]){ 0x04, 0x11, 0x22, 0xBF }, 4);
    memcpy(A.page[1], A.uid + 3, 4);
    A.page[2][0] = 0x44;
    CHECK_STR(run("upage 13"), "13 0DF25AC3\r\n14 0EF15AC3\r\n15 0FF05AC3\r\n00 041122BF\r\nok\r\n");
    CHECK_STR(run("upage 14"), "14 0EF15AC3\r\n15 0FF05AC3\r\n00 041122BF\r\n01 33445566\r\nok\r\n");
    CHECK_STR(run("upage 15"), "15 0FF05AC3\r\n00 041122BF\r\n01 33445566\r\n02 44FD5AC3\r\nok\r\n");
    CHECK(W.xch == 6);
    ultralight(45);
    CHECK_STR(run("upage 14"), "14 0EF15AC3\r\n15 0FF05AC3\r\n16 10EF5AC3\r\n17 11EE5AC3\r\nok\r\n");
    memcpy(A.page[16], (const uint8_t[]){ 0x04, 0x11, 0x22, 0xBF }, 4);
    CHECK_STR(run("upage 15"), "15 0FF05AC3\r\n16 041122BF\r\n17 11EE5AC3\r\n18 12ED5AC3\r\nok\r\n");
    CHECK_STR(run("upage 16"), "16 041122BF\r\n17 11EE5AC3\r\n18 12ED5AC3\r\n19 13EC5AC3\r\nok\r\n");
    CHECK_STR(run("upage 45"), "err read\r\n");
    memcpy(A.page[0], (const uint8_t[]){ 0x04, 0x11, 0x22, 0xBF }, 4);
    memcpy(A.page[1], A.uid + 3, 4);
    A.page[2][0] = 0x44;
    CHECK_STR(run("upage 44"), "44 2CD35AC3\r\n00 041122BF\r\n01 33445566\r\n02 44FD5AC3\r\nok\r\n");
    ultralight(256);
    CHECK_STR(run("upage 255"), "255 FF005AC3\r\n00 00FF5AC3\r\n01 01FE5AC3\r\n02 02FD5AC3\r\nok\r\n");
    ultralight(16);
    CHECK_STR(run("upage 0"), "00 00FF5AC3\r\n01 01FE5AC3\r\n02 02FD5AC3\r\n03 03FC5AC3\r\nok\r\n");
    for (uint16_t len = 15; len <= 17; len += 2) {
        A.ul_reply_len = len;
        int before = W.xch;
        CHECK_STR(run("upage 0"), "err read\r\n");
        CHECK(W.xch == before + 2);  /* one activation and one READ */
        before = W.xch;
        CHECK_STR(run("udump 4"), "err read\r\n");
        CHECK(W.xch == before + 2);
    }
    A.ul_reply_len = 16;
    A.fail_page = 4;
    CHECK_STR(run("upage 4"), "err read\r\n");
    A.nak_st = RF_CRCERR;
    CHECK_STR(run("upage 4"), "err read\r\n");
    A.fail_page = -1;
    fresh();
    CHECK_STR(run("upage 0"), "err no-card\r\n");
    mifare_1k();
    CHECK_STR(run("upage 0"), "err not-ultralight\r\n");
    /* udump: 4 steps, 16 lines, len 64, the CRC over the page bytes printed */
    fresh();
    ultralight(16);
    CHECK(parse("udump") == READER_PARSE_JOB);
    step1();
    CHECK_STR(out_str(), "00 00FF5AC3\r\n01 01FE5AC3\r\n02 02FD5AC3\r\n03 03FC5AC3\r\n");
    CHECK(!J.done && J.step == 1 && J.lines == 4 && J.len == 16);
    step1();
    step1();
    CHECK(!J.done && J.lines == 12);
    step1();
    CHECK(J.done && J.lines == 16 && J.len == 64);
    uint16_t crc = 0xFFFF;
    for (int p = 0; p < 16; p++) crc = ref_crc(crc, A.page[p], 4);
    char want[160];
    snprintf(want, sizeof want, "12 0CF35AC3\r\n13 0DF25AC3\r\n14 0EF15AC3\r\n15 0FF05AC3\r\nok len=64 crc=%04X\r\n", crc);
    CHECK_STR(out_str(), want);
    CHECK(J.crc == crc);
    /* udump 135 on an NTAG215: 34 READs, 135 lines, the last READ rolls over (only 132-134 printed) */
    fresh();
    ultralight(135);
    int steps = 0;
    const char *o = run_n("udump 135", &steps);
    CHECK(steps == 34);
    int lines = 0;
    for (const char *q = o; (q = strstr(q, "\r\n")) != NULL; q += 2) lines++;
    CHECK(lines == 136);
    crc = 0xFFFF;
    for (int p = 0; p < 135; p++) crc = ref_crc(crc, A.page[p], 4);
    snprintf(want, sizeof want, "134 86795AC3\r\nok len=540 crc=%04X\r\n", crc);
    CHECK(strlen(o) > strlen(want) && strcmp(o + strlen(o) - strlen(want), want) == 0);
    CHECK(strncmp(o, "00 00FF5AC3\r\n", 13) == 0 && strstr(o, "\r\n99 639C5AC3\r\n100 649B5AC3\r\n"));
    /* past the end: READ 132 rolls over to page 0 (pages 132-134 then the card's page 0): the card ends at 135,
     * one of the sizes that end inside a READ, and the rolled-over bytes are page 0's, so the dump ends there as a
     * failed READ over the 135 real pages (review conf-5: no page 135 under a valid CRC) */
    o = run_n("udump 140", &steps);
    CHECK(steps == 34);
    snprintf(want, sizeof want, "134 86795AC3\r\nerr read len=540 crc=%04X\r\n", crc);
    CHECK(strcmp(o + strlen(o) - strlen(want), want) == 0 && !strstr(o, "\r\n135 "));
    /* NTAG213 (45 pages): READ 44 = page 44 then pages 0-2 (12 bytes compared) */
    fresh();
    ultralight(45);
    crc = 0xFFFF;
    for (int p = 0; p < 45; p++) crc = ref_crc(crc, A.page[p], 4);
    o = run_n("udump 48", &steps);
    snprintf(want, sizeof want, "44 2CD35AC3\r\nerr read len=180 crc=%04X\r\n", crc);
    CHECK(steps == 12 && strcmp(o + strlen(o) - strlen(want), want) == 0);
    o = run_n("udump 45", &steps);
    snprintf(want, sizeof want, "44 2CD35AC3\r\nok len=180 crc=%04X\r\n", crc);
    CHECK(steps == 12 && strcmp(o + strlen(o) - strlen(want), want) == 0);
    /* data at a card-end address that is not page 0's: a real page (a larger card), printed */
    fresh();
    ultralight(48);
    memcpy(A.page[45], A.page[0], 4);   /* pages 45-47 differ from 0-2 as a whole: only i = 1 (12 bytes) is checked */
    crc = 0xFFFF;
    for (int p = 0; p < 48; p++) crc = ref_crc(crc, A.page[p], 4);
    o = run_n("udump 48", &steps);
    snprintf(want, sizeof want, "47 2FD05AC3\r\nok len=192 crc=%04X\r\n", crc);
    CHECK(steps == 12 && strcmp(o + strlen(o) - strlen(want), want) == 0);
    /* a READ failing mid-dump: lines before it, err read with len / crc; at step 0: err read alone */
    fresh();
    ultralight(16);
    A.fail_page = 8;
    crc = 0xFFFF;
    for (int p = 0; p < 8; p++) crc = ref_crc(crc, A.page[p], 4);
    o = run_n("udump", &steps);
    CHECK(steps == 3);
    snprintf(want, sizeof want, "07 07F85AC3\r\nerr read len=32 crc=%04X\r\n", crc);
    CHECK(strcmp(o + strlen(o) - strlen(want), want) == 0);
    A.fail_page = 0;
    CHECK_STR(run("udump 8"), "err read\r\n");
    /* udump of fewer pages than a READ gives */
    A.fail_page = -1;
    crc = 0xFFFF;
    for (int p = 0; p < 2; p++) crc = ref_crc(crc, A.page[p], 4);
    snprintf(want, sizeof want, "00 00FF5AC3\r\n01 01FE5AC3\r\nok len=8 crc=%04X\r\n", crc);
    CHECK_STR(run("udump 2"), want);
    /* udump on a non-Ultralight card / none */
    fresh();
    CHECK_STR(run("udump"), "err no-card\r\n");
    mifare_1k();
    CHECK_STR(run("udump"), "err not-ultralight\r\n");
    /* lost mid-dump */
    fresh();
    ultralight(16);
    CHECK(parse("udump") == READER_PARSE_JOB);
    step1();
    reader_cmd_lost(&S);
    W.log[0] = '\0';
    const int x0 = W.xch;
    step1();
    CHECK_STR(out_str(), "err reader-closed\r\n");
    CHECK(J.done && W.xch == x0 && W.log[0] == '\0');
}

/* ---------------------------------------------------------------- MIFARE Classic */

static void test_mifare(void)
{
    fresh();
    mifare_1k();
    CHECK_STR(run("mblk 4 a FFFFFFFFFFFF"), "blk 04 0405060708090A0B0C0D0E0F10111213\r\nok\r\n");
    CHECK(W.mf_calls == 2 && W.xch == 3);  /* activation, Classic AUTH and READ, no generic transfer */
    CHECK(W.mf_n == 2 && W.mf_req[0] == 0x30 && W.mf_req[1] == 4);
    CHECK_STR(run("mblk 130 b A0A1A2A3A4A5"), "blk 130 82838485868788898A8B8C8D8E8F9091\r\nok\r\n");
    CHECK_STR(W.log, " +01 -01 +01");
    /* the AUTH request: 61 blk key, n 8 (§5.9) */
    CHECK(parse("mblk 7 b A0A1A2A3A4A5") == READER_PARSE_JOB);
    A.read_fail = 1;
    step1();
    CHECK_STR(out_str(), "err read\r\n");
    CHECK(W.mf_n == 2 && W.mf_req[0] == 0x30 && W.mf_req[1] == 7);
    A.read_fail = 0;
    CHECK_STR(run("mblk 7 a A0A1A2A3A4A5"), "err auth\r\n");
    CHECK(W.mf_n == 8 && W.mf_req[0] == 0x60 && W.mf_req[1] == 7 && W.mf_req[2] == 0xA0 && W.mf_req[7] == 0xA5);
    CHECK_STR(run("mblk 7 b FFFFFFFFFFFF"), "err auth\r\n");
    CHECK(W.mf_req[0] == 0x61);
    /* not a MIFARE Classic (SAK & 0x18 == 0), no card, garbled */
    fresh();
    ultralight(16);
    CHECK_STR(run("mblk 4 a FFFFFFFFFFFF"), "err not-mifare\r\n");
    A.present = 0;
    CHECK_STR(run("mblk 4 a FFFFFFFFFFFF"), "err no-card\r\n");
    A.present = 1;
    A.act_st = RF_PARITYERR;
    CHECK_STR(run("mblk 4 a FFFFFFFFFFFF"), "err rf\r\n");
}

/* ---------------------------------------------------------------- ISO 15693 */

static void test_v_search(void)
{
    /* every V command searches an unproven tap before its first exchange and reports its evidence */
    fresh();
    (void)polls();
    (void)run("vinv");
    CHECK_STR(polls(), " B0B E0B:miss");
    vtag(0, UID0);
    (void)run("vinv");
    CHECK_STR(polls(), " B0B E0B:ok");
    (void)run("vinfo");
    CHECK_STR(polls(), " B0B E0B:ok");
    (void)run("vinfo E004015012345678");       /* no inventory: the addressed answer is the evidence */
    CHECK_STR(polls(), " B0B E0B:ok");
    V[0].wrong_uid = 1;
    CHECK_STR(run("vinfo E004015012345678"), "err rf\r\n");
    CHECK_STR(polls(), " B0B E0B:bad");
    V[0].wrong_uid = 0;
    V[0].sysinfo_err = 0x01;                    /* a refusal is an answer */
    (void)run("vinfo E004015012345678");
    CHECK_STR(polls(), " B0B E0B:ok");
    /* Addressed dumps report just the first block, with or without sysinfo. */
    (void)run("vdump E004015012345678");
    CHECK_STR(polls(), " B0B E0B:ok");
    V[0].sysinfo_err = 0;
    (void)run("vdump E004015012345678");
    CHECK_STR(polls(), " B0B E0B:ok");
    V[0].bsize = 0;                             /* empty data is not evidence */
    CHECK_STR(run("vblk E004015012345678 1"), "err rf blk=001\r\n");
    CHECK_STR(polls(), " B0B E0B:bad");
    V[0].bsize = 4;
    V[0].garble_blk = 0;
    V[0].garble_n = 2;
    CHECK_STR(run("vdump E004015012345678"), "err rf blk=000\r\n");
    CHECK_STR(polls(), " B0B E0B:crc");
    V[0].garble_n = 1;                         /* successful retry */
    CHECK(strstr(run("vblk E004015012345678 0"), "ok blocks=1 "));
    CHECK_STR(polls(), " B0B E0B:ok");
    CHECK(parse("vblk E004015012345678 0,1") == READER_PARSE_JOB);
    step1();
    V[0].bsize = 8;
    step1();
    CHECK(J.done && strstr(out_str(), "err rf blk=001 blocks=1 len=4 "));
    CHECK_STR(polls(), " B0B E0B:ok E0B:bad");
    V[0].bsize = 4;
    (void)run("vblk 1,2");
    CHECK_STR(polls(), " B0B E0B:ok");
    (void)run("vblk E004015012345678 1,2");
    CHECK_STR(polls(), " B0B E0B:ok");
    (void)run("vdump");
    CHECK_STR(polls(), " B0B E0B:ok");
    V[0].lose_blk = 2;
    V[0].lose_n = 2;
    (void)run("vblk 1,2");                      /* lost on the way: the next command searches */
    CHECK_STR(polls(), " B0B E0B:ok E0B:miss");
    V[0].present = 0;
    (void)run("vblk E004015012345678 1");
    CHECK_STR(polls(), " B0B E0B:miss");
    W.v_noise = 1;                              /* only garbage: not a tag, so not a proof of the threshold */
    (void)run("vinv");
    CHECK_STR(polls(), " B0B E0B:bad");
    (void)run("vinfo");
    CHECK_STR(polls(), " B0B E0B:bad");
    W.v_noise = 0;
    /* an aborted inventory is no evidence */
    vtag(0, UID0);
    CHECK(parse("vinv") == READER_PARSE_JOB);
    W.gates = 0;
    W.abort_at = 3;
    CHECK(reader_cmd_step(&S, &J, &BE, NULL) == RF_RC_ABORTED);
    CHECK_STR(polls(), " B0B");
    W.abort_at = 0;
}

static void test_15693(void)
{
    char want[512], u[17];
    /* vinv: one tag (golden), none, two colliding (mask recursion), two that no round separates */
    fresh();
    CHECK_STR(run("vinv"), "ok tags=0\r\n");
    CHECK(W.inv_rounds == 1);
    vtag(0, UID0);
    W.inv_rounds = 0;
    CHECK_STR(run("vinv"), "tag uid=E004015012345678 dsfid=00\r\nok tags=1\r\n");
    CHECK_STR(W.log, " +0B");
    CHECK(W.inv_rounds == 1 && W.beats >= 16);
    vtag(1, UID1);
    W.inv_rounds = 0;
    CHECK_STR(run("vinv"), "tag uid=E002000000000018 dsfid=01\r\ntag uid=E004015012345678 dsfid=00\r\nok tags=2\r\n");
    CHECK(W.inv_rounds == 2);
    V[1].present = 0;
    vtag(2, UID2);
    W.inv_rounds = 0;
    CHECK_STR(run("vinv"), "ok tags=0 collisions=1\r\n");
    CHECK(W.inv_rounds == 1 + 4);   /* mask lengths 0, 4, 8, 12, 16 */
    vtag(1, UID1);
    CHECK_STR(run("vinv"), "tag uid=E002000000000018 dsfid=01\r\nok tags=1 collisions=1\r\n");
    /* noise in every empty slot (CRC errors count as collided slots, so the mask recursion would push a child
     * round for each: 69905 rounds at depth 4): one step stops at RD_V_XCH_MAX = 512 exchanges (32 rounds) and
     * ends as a transport error after the tag lines found (review constraints-1) */
    fresh();
    W.v_noise = 1;
    CHECK_STR(run("vinv"), "err rf\r\n");
    CHECK(W.xch == 512 && W.inv_rounds == 32);
    vtag(0, UID0);
    W.xch = W.inv_rounds = 0;
    CHECK_STR(run("vinv"), "tag uid=E004015012345678 dsfid=00\r\nerr rf\r\n");
    CHECK(W.xch == 512 && W.inv_rounds == 32);
    /* the depth-0 round of vinfo is not affected: noise is a collided slot there */
    CHECK_STR(run("vinfo"), "err collision\r\n");
    W.v_noise = 0;

    /* vinfo: every field (golden), mfr from the UID, no fields, errors */
    fresh();
    vtag(0, UID0);
    V[0].dsfid = 0x5A;
    V[0].afi = 0x07;
    V[0].ic = 0x01;
    V[0].nblocks = 28;
    CHECK_STR(run("vinfo"), "ok uid=E004015012345678 mfr=nxp blocks=28 bsize=4 afi=07 dsfid=5A ic=01\r\n");
    V[0].info = 0x00;
    CHECK_STR(run("vinfo E004015012345678"), "ok uid=E004015012345678 mfr=nxp\r\n");
    V[0].info = 0x05;
    CHECK_STR(run("vinfo"), "ok uid=E004015012345678 mfr=nxp blocks=28 bsize=4 dsfid=5A\r\n");
    vtag(1, UID1);
    V[1].info = 0x08;
    CHECK_STR(run("vinfo"), "err collision\r\n");
    CHECK_STR(run("vinfo E002000000000018"), "ok uid=E002000000000018 mfr=st ic=01\r\n");
    V[0].present = 0;
    vtag(2, UID2);
    V[2].info = 0;
    CHECK_STR(run("vinfo E00700000000A4567"), "err parse\r\n");
    CHECK_STR(run("vinfo E0070000A4567800"), "err no-card\r\n");
    V[1].present = 0;
    CHECK_STR(run("vinfo"), "ok uid=E007000000A45678 mfr=ti\r\n");
    V[2].uid[6] = 0x16;   /* another maker: no mfr= */
    hexs(u, (const uint8_t[]){ 0xE0, 0x16, 0x00, 0x00, 0x00, 0xA4, 0x56, 0x78 }, 8);
    snprintf(want, sizeof want, "ok uid=%s\r\n", u);
    CHECK_STR(run("vinfo"), want);
    V[2].sysinfo_err = 0x01;
    CHECK_STR(run("vinfo"), "err status code=01\r\n");
    V[2].present = 0;
    CHECK_STR(run("vinfo"), "err no-card\r\n");

    /* vblk: golden, refused block line, lost answer then the retry, lost twice, garbled twice */
    fresh();
    vtag(0, UID0);
    CHECK(parse("vblk 3,9,1") == READER_PARSE_JOB);
    step1();
    CHECK_STR(out_str(), "003 03040506\r\n");
    CHECK(!J.done && J.step == 1 && J.lines == 1 && J.len == 4 && J.bsize == 4);
    step1();
    CHECK_STR(out_str(), "009 -- code=10\r\n");
    CHECK(!J.done && J.lines == 1);
    step1();
    uint16_t crc = ref_crc(0xFFFF, (const uint8_t[]){ 3, 4, 5, 6 }, 4);
    crc = ref_crc(crc, (const uint8_t[]){ 1, 2, 3, 4 }, 4);
    snprintf(want, sizeof want, "001 01020304\r\nok blocks=2 len=8 crc=%04X\r\n", crc);
    CHECK_STR(out_str(), want);
    CHECK(J.done);
    V[0].lose_blk = 2;
    V[0].lose_n = 1;
    V[0].reads = 0;
    crc = ref_crc(0xFFFF, (const uint8_t[]){ 2, 3, 4, 5 }, 4);
    snprintf(want, sizeof want, "002 02030405\r\nok blocks=1 len=4 crc=%04X\r\n", crc);
    CHECK_STR(run("vblk E004015012345678 2"), want);
    CHECK(V[0].reads == 2);
    V[0].lose_n = 2;
    V[0].reads = 0;
    (void)run("vblk 0,2,1");
    crc = ref_crc(0xFFFF, (const uint8_t[]){ 0, 1, 2, 3 }, 4);
    snprintf(want, sizeof want, "000 00010203\r\nerr no-card blk=002 blocks=1 len=4 crc=%04X\r\n", crc);
    CHECK_STR(OUT, want);
    CHECK(V[0].reads == 3);
    V[0].garble_blk = 0;
    V[0].garble_n = 2;
    CHECK_STR(run("vblk 0"), "err rf blk=000\r\n");
    V[0].garble_n = 1;
    CHECK(strncmp(run("vblk 0"), "000 00010203\r\nok blocks=1", 25) == 0);
    /* a block of another size than the first: rf */
    vtag(1, UID1);
    V[1].bsize = 8;
    V[0].present = 0;
    CHECK(strncmp(run("vblk 1"), "001 4142434445464748\r\nok blocks=1 len=8", 39) == 0);
    /* errors finding the tag */
    vtag(0, UID0);
    CHECK_STR(run("vblk 1"), "err collision\r\n");
    V[0].present = V[1].present = 0;
    CHECK_STR(run("vblk 1"), "err no-card\r\n");
    /* lost mid-vblk */
    vtag(0, UID0);
    CHECK(parse("vblk 1,2") == READER_PARSE_JOB);
    step1();
    reader_cmd_lost(&S);
    step1();
    crc = ref_crc(0xFFFF, (const uint8_t[]){ 1, 2, 3, 4 }, 4);
    snprintf(want, sizeof want, "err reader-closed blk=002 blocks=1 len=4 crc=%04X\r\n", crc);
    CHECK_STR(out_str(), want);
    CHECK(J.done && !J.sess_open);

    /* vdump with system information: count and size from it, a refused block is a line */
    fresh();
    vtag(0, UID0);
    V[0].nblocks = 4;
    V[0].refuse_blk = 2;
    int steps = 0;
    const char *o = run_n("vdump", &steps);
    CHECK(steps == 4);
    crc = 0xFFFF;
    crc = ref_crc(crc, (const uint8_t[]){ 0, 1, 2, 3 }, 4);
    crc = ref_crc(crc, (const uint8_t[]){ 1, 2, 3, 4 }, 4);
    crc = ref_crc(crc, (const uint8_t[]){ 3, 4, 5, 6 }, 4);
    snprintf(want, sizeof want, "000 00010203\r\n001 01020304\r\n002 -- code=10\r\n003 03040506\r\nok blocks=3 len=12 crc=%04X\r\n",
             crc);
    CHECK_STR(o, want);
    /* without system information: until the first refusal, the size from the first answer */
    V[0].sysinfo_err = 0x01;
    V[0].bsize = 2;
    o = run_n("vdump E004015012345678", &steps);
    CHECK(steps == 3);
    crc = ref_crc(0xFFFF, (const uint8_t[]){ 0, 1 }, 2);
    crc = ref_crc(crc, (const uint8_t[]){ 1, 2 }, 2);
    snprintf(want, sizeof want, "000 0001\r\n001 0102\r\nok blocks=2 len=4 crc=%04X\r\n", crc);
    CHECK_STR(o, want);
    /* system information without the memory field: the same */
    V[0].sysinfo_err = 0;
    V[0].info = 0x01;
    CHECK_STR(run_n("vdump", &steps), want);
    /* 256 blocks of 32 bytes: every step fits, the last status line */
    V[0].info = 0x0F;
    V[0].nblocks = 256;
    V[0].bsize = 32;
    V[0].refuse_blk = -1;
    o = run_n("vdump", &steps);
    CHECK(steps == 256);
    crc = 0xFFFF;
    for (int b = 0; b < 256; b++) {
        uint8_t d[32];
        for (int k = 0; k < 32; k++) d[k] = (uint8_t)(b + k);
        crc = ref_crc(crc, d, 32);
    }
    snprintf(want, sizeof want, "\r\nok blocks=256 len=8192 crc=%04X\r\n", crc);
    CHECK(strcmp(o + strlen(o) - strlen(want), want) == 0);
    CHECK(strstr(o, "\r\n255 FF000102030405060708090A0B0C0D0E0F101112131415161718191A1B1C1D1E\r\n"));
    /* a tag that stops answering mid-dump */
    V[0].nblocks = 8;
    V[0].bsize = 4;
    V[0].lose_blk = 1;
    V[0].lose_n = 2;
    crc = ref_crc(0xFFFF, (const uint8_t[]){ 0, 1, 2, 3 }, 4);
    snprintf(want, sizeof want, "000 00010203\r\nerr no-card blk=001 blocks=1 len=4 crc=%04X\r\n", crc);
    CHECK_STR(run("vdump"), want);
    V[0].lose_blk = 0;
    V[0].lose_n = 2;
    CHECK_STR(run("vdump"), "err no-card blk=000\r\n");
}

/* ---------------------------------------------------------------- abort, beat */

static void test_abort(void)
{
    /* every command: abort at each gate in turn -> RF_RC_ABORTED, out_len 0, no exchange after it */
    static const char *const cmds[] = { "poll", "poll a", "poll b", "poll f", "poll v", "uinfo",
        "fpoll 0003", "fblk 1", "fread 1000 0 6", "fsys", "upage 0",
        "udump 16", "mblk 4 a FFFFFFFFFFFF", "vinv", "vinfo", "vblk 1,2", "vdump" };
    for (size_t c = 0; c < sizeof cmds / sizeof cmds[0]; c++) {
        for (int at = 1; at < 40; at++) {
            fresh();
            felica_three();
            vtag(0, UID0);
            vtag(1, UID1);
            V[0].nblocks = 3;
            if (strstr(cmds[c], "mblk")) mifare_1k();
            else ultralight(16);
            if (strcmp(cmds[c], "vinfo") == 0 || strcmp(cmds[c], "vdump") == 0) V[1].present = 0;
            if (strcmp(cmds[c], "vblk 1,2") == 0) V[1].present = 0;
            CHECK(parse(cmds[c]) == READER_PARSE_JOB);
            W.abort_at = at;
            int32_t rc = RF_RC_OK;
            int guard = 0;
            do {
                rc = reader_cmd_step(&S, &J, &BE, NULL);
                CHECK(++guard < 300);
            } while (rc == RF_RC_OK && !J.done);
            if (rc == RF_RC_OK) break;   /* the command needs fewer gates than at: done */
            CHECK(rc == RF_RC_ABORTED && J.out_len == 0 && J.done && J.sess_open);
            CHECK(W.gates == at);       /* nothing asked after the abort ... */
            CHECK(W.xch == at - 1);     /* ... and no exchange after it (one gate per exchange) */
            CHECK(W.beats == at - 1);
            /* ... nor a field switch (review rf-3: poll / fblk went on to the next technology's field) */
            if (strlen(W.log) != W.log_at_abort) {
                fprintf(stderr, "%s abort at %d: field calls after it: \"%s\"\n", cmds[c], at, W.log + W.log_at_abort);
                exit(1);
            }
            CHECK(at < 39);
        }
    }
}

int main(void)
{
    CHECK(reader_crc16(0xFFFF, (const uint8_t *)"123456789", 9) == 0x29B1);
    CHECK(ref_crc(0xFFFF, (const uint8_t *)"123456789", 9) == 0x29B1);
    CHECK(reader_crc16(0xFFFF, NULL, 0) == 0xFFFF);
    uint8_t rnd[300];
    for (int i = 0; i < 300; i++) rnd[i] = (uint8_t)(i * 37 + 11);
    CHECK(reader_crc16(reader_crc16(0xFFFF, rnd, 100), rnd + 100, 200) == ref_crc(0xFFFF, rnd, 300));
    test_parser();
    test_dac();
    test_ask();
    test_tx();
    test_fscan();
    test_bias();
    test_session();
    test_field_switching();
    test_poll();
    test_poll_one();
    test_felica();
    test_fsys();
    test_uinfo();
    test_auto_dump();
    test_ultralight();
    test_mifare();
    test_v_search();
    test_15693();
    test_abort();
    printf("test_reader_cmd: ok\n");
    return 0;
}
