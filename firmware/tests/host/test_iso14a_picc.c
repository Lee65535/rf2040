// SPDX-License-Identifier: MIT
/* Host unit tests for the ISO/IEC 14443-3 Type A PICC state machine
 * (src/proto/iso14a_picc.c, docs/m2a-design.md §5). PCD frames are built
 * with the iso14a.h framing helpers; every PICC response is checked by
 * un-framing it (iso14a_unframe / iso14a_unframe_split) and against an
 * independent reference framer written here. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "iso14a.h"
#include "iso14a_picc.h"

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; \
    if (g_fail < 40) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

/* ---------------- fast path == generic path, commit after TX ----------------
 * (docs/clk-ratio-design.md §3.2/§3.3) Every iso14a_picc_rx() call in this
 * file goes through picc_rx_checked(): the real call (= prepare +
 * commit(true), whose result the tests check) plus, on a copy of the PICC
 * as it was before (personality ops removed, so its counters see only the
 * real call):
 *   - iso14a_picc_prepare_fast() on the same frame as words, with the bits
 *     past nbits set to 1 (must be ignored). It must handle EVERY frame
 *     whose generic answer is fixed-n, with the same framed answer (its
 *     halves == iso14a_manchester_halves of the generic bits, unused bits 0),
 *     and after commit(true) the same state / from_halt / level as the real
 *     call; commit(false) leaves state / from_halt / level as before. A
 *     frame it does not handle leaves the PICC copy and *resp untouched.
 *   - iso14a_picc_prepare() + commit(false) on a fixed-n answer: the state
 *     is unchanged (a late answer leaves no trace), the answer identical.
 * So the whole corpus below (transition table, cascades, every NVB split,
 * SELECT variants, HLTA/WUPA, personality, errors, fuzz, on_raw) is also
 * the fast path's equivalence corpus. */
static uint32_t g_fast_hits, g_fixed_answers, g_fast_misses_checked;

static void picc_state_eq(const iso14a_picc_t *a, const iso14a_picc_t *b, int *bad)
{
    if (a->state != b->state || a->from_halt != b->from_halt || a->level != b->level) (*bad)++;
}

static void picc_rx_checked(iso14a_picc_t *p, const uint8_t *bits, uint32_t nbits,
                            rf_status_t st, iso14a_picc_resp_t *resp)
{
    const bool chk = p && resp && bits && nbits <= ISO14A_MAX_FRAME_BITS;
    iso14a_picc_t p0;
    if (chk) p0 = *p;
    iso14a_picc_rx(p, bits, nbits, st, resp);
    if (!chk) return;
    int bad = 0;
    if (resp->halves != NULL) bad++;                    /* generic: bits only */

    /* generic prepare + commit(false): no state change for an answer */
    if (resp->nbits && resp->fixed_n) {
        iso14a_picc_t pg = p0;
        pg.cfg.ops = NULL;
        iso14a_picc_resp_t rg;
        iso14a_picc_prepare(&pg, bits, nbits, st, &rg);
        iso14a_picc_commit(&pg, false);
        picc_state_eq(&pg, &p0, &bad);
        if (rg.nbits != resp->nbits || memcmp(rg.bits, resp->bits, (rg.nbits + 7u) / 8u) != 0 ||
            pg.pend != ISO14A_PICC_PEND_NONE) bad++;
    }
    if (st == RF_OK) {
        static uint32_t w[(ISO14A_MAX_FRAME_BITS + 31u) / 32u + 2u];
        for (uint32_t i = 0; i < sizeof w / sizeof w[0]; i++) w[i] = 0xFFFFFFFFu;
        for (uint32_t i = 0; i < nbits; i++)
            if (!((bits[i >> 3] >> (i & 7u)) & 1u)) w[i >> 5] &= ~(1u << (i & 31u));
        iso14a_picc_t pf = p0;
        pf.cfg.ops = NULL;
        iso14a_picc_resp_t rf;
        memset(&rf, 0xEE, sizeof rf);
        const bool hit = iso14a_picc_prepare_fast(&pf, w, nbits, &rf);
        const bool fixed = resp->nbits != 0u && resp->fixed_n;
        g_fixed_answers += fixed;
        if (fixed != hit) bad += 10;                    /* exactly the fixed-n answers */
        if (hit && fixed) {
            g_fast_hits++;
            uint32_t hw[4] = {0, 0, 0, 0};
            const uint32_t nh = iso14a_manchester_halves(resp->bits, resp->nbits, hw, 4);
            if (rf.nbits != resp->nbits || !rf.fixed_n || rf.fdt_n != resp->fdt_n ||
                rf.halves == NULL || rf.nhalves != nh || nh == 0u) bad += 100;
            for (uint32_t i = 0; rf.halves && nh && i < (nh + 31u) / 32u; i++)
                if (rf.halves[i] != hw[i]) bad += 100;  /* incl. unused tail bits = 0 */
            iso14a_picc_t pn = pf;
            iso14a_picc_commit(&pf, true);
            picc_state_eq(&pf, p, &bad);
            iso14a_picc_commit(&pn, false);
            picc_state_eq(&pn, &p0, &bad);
            if (pf.pend != ISO14A_PICC_PEND_NONE || pn.pend != ISO14A_PICC_PEND_NONE) bad++;
        } else if (!hit) {
            g_fast_misses_checked++;
            iso14a_picc_resp_t e;
            memset(&e, 0xEE, sizeof e);
            picc_state_eq(&pf, &p0, &bad);
            if (pf.pend != p0.pend || pf.pend_fh != p0.pend_fh ||
                memcmp(pf.fx_bit_h, p0.fx_bit_h, sizeof pf.fx_bit_h) != 0 ||
                memcmp(&rf, &e, sizeof rf) != 0) bad += 1000;
        }
    }
    g_checks++;
    if (bad) {
        g_fail++;
        if (g_fail < 40)
            printf("FAIL fast/commit check (bad %d): state %d level %u nbits %u resp %u fixed %d\n", bad,
                   (int)p0.state, p0.level, nbits, resp->nbits, resp->fixed_n);
    }
}
#define iso14a_picc_rx picc_rx_checked

/* ---------------- deterministic RNG ---------------- */
static uint32_t g_rng = 0x1234567u;
static uint32_t rnd(void)
{
    g_rng ^= g_rng << 13;
    g_rng ^= g_rng >> 17;
    g_rng ^= g_rng << 5;
    return g_rng;
}

/* ---------------- mock personality ---------------- */
typedef struct {
    int frames, selects, deselects;
    uint8_t rx[80];
    size_t rx_len;
    bool parity_ok;
    size_t tx_max;
    uint8_t reply[80];
    size_t reply_len;     /* reported r->len */
    bool reply_crc, reply_nibble;
    uint8_t reply_next;
} mock_t;

static void mock_on_frame(void *ctx, const uint8_t *rx, size_t len, bool parity_ok,
                          uint8_t *tx, size_t tx_max, iso14a_pers_reply_t *r)
{
    mock_t *m = ctx;
    m->frames++;
    /* contract: *r is zeroed (silent, STAY) before the call */
    if (r->len != 0 || r->crc || r->nibble || r->next != ISO14A_PERS_STAY)
        m->frames += 1000;
    m->rx_len = len;
    for (size_t i = 0; i < len && i < sizeof m->rx; i++)
        m->rx[i] = rx[i];
    m->parity_ok = parity_ok;
    m->tx_max = tx_max;
    size_t w = m->reply_len < ISO14A_MAX_FRAME_BYTES ? m->reply_len : ISO14A_MAX_FRAME_BYTES;
    if (m->reply_nibble && w == 0)
        w = 1;
    for (size_t i = 0; i < w; i++)
        tx[i] = m->reply[i];
    r->len = m->reply_len;
    r->crc = m->reply_crc;
    r->nibble = m->reply_nibble;
    r->next = m->reply_next;
}
static void mock_on_select(void *ctx) { ((mock_t *)ctx)->selects++; }
static void mock_on_deselect(void *ctx) { ((mock_t *)ctx)->deselects++; }

static const iso14a_pers_ops_t g_ops = {
    .on_frame = mock_on_frame, .on_select = mock_on_select, .on_deselect = mock_on_deselect
};

/* ---------------- frame helpers ---------------- */
typedef struct {
    uint8_t bits[(ISO14A_MAX_FRAME_BITS + 64u) / 8u + 8u];
    uint32_t nbits;
} pcd_frame_t;

static void mk_short(pcd_frame_t *f, uint8_t cmd)
{
    memset(f, 0, sizeof *f);
    f->bits[0] = cmd & 0x7F;
    f->nbits = 7;
}

/* data bits [0, ndata) with parity after each complete byte (PCD framing,
 * also for bit-oriented anticollision frames) */
static void mk_bits(pcd_frame_t *f, const uint8_t *data, size_t ndata)
{
    memset(f, 0, sizeof *f);
    size_t n = iso14a_frame_bits(data, ndata, true, f->bits, sizeof f->bits * 8);
    if (ndata && !n) {
        printf("mk_bits: framing failed\n");
        exit(2);
    }
    f->nbits = (uint32_t)n;
}

static void mk_bytes(pcd_frame_t *f, const uint8_t *data, size_t n, bool crc)
{
    uint8_t buf[100];
    memcpy(buf, data, n);
    if (crc) {
        iso14a_append_crc(buf, n);
        n += 2;
    }
    mk_bits(f, buf, n * 8);
}

static void flip(pcd_frame_t *f, uint32_t i) { f->bits[i >> 3] ^= (uint8_t)(1u << (i & 7)); }

static iso14a_picc_resp_t rx_frame(iso14a_picc_t *p, const pcd_frame_t *f, rf_status_t st)
{
    iso14a_picc_resp_t r;
    memset(&r, 0xA5, sizeof r);
    iso14a_picc_rx(p, f->bits, f->nbits, st, &r);
    return r;
}

static int getb(const uint8_t *b, size_t i) { return (b[i >> 3] >> (i & 7)) & 1; }

/* Independent reference of split framing (ISO/IEC 14443-3 §6.4.4). */
static size_t ref_frame(const uint8_t *data, size_t first, size_t nbits, uint8_t *out)
{
    size_t o = 0;
    memset(out, 0, 80);
    for (size_t b = first; b < nbits; b++) {
        if (getb(data, b)) out[o >> 3] |= (uint8_t)(1u << (o & 7));
        o++;
        if ((b & 7) == 7) {
            int ones = 0;
            for (int k = 0; k < 8; k++) ones += (data[b >> 3] >> k) & 1;
            if (!(ones & 1)) out[o >> 3] |= (uint8_t)(1u << (o & 7));
            o++;
        }
    }
    return o;
}

static bool same_bits(const uint8_t *a, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++)
        if (getb(a, i) != getb(b, i)) return false;
    return true;
}

/* Un-frame a whole-byte PICC response; returns byte count, -1 on error. */
static int unframe_resp(const iso14a_picc_resp_t *r, uint8_t *out, size_t max)
{
    size_t nb = 0, extra = 0;
    rf_status_t s = iso14a_unframe(r->bits, r->nbits, out, max, &nb, &extra);
    if (s != RF_OK || extra != 0) return -1;
    return (int)nb;
}

/* ATQA check */
static bool is_atqa(const iso14a_picc_resp_t *r, const uint8_t atqa[2])
{
    uint8_t b[8];
    return r->nbits == 18 && r->fixed_n && r->fdt_n == 9 &&
           unframe_resp(r, b, sizeof b) == 2 && b[0] == atqa[0] && b[1] == atqa[1];
}

/* SAK check */
static bool is_sak(const iso14a_picc_resp_t *r, uint8_t sak)
{
    uint8_t b[8];
    return r->nbits == 27 && r->fixed_n && r->fdt_n == 9 &&
           unframe_resp(r, b, sizeof b) == 3 && b[0] == sak && iso14a_check_crc(b, 3);
}

/* Anticollision answer for `known` bits already sent: rest of cl. */
static bool is_cl_rest(const iso14a_picc_resp_t *r, const uint8_t cl[5], size_t known)
{
    uint8_t ref[80];
    size_t n = ref_frame(cl, known, 40, ref);
    if (!r->fixed_n || r->fdt_n != 9 || r->nbits != n || !same_bits(r->bits, ref, n))
        return false;
    /* un-frame on top of the PCD's known part */
    uint8_t d[8] = {0};
    for (size_t i = 0; i < known; i++)
        if (getb(cl, i)) d[i >> 3] |= (uint8_t)(1u << (i & 7));
    size_t nd = 0, bad = 999;
    rf_status_t s = iso14a_unframe_split(r->bits, r->nbits, known, d, sizeof d, &nd, &bad);
    return s == RF_OK && nd == 40 && memcmp(d, cl, 5) == 0;
}

static void cl_of(const uint8_t *uid, uint8_t uid_len, int level, uint8_t cl[5])
{
    int levels = uid_len == 4 ? 1 : uid_len == 7 ? 2 : 3;
    if (level < levels) {
        cl[0] = 0x88;
        memcpy(cl + 1, uid + 3 * (level - 1), 3);
    } else {
        memcpy(cl, uid + 3 * (level - 1), 4);
    }
    cl[4] = cl[0] ^ cl[1] ^ cl[2] ^ cl[3];
}

static uint8_t sel_code(int level) { return (uint8_t)(0x93 + 2 * (level - 1)); }

static void mk_anticoll(pcd_frame_t *f, int level, const uint8_t cl[5], size_t known)
{
    uint8_t d[8] = {0};
    d[0] = sel_code(level);
    d[1] = (uint8_t)(0x20 + 16 * (known >> 3) + (known & 7));
    for (size_t i = 0; i < known; i++)
        if (getb(cl, i)) d[2 + (i >> 3)] |= (uint8_t)(1u << (i & 7));
    mk_bits(f, d, 16 + known);
}

static void mk_select(pcd_frame_t *f, int level, const uint8_t cl[5])
{
    uint8_t d[7] = { sel_code(level), 0x70, cl[0], cl[1], cl[2], cl[3], cl[4] };
    mk_bytes(f, d, 7, true);
}

/* ---------------- fixtures ---------------- */
static const uint8_t UID4[4]   = { 0x12, 0x34, 0x56, 0x78 };
static const uint8_t UID7[7]   = { 0x04, 0xA1, 0xB2, 0xC3, 0xD4, 0xE5, 0xF6 };
static const uint8_t UID10[10] = { 0x04, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99 };
static const uint8_t ATQA[2]   = { 0x44, 0x00 };

static void mk_cfg(iso14a_picc_cfg_t *c, const uint8_t *uid, uint8_t len, uint8_t sak, mock_t *m)
{
    memset(c, 0, sizeof *c);
    memcpy(c->uid, uid, len);
    c->uid_len = len;
    c->atqa[0] = ATQA[0];
    c->atqa[1] = ATQA[1];
    c->sak = sak;
    c->ops = m ? &g_ops : NULL;
    c->ctx = m;
}

/* Run REQA/WUPA + full cascade; returns true when ACTIVE. */
static bool activate(iso14a_picc_t *p, bool wupa)
{
    pcd_frame_t f;
    iso14a_picc_resp_t r;
    mk_short(&f, wupa ? 0x52 : 0x26);
    r = rx_frame(p, &f, RF_OK);
    if (!is_atqa(&r, p->cfg.atqa)) return false;
    int levels = p->cfg.uid_len == 4 ? 1 : p->cfg.uid_len == 7 ? 2 : 3;
    for (int lv = 1; lv <= levels; lv++) {
        uint8_t cl[5];
        cl_of(p->cfg.uid, p->cfg.uid_len, lv, cl);
        mk_anticoll(&f, lv, cl, 0);
        r = rx_frame(p, &f, RF_OK);
        if (!is_cl_rest(&r, cl, 0)) return false;
        mk_select(&f, lv, cl);
        r = rx_frame(p, &f, RF_OK);
        uint8_t sak = lv < levels ? 0x04 : (uint8_t)(p->cfg.sak & ~0x04);
        if (!is_sak(&r, sak)) return false;
        if (lv < levels && (p->state != ISO14A_PICC_READY || p->level != lv + 1)) return false;
    }
    return p->state == ISO14A_PICC_ACTIVE;
}

/* ---------------- tests ---------------- */

static void test_init(void)
{
    iso14a_picc_t p;
    iso14a_picc_cfg_t c;
    mock_t m;
    memset(&m, 0, sizeof m);

    mk_cfg(&c, UID4, 4, 0x00, &m);
    CHECK(!iso14a_picc_init(NULL, &c));
    CHECK(!iso14a_picc_init(&p, NULL));
    for (int len = 0; len < 256; len++) {
        c.uid_len = (uint8_t)len;
        bool ok = iso14a_picc_init(&p, &c);
        CHECK(ok == (len == 4 || len == 7 || len == 10));
    }
    /* CT at the start of the final level */
    uint8_t u[10];
    memcpy(u, UID4, 4); u[0] = 0x88;
    mk_cfg(&c, u, 4, 0, &m);  CHECK(!iso14a_picc_init(&p, &c));
    memcpy(u, UID7, 7); u[3] = 0x88;
    mk_cfg(&c, u, 7, 0, &m);  CHECK(!iso14a_picc_init(&p, &c));
    memcpy(u, UID7, 7); u[0] = 0x88;   /* follows CT at level 1: allowed */
    mk_cfg(&c, u, 7, 0, &m);  CHECK(iso14a_picc_init(&p, &c));
    memcpy(u, UID10, 10); u[6] = 0x88;
    mk_cfg(&c, u, 10, 0, &m); CHECK(!iso14a_picc_init(&p, &c));
    memcpy(u, UID10, 10); u[3] = 0x88; /* follows CT at level 2: allowed */
    mk_cfg(&c, u, 10, 0, &m); CHECK(iso14a_picc_init(&p, &c));
    /* but then the PICC still activates and answers u[3] = 88 at level 2 */
    CHECK(activate(&p, false));

    /* precomputed cl */
    static const struct { const uint8_t *uid; uint8_t len; uint8_t levels; } cs[] = {
        { UID4, 4, 1 }, { UID7, 7, 2 }, { UID10, 10, 3 } };
    for (unsigned i = 0; i < 3; i++) {
        mk_cfg(&c, cs[i].uid, cs[i].len, 0x20, NULL);
        memset(&p, 0x5A, sizeof p);
        CHECK(iso14a_picc_init(&p, &c));
        CHECK(p.state == ISO14A_PICC_IDLE && !p.from_halt && p.level == 1 && p.levels == cs[i].levels);
        CHECK(memcmp(p.cfg.uid, cs[i].uid, cs[i].len) == 0 && p.cfg.ops == NULL);
        for (int lv = 1; lv <= cs[i].levels; lv++) {
            uint8_t cl[5];
            cl_of(cs[i].uid, cs[i].len, lv, cl);
            CHECK(memcmp(p.cl[lv - 1], cl, 5) == 0);
        }
    }
    /* explicit cascade bytes from the task statement */
    mk_cfg(&c, UID10, 10, 0, NULL);
    CHECK(iso14a_picc_init(&p, &c));
    static const uint8_t e10[3][5] = {
        { 0x88, 0x04, 0x11, 0x22, 0x88 ^ 0x04 ^ 0x11 ^ 0x22 },
        { 0x88, 0x33, 0x44, 0x55, 0x88 ^ 0x33 ^ 0x44 ^ 0x55 },
        { 0x66, 0x77, 0x88, 0x99, 0x66 ^ 0x77 ^ 0x88 ^ 0x99 } };
    CHECK(memcmp(p.cl, e10, 15) == 0);
}

/* State x frame transition table (4-byte UID). */
enum { S_IDLE, S_READY, S_ACTIVE, S_HALT, S_READYH, S_ACTIVEH, S_N };
enum { A_NONE, A_ATQA, A_CL, A_SAK, A_PERS };
enum {
    F_REQA, F_WUPA, F_SHORT, F_HLTA, F_HLTA_BADCRC, F_HLTA_NOCRC, F_HLTA_PAR,
    F_AC20, F_AC_MISMATCH, F_SELECT, F_SELECT_WRONG, F_SELECT_BADCRC,
    F_SEL95, F_APP, F_PARTIAL, F_PARERR, F_ERR, F_EMPTY, F_TOOLONG, F_N
};
static const char *const fname[F_N] = {
    "REQA", "WUPA", "SHORT", "HLTA", "HLTA_BADCRC", "HLTA_NOCRC", "HLTA_PAR",
    "AC20", "AC_MISMATCH", "SELECT", "SELECT_WRONG", "SELECT_BADCRC",
    "SEL95", "APP", "PARTIAL", "PARERR", "ERR", "EMPTY", "TOOLONG" };

static void build_frame(int fr, pcd_frame_t *f, rf_status_t *st, const uint8_t cl[5])
{
    *st = RF_OK;
    uint8_t d[80];
    switch (fr) {
    case F_REQA: mk_short(f, 0x26); break;
    case F_WUPA: mk_short(f, 0x52); break;
    case F_SHORT: mk_short(f, 0x35); break;
    case F_HLTA: d[0] = 0x50; d[1] = 0; mk_bytes(f, d, 2, true); break;
    case F_HLTA_BADCRC: d[0] = 0x50; d[1] = 0; iso14a_append_crc(d, 2); d[3] ^= 1; mk_bytes(f, d, 4, false); break;
    case F_HLTA_NOCRC: d[0] = 0x50; d[1] = 0; mk_bytes(f, d, 2, false); break;
    case F_HLTA_PAR: d[0] = 0x50; d[1] = 0; mk_bytes(f, d, 2, true); flip(f, 8); break;
    case F_AC20: mk_anticoll(f, 1, cl, 0); break;
    case F_AC_MISMATCH: { uint8_t x[5]; memcpy(x, cl, 5); x[1] ^= 0x10; mk_anticoll(f, 1, x, 16); } break;
    case F_SELECT: mk_select(f, 1, cl); break;
    case F_SELECT_WRONG: { uint8_t x[5]; memcpy(x, cl, 5); x[2] ^= 1; x[4] ^= 1; mk_select(f, 1, x); } break;
    case F_SELECT_BADCRC: mk_select(f, 1, cl); flip(f, 9 * 7); break;
    case F_SEL95: mk_anticoll(f, 2, cl, 0); break;
    case F_APP: d[0] = 0x30; d[1] = 0x04; mk_bytes(f, d, 2, true); break;
    case F_PARTIAL: d[0] = 0x30; d[1] = 0x05; mk_bits(f, d, 12); break;
    case F_PARERR: mk_anticoll(f, 1, cl, 0); flip(f, 17); break;   /* NVB parity */
    case F_ERR: mk_short(f, 0x26); *st = RF_FRAMEERR; break;
    case F_EMPTY: memset(f, 0, sizeof *f); break;
    case F_TOOLONG:
        for (int i = 0; i < 67; i++) d[i] = (uint8_t)i;
        mk_bytes(f, d, 67, false); break;   /* 603 bits > ISO14A_MAX_FRAME_BITS */
    }
}

static void setup_state(iso14a_picc_t *p, mock_t *m, int s)
{
    iso14a_picc_cfg_t c;
    memset(m, 0, sizeof *m);
    m->reply[0] = 0xAB;
    m->reply_len = 1;
    m->reply_crc = true;
    mk_cfg(&c, UID4, 4, 0x08, m);
    if (!iso14a_picc_init(p, &c)) { printf("init failed\n"); exit(2); }
    pcd_frame_t f;
    iso14a_picc_resp_t r;
    uint8_t cl[5];
    cl_of(UID4, 4, 1, cl);
    if (s == S_IDLE) return;
    if (s == S_READY) { mk_short(&f, 0x26); r = rx_frame(p, &f, RF_OK); CHECK(is_atqa(&r, ATQA)); return; }
    CHECK(activate(p, false));
    if (s == S_ACTIVE) return;
    uint8_t h[2] = { 0x50, 0x00 };
    mk_bytes(&f, h, 2, true);
    r = rx_frame(p, &f, RF_OK);
    CHECK(r.nbits == 0 && p->state == ISO14A_PICC_HALT);
    if (s == S_HALT) return;
    mk_short(&f, 0x52);
    r = rx_frame(p, &f, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p->state == ISO14A_PICC_READY && p->from_halt);
    if (s == S_READYH) return;
    mk_anticoll(&f, 1, cl, 0);
    r = rx_frame(p, &f, RF_OK);
    CHECK(is_cl_rest(&r, cl, 0));
    mk_select(&f, 1, cl);
    r = rx_frame(p, &f, RF_OK);
    CHECK(is_sak(&r, 0x08) && p->state == ISO14A_PICC_ACTIVE && p->from_halt);
}

static void test_transition_table(void)
{
    /* expected {next state, answer} per [state][frame] */
    typedef struct { int s, a; } e_t;
    static const char *const sname[S_N] = { "IDLE", "READY", "ACTIVE", "HALT", "READY*", "ACTIVE*" };
    e_t E[S_N][F_N];
    for (int fr = 0; fr < F_N; fr++) {
        E[S_IDLE][fr]  = (e_t){ S_IDLE, A_NONE };
        E[S_HALT][fr]  = (e_t){ S_HALT, A_NONE };
        E[S_READY][fr] = (e_t){ S_IDLE, A_NONE };
        E[S_READYH][fr] = (e_t){ S_HALT, A_NONE };
        /* ACTIVE: whole-byte frames go to the personality, others fall back */
        E[S_ACTIVE][fr] = (e_t){ S_ACTIVE, A_PERS };
        E[S_ACTIVEH][fr] = (e_t){ S_ACTIVEH, A_PERS };
    }
    E[S_IDLE][F_REQA] = E[S_IDLE][F_WUPA] = (e_t){ S_READY, A_ATQA };
    E[S_HALT][F_WUPA] = (e_t){ S_READYH, A_ATQA };
    E[S_READY][F_WUPA] = E[S_ACTIVE][F_WUPA] = (e_t){ S_READY, A_ATQA };
    E[S_READYH][F_WUPA] = E[S_ACTIVEH][F_WUPA] = (e_t){ S_READYH, A_ATQA };
    E[S_READY][F_AC20] = (e_t){ S_READY, A_CL };
    E[S_READYH][F_AC20] = (e_t){ S_READYH, A_CL };
    E[S_READY][F_AC_MISMATCH] = (e_t){ S_READY, A_NONE };
    E[S_READYH][F_AC_MISMATCH] = (e_t){ S_READYH, A_NONE };
    E[S_READY][F_SELECT] = (e_t){ S_ACTIVE, A_SAK };
    E[S_READYH][F_SELECT] = (e_t){ S_ACTIVEH, A_SAK };
    const int act_fb[] = { F_REQA, F_SHORT, F_PARTIAL, F_ERR, F_EMPTY, F_TOOLONG };
    for (unsigned i = 0; i < sizeof act_fb / sizeof act_fb[0]; i++) {
        E[S_ACTIVE][act_fb[i]] = (e_t){ S_IDLE, A_NONE };
        E[S_ACTIVEH][act_fb[i]] = (e_t){ S_HALT, A_NONE };
    }
    E[S_ACTIVE][F_HLTA] = E[S_ACTIVEH][F_HLTA] = (e_t){ S_HALT, A_NONE };

    uint8_t cl[5];
    cl_of(UID4, 4, 1, cl);
    for (int s = 0; s < S_N; s++) {
        for (int fr = 0; fr < F_N; fr++) {
            iso14a_picc_t p;
            mock_t m;
            setup_state(&p, &m, s);
            int sel0 = m.selects, des0 = m.deselects, frm0 = m.frames;
            pcd_frame_t f;
            rf_status_t st;
            build_frame(fr, &f, &st, cl);
            iso14a_picc_resp_t r = rx_frame(&p, &f, st);

            int got_s;
            switch (p.state) {
            case ISO14A_PICC_IDLE: got_s = S_IDLE; break;
            case ISO14A_PICC_HALT: got_s = S_HALT; break;
            case ISO14A_PICC_READY: got_s = p.from_halt ? S_READYH : S_READY; break;
            default: got_s = p.from_halt ? S_ACTIVEH : S_ACTIVE; break;
            }
            bool ans_ok;
            switch (E[s][fr].a) {
            case A_NONE: ans_ok = r.nbits == 0 && m.frames == frm0; break;
            case A_ATQA: ans_ok = is_atqa(&r, ATQA); break;
            case A_CL: ans_ok = is_cl_rest(&r, cl, 0); break;
            case A_SAK: ans_ok = is_sak(&r, 0x08); break;
            default: {
                uint8_t b[8];
                ans_ok = m.frames == frm0 + 1 && r.fdt_n == 9 && !r.fixed_n &&
                         unframe_resp(&r, b, sizeof b) == 3 && b[0] == 0xAB &&
                         iso14a_check_crc(b, 3);
            } }
            bool was_active = s == S_ACTIVE || s == S_ACTIVEH;
            bool is_active = got_s == S_ACTIVE || got_s == S_ACTIVEH;
            int exp_des = des0 + (was_active && !is_active ? 1 : 0);
            int exp_sel = sel0 + (!was_active && is_active ? 1 : 0);
            bool ok = got_s == E[s][fr].s && ans_ok && m.deselects == exp_des && m.selects == exp_sel;
            if (r.nbits == 0)
                ok = ok && r.fdt_n == 9;   /* resp initialised even when silent */
            if (!ok)
                printf("  table: state %s frame %s -> state %s (exp %s), ans %d (exp kind %d), sel %d des %d\n",
                       sname[s], fname[fr], sname[got_s], sname[E[s][fr].s], ans_ok, E[s][fr].a,
                       m.selects - sel0, m.deselects - des0);
            CHECK(ok);
            if (E[s][fr].a == A_PERS && ok) {
                /* rx handed over unchanged incl. CRC; parity flag */
                pcd_frame_t f2 = f;
                uint8_t b[80];
                size_t nb = 0, ex = 0;
                rf_status_t us = iso14a_unframe(f2.bits, f2.nbits, b, sizeof b, &nb, &ex);
                CHECK(m.rx_len == nb && memcmp(m.rx, b, nb) == 0);
                CHECK(m.parity_ok == (us == RF_OK));
                CHECK(m.tx_max == ISO14A_MAX_FRAME_BYTES - 2);
            }
        }
    }
}

static void test_cascades(void)
{
    static const struct { const uint8_t *uid; uint8_t len; } cs[] = {
        { UID4, 4 }, { UID7, 7 }, { UID10, 10 } };
    for (unsigned i = 0; i < 3; i++) {
        for (int wupa = 0; wupa < 2; wupa++) {
            iso14a_picc_t p;
            iso14a_picc_cfg_t c;
            mock_t m;
            memset(&m, 0, sizeof m);
            mk_cfg(&c, cs[i].uid, cs[i].len, 0x24, &m);   /* cascade bit in cfg: cleared */
            CHECK(iso14a_picc_init(&p, &c));
            CHECK(activate(&p, wupa));
            CHECK(m.selects == 1 && m.deselects == 0 && m.frames == 0);
        }
    }

    /* Wrong SEL code at each level of a 10-byte UID -> IDLE */
    for (int lv = 1; lv <= 3; lv++) {
        for (int code = 0; code < 256; code++) {
            iso14a_picc_t p;
            iso14a_picc_cfg_t c;
            mk_cfg(&c, UID10, 10, 0, NULL);
            CHECK(iso14a_picc_init(&p, &c));
            pcd_frame_t f;
            iso14a_picc_resp_t r;
            mk_short(&f, 0x26);
            r = rx_frame(&p, &f, RF_OK);
            for (int k = 1; k < lv; k++) {
                uint8_t cl[5];
                cl_of(UID10, 10, k, cl);
                mk_select(&f, k, cl);
                r = rx_frame(&p, &f, RF_OK);
                CHECK(is_sak(&r, 0x04));
            }
            CHECK(p.level == lv);
            uint8_t cl[5];
            cl_of(UID10, 10, lv, cl);
            uint8_t d[2] = { (uint8_t)code, 0x20 };
            mk_bytes(&f, d, 2, false);
            r = rx_frame(&p, &f, RF_OK);
            if (code == sel_code(lv)) {
                CHECK(is_cl_rest(&r, cl, 0) && p.state == ISO14A_PICC_READY && p.level == lv);
            } else {
                CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
            }
        }
    }

    /* randomized UIDs, fixed seed */
    g_rng = 0xC0FFEEu;
    int activated = 0, rejected = 0;
    for (int it = 0; it < 3000; it++) {
        uint8_t lens[3] = { 4, 7, 10 };
        uint8_t len = lens[rnd() % 3];
        uint8_t uid[10];
        for (int k = 0; k < 10; k++) uid[k] = (uint8_t)rnd();
        if (rnd() % 8 == 0) uid[len - 4] = 0x88;
        iso14a_picc_t p;
        iso14a_picc_cfg_t c;
        mock_t m;
        memset(&m, 0, sizeof m);
        uint8_t sak = (uint8_t)rnd();
        mk_cfg(&c, uid, len, sak, &m);
        bool ok = iso14a_picc_init(&p, &c);
        CHECK(ok == (uid[len - 4] != 0x88));
        if (!ok) { rejected++; continue; }
        CHECK(activate(&p, rnd() & 1));
        CHECK(m.selects == 1);
        activated++;
    }
    CHECK(activated > 2000 && rejected > 100);
}

/* Every NVB split 0x20..0x67 at every level, matching and non-matching. */
static void test_nvb_splits(void)
{
    g_rng = 0xBADC0DEu;
    for (int rep = 0; rep < 6; rep++) {
        uint8_t uid[10];
        if (rep == 0) memcpy(uid, UID10, 10);
        else for (int k = 0; k < 10; k++) uid[k] = (uint8_t)rnd();
        if (uid[6] == 0x88) uid[6] = 0x89;
        iso14a_picc_cfg_t c;
        mock_t m;
        memset(&m, 0, sizeof m);
        mk_cfg(&c, uid, 10, 0x00, &m);
        for (int lv = 1; lv <= 3; lv++) {
            uint8_t cl[5];
            cl_of(uid, 10, lv, cl);
            for (size_t known = 0; known < 40; known++) {
                iso14a_picc_t p;
                CHECK(iso14a_picc_init(&p, &c));
                pcd_frame_t f;
                iso14a_picc_resp_t r;
                mk_short(&f, 0x26);
                r = rx_frame(&p, &f, RF_OK);
                for (int k = 1; k < lv; k++) {
                    uint8_t ck[5];
                    cl_of(uid, 10, k, ck);
                    mk_select(&f, k, ck);
                    r = rx_frame(&p, &f, RF_OK);
                }
                CHECK(p.level == lv);
                /* matching */
                mk_anticoll(&f, lv, cl, known);
                uint8_t nvb = (uint8_t)(0x20 + 16 * (known >> 3) + (known & 7));
                CHECK(nvb >= 0x20 && nvb <= 0x67);
                r = rx_frame(&p, &f, RF_OK);
                CHECK(is_cl_rest(&r, cl, known));
                CHECK(r.nbits == (40 - known) + (5 - (known >> 3)));
                CHECK(p.state == ISO14A_PICC_READY && p.level == lv);
                /* non-matching: flip each known bit in turn -> silent, READY */
                for (size_t j = 0; j < known; j++) {
                    uint8_t x[5];
                    memcpy(x, cl, 5);
                    x[j >> 3] ^= (uint8_t)(1u << (j & 7));
                    mk_anticoll(&f, lv, x, known);
                    r = rx_frame(&p, &f, RF_OK);
                    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_READY && p.level == lv);
                }
                /* still answers afterwards; then the select works */
                mk_anticoll(&f, lv, cl, known);
                r = rx_frame(&p, &f, RF_OK);
                CHECK(is_cl_rest(&r, cl, known));
                mk_select(&f, lv, cl);
                r = rx_frame(&p, &f, RF_OK);
                CHECK(is_sak(&r, lv < 3 ? 0x04 : 0x00));
                /* length inconsistent with NVB (one bit more / less) -> IDLE */
                for (int dlt = -1; dlt <= 1; dlt += 2) {
                    if (known == 0 && dlt < 0) continue;
                    CHECK(iso14a_picc_init(&p, &c));
                    mk_short(&f, 0x52);
                    rx_frame(&p, &f, RF_OK);
                    for (int k = 1; k < lv; k++) {
                        uint8_t ck[5];
                        cl_of(uid, 10, k, ck);
                        mk_select(&f, k, ck);
                        rx_frame(&p, &f, RF_OK);
                    }
                    uint8_t d[8] = { sel_code(lv), nvb };
                    memcpy(d + 2, cl, 5);
                    mk_bits(&f, d, (size_t)((long)(16 + known) + dlt));
                    r = rx_frame(&p, &f, RF_OK);
                    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
                }
            }
        }
    }

    /* Every NVB value 0..255 with a frame whose length matches the NVB's
     * byte/bit count where that is representable. */
    uint8_t cl[5];
    cl_of(UID4, 4, 1, cl);
    for (int nvb = 0; nvb < 256; nvb++) {
        iso14a_picc_t p;
        iso14a_picc_cfg_t c;
        mk_cfg(&c, UID4, 4, 0, NULL);
        CHECK(iso14a_picc_init(&p, &c));
        pcd_frame_t f;
        iso14a_picc_resp_t r;
        mk_short(&f, 0x26);
        rx_frame(&p, &f, RF_OK);
        uint8_t d[16] = { 0x93, (uint8_t)nvb };
        memcpy(d + 2, cl, 5);
        iso14a_append_crc(d, 7);
        size_t nb = (size_t)nvb >> 4, rb = (size_t)nvb & 0xF;
        size_t ndata = (nb >= 2 && nb <= 9 && rb <= 7) ? nb * 8 + rb : 16;
        if (nvb == 0x70) ndata = 9 * 8;    /* SELECT incl. CRC */
        else if (nb == 7 && rb == 0) ndata = 7 * 8;
        mk_bits(&f, d, ndata);
        r = rx_frame(&p, &f, RF_OK);
        bool valid_ac = nvb >= 0x20 && nvb <= 0x67 && (nvb & 0x8) == 0;
        if (valid_ac) {
            CHECK(is_cl_rest(&r, cl, (nb - 2) * 8 + rb) && p.state == ISO14A_PICC_READY);
        } else if (nvb == 0x70) {
            CHECK(is_sak(&r, 0) && p.state == ISO14A_PICC_ACTIVE);
        } else {
            if (!(r.nbits == 0 && p.state == ISO14A_PICC_IDLE))
                printf("  nvb %02X: nbits %u state %d\n", nvb, r.nbits, p.state);
            CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
        }
    }
}

/* A trailing group of 8 data bits without parity is never a valid PCD
 * frame (a complete byte always carries parity): NVB x8 (r = 8) or any NVB
 * with such a tail -> malformed -> IDLE. */
static void test_unparitied_tail(void)
{
    uint8_t cl[5];
    cl_of(UID4, 4, 1, cl);
    for (int nb = 2; nb <= 7; nb++) {
        for (int nvb_lo = 0; nvb_lo < 16; nvb_lo++) {
            iso14a_picc_t p;
            iso14a_picc_cfg_t c;
            mk_cfg(&c, UID4, 4, 0, NULL);
            CHECK(iso14a_picc_init(&p, &c));
            pcd_frame_t f;
            mk_short(&f, 0x26);
            rx_frame(&p, &f, RF_OK);
            uint8_t d[8] = { 0x93, (uint8_t)((nb << 4) | nvb_lo) };
            memcpy(d + 2, cl, 5);
            mk_bits(&f, d, (size_t)nb * 8);          /* nb bytes with parity */
            uint32_t o = f.nbits;
            for (int k = 0; k < 8; k++, o++)        /* + 8 raw bits of cl[nb-2] */
                if (nb - 2 < 5 && ((cl[nb - 2] >> k) & 1))
                    f.bits[o >> 3] |= (uint8_t)(1u << (o & 7));
            f.nbits = o;
            iso14a_picc_resp_t r = rx_frame(&p, &f, RF_OK);
            CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
        }
    }
}

static void test_select(void)
{
    iso14a_picc_cfg_t c;
    mock_t m;
    memset(&m, 0, sizeof m);
    mk_cfg(&c, UID7, 7, 0x00, &m);
    uint8_t cl[5];
    cl_of(UID7, 7, 1, cl);
    pcd_frame_t f;
    iso14a_picc_resp_t r;
    iso14a_picc_t p;

    /* each mutation of a level-1 SELECT, from READY and READY* */
    for (int fh = 0; fh < 2; fh++) {
        for (int mut = 0; mut < 16 + 8 + 40 + 6; mut++) {
            CHECK(iso14a_picc_init(&p, &c));
            if (fh) {
                CHECK(activate(&p, false));
                uint8_t h[2] = { 0x50, 0 };
                mk_bytes(&f, h, 2, true);
                rx_frame(&p, &f, RF_OK);
                CHECK(p.state == ISO14A_PICC_HALT);
                mk_short(&f, 0x52);
            } else {
                mk_short(&f, 0x26);
            }
            rx_frame(&p, &f, RF_OK);
            CHECK(p.state == ISO14A_PICC_READY && p.from_halt == (fh != 0));
            uint8_t d[12] = { 0x93, 0x70, cl[0], cl[1], cl[2], cl[3], cl[4] };
            size_t n = 9;
            if (mut < 16) {                     /* bad CRC (each CRC bit) */
                iso14a_append_crc(d, 7);
                d[7 + (mut >> 3)] ^= (uint8_t)(1u << (mut & 7));
            } else if (mut < 24) {              /* bad BCC, valid CRC */
                d[6] ^= (uint8_t)(1u << (mut - 16));
                iso14a_append_crc(d, 7);
            } else if (mut < 64) {              /* wrong UID bit, BCC + CRC valid */
                int b = mut - 24;
                if (b >= 32) b -= 32;           /* 8 extra: same bits again */
                d[2 + (b >> 3)] ^= (uint8_t)(1u << (b & 7));
                d[6] = d[2] ^ d[3] ^ d[4] ^ d[5];
                iso14a_append_crc(d, 7);
            } else if (mut == 64) {             /* no CRC */
                n = 7;
            } else if (mut == 65) {             /* extra byte */
                iso14a_append_crc(d, 7);
                d[9] = 0;
                n = 10;
            } else if (mut == 66) {             /* CRC missing a byte */
                iso14a_append_crc(d, 7);
                n = 8;
            } else if (mut == 67) {             /* wrong SEL */
                d[0] = 0x95;
                iso14a_append_crc(d, 7);
            } else if (mut == 68) {             /* NVB 0x70 + extra bits */
                iso14a_append_crc(d, 7);
                mk_bits(&f, d, 9 * 8 + 3);
                n = 0;
            } else {                            /* parity error */
                iso14a_append_crc(d, 7);
                mk_bits(&f, d, 72);
                flip(&f, 9 * 3 + 8);
                n = 0;
            }
            if (n) mk_bits(&f, d, n * 8);
            r = rx_frame(&p, &f, RF_OK);
            CHECK(r.nbits == 0);
            CHECK(p.state == (fh ? ISO14A_PICC_HALT : ISO14A_PICC_IDLE));
        }
    }

    /* SAK per level: non-final 0x04, final = sak & ~0x04, for every sak */
    for (int sak = 0; sak < 256; sak++) {
        static const struct { const uint8_t *uid; uint8_t len; } cs[] = {
            { UID4, 4 }, { UID7, 7 }, { UID10, 10 } };
        for (unsigned i = 0; i < 3; i++) {
            mk_cfg(&c, cs[i].uid, cs[i].len, (uint8_t)sak, &m);
            memset(&m, 0, sizeof m);
            CHECK(iso14a_picc_init(&p, &c));
            mk_short(&f, 0x26);
            rx_frame(&p, &f, RF_OK);
            int levels = (int)i + 1;
            for (int lv = 1; lv <= levels; lv++) {
                uint8_t ck[5];
                cl_of(cs[i].uid, cs[i].len, lv, ck);
                mk_select(&f, lv, ck);
                r = rx_frame(&p, &f, RF_OK);
                if (lv < levels) {
                    CHECK(is_sak(&r, 0x04) && p.state == ISO14A_PICC_READY && m.selects == 0);
                } else {
                    CHECK(is_sak(&r, (uint8_t)(sak & ~0x04)) && p.state == ISO14A_PICC_ACTIVE);
                    CHECK(m.selects == 1);
                }
            }
            /* a SELECT in ACTIVE goes to the personality */
            mk_select(&f, 1, p.cl[0]);
            r = rx_frame(&p, &f, RF_OK);
            CHECK(m.frames == 1 && p.state == ISO14A_PICC_ACTIVE && r.nbits == 0);
        }
    }

    /* Level-2 SELECT sent at level 1 (skipping) -> IDLE */
    mk_cfg(&c, UID7, 7, 0, &m);
    CHECK(iso14a_picc_init(&p, &c));
    mk_short(&f, 0x26);
    rx_frame(&p, &f, RF_OK);
    uint8_t c2[5];
    cl_of(UID7, 7, 2, c2);
    mk_select(&f, 2, c2);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    /* level-1 SELECT repeated at level 2 -> IDLE */
    CHECK(iso14a_picc_init(&p, &c));
    mk_short(&f, 0x26);
    rx_frame(&p, &f, RF_OK);
    mk_select(&f, 1, cl);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(is_sak(&r, 0x04) && p.level == 2);
    mk_select(&f, 1, cl);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    /* REQA restarts nothing in READY level 2 (error -> IDLE); WUPA -> level 1 */
    CHECK(iso14a_picc_init(&p, &c));
    mk_short(&f, 0x26);
    rx_frame(&p, &f, RF_OK);
    mk_select(&f, 1, cl);
    rx_frame(&p, &f, RF_OK);
    CHECK(p.level == 2);
    mk_short(&f, 0x52);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY && p.level == 1);
}

static void test_hlta_wupa(void)
{
    iso14a_picc_t p;
    iso14a_picc_cfg_t c;
    mock_t m;
    memset(&m, 0, sizeof m);
    mk_cfg(&c, UID7, 7, 0x00, &m);
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    pcd_frame_t f;
    iso14a_picc_resp_t r;
    uint8_t h[2] = { 0x50, 0x00 };
    mk_bytes(&f, h, 2, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_HALT && m.deselects == 1 && m.frames == 0);
    /* REQA ignored in HALT, anything else ignored */
    mk_short(&f, 0x26);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_HALT);
    /* WUPA -> READY*, full activation -> ACTIVE* */
    CHECK(activate(&p, true));
    CHECK(p.from_halt && m.selects == 2);
    /* personality IDLE from ACTIVE* -> HALT */
    m.reply_len = 0;
    m.reply_next = ISO14A_PERS_IDLE;
    uint8_t a[2] = { 0x30, 0x00 };
    mk_bytes(&f, a, 2, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_HALT && m.deselects == 2);
    /* WUPA from IDLE clears from_halt */
    iso14a_picc_reset(&p);
    CHECK(p.state == ISO14A_PICC_IDLE && !p.from_halt && m.deselects == 2);
    CHECK(activate(&p, true));
    CHECK(!p.from_halt);
    /* HLTA in READY: "any other" -> IDLE */
    CHECK(iso14a_picc_init(&p, &c));
    mk_short(&f, 0x26);
    rx_frame(&p, &f, RF_OK);
    mk_bytes(&f, h, 2, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    /* WUPA in READY* keeps from_halt, in ACTIVE* too */
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    mk_bytes(&f, h, 2, true);
    rx_frame(&p, &f, RF_OK);
    mk_short(&f, 0x52);
    rx_frame(&p, &f, RF_OK);
    CHECK(p.state == ISO14A_PICC_READY && p.from_halt);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY && p.from_halt);
    /* HLTA with the CRC but a 3rd byte -> personality */
    CHECK(iso14a_picc_init(&p, &c));
    memset(&m, 0, sizeof m);
    CHECK(activate(&p, false));
    uint8_t h3[3] = { 0x50, 0x00, 0x00 };
    mk_bytes(&f, h3, 3, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.frames == 1 && m.rx_len == 5 && p.state == ISO14A_PICC_ACTIVE);
    uint8_t h1[2] = { 0x50, 0x01 };
    mk_bytes(&f, h1, 2, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.frames == 2 && p.state == ISO14A_PICC_ACTIVE);
}

/* docs/c2-fix-contract.md §1 R2: the reader's threshold search ends with ONE 1-byte standard frame 0x50 with parity
 * and no CRC (a truncated HLTA, 9 framed bits). READY (and READY*) treat it as a transmission error / malformed
 * frame -> IDLE (HALT), silently; IDLE and HALT ignore it; so the activation after the search starts from IDLE.
 * A REQA to a READY card is an error too (-> IDLE, silent): the search's second REQA at a silent step. */
static void test_truncated_hlta(void)
{
    iso14a_picc_t p;
    iso14a_picc_cfg_t c;
    mock_t m;
    memset(&m, 0, sizeof m);
    mk_cfg(&c, UID7, 7, 0x00, &m);
    pcd_frame_t t, q;
    iso14a_picc_resp_t r;
    const uint8_t h = 0x50;
    mk_bytes(&t, &h, 1, false);
    CHECK(t.nbits == 9u);
    mk_short(&q, 0x26);
    /* READY + truncated HLTA -> IDLE, no reply; then REQA is answered */
    CHECK(iso14a_picc_init(&p, &c));
    r = rx_frame(&p, &q, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY);
    r = rx_frame(&p, &t, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    r = rx_frame(&p, &q, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY);
    /* IDLE + truncated HLTA -> IDLE, no reply */
    iso14a_picc_reset(&p);
    r = rx_frame(&p, &t, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    r = rx_frame(&p, &t, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    /* READY + REQA -> IDLE silently; the next REQA is answered (the search's two REQAs at a step) */
    r = rx_frame(&p, &q, RF_OK);
    CHECK(is_atqa(&r, ATQA));
    r = rx_frame(&p, &q, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    r = rx_frame(&p, &q, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY);
    /* READY* (woken from HALT) + truncated HLTA -> HALT; HALT ignores it; WUPA wakes it again */
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    uint8_t hl[2] = { 0x50, 0x00 };
    pcd_frame_t hf;
    mk_bytes(&hf, hl, 2, true);
    (void)rx_frame(&p, &hf, RF_OK);
    CHECK(p.state == ISO14A_PICC_HALT);
    pcd_frame_t w;
    mk_short(&w, 0x52);
    r = rx_frame(&p, &w, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY && p.from_halt);
    r = rx_frame(&p, &t, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_HALT);
    r = rx_frame(&p, &t, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_HALT);
    r = rx_frame(&p, &w, RF_OK);
    CHECK(is_atqa(&r, ATQA) && p.state == ISO14A_PICC_READY);
}

static void test_personality(void)
{
    iso14a_picc_t p;
    iso14a_picc_cfg_t c;
    mock_t m;
    pcd_frame_t f;
    iso14a_picc_resp_t r;
    uint8_t cmd[2] = { 0x30, 0x00 };

    g_rng = 0x5EEDu;
    for (int fh = 0; fh < 2; fh++) {
        for (int it = 0; it < 400; it++) {
            memset(&m, 0, sizeof m);
            mk_cfg(&c, UID7, 7, 0x00, &m);
            CHECK(iso14a_picc_init(&p, &c));
            if (fh) {
                CHECK(activate(&p, false));
                uint8_t h[2] = { 0x50, 0 };
                mk_bytes(&f, h, 2, true);
                rx_frame(&p, &f, RF_OK);
            }
            CHECK(activate(&p, fh != 0));
            int des0 = m.deselects;
            /* random reply */
            int kind = (int)(rnd() % 4);
            size_t len = 0;
            switch (kind) {
            case 0: len = 0; break;
            case 1: len = 1 + rnd() % 16; break;
            case 2: len = 1 + rnd() % 66; break;
            default: len = 60 + rnd() % 10; break;
            }
            for (size_t k = 0; k < sizeof m.reply; k++) m.reply[k] = (uint8_t)rnd();
            m.reply_len = len;
            m.reply_crc = rnd() & 1;
            m.reply_nibble = (rnd() % 5) == 0;
            m.reply_next = (uint8_t)(rnd() % 3);
            size_t rxlen = 1 + rnd() % 66;
            uint8_t d[70];
            for (size_t k = 0; k < rxlen; k++) d[k] = (uint8_t)rnd();
            if (rxlen == 4 && d[0] == 0x50) d[0] = 0x51;
            mk_bytes(&f, d, rxlen, false);
            bool perr = (rnd() % 4) == 0;
            if (perr) flip(&f, 8);
            r = rx_frame(&p, &f, RF_OK);
            CHECK(m.frames == 1 && m.rx_len == rxlen && memcmp(m.rx, d, rxlen) == 0);
            CHECK(m.parity_ok == !perr && m.tx_max == ISO14A_MAX_FRAME_BYTES - 2);
            CHECK(r.fdt_n == 9 && !r.fixed_n);
            size_t total = len + (m.reply_crc ? 2 : 0);
            if (m.reply_nibble) {
                CHECK(r.nbits == 4 && r.bits[0] == (m.reply[0] & 0x0F));
                size_t nb = 9, ex = 0;
                uint8_t b[2];
                CHECK(iso14a_unframe(r.bits, r.nbits, b, 2, &nb, &ex) == RF_OK && nb == 0 && ex == 4 &&
                      b[0] == (m.reply[0] & 0x0F));
            } else if (len == 0 || total > ISO14A_MAX_FRAME_BYTES) {
                CHECK(r.nbits == 0);
            } else {
                uint8_t b[80];
                CHECK(r.nbits == total * 9);
                CHECK(unframe_resp(&r, b, sizeof b) == (int)total);
                CHECK(memcmp(b, m.reply, len) == 0);
                if (m.reply_crc) CHECK(iso14a_check_crc(b, total));
            }
            iso14a_picc_state_t exp = ISO14A_PICC_ACTIVE;
            if (m.reply_next == ISO14A_PERS_IDLE) exp = fh ? ISO14A_PICC_HALT : ISO14A_PICC_IDLE;
            if (m.reply_next == ISO14A_PERS_HALT) exp = ISO14A_PICC_HALT;
            CHECK(p.state == exp);
            CHECK(m.deselects == des0 + (exp != ISO14A_PICC_ACTIVE));
        }
    }

    /* explicit edge cases */
    memset(&m, 0, sizeof m);
    mk_cfg(&c, UID4, 4, 0x00, &m);
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    struct { size_t len; bool crc; size_t exp_bits; } ec[] = {
        { 64, true, 66 * 9 }, { 65, true, 0 }, { 66, false, 66 * 9 }, { 67, false, 0 },
        { 1000, false, 0 }, { (size_t)-1, true, 0 }, { (size_t)-2, false, 0 }, { 1, false, 9 },
    };
    for (unsigned i = 0; i < sizeof ec / sizeof ec[0]; i++) {
        for (int k = 0; k < 80; k++) m.reply[k] = (uint8_t)(k * 7 + 1);
        m.reply_len = ec[i].len;
        m.reply_crc = ec[i].crc;
        m.reply_nibble = false;
        m.reply_next = ISO14A_PERS_STAY;
        mk_bytes(&f, cmd, 2, true);
        r = rx_frame(&p, &f, RF_OK);
        CHECK(r.nbits == ec[i].exp_bits && p.state == ISO14A_PICC_ACTIVE);
        if (r.nbits) {
            uint8_t b[80];
            CHECK(unframe_resp(&r, b, sizeof b) == (int)(r.nbits / 9));
            CHECK(memcmp(b, m.reply, ec[i].len) == 0);
            if (ec[i].crc) CHECK(iso14a_check_crc(b, ec[i].len + 2));
        }
    }
    /* nibble: ACK 0xA with junk high bits; NAK 0x0 */
    m.reply[0] = 0xFA; m.reply_len = 0; m.reply_nibble = true; m.reply_crc = true;
    mk_bytes(&f, cmd, 2, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 4 && r.bits[0] == 0x0A && r.fdt_n == 9 && !r.fixed_n);
    m.reply[0] = 0x00; m.reply_len = 5;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 4 && r.bits[0] == 0x00);
    /* next = HALT */
    m.reply_nibble = false; m.reply_len = 2; m.reply_crc = false; m.reply_next = ISO14A_PERS_HALT;
    int des0 = m.deselects;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 18 && p.state == ISO14A_PICC_HALT && m.deselects == des0 + 1);
    /* unknown next value: treated as STAY */
    CHECK(activate(&p, true));
    m.reply_next = 7;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 18 && p.state == ISO14A_PICC_ACTIVE);
    /* maximum PCD frame: 66 bytes passed through; 67 -> error */
    uint8_t big[67];
    for (int k = 0; k < 67; k++) big[k] = (uint8_t)(k + 3);
    m.reply_next = ISO14A_PERS_STAY;
    int fr0 = m.frames;
    mk_bytes(&f, big, 66, false);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.frames == fr0 + 1 && m.rx_len == 66 && memcmp(m.rx, big, 66) == 0);
    mk_bytes(&f, big, 67, false);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.frames == fr0 + 1 && r.nbits == 0 && p.state == ISO14A_PICC_HALT);  /* from_halt */

    /* ops NULL / on_frame NULL: ACTIVE frames ignored */
    mk_cfg(&c, UID4, 4, 0x00, NULL);
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    mk_bytes(&f, cmd, 2, true);
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_ACTIVE);
    uint8_t h[2] = { 0x50, 0 };
    pcd_frame_t fh;
    mk_bytes(&fh, h, 2, true);
    r = rx_frame(&p, &fh, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_HALT);
    static const iso14a_pers_ops_t noframe = {0};
    mk_cfg(&c, UID4, 4, 0x00, NULL);
    c.ops = &noframe;
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_ACTIVE);
    iso14a_picc_reset(&p);
    CHECK(p.state == ISO14A_PICC_IDLE);
}

static void test_errors(void)
{
    static const rf_status_t sts[] = { RF_NORESP, RF_TIMEOUT, RF_OVERFLOW, RF_FRAMEERR,
                                       RF_PARITYERR, RF_CRCERR, RF_COLLISION, RF_PARAM, RF_FIELD_OFF,
                                       RF_AUTHERR, RF_NAK };
    uint8_t cl[5];
    cl_of(UID4, 4, 1, cl);
    for (unsigned i = 0; i < sizeof sts / sizeof sts[0]; i++) {
        for (int s = 0; s < S_N; s++) {
            for (int fr = 0; fr < 3; fr++) {
                iso14a_picc_t p;
                mock_t m;
                setup_state(&p, &m, s);
                int des0 = m.deselects;
                pcd_frame_t f;
                if (fr == 0) mk_short(&f, 0x52);           /* even a valid WUPA */
                else if (fr == 1) mk_anticoll(&f, 1, cl, 0);
                else { uint8_t a[2] = { 0x30, 0 }; mk_bytes(&f, a, 2, true); }
                iso14a_picc_resp_t r = rx_frame(&p, &f, sts[i]);
                CHECK(r.nbits == 0 && m.frames == 0);
                iso14a_picc_state_t exp;
                switch (s) {
                case S_IDLE: exp = ISO14A_PICC_IDLE; break;
                case S_READY: case S_ACTIVE: exp = ISO14A_PICC_IDLE; break;
                default: exp = ISO14A_PICC_HALT; break;
                }
                CHECK(p.state == exp);
                CHECK(m.deselects == des0 + ((s == S_ACTIVE || s == S_ACTIVEH) ? 1 : 0));
            }
        }
    }
    /* NULL bits with nbits > 0: error, no crash */
    iso14a_picc_t p;
    mock_t m;
    setup_state(&p, &m, S_READY);
    iso14a_picc_resp_t r;
    iso14a_picc_rx(&p, NULL, 7, RF_OK, &r);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_IDLE);
    iso14a_picc_rx(NULL, NULL, 0, RF_OK, &r);   /* no crash */
    iso14a_picc_rx(&p, NULL, 0, RF_OK, NULL);   /* no crash */
    iso14a_picc_reset(NULL);
}

static void test_reset(void)
{
    for (int s = 0; s < S_N; s++) {
        iso14a_picc_t p;
        mock_t m;
        setup_state(&p, &m, s);
        int des0 = m.deselects;
        iso14a_picc_reset(&p);
        CHECK(p.state == ISO14A_PICC_IDLE && !p.from_halt && p.level == 1);
        CHECK(m.deselects == des0 + ((s == S_ACTIVE || s == S_ACTIVEH) ? 1 : 0));
        /* REQA works again */
        pcd_frame_t f;
        mk_short(&f, 0x26);
        iso14a_picc_resp_t r = rx_frame(&p, &f, RF_OK);
        CHECK(is_atqa(&r, ATQA));
    }
}

/* Random frames from random states: invariants only (no crash, valid state,
 * bounded response, select/deselect balance). Run under ASan/UBSan too. */
static void test_fuzz(void)
{
    g_rng = 0xF00DFACEu;
    iso14a_picc_t p;
    iso14a_picc_cfg_t c;
    mock_t m;
    memset(&m, 0, sizeof m);
    mk_cfg(&c, UID10, 10, 0x20, &m);
    CHECK(iso14a_picc_init(&p, &c));
    uint8_t cl[5];
    for (int it = 0; it < 200000; it++) {
        pcd_frame_t f;
        rf_status_t st = (rnd() % 20) == 0 ? (rf_status_t)(rnd() % 10) : RF_OK;
        int kind = (int)(rnd() % 8);
        int lv = 1 + (int)(rnd() % 3);
        cl_of(UID10, 10, lv, cl);
        switch (kind) {
        case 0: mk_short(&f, (rnd() & 1) ? 0x26 : 0x52); break;
        case 1: mk_anticoll(&f, lv, cl, rnd() % 40); break;
        case 2: mk_select(&f, lv, cl); break;
        case 3: { uint8_t h[2] = { 0x50, 0 }; mk_bytes(&f, h, 2, true); } break;
        default: {
            memset(&f, 0, sizeof f);
            f.nbits = rnd() % 700;
            for (unsigned k = 0; k < (f.nbits + 7) / 8; k++) f.bits[k] = (uint8_t)rnd();
            if (rnd() & 1) f.bits[0] = 0x93;
        } }
        m.reply_len = rnd() % 70;
        m.reply_crc = rnd() & 1;
        m.reply_nibble = (rnd() % 8) == 0;
        m.reply_next = (uint8_t)(rnd() % 4);
        for (int k = 0; k < 8; k++) m.reply[k] = (uint8_t)rnd();
        iso14a_picc_resp_t r = rx_frame(&p, &f, st);
        CHECK(p.state <= ISO14A_PICC_HALT && p.level >= 1 && p.level <= p.levels);
        CHECK(r.nbits <= ISO14A_PICC_RESP_MAX_BITS && r.fdt_n == 9);
        CHECK(m.selects - m.deselects == (p.state == ISO14A_PICC_ACTIVE ? 1 : 0));
        if (r.fixed_n) CHECK(r.nbits > 0 && p.state != ISO14A_PICC_IDLE);
        if ((rnd() % 5000) == 0) iso14a_picc_reset(&p);
    }
}

/* ---------------- on_raw personality (M2b, m2b-design §4) ---------------- */
typedef struct {
    int calls, selects, deselects, frame_calls;
    uint8_t rx[ISO14A_PICC_RESP_MAX_BITS / 8 + 2];
    uint32_t rx_nbits;
    uint32_t tx_max;
    uint8_t pre_next;
    uint32_t pre_txn;
    uint8_t reply[ISO14A_PICC_RESP_MAX_BITS / 8 + 2];
    uint32_t reply_nbits;     /* value written to *tx_nbits */
    uint32_t copy_bits;       /* bits actually written into tx_bits */
    uint8_t next;
} rawmock_t;

static void raw_on_raw(void *ctx, const uint8_t *bits, uint32_t nbits, uint8_t *tx,
                       uint32_t tx_max, uint32_t *tx_nbits, uint8_t *next)
{
    rawmock_t *m = ctx;
    m->calls++;
    m->rx_nbits = nbits;
    memset(m->rx, 0, sizeof m->rx);
    memcpy(m->rx, bits, (nbits + 7) / 8);
    m->tx_max = tx_max;
    m->pre_txn = *tx_nbits;
    m->pre_next = *next;
    for (uint32_t i = 0; i < (m->copy_bits + 7) / 8; i++)
        tx[i] = m->reply[i];
    *tx_nbits = m->reply_nbits;
    *next = m->next;
}
static void raw_on_frame(void *ctx, const uint8_t *rx, size_t len, bool pok, uint8_t *tx,
                         size_t tx_max, iso14a_pers_reply_t *r)
{
    (void)rx; (void)len; (void)pok; (void)tx; (void)tx_max; (void)r;
    ((rawmock_t *)ctx)->frame_calls++;
}
static void raw_on_select(void *ctx) { ((rawmock_t *)ctx)->selects++; }
static void raw_on_deselect(void *ctx) { ((rawmock_t *)ctx)->deselects++; }
static const iso14a_pers_ops_t g_rawops = {
    .on_frame = raw_on_frame, .on_select = raw_on_select, .on_deselect = raw_on_deselect, .on_raw = raw_on_raw
};

static void raw_setup(iso14a_picc_t *p, rawmock_t *m, bool halt_origin)
{
    iso14a_picc_cfg_t c;
    memset(m, 0, sizeof *m);
    mk_cfg(&c, UID4, 4, 0x08, NULL);
    c.ops = &g_rawops;
    c.ctx = m;
    CHECK(iso14a_picc_init(p, &c));
    if (halt_origin) {
        CHECK(activate(p, false));
        pcd_frame_t h;
        m->next = ISO14A_PERS_HALT;
        uint8_t d[4] = { 0x50, 0, 0, 0 };
        mk_bytes(&h, d, 2, true);
        rx_frame(p, &h, RF_OK);
        CHECK(p->state == ISO14A_PICC_HALT);
        m->next = ISO14A_PERS_STAY;
        CHECK(activate(p, true));
        CHECK(p->from_halt);
    } else {
        CHECK(activate(p, false));
    }
    m->calls = m->deselects = 0;
}

static void test_on_raw(void)
{
    iso14a_picc_t p;
    rawmock_t m;
    pcd_frame_t f;
    iso14a_picc_resp_t r;

    /* whole-byte frame: dispatched raw, with the PCD's framed bits intact */
    raw_setup(&p, &m, false);
    CHECK(m.selects == 1);
    uint8_t cmd[2] = { 0x30, 0x04 };
    mk_bytes(&f, cmd, 2, true);
    m.reply_nbits = 0;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.calls == 1 && m.frame_calls == 0);
    CHECK(m.rx_nbits == f.nbits && same_bits(m.rx, f.bits, f.nbits));
    CHECK(m.tx_max == ISO14A_PICC_RESP_MAX_BITS && m.pre_txn == 0 && m.pre_next == ISO14A_PERS_STAY);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_ACTIVE);

    /* parity/CRC errors are NOT filtered by the PICC */
    pcd_frame_t bad = f;
    flip(&bad, 8);
    flip(&bad, 20);
    r = rx_frame(&p, &bad, RF_OK);
    CHECK(m.calls == 2 && m.rx_nbits == bad.nbits && same_bits(m.rx, bad.bits, bad.nbits));

    /* partial-byte frames, every length 1..MAX except the 7-bit short frame */
    uint32_t calls = m.calls;
    for (uint32_t n = 1; n <= ISO14A_MAX_FRAME_BITS; n += (n < 40 ? 1 : 13)) {
        if (n == 7) continue;
        memset(&f, 0, sizeof f);
        for (unsigned k = 0; k < (n + 7) / 8; k++) f.bits[k] = (uint8_t)rnd();
        f.nbits = n;
        r = rx_frame(&p, &f, RF_OK);
        calls++;
        CHECK(m.calls == (int)calls && m.rx_nbits == n && same_bits(m.rx, f.bits, n));
        CHECK(p.state == ISO14A_PICC_ACTIVE);
    }

    /* clear HLTA is NOT intercepted: goes to on_raw, state unchanged */
    uint8_t h[2] = { 0x50, 0 };
    pcd_frame_t fh;
    mk_bytes(&fh, h, 2, true);
    int c0 = m.calls;
    r = rx_frame(&p, &fh, RF_OK);
    CHECK(m.calls == c0 + 1 && m.rx_nbits == fh.nbits && same_bits(m.rx, fh.bits, fh.nbits));
    CHECK(p.state == ISO14A_PICC_ACTIVE && m.deselects == 0 && r.nbits == 0);

    /* reply bits verbatim: 4-bit, odd counts, bad parity not fixed */
    static const uint32_t lens[] = { 1, 4, 5, 8, 9, 17, 36, 71, 72, 144, 297, ISO14A_PICC_RESP_MAX_BITS };
    for (unsigned i = 0; i < sizeof lens / sizeof lens[0]; i++) {
        for (unsigned k = 0; k < sizeof m.reply; k++) m.reply[k] = (uint8_t)rnd();
        m.reply_nbits = m.copy_bits = lens[i];
        m.next = ISO14A_PERS_STAY;
        mk_bytes(&f, cmd, 2, true);
        r = rx_frame(&p, &f, RF_OK);
        CHECK(r.nbits == lens[i] && r.fdt_n == 9 && !r.fixed_n);
        CHECK(same_bits(r.bits, m.reply, lens[i]));
        CHECK(p.state == ISO14A_PICC_ACTIVE);
    }
    /* deliberately wrong odd parity on byte 0 stays wrong */
    memset(m.reply, 0, sizeof m.reply);
    m.reply[0] = 0x00;            /* data 0x00 */
    m.reply[1] = 0x00;            /* parity bit (bit 8) = 0: wrong, odd needs 1 */
    m.reply_nbits = m.copy_bits = 9;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 9 && getb(r.bits, 8) == 0);
    /* an out-of-range count is silent */
    m.reply_nbits = ISO14A_PICC_RESP_MAX_BITS + 1;
    m.copy_bits = 0;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0 && p.state == ISO14A_PICC_ACTIVE);
    m.reply_nbits = 0xFFFFFFFFu;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(r.nbits == 0);
    m.reply_nbits = 0;
    m.reply_nbits = 0;

    /* next handling, without and with from_halt */
    for (int fh_ = 0; fh_ < 2; fh_++) {
        for (int nx = 0; nx < 4; nx++) {
            raw_setup(&p, &m, fh_);
            m.next = (uint8_t)nx;
            m.reply_nbits = m.copy_bits = 9;
            m.reply[0] = 0x5A;
            r = rx_frame(&p, &f, RF_OK);
            CHECK(m.calls == 1 && r.nbits == 9);
            iso14a_picc_state_t exp = ISO14A_PICC_ACTIVE;
            int des = 0;
            if (nx == ISO14A_PERS_IDLE) { exp = fh_ ? ISO14A_PICC_HALT : ISO14A_PICC_IDLE; des = 1; }
            else if (nx == ISO14A_PERS_HALT) { exp = ISO14A_PICC_HALT; des = 1; }
            CHECK(p.state == exp && m.deselects == des);
            if (nx == ISO14A_PERS_HALT) {
                /* only WUPA wakes it; a frame does not reach on_raw */
                int c1 = m.calls;
                r = rx_frame(&p, &f, RF_OK);
                CHECK(m.calls == c1 && r.nbits == 0);
                pcd_frame_t w;
                mk_short(&w, 0x52);
                r = rx_frame(&p, &w, RF_OK);
                CHECK(is_atqa(&r, ATQA) && p.from_halt);
            }
        }
    }

    /* REQA / WUPA in ACTIVE stay with the PICC */
    raw_setup(&p, &m, false);
    pcd_frame_t w;
    mk_short(&w, 0x52);
    r = rx_frame(&p, &w, RF_OK);
    CHECK(is_atqa(&r, ATQA) && m.calls == 0 && p.state == ISO14A_PICC_READY && m.deselects == 1);
    raw_setup(&p, &m, false);
    mk_short(&w, 0x26);   /* REQA in ACTIVE: error -> IDLE */
    r = rx_frame(&p, &w, RF_OK);
    CHECK(r.nbits == 0 && m.calls == 0 && p.state == ISO14A_PICC_IDLE && m.deselects == 1);
    raw_setup(&p, &m, true);
    mk_short(&w, 0x26);   /* from HALT origin -> HALT */
    r = rx_frame(&p, &w, RF_OK);
    CHECK(r.nbits == 0 && m.calls == 0 && p.state == ISO14A_PICC_HALT);

    /* rx_status errors never reach on_raw: fall back like before */
    static const rf_status_t sts[] = { RF_NORESP, RF_TIMEOUT, RF_OVERFLOW, RF_FRAMEERR,
                                       RF_PARITYERR, RF_CRCERR, RF_COLLISION, RF_PARAM,
                                       RF_FIELD_OFF, RF_AUTHERR, RF_NAK };
    for (unsigned i = 0; i < sizeof sts / sizeof sts[0]; i++) {
        for (int fh_ = 0; fh_ < 2; fh_++) {
            raw_setup(&p, &m, fh_);
            mk_bytes(&f, cmd, 2, true);
            r = rx_frame(&p, &f, sts[i]);
            CHECK(r.nbits == 0 && m.calls == 0 && m.frame_calls == 0);
            CHECK(p.state == (fh_ ? ISO14A_PICC_HALT : ISO14A_PICC_IDLE) && m.deselects == 1);
        }
    }
    /* empty / oversized frames: no on_raw either */
    raw_setup(&p, &m, false);
    f.nbits = 0;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.calls == 0 && p.state == ISO14A_PICC_IDLE);
    raw_setup(&p, &m, false);
    memset(&f, 0, sizeof f);
    f.nbits = ISO14A_MAX_FRAME_BITS + 1;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.calls == 0 && p.state == ISO14A_PICC_IDLE);

    /* on_raw is not used before ACTIVE: READY frames still handled by the PICC */
    iso14a_picc_cfg_t c;
    memset(&m, 0, sizeof m);
    mk_cfg(&c, UID4, 4, 0x08, NULL);
    c.ops = &g_rawops; c.ctx = &m;
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    CHECK(m.selects == 1 && m.calls == 0);
    /* reset deselects */
    iso14a_picc_reset(&p);
    CHECK(m.deselects == 1);

    /* ops with on_raw only (on_frame NULL) */
    static const iso14a_pers_ops_t rawonly = { .on_raw = raw_on_raw };
    memset(&m, 0, sizeof m);
    c.ops = &rawonly;
    CHECK(iso14a_picc_init(&p, &c));
    CHECK(activate(&p, false));
    mk_bytes(&f, cmd, 2, true);
    m.reply_nbits = m.copy_bits = 4;
    m.reply[0] = 0x0A;
    r = rx_frame(&p, &f, RF_OK);
    CHECK(m.calls == 1 && r.nbits == 4 && r.bits[0] == 0x0A);

    CHECK(rf_status_str(RF_AUTHERR)[0] == 'A' && rf_status_str(RF_NAK)[0] == 'N');
}

/* Commit after TX (docs/clk-ratio-design.md §3.3), engine order: fast
 * path first, generic prepare otherwise, commit(sent). Every fixed-n answer
 * of an activation dropped once (late): the PICC state is unchanged, no
 * on_select / on_deselect ran, the PCD's retry of the same frame is
 * answered identically and then commits. Also: a prepare never committed
 * is dropped by the next prepare and by reset. */
static iso14a_picc_resp_t eng_rx(iso14a_picc_t *p, const pcd_frame_t *f, bool sent, bool *fast)
{
    static uint32_t w[(ISO14A_MAX_FRAME_BITS + 31u) / 32u + 1u];
    memset(w, 0, sizeof w);
    for (uint32_t i = 0; i < f->nbits; i++)
        w[i >> 5] |= (uint32_t)((f->bits[i >> 3] >> (i & 7u)) & 1u) << (i & 31u);
    iso14a_picc_resp_t r;
    *fast = iso14a_picc_prepare_fast(p, w, f->nbits, &r);
    if (!*fast) iso14a_picc_prepare(p, f->bits, f->nbits, RF_OK, &r);
    iso14a_picc_commit(p, sent && r.nbits != 0u);
    return r;
}

static void test_commit_after_tx(void)
{
    static const struct { const uint8_t *uid; uint8_t len; } us[3] = { {UID4, 4}, {UID7, 7}, {UID10, 10} };
    for (int u = 0; u < 3; u++) {
        const int levels = us[u].len == 4 ? 1 : us[u].len == 7 ? 2 : 3;
        /* frames of a full activation: WUPA, (SEL 20, SELECT) per level */
        const int nfr = 1 + 2 * levels;
        for (int drop = 0; drop < nfr; drop++) {
            mock_t m;
            memset(&m, 0, sizeof m);
            iso14a_picc_cfg_t c;
            mk_cfg(&c, us[u].uid, us[u].len, 0x20, &m);
            iso14a_picc_t p;
            CHECK(iso14a_picc_init(&p, &c));
            int nfast = 0;
            for (int i = 0; i < nfr; i++) {
                pcd_frame_t f;
                const int lv = i == 0 ? 1 : 1 + (i - 1) / 2;
                uint8_t cl[5];
                cl_of(us[u].uid, us[u].len, lv, cl);
                if (i == 0) mk_short(&f, 0x52);
                else if ((i & 1) == 1) mk_anticoll(&f, lv, cl, 0);
                else mk_select(&f, lv, cl);
                for (int pass = 0; pass < (i == drop ? 2 : 1); pass++) {
                    const bool sent = !(i == drop && pass == 0);
                    const iso14a_picc_t before = p;
                    const mock_t mb = m;
                    bool fast;
                    iso14a_picc_resp_t r = eng_rx(&p, &f, sent, &fast);
                    nfast += fast;
                    CHECK(fast && r.nbits != 0u && r.fixed_n && r.halves != NULL);
                    if (!sent) {
                        CHECK(p.state == before.state && p.level == before.level &&
                              p.from_halt == before.from_halt && p.pend == ISO14A_PICC_PEND_NONE);
                        CHECK(m.selects == mb.selects && m.deselects == mb.deselects);
                    }
                }
            }
            CHECK(nfast == nfr + 1);
            CHECK(p.state == ISO14A_PICC_ACTIVE && m.selects == 1 && m.deselects == 0);
        }
        /* an uncommitted prepare is dropped by the next prepare / by reset */
        mock_t m;
        memset(&m, 0, sizeof m);
        iso14a_picc_cfg_t c;
        mk_cfg(&c, us[u].uid, us[u].len, 0x20, &m);
        iso14a_picc_t p;
        CHECK(iso14a_picc_init(&p, &c));
        pcd_frame_t f;
        mk_short(&f, 0x26);
        iso14a_picc_resp_t r;
        iso14a_picc_prepare(&p, f.bits, f.nbits, RF_OK, &r);
        CHECK(r.nbits == 18u && p.pend == ISO14A_PICC_PEND_READY && p.state == ISO14A_PICC_IDLE);
        uint8_t junk[2] = { 0x12, 0x34 };
        pcd_frame_t g;
        mk_bytes(&g, junk, 2, false);
        iso14a_picc_prepare(&p, g.bits, g.nbits, RF_OK, &r);
        CHECK(p.pend == ISO14A_PICC_PEND_NONE && r.nbits == 0u);
        iso14a_picc_commit(&p, true);
        CHECK(p.state == ISO14A_PICC_IDLE);
        iso14a_picc_prepare(&p, f.bits, f.nbits, RF_OK, &r);
        iso14a_picc_reset(&p);
        iso14a_picc_commit(&p, true);
        CHECK(p.state == ISO14A_PICC_IDLE && p.pend == ISO14A_PICC_PEND_NONE);
        iso14a_picc_commit(NULL, true);   /* no crash */
        /* the late final SAK: READY on the last level, no on_select; the
         * PCD's next command (not a SELECT) is an error -> IDLE */
        CHECK(activate(&p, false));
        CHECK(m.selects == 1);
        iso14a_picc_reset(&p);
        CHECK(m.deselects == 1);
        bool fast;
        mk_short(&f, 0x26);
        (void)eng_rx(&p, &f, true, &fast);
        for (int lv = 1; lv <= levels; lv++) {
            uint8_t cl[5];
            cl_of(us[u].uid, us[u].len, lv, cl);
            mk_anticoll(&f, lv, cl, 0);
            (void)eng_rx(&p, &f, true, &fast);
            mk_select(&f, lv, cl);
            (void)eng_rx(&p, &f, lv < levels, &fast);
        }
        CHECK(p.state == ISO14A_PICC_READY && p.level == levels && m.selects == 1);
        uint8_t rd[2] = { 0x30, 0x00 };
        mk_bytes(&f, rd, 2, true);
        r = eng_rx(&p, &f, true, &fast);
        CHECK(!fast && r.nbits == 0u && p.state == ISO14A_PICC_IDLE && m.selects == 1 && m.frames == 0);
    }
    /* null arguments of the fast path */
    iso14a_picc_t p;
    iso14a_picc_cfg_t c;
    mk_cfg(&c, UID4, 4, 0x08, NULL);
    CHECK(iso14a_picc_init(&p, &c));
    uint32_t w[3] = { 0x26, 0, 0 };
    iso14a_picc_resp_t r;
    CHECK(!iso14a_picc_prepare_fast(NULL, w, 7, &r) && !iso14a_picc_prepare_fast(&p, NULL, 7, &r) &&
          !iso14a_picc_prepare_fast(&p, w, 7, NULL));
    CHECK(iso14a_picc_prepare_fast(&p, w, 7, &r) && r.nhalves == 40u && r.nbits == 18u);
}

/* Every single-bit corruption (data, parity, NVB, CRC) of every fixed-n
 * frame of every level, from READY at that level, through the checked
 * wrapper: the fast path must answer exactly when the generic path gives a
 * fixed-n answer (e.g. never for a wrong NVB parity: generic falls back). */
static void test_fast_bitflips(void)
{
    static const struct { const uint8_t *uid; uint8_t len; } us[3] = { {UID4, 4}, {UID7, 7}, {UID10, 10} };
    for (int u = 0; u < 3; u++) {
        const int levels = us[u].len == 4 ? 1 : us[u].len == 7 ? 2 : 3;
        for (int lv = 1; lv <= levels; lv++) {
            uint8_t cl[5];
            cl_of(us[u].uid, us[u].len, lv, cl);
            for (int known = -1; known <= 39; known++) {   /* -1: SELECT */
                pcd_frame_t f0;
                if (known < 0) mk_select(&f0, lv, cl);
                else mk_anticoll(&f0, lv, cl, (size_t)known);
                for (int64_t flip_at = -1; flip_at < (int64_t)f0.nbits; flip_at++) {
                    iso14a_picc_cfg_t c;
                    mk_cfg(&c, us[u].uid, us[u].len, 0x20, NULL);
                    iso14a_picc_t p;
                    CHECK(iso14a_picc_init(&p, &c));
                    pcd_frame_t f;
                    mk_short(&f, 0x52);
                    (void)rx_frame(&p, &f, RF_OK);
                    for (int l2 = 1; l2 < lv; l2++) {
                        uint8_t c2[5];
                        cl_of(us[u].uid, us[u].len, l2, c2);
                        mk_select(&f, l2, c2);
                        (void)rx_frame(&p, &f, RF_OK);
                    }
                    CHECK(p.state == ISO14A_PICC_READY && p.level == lv);
                    f = f0;
                    if (flip_at >= 0) flip(&f, (uint32_t)flip_at);
                    (void)rx_frame(&p, &f, RF_OK);
                }
            }
        }
    }
}

int main(void)
{
    test_init();
    test_transition_table();
    test_cascades();
    test_nvb_splits();
    test_unparitied_tail();
    test_select();
    test_hlta_wupa();
    test_truncated_hlta();
    test_personality();
    test_errors();
    test_reset();
    test_on_raw();
    test_fuzz();
    test_commit_after_tx();
    test_fast_bitflips();
    printf("fast path: %u of %u fixed-n answers checked (all must hit), %u other frames left alone\n",
           g_fast_hits, g_fixed_answers, g_fast_misses_checked);
    CHECK(g_fast_hits == g_fixed_answers && g_fast_hits > 10000u && g_fast_misses_checked > 10000u);
    printf("test_iso14a_picc: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
