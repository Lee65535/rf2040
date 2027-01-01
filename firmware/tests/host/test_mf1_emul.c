// SPDX-License-Identifier: MIT
/* Host tests for the MIFARE Classic personality (src/mf1/mf1_emul.c,
 * docs/m2b-design.md §6, §10). The card runs behind the real PICC
 * (iso14a_picc_rx with mf1_emul_picc_cfg); the reader side is a REFERENCE
 * READER written here from crypto1_bit / crypto1_filter only (not
 * mf1_frame), so every encrypted answer is checked bit by bit — data bits
 * and encrypted parity — against an independent encryption of the expected
 * plaintext. Access conditions are checked against Table 7 / Table 8 of the
 * NXP MF1S50 data sheet re-stated here, not against mf1_card.
 *
 * Ported donor scenarios (FeLeeCa tests/test_mifare.c, D11): happy path,
 * key B on a transport trailer, trailer masking, read-only data, wrong key
 * (IDLE, REQA wakes), value block incl. address byte, Gen2 block 0,
 * read before auth, nested auth, nonce LFSR windows, re-AUTH, fuzz. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "crypto1.h"
#include "iso14a.h"
#include "iso14a_picc.h"
#include "mf1_card.h"
#include "mf1_emul.h"

static int fails, checks;
#define CHECK(c) do { checks++; if (!(c)) { fails++; \
    if (fails < 60) printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static uint32_t rs = 0x9E3779B9u;
static uint32_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs; }

/* ---------------- bit helpers ---------------- */
static uint32_t gbit(const uint8_t *b, uint32_t i) { return (b[i >> 3] >> (i & 7)) & 1u; }
static void sbit(uint8_t *b, uint32_t i, uint32_t v)
{
    if (v) b[i >> 3] |= (uint8_t)(1u << (i & 7));
    else   b[i >> 3] &= (uint8_t)~(1u << (i & 7));
}
static uint32_t oddpar(uint8_t v)
{
    uint32_t ones = 0;
    for (int k = 0; k < 8; k++) ones += (v >> k) & 1u;
    return (ones & 1u) ? 0u : 1u;
}
static uint32_t be32(const uint8_t *b)
{
    return (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3];
}
static void put_be32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)(v >> 24); b[1] = (uint8_t)(v >> 16); b[2] = (uint8_t)(v >> 8); b[3] = (uint8_t)v;
}

/* clear framing: n bytes + odd parity */
static uint32_t clear_frame(const uint8_t *d, uint32_t n, uint8_t *out)
{
    memset(out, 0, (9 * n + 7) / 8 + 1);
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t k = 0; k < 8; k++) sbit(out, 9 * i + k, (d[i] >> k) & 1u);
        sbit(out, 9 * i + 8, oddpar(d[i]));
    }
    return 9 * n;
}
static bool clear_unframe(const uint8_t *bits, uint32_t n, uint8_t *d)
{
    bool ok = true;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8; k++) v |= gbit(bits, 9 * i + k) << k;
        d[i] = (uint8_t)v;
        if (gbit(bits, 9 * i + 8) != oddpar(d[i])) ok = false;
    }
    return ok;
}

/* ---------------- reference crypto framing (crypto1_bit + filter) ---------------- */
static uint32_t ref_enc(crypto1_t *s, const uint8_t *pt, uint32_t n, uint32_t nfed, uint8_t *out)
{
    memset(out, 0, (9 * n + 7) / 8 + 1);
    for (uint32_t i = 0; i < n; i++) {
        for (uint32_t k = 0; k < 8; k++) {
            uint32_t pb = (pt[i] >> k) & 1u;
            uint32_t ks = crypto1_bit(s, (uint8_t)(i < nfed ? pb : 0u), false);
            sbit(out, 9 * i + k, pb ^ ks);
        }
        sbit(out, 9 * i + 8, oddpar(pt[i]) ^ crypto1_filter(s->odd));
    }
    return 9 * n;
}
static bool ref_dec(crypto1_t *s, const uint8_t *bits, uint32_t n, uint8_t *pt)
{
    bool ok = true;
    for (uint32_t i = 0; i < n; i++) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8; k++)
            v |= (gbit(bits, 9 * i + k) ^ crypto1_bit(s, 0, false)) << k;
        pt[i] = (uint8_t)v;
        if (gbit(bits, 9 * i + 8) != (oddpar(pt[i]) ^ crypto1_filter(s->odd))) ok = false;
    }
    return ok;
}
static uint8_t ref_nib(crypto1_t *s, uint8_t v)
{
    uint32_t ks = 0;
    for (uint32_t k = 0; k < 4; k++) ks |= (uint32_t)crypto1_bit(s, 0, false) << k;
    return (uint8_t)((v ^ ks) & 0xFu);
}
static void add_crc(uint8_t *d, uint32_t n) { iso14a_append_crc(d, n); }
#define NAKV(c) (0x10 + (int)(c))   /* transfer(): NAK code c */

/* ---------------- the system under test ---------------- */
static mf1_card_t CARD;
static mf1_emul_t EMU;
static iso14a_picc_t PICC;
static iso14a_picc_resp_t R;

/* reference reader */
static crypto1_t RCS;
static bool R_AUTHED;
static uint32_t R_UID;      /* cipher UID */
static uint32_t R_NR = 0x01020304u;
static uint32_t MODEL_NONCE; /* expected next nt */
static uint32_t LAST_NT, LAST_NR_ENC, LAST_AR_ENC;

static uint32_t suc(uint32_t x, uint32_t n) { return crypto1_prng_successor(x, n); }

static uint32_t model_nt(void)
{
    uint32_t nt = MODEL_NONCE;
    MODEL_NONCE = suc(nt, 128);
    return nt;
}

static void pattern_block(uint32_t b, uint8_t out[16])
{
    for (uint32_t i = 0; i < 16; i++) out[i] = (uint8_t)(b * 7u + i * 13u + 0x5Au);
}

static const uint8_t KFF[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const uint8_t KA[6] = {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5};
static const uint8_t KB[6] = {0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5};

static const uint8_t UID4[4] = {0x11, 0x22, 0x33, 0x44};
static const uint8_t UID7[7] = {0x04, 0x5A, 0x6B, 0x7C, 0x8D, 0x9E, 0xAF};

/* Fresh card (defaults + pattern data), emulator and PICC. */
static void setup(mf1_type_t t, const uint8_t *uid, uint8_t len, uint32_t seed, uint8_t flags)
{
    CHECK(mf1_card_default(&CARD, t, uid, len));
    CARD.flags = flags;
    for (uint32_t b = 1; b < mf1_card_nblocks(&CARD); b++)
        if (!mf1_is_trailer(b)) pattern_block(b, CARD.blocks[b]);
    mf1_emul_init(&EMU, &CARD, seed);
    iso14a_picc_cfg_t cfg;
    memset(&cfg, 0x5A, sizeof cfg);
    mf1_emul_picc_cfg(&EMU, &cfg);
    CHECK(cfg.uid_len == len && memcmp(cfg.uid, uid, len) == 0);
    CHECK(cfg.atqa[0] == CARD.atqa[0] && cfg.atqa[1] == CARD.atqa[1] && cfg.sak == CARD.sak);
    CHECK(cfg.ops == &mf1_emul_ops && cfg.ctx == &EMU);
    CHECK(iso14a_picc_init(&PICC, &cfg));
    uint32_t nt0 = suc(seed, 32);
    MODEL_NONCE = nt0 ? nt0 : suc(0xA1B2C3D4u, 32);
    R_UID = len == 7 ? be32(uid + 3) : be32(uid);
    R_AUTHED = false;
}

static void picc_rx(const uint8_t *bits, uint32_t nbits)
{
    memset(&R, 0xA5, sizeof R);
    iso14a_picc_rx(&PICC, bits, nbits, RF_OK, &R);
}

/* a frame to the ACTIVE card: answers are fdt_n 9, not fixed */
static void send_active(const uint8_t *bits, uint32_t nbits)
{
    picc_rx(bits, nbits);
    if (R.nbits) CHECK(R.fdt_n == 9 && !R.fixed_n);
}

static void send_clear(const uint8_t *d, uint32_t n)
{
    uint8_t f[80];
    send_active(f, clear_frame(d, n, f));
}

static void send_clear_cmd(uint8_t c0, uint8_t c1)
{
    uint8_t d[4] = {c0, c1};
    add_crc(d, 2);
    send_clear(d, 4);
}

/* encrypted frame, nfed = 0 */
static void send_enc(const uint8_t *pt, uint32_t n)
{
    uint8_t f[80];
    send_active(f, ref_enc(&RCS, pt, n, 0, f));
}

static void send_enc_cmd(uint8_t c0, uint8_t c1)
{
    uint8_t d[4] = {c0, c1};
    add_crc(d, 2);
    send_enc(d, 4);
}

/* REQA/WUPA + full cascade -> ACTIVE */
static bool activate(bool wupa)
{
    uint8_t f[80], d[16];
    R_AUTHED = false;
    if (!wupa && PICC.state != ISO14A_PICC_IDLE)
        iso14a_picc_reset(&PICC);   /* REQA only wakes IDLE: field cycle first */
    d[0] = wupa ? 0x52 : 0x26;
    memset(f, 0, sizeof f);
    f[0] = d[0];
    picc_rx(f, 7);
    if (R.nbits != 18 || !clear_unframe(R.bits, 2, d) || d[0] != CARD.atqa[0] || d[1] != CARD.atqa[1])
        return false;
    int levels = CARD.uid_len == 4 ? 1 : 2;
    for (int lv = 1; lv <= levels; lv++) {
        uint8_t cl[5];
        if (lv < levels) { cl[0] = 0x88; memcpy(cl + 1, CARD.uid, 3); }
        else memcpy(cl, CARD.uid + (levels == 2 ? 3 : 0), 4);
        cl[4] = cl[0] ^ cl[1] ^ cl[2] ^ cl[3];
        uint8_t sel = (uint8_t)(0x93 + 2 * (lv - 1));
        d[0] = sel; d[1] = 0x20;
        picc_rx(f, clear_frame(d, 2, f));
        uint8_t got[5];
        if (R.nbits != 45 || !clear_unframe(R.bits, 5, got) || memcmp(got, cl, 5) != 0) return false;
        d[0] = sel; d[1] = 0x70; memcpy(d + 2, cl, 5);
        add_crc(d, 7);
        picc_rx(f, clear_frame(d, 9, f));
        if (R.nbits != 27 || !clear_unframe(R.bits, 3, got)) return false;
        uint8_t want = lv < levels ? 0x04 : CARD.sak;
        if (got[0] != want || !iso14a_check_crc(got, 3)) return false;
    }
    return PICC.state == ISO14A_PICC_ACTIVE && EMU.state == MF1_EMUL_NONE;
}

/* Expect an encrypted answer equal to pt[0..n): bit-by-bit vs the reference. */
static bool expect_enc(const uint8_t *pt, uint32_t n)
{
    uint8_t ref[80];
    crypto1_t s = RCS;
    uint32_t nb = ref_enc(&s, pt, n, 0, ref);
    if (R.nbits != nb) return false;
    for (uint32_t i = 0; i < nb; i++)
        if (gbit(R.bits, i) != gbit(ref, i)) return false;
    RCS = s;
    return true;
}
static bool expect_nib(uint8_t v)
{
    if (R.nbits != 4) return false;
    crypto1_t s = RCS;
    bool ok = ref_nib(&s, R.bits[0]) == v && (R.bits[0] & 0xF0) == 0;
    if (ok) RCS = s;
    return ok;
}
static bool expect_ack(void) { return expect_nib(MF1_ACK) && PICC.state == ISO14A_PICC_ACTIVE; }
static bool expect_nak(uint8_t code)
{
    bool ok = expect_nib(code) && PICC.state != ISO14A_PICC_ACTIVE && EMU.state == MF1_EMUL_NONE;
    R_AUTHED = false;
    return ok;
}
static bool silent(void) { return R.nbits == 0; }

/* Authenticate (first auth when !R_AUTHED, else nested). 1 = {at} right,
 * 0 = card silent after {nr}{ar}, -1 = protocol error. */
static int auth(uint8_t kt, uint8_t blk, const uint8_t key[6])
{
    uint32_t nt;
    bool pok = true;
    bool nested = R_AUTHED;
    if (!nested) {
        send_clear_cmd((uint8_t)(0x60 | kt), blk);
        uint8_t d[4];
        if (R.nbits != 36 || !clear_unframe(R.bits, 4, d)) return -1;
        nt = be32(d);
        crypto1_init_key(&RCS, key);
        (void)crypto1_word(&RCS, R_UID ^ nt, false);
    } else {
        send_enc_cmd((uint8_t)(0x60 | kt), blk);
        if (R.nbits != 36) return -1;
        crypto1_init_key(&RCS, key);
        nt = 0;
        pok = true;
        for (uint32_t i = 0; i < 4; i++) {
            uint32_t ub = (R_UID >> (24 - 8 * i)) & 0xFFu, v = 0;
            for (uint32_t k = 0; k < 8; k++) {
                uint32_t ct = gbit(R.bits, 9 * i + k);
                v |= (ct ^ crypto1_bit(&RCS, (uint8_t)(ct ^ ((ub >> k) & 1u)), true)) << k;
            }
            if (gbit(R.bits, 9 * i + 8) != (oddpar((uint8_t)v) ^ crypto1_filter(RCS.odd))) pok = false;
            nt = nt << 8 | v;
        }
        /* a wrong key garbles {nt}: carry on like a reader would */
    }
    uint32_t want = model_nt();
    /* a first-auth nt must be the modelled one; a nested {nt} decrypted
     * with a wrong key is garbage and the reader goes on with it */
    if (nt != want && !nested) return -1;
    if (nested && nt == want && !pok) return -1;   /* right key: all 4 parities right */
    if (EMU.state != MF1_EMUL_AUTH_SENT) return -1;
    LAST_NT = want;
    uint8_t pt[8], f[16];
    put_be32(pt, R_NR);
    put_be32(pt + 4, suc(nt, 64));
    R_NR = R_NR * 1103515245u + 12345u;
    uint32_t nb = ref_enc(&RCS, pt, 8, 4, f);
    uint8_t ct[8];
    for (uint32_t i = 0; i < 8; i++) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8; k++) v |= gbit(f, 9 * i + k) << k;
        ct[i] = (uint8_t)v;
    }
    LAST_NR_ENC = be32(ct);
    LAST_AR_ENC = be32(ct + 4);
    send_active(f, nb);
    if (R.nbits == 0) { R_AUTHED = false; return 0; }
    uint8_t at[4];
    put_be32(at, suc(nt, 96));
    if (!expect_enc(at, 4)) return -1;
    R_AUTHED = true;
    return EMU.state == MF1_EMUL_AUTHED ? 1 : -1;
}

/* READ expecting exactly data[16] */
static bool read_expect(uint8_t blk, const uint8_t data[16])
{
    send_enc_cmd(0x30, blk);
    uint8_t pt[18];
    memcpy(pt, data, 16);
    add_crc(pt, 16);
    return expect_enc(pt, 18) && EMU.state == MF1_EMUL_AUTHED;
}
/* READ, plaintext out; true when 18 bytes with good CRC/parity */
static bool read_any(uint8_t blk, uint8_t out[16])
{
    send_enc_cmd(0x30, blk);
    if (R.nbits != 162) return false;
    uint8_t pt[18];
    if (!ref_dec(&RCS, R.bits, 18, pt) || !iso14a_check_crc(pt, 18)) return false;
    memcpy(out, pt, 16);
    return true;
}
/* WRITE: 1 = both ACKs, 0 = NAK at command (code checked), -1 other */
static int write_blk(uint8_t blk, const uint8_t data[16])
{
    send_enc_cmd(0xA0, blk);
    if (R.nbits == 4 && !expect_ack()) {
        return expect_nak(MF1_NAK_NOTALLOW) ? 0 : -1;
    }
    if (EMU.state != MF1_EMUL_WRITE_DATA) return -1;
    uint8_t d[18];
    memcpy(d, data, 16);
    add_crc(d, 16);
    send_enc(d, 18);
    return expect_ack() && EMU.state == MF1_EMUL_AUTHED ? 1 : -1;
}
/* value command + operand: 1 = ACK + silent operand, 0 = NAK 4 at command */
static int value_op(uint8_t cmd, uint8_t blk, int32_t operand)
{
    send_enc_cmd(cmd, blk);
    if (R.nbits == 4 && !expect_ack())
        return expect_nak(MF1_NAK_NOTALLOW) ? 0 : -1;
    if (EMU.state != MF1_EMUL_VALUE_DATA) return -1;
    uint8_t d[6];
    uint32_t u = (uint32_t)operand;
    d[0] = (uint8_t)u; d[1] = (uint8_t)(u >> 8); d[2] = (uint8_t)(u >> 16); d[3] = (uint8_t)(u >> 24);
    add_crc(d, 4);
    send_enc(d, 6);
    return silent() && EMU.state == MF1_EMUL_AUTHED && PICC.state == ISO14A_PICC_ACTIVE ? 1 : -1;
}
/* TRANSFER: 1 = ACK, else the NAK code (+0x10), -1 other */
static int transfer(uint8_t blk)
{
    send_enc_cmd(0xB0, blk);
    if (R.nbits != 4) return -1;
    if (expect_ack()) return 1;
    for (uint8_t c = 0; c < 16; c++) {
        crypto1_t s = RCS;
        if (ref_nib(&s, R.bits[0]) == c) {
            bool ok = expect_nak(c);
            return ok ? NAKV(c) : -1;
        }
    }
    return -1;
}

static bool session(uint8_t kt, uint8_t blk, const uint8_t key[6])
{
    return activate(true) && auth(kt, blk, key) == 1;
}

static void value_block(uint8_t out[16], int32_t v, uint8_t addr)
{
    uint32_t u = (uint32_t)v;
    for (int i = 0; i < 4; i++) {
        out[i] = (uint8_t)(u >> (8 * i));
        out[4 + i] = (uint8_t)~out[i];
        out[8 + i] = out[i];
    }
    out[12] = addr; out[13] = (uint8_t)~addr; out[14] = addr; out[15] = (uint8_t)~addr;
}

/* access bytes 6..8 from C1C2C3 rows (row = C1<<2 | C2<<1 | C3) per group */
static void set_access(uint8_t *tr, const uint8_t row[4])
{
    uint8_t b6 = 0, b7 = 0, b8 = 0;
    for (int i = 0; i < 4; i++) {
        uint8_t c1 = (row[i] >> 2) & 1, c2 = (row[i] >> 1) & 1, c3 = row[i] & 1;
        b6 |= (uint8_t)((!c2) << (4 + i) | (!c1) << i);
        b7 |= (uint8_t)(c1 << (4 + i) | (!c3) << i);
        b8 |= (uint8_t)(c3 << (4 + i) | c2 << i);
    }
    tr[6] = b6; tr[7] = b7; tr[8] = b8;
}
static void set_trailer(uint32_t sector, const uint8_t row[4], uint8_t gpb)
{
    uint8_t *tr = CARD.blocks[mf1_sector_trailer(sector)];
    memcpy(tr, KA, 6);
    set_access(tr, row);
    tr[9] = gpb;
    memcpy(tr + 10, KB, 6);
}

/* MF1S50 Table 7 (trailer) and Table 8 (data), re-stated. 'A','B','2'(both),'-' */
static const char *const T7_READ_ACC[8]  = {"A", "A", "A", "2", "2", "2", "2", "2"};
static const char *const T7_READ_KB[8]   = {"A", "A", "A", "-", "-", "-", "-", "-"};
static const char *const T7_WRITE_KA[8]  = {"A", "A", "-", "B", "B", "-", "-", "-"};
static const char *const T7_WRITE_ACC[8] = {"-", "A", "-", "B", "-", "B", "-", "-"};
static const char *const T7_WRITE_KB[8]  = {"A", "A", "-", "B", "B", "-", "-", "-"};
/* rows indexed by C1C2C3 as a number: 000,001,010,011,100,101,110,111 */
static const char *const T8[8][4] = {   /* read, write, incr, dec/tr/rst */
    {"2", "2", "2", "2"},   /* 000 */
    {"2", "-", "-", "2"},   /* 001 */
    {"2", "-", "-", "-"},   /* 010 */
    {"B", "B", "-", "-"},   /* 011 */
    {"2", "B", "-", "-"},   /* 100 */
    {"B", "-", "-", "-"},   /* 101 */
    {"2", "B", "B", "2"},   /* 110 */
    {"-", "-", "-", "-"},   /* 111 */
};
static bool allows(const char *s, uint8_t kt)
{
    return s[0] == '2' || (s[0] == 'A' && kt == 0) || (s[0] == 'B' && kt == 1);
}
static bool keyb_usable_row(uint8_t trow) { return T7_READ_KB[trow][0] == '-'; }

/* ================= tests ================= */

/* 1K/4K x 4B/7B: selection, then first auth + READ on the first, a middle
 * and the trailer block of every sector (4K large sectors included), and a
 * nested-auth chain sector -> sector+1 with distinct keys. */
static void test_geometry(void)
{
    static const struct { mf1_type_t t; const uint8_t *uid; uint8_t len; uint8_t atqa0, sak; } C[4] = {
        {MF1_TYPE_1K, UID4, 4, 0x04, 0x08}, {MF1_TYPE_1K, UID7, 7, 0x44, 0x08},
        {MF1_TYPE_4K, UID4, 4, 0x02, 0x18}, {MF1_TYPE_4K, UID7, 7, 0x42, 0x18},
    };
    for (int c = 0; c < 4; c++) {
        setup(C[c].t, C[c].uid, C[c].len, 0x1000u + (uint32_t)c, 0);
        CHECK(CARD.atqa[0] == C[c].atqa0 && CARD.sak == C[c].sak);
        uint32_t ns = mf1_card_nsectors(&CARD);
        /* distinct key A per sector: 6 bytes from the sector number */
        for (uint32_t s = 0; s < ns; s++) {
            uint8_t *tr = CARD.blocks[mf1_sector_trailer(s)];
            for (int i = 0; i < 6; i++) tr[i] = (uint8_t)(0x30 + s + 17u * (uint32_t)i);
        }
        CHECK(activate(c & 1));
        for (uint32_t s = 0; s < ns; s++) {
            uint32_t first = mf1_sector_first_block(s), tb = mf1_sector_trailer(s);
            uint32_t mid = first + ((tb - first) >> 1);
            const uint8_t *key = CARD.blocks[tb];
            uint8_t want[16];
            uint32_t blocks[3] = {first, mid, tb};
            for (int k = 0; k < 3; k++) {
                uint8_t blk = (uint8_t)blocks[k];
                CHECK(activate(k == 1));
                CHECK(auth(0, blk, key) == 1);
                CHECK(EMU.sector == s);
                if (blk == tb) {
                    memset(want, 0, 16);
                    want[6] = 0xFF; want[7] = 0x07; want[8] = 0x80; want[9] = 0x69;
                    /* key B readable by key A in the transport trailer (001) */
                    memset(want + 10, 0xFF, 6);
                } else if (blk == 0) {
                    memcpy(want, CARD.blocks[0], 16);
                } else {
                    pattern_block(blk, want);
                }
                CHECK(read_expect(blk, want));
            }
            /* nested auth into the next sector, read its first block there */
            if (s + 1 < ns) {
                uint32_t nb = mf1_sector_first_block(s + 1);
                CHECK(auth(0, (uint8_t)nb, CARD.blocks[mf1_sector_trailer(s + 1)]) == 1);
                CHECK(EMU.nested == true && EMU.sector == s + 1);
                pattern_block(nb, want);
                CHECK(read_expect((uint8_t)nb, want));
                /* the old sector is no longer accessible */
                send_enc_cmd(0x30, (uint8_t)first);
                CHECK(expect_nak(MF1_NAK_NOTALLOW));
            }
        }
        /* AUTH beyond the card: clear NAK 4 -> IDLE (REQA wakes it) */
        if (C[c].t == MF1_TYPE_1K) {
            CHECK(activate(false));
            send_clear_cmd(0x60, 64);
            CHECK(R.nbits == 4 && R.bits[0] == MF1_NAK_NOTALLOW && PICC.state == ISO14A_PICC_IDLE);
            CHECK(activate(false));
            CHECK(auth(0, 63, CARD.blocks[63]) == 1);
            send_enc_cmd(0x61, 200);                 /* nested, out of range */
            CHECK(expect_nak(MF1_NAK_NOTALLOW) && PICC.state == ISO14A_PICC_IDLE);
            /* READ of a block beyond the card */
            CHECK(session(0, 60, CARD.blocks[63]));
            send_enc_cmd(0x30, 64);
            CHECK(expect_nak(MF1_NAK_NOTALLOW));
        } else {
            CHECK(session(0, 255, CARD.blocks[255]));  /* last block of a 4K */
        }
    }
}

/* Every trailer row x data row x key: READ / WRITE / INCR / DECR /
 * RESTORE / TRANSFER on a data block and READ / WRITE masking on the
 * trailer, against Tables 7 and 8. 1K sector 1 and 4K sector 33 (16
 * blocks, group 1 = blocks 5..9 used for the data row). */
static void test_access_matrix(void)
{
    for (int card4k = 0; card4k < 2; card4k++) {
        uint32_t sector = card4k ? 33u : 1u;
        for (uint8_t trow = 0; trow < 8; trow++) {
            for (uint8_t drow = 0; drow < 8; drow++) {
                for (uint8_t kt = 0; kt < 2; kt++) {
                    setup(card4k ? MF1_TYPE_4K : MF1_TYPE_1K, UID4, 4, 0x2000u + trow * 16u + drow, 0);
                    uint32_t first = mf1_sector_first_block(sector), tb = mf1_sector_trailer(sector);
                    uint8_t rows[4] = {7, 7, 7, trow};
                    rows[card4k ? 1 : 0] = drow;
                    set_trailer(sector, rows, 0x42);
                    uint32_t db = card4k ? first + 6u : first;      /* in the drow group */
                    uint32_t other = card4k ? first + 2u : first + 1u; /* row 111: never */
                    const uint8_t *key = kt ? KB : KA;
                    bool usable = kt == 0 || keyb_usable_row(trow);
                    uint8_t vb[16], want[16];
                    value_block(vb, 1000, 0x21);
                    memcpy(CARD.blocks[db], vb, 16);

                    /* READ data */
                    CHECK(session(kt, (uint8_t)db, key));     /* auth itself always succeeds */
                    bool rd = usable && allows(T8[drow][0], kt);
                    if (rd) CHECK(read_expect((uint8_t)db, vb));
                    else { send_enc_cmd(0x30, (uint8_t)db); CHECK(expect_nak(MF1_NAK_NOTALLOW)); }
                    /* READ of the row-111 block: never */
                    CHECK(session(kt, (uint8_t)tb, key));
                    send_enc_cmd(0x30, (uint8_t)other);
                    CHECK(expect_nak(MF1_NAK_NOTALLOW));

                    /* READ trailer: key A 00s, access bytes / key B per Table 7 */
                    CHECK(session(kt, (uint8_t)first, key));
                    memset(want, 0, 16);
                    if (allows(T7_READ_ACC[trow], kt)) memcpy(want + 6, CARD.blocks[tb] + 6, 4);
                    if (allows(T7_READ_KB[trow], kt)) memcpy(want + 10, KB, 6);
                    if (usable) CHECK(read_expect((uint8_t)tb, want));
                    else { send_enc_cmd(0x30, (uint8_t)tb); CHECK(expect_nak(MF1_NAK_NOTALLOW)); }

                    /* WRITE data */
                    uint8_t nd[16];
                    for (int i = 0; i < 16; i++) nd[i] = (uint8_t)(0xC0 + i + drow);
                    CHECK(session(kt, (uint8_t)db, key));
                    (void)mf1_emul_take_events(&EMU);
                    bool wr = usable && allows(T8[drow][1], kt);
                    int w = write_blk((uint8_t)db, nd);
                    CHECK(w == (wr ? 1 : 0));
                    CHECK(memcmp(CARD.blocks[db], wr ? nd : vb, 16) == 0);
                    CHECK(mf1_emul_take_events(&EMU) == (wr ? MF1_EMUL_EV_WRITE : 0));
                    memcpy(CARD.blocks[db], vb, 16);

                    /* WRITE trailer: only the fields Table 7 grants */
                    uint8_t nt[16];
                    for (int i = 0; i < 16; i++) nt[i] = (uint8_t)(0x10 + i);
                    uint8_t before[16];
                    memcpy(before, CARD.blocks[tb], 16);
                    bool wka = usable && allows(T7_WRITE_KA[trow], kt);
                    bool wacc = usable && allows(T7_WRITE_ACC[trow], kt);
                    bool wkb = usable && allows(T7_WRITE_KB[trow], kt);
                    CHECK(session(kt, (uint8_t)db, key));
                    w = write_blk((uint8_t)tb, nt);
                    CHECK(w == ((wka || wacc || wkb) ? 1 : 0));
                    uint8_t exp[16];
                    memcpy(exp, before, 16);
                    if (wka) memcpy(exp, nt, 6);
                    if (wacc) memcpy(exp + 6, nt + 6, 4);
                    if (wkb) memcpy(exp + 10, nt + 10, 6);
                    CHECK(memcmp(CARD.blocks[tb], exp, 16) == 0);
                    memcpy(CARD.blocks[tb], before, 16);

                    /* value ops + TRANSFER back into the same block */
                    static const uint8_t vc[3] = {0xC1, 0xC0, 0xC2};
                    for (int v = 0; v < 3; v++) {
                        memcpy(CARD.blocks[db], vb, 16);
                        CHECK(session(kt, (uint8_t)db, key));
                        bool ok = usable && allows(T8[drow][vc[v] == 0xC1 ? 2 : 3], kt);
                        int r = value_op(vc[v], (uint8_t)db, 7);
                        CHECK(r == (ok ? 1 : 0));
                        if (!ok) continue;
                        bool tr = usable && allows(T8[drow][3], kt);
                        int t = transfer((uint8_t)db);
                        CHECK(t == (tr ? 1 : NAKV(MF1_NAK_NOTALLOW)));
                        int32_t want_v = vc[v] == 0xC1 ? 1007 : vc[v] == 0xC0 ? 993 : 1000;
                        uint8_t wb[16];
                        value_block(wb, want_v, 0x21);
                        CHECK(memcmp(CARD.blocks[db], tr ? wb : vb, 16) == 0);
                    }
                }
            }
        }
    }
}

/* 4K large sector: groups 0-4, 5-9, 10-14 follow their own C1C2C3. */
static void test_large_sector_groups(void)
{
    setup(MF1_TYPE_4K, UID7, 7, 77, 0);
    uint32_t s = 39, first = mf1_sector_first_block(s), tb = mf1_sector_trailer(s);
    CHECK(first == 240 && tb == 255);
    uint8_t rows[4] = {0, 7, 2, 3};   /* g0 rw, g1 never, g2 read-only, trailer 011 */
    set_trailer(s, rows, 0);
    for (uint32_t b = first; b < tb; b++) {
        uint32_t g = (b - first) < 5 ? 0 : (b - first) < 10 ? 1 : 2;
        uint8_t want[16], nd[16];
        pattern_block(b, want);
        CHECK(session(0, (uint8_t)b, KA));
        if (g == 1) { send_enc_cmd(0x30, (uint8_t)b); CHECK(expect_nak(MF1_NAK_NOTALLOW)); continue; }
        CHECK(read_expect((uint8_t)b, want));
        memset(nd, (int)b, 16);
        int w = write_blk((uint8_t)b, nd);
        CHECK(w == (g == 0 ? 1 : 0));
        CHECK(memcmp(CARD.blocks[b], g == 0 ? nd : want, 16) == 0);
    }
    /* key B (usable under 011) reads group 2 too; trailer: key B bytes 00 */
    CHECK(session(1, 250, KB));
    uint8_t want[16];
    pattern_block(250, want);
    CHECK(read_expect(250, want));
    memset(want, 0, 16);
    memcpy(want + 6, CARD.blocks[tb] + 6, 4);
    CHECK(read_expect(255, want));
}

/* Donor test_happy_path + test_keyB_and_block0_protect + Gen2 block 0. */
static void test_donor_basics(void)
{
    setup(MF1_TYPE_1K, UID4, 4, 0xC0FFEE11u, 0);
    uint8_t want[16], got[16], nd[16];
    for (int i = 0; i < 16; i++) want[i] = (uint8_t)(0x40 + i);
    memcpy(CARD.blocks[1], want, 16);
    CHECK(session(0, 1, KFF));
    CHECK(read_any(1, got) && memcmp(got, want, 16) == 0);
    for (int i = 0; i < 16; i++) nd[i] = (uint8_t)(0xA0 + i);
    CHECK(write_blk(2, nd) == 1);
    CHECK(mf1_emul_take_events(&EMU) == MF1_EMUL_EV_WRITE);
    CHECK(mf1_emul_take_events(&EMU) == 0);
    CHECK(read_expect(2, nd) && memcmp(CARD.blocks[2], nd, 16) == 0);

    /* key B on a transport trailer: auth succeeds, every access refused */
    CHECK(session(1, 5, KFF));
    send_enc_cmd(0x30, 4);
    CHECK(expect_nak(MF1_NAK_NOTALLOW));
    CHECK(session(1, 5, KFF));
    CHECK(write_blk(4, nd) == 0);
    CHECK(session(1, 7, KFF));
    send_enc_cmd(0x30, 7);
    CHECK(expect_nak(MF1_NAK_NOTALLOW));

    /* block 0: refused on a genuine card, writable on Gen2 */
    uint8_t b0[16];
    memcpy(b0, CARD.blocks[0], 16);
    uint8_t nb[16] = {0xCA, 0xFE, 0x12, 0x34, 0, 0x08, 0x04, 0x00, 'G', 'E', 'N', '2', 0, 0, 0, 0};
    nb[4] = (uint8_t)(nb[0] ^ nb[1] ^ nb[2] ^ nb[3]);
    CHECK(session(0, 0, KFF));
    CHECK(write_blk(0, nb) == 0 && memcmp(CARD.blocks[0], b0, 16) == 0);
    CARD.flags = MF1_FLAG_GEN2;
    CHECK(session(0, 0, KFF));
    (void)mf1_emul_take_events(&EMU);
    CHECK(write_blk(0, nb) == 1 && memcmp(CARD.blocks[0], nb, 16) == 0);
    CHECK(mf1_emul_take_events(&EMU) == (MF1_EMUL_EV_WRITE | MF1_EMUL_EV_BLOCK0));
    CHECK(memcmp(CARD.uid, UID4, 4) == 0);     /* identity unchanged in-session */
    CHECK(read_expect(0, nb));
    /* Gen2 under sector 0's bits: block 0 read-only (row 010) refuses it */
    uint8_t rows[4] = {2, 0, 0, 1};
    memcpy(CARD.blocks[0], b0, 16);
    set_trailer(0, rows, 0x69);
    CHECK(session(0, 0, KA));
    CHECK(write_blk(0, nb) == 0 && memcmp(CARD.blocks[0], b0, 16) == 0);
    CHECK(session(0, 0, KA));
    CHECK(write_blk(1, nd) == 1);
    /* TRANSFER to block 0: genuine refused, Gen2 under 000 allowed */
    CARD.flags = 0;
    rows[0] = 0;
    set_trailer(0, rows, 0x69);
    uint8_t vb[16];
    value_block(vb, 5, 1);
    memcpy(CARD.blocks[1], vb, 16);
    CHECK(session(0, 1, KA));
    CHECK(value_op(0xC2, 1, 0) == 1);
    CHECK(transfer(0) == NAKV(MF1_NAK_NOTALLOW));
    CARD.flags = MF1_FLAG_GEN2;
    CHECK(session(0, 1, KA));
    CHECK(value_op(0xC2, 1, 0) == 1);
    (void)mf1_emul_take_events(&EMU);
    CHECK(transfer(0) == 1 && memcmp(CARD.blocks[0], vb, 16) == 0);
    CHECK(mf1_emul_take_events(&EMU) == (MF1_EMUL_EV_WRITE | MF1_EMUL_EV_BLOCK0));

    /* donor test_preauth_mute: READ before auth -> silent, still selected */
    setup(MF1_TYPE_1K, UID4, 4, 1, 0);
    CHECK(activate(true));
    send_clear_cmd(0x30, 1);
    CHECK(silent() && PICC.state == ISO14A_PICC_ACTIVE && EMU.state == MF1_EMUL_NONE);
    CHECK(auth(0, 1, KFF) == 1);
}

/* Wrong key: silent, IDLE (REQA wakes), auth log ok = false; nested wrong
 * key the same; donor test_wrong_key_mute incl. the Banapass case. */
static void test_wrong_key(void)
{
    static const uint8_t bad[6] = {1, 2, 3, 4, 5, 6};
    setup(MF1_TYPE_1K, UID4, 4, 0xC0FFEE11u, 0);
    mf1_auth_rec_t rec;
    CHECK(!mf1_emul_take_auth(&EMU, &rec));
    CHECK(activate(true));
    CHECK(auth(0, 1, bad) == 0);
    CHECK(PICC.state == ISO14A_PICC_IDLE && EMU.state == MF1_EMUL_NONE);
    CHECK(mf1_emul_take_auth(&EMU, &rec));
    CHECK(rec.nt == LAST_NT && rec.nr_enc == LAST_NR_ENC && rec.ar_enc == LAST_AR_ENC);
    CHECK(rec.block == 1 && rec.keytype == 0 && !rec.nested && !rec.ok);
    CHECK(!mf1_emul_take_auth(&EMU, &rec));
    CHECK(activate(false));                      /* REQA wakes it */
    CHECK(auth(0, 1, KFF) == 1);
    CHECK(mf1_emul_take_auth(&EMU, &rec) && rec.ok && rec.nt == LAST_NT &&
          rec.nr_enc == LAST_NR_ENC && rec.ar_enc == LAST_AR_ENC);
    /* nested, wrong key: silent, IDLE, logged nested */
    CHECK(auth(1, 4, bad) == 0);                 /* nested: the reader decrypts a garbled {nt} */
    CHECK(PICC.state == ISO14A_PICC_IDLE);
    CHECK(mf1_emul_take_auth(&EMU, &rec) && rec.nested && !rec.ok && rec.block == 4 &&
          rec.keytype == 1 && rec.nt == LAST_NT);
    CHECK(activate(false));
    CHECK(auth(0, 2, KFF) == 1);
    CHECK(auth(0, 6, KFF) == 1);                 /* nested, right key */
    CHECK(mf1_emul_take_auth(&EMU, &rec) && !rec.nested && rec.ok);
    CHECK(mf1_emul_take_auth(&EMU, &rec) && rec.nested && rec.ok && rec.block == 6 && rec.nt == LAST_NT);

    /* Banapass case: key A != key B, key B not readable (7F 07 88): a wrong
     * key B, then REQA re-select and key A; then the right key B */
    static const uint8_t ka[6] = {0x0A, 0x1B, 0x2C, 0x3D, 0x4E, 0x5F};
    static const uint8_t kb[6] = {0x60, 0x71, 0x82, 0x93, 0xA4, 0xB5};
    setup(MF1_TYPE_1K, UID4, 4, 5, 0);
    memcpy(CARD.blocks[3], ka, 6);
    CARD.blocks[3][6] = 0x7F; CARD.blocks[3][7] = 0x07; CARD.blocks[3][8] = 0x88;
    memcpy(CARD.blocks[3] + 10, kb, 6);
    CHECK(activate(true));
    CHECK(auth(1, 3, bad) == 0 && PICC.state == ISO14A_PICC_IDLE);
    CHECK(activate(false) && auth(0, 3, ka) == 1);
    uint8_t got[16], want[16];
    pattern_block(1, want);
    CHECK(read_any(1, got) && memcmp(got, want, 16) == 0);
    CHECK(activate(true) && auth(1, 3, kb) == 1);

    /* a {nr}{ar} with a parity error but the right ar: refused, ok = false */
    setup(MF1_TYPE_1K, UID4, 4, 9, 0);
    CHECK(activate(true));
    send_clear_cmd(0x60, 1);
    uint8_t d[4];
    CHECK(R.nbits == 36 && clear_unframe(R.bits, 4, d));
    uint32_t nt = be32(d);
    CHECK(nt == model_nt());
    crypto1_init_key(&RCS, KFF);
    (void)crypto1_word(&RCS, R_UID ^ nt, false);
    uint8_t pt[8], f[16];
    put_be32(pt, 0x11111111u);
    put_be32(pt + 4, suc(nt, 64));
    uint32_t nb = ref_enc(&RCS, pt, 8, 4, f);
    f[(9 * 5 + 8) >> 3] ^= (uint8_t)(1u << ((9 * 5 + 8) & 7));   /* parity of byte 5 */
    send_active(f, nb);
    CHECK(silent() && PICC.state == ISO14A_PICC_IDLE);
    CHECK(mf1_emul_take_auth(&EMU, &rec) && !rec.ok);
}

/* Donor test_value_block: INCR / DECR / RESTORE / TRANSFER, the address
 * byte carried along, invalid value block, TRANSFER without a value. */
static void test_values(void)
{
    setup(MF1_TYPE_1K, UID4, 4, 0xC0FFEE11u, 0);
    uint8_t vb[16], got[16], want[16];
    value_block(vb, 100, 1);
    CHECK(session(0, 1, KFF));
    CHECK(write_blk(1, vb) == 1);
    CHECK(value_op(0xC1, 1, 5) == 1);
    CHECK(transfer(1) == 1);
    value_block(want, 105, 1);
    CHECK(read_expect(1, want));
    /* address byte 06 survives DECR / RESTORE and travels with TRANSFER */
    value_block(vb, 100, 6);
    CHECK(write_blk(1, vb) == 1);
    CHECK(value_op(0xC0, 1, 1) == 1);
    CHECK(transfer(1) == 1);
    value_block(want, 99, 6);
    CHECK(read_expect(1, want));
    CHECK(value_op(0xC2, 1, 0) == 1);
    CHECK(transfer(2) == 1);
    CHECK(read_expect(2, want));
    /* the buffer is emptied by TRANSFER: a second one -> NAK 0 */
    CHECK(transfer(2) == NAKV(MF1_NAK_OTHER));
    /* wrap and negative operands */
    CHECK(session(0, 1, KFF));
    value_block(vb, 0x7FFFFFFF, 1);
    memcpy(CARD.blocks[1], vb, 16);
    CHECK(value_op(0xC1, 1, 1) == 1 && transfer(1) == 1);
    value_block(want, (int32_t)0x80000000u, 1);
    CHECK(memcmp(CARD.blocks[1], want, 16) == 0);
    CHECK(value_op(0xC0, 1, -10) == 1 && transfer(1) == 1);
    value_block(want, (int32_t)0x8000000Au, 1);
    CHECK(memcmp(CARD.blocks[1], want, 16) == 0);
    /* INCR on an invalid value block / a trailer -> NAK 4 at the command */
    CHECK(session(0, 1, KFF));
    pattern_block(2, CARD.blocks[2]);
    CHECK(value_op(0xC1, 2, 1) == 0);
    for (int bitpos = 0; bitpos < 128; bitpos += 9) {
        value_block(vb, 1234, 2);
        vb[bitpos >> 3] ^= (uint8_t)(1u << (bitpos & 7));
        memcpy(CARD.blocks[2], vb, 16);
        CHECK(session(0, 1, KFF));
        CHECK(value_op(0xC0, 2, 1) == 0);
    }
    CHECK(session(0, 1, KFF));
    CHECK(value_op(0xC2, 3, 0) == 0);
    /* TRANSFER to another sector / trailer -> NAK 4 */
    value_block(vb, 50, 1);
    memcpy(CARD.blocks[1], vb, 16);
    CHECK(session(0, 1, KFF));
    CHECK(value_op(0xC2, 1, 0) == 1);
    CHECK(transfer(4) == NAKV(MF1_NAK_NOTALLOW));
    CHECK(session(0, 1, KFF));
    CHECK(value_op(0xC2, 1, 0) == 1);
    CHECK(transfer(3) == NAKV(MF1_NAK_NOTALLOW));
    /* the transfer buffer does not survive a new session */
    CHECK(session(0, 1, KFF));
    CHECK(value_op(0xC1, 1, 3) == 1);
    CHECK(session(0, 1, KFF));
    CHECK(transfer(1) == NAKV(MF1_NAK_OTHER));
    /* operand frame with a bad CRC -> NAK 1; wrong length -> NAK 1 */
    CHECK(session(0, 1, KFF));
    send_enc_cmd(0xC1, 1);
    CHECK(expect_ack());
    uint8_t op[6] = {1, 0, 0, 0};
    add_crc(op, 4);
    op[5] ^= 0x80;
    send_enc(op, 6);
    CHECK(expect_nak(MF1_NAK_CRC));
    CHECK(session(0, 1, KFF));
    send_enc_cmd(0xC1, 1);
    CHECK(expect_ack());
    uint8_t op5[5] = {1, 0, 0};
    add_crc(op5, 3);
    send_enc(op5, 5);
    CHECK(expect_nak(MF1_NAK_CRC));
    /* after a value op the session continues in step: READ */
    CHECK(session(0, 1, KFF));
    CHECK(value_op(0xC1, 1, 1) == 1);
    CHECK(read_any(1, got) && memcmp(got, CARD.blocks[1], 16) == 0);
}

/* HALT clear / encrypted / truncated, in NONE, AUTH_SENT, AUTHED and the
 * data phases; then REQA silent, WUPA wakes. */
static void halted_then_wupa(void)
{
    uint8_t f[4] = {0x26};
    CHECK(PICC.state == ISO14A_PICC_HALT && EMU.state == MF1_EMUL_NONE);
    picc_rx(f, 7);
    CHECK(silent() && PICC.state == ISO14A_PICC_HALT);
    CHECK(activate(true));
    CHECK(PICC.from_halt);
}
static void test_halt(void)
{
    setup(MF1_TYPE_1K, UID7, 7, 3, 0);
    /* NONE, clear */
    CHECK(activate(true));
    send_clear_cmd(0x50, 0x00);
    CHECK(silent());
    halted_then_wupa();
    /* NONE, clear HLTA with bad CRC: ignored */
    uint8_t h[4] = {0x50, 0x00};
    add_crc(h, 2);
    h[3] ^= 1;
    send_clear(h, 4);
    CHECK(silent() && PICC.state == ISO14A_PICC_ACTIVE);
    /* AUTH_SENT, clear */
    send_clear_cmd(0x60, 4);
    CHECK(R.nbits == 36);
    (void)model_nt();
    send_clear_cmd(0x50, 0x00);
    CHECK(silent());
    halted_then_wupa();
    /* AUTHED, encrypted */
    CHECK(auth(0, 4, KFF) == 1);
    send_enc_cmd(0x50, 0x00);
    CHECK(silent());
    halted_then_wupa();
    /* AUTHED, clear (no clocking) */
    CHECK(auth(0, 4, KFF) == 1);
    send_clear_cmd(0x50, 0x00);
    CHECK(silent());
    halted_then_wupa();
    /* WRITE_DATA, clear HLTA */
    CHECK(auth(0, 4, KFF) == 1);
    send_enc_cmd(0xA0, 5);
    CHECK(expect_ack());
    send_clear_cmd(0x50, 0x00);
    CHECK(silent());
    halted_then_wupa();
    /* encrypted HALT with a non-zero 2nd byte: silent, still authed */
    CHECK(auth(0, 4, KFF) == 1);
    send_enc_cmd(0x50, 0x01);
    CHECK(silent() && EMU.state == MF1_EMUL_AUTHED && PICC.state == ISO14A_PICC_ACTIVE);
    uint8_t want[16];
    pattern_block(5, want);
    CHECK(read_expect(5, want));
    /* truncated HLTA (10..17 bits) in AUTHED and NONE */
    for (uint32_t nb = 10; nb <= 17; nb++) {
        uint8_t t[4] = {0x50, 0x01, 0, 0};      /* 0x50 + parity bit 1 */
        CHECK(auth(0, 4, KFF) == 1);
        send_active(t, nb);
        CHECK(silent());
        halted_then_wupa();
        send_active(t, nb);
        CHECK(silent());
        halted_then_wupa();
        t[1] = 0x03;                            /* a non-zero tail bit: not a HLTA */
        send_active(t, nb);
        CHECK(silent() && PICC.state == ISO14A_PICC_ACTIVE);
    }
}

/* Error paths of the encrypted phase. */
static void test_errors(void)
{
    setup(MF1_TYPE_1K, UID4, 4, 11, 0);
    uint8_t want[16], d[20], f[200];
    pattern_block(1, want);
    /* CRC error -> encrypted NAK 1 -> IDLE */
    CHECK(session(0, 1, KFF));
    d[0] = 0x30; d[1] = 1;
    add_crc(d, 2);
    d[2] ^= 0x01;
    send_enc(d, 4);
    CHECK(expect_nak(MF1_NAK_CRC) && PICC.state == ISO14A_PICC_IDLE);
    /* encrypted parity error -> NAK 1 (keystream still in step for the nibble) */
    for (uint32_t byte = 0; byte < 4; byte++) {
        CHECK(session(0, 1, KFF));
        d[0] = 0x30; d[1] = 1;
        add_crc(d, 2);
        uint32_t nb = ref_enc(&RCS, d, 4, 0, f);
        f[(9 * byte + 8) >> 3] ^= (uint8_t)(1u << ((9 * byte + 8) & 7));
        send_active(f, nb);
        CHECK(expect_nak(MF1_NAK_CRC));
    }
    /* length mismatch with a valid CRC -> NAK 1 */
    CHECK(session(0, 1, KFF));
    d[0] = 0x30; d[1] = 1; d[2] = 0;
    add_crc(d, 3);
    send_enc(d, 5);
    CHECK(expect_nak(MF1_NAK_CRC));
    /* too short (1, 2 bytes) -> NAK 1 */
    for (uint32_t n = 1; n <= 2; n++) {
        CHECK(session(0, 1, KFF));
        d[0] = 0x30; d[1] = 1;
        send_enc(d, n);
        CHECK(expect_nak(MF1_NAK_CRC));
    }
    /* unknown command with a valid CRC: silent, stays authed and in step */
    CHECK(session(0, 1, KFF));
    send_enc_cmd(0x1B, 0x00);
    CHECK(silent() && EMU.state == MF1_EMUL_AUTHED && PICC.state == ISO14A_PICC_ACTIVE);
    d[0] = 0x77; d[1] = 1; d[2] = 2; d[3] = 3; d[4] = 4;
    add_crc(d, 5);
    send_enc(d, 7);
    CHECK(silent() && EMU.state == MF1_EMUL_AUTHED);
    CHECK(read_expect(1, want));
    /* a frame that is not a multiple of 9 bits / longer than 18 bytes: silent, IDLE */
    CHECK(session(0, 1, KFF));
    memset(f, 0x33, sizeof f);
    send_active(f, 40);
    CHECK(silent() && PICC.state == ISO14A_PICC_IDLE && EMU.state == MF1_EMUL_NONE);
    CHECK(session(0, 1, KFF));
    for (int i = 0; i < 19; i++) d[i] = (uint8_t)i;
    send_enc(d, 19);
    CHECK(silent() && PICC.state == ISO14A_PICC_IDLE);
    /* a clear frame while AUTHED (other than HLTA) is decrypted: garbage CRC -> NAK 1 */
    CHECK(session(0, 1, KFF));
    send_clear_cmd(0x60, 1);
    for (int i = 0; i < 32; i++) (void)crypto1_bit(&RCS, 0, false);   /* the card clocked 4 bytes */
    CHECK(expect_nak(MF1_NAK_CRC));
    /* WRITE data phase: bad CRC / wrong length -> NAK 1, block unchanged */
    uint8_t before[16];
    memcpy(before, CARD.blocks[2], 16);
    CHECK(session(0, 1, KFF));
    send_enc_cmd(0xA0, 2);
    CHECK(expect_ack());
    memset(d, 0xEE, 18);
    add_crc(d, 16);
    d[16] ^= 1;
    send_enc(d, 18);
    CHECK(expect_nak(MF1_NAK_CRC) && memcmp(CARD.blocks[2], before, 16) == 0);
    CHECK(session(0, 1, KFF));
    send_enc_cmd(0xA0, 2);
    CHECK(expect_ack());
    add_crc(d, 4);
    send_enc(d, 6);
    CHECK(expect_nak(MF1_NAK_CRC) && memcmp(CARD.blocks[2], before, 16) == 0);
    /* AUTH_SENT: a non-72-bit, non-AUTH frame -> silent, IDLE */
    CHECK(activate(true));
    send_clear_cmd(0x60, 1);
    CHECK(R.nbits == 36);
    (void)model_nt();
    send_clear_cmd(0x30, 1);
    CHECK(silent() && PICC.state == ISO14A_PICC_IDLE && EMU.state == MF1_EMUL_NONE);
    /* NONE: bad parity / bad CRC AUTH -> silent, still selected; then a good one */
    CHECK(activate(true));
    d[0] = 0x60; d[1] = 1;
    add_crc(d, 2);
    uint32_t nb = clear_frame(d, 4, f);
    f[1] ^= 0x01;                                  /* parity bit of byte 0 (bit 8) */
    send_active(f, nb);
    CHECK(silent() && PICC.state == ISO14A_PICC_ACTIVE && EMU.state == MF1_EMUL_NONE);
    d[3] ^= 0x40;
    send_clear(d, 4);
    CHECK(silent() && PICC.state == ISO14A_PICC_ACTIVE);
    send_active(f, 13);                            /* partial byte */
    CHECK(silent() && PICC.state == ISO14A_PICC_ACTIVE);
    CHECK(auth(0, 1, KFF) == 1);
    /* a reader that re-AUTHs in AUTH_SENT gets a fresh nonce (donor) */
    CHECK(activate(true));
    send_clear_cmd(0x60, 1);
    CHECK(R.nbits == 36);
    uint8_t n1[4], n2[4];
    CHECK(clear_unframe(R.bits, 4, n1) && be32(n1) == model_nt());
    CHECK(auth(0, 1, KFF) == 1);                   /* re-AUTH from AUTH_SENT */
    (void)n2;
    /* tx capacity below 162 bits / NULL args: on_raw stays silent */
    uint32_t txn = 77;
    uint8_t nx = 99, tx[32];
    mf1_emul_ops.on_raw(&EMU, f, 36, tx, MF1_EMUL_TX_MIN_BITS - 1u, &txn, &nx);
    CHECK(txn == 77 && nx == 99);
    mf1_emul_ops.on_raw(NULL, f, 36, tx, 600, &txn, &nx);
    CHECK(txn == 77 && nx == 99);
    CHECK(mf1_emul_ops.on_frame == NULL && mf1_emul_ops.on_raw == mf1_emul_on_raw &&
          mf1_emul_ops.on_select == mf1_emul_on_select &&
          mf1_emul_ops.on_deselect == mf1_emul_on_deselect);
}

/* Field reset / deselect mid-session: state NONE; transmission error. */
static void test_deselect(void)
{
    setup(MF1_TYPE_4K, UID4, 4, 13, 0);
    CHECK(session(0, 130, KFF));
    send_enc_cmd(0xA0, 130);
    CHECK(expect_ack() && EMU.state == MF1_EMUL_WRITE_DATA);
    iso14a_picc_reset(&PICC);
    CHECK(EMU.state == MF1_EMUL_NONE && PICC.state == ISO14A_PICC_IDLE);
    CHECK(session(0, 130, KFF));
    uint8_t f[8] = {0};
    iso14a_picc_rx(&PICC, f, 36, RF_CRCERR, &R);
    CHECK(R.nbits == 0 && EMU.state == MF1_EMUL_NONE && PICC.state == ISO14A_PICC_IDLE);
    /* WUPA while ACTIVE re-enters READY: on_deselect resets the session */
    CHECK(session(0, 130, KFF));
    f[0] = 0x52;
    picc_rx(f, 7);
    CHECK(R.nbits == 18 && EMU.state == MF1_EMUL_NONE && PICC.state == ISO14A_PICC_READY);
}

/* Auth ring: 11 auths -> the last 8, oldest first; take drains it. */
static void test_auth_ring(void)
{
    setup(MF1_TYPE_1K, UID4, 4, 21, 0);
    uint32_t nts[11], nrs[11];
    bool oks[11];
    CHECK(activate(true));
    for (int i = 0; i < 11; i++) {
        bool good = (i % 3) != 1;
        if (!R_AUTHED && PICC.state != ISO14A_PICC_ACTIVE) CHECK(activate(false));
        int r = auth(0, (uint8_t)(4 * (i & 3)), good ? KFF : KA);
        CHECK(r == (good ? 1 : 0));
        nts[i] = LAST_NT;
        nrs[i] = LAST_NR_ENC;
        oks[i] = good;
    }
    mf1_auth_rec_t rec;
    for (int i = 3; i < 11; i++) {
        CHECK(mf1_emul_take_auth(&EMU, &rec));
        CHECK(rec.nt == nts[i] && rec.nr_enc == nrs[i] && rec.ok == oks[i] && rec.block == 4 * (i & 3));
    }
    CHECK(!mf1_emul_take_auth(&EMU, &rec));
    CHECK(activate(true) && auth(0, 1, KFF) == 1);
    CHECK(mf1_emul_take_auth(&EMU, &rec) && rec.nt == LAST_NT && rec.ok);
    CHECK(!mf1_emul_take_auth(&EMU, &rec));
}

/* Donor test_nonce_lfsr: every nonce (first and nested) is a window of the
 * 16-bit LFSR, distinct, and the sequence follows the seed. */
static bool lfsr_window(uint32_t nt)
{
    uint32_t x = (nt >> 8 & 0xff00ffu) | (nt & 0xff00ffu) << 8;
    x = x >> 16 | x << 16;
    for (int q = 16; q < 32; q++)
        if ((((x >> q) ^ (x >> (q - 16)) ^ (x >> (q - 14)) ^ (x >> (q - 13)) ^ (x >> (q - 11))) & 1u) != 0)
            return false;
    return true;
}
static void test_nonces(void)
{
    CHECK(lfsr_window(suc(0x12345678u, 32)) && !lfsr_window(0x12345678u));
    for (uint32_t seed = 0; seed < 3; seed++) {
        setup(MF1_TYPE_1K, UID4, 4, seed * 0x9E3779B9u, 0);
        CHECK(lfsr_window(EMU.nonce_state) && EMU.nonce_state != 0);
        uint32_t seen[16];
        for (int i = 0; i < 8; i++) {
            CHECK(activate(true) && auth(0, 1, KFF) == 1);   /* auth() checks nt == model */
            seen[2 * i] = LAST_NT;
            CHECK(lfsr_window(LAST_NT));
            CHECK(auth(0, 5, KFF) == 1);
            seen[2 * i + 1] = LAST_NT;
            CHECK(lfsr_window(LAST_NT));
            CHECK(seen[2 * i] != seen[2 * i + 1]);
            for (int j = 0; j < 2 * i; j++) CHECK(seen[j] != seen[2 * i + 1] && seen[j] != seen[2 * i]);
        }
    }
    /* seed 0 -> suc(0, 32) = 0 -> the fallback seed */
    setup(MF1_TYPE_1K, UID4, 4, 0, 0);
    CHECK(EMU.nonce_state == suc(0xA1B2C3D4u, 32));
}

/* A long mixed session stays in step (keystream) and matches a model. */
static void test_long_session(void)
{
    setup(MF1_TYPE_4K, UID7, 7, 31, 0);
    static mf1_card_t model;
    memcpy(&model, &CARD, sizeof model);
    CHECK(session(0, 0, KFF));
    uint32_t sector = 0;
    for (int it = 0; it < 3000; it++) {
        uint32_t op = rnd() % 8;
        uint32_t first = mf1_sector_first_block(sector), tb = mf1_sector_trailer(sector);
        uint32_t b = first + rnd() % (tb - first);      /* a data block of the sector */
        if (b == 0) b = 1;
        if (op == 0) {                                  /* nested auth elsewhere */
            sector = rnd() % 40;
            CHECK(auth(0, (uint8_t)mf1_sector_first_block(sector), KFF) == 1);
        } else if (op <= 3) {
            CHECK(read_expect((uint8_t)b, model.blocks[b]));
        } else if (op <= 5) {
            uint8_t nd[16];
            for (int i = 0; i < 16; i++) nd[i] = (uint8_t)rnd();
            CHECK(write_blk((uint8_t)b, nd) == 1);
            memcpy(model.blocks[b], nd, 16);
        } else if (op == 6) {
            send_enc_cmd(0x1B, (uint8_t)rnd());        /* unknown: silent */
            CHECK(silent());
        } else {
            uint8_t vb[16];
            int32_t v = (int32_t)(rnd() & 0xFFFF);
            value_block(vb, v, (uint8_t)b);
            memcpy(CARD.blocks[b], vb, 16);
            memcpy(model.blocks[b], vb, 16);
            int32_t opd = (int32_t)(rnd() & 0xFF);
            CHECK(value_op(0xC0, (uint8_t)b, opd) == 1);
            uint32_t tb2 = first + rnd() % (tb - first);
            if (tb2 == 0) tb2 = 1;
            CHECK(transfer((uint8_t)tb2) == 1);
            value_block(model.blocks[tb2], v - opd, (uint8_t)b);
        }
        if (fails) break;
    }
    CHECK(memcmp(CARD.blocks, model.blocks, sizeof CARD.blocks) == 0);
}

/* Random frames in random states: bounded answers, no crash (ASan). */
static void test_fuzz(void)
{
    uint8_t f[80];
    for (int iter = 0; iter < 60000; iter++) {
        if ((iter & 0x3FF) == 0) {
            setup((iter >> 10) & 1 ? MF1_TYPE_4K : MF1_TYPE_1K, (iter >> 11) & 1 ? UID7 : UID4,
                  (iter >> 11) & 1 ? 7 : 4, (uint32_t)iter, (uint8_t)((iter >> 12) & 1));
        }
        if (PICC.state != ISO14A_PICC_ACTIVE) {
            if (!activate(true)) { CHECK(false); break; }
            if (rnd() & 1) (void)auth((uint8_t)(rnd() & 1), (uint8_t)(rnd() & 63), KFF);
        }
        uint32_t nbits;
        uint32_t k = rnd() % 4;
        if (k == 0) nbits = 1 + rnd() % 200;
        else if (k == 1) nbits = 9 * (1 + rnd() % 20);
        else if (k == 2) nbits = 36;
        else nbits = 72;
        for (size_t i = 0; i < sizeof f; i++) f[i] = (uint8_t)rnd();
        picc_rx(f, nbits);
        CHECK(R.nbits <= MF1_EMUL_TX_MIN_BITS);
        CHECK(EMU.state <= MF1_EMUL_VALUE_DATA);
        if (R.nbits && nbits != 7) CHECK(R.fdt_n == 9 && !R.fixed_n);
        R_AUTHED = false;   /* reader lost track: next round re-activates */
        if (rnd() % 4 == 0) iso14a_picc_reset(&PICC);
    }
}

/* Optional darkside NACK (mf1_emul_t.darkside_nack): a {nr}{ar} whose 8
 * encrypted parities are right but whose ar is wrong is answered with the
 * encrypted NACK 0x5 (the 4 keystream bits after {nr}{ar}), then IDLE; a
 * parity error stays silent; off (default) = silent (test_wrong_key). */
static void test_darkside_nack(void)
{
    for (int variant = 0; variant < 3; variant++) {   /* 0: wrong ar, 1: + parity error, 2: right */
        setup(MF1_TYPE_1K, UID7, 7, 0xDA5C0000u + (uint32_t)variant, 0);
        EMU.darkside_nack = true;
        CHECK(activate(true));
        send_clear_cmd(0x60, 1);
        uint8_t d[4];
        CHECK(R.nbits == 36 && clear_unframe(R.bits, 4, d));
        uint32_t nt = be32(d);
        crypto1_init_key(&RCS, KFF);
        (void)crypto1_word(&RCS, R_UID ^ nt, false);
        uint8_t pt[8], f[16];
        put_be32(pt, 0x0BADC0DEu);
        put_be32(pt + 4, suc(nt, 64) ^ (variant == 2 ? 0u : 0x00010000u));
        uint32_t nb = ref_enc(&RCS, pt, 8, 4, f);
        if (variant == 1)
            f[(9 * 2 + 8) >> 3] ^= (uint8_t)(1u << ((9 * 2 + 8) & 7));   /* parity of byte 2 */
        send_active(f, nb);
        mf1_auth_rec_t rec;
        CHECK(mf1_emul_take_auth(&EMU, &rec) && rec.ok == (variant == 2));
        if (variant == 0) {
            CHECK(R.nbits == 4 && (R.bits[0] & 0xF0) == 0);
            crypto1_t s = RCS;
            CHECK(ref_nib(&s, R.bits[0]) == MF1_NAK_DARKSIDE);
            CHECK(PICC.state == ISO14A_PICC_IDLE && EMU.state == MF1_EMUL_NONE);
        } else if (variant == 1) {
            CHECK(silent() && PICC.state == ISO14A_PICC_IDLE);
        } else {
            uint8_t at[4];
            put_be32(at, suc(nt, 96));
            CHECK(expect_enc(at, 4) && EMU.state == MF1_EMUL_AUTHED);
        }
    }
    /* mf1_emul_init clears the option */
    setup(MF1_TYPE_1K, UID4, 4, 1, 0);
    CHECK(!EMU.darkside_nack);
}

int main(void)
{
    test_geometry();
    test_access_matrix();
    test_large_sector_groups();
    test_donor_basics();
    test_wrong_key();
    test_darkside_nack();
    test_values();
    test_halt();
    test_errors();
    test_deselect();
    test_auth_ring();
    test_nonces();
    test_long_session();
    test_fuzz();
    printf("test_mf1_emul: %d checks, %d failures\n", checks, fails);
    return fails ? 1 : 0;
}
