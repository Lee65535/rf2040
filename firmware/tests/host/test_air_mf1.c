// SPDX-License-Identifier: MIT
/* MIFARE Classic end to end (docs/m2b-design.md §10): the MF1 reader
 * (mf1_reader / mf1_dict over iso14a_pcd) against emulated MF1 tags
 * (iso14a_picc + mf1_emul), in two transports:
 *
 *  1. loopback: an iso14a_pcd_xfer_fn that hands the PCD's framed bits
 *     straight to iso14a_picc_rx of every tag and returns the answer (OR of
 *     several answers, first differing bit = collision). No physical layer,
 *     fast: whole-card walks (every block of 1K/4K x 4B/7B), 1000 random
 *     key / nonce authentications, 1000 wrong-key authentications;
 *  2. virtual air (tests/host/air14a.[ch]): the same transactions through
 *     the real pure decoders in both directions with physical impairments
 *     (drift, pause jitter, split pauses, pause-end probe failures, edge
 *     jitter / drops / noise, PICC FDT skew) and the MF1 answers delayed by
 *     a modelled processing time: the tag-path cost in clk_sys (decode +
 *     crypto1 + encode, measured on the real ELF with the M0+ cycle model of
 *     the clock-ratio audit: READ 31.1k, WRITE data 39.1k clk_sys), i.e.
 *     constant CPU work that takes 2.5x more 1/fc at RF_SYS_PER_FC 10. The
 *     tag engine picks a later FDT n and the reader's MF1_RX_WAIT_NFC
 *     (4096/fc) receive tolerance is exercised at the build's ratio. Fixed
 *     PRNG seeds; deterministic.
 *
 * Expectations are written independently of mf1_card / mf1_emul: geometry,
 * access-condition bytes and their meaning (NXP MF1S50/MF1S70 Tables 7, 8)
 * and value blocks are coded here from the data sheet; the test keeps its
 * own shadow image of each card. Every successful auth is checked against
 * the emulator's auth log (nt, {nr}, {ar}, block, key, nested).
 *
 * Clean-room: written from ISO/IEC 14443-3 and the public NXP data sheets. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "air14a.h"
#include "crypto1.h"
#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_picc.h"
#include "mf1_card.h"
#include "mf1_dict.h"
#include "mf1_emul.h"
#include "mf1_reader.h"
#include "ntag21x.h"
#include "synth14a.h"

static int g_checks, g_fail;
#define CHECK(c)                                                                   \
    do {                                                                           \
        g_checks++;                                                                \
        if (!(c)) {                                                                \
            g_fail++;                                                              \
            if (g_fail <= 40)                                                      \
                printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);              \
        }                                                                          \
    } while (0)

/* Wrong data accepted with RF_OK: must never happen, whatever the channel. */
static int g_silent;

static uint32_t rnd(uint32_t *s) { return synth14a_rand(s); }
static uint32_t urnd(uint32_t *s, uint32_t n) { return n ? rnd(s) % n : 0u; }

/* ------------------------------------------------------------------ */
/* geometry and access conditions, from the data sheets                 */

static uint32_t g_nsectors(uint8_t type) { return type == MF1_TYPE_4K ? 40u : 16u; }
static uint32_t g_first(uint32_t s) { return s < 32u ? 4u * s : 128u + 16u * (s - 32u); }
static uint32_t g_nblk(uint32_t s) { return s < 32u ? 4u : 16u; }
static uint32_t g_trailer(uint32_t s) { return g_first(s) + g_nblk(s) - 1u; }
static uint32_t g_sector(uint32_t b) { return b < 128u ? b / 4u : 32u + (b - 128u) / 16u; }
static bool g_is_trailer(uint32_t b) { return b == g_trailer(g_sector(b)); }
/* access group of a data block: small sectors one block each, large
 * sectors blocks 0-4, 5-9, 10-14 */
static uint32_t g_group(uint32_t b)
{
    const uint32_t s = g_sector(b), off = b - g_first(s);
    return s < 32u ? off : off / 5u;
}

/* access bytes 6..8 from C1C2C3 per group (c[g] = C1<<2 | C2<<1 | C3,
 * g = 0..2 data, 3 trailer), MF1S50 §8.7.1 Figure 10 */
static void acc_bytes(const uint8_t c[4], uint8_t out[3])
{
    uint8_t c1 = 0, c2 = 0, c3 = 0;
    for (int g = 0; g < 4; g++) {
        c1 |= (uint8_t)(((c[g] >> 2) & 1u) << g);
        c2 |= (uint8_t)(((c[g] >> 1) & 1u) << g);
        c3 |= (uint8_t)((c[g] & 1u) << g);
    }
    out[0] = (uint8_t)((((~c2) & 0xFu) << 4) | ((~c1) & 0xFu));
    out[1] = (uint8_t)((c1 << 4) | ((~c3) & 0xFu));
    out[2] = (uint8_t)((c3 << 4) | c2);
}

/* Two sector configurations:
 *  MODE_TRANSPORT: data 000, trailer 001 (FF 07 80): key A does everything;
 *    key B is readable by key A, so key B authenticates but every memory
 *    access is refused (Table 8 footnote [1]).
 *  MODE_KEYB: data group 0 = 110 (value: read A|B, write B, incr B,
 *    decr/transfer/restore A|B), group 1 = 100 (read A|B, write B), group
 *    2 = 000 (everything A|B), trailer 011 (key A: read access bits only;
 *    key B: write key A, access bits, key B; key B never readable). */
enum { MODE_TRANSPORT = 0, MODE_KEYB = 1 };
static const uint8_t c_transport[4] = { 0, 0, 0, 1 };
static const uint8_t c_keyb[4] = { 6, 4, 0, 3 };

/* ------------------------------------------------------------------ */
/* an emulated MF1 card + the test's shadow of it                       */

typedef struct {
    mf1_card_t card;     /* the emulator's image */
    mf1_card_t shadow;   /* expected image */
    mf1_emul_t emul;
    uint8_t    mode[40];
    uint8_t    uid[7], uid_len, type;
} dev_t;

static void rand_uid(uint32_t *s, uint8_t *uid, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        do {
            uid[i] = (uint8_t)rnd(s);
        } while (uid[i] == 0x88u);
    }
}

static void rand_key(uint32_t *s, uint8_t k[6])
{
    for (int i = 0; i < 6; i++) k[i] = (uint8_t)rnd(s);
}

static void set_trailer(mf1_card_t *c, uint32_t sec, const uint8_t ka[6], const uint8_t *cfg,
                        const uint8_t kb[6])
{
    uint8_t *t = c->blocks[g_trailer(sec)];
    memcpy(t, ka, 6);
    acc_bytes(cfg, t + 6);
    t[9] = 0x69u;
    memcpy(t + 10, kb, 6);
}

/* Default card, random keys / modes / data in every sector (sector 0 keeps
 * block 0). uid == NULL: random. */
static void dev_make(dev_t *d, uint8_t type, uint8_t uid_len, const uint8_t *uid, uint32_t *s,
                     uint32_t nonce_seed)
{
    memset(d, 0, sizeof *d);
    d->type = type;
    d->uid_len = uid_len;
    if (uid) memcpy(d->uid, uid, uid_len);
    else rand_uid(s, d->uid, uid_len);
    bool ok = mf1_card_default(&d->card, (mf1_type_t)type, d->uid, uid_len);
    CHECK(ok);
    for (uint32_t sec = 0; sec < g_nsectors(type); sec++) {
        uint8_t ka[6], kb[6];
        rand_key(s, ka);
        rand_key(s, kb);
        d->mode[sec] = (uint8_t)urnd(s, 2);
        set_trailer(&d->card, sec, ka, d->mode[sec] == MODE_KEYB ? c_keyb : c_transport, kb);
        for (uint32_t b = g_first(sec); b < g_trailer(sec); b++) {
            if (b == 0u) continue;
            for (int i = 0; i < 16; i++) d->card.blocks[b][i] = (uint8_t)rnd(s);
        }
    }
    d->shadow = d->card;
    mf1_emul_init(&d->emul, &d->card, nonce_seed);
}

static const uint8_t *key_of(const dev_t *d, uint32_t sec, uint8_t kt)
{
    return d->shadow.blocks[g_trailer(sec)] + (kt ? 10 : 0);
}

/* what a READ returns (the caller checks the read is allowed) */
static void expect_read(const dev_t *d, uint32_t blk, uint8_t kt, uint8_t out[16])
{
    if (!g_is_trailer(blk)) {
        memcpy(out, d->shadow.blocks[blk], 16);
        return;
    }
    const uint32_t sec = g_sector(blk);
    memset(out, 0, 16);   /* key A never readable */
    memcpy(out + 6, d->shadow.blocks[blk] + 6, 4);   /* both modes: access bits readable */
    if (d->mode[sec] == MODE_TRANSPORT && kt == MF1_KEY_A)
        memcpy(out + 10, d->shadow.blocks[blk] + 10, 6);   /* 001: key B read by key A */
}

/* memory access at all with this key (transport + key B: refused) */
static bool may_access(const dev_t *d, uint32_t sec, uint8_t kt)
{
    return !(d->mode[sec] == MODE_TRANSPORT && kt == MF1_KEY_B);
}

static bool may_write(const dev_t *d, uint32_t blk, uint8_t kt)
{
    const uint32_t sec = g_sector(blk);
    if (blk == 0u || g_is_trailer(blk) || !may_access(d, sec, kt)) return false;
    if (d->mode[sec] == MODE_TRANSPORT) return true;
    return g_group(blk) == 2u || kt == MF1_KEY_B;
}

/* incr (and decr/transfer/restore) allowed */
static bool may_value(const dev_t *d, uint32_t blk, uint8_t kt, bool incr)
{
    const uint32_t sec = g_sector(blk);
    if (blk == 0u || g_is_trailer(blk) || !may_access(d, sec, kt)) return false;
    if (d->mode[sec] == MODE_TRANSPORT) return true;
    switch (g_group(blk)) {
    case 0: return incr ? kt == MF1_KEY_B : true;
    case 2: return true;
    default: return false;
    }
}

/* the key the test authenticates with by default for a sector */
static uint8_t usable_key(const dev_t *d, uint32_t sec, uint32_t *s)
{
    return d->mode[sec] == MODE_TRANSPORT ? MF1_KEY_A : (uint8_t)urnd(s, 2);
}

static void value_block(uint8_t b[16], int32_t v, uint8_t addr)
{
    const uint32_t u = (uint32_t)v;
    for (int i = 0; i < 4; i++) {
        b[i] = (uint8_t)(u >> (8 * i));
        b[4 + i] = (uint8_t)~b[i];
        b[8 + i] = b[i];
    }
    b[12] = addr;
    b[13] = (uint8_t)~addr;
    b[14] = addr;
    b[15] = (uint8_t)~addr;
}

static uint8_t atqa0_of(const dev_t *d)
{
    return (uint8_t)((d->type == MF1_TYPE_4K ? 0x02u : 0x04u) | (d->uid_len == 7 ? 0x40u : 0x00u));
}

static void dev_picc_cfg(dev_t *d, iso14a_picc_cfg_t *cfg)
{
    mf1_emul_picc_cfg(&d->emul, cfg);
}

/* ------------------------------------------------------------------ */
/* loopback transport                                                   */

typedef struct {
    iso14a_picc_t picc[4];
    uint32_t      n;
    bool          present[4];
    uint32_t      xfers;
    uint32_t      nack4;   /* 4-bit answers to a 72-bit frame ({nr}{ar} NACKs) */
} loop_t;

static uint8_t getbit(const uint8_t *b, uint32_t i) { return (uint8_t)((b[i >> 3] >> (i & 7u)) & 1u); }

static rf_status_t loop_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    loop_t *L = ctx;
    L->xfers++;
    rx->nbits = 0;
    rx->coll_bit = -1;
    static iso14a_picc_resp_t resp[4];
    uint32_t na = 0, idx[4];
    for (uint32_t k = 0; k < L->n; k++) {
        if (!L->present[k]) continue;
        iso14a_picc_rx(&L->picc[k], tx->bits, tx->nbits, RF_OK, &resp[k]);
        if (resp[k].nbits != 0u) idx[na++] = k;
    }
    if (tx->rx_max_bits == 0u) return RF_OK;
    if (na == 0u) return RF_NORESP;
    if (tx->nbits == 72u && na == 1u && resp[idx[0]].nbits == 4u) L->nack4++;
    uint32_t nb = 0;
    for (uint32_t j = 0; j < na; j++)
        if (resp[idx[j]].nbits > nb) nb = resp[idx[j]].nbits;
    if (nb > tx->rx_max_bits || nb > rx->max_bits) return RF_OVERFLOW;
    memset(rx->bits, 0, (rx->max_bits + 7u) / 8u);
    for (uint32_t i = 0; i < nb; i++) {
        uint8_t or = 0, seen0 = 0, seen1 = 0;
        for (uint32_t j = 0; j < na; j++) {
            const iso14a_picc_resp_t *r = &resp[idx[j]];
            if (i >= r->nbits) { seen0 = 1; continue; }   /* shorter answer: no modulation */
            const uint8_t b = getbit(r->bits, i);
            or |= b;
            if (b) seen1 = 1; else seen0 = 1;
        }
        if (or) rx->bits[i >> 3] |= (uint8_t)(1u << (i & 7u));
        if (seen0 && seen1 && rx->coll_bit < 0) rx->coll_bit = (int32_t)i;
    }
    rx->nbits = nb;
    return rx->coll_bit >= 0 ? RF_COLLISION : RF_OK;
}

/* ------------------------------------------------------------------ */
/* session helpers (shared by both transports)                          */

typedef struct {
    iso14a_pcd_t  pcd;
    iso14a_card_t card;
    mf1_reader_t  r;
    air14a_t     *air;   /* NULL for loopback */
} ses_t;

#define STEP(cond, ...)                              \
    do {                                             \
        if (!(cond)) {                               \
            snprintf(why, wn, __VA_ARGS__);          \
            return false;                            \
        }                                            \
    } while (0)
/* a check on data returned with RF_OK: a failure is silent corruption */
#define DATA(cond, ...)                              \
    do {                                             \
        if (!(cond)) {                               \
            g_silent++;                              \
            snprintf(why, wn, __VA_ARGS__);          \
            return false;                            \
        }                                            \
    } while (0)

static bool activate(ses_t *S, const dev_t *d, bool wupa, char *why, size_t wn)
{
    rf_status_t st = iso14a_pcd_activate(&S->pcd, wupa, &S->card);
    STEP(st == RF_OK, "%s activate: %s", wupa ? "WUPA" : "REQA", rf_status_str(st));
    if (d) {
        DATA(S->card.uid_len == d->uid_len && memcmp(S->card.uid, d->uid, d->uid_len) == 0, "uid");
        DATA(S->card.atqa[0] == atqa0_of(d) && S->card.atqa[1] == 0x00, "atqa %02x %02x",
             S->card.atqa[0], S->card.atqa[1]);
        DATA(S->card.sak == (d->type == MF1_TYPE_4K ? 0x18 : 0x08), "sak %02x", S->card.sak);
    }
    const uint32_t nr = S->r.nr;
    mf1_reader_init(&S->r, &S->pcd, &S->card);
    if (nr) S->r.nr = nr;   /* keep the reader nonce sequence going */
    return true;
}

/* the emulator logged exactly one auth since the last drain and it matches
 * the reader's trace */
static bool log_check(dev_t *d, const ses_t *S, uint32_t blk, uint8_t kt, bool ok, char *why,
                      size_t wn)
{
    mf1_auth_rec_t rec, extra;
    STEP(mf1_emul_take_auth(&d->emul, &rec), "auth log empty");
    STEP(!mf1_emul_take_auth(&d->emul, &extra), "auth log: more than one record");
    DATA(rec.nt == S->r.last.nt, "log nt %08x vs reader %08x", rec.nt, S->r.last.nt);
    DATA(rec.nr_enc == S->r.last.nr_enc && rec.ar_enc == S->r.last.ar_enc, "log nr/ar");
    DATA(rec.block == blk && rec.keytype == kt, "log block/key");
    DATA(rec.nested == S->r.last.nested, "log nested");
    DATA(rec.ok == ok, "log ok %d", rec.ok);
    return true;
}

static void log_drain(dev_t *d)
{
    mf1_auth_rec_t rec;
    while (mf1_emul_take_auth(&d->emul, &rec)) {}
}

static bool auth(ses_t *S, dev_t *d, uint32_t blk, uint8_t kt, const uint8_t key[6], char *why,
                 size_t wn)
{
    const bool nested = S->r.authed;
    rf_status_t st = mf1_reader_auth(&S->r, (uint8_t)blk, kt, key);
    STEP(st == RF_OK, "%s auth blk %u key %c: %s", nested ? "nested" : "first", blk, kt ? 'B' : 'A',
         rf_status_str(st));
    DATA(S->r.last.nested == nested, "trace nested");
    DATA(S->r.last.nt == d->emul.nt, "reader nt %08x vs card %08x", S->r.last.nt, d->emul.nt);
    return log_check(d, S, blk, kt, true, why, wn);
}

static bool read_check(ses_t *S, const dev_t *d, uint32_t blk, uint8_t kt, char *why, size_t wn)
{
    uint8_t out[16], exp[16];
    rf_status_t st = mf1_reader_read(&S->r, (uint8_t)blk, out);
    STEP(st == RF_OK, "READ %u: %s", blk, rf_status_str(st));
    expect_read(d, blk, kt, exp);
    if (memcmp(out, exp, 16) != 0 && g_silent < 3) {
        printf("    READ %u (key %c, sector mode %u) got/expected:\n     ", blk, kt ? 'B' : 'A',
               d->mode[g_sector(blk)]);
        for (int i = 0; i < 16; i++) printf(" %02x", out[i]);
        printf("\n     ");
        for (int i = 0; i < 16; i++) printf(" %02x", exp[i]);
        printf("\n");
    }
    DATA(memcmp(out, exp, 16) == 0, "READ %u data", blk);
    return true;
}

static bool write_block(ses_t *S, dev_t *d, uint32_t blk, const uint8_t data[16], char *why,
                        size_t wn)
{
    rf_status_t st = mf1_reader_write(&S->r, (uint8_t)blk, data);
    STEP(st == RF_OK, "WRITE %u: %s", blk, rf_status_str(st));
    memcpy(d->shadow.blocks[blk], data, 16);
    DATA(memcmp(d->card.blocks[blk], data, 16) == 0, "WRITE %u not stored", blk);
    return true;
}

/* Authenticate into sec (first or nested), read every block, write a
 * random writable block and read it back, run the value operations where
 * allowed. */
static bool sector_work(ses_t *S, dev_t *d, uint32_t sec, uint8_t kt, uint32_t *rs, bool values,
                        char *why, size_t wn)
{
    const uint32_t f = g_first(sec), t = g_trailer(sec);
    const uint32_t ablk = f + urnd(rs, g_nblk(sec));   /* any block of the sector */
    if (!auth(S, d, ablk, kt, key_of(d, sec, kt), why, wn)) return false;
    for (uint32_t b = f; b <= t; b++)
        if (!read_check(S, d, b, kt, why, wn)) return false;

    uint32_t cand[16], nc = 0;
    for (uint32_t b = f; b < t; b++)
        if (may_write(d, b, kt)) cand[nc++] = b;
    if (nc) {
        uint32_t b = cand[urnd(rs, nc)];
        uint8_t data[16];
        for (int i = 0; i < 16; i++) data[i] = (uint8_t)rnd(rs);
        if (!write_block(S, d, b, data, why, wn)) return false;
        if (!read_check(S, d, b, kt, why, wn)) return false;
    }
    if (!values) return true;

    /* value block v (write + incr + decr allowed), transfer target tg */
    nc = 0;
    for (uint32_t b = f; b < t; b++)
        if (may_write(d, b, kt) && may_value(d, b, kt, true)) cand[nc++] = b;
    if (!nc) return true;
    const uint32_t v = cand[urnd(rs, nc)];
    nc = 0;
    for (uint32_t b = f; b < t; b++)
        if (may_value(d, b, kt, false)) cand[nc++] = b;
    const uint32_t tg = cand[urnd(rs, nc)];
    const int32_t v0 = (int32_t)(rnd(rs) & 0x7FFFFFu) - 0x400000;
    const int32_t x1 = (int32_t)urnd(rs, 100000u), x2 = (int32_t)urnd(rs, 100000u);
    const uint8_t addr = (uint8_t)rnd(rs);
    uint8_t blk[16];
    value_block(blk, v0, addr);
    if (!write_block(S, d, v, blk, why, wn)) return false;
    rf_status_t st = mf1_reader_value(&S->r, MF1_CMD_INCREMENT, (uint8_t)v, x1);
    STEP(st == RF_OK, "INCR %u: %s", v, rf_status_str(st));
    st = mf1_reader_transfer(&S->r, (uint8_t)tg);
    STEP(st == RF_OK, "TRANSFER %u: %s", tg, rf_status_str(st));
    value_block(d->shadow.blocks[tg], v0 + x1, addr);
    if (!read_check(S, d, tg, kt, why, wn)) return false;
    st = mf1_reader_value(&S->r, MF1_CMD_DECREMENT, (uint8_t)v, x2);
    STEP(st == RF_OK, "DECR %u: %s", v, rf_status_str(st));
    st = mf1_reader_transfer(&S->r, (uint8_t)v);
    STEP(st == RF_OK, "TRANSFER %u: %s", v, rf_status_str(st));
    value_block(d->shadow.blocks[v], (tg == v ? v0 + x1 : v0) - x2, addr);
    if (!read_check(S, d, v, kt, why, wn)) return false;
    st = mf1_reader_value(&S->r, MF1_CMD_RESTORE, (uint8_t)tg, 0);
    STEP(st == RF_OK, "RESTORE %u: %s", tg, rf_status_str(st));
    st = mf1_reader_transfer(&S->r, (uint8_t)v);
    STEP(st == RF_OK, "TRANSFER %u: %s", v, rf_status_str(st));
    memcpy(d->shadow.blocks[v], d->shadow.blocks[tg], 16);
    return read_check(S, d, v, kt, why, wn);
}

/* a refused operation: RF_NAK, the reader drops the session, the card
 * goes IDLE, or HALT when the session was woken from HALT (ISO/IEC
 * 14443-3 ACTIVE*): re-activated with WUPA */
static bool expect_nak_then_reactivate(ses_t *S, const dev_t *d, rf_status_t st, const char *what,
                                       char *why, size_t wn)
{
    /* accepted (RF_OK) = silent; any other non-NAK status (a channel error
     * on a noisy tier: COLLISION, FRAMEERR, NORESP) is a detected failure */
    DATA(st != RF_OK, "%s: expected NAK, got OK", what);
    STEP(st == RF_NAK, "%s: expected NAK, got %s", what, rf_status_str(st));
    DATA(!S->r.authed, "%s: still authed after NAK", what);
    return activate(S, d, true, why, wn);
}

static uint32_t pick_sector(const dev_t *d, uint32_t *rs, int mode, bool large)
{
    const uint32_t n = g_nsectors(d->type);
    for (int i = 0; i < 400; i++) {
        uint32_t s = large && n > 32u ? 32u + urnd(rs, 8) : urnd(rs, n);
        if (mode < 0 || d->mode[s] == (uint8_t)mode) return s;
    }
    return 0xFFFFFFFFu;
}

/* The full single-card session (both transports). The card is in the field
 * and IDLE; dict_sec's key A is mf1_dict_default_keys[dict_idx]. */
static bool full_session(ses_t *S, dev_t *d, uint32_t *rs, uint32_t dict_sec, uint32_t dict_idx,
                         char *why, size_t wn)
{
    log_drain(d);
    if (!activate(S, d, false, why, wn)) return false;

    /* first auth + nested into two more sectors (4K: one large sector) */
    uint32_t s1 = pick_sector(d, rs, -1, false);
    if (!sector_work(S, d, s1, usable_key(d, s1, rs), rs, true, why, wn)) return false;
    uint32_t s2 = pick_sector(d, rs, -1, d->type == MF1_TYPE_4K);
    if (!sector_work(S, d, s2, usable_key(d, s2, rs), rs, true, why, wn)) return false;
    uint32_t s3 = pick_sector(d, rs, -1, false);
    if (!sector_work(S, d, s3, usable_key(d, s3, rs), rs, false, why, wn)) return false;

    /* trailer rewrite (transport sector, key A): new keys, then a nested
     * auth with the new key A and the masked trailer read back */
    uint32_t st4 = pick_sector(d, rs, MODE_TRANSPORT, false);
    if (st4 != 0xFFFFFFFFu && st4 != dict_sec) {
        if (!auth(S, d, g_first(st4), MF1_KEY_A, key_of(d, st4, MF1_KEY_A), why, wn)) return false;
        uint8_t nt[16];
        rand_key(rs, nt);
        memcpy(nt + 6, d->shadow.blocks[g_trailer(st4)] + 6, 4);
        rand_key(rs, nt + 10);
        if (!write_block(S, d, g_trailer(st4), nt, why, wn)) return false;
        if (!auth(S, d, g_trailer(st4), MF1_KEY_A, nt, why, wn)) return false;
        if (!read_check(S, d, g_trailer(st4), MF1_KEY_A, why, wn)) return false;
    }

    /* encrypted HALT; REQA silent; WUPA wakes */
    rf_status_t st = mf1_reader_halt(&S->r);
    STEP(st == RF_OK, "HALT: %s", rf_status_str(st));
    uint8_t atqa[2];
    st = iso14a_pcd_request(&S->pcd, false, atqa);
    STEP(st == RF_NORESP, "REQA after HALT: %s", rf_status_str(st));
    if (!activate(S, d, true, why, wn)) return false;

    /* wrong key: RF_AUTHERR, the card logged the attempt as not ok */
    {
        uint32_t ws = pick_sector(d, rs, -1, false);
        uint8_t kt = usable_key(d, ws, rs), wk[6];
        memcpy(wk, key_of(d, ws, kt), 6);
        wk[urnd(rs, 6)] ^= (uint8_t)(1u + urnd(rs, 255));
        st = mf1_reader_auth(&S->r, (uint8_t)g_first(ws), kt, wk);
        STEP(st == RF_AUTHERR, "wrong key: %s", rf_status_str(st));
        if (!log_check(d, S, g_first(ws), kt, false, why, wn)) return false;
    }

    /* dictionary: first FFFFFFFFFFFF fails, the dictionary finds the key.
     * The session came from HALT (WUPA above), so the failed auth sent the
     * card back to HALT: REQA stays silent, WUPA wakes it. */
    {
        uint8_t atqa[2];
        st = iso14a_pcd_request(&S->pcd, false, atqa);
        STEP(st == RF_NORESP, "REQA after a failed auth from HALT: %s", rf_status_str(st));
    }
    if (!activate(S, d, true, why, wn)) return false;
    st = mf1_reader_auth(&S->r, (uint8_t)g_trailer(dict_sec), MF1_KEY_A, mf1_dict_default_keys[0]);
    STEP(st == RF_AUTHERR, "dict pre-auth: %s", rf_status_str(st));
    log_drain(d);
    if (!activate(S, d, true, why, wn)) return false;
    uint32_t found = 0xFFFFFFFFu;
    st = mf1_dict_check(&S->pcd, &S->card, (uint8_t)g_trailer(dict_sec), MF1_KEY_A,
                        mf1_dict_default_keys, mf1_dict_default_nkeys, &found);
    STEP(st == RF_OK, "dict: %s", rf_status_str(st));
    DATA(found == dict_idx, "dict found %u, expected %u", found, dict_idx);
    {
        mf1_auth_rec_t rec, last = { 0 };
        uint32_t nrec = 0, nok = 0;
        while (mf1_emul_take_auth(&d->emul, &rec)) {
            nrec++;
            nok += rec.ok;
            last = rec;
        }
        const uint32_t want = dict_idx + 1u < MF1_EMUL_AUTH_LOG ? dict_idx + 1u : MF1_EMUL_AUTH_LOG;
        DATA(nrec == want && nok == 1u && last.ok && last.block == g_trailer(dict_sec),
             "dict auth log: %u records, %u ok", nrec, nok);
    }
    /* the card is authenticated by the dictionary's private reader: a clear
     * HLTA releases it */
    st = iso14a_pcd_hlta(&S->pcd);
    STEP(st == RF_OK, "HLTA after dict: %s", rf_status_str(st));
    if (!activate(S, d, true, why, wn)) return false;
    if (!sector_work(S, d, dict_sec, MF1_KEY_A, rs, false, why, wn)) return false;

    /* refusals: key B on a transport sector authenticates, memory refused;
     * key A write into a key-B-only group */
    uint32_t sx = pick_sector(d, rs, MODE_TRANSPORT, false);
    if (sx != 0xFFFFFFFFu) {
        if (!auth(S, d, g_first(sx), MF1_KEY_B, key_of(d, sx, MF1_KEY_B), why, wn)) return false;
        uint8_t out[16];
        st = mf1_reader_read(&S->r, (uint8_t)g_first(sx), out);
        if (!expect_nak_then_reactivate(S, d, st, "READ with readable key B", why, wn)) return false;
    }
    sx = pick_sector(d, rs, MODE_KEYB, false);
    if (sx != 0xFFFFFFFFu) {
        if (!auth(S, d, g_first(sx), MF1_KEY_A, key_of(d, sx, MF1_KEY_A), why, wn)) return false;
        uint8_t data[16] = { 0 };
        st = mf1_reader_write(&S->r, (uint8_t)(g_first(sx) + 1u), data);   /* group 1: write B */
        if (!expect_nak_then_reactivate(S, d, st, "WRITE group 1 with key A", why, wn)) return false;
    }

    /* final: every block of a random sector once more, then HALT */
    uint32_t sf = pick_sector(d, rs, -1, false);
    if (!sector_work(S, d, sf, usable_key(d, sf, rs), rs, false, why, wn)) return false;
    st = mf1_reader_halt(&S->r);
    STEP(st == RF_OK, "final HALT: %s", rf_status_str(st));
    /* the emulator's image equals the shadow */
    DATA(memcmp(d->card.blocks, d->shadow.blocks, (size_t)(d->type == MF1_TYPE_4K ? 256 : 64) * 16u) == 0,
         "card image differs from the shadow");
    return true;
}

/* dict sector: transport mode, key A from the default list (index >= 1) */
static void dev_dict_setup(dev_t *d, uint32_t *rs, uint32_t *sec, uint32_t *idx)
{
    *sec = 1u + urnd(rs, g_nsectors(d->type) - 1u);
    *idx = 1u + urnd(rs, mf1_dict_default_nkeys - 1u);
    uint8_t kb[6];
    rand_key(rs, kb);
    d->mode[*sec] = MODE_TRANSPORT;
    set_trailer(&d->card, *sec, mf1_dict_default_keys[*idx], c_transport, kb);
    memcpy(d->shadow.blocks[g_trailer(*sec)], d->card.blocks[g_trailer(*sec)], 16);
}

static const char *type_name(uint8_t type, uint8_t len)
{
    return type == MF1_TYPE_4K ? (len == 4 ? "4K 4B" : "4K 7B") : (len == 4 ? "1K 4B" : "1K 7B");
}

/* ------------------------------------------------------------------ */
/* 1. loopback                                                          */

static dev_t g_dev[4];

static void loop_one(loop_t *L, ses_t *S, uint32_t ntags)
{
    memset(L, 0, sizeof *L);
    L->n = ntags;
    memset(S, 0, sizeof *S);
    S->pcd.xfer = loop_xfer;
    S->pcd.ctx = L;
}

static void loop_add(loop_t *L, uint32_t k, dev_t *d)
{
    iso14a_picc_cfg_t cfg;
    dev_picc_cfg(d, &cfg);
    CHECK(iso14a_picc_init(&L->picc[k], &cfg));
    L->present[k] = true;
}

static void test_loop_sessions(void)
{
    printf("loopback: full sessions (first/nested auth, every block of a sector, WRITE,\n"
           "  INCR/DECR/RESTORE/TRANSFER, trailer rewrite, HALT/WUPA, wrong key, dictionary,\n"
           "  refusals) on 1K/4K x 4B/7B:\n");
    static loop_t L;
    for (int ty = 0; ty < 4; ty++) {
        const uint8_t type = (uint8_t)(ty >> 1), len = (ty & 1) ? 7 : 4;
        int pass = 0, total = 0;
        char first[256] = "";
        uint32_t xfers = 0;
        for (int i = 0; i < 400; i++) {
            uint32_t s = 0x4C000000u + (uint32_t)(ty * 10000 + i);
            ses_t S;
            loop_one(&L, &S, 1);
            dev_make(&g_dev[0], type, len, NULL, &s, rnd(&s));
            uint32_t dsec, didx;
            dev_dict_setup(&g_dev[0], &s, &dsec, &didx);
            loop_add(&L, 0, &g_dev[0]);
            S.r.nr = rnd(&s) | 1u;
            char why[200] = "";
            bool ok = full_session(&S, &g_dev[0], &s, dsec, didx, why, sizeof why);
            total++;
            if (ok) pass++;
            else if (!first[0]) snprintf(first, sizeof first, "#%d: %s", i, why);
            xfers += L.xfers;
        }
        printf("  [%s] %d/%d sessions pass, %u transfers%s%s\n", type_name(type, len), pass, total,
               xfers, first[0] ? "; first failure: " : "", first);
        CHECK(pass == total);
    }
}

/* Whole card: every sector by nested auth (alternating keys where usable),
 * every block read, every writable data block written and read back. */
static void test_loop_walk(void)
{
    printf("loopback: whole-card walk (every sector, every block read, every writable block written):\n");
    static loop_t L;
    for (int ty = 0; ty < 4; ty++) {
        const uint8_t type = (uint8_t)(ty >> 1), len = (ty & 1) ? 7 : 4;
        int pass = 0, total = 0;
        char first[256] = "";
        for (int i = 0; i < 25; i++) {
            uint32_t s = 0x3A1C0000u + (uint32_t)(ty * 1000 + i);
            ses_t S;
            loop_one(&L, &S, 1);
            dev_t *d = &g_dev[0];
            dev_make(d, type, len, NULL, &s, rnd(&s));
            loop_add(&L, 0, d);
            char why[200] = "";
            bool ok = activate(&S, d, false, why, sizeof why);
            log_drain(d);
            for (uint32_t sec = 0; ok && sec < g_nsectors(type); sec++) {
                const uint8_t kt = usable_key(d, sec, &s);
                ok = auth(&S, d, g_trailer(sec), kt, key_of(d, sec, kt), why, sizeof why);
                for (uint32_t b = g_first(sec); ok && b <= g_trailer(sec); b++)
                    ok = read_check(&S, d, b, kt, why, sizeof why);
                for (uint32_t b = g_first(sec); ok && b < g_trailer(sec); b++) {
                    if (!may_write(d, b, kt)) continue;
                    uint8_t data[16];
                    for (int k = 0; k < 16; k++) data[k] = (uint8_t)rnd(&s);
                    ok = write_block(&S, d, b, data, why, sizeof why) &&
                         read_check(&S, d, b, kt, why, sizeof why);
                }
            }
            if (ok) {
                rf_status_t st = mf1_reader_halt(&S.r);
                ok = st == RF_OK;
                if (!ok) snprintf(why, sizeof why, "HALT %s", rf_status_str(st));
            }
            CHECK(memcmp(d->card.blocks, d->shadow.blocks, sizeof d->card.blocks) == 0);
            total++;
            if (ok) pass++;
            else if (!first[0]) snprintf(first, sizeof first, "#%d: %s", i, why);
        }
        printf("  [%s] %d/%d walks pass%s%s\n", type_name(type, len), pass, total,
               first[0] ? "; first failure: " : "", first);
        CHECK(pass == total);
    }
}

/* 1000 random keys / card nonces / reader nonces: first auth + READ, then
 * a nested auth into another sector + READ; and 1000 wrong keys. */
static void test_loop_random_keys(void)
{
    static loop_t L;
    int ok_auth = 0, ok_wrong = 0;
    char first[256] = "";
    for (int i = 0; i < 1000; i++) {
        uint32_t s = 0x6B3E0000u + (uint32_t)i;
        const uint8_t type = (uint8_t)urnd(&s, 2), len = urnd(&s, 2) ? 7 : 4;
        ses_t S;
        loop_one(&L, &S, 1);
        dev_t *d = &g_dev[0];
        dev_make(d, type, len, NULL, &s, rnd(&s));
        loop_add(&L, 0, d);
        S.r.nr = rnd(&s) | 1u;
        char why[200] = "";
        bool ok = activate(&S, d, false, why, sizeof why);
        log_drain(d);
        uint32_t s1 = urnd(&s, g_nsectors(type)), s2 = urnd(&s, g_nsectors(type));
        uint8_t k1 = usable_key(d, s1, &s), k2 = usable_key(d, s2, &s);
        ok = ok && auth(&S, d, g_first(s1), k1, key_of(d, s1, k1), why, sizeof why) &&
             read_check(&S, d, g_trailer(s1), k1, why, sizeof why) &&
             auth(&S, d, g_trailer(s2), k2, key_of(d, s2, k2), why, sizeof why) &&
             read_check(&S, d, g_first(s2) + 1u, k2, why, sizeof why);
        if (ok) ok_auth++;
        else if (!first[0]) snprintf(first, sizeof first, "right key #%d: %s", i, why);

        /* wrong key (one random bit flipped), first or nested */
        if (urnd(&s, 2)) {
            ok = activate(&S, d, true, why, sizeof why);
        } else {
            ok = true;   /* still authed from above (if it passed): nested */
        }
        uint8_t wk[6];
        memcpy(wk, key_of(d, s1, k1), 6);
        const uint32_t bit = urnd(&s, 48);
        wk[bit >> 3] ^= (uint8_t)(1u << (bit & 7u));
        const bool nested = S.r.authed;
        rf_status_t st = mf1_reader_auth(&S.r, (uint8_t)g_first(s1), k1, wk);
        /* first auth: no {at} -> RF_AUTHERR; nested: the decrypted nt
         * almost always fails its parity (mf1_reader.h) -> RF_PARITYERR,
         * else RF_AUTHERR */
        if (ok && (st == RF_AUTHERR || (nested && st == RF_PARITYERR))) {
            if (st == RF_AUTHERR && !nested) {
                ok = log_check(d, &S, g_first(s1), k1, false, why, sizeof why);
            } else if (st == RF_AUTHERR) {
                /* nested: the reader's "nt" is decrypted with the wrong key,
                 * the card logs the real one */
                mf1_auth_rec_t rec;
                ok = mf1_emul_take_auth(&d->emul, &rec) && rec.nested && !rec.ok &&
                     rec.nt == d->emul.nt && rec.nr_enc == S.r.last.nr_enc &&
                     rec.ar_enc == S.r.last.ar_enc && !mf1_emul_take_auth(&d->emul, &rec);
                if (!ok) snprintf(why, sizeof why, "nested wrong key: auth log");
            } else {
                mf1_auth_rec_t rec;   /* nothing was sent after the nested nt */
                ok = !mf1_emul_take_auth(&d->emul, &rec);
                if (!ok) snprintf(why, sizeof why, "nested wrong key: unexpected auth log");
            }
        } else if (ok) {
            ok = false;
            if (st == RF_OK) g_silent++;
            snprintf(why, sizeof why, "wrong key (%s): %s", nested ? "nested" : "first", rf_status_str(st));
        }
        CHECK(!S.r.authed);
        if (ok) ok_wrong++;
        else if (!first[0]) snprintf(first, sizeof first, "wrong key #%d: %s", i, why);
    }
    printf("loopback: 1000 random keys/nonces: %d/1000 right-key auth+nested+READ, "
           "%d/1000 wrong keys rejected%s%s\n",
           ok_auth, ok_wrong, first[0] ? "; first failure: " : "", first);
    CHECK(ok_auth == 1000 && ok_wrong == 1000);
}

/* nonce capture: get_nt returns the card's nonce sequence */
static void test_loop_get_nt(void)
{
    static loop_t L;
    int pass = 0;
    for (int i = 0; i < 200; i++) {
        uint32_t s = 0x9E770000u + (uint32_t)i;
        ses_t S;
        loop_one(&L, &S, 1);
        dev_t *d = &g_dev[0];
        dev_make(d, MF1_TYPE_1K, 4, NULL, &s, rnd(&s));
        loop_add(&L, 0, d);
        char why[160];
        bool ok = activate(&S, d, false, why, sizeof why);
        uint32_t nt = 0;
        const uint32_t expect = d->emul.nonce_state;
        ok = ok && mf1_reader_get_nt(&S.r, 0, MF1_KEY_A, &nt) == RF_OK && nt == expect;
        /* the card stays in AUTH_SENT: a clear re-AUTH gets the next nonce */
        const uint32_t expect2 = d->emul.nonce_state;
        uint32_t nt2 = 0;
        ok = ok && expect2 != expect && mf1_reader_get_nt(&S.r, 4, MF1_KEY_A, &nt2) == RF_OK &&
             nt2 == expect2 && crypto1_prng_successor(nt, 128) == nt2;
        if (ok) pass++;
    }
    printf("loopback: nonce capture (get_nt x2, LFSR successors): %d/200\n", pass);
    CHECK(pass == 200);
}

/* two MF1 cards in a loopback field: select one, operate, HALT, the other */
static void test_loop_two(void)
{
    static loop_t L;
    int pass = 0;
    char first[256] = "";
    for (int i = 0; i < 200; i++) {
        uint32_t s = 0x7A0B0000u + (uint32_t)i;
        ses_t S;
        loop_one(&L, &S, 2);
        for (int k = 0; k < 2; k++) {
            dev_make(&g_dev[k], (uint8_t)urnd(&s, 2), urnd(&s, 2) ? 7 : 4, NULL, &s, rnd(&s));
            loop_add(&L, (uint32_t)k, &g_dev[k]);
        }
        char why[200] = "";
        bool ok = true, seen[2] = { false, false };
        for (int round = 0; ok && round < 2; round++) {
            ok = activate(&S, NULL, false, why, sizeof why);
            int k = -1;
            for (int j = 0; ok && j < 2; j++)
                if (S.card.uid_len == g_dev[j].uid_len &&
                    memcmp(S.card.uid, g_dev[j].uid, S.card.uid_len) == 0)
                    k = j;
            if (ok && (k < 0 || seen[k])) {
                g_silent++;
                ok = false;
                snprintf(why, sizeof why, "round %d: wrong card selected", round);
            }
            if (!ok) break;
            seen[k] = true;
            dev_t *d = &g_dev[k];
            log_drain(&g_dev[0]);
            log_drain(&g_dev[1]);
            uint32_t sec = pick_sector(d, &s, -1, false);
            ok = sector_work(&S, d, sec, usable_key(d, sec, &s), &s, true, why, sizeof why) &&
                 mf1_reader_halt(&S.r) == RF_OK;
            mf1_auth_rec_t other;   /* the unselected card saw no auth */
            CHECK(!mf1_emul_take_auth(&g_dev[1 - k].emul, &other));
        }
        uint8_t atqa[2];
        ok = ok && iso14a_pcd_request(&S.pcd, false, atqa) == RF_NORESP;
        if (ok) pass++;
        else if (!first[0]) snprintf(first, sizeof first, "#%d: %s", i, why);
    }
    printf("loopback: two MF1 cards in the field: %d/200%s%s\n", pass, first[0] ? "; first failure: " : "", first);
    CHECK(pass == 200);
}


/* Dictionary with two MF1 cards in the field (docs/m2b-design.md §8): card X
 * is selected and HALTed, card Y is selected (REQA) and searched. Every
 * re-activation after a failed key wakes X too (WUPA); the dictionary must
 * stay on Y: never report X's key, never leave X authenticated. keys[0] is
 * wrong for both, keys[1] = X's key A of sector 1, keys[2] = Y's (when
 * y_has_key). */
static bool dict_two_session(ses_t *S, dev_t *dv[2], uint32_t *rs, bool y_has_key, char *why, size_t wn)
{
    uint8_t keys[3][6];
    for (int k = 0; k < 2; k++) log_drain(dv[k]);
    if (!activate(S, NULL, false, why, wn)) return false;
    int x = -1;
    for (int j = 0; j < 2; j++)
        if (S->card.uid_len == dv[j]->uid_len && memcmp(S->card.uid, dv[j]->uid, S->card.uid_len) == 0)
            x = j;
    DATA(x >= 0, "unknown UID selected");
    rf_status_t st = iso14a_pcd_hlta(&S->pcd);
    STEP(st == RF_OK, "HLTA X: %s", rf_status_str(st));
    if (!activate(S, dv[1 - x], false, why, wn)) return false;   /* REQA: Y only */
    dev_t *X = dv[x], *Y = dv[1 - x];
    rand_key(rs, keys[0]);
    memcpy(keys[1], key_of(X, 1, MF1_KEY_A), 6);
    memcpy(keys[2], y_has_key ? key_of(Y, 1, MF1_KEY_A) : keys[0], 6);
    uint32_t found = 0xFFFFFFFFu;
    st = mf1_dict_check(&S->pcd, &S->card, (uint8_t)g_trailer(1), MF1_KEY_A,
                        (const uint8_t (*)[6])keys, y_has_key ? 3u : 2u, &found);
    DATA(S->card.uid_len == Y->uid_len && memcmp(S->card.uid, Y->uid, Y->uid_len) == 0,
         "dict moved to the other card");
    mf1_auth_rec_t rec;
    DATA(!mf1_emul_take_auth(&X->emul, &rec), "dict authenticated the halted card");
    DATA(X->emul.state == MF1_EMUL_NONE, "halted card left in state %u", X->emul.state);
    if (y_has_key) {
        DATA(st == RF_OK && found == 2u, "dict: %s, found %u (want 2)", rf_status_str(st), found);
        uint32_t nrec = 0, nok = 0;
        while (mf1_emul_take_auth(&Y->emul, &rec)) { nrec++; nok += rec.ok; }
        DATA(nrec == 3u && nok == 1u, "Y auth log %u/%u", nrec, nok);
    } else {
        DATA(st == RF_AUTHERR && found == 0xFFFFFFFFu, "dict without Y's key: %s, found %u",
             rf_status_str(st), found);
    }
    if (y_has_key) {
        /* release; both HALTed now: REQA silent, WUPA wakes */
        st = iso14a_pcd_hlta(&S->pcd);
        STEP(st == RF_OK, "HLTA Y: %s", rf_status_str(st));
        uint8_t atqa[2];
        st = iso14a_pcd_request(&S->pcd, false, atqa);
        STEP(st == RF_NORESP, "REQA with both halted: %s", rf_status_str(st));
        return activate(S, NULL, true, why, wn);
    }
    /* the last failed key sent Y to IDLE (it came from IDLE); X is still
     * HALTed: REQA wakes Y only */
    return activate(S, Y, false, why, wn);
}

static void dict_two_devs(uint32_t *s, dev_t *dv[2])
{
    for (int k = 0; k < 2; k++) {
        dev_make(dv[k], (uint8_t)urnd(s, 2), urnd(s, 2) ? 7 : 4, NULL, s, rnd(s));
        uint8_t ka[6], kb[6];
        rand_key(s, ka);
        rand_key(s, kb);
        dv[k]->mode[1] = MODE_TRANSPORT;
        set_trailer(&dv[k]->card, 1, ka, c_transport, kb);
        dv[k]->shadow = dv[k]->card;
    }
}

/* loopback wrapper: tag `idx` leaves the field after `after` transfers */
typedef struct {
    loop_t  *L;
    uint32_t idx, after, n;
} gone_t;

static rf_status_t gone_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx)
{
    gone_t *g = ctx;
    if (g->n++ == g->after) g->L->present[g->idx] = false;
    return loop_xfer(g->L, tx, rx);
}

/* The dictionary against an emulated non-hardened card (darkside_nack):
 * wrong keys whose {nr}{ar} parities happen to be right draw an encrypted
 * NACK (1/256 each); mf1_reader_auth reports RF_AUTHERR for it and the
 * search goes on to the right key. 600 wrong keys, the right one last. */
static void test_loop_dict_nack(void)
{
    static loop_t L;
    static uint8_t keys[601][6];
    int pass = 0;
    uint32_t nacks = 0;
    for (int i = 0; i < 4; i++) {
        uint32_t s = 0xDA5C1000u + (uint32_t)i;
        ses_t S;
        loop_one(&L, &S, 1);
        dev_t *d = &g_dev[0];
        dev_make(d, (uint8_t)(i & 1), (i & 2) ? 7 : 4, NULL, &s, rnd(&s));
        d->emul.darkside_nack = true;
        loop_add(&L, 0, d);
        S.r.nr = rnd(&s) | 1u;
        const uint32_t sec = 1u + urnd(&s, 15u);
        for (int k = 0; k < 600; k++) {
            rand_key(&s, keys[k]);
            if (memcmp(keys[k], key_of(d, sec, MF1_KEY_A), 6) == 0) keys[k][0] ^= 1u;
        }
        memcpy(keys[600], key_of(d, sec, MF1_KEY_A), 6);
        char why[200] = "";
        bool ok = activate(&S, d, false, why, sizeof why);
        uint32_t found = 0xFFFFFFFFu;
        rf_status_t st = mf1_dict_check(&S.pcd, &S.card, (uint8_t)g_first(sec), MF1_KEY_A,
                                        (const uint8_t (*)[6])keys, 601, &found);
        ok = ok && st == RF_OK && found == 600u;
        if (ok) pass++;
        else printf("  dict vs darkside NACK #%d: %s, found %u, %u NACKs\n", i, rf_status_str(st), found, L.nack4);
        nacks += L.nack4;
    }
    printf("loopback: dictionary (600 wrong keys) vs an emulated card that NACKs: %d/4, %u NACKs seen\n",
           pass, nacks);
    CHECK(pass == 4);
    CHECK(nacks >= 4);
}

static void test_loop_dict_two(void)
{
    static loop_t L;
    int pass = 0, total = 0;
    char first[256] = "";
    for (int i = 0; i < 200; i++) {
        uint32_t s = 0xD1C70000u + (uint32_t)i;
        ses_t S;
        loop_one(&L, &S, 2);
        dev_t *dv[2] = { &g_dev[0], &g_dev[1] };
        dict_two_devs(&s, dv);
        for (int k = 0; k < 2; k++) loop_add(&L, (uint32_t)k, dv[k]);
        S.r.nr = rnd(&s) | 1u;
        char why[200] = "";
        bool ok = dict_two_session(&S, dv, &s, (i & 3) != 3, why, sizeof why);
        total++;
        if (ok) pass++;
        else if (!first[0]) snprintf(first, sizeof first, "#%d: %s", i, why);
    }
    printf("loopback: dictionary on one of two MF1 cards (other HALTed): %d/%d%s%s\n", pass, total,
           first[0] ? "; first failure: " : "", first);
    CHECK(pass == total);

    /* the searched card leaves the field after the first wrong key: the
     * re-select finds nobody (RF_NORESP); the HALTed card, whose key is
     * next in the list, is never authenticated */
    int gpass = 0;
    for (int i = 0; i < 50; i++) {
        uint32_t s = 0xD1C70F00u + (uint32_t)i;
        ses_t S;
        loop_one(&L, &S, 2);
        dev_t *dv[2] = { &g_dev[0], &g_dev[1] };
        dict_two_devs(&s, dv);
        for (int k = 0; k < 2; k++) loop_add(&L, (uint32_t)k, dv[k]);
        char why[200] = "";
        bool ok = activate(&S, NULL, false, why, sizeof why);
        int x = (ok && S.card.uid_len == dv[0]->uid_len &&
                 memcmp(S.card.uid, dv[0]->uid, S.card.uid_len) == 0) ? 0 : 1;
        ok = ok && iso14a_pcd_hlta(&S.pcd) == RF_OK && activate(&S, dv[1 - x], false, why, sizeof why);
        uint8_t keys[2][6];
        rand_key(&s, keys[0]);
        memcpy(keys[1], key_of(dv[x], 1, MF1_KEY_A), 6);
        gone_t g = { &L, (uint32_t)(1 - x), 2u, 0u };   /* after AUTH + {nr}{ar} */
        iso14a_pcd_t gp = { gone_xfer, &g };
        uint32_t found = 0xFFFFFFFFu;
        mf1_auth_rec_t rec;
        log_drain(dv[x]);
        rf_status_t st = mf1_dict_check(&gp, &S.card, (uint8_t)g_trailer(1), MF1_KEY_A,
                                        (const uint8_t (*)[6])keys, 2, &found);
        ok = ok && st == RF_NORESP && found == 0xFFFFFFFFu && !mf1_emul_take_auth(&dv[x]->emul, &rec) &&
             dv[x]->emul.state == MF1_EMUL_NONE && S.card.uid_len == dv[1 - x]->uid_len &&
             memcmp(S.card.uid, dv[1 - x]->uid, S.card.uid_len) == 0;
        if (!ok && st == RF_OK) g_silent++;
        if (ok) gpass++;
        else if (!first[0]) snprintf(first, sizeof first, "gone #%d: dict %s, found %u", i, rf_status_str(st), found);
    }
    printf("loopback: dictionary, searched card leaves the field: %d/50%s%s\n", gpass,
           first[0] ? "; first failure: " : "", first);
    CHECK(gpass == 50);
}

/* ------------------------------------------------------------------ */
/* 2. virtual air                                                       */

typedef struct {
    const char  *name;
    air14a_cfg_t c;
    int32_t      ppm;
    double       skew;
    int          level;   /* 0: must be perfect; 1: >= 85 %; 2: >= 60 % of the sessions */
} tier_t;

static air14a_cfg_t cfg_clean(void)
{
    air14a_cfg_t c;
    memset(&c, 0, sizeof c);
    c.edge_phase_nfc = -1.0;
    c.gap_rand_nfc = 3000;
    return c;
}

static tier_t g_tiers[8];
static int    g_ntiers;

static void tiers_init(void)
{
    tier_t *t;
    t = &g_tiers[g_ntiers++];
    t->name = "clean (drift +-300 ppm only)";
    t->c = cfg_clean();
    t->ppm = 300;
    t = &g_tiers[g_ntiers++];
    t->name = "nominal: pause jit 10 split 10% | edge jit 2.4/fc";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 2.4;
    t->ppm = 300;
    t = &g_tiers[g_ntiers++];
    t->name = "pause stress: jit 38 split 50% end-fail 5% | edge jit 2.4/fc";
    t->c = cfg_clean();
    t->c.pause_jitter = 38;
    t->c.split_pm = 500;
    t->c.end_fail_pm = 50;
    t->c.end_jitter = 3;
    t->c.edge_jitter_nfc = 2.4;
    t->ppm = 300;
    t = &g_tiers[g_ntiers++];
    t->name = "nominal + PICC skew 0..5.4/fc, pause width 28..40.5";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 2.4;
    t->ppm = 300;
    t->skew = 5.4;
    t = &g_tiers[g_ntiers++];
    t->name = "edge stress: jit 4/fc drop 2% noise 5/kbit";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 4.0;
    t->c.drop_pm = 20;
    t->c.noise_per_kbit = 5;
    t->ppm = 300;
    t->level = 1;
    t = &g_tiers[g_ntiers++];
    t->name = "edge harsh: jit 4/fc drop 5% noise 10/kbit";
    t->c = cfg_clean();
    t->c.pause_jitter = 10;
    t->c.split_pm = 100;
    t->c.edge_jitter_nfc = 4.0;
    t->c.drop_pm = 50;
    t->c.noise_per_kbit = 10;
    t->ppm = 300;
    t->level = 2;
}

/* MF1 processing time model, from silence detection to the TX decision:
 * uniform MF1_PROC_MIN_CYC..MF1_PROC_MAX_CYC clk_sys for every answer (not
 * per command: conservative). Measured on the real ELF (M0+ cycle model,
 * clk-ratio audit, both ratios the same in clk_sys): AUTH -> nt 12.8k,
 * {nr}{ar} -> {at} 21.9k, READ 31.1k, WRITE -> ACK 10.3k, WRITE data -> ACK
 * 39.1k (the worst), nested 16.6k / 22.2k. In 1/fc: 600..1564 at ratio 25,
 * 1500..3910 at ratio 10. */
#define MF1_PROC_MIN_CYC  15000u
#define MF1_PROC_MAX_CYC  39100u
#define MF1_PROC_NFC      RF_NFC_CEIL_OF_CYC(MF1_PROC_MIN_CYC)
#define MF1_PROC_RAND_NFC (RF_NFC_CEIL_OF_CYC(MF1_PROC_MAX_CYC) - MF1_PROC_NFC)
/* Latest answer start past FDT(9) for a processing time p (1/fc): the engine
 * takes the first 128/fc slot whose enable instant is >= now + 4 us, with
 * now = last pause end + (288 - 32)/fc + push latency + p (32/fc nominal
 * pause), so start - FDT(9) <= p + 256 + push + 4 us + TX lead + 128 - 1172
 * (+ rounding). The reader catches answers starting up to MF1_RX_WAIT_NFC
 * past FDT(9) (mf1_reader.h). */
#define MF1_SLOT_SLACK_NFC                                                                \
    (256u + (RF_TAG_PUSH_LATENCY_TICKS + RF_TAG_TX_MIN_AHEAD_TICKS + RF_TAG_TX_LEAD_TICKS + \
             RF_TAG_TICKS_PER_FC - 1u) / RF_TAG_TICKS_PER_FC + 128u + 2u)
#define MF1_LATE_PAST_FDT9_NFC(p) ((p) + MF1_SLOT_SLACK_NFC > 1172u ? (p) + MF1_SLOT_SLACK_NFC - 1172u : 0u)
/* the modelled worst MF1 answer is inside the reader's window at this ratio */
_Static_assert(MF1_LATE_PAST_FDT9_NFC(RF_NFC_CEIL_OF_CYC(MF1_PROC_MAX_CYC)) < MF1_RX_WAIT_NFC,
               "MF1 tag-path cost exceeds the reader's MF1_RX_WAIT_NFC at this RF_SYS_PER_FC");

static int32_t rand_ppm(uint32_t *s, int32_t ppm)
{
    return ppm ? (int32_t)urnd(s, 2u * (uint32_t)ppm + 1u) - ppm : 0;
}

static uint32_t rand_origin(uint32_t *s)
{
    return (rnd(s) & 3u) == 0 ? 0xFFFFFFFFu - urnd(s, 200000u) : rnd(s);
}

static void air_setup(air14a_t *a, const tier_t *tr, uint32_t *s)
{
    air14a_cfg_t c = tr->c;
    c.seed = rnd(s);
    c.proc_rand_nfc = MF1_PROC_RAND_NFC;
    if (tr->skew > 0.0) c.pause_nfc = 28.0 + 12.5 * (double)urnd(s, 1001u) / 1000.0;
    air14a_init(a, &c);
}

static air14a_tag_t *air_add(air14a_t *a, const tier_t *tr, const iso14a_picc_cfg_t *cfg, uint32_t *s)
{
    air14a_tag_t *t = air14a_add_tag(a, cfg, rand_ppm(s, tr->ppm), rand_origin(s));
    CHECK(t != NULL);
    if (t) {
        t->proc_nfc = MF1_PROC_NFC;
        t->skew_nfc = tr->skew > 0.0 ? tr->skew * (double)urnd(s, 1001u) / 1000.0 : 0.0;
    }
    return t;
}

static void stats_add(air14a_stats_t *acc, const air14a_stats_t *s)
{
    acc->xfers += s->xfers;
    acc->tag_frames += s->tag_frames;
    acc->tag_rx_err += s->tag_rx_err;
    acc->tag_rx_mismatch += s->tag_rx_mismatch;
    acc->tag_segments += s->tag_segments;
    acc->model_errors += s->model_errors;
    acc->answers += s->answers;
    for (int i = 0; i < 4; i++) acc->n_extra[i] += s->n_extra[i];
    if (s->n_max > acc->n_max) acc->n_max = s->n_max;
    acc->late += s->late;
    acc->fdt_violations += s->fdt_violations;
    if (s->fdt_max_err > acc->fdt_max_err) acc->fdt_max_err = s->fdt_max_err;
    acc->rx_expected += s->rx_expected;
    acc->rx_fail += s->rx_fail;
    acc->rx_mismatch += s->rx_mismatch;
    acc->rx_false += s->rx_false;
    acc->overflow += s->overflow;
    acc->unheard += s->unheard;
}

static bool stats_clean(const air14a_stats_t *st)
{
    return st->tag_rx_err == 0 && st->tag_rx_mismatch == 0 && st->tag_segments == 0 &&
           st->model_errors == 0 && st->late == 0 && st->fdt_violations == 0 &&
           st->rx_fail == 0 && st->rx_mismatch == 0 && st->rx_false == 0 && st->overflow == 0;
}

static void stats_print(const air14a_stats_t *s)
{
    printf("    xfers %u, answers %u (n=9: %u, +1: %u, +2: %u, >=+3: %u, max n %u), late %u; "
           "tag decode err %u, mismatch %u; reader RX fail %u, mismatch %u, false %u, overflow %u; "
           "FDT violations %u (max |err| %.2f/fc); model err %u\n",
           s->xfers, s->answers, s->n_extra[0], s->n_extra[1], s->n_extra[2], s->n_extra[3],
           s->n_max, s->late, s->tag_rx_err, s->tag_rx_mismatch, s->rx_fail, s->rx_mismatch,
           s->rx_false, s->overflow, s->fdt_violations, s->fdt_max_err, s->model_errors);
}

static void tier_verdict(const tier_t *tr, int pass, int total, const air14a_stats_t *acc)
{
    CHECK(acc->tag_rx_mismatch == 0 && acc->model_errors == 0 && acc->fdt_violations == 0);
    if (tr->level == 0) {
        CHECK(pass == total);
        CHECK(stats_clean(acc));
    } else if (tr->level == 1) {
        /* 2 % dropped reader-RX edges: the rx_decode limit for 162-bit
         * answers (test_air14a T3); a session is ~100-170 transfers, so a
         * per-session pass rate is lower than test_air14a's per-NTAG-session
         * 95 %. Detected errors only (g_silent stays 0). */
        CHECK(pass * 100 >= total * 85);
    } else {
        CHECK(pass * 100 >= total * 60);
    }
}

static void test_air_sessions(void)
{
    printf("virtual air: full single-card sessions, MF1 answers %u..%u clk_sys = %u..%u/fc of processing "
           "(ratio %u; latest start %u/fc past FDT(9), reader waits %u/fc):\n",
           MF1_PROC_MIN_CYC, MF1_PROC_MAX_CYC, (unsigned)MF1_PROC_NFC,
           (unsigned)(MF1_PROC_NFC + MF1_PROC_RAND_NFC), (unsigned)RF_SYS_PER_FC,
           (unsigned)MF1_LATE_PAST_FDT9_NFC(MF1_PROC_NFC + MF1_PROC_RAND_NFC), (unsigned)MF1_RX_WAIT_NFC);
    for (int ti = 0; ti < g_ntiers; ti++) {
        const tier_t *tr = &g_tiers[ti];
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        int pass = 0, total = 0;
        char first[320] = "";
        for (int ty = 0; ty < 4; ty++) {
            const uint8_t type = (uint8_t)(ty >> 1), len = (ty & 1) ? 7 : 4;
            for (int i = 0; i < 40; i++) {
                uint32_t s = 0xA1F00000u + (uint32_t)(ti * 100000 + ty * 1000 + i);
                static air14a_t a;
                air_setup(&a, tr, &s);
                dev_t *d = &g_dev[0];
                dev_make(d, type, len, NULL, &s, rnd(&s));
                uint32_t dsec, didx;
                dev_dict_setup(d, &s, &dsec, &didx);
                iso14a_picc_cfg_t cfg;
                dev_picc_cfg(d, &cfg);
                if (!air_add(&a, tr, &cfg, &s)) continue;
                ses_t S;
                memset(&S, 0, sizeof S);
                S.pcd.xfer = air14a_xfer;
                S.pcd.ctx = &a;
                S.air = &a;
                S.r.nr = rnd(&s) | 1u;
                char why[200] = "";
                bool ok = full_session(&S, d, &s, dsec, didx, why, sizeof why);
                total++;
                if (ok) pass++;
                else if (!first[0])
                    snprintf(first, sizeof first, "%s #%d: %s [last xfer %s, tag %s]",
                             type_name(type, len), i, why, rf_status_str(a.last.status),
                             rf_status_str(a.last.tag_status[0]));
                stats_add(&acc, &a.st);
            }
        }
        printf("  [%s] %d/%d sessions pass%s%s\n", tr->name, pass, total,
               first[0] ? "; first failure: " : "", first);
        stats_print(&acc);
        tier_verdict(tr, pass, total, &acc);
    }
}

/* Two MF1 cards, or MF1 + NTAG215: REQA selects one, operate, HALT; REQA
 * selects the other, operate, HALT; REQA silent; WUPA selects one again. */
static ntag21x_t g_ntag;

static bool ntag_ops(ses_t *S, char *why, size_t wn)
{
    uint8_t rx[16], nib = 0xFF;
    size_t rl = 0;
    const uint8_t gv[1] = { 0x60 };
    rf_status_t st = iso14a_pcd_transceive(&S->pcd, gv, 1, true, rx, 8, &rl, true, &nib, MF1_RX_WAIT_NFC);
    STEP(st == RF_OK && rl == 8, "NTAG GET_VERSION: %s", rf_status_str(st));
    DATA(rx[6] == 0x11, "NTAG215 storage size byte %02x", rx[6]);
    const uint8_t rd[2] = { 0x30, 0x00 };
    st = iso14a_pcd_transceive(&S->pcd, rd, 2, true, rx, 16, &rl, true, &nib, MF1_RX_WAIT_NFC);
    STEP(st == RF_OK && rl == 16, "NTAG READ 0: %s", rf_status_str(st));
    DATA(memcmp(rx, g_ntag.pages[0], 16) == 0, "NTAG READ 0 data");
    st = iso14a_pcd_hlta(&S->pcd);
    STEP(st == RF_OK, "NTAG HLTA: %s", rf_status_str(st));
    return true;
}

static bool field_session(ses_t *S, dev_t *mf[2], bool has_ntag, uint32_t *rs, char *why, size_t wn)
{
    const int ncards = 2;
    bool seen[3] = { false, false, false };
    for (int round = 0; round < ncards + 1; round++) {
        /* round 2: both HALTed -> WUPA wakes them, one is selected again */
        if (round == ncards) {
            uint8_t atqa[2];
            rf_status_t st = iso14a_pcd_request(&S->pcd, false, atqa);
            STEP(st == RF_NORESP, "REQA with all cards halted: %s", rf_status_str(st));
        }
        if (!activate(S, NULL, round == ncards, why, wn)) return false;
        int k = -1;
        for (int j = 0; j < 2; j++)
            if (mf[j] && S->card.uid_len == mf[j]->uid_len &&
                memcmp(S->card.uid, mf[j]->uid, S->card.uid_len) == 0)
                k = j;
        if (has_ntag && S->card.uid_len == 7 && memcmp(S->card.uid, g_ntag.pages[0], 3) == 0 &&
            memcmp(S->card.uid + 3, g_ntag.pages[1], 4) == 0)
            k = 2;
        DATA(k >= 0, "round %d: unknown UID selected", round);
        DATA(round == ncards || !seen[k], "round %d: card %d selected twice", round, k);
        seen[k] = true;
        if (k == 2) {
            DATA(S->card.sak == 0x00 && !(S->card.sak & 0x08), "NTAG SAK %02x", S->card.sak);
            if (!ntag_ops(S, why, wn)) return false;
            continue;
        }
        dev_t *d = mf[k];
        DATA(S->card.sak & 0x08, "MF1 SAK %02x", S->card.sak);
        for (int j = 0; j < 2; j++)
            if (mf[j]) log_drain(mf[j]);
        uint32_t sec = pick_sector(d, rs, -1, d->type == MF1_TYPE_4K && (rnd(rs) & 1u));
        if (!sector_work(S, d, sec, usable_key(d, sec, rs), rs, true, why, wn)) return false;
        uint32_t sec2 = pick_sector(d, rs, -1, false);
        if (!sector_work(S, d, sec2, usable_key(d, sec2, rs), rs, false, why, wn)) return false;
        rf_status_t st = mf1_reader_halt(&S->r);
        STEP(st == RF_OK, "HALT: %s", rf_status_str(st));
        for (int j = 0; j < 2; j++)   /* the other card saw no auth */
            if (j != k && mf[j]) {
                mf1_auth_rec_t rec;
                DATA(!mf1_emul_take_auth(&mf[j]->emul, &rec), "auth logged by the unselected card");
            }
    }
    return true;
}

static void make_ntag215(uint32_t *s)
{
    uint8_t uid[7];
    uid[0] = 0x04;
    rand_uid(s, uid + 1, 6);
    CHECK(ntag21x_init(&g_ntag, NTAG215, uid));
}

static void test_air_fields(void)
{
    printf("virtual air: two MF1 cards / MF1 + NTAG215 in the field (select, operate, HALT, next):\n");
    static iso14a_pers_ops_t ntag_ops_copy;
    for (int mix = 0; mix < 2; mix++) {
        for (int ti = 0; ti < g_ntiers; ti++) {
            const tier_t *tr = &g_tiers[ti];
            air14a_stats_t acc;
            memset(&acc, 0, sizeof acc);
            int pass = 0, total = 0;
            char first[320] = "";
            for (int i = 0; i < 60; i++) {
                uint32_t s = 0xF1E1D000u + (uint32_t)(mix * 1000000 + ti * 10000 + i);
                static air14a_t a;
                air_setup(&a, tr, &s);
                dev_t *mf[2] = { &g_dev[0], mix ? NULL : &g_dev[1] };
                for (int k = 0; k < 2; k++) {
                    if (!mf[k]) continue;
                    dev_make(mf[k], (uint8_t)urnd(&s, 2), urnd(&s, 2) ? 7 : 4, NULL, &s, rnd(&s));
                    iso14a_picc_cfg_t cfg;
                    dev_picc_cfg(mf[k], &cfg);
                    air_add(&a, tr, &cfg, &s);
                }
                if (mix) {
                    make_ntag215(&s);
                    iso14a_picc_cfg_t cfg;
                    ntag21x_picc_cfg(&g_ntag, &cfg);
                    ntag_ops_copy = *cfg.ops;
                    cfg.ops = &ntag_ops_copy;
                    air_add(&a, tr, &cfg, &s);
                }
                ses_t S;
                memset(&S, 0, sizeof S);
                S.pcd.xfer = air14a_xfer;
                S.pcd.ctx = &a;
                S.air = &a;
                S.r.nr = rnd(&s) | 1u;
                char why[200] = "";
                bool ok = field_session(&S, mf, mix != 0, &s, why, sizeof why);
                total++;
                if (ok) pass++;
                else if (!first[0])
                    snprintf(first, sizeof first, "#%d: %s [last xfer %s]", i, why, rf_status_str(a.last.status));
                stats_add(&acc, &a.st);
            }
            printf("  [%s | %s] %d/%d pass%s%s\n", mix ? "MF1+NTAG215" : "2x MF1", tr->name, pass,
                   total, first[0] ? "; first failure: " : "", first);
            stats_print(&acc);
            tier_verdict(tr, pass, total, &acc);
        }
    }
}

static void test_air_dict_two(void)
{
    printf("virtual air: dictionary on one of two MF1 cards (other HALTed):\n");
    for (int ti = 0; ti < 2; ti++) {   /* clean, nominal */
        const tier_t *tr = &g_tiers[ti];
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        int pass = 0, total = 0;
        char first[320] = "";
        for (int i = 0; i < 30; i++) {
            uint32_t s = 0xD1C7A000u + (uint32_t)(ti * 10000 + i);
            static air14a_t a;
            air_setup(&a, tr, &s);
            dev_t *dv[2] = { &g_dev[0], &g_dev[1] };
            dict_two_devs(&s, dv);
            for (int k = 0; k < 2; k++) {
                iso14a_picc_cfg_t cfg;
                dev_picc_cfg(dv[k], &cfg);
                air_add(&a, tr, &cfg, &s);
            }
            ses_t S;
            memset(&S, 0, sizeof S);
            S.pcd.xfer = air14a_xfer;
            S.pcd.ctx = &a;
            S.air = &a;
            S.r.nr = rnd(&s) | 1u;
            char why[200] = "";
            bool ok = dict_two_session(&S, dv, &s, (i & 3) != 3, why, sizeof why);
            total++;
            if (ok) pass++;
            else if (!first[0])
                snprintf(first, sizeof first, "#%d: %s [last xfer %s]", i, why, rf_status_str(a.last.status));
            stats_add(&acc, &a.st);
        }
        printf("  [%s] %d/%d pass%s%s\n", tr->name, pass, total, first[0] ? "; first failure: " : "", first);
        tier_verdict(tr, pass, total, &acc);
    }
}

/* processing time sweep (clean channel): the MF1 answer moves to a later
 * FDT n, the reader's MF1_RX_WAIT_NFC tolerance still catches it; beyond it
 * the reader reports an error (never wrong data). The firmware's measured
 * costs (READ 31.1k, WRITE data 39.1k clk_sys) at the build's ratio are in
 * the sweep and must pass. */
static void test_air_proc_sweep(void)
{
    printf("virtual air: MF1 processing time sweep (clean channel, 1K 4B, auth + READ x4, ratio %u, "
           "reader wait %u/fc):\n", (unsigned)RF_SYS_PER_FC, (unsigned)MF1_RX_WAIT_NFC);
    /* largest p whose worst-case start is inside the wait; smallest p whose
     * EARLIEST start (no slot rounding: - 128/fc) is past wait + 2 bit
     * periods + 128/fc (beyond the capture) */
    const uint32_t p_in = MF1_RX_WAIT_NFC + 1172u - MF1_SLOT_SLACK_NFC;
    const uint32_t p_out = MF1_RX_WAIT_NFC + 1172u - MF1_SLOT_SLACK_NFC + 128u + 3u * 128u + 64u;
    const uint32_t procs[] = { 0, 800, RF_NFC_CEIL_OF_CYC(31100u), RF_NFC_CEIL_OF_CYC(39100u),
                               p_in / 2u, p_in - 64u, p_in, p_out, p_out + 1000u };
    CHECK(MF1_LATE_PAST_FDT9_NFC(p_in) <= MF1_RX_WAIT_NFC);
    CHECK(RF_NFC_CEIL_OF_CYC(39100u) <= p_in);   /* the firmware's worst MF1 answer fits */
    for (size_t pi = 0; pi < sizeof procs / sizeof procs[0]; pi++) {
        int pass = 0, total = 0;
        air14a_stats_t acc;
        memset(&acc, 0, sizeof acc);
        for (int i = 0; i < 20; i++) {
            uint32_t s = 0x50C00000u + (uint32_t)(pi * 1000 + (size_t)i);
            static air14a_t a;
            air14a_cfg_t c = cfg_clean();
            c.seed = rnd(&s);
            air14a_init(&a, &c);
            dev_t *d = &g_dev[0];
            dev_make(d, MF1_TYPE_1K, 4, NULL, &s, rnd(&s));
            iso14a_picc_cfg_t cfg;
            dev_picc_cfg(d, &cfg);
            air14a_tag_t *t = air14a_add_tag(&a, &cfg, rand_ppm(&s, 300), rand_origin(&s));
            CHECK(t != NULL);
            if (!t) continue;
            t->proc_nfc = procs[pi];
            ses_t S;
            memset(&S, 0, sizeof S);
            S.pcd.xfer = air14a_xfer;
            S.pcd.ctx = &a;
            char why[200] = "";
            log_drain(d);
            bool ok = activate(&S, d, false, why, sizeof why);
            uint32_t sec = pick_sector(d, &s, -1, false);
            const uint8_t kt = usable_key(d, sec, &s);
            ok = ok && auth(&S, d, g_first(sec), kt, key_of(d, sec, kt), why, sizeof why);
            for (uint32_t b = g_first(sec); ok && b <= g_trailer(sec); b++)
                ok = read_check(&S, d, b, kt, why, sizeof why);
            total++;
            if (ok) pass++;
            stats_add(&acc, &a.st);
        }
        printf("  proc %4u/fc (%5.1f us): %d/%d pass, max n %u\n", procs[pi], procs[pi] / 13.56,
               pass, total, acc.n_max);
        CHECK(acc.tag_rx_mismatch == 0 && acc.model_errors == 0 && acc.fdt_violations == 0);
        /* the reader waits MF1_RX_WAIT_NFC past n = 9: up to p_in of
         * processing the answer lands inside; beyond p_out the reader
         * reports an error (no data) */
        if (procs[pi] <= p_in) CHECK(pass == total);
        else if (procs[pi] >= p_out) CHECK(pass == 0);
    }
}

int main(void)
{
    printf("test_air_mf1:\n");
    tiers_init();
    test_loop_sessions();
    test_loop_walk();
    test_loop_random_keys();
    test_loop_get_nt();
    test_loop_two();
    test_loop_dict_two();
    test_loop_dict_nack();
    test_air_sessions();
    test_air_dict_two();
    test_air_fields();
    test_air_proc_sweep();
    printf("silent failures (wrong data accepted as OK): %d\n", g_silent);
    CHECK(g_silent == 0);
    printf("test_air_mf1: %d checks, %d failures\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
