// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-3 Type A PICC state machine (docs/m2a-design.md §5;
 * ISO/IEC 14443-3 §6.2-6.4). Written from the public standard's state
 * diagram and anticollision description; see iso14a_picc.h for the exact
 * contract.
 *
 * iso14a_picc_rx / _prepare / _commit / _prepare_fast (and
 * iso14a_picc_reset) are RF_RAMFUNC: no libc, no division, only
 * always-inline helpers or RF_RAMFUNC codec functions (iso14a_crc,
 * iso14a_frame_split). iso14a_picc_init (flash) builds the fast-path
 * tables with the ordinary codec (frame_split + manchester_halves), so the
 * fast path's answers are the generic path's by construction. iso14a_check_crc / iso14a_unframe_split
 * live in flash, so the framed-bit parsing and the CRC comparison are done
 * locally here. The personality callbacks are called through ops (they may
 * live in flash, m2a-design §2.3: their answers are not fixed_n). */
#include "iso14a_picc.h"

/* Force inlining so no helper ends up as an out-of-line flash function
 * called from the SRAM path (plain "static inline" is only a hint). */
#define PICC_INLINE static inline __attribute__((always_inline))

#define PICC_REQA 0x26u
#define PICC_WUPA 0x52u
#define PICC_CT   0x88u
#define PICC_SAK_CASCADE 0x04u
#define PICC_NVB_SELECT  0x70u
#define PICC_FDT_N 9u

/* One parsed PCD frame: full bytes (9 framed bits each, odd parity
 * checked) + a trailing group of < 9 framed bits stored as data bits. */
typedef struct {
    uint8_t  b[ISO14A_PICC_MAX_BYTES + 1u];
    uint32_t nbytes;     /* full bytes */
    uint32_t extra;      /* data bits in b[nbytes] (0..8) */
    bool     parity_ok;
} picc_frame_t;

PICC_INLINE uint32_t picc_getbit(const uint8_t *bits, uint32_t i)
{
    return ((uint32_t)bits[i >> 3] >> (i & 7u)) & 1u;
}

/* The caller checks the frame bound. One byte holds up to 8 extra bits. */
PICC_INLINE void picc_unframe(const uint8_t *bits, uint32_t nbits, picc_frame_t *f)
{
    uint32_t i = 0, nb = 0;
    bool pok = true;
    while (nbits - i >= 9u) {
        uint32_t v = 0;
        for (uint32_t k = 0; k < 8u; k++)
            v |= picc_getbit(bits, i + k) << k;
        if (picc_getbit(bits, i + 8u) != iso14a_odd_parity((uint8_t)v))
            pok = false;
        f->b[nb++] = (uint8_t)v;
        i += 9u;
    }
    uint32_t extra = nbits - i, v = 0;
    for (uint32_t k = 0; k < extra; k++)
        v |= picc_getbit(bits, i + k) << k;
    f->b[nb] = (uint8_t)v;
    f->nbytes = nb;
    f->extra = extra;
    f->parity_ok = pok;
}

PICC_INLINE bool picc_crc_ok(const uint8_t *data, uint32_t len_incl_crc)
{
    uint16_t c = iso14a_crc(data, len_incl_crc - 2u);
    return data[len_incl_crc - 2u] == (uint8_t)(c & 0xFFu) &&
           data[len_incl_crc - 1u] == (uint8_t)(c >> 8);
}

/* State change with the on_deselect hook when leaving ACTIVE. */
PICC_INLINE void picc_goto(iso14a_picc_t *p, iso14a_picc_state_t s)
{
    if (p->state == ISO14A_PICC_ACTIVE && s != ISO14A_PICC_ACTIVE &&
        p->cfg.ops && p->cfg.ops->on_deselect)
        p->cfg.ops->on_deselect(p->cfg.ctx);
    p->state = s;
}

/* Error / "any other command" in READY(*) or ACTIVE(*): back to IDLE, or
 * HALT when the session was woken from HALT. IDLE / HALT stay. */
PICC_INLINE void picc_fallback(iso14a_picc_t *p)
{
    if (p->state == ISO14A_PICC_READY || p->state == ISO14A_PICC_ACTIVE)
        picc_goto(p, p->from_halt ? ISO14A_PICC_HALT : ISO14A_PICC_IDLE);
}

PICC_INLINE void picc_rx_error(iso14a_picc_t *p)
{
    if (p->state == ISO14A_PICC_ACTIVE && p->cfg.ops && p->cfg.ops->keep_active_on_error)
        return;
    picc_fallback(p);
}

PICC_INLINE void picc_answer(iso14a_picc_resp_t *resp, const uint8_t *data,
                             uint32_t first_bit, uint32_t nbits, bool fixed)
{
    resp->nbits = (uint32_t)iso14a_frame_split(data, first_bit, nbits, resp->bits,
                                               ISO14A_PICC_RESP_MAX_BITS);
    resp->fdt_n = PICC_FDT_N;
    resp->fixed_n = fixed;
}

/* REQA / WUPA answer: READY (with from_halt = fh, level 1) is entered by
 * iso14a_picc_commit() once the ATQA is out. */
PICC_INLINE void picc_enter_ready(iso14a_picc_t *p, bool fh, iso14a_picc_resp_t *resp)
{
    p->pend = ISO14A_PICC_PEND_READY;
    p->pend_fh = fh;
    picc_answer(resp, p->cfg.atqa, 0, 16u, true);
}

/* from_halt after a WUPA: woken from HALT -> set; from IDLE -> clear;
 * READY / ACTIVE re-enter READY keeping the HALT origin. */
PICC_INLINE bool picc_wupa_fh(const iso14a_picc_t *p)
{
    if (p->state == ISO14A_PICC_HALT)
        return true;
    if (p->state == ISO14A_PICC_IDLE)
        return false;
    return p->from_halt;
}

/* SAK of a level: cascade bit on non-final levels, cleared on the final. */
PICC_INLINE uint8_t picc_sak(const iso14a_picc_t *p, uint32_t level)
{
    return level < p->levels ? (uint8_t)PICC_SAK_CASCADE
                             : (uint8_t)(p->cfg.sak & (uint8_t)~PICC_SAK_CASCADE);
}

/* READY: SEL + NVB (anticollision) or SELECT. */
PICC_INLINE void picc_ready_frame(iso14a_picc_t *p, const picc_frame_t *f,
                                  iso14a_picc_resp_t *resp)
{
    if (!f->parity_ok || f->nbytes < 2u ||
        f->b[0] != (uint8_t)(0x93u + 2u * (uint32_t)(p->level - 1u))) {
        picc_fallback(p);
        return;
    }
    const uint8_t *cl = p->cl[p->level - 1u];
    uint8_t nvb = f->b[1];

    if (nvb == PICC_NVB_SELECT) {
        if (f->nbytes != 9u || f->extra != 0u || !picc_crc_ok(f->b, 9u) ||
            (uint8_t)(f->b[2] ^ f->b[3] ^ f->b[4] ^ f->b[5]) != f->b[6]) {
            picc_fallback(p);
            return;
        }
        for (uint32_t k = 0; k < 5u; k++) {
            if (f->b[2u + k] != cl[k]) {
                picc_fallback(p);   /* SELECT for another PICC */
                return;
            }
        }
        uint8_t sak[3];
        sak[0] = picc_sak(p, p->level);
        /* level++ / ACTIVE + on_select: iso14a_picc_commit() */
        p->pend = p->level < p->levels ? ISO14A_PICC_PEND_LEVEL : ISO14A_PICC_PEND_ACTIVE;
        uint16_t c = iso14a_crc(sak, 1);
        sak[1] = (uint8_t)(c & 0xFFu);
        sak[2] = (uint8_t)(c >> 8);
        picc_answer(resp, sak, 0, 24u, true);
        return;
    }

    /* bit-oriented ANTICOLLISION: NVB 0x20 .. 0x67, consistent with the
     * frame length (whole bytes incl. SEL/NVB in the high nibble). */
    uint32_t nb = (uint32_t)nvb >> 4, r = (uint32_t)nvb & 0x0Fu;
    if (nb < 2u || nb > 6u || r > 7u || f->nbytes != nb || f->extra != r) {
        picc_fallback(p);
        return;
    }
    uint32_t known = (nb - 2u) * 8u + r;
    for (uint32_t k = 0; k < known; k++) {
        if (picc_getbit(&f->b[2], k) != picc_getbit(cl, k))
            return;   /* not us: silent, stay READY */
    }
    picc_answer(resp, cl, known, 40u, true);
}

/* ACTIVE with ops->on_raw (M2b, m2b-design §4): everything except 7-bit
 * short frames goes to the personality as raw framed bits; no parity / CRC /
 * HLTA handling here. The personality writes its framed answer directly into
 * resp->bits (capacity ISO14A_PICC_RESP_MAX_BITS). `next` as for on_frame. */
PICC_INLINE void picc_active_raw(iso14a_picc_t *p, const uint8_t *bits, uint32_t nbits,
                                 iso14a_picc_resp_t *resp)
{
    uint32_t txn = 0;
    uint8_t next = ISO14A_PERS_STAY;
    p->cfg.ops->on_raw(p->cfg.ctx, bits, nbits, resp->bits,
                       ISO14A_PICC_RESP_MAX_BITS, &txn, &next);
    if (txn > 0u && txn <= ISO14A_PICC_RESP_MAX_BITS) {
        resp->nbits = txn;
        resp->fdt_n = PICC_FDT_N;
        resp->fixed_n = false;
    }
    /* else: silent (0, or an out-of-range count from a broken personality) */
    if (next == ISO14A_PERS_IDLE)
        picc_fallback(p);
    else if (next == ISO14A_PERS_HALT)
        picc_goto(p, ISO14A_PICC_HALT);
}

/* ACTIVE: HLTA or the personality. */
PICC_INLINE void picc_active_frame(iso14a_picc_t *p, const picc_frame_t *f,
                                   iso14a_picc_resp_t *resp)
{
    if (f->extra != 0u || f->nbytes == 0u) {
        picc_rx_error(p);
        return;
    }
    if (f->nbytes == 4u && f->parity_ok && f->b[0] == 0x50u && f->b[1] == 0x00u &&
        picc_crc_ok(f->b, 4u)) {
        picc_goto(p, ISO14A_PICC_HALT);
        return;
    }
    const iso14a_pers_ops_t *ops = p->cfg.ops;
    if (!ops || !ops->on_frame)
        return;

    uint8_t tx[ISO14A_PICC_MAX_BYTES];
    const unsigned max = ops->dep_frames ? ISO14A_PICC_MAX_BYTES : ISO14A_MAX_FRAME_BYTES;
    iso14a_pers_reply_t r;
    r.len = 0;
    r.crc = false;
    r.nibble = false;
    r.next = ISO14A_PERS_STAY;
    ops->on_frame(p->cfg.ctx, f->b, f->nbytes, f->parity_ok, tx,
                  max - 2u, &r);

    if (r.nibble) {
        resp->bits[0] = (uint8_t)(tx[0] & 0x0Fu);
        resp->nbits = 4u;
        resp->fdt_n = PICC_FDT_N;
        resp->fixed_n = false;
    } else if (r.len > 0u && r.len <= max && r.len + (r.crc ? 2u : 0u) <= max) {
        uint32_t len = (uint32_t)r.len;
        if (r.crc) {
            uint16_t c = iso14a_crc(tx, len);
            tx[len] = (uint8_t)(c & 0xFFu);
            tx[len + 1u] = (uint8_t)(c >> 8);
            len += 2u;
        }
        picc_answer(resp, tx, 0, len * 8u, false);
    }
    /* else: silent (nothing, or larger than ISO14A_MAX_FRAME_BYTES) */

    if (r.next == ISO14A_PERS_IDLE)
        picc_fallback(p);
    else if (r.next == ISO14A_PERS_HALT)
        picc_goto(p, ISO14A_PICC_HALT);
}

/* ---- fast-path tables (init, flash) ---- */

/* bytes -> framed bits (odd parity after each byte) packed into nw words */
static void fx_framed(const uint8_t *data, uint32_t nbytes, uint32_t *w, uint32_t nw)
{
    uint8_t fb[(9u * 9u + 7u) / 8u + 4u];
    const uint32_t nb = (uint32_t)iso14a_frame_split(data, 0, nbytes * 8u, fb, sizeof fb * 8u);
    for (uint32_t i = 0; i < nw; i++)
        w[i] = 0;
    for (uint32_t i = 0; i < nb && (i >> 5) < nw; i++)
        w[i >> 5] |= (uint32_t)((fb[i >> 3] >> (i & 7u)) & 1u) << (i & 31u);
}

/* bytes -> Manchester halves of their standard (parity-framed) answer */
static void fx_halves(const uint8_t *data, uint32_t nbytes, uint32_t *w, uint32_t nw)
{
    uint8_t fb[(9u * 9u + 7u) / 8u + 4u];
    const uint32_t nb = (uint32_t)iso14a_frame_split(data, 0, nbytes * 8u, fb, sizeof fb * 8u);
    (void)iso14a_manchester_halves(fb, nb, w, nw);
}

static void picc_build_fast(iso14a_picc_t *p)
{
    fx_halves(p->cfg.atqa, 2u, p->fx_atqa_h, 2u);
    for (uint32_t lv = 0; lv < 3u; lv++) {
        uint8_t b[9];
        if (lv >= p->levels) {
            for (uint32_t i = 0; i < 3u; i++) {
                p->fx_sel[lv][i] = 0;
                p->fx_cl_h[lv][i] = 0;
            }
            p->fx_ac20[lv] = 0;
            p->fx_cl[lv][0] = p->fx_cl[lv][1] = 0;
            p->fx_sak_h[lv][0] = p->fx_sak_h[lv][1] = 0;
            continue;
        }
        const uint8_t *cl = p->cl[lv];
        b[0] = (uint8_t)(0x93u + 2u * lv);
        b[1] = 0x20u;
        fx_framed(b, 2u, &p->fx_ac20[lv], 1u);
        b[1] = PICC_NVB_SELECT;
        for (uint32_t k = 0; k < 5u; k++)
            b[2u + k] = cl[k];
        iso14a_append_crc(b, 7u);
        fx_framed(b, 9u, p->fx_sel[lv], 3u);
        fx_framed(cl, 5u, p->fx_cl[lv], 2u);
        fx_halves(cl, 5u, p->fx_cl_h[lv], 3u);
        b[0] = picc_sak(p, lv + 1u);
        iso14a_append_crc(b, 1u);
        fx_halves(b, 3u, p->fx_sak_h[lv], 2u);
    }
    p->fx_bit_h[0] = p->fx_bit_h[1] = p->fx_bit_h[2] = 0;
}

bool iso14a_picc_init(iso14a_picc_t *p, const iso14a_picc_cfg_t *cfg)
{
    if (!p || !cfg)
        return false;
    uint8_t n = cfg->uid_len, levels;
    if (n == 4u)
        levels = 1;
    else if (n == 7u)
        levels = 2;
    else if (n == 10u)
        levels = 3;
    else
        return false;
    /* The UID byte that opens the final level (uid0 / uid3 / uid6) must not
     * be the cascade tag (ISO/IEC 14443-3 §6.5.4). */
    if (cfg->uid[n - 4u] == PICC_CT)
        return false;

    p->cfg = *cfg;
    p->levels = levels;
    for (uint8_t lv = 0; lv < levels; lv++) {
        uint8_t *cl = p->cl[lv];
        if (lv + 1u < levels) {          /* CT + 3 UID bytes */
            cl[0] = PICC_CT;
            for (uint8_t k = 0; k < 3u; k++)
                cl[1u + k] = cfg->uid[3u * lv + k];
        } else {                         /* final: last 4 UID bytes */
            for (uint8_t k = 0; k < 4u; k++)
                cl[k] = cfg->uid[3u * lv + k];
        }
        cl[4] = (uint8_t)(cl[0] ^ cl[1] ^ cl[2] ^ cl[3]);
    }
    for (uint8_t lv = levels; lv < 3u; lv++)
        for (uint8_t k = 0; k < 5u; k++)
            p->cl[lv][k] = 0;
    p->state = ISO14A_PICC_IDLE;
    p->from_halt = false;
    p->level = 1;
    p->pend = ISO14A_PICC_PEND_NONE;
    p->pend_fh = false;
    picc_build_fast(p);
    return true;
}

void RF_RAMFUNC(iso14a_picc_reset)(iso14a_picc_t *p)
{
    if (!p)
        return;
    picc_goto(p, ISO14A_PICC_IDLE);
    p->from_halt = false;
    p->level = 1;
    p->pend = ISO14A_PICC_PEND_NONE;
}

void RF_RAMFUNC(iso14a_picc_prepare)(iso14a_picc_t *p, const uint8_t *bits, uint32_t nbits,
                                     rf_status_t rx_status, iso14a_picc_resp_t *resp)
{
    if (!p || !resp)
        return;
    p->pend = ISO14A_PICC_PEND_NONE;
    resp->nbits = 0;
    resp->fdt_n = PICC_FDT_N;
    resp->fixed_n = false;
    resp->halves = NULL;
    resp->nhalves = 0;

    /* A host target stays ACTIVE to allow retransmission of a corrupt frame. */
    const unsigned max_bits = p->cfg.ops && p->cfg.ops->dep_frames ?
                              ISO14A_PICC_RESP_MAX_BITS : ISO14A_MAX_FRAME_BITS;
    if (rx_status != RF_OK || !bits || nbits == 0u || nbits > max_bits) {
        picc_rx_error(p);
        return;
    }

    /* 7-bit short frames: REQA / WUPA */
    if (nbits == 7u) {
        uint8_t cmd = (uint8_t)(bits[0] & 0x7Fu);
        if (cmd == PICC_WUPA) {
            picc_enter_ready(p, picc_wupa_fh(p), resp);
        } else if (cmd == PICC_REQA && p->state == ISO14A_PICC_IDLE) {
            picc_enter_ready(p, false, resp);
        } else {
            picc_rx_error(p);   /* REQA in HALT: ignored; elsewhere error */
        }
        return;
    }

    if (p->state != ISO14A_PICC_READY && p->state != ISO14A_PICC_ACTIVE)
        return;   /* IDLE / HALT: only REQA / WUPA count */

    if (p->state == ISO14A_PICC_ACTIVE && p->cfg.ops && p->cfg.ops->on_raw) {
        picc_active_raw(p, bits, nbits, resp);
        return;
    }

    picc_frame_t f;
    picc_unframe(bits, nbits, &f);
    if (p->state == ISO14A_PICC_READY)
        picc_ready_frame(p, &f, resp);
    else
        picc_active_frame(p, &f, resp);
}

void RF_RAMFUNC(iso14a_picc_commit)(iso14a_picc_t *p, bool sent)
{
    if (!p)
        return;
    const uint8_t pend = p->pend;
    p->pend = ISO14A_PICC_PEND_NONE;
    if (!sent)
        return;
    if (pend == ISO14A_PICC_PEND_READY) {
        p->from_halt = p->pend_fh;
        picc_goto(p, ISO14A_PICC_READY);   /* on_deselect when leaving ACTIVE */
        p->level = 1;
    } else if (pend == ISO14A_PICC_PEND_LEVEL) {
        if (p->level < p->levels)
            p->level++;
    } else if (pend == ISO14A_PICC_PEND_ACTIVE) {
        p->state = ISO14A_PICC_ACTIVE;
        if (p->cfg.ops && p->cfg.ops->on_select)
            p->cfg.ops->on_select(p->cfg.ctx);
    }
}

void RF_RAMFUNC(iso14a_picc_rx)(iso14a_picc_t *p, const uint8_t *bits, uint32_t nbits,
                                rf_status_t rx_status, iso14a_picc_resp_t *resp)
{
    if (!p || !resp)
        return;
    iso14a_picc_prepare(p, bits, nbits, rx_status, resp);
    iso14a_picc_commit(p, true);
}

/* ---- fixed-n fast path ---- */

/* 32 framed bits from bit i of a 3-word table (0 past it) */
PICC_INLINE uint32_t fx_word3(const uint32_t *w, uint32_t wi)
{
    return wi < 3u ? w[wi] : 0u;
}
PICC_INLINE uint32_t fx_bits3(const uint32_t *w, uint32_t i)
{
    const uint32_t wi = i >> 5, sh = i & 31u;
    const uint32_t lo = fx_word3(w, wi);
    return sh ? (lo >> sh) | (fx_word3(w, wi + 1u) << (32u - sh)) : lo;
}

PICC_INLINE void fx_answer(iso14a_picc_resp_t *resp, const uint32_t *h, uint32_t nhalves)
{
    resp->nbits = nhalves / 2u - 2u;   /* constant / power-of-2 division: a shift */
    resp->fdt_n = PICC_FDT_N;
    resp->fixed_n = true;
    resp->halves = h;
    resp->nhalves = nhalves;
}

bool RF_RAMFUNC(iso14a_picc_prepare_fast)(iso14a_picc_t *p, const uint32_t *w, uint32_t nbits,
                                          iso14a_picc_resp_t *resp)
{
    if (!p || !w || !resp)
        return false;
    if (nbits == 7u) {                          /* REQA / WUPA -> ATQA */
        const uint32_t cmd = w[0] & 0x7Fu;
        bool fh;
        if (cmd == PICC_WUPA)
            fh = picc_wupa_fh(p);
        else if (cmd == PICC_REQA && p->state == ISO14A_PICC_IDLE)
            fh = false;
        else
            return false;                       /* fallback / ignore: generic */
        p->pend = ISO14A_PICC_PEND_READY;
        p->pend_fh = fh;
        fx_answer(resp, p->fx_atqa_h, 40u);
        return true;
    }
    if (p->state != ISO14A_PICC_READY || nbits < 18u || nbits > 81u)
        return false;
    const uint32_t L = (uint32_t)p->level - 1u;
    if (L >= 3u)
        return false;
    const uint32_t w0 = w[0];
    if (nbits == 18u) {                         /* SEL 20 -> CLn + BCC */
        if ((w0 & 0x3FFFFu) != p->fx_ac20[L])
            return false;
        p->pend = ISO14A_PICC_PEND_NONE;
        fx_answer(resp, p->fx_cl_h[L], 94u);
        return true;
    }
    if (nbits == 81u) {                         /* SELECT -> SAK + CRC */
        const uint32_t *sp = p->fx_sel[L];
        if (w0 != sp[0] || w[1] != sp[1] || (w[2] & 0x1FFFFu) != sp[2])
            return false;
        p->pend = (uint32_t)p->level < p->levels ? ISO14A_PICC_PEND_LEVEL : ISO14A_PICC_PEND_ACTIVE;
        fx_answer(resp, p->fx_sak_h[L], 58u);
        return true;
    }
    /* bit-oriented ANTICOLLISION: SEL (framed, 9 bits), NVB with a correct
     * parity, nb = NVB >> 4 whole bytes + r bits, i.e. fk = (nb - 2) * 9 + r
     * framed UID bits after bit 18; they must equal our framed CLn (data
     * AND parity: anything else, a mismatch or a parity error, is left to
     * the generic path, which stays silent or falls back). */
    if ((w0 & 0x1FFu) != (p->fx_ac20[L] & 0x1FFu))
        return false;
    const uint32_t nvb = (w0 >> 9) & 0xFFu;
    uint32_t par = nvb ^ (nvb >> 4);
    par ^= par >> 2;
    par ^= par >> 1;
    if (((w0 >> 17) & 1u) != ((par & 1u) ^ 1u))
        return false;
    const uint32_t nb = nvb >> 4, r = nvb & 0x0Fu;
    if (nb < 2u || nb > 6u || r > 7u)
        return false;
    const uint32_t fk = (nb - 2u) * 9u + r;   /* 1..43 here (nbits > 18) */
    if (nbits != 18u + fk || fk == 0u)
        return false;
    const uint32_t *cf = p->fx_cl[L];
    const uint32_t a = (w0 >> 18) | (w[1] << 14);          /* framed bits 18..49 */
    if (fk >= 32u) {
        const uint32_t m = (1u << (fk - 32u)) - 1u;        /* fk - 32 <= 11 */
        if (a != cf[0] || (((w[1] >> 18) ^ cf[1]) & m) != 0u)   /* bits 50..60 */
            return false;
    } else if (((a ^ cf[0]) & ((1u << fk) - 1u)) != 0u) {
        return false;
    }
    /* The answer is framed CLn from bit fk on: SOF pair, then the full
     * answer's pairs 1 + fk .. 46 (incl. EOF), i.e. its halves from bit
     * 2 + 2 fk moved down to bit 2. */
    const uint32_t *src = p->fx_cl_h[L];
    const uint32_t s0 = 2u + 2u * fk;
    uint32_t prev = 0;
    for (uint32_t j = 0; j < 3u; j++) {
        const uint32_t v = fx_bits3(src, s0 + 32u * j);
        p->fx_bit_h[j] = (j == 0u ? 1u : (prev >> 30)) | (v << 2);
        prev = v;
    }
    p->pend = ISO14A_PICC_PEND_NONE;
    fx_answer(resp, p->fx_bit_h, 94u - 2u * fk);
    return true;
}
