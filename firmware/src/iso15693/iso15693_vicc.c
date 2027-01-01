// SPDX-License-Identifier: MIT
/* ISO 15693-3 VICC state machine (iso15693_vicc.h; docs/m2c-iso15693-design.md §9.2). Written fresh from
 * ISO/IEC 15693-3 and the contract. Tag path: RF_RAMFUNC, no libc, no division, no switch and no == chain on
 * dense codes (one-hot masks instead, see cmd_bit), copies through volatile stores. */
#include "iso15693_vicc.h"

#define AI static inline __attribute__((always_inline))

AI void put(volatile uint8_t *d, const uint8_t *s, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        d[i] = s[i];
}

AI bool blk_locked(const iso15693_card_t *c, uint32_t b)
{
    return ((c->lock[b >> 3] >> (b & 7u)) & 1u) != 0u;
}

/* [D-S2.3] what the tag path relies on: a card, nblocks 1..ISO15693_VICC_BLOCKS_MAX (80: lock[10]), bsize 1..32 (answer buffer), mem set */
AI bool card_valid(const iso15693_card_t *c)
{
    return c != 0 && (uint32_t)c->nblocks - 1u < ISO15693_VICC_BLOCKS_MAX &&
           (uint32_t)c->bsize - 1u < ISO15693_VICC_BSIZE_MAX && c->mem != 0;
}

AI bool uid_is(const iso15693_card_t *c, const uint8_t *u)
{
    uint32_t x = 0;
    for (uint32_t i = 0; i < 8u; i++)
        x |= (uint32_t)(c->uid[i] ^ u[i]);
    return x == 0u;
}

/* Commands 0x20..0x2C as one-hot bits, tested with '&': GCC turns an if chain of == tests on the dense command
 * codes into a jump table in flash .rodata (-O2/-O3) or a libgcc __gnu_thumb1_case_* call (-Os). */
#define CB(c) (1u << ((c) - ISO15693_CMD_READ1))
#define M_READ1   CB(ISO15693_CMD_READ1)
#define M_WRITE1  CB(ISO15693_CMD_WRITE1)
#define M_LOCK    CB(ISO15693_CMD_LOCK)
#define M_READN   CB(ISO15693_CMD_READN)
#define M_WRITEN  CB(ISO15693_CMD_WRITEN)
#define M_SELECT  CB(ISO15693_CMD_SELECT)
#define M_RESET   CB(ISO15693_CMD_RESET_RDY)
#define M_WAFI    CB(ISO15693_CMD_WRITE_AFI)
#define M_LAFI    CB(ISO15693_CMD_LOCK_AFI)
#define M_WDSFID  CB(ISO15693_CMD_WRITE_DSFID)
#define M_LDSFID  CB(ISO15693_CMD_LOCK_DSFID)
#define M_SYSINFO CB(ISO15693_CMD_SYSINFO)
#define M_SECSTAT CB(ISO15693_CMD_SECSTAT)
/* write-class commands: Option flag 1 -> every answer waits for the next lone EOF */
#define M_OPT_EOF (M_WRITE1 | M_LOCK | M_WRITEN | M_WAFI | M_LAFI | M_WDSFID | M_LDSFID)

AI uint32_t cmd_bit(uint8_t cmd)
{
    const uint32_t k = (uint32_t)cmd - ISO15693_CMD_READ1;
    return k <= (uint32_t)(ISO15693_CMD_SECSTAT - ISO15693_CMD_READ1) ? 1u << k : 0u;
}

AI void ans_init(const iso15693_vicc_t *v, iso15693_ans_t *a)
{
    a->kind = ISO15693_ANS_NONE;
    a->low_rate = 0;
    a->next_state = v->state;
    a->ign = ISO15693_IGN_NONE;
    a->inv_slot = ISO15693_INV_NONE;
    a->eff = ISO15693_EFF_NONE;
    a->eff_blk = 0;
    a->eff_val = 0;
    a->eff_off = 0;
    a->eff_cnt = 0;
    a->len = 0;
}

AI void ans_ok(iso15693_ans_t *a)
{
    a->kind = ISO15693_ANS_NOW;
    a->buf[0] = 0x00;
    a->len = 1;
}

AI void ans_err(iso15693_ans_t *a, uint8_t code)
{
    a->kind = ISO15693_ANS_NOW;
    a->buf[0] = ISO15693_RSP_ERROR;
    a->buf[1] = code;
    a->len = 2;
    a->eff = ISO15693_EFF_NONE;
    a->eff_cnt = 0;
}

AI void ans_inventory(const iso15693_card_t *c, iso15693_ans_t *a)
{
    volatile uint8_t *b = a->buf;
    b[0] = 0x00;
    b[1] = c->dsfid;
    put(b + 2, c->uid, 8);
    a->kind = ISO15693_ANS_NOW;
    a->len = ISO15693_INV_RSP_LEN;
}

AI void ans_effect(iso15693_ans_t *a, uint8_t eff, uint32_t blk, uint32_t cnt, uint8_t val, uint32_t off)
{
    ans_ok(a);
    a->eff = eff;
    a->eff_blk = (uint8_t)blk;
    a->eff_cnt = (uint16_t)cnt;
    a->eff_val = val;
    a->eff_off = (uint8_t)off;
}

/* the commands addressed to us (mode filter passed, not dual subcarrier) */
AI void process(const iso15693_vicc_t *v, const iso15693_req_t *r, const uint8_t *in, iso15693_ans_t *a)
{
    const iso15693_card_t *c = v->card;
    const uint8_t cmd = r->cmd, pl = r->par_len;
    const uint32_t cm = cmd_bit(cmd);
    const uint8_t *p = r->par;
    const uint32_t opt = (r->flags & ISO15693_REQ_OPTION) ? 1u : 0u;
    const uint32_t cap = a->low_rate ? ISO15693_VICC_TX_MAX_LOW : ISO15693_VICC_TX_MAX;
    const uint32_t nb = c->nblocks, bs = c->bsize;
    const uint32_t poff = (uint32_t)(p - in);
    volatile uint8_t *b = a->buf;

    if (r->flags & ISO15693_REQ_PROTO_EXT) {
        ans_err(a, ISO15693_ERR_FORMAT);   /* [std-check] no protocol extension (> 256 blocks) */
    } else if (cm & M_READ1) {
        if (pl != 1u) {
            ans_err(a, ISO15693_ERR_FORMAT);
        } else if (p[0] >= nb) {
            ans_err(a, ISO15693_ERR_BLK_NA);
        } else {
            const uint32_t blk = p[0];
            uint32_t i = 0;
            b[i++] = 0x00;
            if (opt)
                b[i++] = blk_locked(c, blk) ? 1u : 0u;
            put(b + i, c->mem + blk * bs, bs);
            a->kind = ISO15693_ANS_NOW;
            a->len = (uint16_t)(i + bs);
        }
    } else if (cm & M_WRITE1) {
        if (pl != 1u + bs)
            ans_err(a, ISO15693_ERR_FORMAT);
        else if (p[0] >= nb)
            ans_err(a, ISO15693_ERR_BLK_NA);
        else if (blk_locked(c, p[0]))
            ans_err(a, ISO15693_ERR_LOCKED);
        else
            ans_effect(a, ISO15693_EFF_WRITE, p[0], 1, 0, poff + 1u);
    } else if (cm & M_LOCK) {
        if (pl != 1u)
            ans_err(a, ISO15693_ERR_FORMAT);
        else if (p[0] >= nb)
            ans_err(a, ISO15693_ERR_BLK_NA);
        else if (blk_locked(c, p[0]))
            ans_err(a, ISO15693_ERR_LOCKED_ALR);
        else
            ans_effect(a, ISO15693_EFF_LOCK, p[0], 1, 0, 0);
    } else if (cm & (M_READN | M_SECSTAT)) {
        const bool rd = (cm & M_READN) != 0u;
        if (pl != 2u) {
            ans_err(a, ISO15693_ERR_FORMAT);
        } else {
            const uint32_t first = p[0], cnt = (uint32_t)p[1] + 1u;   /* count - 1 on the air, 16-bit range */
            const uint32_t per = rd ? bs + opt : 1u;
            if (first + cnt > nb) {
                ans_err(a, ISO15693_ERR_BLK_NA);
            } else if (1u + cnt * per > cap) {
                ans_err(a, ISO15693_ERR_UNKNOWN);   /* [std-check] answer longer than the rate's cap */
            } else {
                uint32_t i = 0;
                b[i++] = 0x00;
                for (uint32_t k = 0; k < cnt; k++) {
                    const uint32_t blk = first + k;
                    if (!rd || opt)
                        b[i++] = blk_locked(c, blk) ? 1u : 0u;
                    if (rd) {
                        put(b + i, c->mem + blk * bs, bs);
                        i += bs;
                    }
                }
                a->kind = ISO15693_ANS_NOW;
                a->len = (uint16_t)i;
            }
        }
    } else if (cm & M_WRITEN) {
        const uint32_t cnt = pl >= 2u ? (uint32_t)p[1] + 1u : 0u;
        if (pl < 2u || (uint32_t)pl != 2u + cnt * bs) {
            ans_err(a, ISO15693_ERR_FORMAT);
        } else if ((uint32_t)p[0] + cnt > nb) {
            ans_err(a, ISO15693_ERR_BLK_NA);
        } else {
            uint32_t any = 0;
            for (uint32_t k = 0; k < cnt; k++)
                any |= blk_locked(c, (uint32_t)p[0] + k) ? 1u : 0u;
            if (any)
                ans_err(a, ISO15693_ERR_LOCKED);   /* atomic: nothing written */
            else
                ans_effect(a, ISO15693_EFF_WRITE, p[0], cnt, 0, poff + 2u);
        }
    } else if (cm & M_SELECT) {
        if (!r->addressed) {
            a->ign = ISO15693_IGN_FORMAT;          /* [O-S2.4] Select needs the Address flag */
        } else if (pl != 0u) {
            ans_err(a, ISO15693_ERR_FORMAT);
        } else {
            ans_ok(a);
            a->next_state = ISO15693_ST_SELECTED;
        }
    } else if (cm & M_RESET) {
        if (pl != 0u) {
            ans_err(a, ISO15693_ERR_FORMAT);
        } else {
            ans_ok(a);
            a->next_state = ISO15693_ST_READY;
        }
    } else if (cm & (M_WAFI | M_WDSFID)) {
        const bool afi = (cm & M_WAFI) != 0u;
        if (pl != 1u)
            ans_err(a, ISO15693_ERR_FORMAT);
        else if (afi ? c->afi_locked : c->dsfid_locked)
            ans_err(a, ISO15693_ERR_LOCKED);
        else
            ans_effect(a, afi ? ISO15693_EFF_WRITE_AFI : ISO15693_EFF_WRITE_DSFID, 0, 0, p[0], 0);
    } else if (cm & (M_LAFI | M_LDSFID)) {
        const bool afi = (cm & M_LAFI) != 0u;
        if (pl != 0u)
            ans_err(a, ISO15693_ERR_FORMAT);
        else if (afi ? c->afi_locked : c->dsfid_locked)
            ans_err(a, ISO15693_ERR_LOCKED_ALR);
        else
            ans_effect(a, afi ? ISO15693_EFF_LOCK_AFI : ISO15693_EFF_LOCK_DSFID, 0, 0, 0, 0);
    } else if (cm & M_SYSINFO) {
        if (pl != 0u) {
            ans_err(a, ISO15693_ERR_FORMAT);
        } else {
            b[0] = 0x00;
            b[1] = 0x0F;                           /* DSFID, AFI, memory size, IC reference */
            put(b + 2, c->uid, 8);
            b[10] = c->dsfid;
            b[11] = c->afi;
            b[12] = (uint8_t)(nb - 1u);
            b[13] = (uint8_t)((bs - 1u) & 0x1Fu);
            b[14] = c->ic_ref;
            a->kind = ISO15693_ANS_NOW;
            a->len = ISO15693_SYSINFO_MAX;
        }
    } else if (ISO15693_IS_CUSTOM(cmd)) {
        /* own mfg (checked by the caller) */
        if (!c->on_custom) {
            ans_err(a, ISO15693_ERR_NOT_SUPP);
        } else {
            const uint32_t len = c->on_custom(c->ctx, r, a->buf, ISO15693_VICC_TX_MAX);
            if (len > cap)
                ans_err(a, ISO15693_ERR_UNKNOWN);
            else if (len) {
                a->kind = ISO15693_ANS_NOW;
                a->len = (uint16_t)len;
            }
        }
    } else {
        ans_err(a, ISO15693_ERR_NOT_SUPP);
    }

    if (opt && (cm & M_OPT_EOF) && a->kind == ISO15693_ANS_NOW)
        a->kind = ISO15693_ANS_ON_EOF;             /* every answer, errors included, on the next EOF */
}

void RF_RAMFUNC(iso15693_vicc_prepare)(const iso15693_vicc_t *v, const uint8_t *in, uint32_t n, iso15693_ans_t *a)
{
    ans_init(v, a);
    const iso15693_card_t *c = v->card;
    iso15693_req_t r;
    if (!card_valid(c) || !iso15693_parse_req(in, n, &r)) {   /* [D-S2.3] an invalid card is never served */
        a->ign = ISO15693_IGN_FORMAT;
        return;
    }
    const uint8_t fl = r.flags, st = v->state;
    const bool dual = (fl & ISO15693_REQ_SUBCARRIER) != 0u;
    const uint8_t ign_silent = dual ? ISO15693_IGN_DUAL_SUB : ISO15693_IGN_NOT_US;
    a->low_rate = (fl & ISO15693_REQ_DATA_RATE) ? 0u : 1u;

    if (r.inventory) {
        /* b3 = 1: only Inventory; never an error answer [std-check] */
        if (r.cmd != ISO15693_CMD_INVENTORY || (fl & ISO15693_REQ_PROTO_EXT)) {
            a->ign = dual ? ISO15693_IGN_DUAL_SUB : ISO15693_IGN_FORMAT;
            return;
        }
        if (st == ISO15693_ST_QUIET || (r.afi_present && !iso15693_afi_match(r.afi, c->afi)) ||
            !iso15693_mask_match(c->uid, r.mask, r.mask_len)) {
            a->ign = ign_silent;
            return;
        }
        if (dual) {
            a->ign = ISO15693_IGN_DUAL_SUB;        /* no answer, no new round */
            return;
        }
        uint8_t s = 0;
        if (r.nslots == 16u) {
            s = iso15693_inv_slot(c->uid, r.mask_len);
            a->inv_slot = s;
        }
        if (s == 0u)
            ans_inventory(c, a);
        return;
    }

    if (r.cmd == ISO15693_CMD_INVENTORY) {
        a->ign = dual ? ISO15693_IGN_DUAL_SUB : ISO15693_IGN_FORMAT;   /* Inventory without b3 */
        return;
    }
    /* mode filter [std-check] */
    const bool ours = r.addressed && uid_is(c, r.uid);
    if (r.addressed && r.selected) {
        a->ign = ign_silent;
        return;
    }
    if (r.addressed && !ours) {
        if (r.cmd == ISO15693_CMD_SELECT && st == ISO15693_ST_SELECTED)
            a->next_state = ISO15693_ST_READY;     /* another VICC is selected: no answer, also with dual sub */
        a->ign = ign_silent;
        return;
    }
    if (!r.addressed && (r.selected ? st != ISO15693_ST_SELECTED : st == ISO15693_ST_QUIET)) {
        a->ign = ign_silent;
        return;
    }
    if (ISO15693_IS_CUSTOM(r.cmd) && r.mfg != c->uid[6]) {
        a->ign = ign_silent;                       /* foreign manufacturer */
        return;
    }
    if (r.cmd == ISO15693_CMD_STAY_QUIET) {
        /* never answers; needs the Address flag [O-S2.4] */
        if (!r.addressed || r.par_len != 0u)
            a->ign = dual ? ISO15693_IGN_DUAL_SUB : ISO15693_IGN_FORMAT;
        else {
            a->next_state = ISO15693_ST_QUIET;
            if (dual)
                a->ign = ISO15693_IGN_DUAL_SUB;
        }
        return;
    }
    if (dual) {
        a->ign = ISO15693_IGN_DUAL_SUB;            /* answer and answer-tied effects suppressed */
        return;
    }
    process(v, &r, in, a);
}

void RF_RAMFUNC(iso15693_vicc_commit)(iso15693_vicc_t *v, const uint8_t *in, uint32_t n, const iso15693_ans_t *a,
                                      bool sent)
{
    /* new-frame rule: the round ends and a pending answer is dropped before this frame's own effects */
    v->inv_slot = ISO15693_INV_NONE;
    v->inv_cur = 0;
    v->inv_low = 0;
    v->pend_len = 0;
    if (a->kind == ISO15693_ANS_NOW && !sent)
        return;                                    /* late: nothing of this frame applies */
    v->state = a->next_state;
    if (a->inv_slot != ISO15693_INV_NONE) {
        v->inv_slot = a->inv_slot;
        v->inv_cur = 0;
        v->inv_low = a->low_rate;
    }
    if (a->kind == ISO15693_ANS_ON_EOF && a->len >= 1u && a->len <= sizeof(v->pend)) {
        put(v->pend, a->buf, a->len);
        v->pend_len = (uint8_t)a->len;
        v->pend_low = a->low_rate;
    }
    iso15693_card_t *c = v->card;
    const uint8_t e = card_valid(c) ? a->eff : ISO15693_EFF_NONE;   /* [D-S2.3] */
    if (e & ISO15693_EFF_WRITE) {
        const uint32_t bs = c->bsize, len = (uint32_t)a->eff_cnt * bs;
        if (in && (uint32_t)a->eff_blk + a->eff_cnt <= c->nblocks && a->eff_off + len <= n)
            put(c->mem + (uint32_t)a->eff_blk * bs, in + a->eff_off, len);
    } else if (e & ISO15693_EFF_LOCK) {
        if (a->eff_blk < c->nblocks)
            c->lock[a->eff_blk >> 3] = (uint8_t)(c->lock[a->eff_blk >> 3] | (1u << (a->eff_blk & 7u)));
    } else if (e & ISO15693_EFF_WRITE_AFI) {
        c->afi = a->eff_val;
    } else if (e & ISO15693_EFF_LOCK_AFI) {
        c->afi_locked = 1;
    } else if (e & ISO15693_EFF_WRITE_DSFID) {
        c->dsfid = a->eff_val;
    } else if (e & ISO15693_EFF_LOCK_DSFID) {
        c->dsfid_locked = 1;
    }
}

void RF_RAMFUNC(iso15693_vicc_prepare_eof)(const iso15693_vicc_t *v, iso15693_ans_t *a)
{
    ans_init(v, a);
    if (v->inv_slot != ISO15693_INV_NONE) {
        if ((uint32_t)v->inv_cur + 1u == v->inv_slot) {
            ans_inventory(v->card, a);
            a->low_rate = v->inv_low;
        }
        return;
    }
    if (v->pend_len) {
        put(a->buf, v->pend, v->pend_len);
        a->len = v->pend_len;
        a->low_rate = v->pend_low;
        a->kind = ISO15693_ANS_NOW;
    }
}

void RF_RAMFUNC(iso15693_vicc_commit_eof)(iso15693_vicc_t *v, const iso15693_ans_t *a, bool sent)
{
    (void)a;
    (void)sent;   /* a slot that was answered late is gone as well: the VCD has moved on */
    v->pend_len = 0;
    if (v->inv_slot != ISO15693_INV_NONE) {
        v->inv_cur++;
        if (v->inv_cur >= v->inv_slot) {
            v->inv_slot = ISO15693_INV_NONE;       /* our slot has passed: the round is over for us */
            v->inv_cur = 0;
            v->inv_low = 0;
        }
    }
}

void RF_RAMFUNC(iso15693_vicc_frame_error)(iso15693_vicc_t *v)
{
    v->inv_slot = ISO15693_INV_NONE;
    v->inv_cur = 0;
    v->inv_low = 0;
    v->pend_len = 0;
}

void RF_RAMFUNC(iso15693_vicc_reset)(iso15693_vicc_t *v)
{
    v->state = ISO15693_ST_READY;
    v->inv_slot = ISO15693_INV_NONE;
    v->inv_cur = 0;
    v->inv_low = 0;
    v->pend_len = 0;
    v->pend_low = 0;
}

bool iso15693_card_ok(const iso15693_card_t *c)
{
    return card_valid(c);
}

bool iso15693_vicc_init(iso15693_vicc_t *v, iso15693_card_t *card)
{
    v->card = card;
    for (uint32_t i = 0; i < sizeof(v->pend); i++)
        v->pend[i] = 0;
    iso15693_vicc_reset(v);
    return iso15693_card_ok(card);
}
