// SPDX-License-Identifier: MIT
/* ISO 14443-3 Type B PICC state machine (iso14b_picc.h; docs/m2c-iso14b-design.md §9.2). */
#include "iso14b_picc.h"

#define RNG_FALLBACK 0x2545F491u

void iso14b_picc_init(iso14b_picc_t *p, const iso14b_card_t *card, uint32_t seed)
{
    p->card = card;
    p->rng = seed ? seed : RNG_FALLBACK;
    iso14b_picc_reset(p);
}

/* RF_RAMFUNC [D-S4.2]: the S4 tag engine calls it from SRAM on a field gap */
void RF_RAMFUNC(iso14b_picc_reset)(iso14b_picc_t *p)
{
    p->state = ISO14B_ST_IDLE;
    p->slot = 0;
    p->ext = 0;
}

size_t iso14b_picc_atqb(const iso14b_picc_t *p, uint8_t *out)
{
    const iso14b_card_t *c = p->card;
    if (!out || (c->proto_len != 3u && c->proto_len != 4u))
        return 0;
    out[0] = ISO14B_CMD_ATQB;
    for (uint32_t i = 0; i < 4u; i++) {
        out[1u + i] = c->pupi[i];
        out[5u + i] = c->app[i];
    }
    for (uint32_t i = 0; i < c->proto_len; i++)
        out[9u + i] = c->proto[i];
    return 9u + c->proto_len;
}

/* volatile stores: the copy loops must never become a memcpy call (RF_RAMFUNC: no libc) */
static inline __attribute__((always_inline)) void put(volatile uint8_t *d, const uint8_t *s, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++)
        d[i] = s[i];
}

static inline __attribute__((always_inline)) bool pupi_is(const iso14b_card_t *c, const uint8_t *d)
{
    return d[0] == c->pupi[0] && d[1] == c->pupi[1] && d[2] == c->pupi[2] && d[3] == c->pupi[3];
}

/* ATQB answer into the answer record: the card image, no division. */
static inline __attribute__((always_inline)) void answer_atqb(const iso14b_card_t *c, iso14b_ans_t *a,
                                                               uint8_t next_state, uint8_t slot, uint8_t ext)
{
    /* ProtInfo is 3 bytes, 4 only for a 4-byte card AND a PCD that set REQB b5; any other proto_len is clamped */
    const uint32_t plen = (c->proto_len == 4u && ext) ? 4u : 3u;
    volatile uint8_t *b = a->buf;
    b[0] = ISO14B_CMD_ATQB;
    put(b + 1, c->pupi, 4);
    put(b + 5, c->app, 4);
    put(b + 9, c->proto, plen);
    a->kind = ISO14B_ANS_ATQB;
    a->len = (uint8_t)(9u + plen);
    a->next_state = next_state;
    a->slot = slot;
}

/* REQB / WUPB accepted: draw R = 1 + (rng & (N - 1)); R == 1 answers (ATQB, READY_DECL), else READY_REQ. */
static inline __attribute__((always_inline)) void draw(iso14b_picc_t *p, uint8_t n_exp, uint8_t ext, iso14b_ans_t *a)
{
    uint32_t x = p->rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    p->rng = x;
    const uint8_t r = (uint8_t)(1u + (x & ((1u << n_exp) - 1u)));
    if (r == 1u) {
        answer_atqb(p->card, a, ISO14B_ST_READY_DECL, 1, ext);
    } else {
        a->next_state = ISO14B_ST_READY_REQ;
        a->slot = r;
    }
}

void RF_RAMFUNC(iso14b_picc_prepare)(iso14b_picc_t *p, const uint8_t *in, uint32_t n, iso14b_ans_t *a)
{
    const iso14b_card_t *c = p->card;
    a->kind = ISO14B_ANS_NONE;
    a->len = 0;
    a->next_state = p->state;
    a->slot = p->slot;
    a->ext = p->ext;
    if (n == 0u)
        return;

    const uint8_t st = p->state;
    uint8_t afi, n_exp;
    bool wupb, ext = false;

    if (iso14b_parse_reqb(in, n, &afi, &n_exp, &wupb, &ext)) {
        if (!iso14b_afi_match(afi, c->afi))
            return;
        /* REQB/WUPB in ACTIVE is ignored (ISO-DEP state, the contract); REQB in HALT too */
        if (st == ISO14B_ST_IDLE || st == ISO14B_ST_READY_REQ || st == ISO14B_ST_READY_DECL ||
            (st == ISO14B_ST_HALT && wupb))
        {
            a->ext = ext ? 1u : 0u;
            draw(p, n_exp, a->ext, a);
        }
        return;
    }

    if (st == ISO14B_ST_READY_REQ) {
        if ((int)p->slot == iso14b_parse_slot_marker(in, n))
            answer_atqb(c, a, ISO14B_ST_READY_DECL, p->slot, p->ext);
        return;
    }

    if (st == ISO14B_ST_READY_DECL || st == ISO14B_ST_ACTIVE) {
        if (n == ISO14B_HLTB_LEN && in[0] == ISO14B_CMD_HLTB && pupi_is(c, in + 1)) {
            a->kind = ISO14B_ANS_OTHER;
            a->len = 1;
            a->buf[0] = 0x00;
            a->next_state = ISO14B_ST_HALT;
            return;
        }
        if (st == ISO14B_ST_READY_DECL) {
            if (n >= ISO14B_ATTRIB_MIN && in[0] == ISO14B_CMD_ATTRIB && pupi_is(c, in + 1)) {
                a->kind = ISO14B_ANS_OTHER;
                a->len = 1;
                a->buf[0] = c->attrib_cid_echo ? (uint8_t)(in[8] & 0x0Fu) : 0u;   /* MBLI 0 | CID */
                a->next_state = ISO14B_ST_ACTIVE;
            }
            return;
        }
        /* ACTIVE: any other frame goes to the personality */
        if (c->on_frame) {
            uint32_t len = c->on_frame(c->ctx, in, n, a->buf, ISO14B_PICC_TX_MAX);
            if (len > ISO14B_PICC_TX_MAX)
                len = ISO14B_PICC_TX_MAX;
            if (len) {
                a->kind = ISO14B_ANS_OTHER;
                a->len = (uint8_t)len;
            }
        }
    }
    /* IDLE / HALT / READY_REQ leftovers: ignored */
}

void RF_RAMFUNC(iso14b_picc_commit)(iso14b_picc_t *p, const iso14b_ans_t *a, bool sent)
{
    if (a->kind != ISO14B_ANS_NONE && !sent)
        return;
    p->state = a->next_state;
    p->slot = a->slot;
    p->ext = a->ext;
}
