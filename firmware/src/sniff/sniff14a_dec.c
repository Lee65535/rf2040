// SPDX-License-Identifier: MIT
/* Tag-on 14A sniff decoder (docs/m3-design.md §8.2); see sniff14a_dec.h. Written fresh for rf2040. */
#include "sniff14a_dec.h"

#include <stddef.h>

/* M3-S6 (docs/m3-design.md §8.2 budget, D-S6.6): in the app image the sniffer's per-word decode path runs
 * from SRAM (RF_SNIFF_DECODE_RAM=1 for this file, CMakeLists.txt app branch); every other build (the demos,
 * the host tests) compiles exactly the code it compiled before. */
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
#define SNIFF_RAM(name) __attribute__((section(".time_critical.sniff." #name))) name
#else
#define SNIFF_RAM(name) name
#endif

#define SPLIT_NONE 8u

/* a * k for k < 2^16 as 64 bits without the 64-bit multiply helper (M0+: 32x32->32 MULS only) */
static inline uint64_t SNIFF_RAM(mul_small)(uint32_t a, uint32_t k)
{
    return ((uint64_t)((a >> 16) * k) << 16) + (uint64_t)((a & 0xFFFFu) * k);
}

uint32_t SNIFF_RAM(rf_sniff_cyc_to_nfc)(uint64_t cyc, uint32_t cycles_per_fc)
{
    if (cycles_per_fc == 0u) {
        return 0u;
    }
    const uint32_t hi = (uint32_t)(cyc >> 32);
    const uint32_t lo = (uint32_t)cyc;
    uint32_t rem = 0u, q = 0u;
    /* high word: only the remainder matters (the quotient's high part is dropped, t_nfc wraps) */
    for (int32_t i = 31; i >= 0; i--) {
        rem = (rem << 1) | ((hi >> (uint32_t)i) & 1u);
        if (rem >= cycles_per_fc) {
            rem -= cycles_per_fc;
        }
    }
    for (int32_t i = 31; i >= 0; i--) {
        rem = (rem << 1) | ((lo >> (uint32_t)i) & 1u);
        q <<= 1;
        if (rem >= cycles_per_fc) {
            rem -= cycles_per_fc;
            q |= 1u;
        }
    }
    return q;
}

uint16_t SNIFF_RAM(rf_sniff_crc_a)(const uint8_t *d, uint32_t n)
{
    uint32_t crc = 0x6363u;
    for (uint32_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (uint32_t b = 0; b < 8u; b++) {
            crc = (crc & 1u) ? (crc >> 1) ^ 0x8408u : crc >> 1;
        }
    }
    return (uint16_t)crc;
}

static inline bool pow2(uint32_t v)
{
    return v != 0u && (v & (v - 1u)) == 0u;
}

bool rf_sniff_dec_init(rf_sniff_dec_t *d, const rf_sniff_dec_cfg_t *c)
{
    if (d == NULL) {
        return false;
    }
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0; i < sizeof *d; i++) {
        p[i] = 0u;
    }
    if (c == NULL || c->cycles_per_fc == 0u || c->cycles_per_fc > 0xFFFFu || c->cycles_per_tick == 0u ||
        c->cycles_per_tick > 0xFFFFu || c->env == NULL || !pow2(c->env_words) || c->pw == NULL ||
        !pow2(c->pw_words) || c->edges == NULL || c->edges_max == 0u || c->tbits == NULL ||
        c->tbits_max == 0u || c->rwords == NULL || c->rbits_max < 32u || c->pk_data == NULL ||
        c->pk_par == NULL || c->ring == NULL) {
        return false;
    }
    d->c = *c;
    d->c.rbits_max &= ~31u;
    rf_env_edge_cfg_default(&d->ec, c->cycles_per_fc, c->env_count_cycles, c->env_off_start, c->env_off_end);
    d->ec.flags |= RF_ENV_EDGE_WAIT_PAUSES;
    if (!rf_env_edge_init(&d->es, &d->ec, 0u)) {
        return false;
    }
    d->tc.flags = RF_TAG14A_LENIENT;    /* a sniffer records what it saw: violations flag the record */
    d->rc.count_cycles = 1u;
    d->rc.cycles_per_fc = c->cycles_per_fc;
    d->eof_ticks = RF_TAG14A_EOF_SILENCE_NFC * RF_TAG_TICKS_PER_FC;
    d->eof_cyc = RF_TAG14A_EOF_SILENCE_NFC * c->cycles_per_fc;
    d->split = SPLIT_NONE;
    d->ok = 1u;
    return true;
}

void rf_sniff_dec_restart(rf_sniff_dec_t *d, uint64_t t0)
{
    if (d == NULL || !d->ok) {
        return;
    }
    d->t0 = t0;
    d->env_rd = 0u;
    d->pw_rd = 0u;
    d->p_abs = 0u;
    d->p_tick = 0u;
    d->now = 0u;
    d->r_open = 0u;
    d->split = SPLIT_NONE;
#if RF_SYS_PER_FC == 10
    d->reply_bits = 0u;
#endif
    rf_env_edge_restart(&d->es, 0u);
    d->st.restarts++;
}

#if RF_SYS_PER_FC == 10
/* The low-clock diagnostic session has a small, closed set of test exchanges. Decide
 * BEFORE touching the record ring. Every reader frame supersedes a pending reply, and
 * only one card frame can consume it. There is no raw capture option in this mode. */
static bool SNIFF_RAM(public_frame)(rf_sniff_dec_t *d, uint32_t nb, uint64_t sof, uint8_t flags)
{
    const uint32_t expected = d->reply_bits;
    d->reply_bits = 0u;
    if (nb == 0u || (flags & (RF_SNIFF_F_TRUNC | RF_SNIFF_F_ERR))) return false;
    const bool crc = (flags & RF_SNIFF_F_CRC_OK) != 0u;
    if (flags & RF_SNIFF_F_DIR_T2R) {
        /* Reject stale, early and unsolicited replies. Allow one subcarrier period
         * of timing error at the 1172/fc minimum and up to 5 ms on a test fixture. */
        const uint64_t delay = sof - d->request_end;
        return nb == expected && delay >= (1172u - 16u) * RF_SYS_PER_FC &&
               delay <= 67800u * RF_SYS_PER_FC &&
               (!d->reply_crc || crc);
    }
    if (flags & RF_SNIFF_F_PAR_ERR) return false;
    const uint8_t *b = d->c.pk_data;
    d->request_end = d->r_last_abs;
    d->reply_crc = 0u;
    if (nb == 7u && (b[0] == 0x26u || b[0] == 0x52u)) {   /* REQA / WUPA */
        d->reply_bits = 16u;
    } else if (nb >= 16u && (b[0] == 0x93u || b[0] == 0x95u || b[0] == 0x97u)) {
        const uint32_t nvb = b[1];
        if (nvb == 0x70u && nb == 72u && crc) {             /* SELECT */
            d->reply_bits = 24u;
            d->reply_crc = 1u;
        } else if (nb < 56u && nvb == ((nb >> 3) << 4) + (nb & 7u)) {
            d->reply_bits = (uint16_t)(56u - nb);           /* ANTICOLLISION incl. split */
        }
    } else if (nb == 32u && b[0] == 0x30u && crc) {         /* READ */
        d->reply_bits = 18u * 8u;
        d->reply_crc = 1u;
    } else if (nb == 40u && b[0] == 0x3au && crc && b[2] >= b[1]) {
        const uint32_t pages = 1u + b[2] - b[1];           /* FAST_READ, up to 128 data bytes */
        if (pages <= 32u) {
            d->reply_bits = (uint16_t)((pages * 4u + 2u) * 8u);
            d->reply_crc = 1u;
        }
    }
    return d->reply_bits != 0u;
}
#endif

/* framed bits -> one record */
static void SNIFF_RAM(emit)(rf_sniff_dec_t *d, const uint8_t *framed, uint32_t nframed, uint32_t first_bits,
                 uint64_t sof, uint8_t flags)
{
    uint32_t nbits = 0u;
    if (!rf_sniff_pack_14a(framed, nframed, first_bits, d->c.pk_data, RF_SNIFF_NBITS_MAX / 8u, d->c.pk_par,
                           RF_SNIFF_NBITS_MAX / 64u, &nbits)) {
        flags |= RF_SNIFF_F_PAR_ERR;
    }
    if (nframed > (RF_SNIFF_NBITS_MAX / 8u) * 9u) {
        flags |= RF_SNIFF_F_TRUNC;
    }
    if (first_bits == SPLIT_NONE && (nbits & 7u) == 0u && nbits >= 24u) {
        const uint32_t n = nbits >> 3;
        const uint16_t crc = rf_sniff_crc_a(d->c.pk_data, n - 2u);
        if (d->c.pk_data[n - 2u] == (uint8_t)crc && d->c.pk_data[n - 1u] == (uint8_t)(crc >> 8)) {
            flags |= RF_SNIFF_F_CRC_OK;
        }
    }
#if RF_SYS_PER_FC == 10
    if (!public_frame(d, nbits, sof, flags)) return;
#endif
    rf_sniff_rec_t h;
    h.t_nfc = rf_sniff_cyc_to_nfc(d->t0 + sof, d->c.cycles_per_fc);
    h.flags = flags;
    h.proto = RF_SNIFF_PROTO_14A;
    h.nbits = (uint16_t)nbits;
    (void)rf_sniff_rec_put(d->c.ring, &h, d->c.pk_data, d->c.pk_par);
}

static void SNIFF_RAM(reader_close)(rf_sniff_dec_t *d)
{
    rf_tag14a_info_t info;
    const rf_status_t s = rf_tag14a_dec_finish(&d->td, &info);
    d->r_open = 0u;
    uint32_t nb = info.nbits;
    uint8_t fl = 0u;
    if (s == RF_NORESP || nb == 0u) {
#if RF_SYS_PER_FC == 10
        d->reply_bits = 0u;
#endif
        d->st.r_noframe++;
        return;
    }
    if (nb > d->c.rbits_max) {
        nb = d->c.rbits_max;
        fl |= RF_SNIFF_F_TRUNC;
    }
    if (s != RF_OK || info.violations != 0u) {
        fl |= RF_SNIFF_F_ERR;
        d->st.r_err++;
    }
    d->st.r_frames++;
    emit(d, (const uint8_t *)d->c.rwords, nb, SPLIT_NONE, d->r_sof_abs, fl);
    /* split anticollision (ISO/IEC 14443-3 6.5.3.x): SEL cascade code + NVB naming a partial byte */
    const uint8_t *b = d->c.pk_data;
    d->split = SPLIT_NONE;
    if (s == RF_OK && nb >= 18u && (b[0] == 0x93u || b[0] == 0x95u || b[0] == 0x97u) && (b[1] & 7u) != 0u &&
        b[1] < 0x70u) {
        d->split = (uint8_t)(8u - (b[1] & 7u));
    }
}

#if RF_SYS_PER_FC == 10
/* At 135.6 MHz there is time for one pass over a burst. The passive meter already gives us one
 * START near the middle of each active subcarrier period. Centre the grid on the SOF's first
 * START and count distinct pulses in the two halves of each bit. A valid SOF is a D symbol.
 * Unlike the reader's lattice search, this assumes a clean leading edge (docs/sniff-r10.md).
 * All times here are burst-relative: at most 8192 edges x 384/fc plus the 128/fc lead. */
static rf_status_t SNIFF_RAM(card_burst)(const rf_sniff_dec_t *d, rf_rx14a_info_t *info)
{
    const uint32_t *e = d->c.edges;
    const uint32_t n = d->es.nedges;
    const uint32_t half = 64u * d->c.cycles_per_fc;
    const uint32_t mid = half >> 3;  /* half a subcarrier period, also the deglitch distance */
    uint32_t i = 0u;
    uint32_t nb = 0u;
    bool locked = false;
    rf_status_t status = RF_OK;
    uint32_t g = 0u, last = 0u;
    while (i < n) {
        if (!locked) {
            g = e[i] > mid ? e[i] - mid : 0u;
            last = e[i] - mid;  /* unsigned difference below accepts the first START even at zero */
        }
        uint32_t a = 0u, b = 0u;
        uint32_t first = e[i];
        while (i < n && e[i] < g + 2u * half) {
            const uint32_t t = e[i++];
            if (t - last < mid) continue;
            last = t;
            if (t < g + half) a++;
            else b++;
        }
        if (!locked) {
            if (a < 2u || b >= 2u) continue;
            locked = true;
            info->sof_cycle = g;
        } else {
            if (a < 2u && b < 2u) break;  /* quiet bit = EOF */
            if (nb >= d->c.tbits_max) {
                status = RF_PARAM;
                break;
            }
            if (a >= 2u && b >= 2u) status = RF_COLLISION;
            if ((nb & 7u) == 0u) d->c.tbits[nb >> 3] = 0u;
            if (a >= 2u) d->c.tbits[nb >> 3] |= (uint8_t)(1u << (nb & 7u));
            nb++;
        }
        /* Follow slow drift between the external carrier and clk_sys. Ignore a missing first
         * pulse or an outlier instead of shifting the grid by a full subcarrier period. */
        const uint32_t expected = g + (a >= 2u ? 0u : half);
        if (first >= expected && first - expected < 2u * mid) {
            const int32_t error = (int32_t)(first - expected) - (int32_t)mid;
            g += (uint32_t)(error / 4);
        }
        g += 2u * half;
    }
    info->nbits = nb;
    return nb != 0u ? status : RF_NORESP;
}
#endif

static void SNIFF_RAM(card_close)(rf_sniff_dec_t *d)
{
    rf_rx14a_info_t info;
    info.nbits = 0u;
#if RF_SYS_PER_FC == 10
    const rf_status_t s = card_burst(d, &info);
#else
    const rf_status_t s = rf_rx14a_decode(d->c.edges, d->es.nedges, &d->rc, d->c.tbits, d->c.tbits_max, &info);
#endif
    uint8_t fl = RF_SNIFF_F_DIR_T2R;
    if (d->es.full) {
        fl |= RF_SNIFF_F_TRUNC;
    }
    if ((s != RF_OK && s != RF_COLLISION && s != RF_FRAMEERR && s != RF_PARAM) || info.nbits == 0u) {
        d->st.t_noframe++;
    } else {
        uint32_t nb = info.nbits;
        if (nb > d->c.tbits_max) {
            nb = d->c.tbits_max;
        }
        if (s == RF_COLLISION) {
            fl |= RF_SNIFF_F_COLL;
            d->st.t_coll++;
        } else if (s != RF_OK) {
            fl |= RF_SNIFF_F_ERR;   /* RF_FRAMEERR; RF_PARAM = more bits than tbits_max (+ TRUNC) */
            if (s == RF_PARAM) {
                fl |= RF_SNIFF_F_TRUNC;
            }
            d->st.t_err++;
        }
        d->st.t_frames++;
        emit(d, d->c.tbits, nb, d->split, d->es.base + info.sof_cycle, fl);
        d->split = SPLIT_NONE;
    }
    rf_env_edge_take(&d->es);
}

/* Env words up to env_wr (at most max). Closes bursts in time order: by a later START (inside
 * rf_env_to_edges) or, once every env word before it is consumed, by time up to min(horizon, cap). */
static uint32_t SNIFF_RAM(env_run)(rf_sniff_dec_t *d, uint32_t env_wr, uint64_t cap, uint32_t max)
{
    const uint32_t mask = d->c.env_words - 1u;
    /* A later START can close a burst inside the adapter, before the silence
     * check below. While a reader frame is open bound BOTH ways to close it,
     * so even a poll spanning multiple replies emits the reader first. */
    const uint64_t known = d->es.known;
    if (known > cap && known - cap > d->ec.gate_pre) {
        d->es.known = cap + d->ec.gate_pre;
    }
    uint32_t used = 0u;
    for (;;) {
        if (d->es.ready) {
            card_close(d);
            continue;
        }
        const uint32_t avail = env_wr - d->env_rd;
        bool drained = avail == 0u;
        if (!drained) {
            if (used >= max) {
                break;
            }
            const uint32_t idx = d->env_rd & mask;
            uint32_t n = d->c.env_words - idx;
            if (n > avail) n = avail;
            if (n > max - used) n = max - used;
            const uint32_t k = rf_env_to_edges(&d->c.env[idx], n, &d->ec, d->c.edges, d->c.edges_max, &d->es);
            d->env_rd += k;
            used += k;
            d->st.env_words += k;
            if (d->es.ready) {
                continue;
            }
            if (k == n && d->env_rd != env_wr) {
                continue;         /* ring end or max: the loop head decides */
            }
            drained = k == n;
            /* drained, or k < n: stopped at the pause horizon; every word before it is consumed */
        }
        uint64_t e = d->es.known > d->ec.gate_pre ? d->es.known - d->ec.gate_pre : 0u;
        if (drained && e > d->now) {
            e = d->now;           /* the env ring is complete only up to now */
        }
        if (e > cap) {
            e = cap;
        }
        if (rf_env_edge_now(&d->es, &d->ec, e)) {
            card_close(d);
            continue;
        }
        break;
    }
    d->es.known = known;
    return used;
}

/* While a reader frame is open, card bursts may close only up to its own close time (the env channel
 * may already hold words past it): a card frame after it is recorded after it. */
static inline uint64_t SNIFF_RAM(close_cap)(const rf_sniff_dec_t *d)
{
    return d->r_open ? d->r_last_abs + d->eof_cyc : UINT64_MAX;
}

static inline uint64_t SNIFF_RAM(next_pause)(const rf_sniff_dec_t *d)
{
    const uint32_t w = d->c.pw[d->pw_rd & (d->c.pw_words - 1u)];
    return d->p_abs + mul_small(2u * w + 5u, d->c.cycles_per_tick);
}

uint32_t SNIFF_RAM(rf_sniff_dec_poll)(rf_sniff_dec_t *d, uint32_t env_wr, uint32_t pw_wr, uint64_t now, uint32_t max_words)
{
    if (d == NULL || !d->ok) {
        return 0u;
    }
    const uint32_t pmask = d->c.pw_words - 1u;
    uint32_t used = 0u;
    if (now > d->now) {
        d->now = now;
    }
    for (;;) {
        const uint32_t used0 = used;
        const uint32_t closed0 = d->st.r_frames + d->st.r_noframe + d->st.t_frames + d->st.t_noframe;

        /* 1. pause words: reader decoder + the gating list */
        while (d->pw_rd != pw_wr && used < max_words) {
            const uint32_t w = d->c.pw[d->pw_rd & pmask];
            const uint32_t ticks = 2u * w + 5u;              /* rf_tag_interval_ticks */
            const uint32_t tick = d->p_tick + ticks;
            const uint64_t p = d->p_abs + mul_small(ticks, d->c.cycles_per_tick);
            if (p > d->now) {
                break;   /* later than the time both rings are complete to: the next poll (order) */
            }
            if (d->r_open && tick - d->r_last_tick > d->eof_ticks) {
                /* the open reader frame ended at r_last + EOF: card frames closing before it first */
                rf_env_edge_known(&d->es, p - 1u);
                used += env_run(d, env_wr, d->r_last_abs + d->eof_cyc, UINT32_MAX);
                reader_close(d);
            }
            if (rf_env_edge_pause_room(&d->es) == 0u) {
                /* the env channel forgets pauses as it advances */
                rf_env_edge_known(&d->es, p - 1u);
                used += env_run(d, env_wr, close_cap(d), max_words - used);
                if (used >= max_words) {
                    break;
                }
                /* still full with every env word up to p <= now consumed (>= 16 pauses inside one
                 * gate window: noise, never legal Miller): feed anyway, the oldest is dropped
                 * (pause_lost) */
            }
            d->p_tick = tick;
            d->p_abs = p;
            d->pw_rd++;
            used++;
            d->st.pw_words++;
            rf_env_edge_pause(&d->es, &d->ec, p);
            if (!d->r_open) {
                rf_tag14a_dec_start(&d->td, &d->tc, d->c.rwords, d->c.rbits_max, tick);
                d->r_open = 1u;
                d->r_sof_abs = p;
            } else {
                rf_tag14a_dec_step(&d->td, tick);
            }
            d->r_last_tick = tick;
            d->r_last_abs = p;
        }

        /* 2. pause horizon: complete up to the next unread pause, or up to now */
        const bool p_drained = d->pw_rd == pw_wr;
        rf_env_edge_known(&d->es, p_drained ? d->now : next_pause(d) - 1u);

        /* 3. a reader frame followed by silence closes by time */
        if (d->r_open && p_drained && d->now > d->r_last_abs + d->eof_cyc) {
            used += env_run(d, env_wr, d->r_last_abs + d->eof_cyc, UINT32_MAX);
            reader_close(d);
        }

        /* 4. env words up to the horizon */
        if (used < max_words) {
            used += env_run(d, env_wr, close_cap(d), max_words - used);
        }

        const uint32_t closed = d->st.r_frames + d->st.r_noframe + d->st.t_frames + d->st.t_noframe;
        if (used >= max_words || (used == used0 && closed == closed0)) {
            break;
        }
    }
    return used;
}
