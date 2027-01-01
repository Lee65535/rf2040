// SPDX-License-Identifier: MIT
/* Env-word -> edge adapter (docs/m3-design.md §8.2); see env_edges.h. Written fresh for rf2040. */
#include "env_edges.h"
#include "rf_ratio.h"

#include <stddef.h>

/* M3-S6 (docs/m3-design.md §8.2 budget, D-S6.6): in the app image the sniffer's per-word decode path runs
 * from SRAM (RF_SNIFF_DECODE_RAM=1 for this file, CMakeLists.txt app branch); every other build (the demos,
 * the host tests) compiles exactly the code it compiled before. */
#if defined(RF_SNIFF_DECODE_RAM) && RF_SNIFF_DECODE_RAM
#define SNIFF_RAM(name) __attribute__((section(".time_critical.sniff." #name))) name
#else
#define SNIFF_RAM(name) name
#endif

#define ENV_KIND_START  0x80000000u
#define ENV_COUNT_MASK  0x7FFFFFFFu
#define SHIFT_INVALID   0xFFu

void rf_env_edge_cfg_default(rf_env_edge_cfg_t *c, uint32_t cycles_per_fc, uint32_t count_cycles,
                             uint32_t off_start, uint32_t off_end)
{
    if (c == NULL) {
        return;
    }
    c->count_cycles = count_cycles;
    c->off_start = off_start;
    c->off_end = off_end;
    c->gate_pre = RF_ENV_GATE_PRE_NFC * cycles_per_fc;
    c->gate_post = RF_ENV_GATE_POST_NFC * cycles_per_fc;
    c->burst_gap = RF_ENV_BURST_GAP_NFC * cycles_per_fc;
    c->lead = RF_ENV_LEAD_NFC * cycles_per_fc;
    c->flags = 0u;
}

static void reset_time(rf_env_edge_state_t *st, uint64_t t0)
{
    st->t = t0;
    st->base = 0u;
    st->last = 0u;
    st->known = t0;
    st->p_rd = 0u;
    st->p_wr = 0u;
    st->nedges = 0u;
    st->expect_start = 1u;
    st->open = 0u;
    st->ready = 0u;
    st->full = 0u;
}

bool rf_env_edge_init(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t t0)
{
    if (st == NULL) {
        return false;
    }
    reset_time(st, t0);
    st->gated = 0u;
    st->kind_err = 0u;
    st->pause_lost = 0u;
    st->count_shift = SHIFT_INVALID;
    if (c == NULL || c->count_cycles == 0u || (c->count_cycles & (c->count_cycles - 1u)) != 0u) {
        return false;
    }
    uint32_t k = 0u;
    while ((1u << k) != c->count_cycles) {
        k++;
    }
    st->count_shift = k;
    return true;
}

void rf_env_edge_restart(rf_env_edge_state_t *st, uint64_t t0)
{
    if (st != NULL) {
        reset_time(st, t0);
    }
}

static inline void SNIFF_RAM(sat_inc)(uint32_t *v)
{
    if (*v != 0xFFFFFFFFu) {
        (*v)++;
    }
}

void SNIFF_RAM(rf_env_edge_pause)(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t p)
{
    if (st == NULL || c == NULL) {
        return;
    }
    while (st->p_wr != st->p_rd &&
           st->pause[st->p_rd & (RF_ENV_PAUSES - 1u)] + c->gate_post < st->t) {
        st->p_rd++;
    }
    if (st->p_wr - st->p_rd >= RF_ENV_PAUSES) {
        st->p_rd++;
        sat_inc(&st->pause_lost);
    }
    st->pause[st->p_wr & (RF_ENV_PAUSES - 1u)] = p;
    st->p_wr++;
}

bool SNIFF_RAM(rf_env_edge_now)(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t now)
{
    if (st == NULL || c == NULL) {
        return false;
    }
    if (st->open && !st->ready && now > st->last && now - st->last > c->burst_gap) {
        st->ready = 1u;
    }
    return st->ready != 0u;
}

/* Is a START at t within the gate window of a known pause? Forgets pauses that can no longer gate
 * (t is non-decreasing across calls). */
static bool SNIFF_RAM(gated)(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t t)
{
    while (st->p_wr != st->p_rd) {
        const uint64_t p = st->pause[st->p_rd & (RF_ENV_PAUSES - 1u)];
        if (p + c->gate_post >= t) {
            /* oldest pause that may still matter; pauses are sorted, so if this one starts after
             * t + gate_pre, all later ones do too */
            return p <= t + c->gate_pre;
        }
        st->p_rd++;
    }
    return false;
}

/* After an accepted START, a clean card burst is a stream of short END,START pairs.
 * Stay in 32-bit burst time until the first possible gate, stopping BEFORE any pair
 * needing the normal path. That path still owns segmentation, bad word kinds, long
 * intervals, ring boundaries and the pause queue. No speculative reads past n. */
static uint32_t SNIFF_RAM(burst_pairs)(const uint32_t *env, uint32_t n, const rf_env_edge_cfg_t *c,
                                     uint32_t *edges, uint32_t max, rf_env_edge_state_t *st)
{
    if (c->count_cycles != 4u || c->off_start != 0u || c->off_end != 9u ||
        c->burst_gap > RF_ENV_BURST_GAP_NFC * RF_SYS_PER_FC) return 0u;
    uint64_t limit = (c->flags & RF_ENV_EDGE_WAIT_PAUSES) ? st->known : UINT64_MAX;
    if (st->p_rd != st->p_wr) {
        const uint64_t p = st->pause[st->p_rd & (RF_ENV_PAUSES - 1u)];
        if (p == 0u) return 0u;
        if (limit >= p) limit = p - 1u;
    }
    const uint64_t gate = st->last + c->gate_pre;
    if (limit <= gate) return 0u;
    uint32_t room = limit - gate > UINT32_MAX ? UINT32_MAX : (uint32_t)(limit - gate);
    const uint32_t gap = c->burst_gap;
    const uint32_t count_max = gap >> 2;
    const uint32_t base = (uint32_t)(st->last - st->base);
    uint32_t *out = edges + st->nedges;
    uint32_t pairs = n >> 1;
    if (pairs > max - st->nedges) pairs = max - st->nedges;
    uint32_t k = 0u, dt = 0u;
    for (; k < pairs; k++) {
        const uint32_t end = env[2u * k];
        const uint32_t start = env[2u * k + 1u] ^ ENV_KIND_START;
        /* Wrong kinds also fail this bound (bit 31 set). */
        if (end > count_max || start > count_max) break;
        const uint32_t delta = 4u * (end + start) + 9u;
        if (delta > gap || delta > room) break;
        room -= delta;
        dt += delta;
        out[k] = base + dt;
    }
    st->nedges += k;
    st->last += dt;
    st->t = st->last;
    return 2u * k;
}

uint32_t SNIFF_RAM(rf_env_to_edges)(const uint32_t *env, uint32_t n, const rf_env_edge_cfg_t *c, uint32_t *edges,
                         uint32_t max, rf_env_edge_state_t *st)
{
    if (env == NULL || c == NULL || st == NULL || edges == NULL || st->count_shift == SHIFT_INVALID) {
        return 0u;
    }
    const uint32_t sh = st->count_shift;
    const bool wait = (c->flags & RF_ENV_EDGE_WAIT_PAUSES) != 0u;
    uint32_t i = 0u;
    for (; i < n; i++) {
        if (st->ready) {
            break;
        }
        const uint32_t w = env[i];
        const bool is_start = (w & ENV_KIND_START) != 0u;
        const uint32_t cnt = w & ENV_COUNT_MASK;
        /* count << sh as two 32-bit halves: no 64-bit variable shift helper (__aeabi_llsl) */
        const uint32_t lo = cnt << sh;
        const uint32_t hi = sh != 0u ? cnt >> (32u - sh) : 0u;
        const uint64_t t = st->t + (((uint64_t)hi << 32) | lo) +
                           (is_start ? c->off_start : c->off_end);
        if (!is_start) {
            if (st->expect_start) {
                sat_inc(&st->kind_err);             /* two ENDs in a row */
            }
            st->expect_start = 1u;
            st->t = t;
            continue;
        }
        if (wait && t + c->gate_pre > st->known) {
            break;                                  /* pauses up to t + gate_pre not all known yet */
        }
        if (gated(st, c, t)) {
            if (!st->expect_start) {
                sat_inc(&st->kind_err);
            }
            st->expect_start = 0u;
            st->t = t;
            sat_inc(&st->gated);
            continue;
        }
        if (st->open) {
            if (t - st->last > c->burst_gap) {
                st->ready = 1u;                     /* this START opens the next burst */
                break;
            }
            if (st->nedges >= max) {
                st->ready = 1u;
                st->full = 1u;
                break;
            }
        } else {
            if (max == 0u) {
                break;
            }
            st->base = t >= c->lead ? t - c->lead : 0u;
            st->open = 1u;
            st->nedges = 0u;
        }
        if (!st->expect_start) {
            sat_inc(&st->kind_err);
        }
        st->expect_start = 0u;
        st->t = t;
        edges[st->nedges++] = (uint32_t)(t - st->base);
        st->last = t;
        if (n - i > 2u) {
            i += burst_pairs(env + i + 1u, n - i - 1u, c, edges, max, st);
        }
    }
    return i;
}
