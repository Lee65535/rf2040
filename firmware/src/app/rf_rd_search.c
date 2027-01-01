// SPDX-License-Identifier: MIT
/* Reader receive-threshold search planner (rf_rd_search.h; docs/c2-fix-contract.md §1 R1). Pure C. */
#include "rf_rd_search.h"

#include <stddef.h>

enum { RD_PH_SCAN = 0, RD_PH_EDGE_UP, RD_PH_EDGE_DN, RD_PH_DONE };

#define RD_S_STARTED 0x01u   /* start was returned */
#define RD_S_UP_DONE 0x02u   /* the scan's upper side reached hi */
#define RD_S_DN_DONE 0x04u   /* the scan's lower side reached lo */
#define RD_S_NEXT_DN 0x08u   /* the scan's next probe is on the lower side */
#define RD_S_PENDING 0x10u   /* last was returned and not reported yet */
#define RD_S_HIT     0x20u   /* a duty hit: w_lo / w_hi valid */

void rf_rd_search_begin(rf_rd_search_t *s, uint16_t peak, uint16_t start, uint16_t lo, uint16_t hi,
                        uint16_t step, uint16_t max_steps)
{
    s->peak = peak;
    s->lo = lo;
    s->hi = hi;
    s->step = step ? step : 1u;
    const uint16_t e = (uint16_t)(s->step / RF_RD_EDGE_DIV);
    s->estep = e ? e : 1u;
    s->max_steps = max_steps;
    s->n = 0u;
    s->k_up = s->k_dn = 1u;
    s->last = 0u;
    s->w_lo = s->w_hi = 0u;
    s->d_min = s->d_max = 0u;
    s->edge_i = 0u;
    s->flags = 0u;
    s->phase = RD_PH_SCAN;
    if (lo > hi) {
        s->start = lo;
        s->phase = RD_PH_DONE;
        return;
    }
    s->start = start < lo ? lo : start > hi ? hi : start;
    if (s->start >= hi) s->flags |= RD_S_UP_DONE;
    if (s->start <= lo) s->flags |= RD_S_DN_DONE;
}

/* the scan's next duty; false when both sides are done */
static bool scan_next(rf_rd_search_t *s, uint16_t *duty)
{
    if (!(s->flags & RD_S_STARTED)) {
        s->flags |= RD_S_STARTED;
        *duty = s->start;
        return true;
    }
    bool dn = (s->flags & RD_S_NEXT_DN) != 0u;
    if (dn && (s->flags & RD_S_DN_DONE)) dn = false;
    if (!dn && (s->flags & RD_S_UP_DONE)) dn = true;
    if (dn && (s->flags & RD_S_DN_DONE)) return false;   /* both sides done */
    const uint32_t off = (uint32_t)(dn ? s->k_dn : s->k_up) * s->step;
    uint32_t c;
    if (dn) {
        if (off >= (uint32_t)s->start - s->lo) {
            c = s->lo;
            s->flags |= RD_S_DN_DONE;
        } else {
            c = s->start - off;
        }
        s->k_dn++;
        s->flags &= (uint8_t)~RD_S_NEXT_DN;   /* then up */
    } else {
        if (off >= (uint32_t)s->hi - s->start) {
            c = s->hi;
            s->flags |= RD_S_UP_DONE;
        } else {
            c = s->start + off;
        }
        s->k_up++;
        s->flags |= RD_S_NEXT_DN;             /* then down */
    }
    *duty = (uint16_t)c;
    return true;
}

bool rf_rd_search_next(rf_rd_search_t *s, uint16_t *duty)
{
    if (s->flags & RD_S_PENDING) rf_rd_search_report(s, false);
    if (s->phase == RD_PH_DONE || s->n >= s->max_steps) {
        s->phase = RD_PH_DONE;
        return false;
    }
    uint16_t d = 0u;
    bool ok = false;
    if (s->phase == RD_PH_SCAN) {
        ok = scan_next(s, &d);
    } else {
        if (s->phase == RD_PH_EDGE_UP && (s->edge_i >= RF_RD_EDGE_MAX || s->w_hi >= s->hi)) {
            s->phase = RD_PH_EDGE_DN;
            s->edge_i = 0u;
        }
        if (s->phase == RD_PH_EDGE_DN && (s->edge_i >= RF_RD_EDGE_MAX || s->w_lo <= s->lo)) {
            s->phase = RD_PH_DONE;
        }
        if (s->phase == RD_PH_EDGE_UP) {
            const uint32_t c = (uint32_t)s->w_hi + s->estep;
            d = (uint16_t)(c > s->hi ? s->hi : c);
            ok = true;
        } else if (s->phase == RD_PH_EDGE_DN) {
            d = (uint16_t)((uint32_t)s->w_lo < (uint32_t)s->lo + s->estep ? s->lo : s->w_lo - s->estep);
            ok = true;
        }
    }
    if (!ok) {
        s->phase = RD_PH_DONE;
        return false;
    }
    if (s->n == 0u || d < s->d_min) s->d_min = d;
    if (s->n == 0u || d > s->d_max) s->d_max = d;
    s->n++;
    s->last = d;
    s->flags |= RD_S_PENDING;
    *duty = d;
    return true;
}

void rf_rd_search_report(rf_rd_search_t *s, bool hit)
{
    if (!(s->flags & RD_S_PENDING)) return;
    s->flags &= (uint8_t)~RD_S_PENDING;
    switch (s->phase) {
    case RD_PH_SCAN:
        if (hit) {
            s->flags |= RD_S_HIT;
            s->w_lo = s->w_hi = s->last;
            s->phase = RD_PH_EDGE_UP;
            s->edge_i = 0u;
        }
        break;
    case RD_PH_EDGE_UP:
        if (hit) {
            s->w_hi = s->last;
            s->edge_i++;
        } else {
            s->phase = RD_PH_EDGE_DN;
            s->edge_i = 0u;
        }
        break;
    case RD_PH_EDGE_DN:
        if (hit) {
            s->w_lo = s->last;
            s->edge_i++;
        } else {
            s->phase = RD_PH_DONE;
        }
        break;
    default:
        break;
    }
}

bool rf_rd_search_result(const rf_rd_search_t *s, uint16_t *centre, uint16_t *w_lo, uint16_t *w_hi)
{
    if (!(s->flags & RD_S_HIT)) return false;
    if (centre) *centre = (uint16_t)(((uint32_t)s->w_lo + s->w_hi + 1u) / 2u);
    if (w_lo) *w_lo = s->w_lo;
    if (w_hi) *w_hi = s->w_hi;
    return true;
}

uint16_t rf_rd_search_steps(const rf_rd_search_t *s)
{
    return s->n;
}

bool rf_rd_search_done(const rf_rd_search_t *s)
{
    return s->phase == RD_PH_DONE;
}

uint16_t rf_rd_search_peak(const rf_rd_search_t *s)
{
    return s->peak;
}

void rf_rd_search_span(const rf_rd_search_t *s, uint16_t *d_min, uint16_t *d_max)
{
    if (d_min) *d_min = s->d_min;
    if (d_max) *d_max = s->d_max;
}

static uint16_t clamp_duty(uint32_t v, uint16_t top)
{
    return (uint16_t)(v < 1u ? 1u : v > top ? top : v);
}

void rf_rd_search_bounds(uint16_t peak, uint16_t top, uint32_t lo_pct, uint32_t hi_pct, uint32_t step_permille,
                         uint16_t *lo, uint16_t *hi, uint16_t *step)
{
    *lo = clamp_duty(((uint32_t)peak * lo_pct + 50u) / 100u, top);
    *hi = clamp_duty(((uint32_t)peak * hi_pct + 50u) / 100u, top);
    const uint32_t st = ((uint32_t)peak * step_permille + 500u) / 1000u;
    *step = (uint16_t)(st < 1u ? 1u : st > 0xFFFFu ? 0xFFFFu : st);
}
