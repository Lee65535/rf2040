// SPDX-License-Identifier: MIT
/* Threshold search (docs/m2c-felica-design.md §8), pure C (SDK-free; built
 * into the firmware and the host tests).
 *
 * The comparator threshold DAC (one for both comparators, hardware.md §3.3)
 * is set per mode before it runs: the FeliCa modes look for the highest
 * duty at which the comparator still reports "signal" (the peak) and work a
 * few percent below it. */
#ifndef RF_THRESH_SEARCH_H
#define RF_THRESH_SEARCH_H

#include <stdbool.h>
#include <stdint.h>

/* Returned when no duty in the range reports a signal and lo == 0. */
#define RF_THRESH_NONE 0xFFFFu

/* probe(ctx, duty) -> true when the comparator still reports "signal" with
 * the threshold at duty. Monotone assumption: true below the peak, false
 * above. Binary search over [lo, hi]: returns the highest duty with probe()
 * true, or lo - 1 (RF_THRESH_NONE = UINT16_MAX if lo == 0) if none. Between
 * floor(log2(hi - lo + 2)) and ceil(log2(hi - lo + 2)) probes (hi - lo + 2
 * outcomes), i.e. <= 14 for any range of <= 16383
 * duties (the DAC has 8192 | 4096, rf2040_pins.h RF_DAC_TOP); each duty is
 * probed at most once, in [lo, hi]. hi < lo -> no probe, lo - 1. If the
 * probe is not monotone the result is some duty d with probe(d) true and
 * probe(d + 1) false (or a range end). */
uint16_t rf_thresh_search(bool (*probe)(void *ctx, uint16_t duty), void *ctx,
                          uint16_t lo, uint16_t hi);

/* peak duty -> working duty: peak * (100 - pct) / 100, rounded down, at
 * least `floor`. pct > 100 counts as 100. peak == RF_THRESH_NONE -> floor. */
uint16_t rf_thresh_below(uint16_t peak, uint32_t pct, uint16_t floor);

/* DAC filter settling (review fix, docs/m2c-felica-design.md §15.5). The
 * threshold is PWM through the 2-pole 10k/100n RC filter (RC = 1 ms). Worst
 * case assumed: two passive sections in cascade, the second loading the
 * first (no buffer): poles 0.382/RC and 2.618/RC, a step's residual
 * <= 1.171 * step * exp(-t / RF_THRESH_TAU_US) (a buffered filter settles
 * faster, so the bound holds for it too). A fixed 5 ms (1.9 tau) left ~17 %
 * of every step, which moved the binary search's decisions by hundreds of
 * counts. */
#ifndef RF_THRESH_TAU_US
#define RF_THRESH_TAU_US 2618u          /* slow pole: 2.618 * RC */
#endif
#ifndef RF_THRESH_SETTLE_MIN_US
#define RF_THRESH_SETTLE_MIN_US 100u    /* a few PWM periods (24 | 30 us) */
#endif
/* Settle time after moving the threshold by `step` duty counts on a DAC of
 * full_scale counts (RF_DAC_TOP + 1): until the residual is at most
 * e = full_scale / 2048 counts (1.6 mV; at least 1):
 * tau * ln2 * ceil(log2(ceil(1.171 * step / e))), at least
 * RF_THRESH_SETTLE_MIN_US. step is capped at full_scale (pass full_scale
 * when the previous level is unknown): ~21.8 ms. No division by variables
 * other than e; pure. */
uint32_t rf_thresh_settle_us(uint32_t step, uint32_t full_scale);

#endif /* RF_THRESH_SEARCH_H */
