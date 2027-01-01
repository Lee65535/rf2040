// SPDX-License-Identifier: MIT
/* Threshold calibration probes (docs/m2c-felica-design.md §8). Flash,
 * bounded (every wait is a timer deadline). One DAC threshold serves both
 * comparators (hardware.md §3.3), so each FeliCa mode calibrates its own
 * before it runs. Reader discovery can also use the measured peak directly
 * for thresholds above or below it. The search itself and the
 * settle times are the pure rf_thresh_search() / rf_thresh_settle_us()
 * (src/engine). */
#ifndef RF_THRESH_H
#define RF_THRESH_H

#include <stdbool.h>
#include <stdint.h>
#include "rf_thresh_search.h"   /* RF_THRESH_NONE */

/* Settle time after a threshold change: rf_thresh_settle_us(step) (the
 * 2-pole 10k/100n DAC filter, worst-case loaded cascade, tau 2.618 ms; the
 * step-scaled wait replaced the fixed RF_THRESH_SETTLE_US 5000, review fix
 * §15.5). */
/* Sampling window per probe. */
#ifndef RF_THRESH_SAMPLE_US
#define RF_THRESH_SAMPLE_US  300u
#endif
/* Working threshold below the found peak, in percent of the peak duty. */
#ifndef FELICA_TAG_TH_PCT
#define FELICA_TAG_TH_PCT    6u
#endif
#ifndef FELICA_RD_TH_PCT
#define FELICA_RD_TH_PCT     3u
#endif
/* ISO 14443B tag ENV (docs/m2c-iso14b-design.md §8). */
#ifndef ISO14B_TAG_TH_PCT
#define ISO14B_TAG_TH_PCT    6u
#endif
/* 14B tag probe: "signal" = high in >= 1/RF_THRESH_14B_MIN_HIGH_DIV of the samples. */
#ifndef RF_THRESH_14B_MIN_HIGH_DIV
#define RF_THRESH_14B_MIN_HIGH_DIV 32u
#endif
/* Reader tap: rising edges per sampling window that count as "signal". */
#ifndef RF_THRESH_TAP_MIN_EDGES
#define RF_THRESH_TAP_MIN_EDGES 8u
#endif

/* Tag ENV path: probe = set the threshold, wait rf_thresh_settle_us(step),
 * sample rf_board.tag_rx through SIO for RF_THRESH_SAMPLE_US; "signal" =
 * high in >= 50 % of the samples. Searches duties 1..RF_DAC_TOP; the result
 * (rf_thresh_below(peak, FELICA_TAG_TH_PCT, 1)) is applied, settled and
 * returned. No signal at any duty (no field): RF_DAC_DEFAULT is applied
 * (settled) and RF_THRESH_NONE returned (as-built O-S3-4). <= 14 probes:
 * <= ~140 ms (filter model, test_rf_thresh_search). */
uint16_t rf_thresh_cal_tag_env(void);

/* ISO 14443B tag ENV path (docs/m2c-iso14b-design.md §8): as
 * rf_thresh_cal_tag_env() (same search, settle, sampling window and no-field
 * fallback RF_DAC_DEFAULT / RF_THRESH_NONE), but "signal" = high in >= 1/32
 * (RF_THRESH_14B_MIN_HIGH_DIV) of the samples, because a 14B reader frame
 * (10 % ASK, NRZ, logic 0 = low) can keep the pin low for most of a 300 us
 * window; working threshold rf_thresh_below(peak, ISO14B_TAG_TH_PCT, 1).
 * rf_thresh_cal_tag_env() is unchanged. */
uint16_t rf_thresh_cal_tag_env_14b(void);

/* Reader tap (the carrier must be on, no modulation): "signal" = >=
 * RF_THRESH_TAP_MIN_EDGES rising edges of rf_board.reader_rx seen by SIO
 * polling in RF_THRESH_SAMPLE_US. The polling aliases the 13.56 MHz square
 * (both run from clk_sys); a pseudo-random 3n-clk delay per sample spreads
 * the samples over every carrier phase, so a toggling comparator shows
 * edges, a quiet one none. pct FELICA_RD_TH_PCT; applied, settled and
 * returned; RF_DAC_DEFAULT / RF_THRESH_NONE if no duty shows a signal (e.g.
 * field off). */
uint16_t rf_thresh_cal_reader_tap(void);

/* Same probe, but apply and return the measured idle peak without a percent
 * reduction. The app selects a working duty on either side of this baseline. */
uint16_t rf_thresh_cal_reader_peak(void);

/* Apply RF_DAC_DEFAULT and wait for the filter (the full-scale settle,
 * ~21.8 ms): the 14A modes call it when they start (review fix §15.5). */
void rf_thresh_default(void);

/* M3-S1 (docs/m3-design.md §3.6 step 5, §3.8): apply a duty found earlier (the app's per-mode cache)
 * and wait for the filter, the settle scaled with the step from the last settled duty
 * (full scale while unknown), as the calibrations settle.
 * Returns the settle time waited, us. Flash. */
uint32_t rf_thresh_apply(uint16_t duty);

/* Between idle tag chunks only: keep listening as the DAC filter slews.
 * The next blocking apply must settle full scale, even for this same duty. */
void rf_thresh_apply_async(uint16_t duty);

/* M3-S1 review fix (docs/m3-design.md §15.7): an optional cancel predicate for the three calibrations.
 * While one is set (non-NULL), every settle wait polls it; once it returns true the calibration stops
 * at once (the current 300 us sample window at most), returns RF_THRESH_NONE with
 * rf_thresh_cancelled() true and leaves the DAC at a probe duty, unsettled: the caller must re-apply a
 * threshold (rf_thresh_apply, full-scale settle) before RF work. NULL (the default, every demo): the
 * calibrations are exactly the plain busy waits above. rf_thresh_cancelled() is false after a calibration
 * that ran to its end. */
void rf_thresh_set_cancel(bool (*cancel)(void));
bool rf_thresh_cancelled(void);

#endif /* RF_THRESH_H */
