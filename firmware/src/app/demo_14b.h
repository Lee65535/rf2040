// SPDX-License-Identifier: MIT
/* M2c ISO 14443B demos (docs/m2c-iso14b-design.md §12). Flash; print over the diagnostics UART.
 *   - reader (RF2040_DEMO_14B): WUPB with 4 slots (AFI 00), prints every ATQB (PUPI, AppData,
 *     ProtInfo decoded) and the damaged slots, ATTRIB of the first card, for Protocol_Type 0 the raw
 *     CHINA_II UID command `00 36 00 00 08` and its answer, then HLTB (test-plan T2.x 14B);
 *   - tag (RF2040_DEMO_TAG_14B): the CHINA_II personality (UNVERIFIED, §14.5) with UID = the 8-byte
 *     flash unique ID on the 14B tag engine (test-plan T3.x 14B).
 * Both calibrate the one DAC threshold for their comparator (rf_thresh_cal_reader_tap /
 * rf_thresh_cal_tag_env_14b, §8) at the start and again whenever ISO14B_RECAL_MS have passed, always
 * between transactions (never inside a transfer or an engine run). */
#ifndef DEMO_14B_H
#define DEMO_14B_H

#include <stddef.h>
#include <stdint.h>

#ifndef ISO14B_RECAL_MS
#define ISO14B_RECAL_MS 2000u
#endif

/* One reader round; the carrier must be ON (>= 5 ms) and rf_engine_init() done. Calibrates the
 * reader-tap threshold first when due (needs the unmodulated field). */
void demo_14b_reader_once(void);

/* UID source of the emulated CHINA_II card (the 8-byte flash unique id main() read before the clock
 * switch; flash_get_unique_id() must not run later). len >= 8 uses the first 8 bytes, shorter ids
 * are zero-padded. Call before the first demo_14b_tag_run(). */
void demo_14b_set_id(const uint8_t *id, size_t len);

/* Emulate the card for `ms` milliseconds (iso14b_tag_engine_init() on first use): engine runs of at
 * most ISO14B_RECAL_MS with a 14B tag-ENV threshold calibration before each, stats summed and printed
 * after the call when they changed. The PICC state persists across calls (a field gap resets it).
 * The carrier stays OFF. */
void demo_14b_tag_run(uint32_t ms);

#endif /* DEMO_14B_H */
