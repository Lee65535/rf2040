// SPDX-License-Identifier: MIT
/* M2c FeliCa demos (docs/m2c-felica-design.md §12). Flash; print over the diagnostics UART.
 *   - reader (RF2040_DEMO_FELICA): Polling FFFF with TSN 3, prints IDm / PMm / slot of every card,
 *     then Read Without Encryption of block 0x82 (ID) of the first card (test-plan T2.x FeliCa);
 *   - tag (RF2040_DEMO_TAG_FELICA): a FeliCa Lite-S (felica_defaults image, IDm from the flash
 *     unique ID) on the FeliCa tag engine (test-plan T3.6).
 * The reader uses rf_reader_tune before Polling. The tag demo uses rf_thresh_cal_tag_env
 * between FELICA_RECAL_MS chunks. Both leave the threshold alone within a transaction. */
#ifndef DEMO_FELICA_H
#define DEMO_FELICA_H

#include <stddef.h>
#include <stdint.h>

#ifndef FELICA_RECAL_MS
#define FELICA_RECAL_MS 2000u
#endif

/* One reader round; the carrier must be ON (>= 5 ms) and rf_engine_init() done. Calibrates the
 * reader-tap threshold first when due (needs the unmodulated field). */
void demo_felica_reader_once(void);

/* IDm source of the emulated card (the 8-byte flash unique id main() read before the clock switch;
 * flash_get_unique_id() must not run later). len >= 8 uses the first 8 bytes, shorter ids are
 * zero-padded. Call before the first demo_felica_tag_run(). */
void demo_felica_set_id(const uint8_t *id, size_t len);

/* Emulate the Lite-S card for `ms` milliseconds (felica_tag_engine_init() on first use): engine
 * runs of at most FELICA_RECAL_MS with a tag-ENV threshold calibration before each, stats summed and
 * printed after the call when they changed, card write events printed. The card image persists
 * across calls (a reader's writes stay). The carrier stays OFF. */
void demo_felica_tag_run(uint32_t ms);

#endif /* DEMO_FELICA_H */
