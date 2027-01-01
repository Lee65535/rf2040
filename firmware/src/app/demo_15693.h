// SPDX-License-Identifier: MIT
/* M2c ISO/IEC 15693 demos (docs/m2c-iso15693-design.md §12). Flash; print over the diagnostics UART.
 *   - reader (RF2040_DEMO_15693): 16-slot inventory (flags 0x06, mask recursion depth 2), prints every UID
 *     (MSB first), its DSFID and the unresolved collisions; on the first UID an addressed Get system
 *     information, then all blocks read in chunks (Read Multiple, Read Single fallback) and printed in hex.
 *     No writes unless ISO15693_DEMO_WRITE (default 0, the owner's bench rule): then the last block is
 *     written back with its own content (option flag 0) once per round;
 *   - tag (RF2040_DEMO_TAG_15693): the generic "ICODE SLIX-like" card (28 x 4 B, UID E0 04 01 ... from the
 *     flash unique ID) on the 15693 tag engine; card memory changes are printed.
 * The reader uses rf_reader_tune before each inventory round. The tag demo uses rf_thresh_cal_tag_env
 * between ISO15693_RECAL_MS chunks. Both leave the threshold alone within a transaction. */
#ifndef DEMO_15693_H
#define DEMO_15693_H

#include <stddef.h>
#include <stdint.h>

#ifndef ISO15693_RECAL_MS
#define ISO15693_RECAL_MS 2000u
#endif
#ifndef ISO15693_DEMO_WRITE
#define ISO15693_DEMO_WRITE 0
#endif

/* One reader round; the carrier must be ON (iso15693_rf_field_on() + the main loop's guard) and
 * rf_engine_init() done. Calibrates the reader-tap threshold first when due (needs the unmodulated field). */
void demo_15693_reader_once(void);

/* UID source of the emulated card (the 8-byte flash unique id main() read before the clock switch;
 * flash_get_unique_id() must not run later). len >= 8 uses the first 8 bytes, shorter ids are zero-padded.
 * Call before the first demo_15693_tag_run(). */
void demo_15693_set_id(const uint8_t *id, size_t len);

/* Emulate the card for `ms` milliseconds (iso15693_tag_engine_init() on first use): engine runs of at most
 * ISO15693_RECAL_MS with a tag-ENV threshold calibration before each, stats summed and printed after the
 * call when they changed, changed blocks printed. The VICC state and card memory persist across calls (a
 * field gap resets the state). The carrier stays OFF. */
void demo_15693_tag_run(uint32_t ms);

#endif /* DEMO_15693_H */
