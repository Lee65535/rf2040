// SPDX-License-Identifier: MIT
/* M2a/M2b demos (docs/m2a-design.md §10, docs/m2b-design.md §9). Flash;
 * print over the UART1 stdio.
 *   - reader: one WUPA activation (+ NTAG GET_VERSION / READ 0, or MF1
 *     auth + READ of blocks 0..3) per call, needs the carrier ON (test-plan
 *     T2.1/T2.2);
 *   - tag: emulate an NTAG215, or with RF2040_DEMO_TAG_MF1 a MIFARE Classic
 *     1K (4-byte UID, factory image), for a while (carrier must stay OFF: a
 *     tag never drives the field; test-plan T3.1). */
#ifndef DEMO14A_H
#define DEMO14A_H

#include <stddef.h>
#include <stdint.h>

/* Tune the reader tap, then WUPA + anticollision/SELECT (iso14a_pcd_activate over iso14a_reader_pcd),
 * prints ATQA / UID / SAK or the failing status with transfer diagnostics;
 * for an NTAG-looking card (SAK 00, ATQA 44 00) also GET_VERSION and
 * READ 0 (pages 0-3); then HLTA. For a MIFARE Classic (SAK & 0x08): auth
 * block 3 with key A FFFFFFFFFFFF, on RF_AUTHERR the built-in dictionary
 * (mf1_dict_default_keys), READ blocks 0..3, encrypted HALT. Requires
 * rf_engine_init() and the field on (>= 5 ms, ISO/IEC 14443-3). */
void demo14a_reader_once(void);

/* Source of the emulated UID: UID = 04 + id[len-6 .. len-1] (the last 6
 * bytes of the flash unique id that main() read before the clock switch;
 * flash_get_unique_id() must not run here). Must be called before the first
 * demo14a_tag_run(); len >= 6. A byte that would make UID3 the cascade tag
 * 0x88 is changed to 0x89 (ISO/IEC 14443-3 forbids it). */
void demo14a_tag_set_id(const uint8_t *id, size_t len);

/* Emulate an NTAG215 (factory image, ntag21x_init) -- or, built with
 * RF2040_DEMO_TAG_MF1, an MF1 1K with a 4-byte UID (the last 4 id bytes;
 * mf1_card_default + mf1_emul) whose auth log (block, key, nt, {nr}, {ar},
 * OK/FAIL) and write events are printed after every session -- for `ms`
 * milliseconds
 * with the tag engine (rf_tag_engine_init() on first use) as ONE session
 * (call with a long `ms`, e.g. 10000). The per-session stats are printed
 * after the session, and only if they differ from the last printed ones.
 * Residual deafness: session stop + restart between calls (microseconds)
 * plus the ~1.5 ms blocking UART line when something changed. The memory
 * image persists across calls (writes by a reader stay). */
void demo14a_tag_run(uint32_t ms);

#endif /* DEMO14A_H */
