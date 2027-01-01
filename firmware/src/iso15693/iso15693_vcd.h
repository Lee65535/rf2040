// SPDX-License-Identifier: MIT
/* ISO/IEC 15693-3 reader (VCD) transactions over an injected transport (docs/m2c-iso15693-design.md §9.5). Pure
 * C, no SDK.
 *
 * The transport (iso15693_reader_rf.[ch] on the engine in firmware, fake cards in tests, air15693 through the real
 * codecs in S4) sends `wire` (CRC included; n == 0: a lone EOF) and returns the received frame, CRC included.
 * `wait` selects the answer window (§2.4); rx_max sizes it.
 *
 * Decisions beyond the contract (also in §15 "S2 as built"):
 *  - [O-S2.6] ISO15693_VCD_RX_MAX 56 is the transport's answer cap (bytes incl. flags and CRC) the VCD sizes its
 *    chunks and windows by; S4 static-asserts it equal to ISO15693_RD_RX_MAX;
 *  - [O-S2.7] inventory: a mask round at mask length L has depth L / 4; a collided slot is split (pushed as
 *    (mask | s << L, L + 4)) while L / 4 < depth_max, else counted in *collisions. depth_max 0 = one round only.
 *    UIDs are deduplicated; a valid-CRC answer that is not a 10-byte inventory answer counts as a collided slot;
 *    out[] beyond max is dropped (the count *n stops at max); the stack is LIFO, slots are run in order 0..15;
 *  - [O-S2.8] Stay quiet (WAIT_NONE): RF_OK and RF_NORESP from the transport are both success (it never answers);
 *    02 and 25 need a UID (RF_PARAM otherwise), 26 may be non-addressed;
 *  - [O-S2.9] option-1 write / lock: an immediate `00` in the request's T1 window is success (no EOF sent); any other
 *    status there than RF_NORESP / RF_OK aborts with it (no EOF); `delay` is skipped when NULL;
 *  - [O-S2.10] read: count 1..256 with first + count <= 256, bsize 1..32, else RF_PARAM; out_max < count * bsize
 *    -> RF_OVERFLOW before any transfer; sec_out may be NULL; once Read Multiple failed with error 01/02 the rest
 *    of the read uses Read Single; an answer of the wrong length -> RF_FRAMEERR;
 *  - [O-S2.11] raw: no interpretation of the answer flags (an error answer is returned as RF_OK data); n == 0 sends a
 *    lone EOF (tx may be NULL); a payload longer than rx_max -> RF_OVERFLOW. The window is sized for
 *    min(rx_max + 2, ISO15693_VCD_RX_MAX) answer bytes; with WAIT_WRITE and a long request (request wire bytes +
 *    answer bytes > 97) the firmware binding clamps it to the largest answer that fits its engine bound, never
 *    below 4 bytes (iso15693_reader_rf.h [R-2]): an answer that starts by T_last may then be cut if it is
 *    longer than that (a write-alike answer is <= 4 bytes). */
#ifndef ISO15693_VCD_H
#define ISO15693_VCD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso15693_cmd.h"
#include "iso15693_frame.h"
#include "rf_types.h"

#define ISO15693_WAIT_T1    0u   /* answer t1 after the EOF */
#define ISO15693_WAIT_WRITE 1u   /* answer up to 20 ms after the EOF */
#define ISO15693_WAIT_NONE  2u   /* TX only: delay = window = rx_max = 0 */
typedef rf_status_t (*iso15693_vcd_xfer_fn)(void *ctx, const uint8_t *wire, uint32_t n /* 0 = lone EOF */,
                                            uint32_t wait, uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);
                                            /* wire / rx incl. CRC; rx_max sizes the window */
typedef void (*iso15693_vcd_delay_fn)(void *ctx, uint32_t us);   /* IRQs on */

#ifndef ISO15693_VCD_OPT_EOF_DELAY_US
#define ISO15693_VCD_OPT_EOF_DELAY_US 20000u   /* [std-check] option-1 write: request -> lone EOF */
#endif
#ifndef ISO15693_VCD_READ_CHUNK
#define ISO15693_VCD_READ_CHUNK 8u             /* blocks per Read Multiple */
#endif
#ifndef ISO15693_VCD_RX_MAX
#define ISO15693_VCD_RX_MAX 56u                /* answer bytes incl. flags and CRC per xfer (== ISO15693_RD_RX_MAX) */
#endif
#ifndef ISO15693_VCD_DEPTH_MAX
#define ISO15693_VCD_DEPTH_MAX 4u
#endif
_Static_assert(ISO15693_VCD_OPT_EOF_DELAY_US >= 20000u && ISO15693_VCD_OPT_EOF_DELAY_US <= 100000u,
               "option-1 EOF delay: >= 20 ms [std-check], <= 100 ms");
_Static_assert(ISO15693_VCD_DEPTH_MAX >= 1u && 4u * ISO15693_VCD_DEPTH_MAX <= 16u, "mask fits uint16_t");
_Static_assert(ISO15693_VCD_READ_CHUNK >= 1u && ISO15693_VCD_RX_MAX >= 3u + 33u && ISO15693_VCD_RX_MAX <= 255u,
               "one block of 32 B + security fits an answer");
#define ISO15693_VCD_STACK (15u * ISO15693_VCD_DEPTH_MAX + 1u)   /* 61 */

typedef struct { uint16_t mask; uint8_t len, rsvd; } iso15693_vcd_mask_t;
typedef struct {
    iso15693_vcd_xfer_fn xfer; iso15693_vcd_delay_fn delay; void *ctx; uint8_t last_err;
    iso15693_vcd_mask_t stack[ISO15693_VCD_STACK];   /* inventory DFS, 244 B, never on the C stack */
} iso15693_vcd_t;
typedef struct { uint8_t uid[8], dsfid; } iso15693_inv_t;

/* 16-slot inventory with mask recursion (flags base | Inventory, AFI if afi_en). RF_OK if *n > 0, else
 * RF_COLLISION if collided slots were left unresolved, else RF_NORESP; a transport error other than the collision
 * kinds / RF_NORESP aborts with it. depth_max > ISO15693_VCD_DEPTH_MAX -> RF_PARAM. */
rf_status_t iso15693_vcd_inventory(iso15693_vcd_t *v, bool afi_en, uint8_t afi, uint8_t depth_max,
                                   iso15693_inv_t *out, uint32_t max, uint32_t *n, uint32_t *collisions);
rf_status_t iso15693_vcd_sysinfo(iso15693_vcd_t *v, const uint8_t *uid, iso15693_sysinfo_t *s);
rf_status_t iso15693_vcd_read(iso15693_vcd_t *v, const uint8_t *uid, uint8_t first, uint16_t count,
                              uint8_t bsize, bool sec, uint8_t *out, uint32_t out_max, uint8_t *sec_out);
rf_status_t iso15693_vcd_write(iso15693_vcd_t *v, const uint8_t *uid, uint8_t blk, const uint8_t *data,
                               uint8_t bsize, bool option);
rf_status_t iso15693_vcd_lock(iso15693_vcd_t *v, const uint8_t *uid, uint8_t blk, bool option);
rf_status_t iso15693_vcd_simple(iso15693_vcd_t *v, uint8_t cmd /*02,25,26*/, const uint8_t *uid);
rf_status_t iso15693_vcd_raw(iso15693_vcd_t *v, const uint8_t *tx, uint32_t n, uint32_t wait,
                             uint8_t *rx, uint32_t rx_max, uint32_t *rx_len);   /* CRC appended / checked + stripped */

#endif
