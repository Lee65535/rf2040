// SPDX-License-Identifier: MIT
/* NTAG213/215/216 tag personality, pure C (docs/m2a-design.md §6, BEH-EMU-4).
 * Written from the public NXP NTAG21x datasheet. Plugs into the PICC through
 * iso14a_pers_ops_t: the PICC layer does REQA/anticollision/SELECT/HLTA, this
 * module answers the frames of the ACTIVE state. No SDK includes, no libc
 * calls, all loops bounded; host-testable.
 *
 * Runtime placement: on_select / on_deselect (and clear_session) are called
 * by iso14a_picc_rx on the fixed-timing ATQA/SAK answer paths, so they are
 * RF_RAMFUNC (SRAM; no libc, no division). on_frame stays in flash (XIP).
 *
 * KNOWN INCOMPATIBILITY: FAST_READ is limited to 16 pages (64 bytes, the M2a
 * PICC frame limit ISO14A_MAX_FRAME_BYTES); longer ranges are answered NAK 0
 * although real NTAG21x tags return them.
 *
 * Lock bits / OTP beyond the OR-semantics of WRITE, CFGLCK and AUTHLIM are
 * stored, not enforced (documented limitation). */
#ifndef NTAG21X_H
#define NTAG21X_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso14a_picc.h"

typedef enum {
    NTAG213 = 213,   /* 45 pages  (0x00-0x2C), CFG0 = 0x29 */
    NTAG215 = 215,   /* 135 pages (0x00-0x86), CFG0 = 0x83 */
    NTAG216 = 216,   /* 231 pages (0x00-0xE6), CFG0 = 0xE3 */
} ntag21x_type_t;

#define NTAG21X_MAX_PAGES 231u

typedef struct {
    ntag21x_type_t type;
    uint16_t npages;                      /* 45 / 135 / 231 */
    uint8_t  pages[NTAG21X_MAX_PAGES][4]; /* full memory image */
    uint8_t  sig[32];                     /* READ_SIG answer (default zeros) */
    uint32_t nfc_counter;                 /* 24 bit, reported by READ_CNT when enabled */
    /* volatile session state (cleared by on_select / on_deselect) */
    bool     authenticated;               /* valid PWD_AUTH this session */
    bool     compat_pending;              /* COMPAT_WRITE phase 2 expected */
    uint8_t  compat_page;
} ntag21x_t;

/* Geometry helpers; 0 for an invalid type. */
uint16_t ntag21x_npages(ntag21x_type_t type);
uint16_t ntag21x_cfg_page(ntag21x_type_t type);   /* CFG0 page (CFG1 +1, PWD +2, PACK +3) */

/* Factory image (§6) for the 7-byte UID (uid7[0] and uid7[3] must not be 0x88:
 * UID0 is the cascade tag; UID3 is the first byte of cascade level 2, which
 * iso14a_picc_init would refuse).
 * false on NULL / bad type / bad UID. Clears sig, counter, session state. */
bool ntag21x_init(ntag21x_t *t, ntag21x_type_t type, const uint8_t uid7[7]);

/* Load a full memory image (npages*4 bytes: 180 / 540 / 924 selects the
 * type). Validates length, BCC0 (0x88^UID0^UID1^UID2) and BCC1 (UID3..6);
 * rejects image[0] and image[4] (UID0, UID3) == 0x88 like ntag21x_init.
 * On failure *t is untouched. sig/counter are reset, session state cleared. */
bool ntag21x_load(ntag21x_t *t, const uint8_t *image, size_t len);

/* Fill a PICC config: 7-byte UID from pages 0-2, ATQA 44 00, SAK 00,
 * ops = &ntag21x_ops, ctx = t. */
void ntag21x_picc_cfg(const ntag21x_t *t, iso14a_picc_cfg_t *cfg);

extern const iso14a_pers_ops_t ntag21x_ops;   /* ctx = ntag21x_t * */

#endif /* NTAG21X_H */
