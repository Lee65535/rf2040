// SPDX-License-Identifier: MIT
/* ISO/IEC 15693-3 request parser, inventory slot / mask helpers, request builders and response parsers
 * (docs/m2c-iso15693-design.md §9.1). Pure C, no SDK. Frames here are CRC-less: iso14b_crc_append() adds the CRC
 * on the way out, the engine / VCD strips it on the way in.
 *
 * Decisions beyond the contract (also in §15 "S2 as built"):
 *  - iso15693_parse_req() also rejects n > 255 + header (par_len is a uint8_t) and NULL pointers; it clears the
 *    mask pad bits above mask_len in r->mask (so r->mask compares bytewise), and zero-fills unused mask bytes
 *    and the UID when not addressed;
 *  - iso15693_build_inventory() returns 0 for mask_len > 60 (16 slots) or > 64 (1 slot) and clears the pad bits
 *    of the last mask byte; iso15693_build_req() returns 0 if max is too small; for a custom command
 *    (0xA0..0xDF) par[0] is the IC mfg code and goes BEFORE the UID (15693-3 custom request layout);
 *  - iso15693_sysinfo_t.nblocks is uint16_t (1..256: the air byte is nblocks - 1), [D-S2.1];
 *  - iso15693_parse_sysinfo() requires the exact length implied by the info flags (b1 DSFID, b2 AFI, b3 memory
 *    size 2 bytes, b4 IC ref) and no error flag; info b5..b8 are ignored (so a protocol-extension 3-byte memory
 *    size is not recognised: its answer fails the length check);
 *  - iso15693_rsp_error(): -1 for n == 0, for an error answer whose length is not 2, and for error code 00. */
#ifndef ISO15693_CMD_H
#define ISO15693_CMD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso15693_frame.h"

typedef struct {
    uint8_t flags, cmd, mfg;           /* mfg: only for 0xA0..0xDF */
    uint8_t inventory;                 /* Inventory_flag b3: selects the meaning of b5..b8 */
    uint8_t addressed;                 /* b3 = 0: Address flag (b6) */
    uint8_t selected;                  /* b3 = 0: Select flag (b5) */
    uint8_t uid[8];                    /* air order, valid if addressed */
    uint8_t afi_present, afi, nslots;  /* b3 = 1: AFI flag (b5), Nb_slots (b6): nslots 1 or 16 */
    uint8_t mask_len, mask[8];         /* inventory: bits, LSB first */
    const uint8_t *par; uint8_t par_len;
} iso15693_req_t;

#define ISO15693_MASK_MAX_16 60u   /* 16 slots: mask + 4 slot bits <= 64 */
#define ISO15693_MASK_MAX_1  64u
#define ISO15693_INV_RSP_LEN 10u   /* 00 DSFID UID[8], no CRC */
#define ISO15693_INV_REQ_MAX 12u   /* flags 01 AFI len mask[8] */

/* RF_RAMFUNC; n without CRC, >= 2. b5/b6 are interpreted by b3 (never by the command code). b3 = 1: cmd, [mfg if
 * 0xA0..0xDF], [AFI if b5], mask_len, mask, par = rest. b3 = 0: cmd, [mfg if 0xA0..0xDF], [UID if b6], par = rest. */
bool   iso15693_parse_req(const uint8_t *d, uint32_t n, iso15693_req_t *r);
/* flags = flags_base | Inventory | AFI (afi_en) | Nb_slots (one_slot); out >= ISO15693_INV_REQ_MAX bytes. 0 on a bad
 * mask_len. mask: LSB first, (mask_len + 7) / 8 bytes (may be NULL for mask_len 0). */
size_t iso15693_build_inventory(uint8_t *out, uint8_t flags_base, bool one_slot, bool afi_en, uint8_t afi,
                                uint8_t mask_len, const uint8_t *mask);
/* flags (Address forced to (uid != NULL)), cmd, [par[0] if custom], [uid], par. 0 if it does not fit max. */
size_t iso15693_build_req(uint8_t *out, size_t max, uint8_t flags, uint8_t cmd, const uint8_t *uid /*NULL*/,
                          const uint8_t *par, size_t par_len);

typedef struct {
    uint8_t  info, uid[8], dsfid, afi;
    uint16_t nblocks;                  /* 1..256 [D-S2.1: uint16_t] */
    uint8_t  bsize, ic_ref;            /* bsize 1..32 */
    uint8_t  has;                      /* info & 0x0F: b1 DSFID, b2 AFI, b3 memory size, b4 IC ref */
} iso15693_sysinfo_t;
#define ISO15693_SYSINFO_DSFID 0x01u
#define ISO15693_SYSINFO_AFI   0x02u
#define ISO15693_SYSINFO_MEM   0x04u
#define ISO15693_SYSINFO_ICREF 0x08u
#define ISO15693_SYSINFO_MAX   15u     /* 00 info UID DSFID AFI nb bs ic, no CRC */

bool   iso15693_parse_inventory_rsp(const uint8_t *d, size_t n, uint8_t *dsfid, uint8_t uid[8]);  /* n = 10 */
bool   iso15693_parse_sysinfo(const uint8_t *d, size_t n, iso15693_sysinfo_t *s);
int    iso15693_rsp_error(const uint8_t *d, size_t n);   /* error code, 0 = OK answer, -1 malformed */
/* RF_RAMFUNC; UID bits mask_len .. mask_len + 3 (UID bit 0 = uid[0] b0); mask_len <= 60 (else 0). */
uint8_t iso15693_inv_slot(const uint8_t uid[8], uint8_t mask_len);
/* RF_RAMFUNC; the first mask_len UID bits equal the mask (pad bits above mask_len ignored); mask_len <= 64. */
bool   iso15693_mask_match(const uint8_t uid[8], const uint8_t *mask, uint8_t mask_len);

#endif
