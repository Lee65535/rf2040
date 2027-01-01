// SPDX-License-Identifier: MIT
/* ISO/IEC 14443-4 initiator, shared by PN532 Type A and Type B targets.
 * One block number per PN532 instance, valid only while tg_iso_dep is set.
 * Call on core 0 with the host instance lent, as for pn532_exec(). */
#ifndef PN532_ISODEP_H
#define PN532_ISODEP_H

#include "pn532_cmd.h"

bool pn532_iso_ats(pn532_t *p, const uint8_t *ats, uint16_t n);
/* Append ATTRIB_RES length + bytes after ATQB. Length zero leaves only the raw Type B path. */
uint16_t pn532_iso_attrib(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *atqb, uint16_t n, uint8_t *out);
uint16_t pn532_iso_exchange(pn532_t *p, const pn532_be_t *be, void *c, const uint8_t *in, uint16_t n, uint8_t *out);
uint16_t pn532_iso_presence(pn532_t *p, const pn532_be_t *be, void *c, uint8_t *out);

#endif
