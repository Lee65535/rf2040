// SPDX-License-Identifier: MIT
/* Generic SLIX-like ISO 15693 card image (iso15693_generic.h; docs/m2c-iso15693-design.md §9.3). */
#include "iso15693_generic.h"

void iso15693_generic_card(iso15693_card_t *c, uint8_t mem[28 * 4], const uint8_t fid[8])
{
    for (uint32_t i = 0; i < 4u; i++)
        c->uid[i] = fid[3u + i];
    c->uid[4] = (uint8_t)((fid[7] & 0xE7u) | 0x10u);   /* type bits 4..3 = 10b: SLIX [dsheet-check] */
    c->uid[5] = 0x01;                                  /* ICODE family [std-check] */
    c->uid[6] = 0x04;                                  /* NXP */
    c->uid[7] = ISO15693_UID_MSB;
    c->dsfid = 0x00;
    c->afi = 0x00;
    c->ic_ref = ISO15693_GENERIC_IC_REF;
    c->nblocks = ISO15693_GENERIC_BLOCKS;
    c->bsize = ISO15693_GENERIC_BSIZE;
    c->afi_locked = 0;
    c->dsfid_locked = 0;
    for (uint32_t i = 0; i < sizeof(c->lock); i++)
        c->lock[i] = 0;
    for (uint32_t i = 0; i < ISO15693_GENERIC_MEM; i++)
        mem[i] = 0;
    static const uint8_t cc[8] = { 0xE1, 0x40, 0x0D, 0x01,     /* T5T CC: magic, v1.0 rw, MLEN 13, read multiple */
                                   0x03, 0x00, 0xFE, 0x00 };   /* empty NDEF TLV, terminator TLV */
    for (uint32_t i = 0; i < sizeof(cc); i++)
        mem[i] = cc[i];
    c->mem = mem;
    c->on_custom = 0;
    c->ctx = 0;
}
