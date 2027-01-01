// SPDX-License-Identifier: MIT
/* MIFARE Classic dictionary key check (see mf1_dict.h).
 * Re-activation goes through iso14a_pcd_reselect (WUPA + SELECT of the
 * known UID), so the search never moves to another card in the field. */
#include "mf1_dict.h"

#include "mf1_reader.h"

/* Built-in keys: only well-known, publicly documented defaults.
 *  FFFFFFFFFFFF  factory transport key (NXP MF1S50/MF1S70 data sheets)
 *  A0A1A2A3A4A5  NFC Forum / MAD key A (NXP AN10787 MAD application note)
 *  D3F7D3F7D3F7  NFC Forum NDEF key A (NXP AN1305)
 *  000000000000, B0B1B2B3B4B5, 4D3A99C351DD, 1A982C7E459A, AABBCCDDEEFF,
 *  714C5C886E97, 587EE5F9350F, A0478CC39091, 533CB6C723F6, 8FD0A4F256E9
 *                the default-key lists published with the open-source MFOC
 *                tool and in public MIFARE Classic documentation.
 * No key from a closed binary or a private recovery is listed. */
const uint8_t mf1_dict_default_keys[][6] = {
    {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},
    {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5},
    {0xD3, 0xF7, 0xD3, 0xF7, 0xD3, 0xF7},
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    {0xB0, 0xB1, 0xB2, 0xB3, 0xB4, 0xB5},
    {0x4D, 0x3A, 0x99, 0xC3, 0x51, 0xDD},
    {0x1A, 0x98, 0x2C, 0x7E, 0x45, 0x9A},
    {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF},
    {0x71, 0x4C, 0x5C, 0x88, 0x6E, 0x97},
    {0x58, 0x7E, 0xE5, 0xF9, 0x35, 0x0F},
    {0xA0, 0x47, 0x8C, 0xC3, 0x90, 0x91},
    {0x53, 0x3C, 0xB6, 0xC7, 0x23, 0xF6},
    {0x8F, 0xD0, 0xA4, 0xF2, 0x56, 0xE9},
};
const uint32_t mf1_dict_default_nkeys = sizeof mf1_dict_default_keys / sizeof mf1_dict_default_keys[0];

rf_status_t mf1_dict_check(iso14a_pcd_t *pcd, iso14a_card_t *card, uint8_t block,
                           uint8_t keytype, const uint8_t (*keys)[6], uint32_t nkeys,
                           uint32_t *found)
{
    if (pcd == NULL || pcd->xfer == NULL || card == NULL || keys == NULL || nkeys == 0u ||
        found == NULL || keytype > 1u)
        return RF_PARAM;

    if (card->uid_len != 4u && card->uid_len != 7u && card->uid_len != 10u)
        return RF_PARAM;

    mf1_reader_t r;
    mf1_reader_init(&r, pcd, card);
    for (uint32_t i = 0; i < nkeys; i++) {
        if (i != 0u) {
            /* WUPA wakes every HALTed card in the field too: select the
             * target by its UID (no anticollision), the others drop out */
            rf_status_t as = iso14a_pcd_reselect(pcd, true, card);
            if (as != RF_OK)
                return as;
            r.authed = false;   /* cipher UID unchanged: same card */
        }
        rf_status_t st = mf1_reader_auth(&r, block, keytype, keys[i]);
        if (st == RF_OK) {
            *found = i;
            return RF_OK;
        }
        if (st != RF_AUTHERR)
            return st;
    }
    return RF_AUTHERR;
}
