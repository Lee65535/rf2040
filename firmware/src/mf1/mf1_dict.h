// SPDX-License-Identifier: MIT
/* MIFARE Classic dictionary key check (docs/m2b-design.md §8, FR-MF1-8).
 * Pure C, no SDK. */
#ifndef MF1_DICT_H
#define MF1_DICT_H

#include <stdint.h>

#include "iso14a_pcd.h"

/* Try keys[0..nkeys) on `block` with keytype (0 = A, 1 = B) on the card
 * described by *card, which must be activated (selected, ACTIVE) on entry.
 * After every failed attempt the card has dropped to IDLE / HALT, so before
 * each further attempt THAT card is re-selected by its UID:
 * iso14a_pcd_reselect(wupa = true, card) -- WUPA, then SELECT with the known
 * UID at every cascade level, no anticollision. WUPA also wakes every other
 * HALTed card in the field; they receive a SELECT for another UID and drop
 * back to HALT, so the search never moves to another card (an
 * iso14a_pcd_activate here would select whichever card wins the
 * anticollision and report ITS key). card->uid / uid_len are never changed.
 * A failed authentication is RF_AUTHERR from mf1_reader_auth: silence or an
 * encrypted 4-bit NACK to {nr}{ar} (darkside-style NACK of non-hardened
 * cards) or a wrong {at}; the search goes on.
 * Returns RF_OK with *found = index of the first matching key (the card is
 * then left authenticated with that key, in a session owned by a private
 * reader: re-auth to continue); RF_AUTHERR when no key matched (card state
 * unspecified: re-activate); RF_PARAM (NULL argument, nkeys 0, keytype > 1,
 * NULL keys, card->uid_len not 4/7/10); any other status aborts the search
 * and is returned unchanged: a transport error, a NAK to the AUTH command
 * (RF_NAK, e.g. block outside the card), or a failed re-select (RF_NORESP:
 * the card left the field). *found is written only on RF_OK. */
rf_status_t mf1_dict_check(iso14a_pcd_t *pcd, iso14a_card_t *card, uint8_t block,
                           uint8_t keytype, const uint8_t (*keys)[6], uint32_t nkeys,
                           uint32_t *found);

/* Small built-in list of well-known published default keys. */
extern const uint8_t mf1_dict_default_keys[][6];
extern const uint32_t mf1_dict_default_nkeys;

#endif /* MF1_DICT_H */
