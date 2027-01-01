// SPDX-License-Identifier: MIT
/* FeliCa (JIS X 6319-4) Lite-S card application layer: card image + command
 * processor (docs/m2c-felica-design.md §9.1). Pure C, no SDK.
 *
 * Ported from FeLeeCa felica.[ch] (project owner's code, D11), which is
 * itself ported from the SiliCa fork with Amusement IC support
 * (src/1_1/src/main.cpp @ 7f40ed7,
 * Unlicense / public domain; attribution kept). Command semantics, status
 * flags and the system-block provisioning interface (write D_ID 0x83 /
 * SER_C 0x84 / SYS_C 0x85) stay compatible with the fork's tools.
 *
 * Differences from the fork:
 *  - all 16 user blocks 0x00..0x0F are stored (fork: 12);
 *  - ID block 0x82 bytes 8..15 (DFC + arbitrary) are stored and writable;
 *  - block numbers 0x8A..0x8F are rejected;
 *  - Lite-S MAC / MAC_A (felica_mac.h) when FELICA_IMG_MAC is set.
 *
 * Dropped from the donor (§0): DataFlash migration (felica_flags_upgrade),
 * felica_default_idm (CH592 MAC), felica_precompute and the session's
 * ran/pre/ram bookkeeping, note() listener logging, the host-bound protect
 * machinery (felica_set_protect/take_protected: write protection is now the
 * FELICA_IMG_PROTECT flag of the image, see felica_take_events()).
 *
 * Packets: packet[0] = LEN (counts itself), packet[1] = command code, CRC
 * excluded (the contract's convention in every API).
 *
 * Process-global state: felica_init() binds ONE card image; felica_process()
 * and felica_take_events() work on it (as the donor). Not reentrant. */
#ifndef FELICA_CARD_H
#define FELICA_CARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "felica_mac.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FELICA_SYSTEM_MAX 4
#define FELICA_SERVICE_MAX 4
#define FELICA_USER_BLOCKS 16          /* 0x00..0x0F */
#define FELICA_MAX_BLOCKS_PER_CMD 12   /* fork's BLOCK_MAX; Lite-S itself allows 4 (read) / 1 (write) */
#define FELICA_ERROR_BLOCKS 2          /* 0xE0, 0xE1: last failed command (SiliCa debug aid) */
#define FELICA_RESP_MAX (13 + 16 * FELICA_MAX_BLOCKS_PER_CMD)
#define FELICA_LOG_LEN 9               /* the failed-command log's bytes in the image */
#define FELICA_LOG_CMD 17              /* the command bytes it gives back: length, code, IDm, bytes 10-16 */
#define FELICA_MAC_BLOCKS_MAX 4        /* a read with MAC or MAC_A: at most 4 blocks, the Lite-S limit */

/* Block numbers */
#define FELICA_BLK_RC 0x80
#define FELICA_BLK_MAC 0x81
#define FELICA_BLK_ID 0x82
#define FELICA_BLK_D_ID 0x83
#define FELICA_BLK_SER_C 0x84
#define FELICA_BLK_SYS_C 0x85
#define FELICA_BLK_CKV 0x86
#define FELICA_BLK_CK 0x87
#define FELICA_BLK_MC 0x88
#define FELICA_BLK_WCNT 0x90
#define FELICA_BLK_MAC_A 0x91
#define FELICA_BLK_STATE 0x92
#define FELICA_BLK_ERROR 0xE0

/* NFC Forum Type 3 Tag (NDEF) system code, wire order: an image listing it
 * answers Polling for 12FC with its IDm as it is and its MC block says
 * SYS_OP 01. */
#define FELICA_SC_NDEF_HI 0x12
#define FELICA_SC_NDEF_LO 0xFC
/* Amusement IC system code 88B4, wire order: a blank Lite-S image's only code. */
#define FELICA_SC_AIC_HI 0x88
#define FELICA_SC_AIC_LO 0xB4

/* Card image, 328 bytes (the donor's layout, kept). */
typedef struct {
    uint8_t idm[8];
    uint8_t pmm[8];
    uint8_t system_code[2 * FELICA_SYSTEM_MAX];   /* wire order (big endian); 0000 ends the list */
    uint8_t service_code[2 * FELICA_SERVICE_MAX]; /* wire order (little endian) */
    uint8_t id_tail[8];                           /* ID block bytes 8..15: DFC (2) + arbitrary (6) */
    uint8_t block[FELICA_USER_BLOCKS][16];
    uint8_t last_error[FELICA_LOG_LEN];           /* last failed read: length, code, bytes 10-16 (blocks E0-E1) */
    uint8_t key_check;                            /* felica_key_check() of ckv, wcnt, ck */
    uint8_t ckv[2];                               /* block 86 bytes 0-1, the card key version (readable) */
    uint8_t wcnt[3];                              /* block 90 bytes 0-2, the write count, little endian */
    uint8_t ck[16];                               /* block 87, the card key: written by a reader, never read */
    uint8_t flags;                                /* FELICA_IMG_* */
} felica_card_t;

/* Write protection of the image (the donor's host_protect + felica_set_protect folded into the image): a reader's
 * write is acknowledged and readable while the field lasts but is not reported as FELICA_EV_DATA_CHANGED (nothing to
 * persist). Unlike the donor nothing restores the parts afterwards (no DataFlash here: the image is RAM, and a
 * firmware that wants the old contents back re-initialises it with felica_defaults()). A fresh image has it on. */
#define FELICA_IMG_PROTECT 0x01u
/* MAC / MAC_A authentication on (felica_mac.h): a reader's RC write makes a session key, block 81 reads the MAC and
 * 91 the MAC_A of the blocks read with it, a write with a good MAC_A to STATE authenticates the reader, CKV (86) and
 * WCNT (90) read as stored, CK (87) and CKV take a reader's single-block write, and every write counts in WCNT. Off,
 * those blocks read zeros and RC / STATE / MAC_A writes are acknowledged and ignored. Default off. */
#define FELICA_IMG_MAC 0x02u
/* Donor flags kept as plain image bits: set in every image felica_defaults() builds. */
#define FELICA_IMG_KEYS 0x40u
#define FELICA_IMG_OWN 0x80u

/* key_check of an image's key fields: zero for the factory keys (felica_defaults()). felica_keys_seal() sets it. */
uint8_t felica_key_check(const felica_card_t *card);
void felica_keys_seal(felica_card_t *card);

/* A card key (block 87, 16 bytes) is set: not the factory key, zeros. */
bool felica_key_set(const uint8_t ck[16]);

/* Event flags returned by felica_take_events() */
#define FELICA_EV_DATA_CHANGED 0x01     /* card image changed: persist it */
#define FELICA_EV_IDENTITY_CHANGED 0x02 /* IDm/PMm/system code changed */

/* Fill a card image with defaults. The IDm is uid with its upper nibble cleared (system index 0);
 * uid may be NULL (IDm zero). */
void felica_defaults(felica_card_t *card, const uint8_t uid[8]);

/* The system codes, service codes and ID block tail (bytes 8-15) felica_defaults() sets. */
void felica_default_codes(uint8_t sys[2 * FELICA_SYSTEM_MAX], uint8_t svc[2 * FELICA_SERVICE_MAX], uint8_t tail[8]);

/* Copy out the PMm felica_defaults() uses (FeliCa Lite-S). */
void felica_default_pmm(uint8_t pmm[8]);

/* Bind the card image the command processor works on; clears the pending events. */
void felica_init(felica_card_t *card);

/* Process one command packet (LEN..data). Returns the response length (== resp[0]), or 0 for "no response".
 * resp must hold FELICA_RESP_MAX bytes. s: the field session's MAC state (felica_mac.h), kept by the caller from one
 * frame to the next and cleared (state 0) when a field session starts; NULL: none (a reader's RC write is then ignored
 * and MAC / MAC_A read zeros, as with MAC off). */
uint8_t felica_process(const uint8_t *cmd, uint8_t *resp, felica_session_t *s);

/* TSN of a Polling command packet (byte 5, the time slot count - 1, 0..15 for a well-formed command), 0 when cmd is
 * not a Polling command or is shorter than 6 bytes. The engine picks its answer slot with it (§2.2). */
uint8_t felica_poll_tsn(const uint8_t *cmd);

/* Return and clear accumulated FELICA_EV_* flags. FELICA_EV_DATA_CHANGED is left out while the bound image has
 * FELICA_IMG_PROTECT. */
uint8_t felica_take_events(void);

#ifdef __cplusplus
}
#endif

#endif
