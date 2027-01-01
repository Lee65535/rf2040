// SPDX-License-Identifier: MIT
/* FeliCa reader transactions over an injected transport (docs/m2c-felica-design.md §9.4). Pure C, no SDK.
 *
 * Written fresh for rf2040 (no donor: the FeLeeCa reader ran on an RFAL front end). The layer builds command
 * packets with felica_cmd_*, hands them to the transport (felica_reader_rf.[ch] on the engine in firmware, a loopback
 * to felica_card in host tests, airfelica through the real codecs), reads the frames back and parses them. All times
 * are in 1/fc ("nfc" units); the binding converts them with rf_ratio.h, so nothing here depends on the clock ratio.
 *
 * Packets everywhere are LEN..data, CRC excluded (felica_frame.h convention).
 *
 * Decisions beyond the contract (also in §15 "As built"):
 *  - the timing constants of §2/§3 (FELICA_SLOT0/SLOT/PMM_T/RD_EARLY/RD_MIN_TURN/RD_TAIL_NFC, FELICA_PKT_MAX) come
 *    from felica_frame.h (S1); the pre-merge #ifndef fallback copies were removed at integration;
 *  - Polling RX window: opens FELICA_SLOT0_NFC - FELICA_RD_EARLY_NFC after the command end and closes at
 *    FELICA_SLOT0_NFC + FELICA_SLOT_NFC*(tsn+1) + FELICA_RD_TAIL_NFC, so the last slot is received whole; the
 *    binding caps the window at RF_ENGINE_MAX_XFER_NFC;
 *  - other commands: opens at FELICA_RD_MIN_TURN_NFC, spans felica_pmm_timeout_nfc() + one maximum frame;
 *  - read / write / rsc return RF_OK only for a well-formed answer of THIS card whose status flag 1 is 0; a
 *    non-zero status flag gives RF_NAK with sf1/sf2 filled (the data is then not valid); a frame from another
 *    IDm gives RF_COLLISION; short or malformed frames RF_FRAMEERR;
 *  - the Polling scratch (up to 16 responses, ~4.2 KB) is not on the stack (the RP2040 stack is small) and, since
 *    M3 (docs/m3-design.md §3.5), not a static of this layer either: the transport provides it
 *    (felica_pcd_t.poll_resp; the firmware binding points it into the reader arena), so the layer is pure and not
 *    reentrant per transport. */
#ifndef FELICA_PCD_H
#define FELICA_PCD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "felica_cmd.h"
#include "rf_types.h"

#include "felica_frame.h" /* §2/§3 timing and framing constants (S1), incl. FELICA_RD_*_NFC */
#include "felica_codec.h" /* felica_env_ev_t / felica_env_cfg_t (S4 transport helper below) */

/* One maximum frame on the air: 48 preamble bits + 16 sync bits + (LEN max + 2 CRC) bytes, 64/fc a bit. */
#define FELICA_PCD_MAX_FRAME_NFC ((48u + 16u + (FELICA_PKT_MAX + 2u) * 8u) * FELICA_BIT_NFC)
/* Most responses one Polling can bring (slot 0..15). */
#define FELICA_PCD_MAX_SLOTS 16u

typedef struct {
    uint8_t     pkt[FELICA_PKT_MAX];  /* LEN..data */
    uint16_t    len;
    uint8_t     slot;                 /* Polling: slot index; else 0 */
    rf_status_t st;                   /* per-frame decode status */
} felica_pcd_resp_t;

typedef struct {
    const uint8_t *pkt;       /* command packet */
    uint32_t rx_open_nfc;     /* after TX end */
    uint32_t rx_window_nfc;
    uint8_t  polling;         /* 1: assign slots from timing */
    bool     rate424;         /* default 212 kbit/s; slot and wait times remain in carrier cycles */
} felica_pcd_req_t;

/* The transport: send rq->pkt (preamble, sync, CRC added below), receive up to max frames in the window into resp[]
 * (a frame that fails to decode still takes an entry, with st != RF_OK; Polling frames carry their slot), *n = frames
 * put there. Returns RF_OK when at least one entry was made, RF_NORESP when nothing was received, otherwise the
 * transport's error (RF_FIELD_OFF, RF_TIMEOUT, RF_OVERFLOW, RF_PARAM, ...). */
typedef rf_status_t (*felica_pcd_xfer_fn)(void *ctx, const felica_pcd_req_t *rq,
                                         felica_pcd_resp_t *resp, uint32_t max, uint32_t *n);
/* poll_resp: the Polling scratch, FELICA_PCD_MAX_SLOTS entries, owned by the transport (M3: the reader arena's
 * fel.poll_resp in firmware); NULL -> felica_pcd_poll returns RF_PARAM. */
typedef struct { felica_pcd_xfer_fn xfer; void *ctx; felica_pcd_resp_t *poll_resp; } felica_pcd_t;

/* ---- transport helpers (S4: shared by felica_reader_rf.c and tests/host/airfelica.c) ---- */

/* Polling slot of a frame whose first preamble transition lies t_nfc after the command end (docs/m2c-felica-design.md
 * §2.2 "the slot whose interval contains its first detected preamble transition"). Slot s's interval is taken as
 * [SLOT0 + s*SLOT - FELICA_RD_EARLY_NFC, SLOT0 + (s+1)*SLOT - FELICA_RD_EARLY_NFC): the same early margin the RX
 * window opens with, so a card answering a little before its nominal slot start (or a capture-enable bias, rf_engine.h)
 * keeps its slot [§15 O-S4.3]. Earlier than slot 0's interval -> 0, later than slot 15's -> 15. Pure, flash. */
uint8_t felica_pcd_slot_of(uint32_t t_nfc);

/* Decode every frame of an env-event list (felica_env_events() output) into resp[] by the felica_env_decode() loop,
 * at most max entries: a frame that decodes takes an entry with st = RF_OK, len = LEN, pkt = LEN..data; one that fails
 * (RF_FRAMEERR, RF_CRCERR, ...) takes an entry with that st and len 0. Stops at RF_NORESP, at max, or when the decoder
 * makes no progress. polling != 0: each entry's slot = felica_pcd_slot_of(t0_nfc + first_cyc / cfg->cycles_per_fc),
 * t0_nfc = command end -> event time 0 (the capture enable) in 1/fc; else slot 0. *first_nfc (may be NULL) = the first
 * entry's first preamble transition after the command end (0 if none). Returns the entry count. Pure, flash. */
uint32_t felica_pcd_frames(const felica_env_ev_t *ev, uint32_t ne, const felica_env_cfg_t *cfg, uint32_t t0_nfc,
                           uint8_t polling, felica_pcd_resp_t *resp, uint32_t max, uint32_t *first_nfc);

/* MRTI byte (PMm[2..7]) -> timeout in 1/fc: T * ((B+1)*n + (A+1)) * 4^E,
 * E = b>>6, B = (b>>3)&7, A = b&7, T = 4096/fc. */
uint32_t felica_pmm_timeout_nfc(uint8_t mrti, uint32_t n);

typedef struct { uint8_t idm[8], pmm[8]; uint8_t sc[2]; uint8_t has_sc; uint8_t slot; } felica_card_info_t;

/* Polling: up to max cards (one per slot, CRC-good frames only; a slot with a frame error counts in *collisions).
 * rc = request code (0, 1, 2); with rc 1 each card's system code is in sc (has_sc = 1). tsn 0..15, else RF_PARAM.
 * RF_NORESP if no card (collisions may still be > 0: damaged frames only). */
rf_status_t felica_pcd_poll(const felica_pcd_t *p, uint16_t sc, uint8_t rc, uint8_t tsn,
                            felica_card_info_t *out, uint32_t max, uint32_t *n, uint32_t *collisions);

/* Read Without Encryption of n blocks (1..FELICA_CMD_MAX_BLOCKS, block numbers as in blocks[]) of service; out gets
 * 16*n bytes. sf1 / sf2 (either may be NULL) get the status flags. */
rf_status_t felica_pcd_read(const felica_pcd_t *p, const felica_card_info_t *card, uint16_t service,
                            const uint8_t *blocks, uint32_t n, uint8_t *out, uint8_t *sf1, uint8_t *sf2);

/* Write Without Encryption of one 16-byte block. */
rf_status_t felica_pcd_write(const felica_pcd_t *p, const felica_card_info_t *card, uint16_t service,
                             uint8_t block, const uint8_t data[16], uint8_t *sf1, uint8_t *sf2);

/* Request System Code: the card's system codes (2 bytes each, wire order) into codes, at most max of them; *n = how
 * many. */
rf_status_t felica_pcd_rsc(const felica_pcd_t *p, const felica_card_info_t *card,
                           uint8_t *codes, uint32_t max, uint32_t *n);

#endif
