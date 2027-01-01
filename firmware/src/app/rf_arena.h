// SPDX-License-Identifier: MIT
/* Reader buffer arena (docs/m3-design.md §3.5, §1.5, L2; M3-S1).
 *
 * One union replaces the static buffers of every reader binding (iso14a_reader.c, felica_reader_rf.c,
 * felica_pcd.c's Polling scratch, iso14b_reader_rf.c, iso15693_reader_rf.c), in EVERY build (demo images
 * too: one code path). One member is active at a time; the buffers are per-transfer scratch: no reader
 * keeps arena state across calls (fwtests run reader A, reader B, reader A and compare). Only core0
 * touches the arena.
 *
 * Ownership: every binding calls rf_arena_claim(<its owner>) at its entry. A reader claim replaces any
 * other reader (scratch), but never a session owner: while RF_ARENA_SNIFF (a sniff session, §8) or
 * RF_ARENA_FLASH (a FILE_PROGRAM read-modify-write, §7.3) holds the arena, a reader claim is a CONFLICT
 * (counted by rf_arena_conflicts(); builds with RF_ARENA_TRAP=1 trap: the "debug builds assert on every
 * reader entry" of §3.5). Session owners release with rf_arena_release().
 *
 * Layout (bytes, both ratios; §1.5):
 *   a14    rf_action_t tx[ISO14A_RD_TX_ACTIONS] (4784) + uint32_t rx[ISO14A_RD_RX_WORDS] (40960)  45 744
 *   fel    tx[FELICA_PCD_ACTIONS_MAX] (16964) + rx[4096] (16384) + ev[4096] (32768)
 *          + felica_pcd_resp_t poll_resp[FELICA_PCD_MAX_SLOTS] (4224)                             70 340
 *   b14    TX in first half, rx[8192] in second half, then ev[8192] across both                   65 536
 *   tag    temporary B/F/V reply waveform, rebuilt for each run                                    5 228
 *   v15    rx[ISO15693_RD_RX_WORDS] (32768) + tx[ISO15693_PCD_ACTIONS_MAX] (2080)                  34 848
 *   sniff  env[4096] (16384-aligned) + pw[1024] (4096-aligned) + rec[16384] + edges[8192]
 *          + tbits[512] + rwords[128] + pk_data[256] + pk_par[32]                                  70 944
 *   flash  sec[4096] (FILE_PROGRAM read-modify-write)                                                4 096
 * As built: the v15 member is unconditional (the contract guarded it with RF2040_HAVE_ISO15693 only
 * until the 15693 slice merged; its constants now always exist).
 *
 * Pure C: no SDK header (the protocol headers below are the pure ones). */
#ifndef RF_ARENA_H
#define RF_ARENA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "rf_types.h"            /* rf_action_t */
#include "iso14a_reader.h"       /* ISO14A_RD_TX_ACTIONS, ISO14A_RD_RX_WORDS */
#include "felica_codec.h"        /* FELICA_PCD_ACTIONS_MAX, felica_env_ev_t */
#include "felica_pcd.h"          /* felica_pcd_resp_t, FELICA_PCD_MAX_SLOTS */
#include "felica_reader_rf.h"    /* FELICA_RD_RX_WORDS */
#include "iso14b_codec.h"        /* ISO14B_PCD_ACTIONS_MAX, iso14b_env_ev_t */
#include "iso14b_reader_rf.h"    /* ISO14B_RD_RX_WORDS */
#include "iso15693_codec.h"      /* ISO15693_PCD_ACTIONS_MAX */
#include "iso15693_reader_rf.h"  /* ISO15693_RD_RX_WORDS */

typedef enum { RF_ARENA_FREE = 0, RF_ARENA_A14, RF_ARENA_FEL, RF_ARENA_B14, RF_ARENA_V15, RF_ARENA_SNIFF,
               RF_ARENA_FLASH /* FILE_PROGRAM read-modify-write sector, §7.3 */ } rf_arena_owner_t;

#define RF_ARENA_SNIFF_RING_WORDS 4096u   /* env write ring: ring_size 14 on the DMA write side (§1.4) */
#define RF_ARENA_SNIFF_PW_WORDS   1024u   /* pause write ring: ring_size 12 (M3-S6, D-S6.1) */
#define RF_ARENA_SNIFF_EDGES      8192u   /* one card burst (M3-S6) */
#define RF_ARENA_SNIFF_REC_BYTES  16384u
#define RF_ARENA_FLASH_BYTES      4096u
#define RF_ARENA_ALIGN            16384u  /* the sniff ring's DMA write-ring alignment */

typedef union {
    struct { rf_action_t tx[ISO14A_RD_TX_ACTIONS]; uint32_t rx[ISO14A_RD_RX_WORDS]; } a14;
    struct { rf_action_t tx[FELICA_PCD_ACTIONS_MAX]; uint32_t rx[FELICA_RD_RX_WORDS];
             felica_env_ev_t ev[FELICA_RD_RX_WORDS];
             felica_pcd_resp_t poll_resp[FELICA_PCD_MAX_SLOTS]; } fel;   /* was static in felica_pcd.c */
    /* After DMA stops, expand 4-byte words into 8-byte events from the
     * front. The first half holds TX until the engine has consumed it. */
    union {
        struct {
            union {
                rf_action_t tx[ISO14B_PCD_ACTIONS_MAX];
                uint32_t head[ISO14B_RD_RX_WORDS];
            };
            uint32_t rx[ISO14B_RD_RX_WORDS];
        };
        iso14b_env_ev_t ev[ISO14B_RD_RX_WORDS];
    } b14;
    /* Core 0 transmits B/F/V synchronously, outside reader and flash calls.
     * The only emulation used during sniffing is A, with its own TX buffer. */
    uint32_t tag_reply[ISO15693_VICC_WORDS_MAX];
    struct { uint32_t rx[ISO15693_RD_RX_WORDS]; rf_action_t tx[ISO15693_PCD_ACTIONS_MAX]; } v15;
    struct { uint32_t ring[RF_ARENA_SNIFF_RING_WORDS];   /* env write ring, offset 0 -> 16384-aligned */
             uint32_t pw[RF_ARENA_SNIFF_PW_WORDS];       /* pause write ring (PIO1 SM0), offset 16384 */
             uint8_t  rec[RF_ARENA_SNIFF_REC_BYTES];     /* record ring (§8.3) */
             uint32_t edges[RF_ARENA_SNIFF_EDGES];       /* tag-on: one card burst; tag-off: image */
             uint8_t  tbits[512];                        /* rf_rx14a_decode framed bits */
             uint32_t rwords[128];                       /* rf_tag14a_dec framed bits */
             uint8_t  pk_data[256];                      /* rf_sniff_pack_14a data (RF_SNIFF_NBITS_MAX / 8) */
             uint8_t  pk_par[32]; } sniff;
    struct { uint8_t sec[RF_ARENA_FLASH_BYTES]; } flash;  /* FILE_PROGRAM read-modify-write */
} rf_arena_t;

extern rf_arena_t rf_arena __attribute__((aligned(16384), section(".bss.rf_arena")));

_Static_assert(sizeof(rf_arena_t) <= 70u * 1024u, "reader/sniffer arena budget");
_Static_assert(sizeof(((rf_arena_t *)0)->tag_reply) <= offsetof(rf_arena_t, sniff.rec),
               "tag replies must preserve queued sniff records");
_Static_assert(offsetof(rf_arena_t, sniff.ring) == 0, "ring alignment");
_Static_assert(sizeof(((rf_arena_t *)0)->sniff.ring) == RF_ARENA_ALIGN, "ring_size 14: 16 KB ring");
_Static_assert(offsetof(rf_arena_t, sniff.pw) % (RF_ARENA_SNIFF_PW_WORDS * 4u) == 0u, "pw ring alignment");
/* After k iterations the stores end at 8*k and the next unread
 * word starts at offset + 4*k. The tightest bound is the full array. */
_Static_assert(sizeof(iso14b_env_ev_t) == 2u * sizeof(uint32_t), "14B expansion ratio");
_Static_assert(offsetof(rf_arena_t, b14.rx) >= sizeof(((rf_arena_t *)0)->b14.rx),
               "14B event stores must not overwrite unread words");

/* core0. Records the owner; true = granted. A reader owner (A14/FEL/B14/V15) replaces any reader or FREE;
 * a reader claim while SNIFF or FLASH holds the arena is a conflict: false, counted, the owner is NOT
 * changed (trap with RF_ARENA_TRAP=1), and the binding returns RF_PARAM without touching the buffers.
 * SNIFF / FLASH claims always take the arena (their callers stop readers first). As built: returns bool
 * (the contract's void), so a conflict cannot overwrite a sniff ring in a release build either. */
bool rf_arena_claim(rf_arena_owner_t who);
/* core0. Back to FREE if `who` holds the arena (a session owner's end); otherwise nothing. */
void rf_arena_release(rf_arena_owner_t who);
rf_arena_owner_t rf_arena_owner(void);
uint32_t rf_arena_conflicts(void);   /* reader claims refused since boot */

#endif /* RF_ARENA_H */
