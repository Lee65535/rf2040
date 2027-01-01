// SPDX-License-Identifier: MIT
/* Minimal 14A sniffer session (docs/m3-design.md §8; M3-S6). core0, flash; app image only.
 *
 * The dispatcher's sniff hooks (rf_app_hooks.h: rf_hook_sniff_start / _stop / _active / _step) are
 * defined in sniff14a.c on top of this API. SNIFF_START a[0] = the Shortcut code, a[1] = TagAddr:
 *  - 0x0006 TAGOFFSNIFF (§8.1): MF1 4B1K emulation (rf_pers MF1 from ISO14A/MF1_4B1K.BIN record TagAddr;
 *    missing / unreadable / invalid -> the default card: UID 01 02 03 04, BCC 04, SAK 08, ATQA 04 00,
 *    transport trailers FF..FF FF 07 80 69 FF..FF); every reader AUTH attempt the emulated card logs
 *    becomes one RF_SNIFF_PROTO_MF1_AUTH record (sniff14a_dec.h). No key recovery of any kind.
 *  - 0x0005 TAGONSNIFF (§8.2): field and load off; PIO0 SM1 rf_rx_env (RX_READER, gap 4/fc) and PIO1 SM0
 *    rf_rx_pause (RX_TAG) into DMA write rings in the arena, started back to back; sniff14a_dec decodes
 *    both directions into rf_sniff_rec_t records. At ratio 10 the diagnostic session records public
 *    polling, selection and test reads only (see docs/sniff-r10.md for the timing and signal limits).
 * Both: the arena (RF_ARENA_SNIFF) holds the record ring the dispatcher's RF_OP_SNIFF_FETCH drains
 * (rf_dispatch_sniff_ring); NFCStatus BUSY is held (rf_status_hold) from the start until the stop (G-50);
 * the records are lost at the stop (the arena is released), as in S11.
 *
 * Tag-on session rules (§8.2 Overrun / re-arm):
 *  - overrun: a ring position more than (ring - RF_SNIFF_OVR_MARGIN words) ahead of the decoder before or
 *    after a poll, or an SM RXSTALL flag -> meters restarted, decoder restarted, the next stored record
 *    carries RF_SNIFF_F_OVERFLOW;
 *  - restarts at a quiet moment (no frame open): either channel without a word for RF_SNIFF_IDLE_RESTART_MS
 *    (the env count wraps after 25.3 s / 63.3 s, the pause count after 127 s), and a re-arm once a ring
 *    position passes 0xC0000000 (fewer than 2^30 transfers left);
 *  - time: clk_sys since the sniff start from time_us_64 (sampled before the DMA positions, minus
 *    RF_SNIFF_NOW_MARGIN_US for the meters' push latency and the enable-vs-clock offset); t_nfc in the
 *    records = (enable time + decoder time) / RF_SYS_PER_FC.
 * Decode-latency limit (M3-S6 review fix, m3-design.md §15.14): a card burst is decoded in one
 * call once it ends, while the 4096-word env ring absorbs the next exchange. At ratio 25
 * back-to-back card answers of up to 128 data bytes + CRC_A at a READ pace (1300-3300/fc between
 * exchanges) decode without loss in the synthetic replay. See docs/sniff-r10.md for both clock ratios
 * and the post-poll backlog check. One burst is also capped by the edge buffer
 * (edges[8192]: ~227 bytes, longer -> TRUNC).
 */
#ifndef SNIFF14A_H
#define SNIFF14A_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"
#include "rf_ratio.h"

#define RF_SNIFF_SC_TAGON   0x0005u
#define RF_SNIFF_SC_TAGOFF  0x0006u

#ifndef RF_SNIFF_IDLE_RESTART_MS
#define RF_SNIFF_IDLE_RESTART_MS 10000u
#endif
#define RF_SNIFF_NOW_MARGIN_US   8u      /* > push latency (pause ~17 ticks) + enable offset + 1 us clock */
#define RF_SNIFF_OVR_MARGIN      16u     /* words */
#define RF_SNIFF_POLL_WORDS      512u    /* decoder words per poll (overrun checked around each; bounds the words
                                            read, not the time: a card burst is decoded whole, see above) */
#define RF_SNIFF_TAGOFF_SUB_US   10000u  /* tag-off: rf_pers_run sub-chunk (<= 5 AUTH attempts: ring of 8) */
/* Set to 1 in the deferred-mode regression test: Shortcut 0x0005 answers 0x0041. */
#ifndef RF_SNIFF_TAGON_DEFERRED
#define RF_SNIFF_TAGON_DEFERRED  0
#endif

/* The Shortcut's sniff mode is built in this image (0x0005 tag-on, 0x0006 tag-off). */
static inline bool rf_sniff_mode_built(uint32_t code)
{
    return code == RF_SNIFF_SC_TAGOFF || (code == RF_SNIFF_SC_TAGON && !RF_SNIFF_TAGON_DEFERRED);
}

/* Start a session (any running one is stopped first): code 0x0005 / 0x0006, tag_addr for 0x0006. RF_OK
 * = running (BUSY held, record ring ready); RF_PARAM = unknown code or no resources (nothing held). */
rf_status_t rf_sniff_start(uint32_t code, uint32_t tag_addr);
/* One dispatcher chunk (§2.3): runs until chunk_us passed, or returns early (caught up) once a request
 * waits in a mailbox lane. RF_PARAM without a session. */
rf_status_t rf_sniff_run(uint32_t chunk_us);
void rf_sniff_stop(void);
bool rf_sniff_active(void);

typedef struct {
    uint32_t starts, stops;
    uint32_t overruns, idle_restarts, rearms;
    uint32_t auths, auth_lost;
    uint32_t default_card;       /* tag-off starts that used the default card */
} rf_sniff_stats_t;
const rf_sniff_stats_t *rf_sniff_stats(void);

/* The tag-on decoder configured over the arena (positions 0, time base 0); NULL if refused. The session
 * uses it; it is also the m0sim sniff decode bench's entry (tools/m0sim/check_sniff.py, D-S6.6).
 * The arena must be held as RF_ARENA_SNIFF and the record ring initialised by the caller. */
struct rf_sniff_dec;
struct rf_sniff_dec *rf_sniff_tagon_dec(void);

#endif /* SNIFF14A_H */
