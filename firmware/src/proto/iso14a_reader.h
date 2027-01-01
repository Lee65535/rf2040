// SPDX-License-Identifier: MIT
/* ISO14443A reader helpers on top of the engine (firmware only).
 * iso14a_reqa() itself is declared in iso14a.h (docs/m1-design.md §3.4);
 * this header is an M1 extension: the short-frame action builder (shared by
 * the transceive path and the boot-time T2.0 print) and last-transceive
 * diagnostics for the demo loop. M2a (docs/m2a-design.md §7): the firmware
 * binding of the bit-level iso14a_pcd transport to rf_engine_reader_xfer. */
#ifndef ISO14A_READER_H
#define ISO14A_READER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "iso14a.h"
#include "iso14a_pcd.h"

#define ISO14A_REQA 0x26u
#define ISO14A_WUPA 0x52u
#define ISO14A_FDT_N_SHORT 9u   /* REQA/WUPA/ANTICOLL/SELECT (behaviors §6.2) */

/* Buffer sizes of the binding (iso14a_reader.c), public since M3 (docs/m3-design.md §3.5): the buffers
 * live in the reader arena (src/app/rf_arena.h, member a14) in every build.
 * TX: Miller, <= 1 pause per symbol -> <= 2 runs per symbol; SOF + bits + EOF (2 symbols); sized for the
 * largest frame M2a sends (4.8 KB). RX: four START/END pairs per modulated half, one extra START if
 * the carrier is visible at enable. A 66-byte answer takes up to 4761 words. Allow both halves to be
 * modulated throughout a collision and leave headroom for noise. The b14 arena member is still larger. */
#define ISO14A_RD_TX_ACTIONS (2u * (ISO14A_MAX_FRAME_BITS + 4u))
#define ISO14A_RD_RX_WORDS   10240u
_Static_assert(ISO14A_RD_RX_WORDS > 1u + 8u * (1u + 2u * ISO14A_MAX_FRAME_BITS),
               "A full collided 14A answer must fit the envelope DMA buffer");

/* Build the Miller action list (unit 32/fc) for a 7-bit short frame.
 * Returns the action count (0 on error); *tail_nfc = 1/fc from the end of
 * the last pause to TX end (may be NULL). */
size_t iso14a_build_short_frame(uint8_t cmd7, rf_action_t *out, size_t max,
                                uint32_t *tail_nfc);

/* What happened in the last transfer (iso14a_reader_xfer(), hence also
 * iso14a_reqa() and every iso14a_pcd_* call through iso14a_reader_pcd()). */
typedef struct {
    rf_status_t xfer;          /* engine status */
    rf_status_t decode;        /* rf_rx14a_decode status (RF_OK if not run) */
    uint32_t    rx_words;      /* PIO words captured */
    bool        overflow;
    uint32_t    rx_start_nfc;  /* capture enable after TX end, 1/fc */
    uint32_t    nbits;         /* decoded PICC bits */
    uint32_t    sof_cycle;     /* SOF, sysclk cycles after capture enable
                                  (/ RF_SYS_PER_FC -> 1/fc) */
    uint32_t    fdt_meas_nfc;  /* last pause end -> PICC SOF, 1/fc (0 = n/a) */
} iso14a_reader_diag_t;

const iso14a_reader_diag_t *iso14a_reader_last(void);

/* Firmware iso14a_pcd_xfer_fn (m2a-design §7; ctx unused). In the app, the transfer
 * runs from SRAM (IRQs masked inside the engine only):
 *   - Miller-encodes the framed TX bits (<= ISO14A_MAX_FRAME_BITS);
 *   - FDT reference = end of the last PCD pause, last bit = last framed
 *     bit: rx_delay = iso14a_fdt_nfc(fdt_n, last bit) - tail - 128 (the
 *     capture opens one bit early, engine bias in rf_engine.h);
 *   - window = 128 + rx_wait_nfc + (rx_max_bits + 4) * 128, reduced so
 *     TX + delay + window <= RF_ENGINE_MAX_XFER_NFC (RF_PARAM if TX + delay
 *     alone exceed it); rx_max_bits == 0 -> TX only, no capture, RF_OK with
 *     nbits 0;
 *   - decode: envelope START timestamps + rf_rx14a_decode into rx->bits
 *     (rx->max_bits) with end_cycle = the engine's whole-32/fc capture length.
 * Status precedence: engine status (RF_FIELD_OFF, RF_TIMEOUT, RF_PARAM);
 * capture buffer full -> RF_OVERFLOW; no word captured -> RF_NORESP;
 * malformed envelope sequence -> RF_FRAMEERR; then the decode
 * status: RF_OK / RF_COLLISION (rx->nbits, rx->coll_bit set) / RF_NORESP /
 * RF_FRAMEERR; more bits than rx->max_bits -> RF_OVERFLOW. rx->nbits = 0
 * and rx->coll_bit = -1 unless RF_OK / RF_COLLISION. */
rf_status_t iso14a_reader_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx);

/* Reader instance bound to iso14a_reader_xfer (static, never NULL). */
iso14a_pcd_t *iso14a_reader_pcd(void);

#endif /* ISO14A_READER_H */
