// SPDX-License-Identifier: MIT
/* BEH-CAP-1/2, FR-CAP-1/2: PIO edge capture (docs/m1-design.md §3.2,
 * architecture.md §4.5).
 *
 * Reader RX: PIO0 SM1 runs the envelope meter below for 14A, 14B,
 * FeliCa and 15693. PIO0 SM0 runs src/pio/rf_rx_period.pio (÷1) on
 * rf_board.reader_rx (src/board/rf_board.h); one DMA channel moves every period word from the joined
 * RX FIFO into the caller's buffer. Word k -> cycles:
 *   period_cycles[k] = count_cycles * word[k] + count_offset
 * with word 0 measured from the SM enable inside rf_capture_reader_start().
 * The unit is clk_sys cycles: RF_SYS_PER_FC (src/engine/rf_ratio.h, 25 or
 * 10) per 1/fc; never assume 25.
 *
 * Tag RX (M2): PIO1 SM0 is loaded with src/pio/rf_rx_pause.pio (÷
 * RF_RX_PAUSE_CLKDIV = clk_sys / 67.8 MHz: ÷5 at 25 fc, ÷2 at 10 fc, so 5
 * ticks per 1/fc at both ratios; pin rf_board.tag_rx) and configured, but
 * not started, in M1. */
#ifndef RF_CAPTURE_H
#define RF_CAPTURE_H

#include <stdbool.h>
#include <stdint.h>
#include "rf2040_carrier.h"
#include "pico.h"   /* __time_critical_func */
#include "capture_dma.h"   /* RF_CAPTURE_DMA_INVALID */

/* Load the programs, claim PIO0 SM0/SM1 + PIO1 SM0 + two DMA channels,
 * configure pins (from rf_board: call after rf_board_init(); false if the
 * board is not selected). Returns false (nothing left half-claimed is guaranteed
 * only for the reader path) if any resource is unavailable. Call once. */
bool rf_capture_init(void);
#if RF2040_CARRIER_V1_0_0
/* With both reader SMs stopped, select RD_POL and normalize GP1 to idle low.
 * Allow the comparator baseline to settle before starting a meter. */
#define RF_V1_0_0_BIAS_SETTLE_US 50u
void rf_capture_polarity(bool high);
bool rf_capture_idle(void);
/* Check only around a dedicated, stopped-to-stopped period capture. */
void rf_capture_period_clear_loss(void);
bool rf_capture_period_loss(void);
#endif

/* SRAM, static-inline SDK helpers only. Resets the period meter (PC =
 * entry, FIFO and internal state cleared), arms DMA for up to `max` words
 * into buf, then enables the SM: that enable is the capture time base
 * (word 0 origin). Any capture still running is stopped first. Returns
 * false if the DMA channel is unavailable or the buffer is invalid. */
bool __time_critical_func(rf_capture_reader_start)(uint32_t *buf, uint32_t max);

/* SRAM. Disables the SM, lets DMA drain the FIFO (bounded), aborts the
 * channel (bounded) and counts completed 32-bit writes by the final
 * WRITE_ADDR relative to buf. TRANS_COUNT can clear on abort. A busy
 * channel after abort or an invalid write address returns
 * RF_CAPTURE_DMA_INVALID. A count of max means the buffer overflowed or
 * was exactly filled. Only a valid count describes readable data. */
uint32_t __time_critical_func(rf_capture_reader_stop)(void);

/* Decoder parameters of the loaded reader program (RF_RX_PERIOD_COUNT_*
 * from rf_rx_period.pio), so callers need not include the generated
 * header: sysclk cycles per count, and fixed cycles per period word
 * (clk_sys cycles: RF_SYS_PER_FC per 1/fc). */
uint32_t rf_capture_reader_count_cycles(void);
uint32_t rf_capture_reader_count_offset(void);

/* ---- Reader RX: envelope-run meter (docs/m2c-felica-design.md §5) ----
 * rf_capture_init() also loads src/pio/rf_rx_env.pio on PIO0 SM1 (same pin
 * rf_board.reader_rx, ÷RF_RX_ENV_CLKDIV = 1) and claims a second DMA channel
 * (DREQ_PIO0_RX1). Words alternate START (bit 31 = 1), END (0), the first is
 * a START; bits 30..0 = count; word k's event at
 *   sum_{j<=k} (count_cycles * count_j + (kind_j ? offset_start : offset_end))
 * clk_sys after the SM enable inside rf_capture_env_start() (exact identity).
 * gap_cyc: the run gap G in clk_sys; the meter uses G_eff = 12 + 4 g with g =
 * rf_rx_env_gap_counts(gap_cyc), |G_eff - gap_cyc| <= 2 (src/pio/rf_rx_env.pio
 * documents START/END precision and the run rule). Same start/stop, bounds
 * and overflow semantics as the period meter above; only one of the two
 * meters runs at a time (the engine starts one). */
bool     __time_critical_func(rf_capture_env_start)(uint32_t *buf, uint32_t max, uint32_t gap_cyc);
uint32_t __time_critical_func(rf_capture_env_stop)(void);   /* words captured */
uint32_t rf_capture_env_count_cycles(void);    /* RF_RX_ENV_COUNT_CYCLES (4) */
uint32_t rf_capture_env_offset_start(void);    /* RF_RX_ENV_OFFSET_START (0) */
uint32_t rf_capture_env_offset_end(void);      /* RF_RX_ENV_OFFSET_END (9) */
/* The meter's effective gap G_eff for a requested gap_cyc: RF_RX_ENV_GAP_BASE_CYCLES +
 * RF_RX_ENV_GAP_STEP_CYCLES * rf_rx_env_gap_counts(gap_cyc) = 12 + 4 g clk_sys (the G a
 * decoder must use, felica_env_cfg_t.gap_cyc; docs/m2c-felica-design.md §15 I-1). Flash,
 * pure arithmetic (callable before rf_capture_init()). [S4] */
uint32_t rf_capture_env_gap_eff_cycles(uint32_t gap_cyc);

/* ---- tag-on sniff (docs/m3-design.md §8.2, §1.4; M3-S6). Flash, not timed; core0. ----
 * The existing env channel re-armed in write-ring mode for PIO0 SM1 (ring = 1 << ring_log2_bytes bytes,
 * aligned to its size; §8.2 prototype plus the env gap, as built D-S6.2): the arm sequence of
 * rf_capture_env_start (X0, g), TRANS_COUNT 0xFFFFFFFF, the SM left DISABLED. The pause meter (PIO1 SM0,
 * rf_rx_pause) gets a DMA write ring of its own on a channel claimed at the first
 * rf_capture_pause_ring_start and freed by rf_capture_pause_ring_release (D-S6.1). Positions are absolute
 * words written mod 2^32 (0xFFFFFFFF - TRANS_COUNT); 0 when not armed. rf_sniff_meters_start enables both
 * SMs back to back (PIO0 SM1, then PIO1 SM0 with its divider phase reset; the enables are the common time
 * base, cross-block skew one store); false unless both rings are armed. A re-arm (TRANS_COUNT reload) is
 * a stop + start. *_overrun: the SM's RXSTALL flag (a word lost at a full FIFO: DMA starved). */
bool     rf_capture_env_ring_start(uint32_t *ring, uint32_t ring_log2_bytes, uint32_t gap_cyc);
uint32_t rf_capture_env_ring_pos(void);
void     rf_capture_env_ring_stop(void);
bool     rf_capture_pause_ring_start(uint32_t *ring, uint32_t ring_log2_bytes);
uint32_t rf_capture_pause_ring_pos(void);
void     rf_capture_pause_ring_stop(void);
void     rf_capture_pause_ring_release(void);   /* stop + unclaim the channel */
bool     rf_sniff_meters_start(void);
bool     rf_capture_env_overrun(void);
bool     rf_capture_pause_overrun(void);

/* Diagnostics (boot print): program offsets, -1 if not loaded. */
int rf_capture_reader_offset(void);
int rf_capture_tag_offset(void);
/* Offset of src/pio/rf_rx_env.pio in PIO0 (loaded by rf_capture_init()), -1 if
 * not loaded. The ISO 14443B tag RX runs a second instance of the program on
 * PIO0 SM2 from this offset (rf_tag_env_rx_init(), docs/m2c-iso14b-design.md
 * §6.1). Flash. */
int rf_capture_env_offset(void);

#endif /* RF_CAPTURE_H */
