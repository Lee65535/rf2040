// SPDX-License-Identifier: MIT
/* Env-word -> edge adapter for the tag-on sniffer's tag->reader direction (docs/m3-design.md §8.2
 * "Adapter", G-56; M3-S6 pure part). Pure C, no SDK, no libc, no division, no 64-bit multiply.
 *
 * Input: rf_rx_env.pio words (PIO0 SM1 on RX_READER, ÷1, through the env DMA channel in write-ring
 * mode): strictly alternating START, END, START, ... (the first word after enable is a START);
 * bit 31 = kind (1 START, 0 END), bits 30..0 = count since the previous word (word 0: since enable);
 * cycles(word) = count_cycles * count + (START ? off_start : off_end) (RF_RX_ENV_COUNT_CYCLES 4,
 * RF_RX_ENV_OFFSET_START 0, RF_RX_ENV_OFFSET_END 9 from the .pio c-sdk block). The event time of word
 * k is the prefix sum from the enable.
 *
 * Why STARTs are the edges. With an external reader's carrier the reader tap's comparator toggles at
 * fc whenever the amplitude is above the threshold (one endless env run), and goes quiet while the
 * card's load modulation pulls the amplitude down (the load-on half of each subcarrier period, 8/fc,
 * longer than the meter gap G ≈ 3-4/fc). So every subcarrier period of a modulated half-bit gives one
 * END (G after the load-on start) and one START (at the load-off start): the START times form exactly
 * the "one rising edge per subcarrier period during modulated halves" stream that rf_rx14a_decode
 * (rx_decode.h) expects, at a constant 8/fc phase that the decoder does not care about.
 *
 * Output: per BURST, the START edge times in the rf_rx_edges format (sysclk cycles, non-decreasing),
 * rebased to st->base (absolute cycles since the meter enable, 64-bit) so a burst never wraps 32 bits;
 * the caller decodes edges[0..st->nedges) with rf_rx14a_decode (end_cycle 0) and gets the frame's
 * absolute SOF time as st->base + info.sof_cycle.
 *
 * Cross-channel gating. A reader pause (100 % ASK, 2-3 µs) also silences the reader tap: the env meter
 * reports an END and then a START at the pause end. Those STARTs are not card edges, so a START within
 * [p - gate_pre, p + gate_post] of a reader pause start p (from the PIO1 SM0 pause meter, converted to
 * sysclk cycles since the same enable by the caller: ticks × RF_SYS_PER_TAG_TICK) is dropped. The
 * defaults are §8.2's "±2 µs" around the pause, with the pause's own length (≤ 40.5/fc) added on the
 * post side because the meter timestamps the pause START: pre 27/fc (2 µs), post 68/fc (40.5/fc +
 * 2 µs, rounded up). A card answer starts ≥ 1172/fc after the reader's last pause (FDT), so no card
 * edge is ever gated.
 *
 * Burst segmentation. A burst is a maximal run of accepted START edges less than burst_gap apart
 * (default 384/fc = 3 bit periods; the longest silence inside a 14A PICC frame is 128/fc + one
 * subcarrier period: "1 0" = D E leaves two unmodulated halves). A burst closes (st->ready) when
 *  - a START arrives more than burst_gap after the burst's last edge (that word is NOT consumed; it
 *    opens the next burst after rf_env_edge_take), or
 *  - the caller reports, with rf_env_edge_now(), a time more than burst_gap after the last edge (a
 *    frame followed by steady carrier produces no further word at all: only time closes it), or
 *  - the burst fills the caller's edge buffer (st->full is set: the decode sees a cut burst).
 *
 * Ordering with the pause channel (RF_ENV_EDGE_WAIT_PAUSES). Gating a START at t needs every pause
 * up to t + gate_pre. With the flag set, rf_env_to_edges stops (word not consumed) at the first
 * START later than st->known - gate_pre, where st->known is raised by rf_env_edge_known() after the
 * caller has fed all pause starts up to that time. Without the flag the caller guarantees the order.
 *
 * As built (§15 "fatsniff"), deviations from the §8.2 prototype
 *   uint32_t rf_env_to_edges(env, n, c, edges, max, st)   "returns rising edges":
 *  - the signature is kept but the return value is the number of env WORDS consumed (it stops early
 *    at a closed burst or at the pause horizon); the burst's edge count is st->nedges;
 *  - the burst state and the pause list live in rf_env_edge_state_t (rf_env_edge_init / _pause /
 *    _known / _now / _take / _restart).
 */
#ifndef ENV_EDGES_H
#define ENV_EDGES_H

#include <stdbool.h>
#include <stdint.h>

/* Defaults in 1/fc (rf_env_edge_cfg_default). */
#define RF_ENV_GATE_PRE_NFC    27u    /* 2 µs before a pause start */
#define RF_ENV_GATE_POST_NFC   68u    /* 40.5/fc pause + 2 µs after it */
#define RF_ENV_BURST_GAP_NFC  384u    /* 3 bit periods of 128/fc */
#define RF_ENV_LEAD_NFC       128u    /* edges are rebased to (first edge - lead) */

#define RF_ENV_PAUSES          16u    /* pause starts remembered for gating (power of two) */

/* rf_env_edge_cfg_t.flags */
#define RF_ENV_EDGE_WAIT_PAUSES 1u

typedef struct {
    uint32_t count_cycles;    /* RF_RX_ENV_COUNT_CYCLES (4): a power of two */
    uint32_t off_start;       /* RF_RX_ENV_OFFSET_START (0) */
    uint32_t off_end;         /* RF_RX_ENV_OFFSET_END (9) */
    uint32_t gate_pre;        /* cycles */
    uint32_t gate_post;       /* cycles */
    uint32_t burst_gap;       /* cycles */
    uint32_t lead;            /* cycles */
    uint32_t flags;           /* RF_ENV_EDGE_* */
} rf_env_edge_cfg_t;

typedef struct {
    uint64_t t;               /* absolute cycles of the last consumed word's event */
    uint64_t base;            /* the open burst's time base (edges[] are relative to it) */
    uint64_t last;            /* absolute time of the burst's last edge */
    uint64_t known;           /* pause starts are known up to here (RF_ENV_EDGE_WAIT_PAUSES) */
    uint64_t pause[RF_ENV_PAUSES];  /* pause starts, ring, oldest at p_rd */
    uint32_t p_rd, p_wr;
    uint32_t nedges;          /* edges of the open burst in the caller's buffer */
    uint32_t count_shift;     /* log2(count_cycles) */
    uint32_t gated;           /* STARTs dropped by gating (statistics, saturating) */
    uint32_t kind_err;        /* words whose kind broke the START/END alternation */
    uint32_t pause_lost;      /* pause starts dropped because the list was full */
    uint8_t  expect_start;    /* the next word should be a START */
    uint8_t  open;            /* a burst is open (nedges > 0) */
    uint8_t  ready;           /* the open burst is closed: decode, then rf_env_edge_take */
    uint8_t  full;            /* the burst filled the edge buffer and was cut */
} rf_env_edge_state_t;

/* Defaults for clk_sys per 1/fc = cycles_per_fc (RF_SYS_PER_FC) and the given meter formula. */
void rf_env_edge_cfg_default(rf_env_edge_cfg_t *c, uint32_t cycles_per_fc, uint32_t count_cycles,
                             uint32_t off_start, uint32_t off_end);

/* Reset for a meter (re)start whose enable lies t0 cycles after the sniff start (0 for the first
 * start). Drops an open burst and the pause list. Returns false if c->count_cycles is not a power of
 * two (then rf_env_to_edges consumes nothing). */
bool rf_env_edge_init(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t t0);

/* After a meter restart / ring overrun (§8.2 "Overrun"): as rf_env_edge_init (time base t0) but keeps
 * the statistics. */
void rf_env_edge_restart(rf_env_edge_state_t *st, uint64_t t0);

/* Feed one reader pause start (absolute cycles, non-decreasing). Pauses that can no longer gate any
 * START (p + gate_post < the last consumed word's time) are forgotten first; if the list is still
 * full the oldest is dropped (pause_lost). */
void rf_env_edge_pause(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t p);

/* Free slots in the pause list. The pause list only holds pauses that still matter for STARTs not
 * yet consumed, so the caller interleaves the two channels by time. Recommended loop (WAIT_PAUSES):
 * feed at most rf_env_edge_pause_room() pause starts, call rf_env_edge_known() with the time up to
 * which pauses are complete (the last fed pause, or "now" when the pause FIFO is empty), call
 * rf_env_to_edges(); repeat. If the room is 0 and rf_env_to_edges consumed nothing (≥ 16 pauses
 * inside one gate window: noise, never legal 14A Miller, whose pauses are ≥ 128/fc apart), feed
 * anyway: rf_env_edge_pause drops the oldest (pause_lost). */
static inline uint32_t rf_env_edge_pause_room(const rf_env_edge_state_t *st)
{
    return RF_ENV_PAUSES - (st->p_wr - st->p_rd);
}

/* All pause starts up to absolute time t have been fed (RF_ENV_EDGE_WAIT_PAUSES horizon). */
static inline void rf_env_edge_known(rf_env_edge_state_t *st, uint64_t t)
{
    if (t > st->known) {
        st->known = t;
    }
}

/* Current time (absolute cycles): closes the open burst if now is more than burst_gap after its last
 * edge. Returns st->ready. */
bool rf_env_edge_now(rf_env_edge_state_t *st, const rf_env_edge_cfg_t *c, uint64_t now);

/* Consume env words env[0..n): appends the open burst's accepted START edges at edges[st->nedges..max)
 * (relative to st->base). Stops early when the burst closes (st->ready) or at the pause horizon.
 * Returns the words consumed. While st->ready is set it consumes nothing: call rf_env_edge_take. */
uint32_t rf_env_to_edges(const uint32_t *env, uint32_t n, const rf_env_edge_cfg_t *c, uint32_t *edges,
                         uint32_t max, rf_env_edge_state_t *st);

/* The caller has decoded edges[0..st->nedges): start a new burst. */
static inline void rf_env_edge_take(rf_env_edge_state_t *st)
{
    st->nedges = 0u;
    st->open = 0u;
    st->ready = 0u;
    st->full = 0u;
}

#endif /* ENV_EDGES_H */
