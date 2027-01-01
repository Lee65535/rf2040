// SPDX-License-Identifier: MIT
/* "Virtual air" for ISO/IEC 14443 Type A end-to-end host tests
 * (docs/m2a-design.md §11; tests/host/test_air14a.c). Test-only; not
 * firmware. Clean-room: written from ISO/IEC 14443-2/-3 (public) and the
 * module contracts in this repository.
 *
 * air14a_xfer() is an iso14a_pcd_xfer_fn (iso14a_pcd.h). Its ctx (air14a_t)
 * holds 1..AIR14A_MAX_TAGS tags, each an iso14a_picc_t (optionally with a
 * personality such as ntag21x), plus a physical-layer model of both
 * directions that runs the REAL pure firmware decoders:
 *
 * PCD -> tags, per tag (every tag is a separate device with its own clock,
 * pause-meter time base and comparator impairments):
 *   framed bits -> synth14a_tag_pauses (modified Miller via
 *   iso14a_miller_encode; pause jitter, reader/tag drift, split pauses)
 *   -> synth14a_tag_words (rf_rx_pause.pio words, continuous time base
 *   across frames) -> rf_tag_interval_ticks() accumulated into absolute
 *   ticks EXACTLY like the firmware tag engine (uint32, mod 2^32) -> frame
 *   segmentation at RF_TAG14A_EOF_SILENCE_NFC -> rf_tag14a_decode (default
 *   cfg) -> iso14a_picc_rx.
 *   Pause ENDS (m2a-design §2.2): every pause ends pause_nfc after its
 *   nominal (jitter-free) start on the reader clock; after each pause
 *   report the tag's rf_tag_rx_pause_end() probe is modelled as
 *     E = floor(end on the tag clock + lat) (+- end_jitter),
 *     lat uniform in [RF_TAG_PAUSE_END_LAT_MIN_CYC, _MAX_CYC] /
 *         RF_SYS_PER_TAG_TICK ticks
 *   (rf_tag_engine.h: a CPU latency in clk_sys; a tag tick is
 *   RF_SYS_PER_TAG_TICK = 5 | 2 clk_sys at ratio 25 | 10, rf_ratio.h, so
 *   the same latency is 2.5x longer in 1/fc at 135.6 MHz). A split pause (a high spike inside it, re-reported
 *   by the meter): the qualified probe (rf_tag_pe.h) rejects the spike, so
 *   its first report sees the final rise or nothing (LATE at the spike,
 *   BUSY, timeout), its re-report the final rise (or nothing if the first
 *   one saw it). A third outcome is kept as a robustness model: the first
 *   report delivers the spike's rise (E 4 ticks before the re-report), which
 *   the qualified probe cannot do but the tracker must survive: the
 *   re-report voids it (rf_tag_pw_pause). split_late moves the spike to the
 *   end of the pause so the stale E is plausible (stats.stale_plausible);
 *   end_fail_pm of the probes fail (half no measurement: CPU late /
 *   timeout, half an implausible end: the next pause). The results go
 *   through the firmware's own rf_tag_pw_* tracker (rf_tag_engine.h).
 *
 * Tag answer timing (m2a-design §2.2, §9) mirrors src/engine/tag_engine.c:
 *   a decode RF_NORESP (lone pause) is not a frame; > RF_TAG_MAX_PAUSES
 *   pauses -> RF_OVERFLOW to the PICC; "now" = T_last (last summed pause) +
 *   288/fc + RF_TAG_PUSH_LATENCY_TICKS + processing time (fixed_n answers:
 *   cfg.fixed_cyc clk_sys of CPU work from silence detection to the TX
 *   decision, default AIR14A_FIXED_N_CYC, converted to ticks with
 *   RF_SYS_PER_TAG_TICK -- the same work is 2.5x longer at ratio 10;
 *   personality answers: proc_nfc + rand(proc_rand_nfc) 1/fc, a wall-time
 *   model the caller derives per ratio; > 800 us -> late), then the engine's own
 *   rf_tag_pw_width() + rf_tag14a_answer_tick() (rf_tag_engine.h) pick
 *   T_tx and n (fixed_n:
 *   exactly fdt_n or late; else the smallest n whose enable instant is >=
 *   now + 4 us). The answer starts at T_tx on the tag's clock plus the
 *   TX-enable latency (counter read -> SM enable, AIR14A_TX_EN_LAT_*_CYC
 *   clk_sys, uniform; not compensated by the firmware): it is excluded
 *   from the FDT check below (which tests the COMPUTED instant) but counted
 *   in last.iso_err / st.iso_* against the ISO PICC tolerance 0..+0.4 us.
 *   RF_TAG_TX_LEAD_TICKS / RF_TAG_TB_OFFSET are assumed to be compensated
 *   exactly (hardware constants, confirmed at T3).
 *   Every answer is checked against the PCD's expectation: start = end of
 *   the PCD's last pause (start + cfg.pause_nfc) + n*128 + (last framed bit
 *   ? 84 : 20) /fc (ISO formula written out independently), n = tx->fdt_n
 *   for fixed_n answers, n >= tx->fdt_n (the engine's choice) otherwise,
 *   within the window of the width kind the tag used (d = drift over the
 *   tag-timed interval, J = pause_jitter, EJ = end_jitter, ticks of 1/5 fc;
 *   LAT_MIN/MAX = RF_TAG_PAUSE_END_LAT_MIN/MAX_CYC / RF_SYS_PER_TAG_TICK
 *   ticks, CAL = RF_TAG_PAUSE_END_CAL_TICKS, lo0 = min(0, LAT_MIN - 1 - CAL)):
 *     measured: [lo0 - EJ, LAT_MAX - CAL + EJ] / 5 +- d;
 *     borrowed: [lo0 - (2J + EJ), 3 + 2J + LAT_MAX - CAL + EJ + BORROW_MARGIN] / 5 +- d
 *               (start rounding -2..+1 ticks of both pauses);
 *     nominal:  RF_TAG14A_PAUSE_NFC - pause_nfc +- ((J + 2) / 5 + d)
 *               (early by pause_nfc - 32/fc when pause_nfc > 32: the
 *               documented last-resort fallback).
 *
 * Tags -> PCD:
 *   framed bits -> iso14a_manchester_halves -> per tag half-bit stream
 *   placed at the tag's answer time on the reader clock -> synth14a_words
 *   (one comparator rising edge per 16/fc in modulated halves; edge jitter,
 *   drops, chatter; tag drift) -> edges of all answering tags merged: an
 *   edge of another tag less than 8/fc after an accepted edge is absorbed
 *   (two overlapping 50 % load-on pulses give ONE rising edge: the OR of
 *   the modulated halves) -> uniform noise edges -> capture window of the
 *   firmware binding (src/proto/iso14a_reader.c, rf_engine.h: enable at
 *   32*floor(rx_delay/32) after TX end, rx_delay = FDT - tail - 128,
 *   length ceil(window/32)*32, window = 128 + rx_wait_nfc +
 *   (rx_max_bits + 4) * 128 capped to the 50 ms engine bound; edges
 *   outside are lost; 4096-word buffer)
 *   -> rf_rx_period.pio words -> rf_rx_edges + rf_rx14a_decode with the
 *   binding's cfg (count 2/4, RF_SYS_PER_FC cycles/fc, halfbit_min_edges 2,
 *   end_cycle). Edge jitter and phase are given in 1/fc and converted to
 *   clk_sys cycles at the build's ratio.
 *   -> framed bits + coll_bit back to the PCD.
 *
 * Transport status mapping (as iso14a_reader_xfer): TX + rx delay beyond
 * the 50 ms engine bound -> RF_PARAM (nothing sent); rx_max_bits == 0 ->
 * no capture, RF_OK with nbits 0; no word captured -> RF_NORESP; buffer
 * full -> RF_OVERFLOW; decoder
 * RF_PARAM (answer longer than rx->max_bits) -> RF_OVERFLOW; otherwise the
 * decoder status (RF_OK / RF_COLLISION / RF_NORESP / RF_FRAMEERR).
 *
 * Every transfer is also checked against ground truth (statistics in
 * air14a_stats_t, details of the last transfer in air14a_t.last):
 * the tags' decoded frames vs what the PCD sent, the PCD's decoded frame vs
 * the OR of the answers (bits, length, first collided bit), and the FDT.
 *
 * Time: the reader clock is the reference (double, 1/fc units). A tag with
 * drift_ppm runs (1 + ppm*1e-6) times faster: 1 reader 1/fc = 5*(1+ppm)
 * tag ticks (RF_TAG_TICKS_PER_FC, both ratios), and its half-bits last 64/(1+ppm) reader 1/fc. The PCD never
 * transmits before the capture window closed and every answer ended; the
 * next frame starts gap_min_nfc + rand(gap_rand_nfc) later. */
#ifndef AIR14A_H
#define AIR14A_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_ratio.h"
#include "rf_types.h"
#include "iso14a.h"
#include "iso14a_pcd.h"
#include "iso14a_picc.h"
#include "tag_rx_decode.h"
#include "rf_tag_engine.h"

#define AIR14A_MAX_TAGS        8u
#define AIR14A_IDLE_RESET_NFC  (RF_TAG_IDLE_RESET_MS * 13560u)   /* ms -> 1/fc */
/* Tag engine constants come from rf_tag_engine.h (RF_TAG_TX_LEAD_TICKS,
 * RF_TAG_PUSH_LATENCY_TICKS, RF_TAG_NOW_VALID_US); only the unit changes: */
#define AIR14A_NOW_VALID_NFC   ((uint32_t)(RF_TAG_NOW_VALID_US * 13560u / 1000u)) /* us -> 1/fc */
/* Copies of firmware constants that live in SDK-dependent files: */
#define AIR14A_RX_COUNT_CYCLES 2u     /* RF_RX_PERIOD_COUNT_CYCLES (rf_rx_period.pio) */
#define AIR14A_RX_COUNT_OFFSET 4u     /* RF_RX_PERIOD_COUNT_OFFSET */
#define AIR14A_CYCLES_PER_FC   ((uint32_t)RF_SYS_PER_FC)  /* clk_sys per 1/fc (rf_ratio.h) */
#define AIR14A_SYS_PER_TICK    RF_SYS_PER_TAG_TICK        /* clk_sys per tag tick (5 | 2) */
/* Pause-end probe latency in tag ticks (clk_sys / RF_SYS_PER_TAG_TICK, NOT
 * / RF_TAG_TICKS_PER_FC: equal only at ratio 25). */
#define AIR14A_END_LAT_MIN_TICKS ((double)RF_TAG_PAUSE_END_LAT_MIN_CYC / (double)AIR14A_SYS_PER_TICK)
#define AIR14A_END_LAT_MAX_TICKS ((double)RF_TAG_PAUSE_END_LAT_MAX_CYC / (double)AIR14A_SYS_PER_TICK)
/* Fixed-n answers (ATQA, anticollision, SAK): CPU work from silence
 * detection to the TX decision, clk_sys. Default = the clock-ratio design
 * target (docs/clk-ratio-design.md §3: streaming decode + precomputed
 * answers, silence -> TX <= ~1k clk at both ratios; the real ELF is checked
 * by tools/m0sim/check_budget.py, not here). air14a_cfg_t.fixed_cyc
 * overrides it, e.g. with the batch-decode cost (SELECT ~15.1k clk, late
 * at ratio 10). */
#define AIR14A_FIXED_N_CYC     1000u
/* TX-enable latency after the scheduled instant (counter read -> PIO SM
 * enable ~12 clk_sys + tight-poll phase 0..8 clk_sys; estimate from the M0+
 * cycle model of the real ELF, T3): uniform per answer. */
#define AIR14A_TX_EN_LAT_MIN_CYC 12u
#define AIR14A_TX_EN_LAT_MAX_CYC 20u
/* ISO/IEC 14443-3 PICC FDT tolerance 0..+0.4 us, 1/fc */
#define AIR14A_ISO_FDT_TOL_NFC (0.4e-6 * 13.56e6)
#define AIR14A_RX_MAX_WORDS    4096u  /* reader RX buffer of the binding (m2a-design §7) */
#define AIR14A_COMBINE_NFC     8u     /* edges of different tags closer than this merge */

typedef struct {
    /* PCD -> PICC (each tag's comparator, independent draws per tag) */
    uint32_t pause_jitter;    /* +-ticks on every pause start (5 ticks = 1/fc) */
    uint32_t split_pm;        /* per-mille split (double-reported) pauses */
    uint32_t split_late;      /* ticks added to every split gap (synth14a_tag.h;
                                 0: re-report 20..60 ticks after the first) */
    /* PICC -> PCD (reader comparator) */
    double   edge_jitter_nfc; /* +-1/fc per subcarrier edge (converted to
                                 clk_sys cycles: x RF_SYS_PER_FC, rounded) */
    uint32_t drop_pm;         /* per-mille lost subcarrier edges */
    uint32_t noise_per_kbit;  /* spurious edges per 1000 bit periods of capture */
    uint32_t chatter;         /* extra carrier-rate edges after each subcarrier edge */
    double   edge_phase_nfc;  /* edge position in the subcarrier period, 1/fc
                                 0..16 (exclusive); < 0 = random per transfer */
    /* timing */
    uint32_t gap_min_nfc;     /* PCD frame start after the previous activity;
                                 0 -> 1172 (ISO minimum PICC->PCD frame delay) */
    uint32_t gap_rand_nfc;    /* + uniform 0..gap_rand_nfc */
    uint32_t proc_rand_nfc;   /* personality (non-fixed_n) answers: processing
                                 time + uniform 0..proc_rand_nfc 1/fc */
    double   pause_nfc;       /* PCD pause width t1, 1/fc; 0 -> 32 (nominal).
                                 ISO/IEC 14443-2 allows 28..40.5/fc. Pause
                                 STARTS stay on the 32/fc Miller grid (what
                                 the tag's meter timestamps); the pause END
                                 (ISO FDT reference) is start + pause_nfc,
                                 which the tags measure. The reader-side
                                 capture window is unaffected (binding
                                 computes it from its own 32/fc encoding). */
    uint32_t end_jitter;      /* +-ticks on every measured pause end */
    uint32_t end_fail_pm;     /* per-mille of pause-end probes that fail */
    uint32_t fixed_cyc;       /* fixed_n answer CPU cost, clk_sys; 0 -> AIR14A_FIXED_N_CYC */
    uint32_t seed;            /* 0 is remapped */
} air14a_cfg_t;

typedef struct {
    iso14a_picc_t picc;       /* initialised by air14a_add_tag */
    int32_t  drift_ppm;       /* tag clock vs reader clock */
    uint32_t proc_nfc;        /* processing time of a personality (non-fixed_n)
                                 answer after silence detection, 1/fc */
    double   skew_nfc;        /* the tag answers this much later than it computed
                                 (1/fc, >= 0): models the PICC FDT accuracy (ISO/IEC
                                 14443-3 allows 0 .. +0.4 us ~ 5.4/fc); excluded from
                                 the FDT check, which tests the computed time */
    bool     present;         /* false: out of the field (hears/answers nothing) */
    /* --- model state --- */
    double   t_en;            /* reader time of the tag's pause-SM enable */
    uint32_t tb_origin;       /* tag tick value at t_en (exercises the 2^32 wrap) */
    uint32_t q;               /* synthesiser: last quantised pause tick */
    uint32_t tb;              /* tag engine: sum of rf_tag_interval_ticks() */
    double   last_frame;      /* reader time of the last frame heard (idle reset) */
    /* --- per-tag statistics --- */
    uint32_t frames;          /* frames decoded (any status) */
    uint32_t rx_errors;       /* decode status != RF_OK */
    uint32_t answered;
    uint32_t late;            /* answers not sent (rf_tag14a_answer_tick false,
                                 processing > 800 us) */
} air14a_tag_t;

typedef struct {
    uint32_t xfers;
    uint32_t tag_frames;      /* sum over tags of frames heard */
    uint32_t tag_rx_err;      /* tag decode != RF_OK although the PCD sent a valid frame */
    uint32_t tag_rx_mismatch; /* tag decode RF_OK but bits differ from the PCD's (silent corruption) */
    uint32_t tag_segments;    /* frames split by >= 288/fc gaps (should stay 0) */
    uint32_t model_errors;    /* engine time base != synthesiser time (self-check) */
    uint32_t answers;         /* tag answers sent */
    uint32_t n_extra[4];      /* answers at n = fdt_n + 0, 1, 2, >= 3 */
    uint32_t n_max;           /* largest FDT n chosen by a tag */
    uint32_t late;
    uint32_t pw_borrowed;     /* answers timed from a borrowed pause width */
    uint32_t pw_nominal;      /* answers timed from RF_TAG14A_PAUSE_NFC */
    uint32_t stale_ends;      /* split pauses whose first report delivered an
                                 end before the re-report (modelled probe
                                 fault, must be voided by the tracker) ... */
    uint32_t stale_plausible; /* ... of which inside the plausibility window */
    uint32_t fdt_violations;  /* answer start outside the tolerance */
    double   fdt_max_err;     /* max |start - expected| over all answers, 1/fc */
    double   iso_err_min;     /* min / max over MEASURED-width answers of the */
    double   iso_err_max;     /* real start error (FDT error + TX-enable latency,
                                 skew excluded), 1/fc; valid when iso_n > 0 */
    uint32_t iso_n;
    uint32_t iso_violations;  /* ... outside the ISO 0..+0.4 us PICC tolerance */
    double   slot_max_spread; /* max start difference of answers in one slot, 1/fc */
    uint32_t rx_expected;     /* transfers with a complete answer in the window */
    uint32_t rx_fail;         /* ... where the PCD got no frame */
    uint32_t rx_mismatch;     /* ... where nbits, coll_bit or a bit before/at the
                                 first collision was wrong */
    uint32_t rx_false;        /* frame decoded although nothing was sent */
    uint32_t overflow;
    uint32_t unheard;         /* answers outside the capture (rx_max_bits 0 or window) */
} air14a_stats_t;

/* Details of the last transfer (diagnostics). */
typedef struct {
    rf_status_t status;                     /* returned to the PCD */
    rf_status_t dec_status;                 /* rf_rx14a_decode */
    rf_status_t tag_status[AIR14A_MAX_TAGS];/* rf_tag14a_decode (RF_NORESP: absent) */
    uint32_t    tag_resp_bits[AIR14A_MAX_TAGS];
    uint32_t    tag_n[AIR14A_MAX_TAGS];     /* FDT n chosen (0 = no answer) */
    double      fdt_err[AIR14A_MAX_TAGS];   /* start - expected (end of the PCD's
                                               last pause + FDT), 1/fc (skew
                                               excluded) */
    uint32_t    pw_kind[AIR14A_MAX_TAGS];   /* RF_TAG_PW_* the answer used */
    double      pause_ts_err[AIR14A_MAX_TAGS]; /* the tag's timestamp of the last
                                               pause (decoder's last_pause_tick, on
                                               the reader clock) - its nominal start,
                                               1/fc: jitter, rf_rx_pause word
                                               quantisation, tick rounding. Only
                                               a nominal-width answer inherits it:
                                               fdt_err = pause_ts_err +
                                               RF_TAG14A_PAUSE_NFC - pause_nfc
                                               (drift 0). */
    double      iso_err[AIR14A_MAX_TAGS];   /* fdt_err + TX-enable latency, 1/fc */
    uint32_t    nwords;
    uint32_t    truth_nbits;                /* 0 = no complete answer expected */
    int32_t     truth_coll;
    uint32_t    rx_nbits;
    int32_t     rx_coll;
} air14a_last_t;

typedef struct {
    air14a_cfg_t   cfg;
    air14a_tag_t   tags[AIR14A_MAX_TAGS];
    uint32_t       ntags;
    double         now;       /* reader time when the PCD may transmit again */
    uint32_t       rng;
    uint32_t       rng_end;   /* pause-end probes (own stream: the other
                                 random streams do not depend on it) */
    uint32_t       rng_en;    /* TX-enable latencies (own stream, likewise) */
    air14a_stats_t st;
    air14a_last_t  last;
} air14a_t;

/* Empty field, time 0. */
void air14a_init(air14a_t *a, const air14a_cfg_t *cfg);

/* Add a tag (iso14a_picc_init(cfg) + model state). tb_origin = the tag's
 * time base value now (any uint32, e.g. near 2^32 to cross the wrap).
 * Returns NULL when full or iso14a_picc_init rejects cfg. */
air14a_tag_t *air14a_add_tag(air14a_t *a, const iso14a_picc_cfg_t *cfg, int32_t drift_ppm,
                             uint32_t tb_origin);

/* iso14a_pcd_xfer_fn: ctx = air14a_t *. */
rf_status_t air14a_xfer(void *ctx, const iso14a_pcd_tx_t *tx, iso14a_pcd_rx_t *rx);

/* Field off/on: every PICC iso14a_picc_reset (personality on_deselect). */
void air14a_field_reset(air14a_t *a);

/* Let nfc of reader time pass with the field on (tag engines reset their
 * PICC after AIR14A_IDLE_RESET_NFC without a frame). */
void air14a_idle(air14a_t *a, uint32_t nfc);

#endif /* AIR14A_H */
