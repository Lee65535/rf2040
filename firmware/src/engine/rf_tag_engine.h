// SPDX-License-Identifier: MIT
/* Tag engine: listen -> decode -> PICC -> timed answer loop
 * (docs/m2a-design.md §2, §9; FR-14A-2, BEH-EMU-2, FR-ARCH-2, NFR-4).
 *
 * The prototypes carry no SDK attribute (the definitions in tag_engine.c
 * are __time_critical_func), so this header also builds on the host: the
 * answer-timing rule below is a pure static-inline function.
 *
 * Time unit: pause-meter ticks (clk_sys / RF_SYS_PER_TAG_TICK = 67.8 MHz,
 * RF_TAG_TICKS_PER_FC = 5 per 1/fc at both clock ratios, rf_ratio.h),
 * absolute ticks T are uint32 modulo 2^32 (src/hal/rf_tag.h). Constants
 * that stand for CPU work are written in clk_sys cycles (*_CYC) and
 * converted with RF_SYS_PER_TAG_TICK / RF_SYS_PER_FC: the same work costs
 * 2.5x more ticks at 135.6 MHz (docs/clk-ratio-design.md). */
#ifndef RF_TAG_ENGINE_H
#define RF_TAG_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_types.h"
#include "rf_ratio.h"
#include "iso14a.h"
#include "iso14a_picc.h"
#include "tag_rx_decode.h"

#if defined(__GNUC__)
#define RF_TAG_ALWAYS_INLINE static inline __attribute__((always_inline))
#else
#define RF_TAG_ALWAYS_INLINE static inline
#endif

/* Nominal PCD pause width (BEH-14A-1), the LAST-RESORT FDT reference: the
 * pause meter timestamps pause STARTS, the ISO/IEC 14443-3 FDT is counted
 * from the pause END, so the engine measures every pause end (pause-end
 * measurement below) and adds this constant only when no pause of the
 * frame has a plausible measurement (rf_tag_stats_t.width_nominal). For a
 * PCD with t1 > 32/fc that answer is early by t1 - 32/fc (ISO allows t1 =
 * 28..40.5/fc). */
#ifndef RF_TAG14A_PAUSE_NFC
#define RF_TAG14A_PAUSE_NFC 32u
#endif

/* PICC reset (and time-base resync: session restart) after this long
 * without a frame; no field detect yet (provisional). */
#ifndef RF_TAG_IDLE_RESET_MS
#define RF_TAG_IDLE_RESET_MS 300u
#endif

/* Pauses accepted per frame (a 66-byte frame has < 600 pauses); a frame
 * with more is dropped (rx_errors). The frame is decoded while it arrives
 * (rf_tag14a_dec_step per pause), so no timestamp array is kept. */
#define RF_TAG_MAX_PAUSES 1024u

/* Hard cap on one frame's collection (a 66-byte PCD frame lasts ~5.7 ms):
 * a pause stream that never falls silent for 288/fc is dropped. */
#define RF_TAG_MAX_FRAME_US 8000u

/* A non-fixed_n answer starts no earlier than now + this (m2a-design §9):
 * covers the FIFO preload and the late check in rf_tag_tx_at(). CPU work,
 * so sized in clk_sys (4 us at 339 MHz; ~130 clk measured, generous) and
 * converted: 272 ticks (4 us) at 25x, 678 ticks (10 us) at 10x. */
#define RF_TAG_TX_MIN_AHEAD_CYC   1356u
#define RF_TAG_TX_MIN_AHEAD_TICKS RF_TICKS_CEIL_OF_CYC(RF_TAG_TX_MIN_AHEAD_CYC)

/* rf_tag_tx_at() compares 16-bit counter values: an answer must be
 * scheduled less than this far ahead (with margin). */
#define RF_TAG_TX_MAX_AHEAD_TICKS 30000u

/* Self-reception guard after an answer: pauses up to T_tx_end + 128/fc are
 * ignored (m2a-design §2.2). */
#define RF_TAG_TX_GUARD_TICKS (128u * RF_TAG_TICKS_PER_FC)

/* ---- hardware timing constants (kept here, SDK-free, so host tests such
 * as tests/host/air14a.c use the firmware values instead of copies) ---- */

/* TX SM enable -> first subcarrier symbol of the answer, in ticks:
 * RF_TX_MANCHESTER_LEAD_CYCLES (3 SM cycles at ÷RF_SYS_PER_FC = 3/fc) * 5
 * ticks/fc, at both ratios. The enable-write -> first SM tick latency
 * (< 1/fc) is not modelled (see RF_TAG_TX_EN_LAT_MAX_CYC).
 * src/hal/tag.c checks it against the generated PIO header; used by
 * rf_tag_tx_at() (src/hal/rf_tag.h) and passed to rf_tag14a_answer_tick(). */
#define RF_TAG_TX_LEAD_TICKS 15u

/* A pause word is pushed ~18 ticks after its (qualified) falling edge
 * (rf_rx_pause.pio: tick 17/18 + 0..1 detection lag), so "no pause for
 * RF_TAG14A_EOF_SILENCE_NFC after T_last" can only be concluded this much
 * later (tag_engine.c frame end). */
#define RF_TAG_PUSH_LATENCY_TICKS 24u

/* The engine's 16-bit "now" is derived from T_last; it is valid for 65535
 * ticks (0.96 ms, both ratios) after T_last. Decode + PICC (incl. a flash
 * personality) must finish within this many us after silence detection,
 * else the frame is dropped (late). Worst measured work (M0+ cycle
 * simulation of the real ELF, MF1 WRITE data -> ACK, 39.1k clk): 115 us
 * at 25x, 288 us at 10x. */
#define RF_TAG_NOW_VALID_US 800u

/* ---- pause-end measurement (m2a-design §2.2) ----
 * The engine pops each pause word ~RF_TAG_PUSH_LATENCY_TICKS after the
 * pause's fall, i.e. while the pause (>= 28/fc = 140 ticks) is still in
 * progress, and calls rf_tag_rx_pause_end() (src/hal/rf_tag.h): wait for
 * the tag-RX pin's qualified rise (below), reading the counter right after
 * its first high sample -> absolute end tick E. Start deadline: the probe's
 * first pin sample must come within ~(140 - 24) ticks of the push, i.e.
 * ~116 * RF_SYS_PER_TAG_TICK clk_sys (580 at 25x, 232 at 10x) after it,
 * else it finds the pin high (LATE: borrowed width). The FDT reference of
 * an answer is E of the frame's LAST pause
 * (the final rise of a split pause, see rf_tag_pw_*), so
 *     T_tx(n) = last_pause_tick + width + iso14a_fdt_nfc(n, last_bit) * 5
 * with width = E - last_pause_tick - RF_TAG_PAUSE_END_CAL_TICKS. The PIO's
 * own start-detection lag (0..2 ticks, 2-tick `jmp pin` sampling) cancels:
 * last_pause_tick + width = E - CAL whatever the start tick was.
 *
 * The probe accepts a rise only after the pin stayed high (no fall, edge
 * latch) for RF_TAG_PAUSE_END_QUAL_TICKS (src/hal/rf_tag_pe.h), but E is
 * the counter read right after the rise's FIRST high sample.
 *
 * Latency of E behind the true rise at the pin, derived from the probe's
 * phase A + c0 read, which src/hal/tag.c writes as fixed-order inline asm
 * (RF_TAG_PE_POLL_A; in C, GCC built an 8-cycle loop and put 5 register
 * moves before the counter load: 14..21 clk_sys, measured): a 6-cycle
 * pin-only poll `subs k` / `beq` (not taken) / `ldr gpio_in` (IOPORT, 1) /
 * `lsls t, sh` (sh = 31 - tag_rx preloaded in a low register: the pin is a
 * run-time board parameter, docs/board-design.md §3; 1 cycle like the
 * former immediate shift) / `bpl` (taken, 2); its exit is the not-taken `bpl`
 * and the PWM CTR `ldr` over APB (2 + 2 wait states, the counter sampled
 * 2..4 cycles into it). SIO input synchroniser 2 clk_sys + poll phase 0..5
 * + exit (after the sampling `ldr`: 1 + 1 + 2..4 = 4..6) = [6, 13] clk_sys
 * = [LAT_MIN, LAT_MAX], i.e. [6, 13] / RF_SYS_PER_TAG_TICK ticks: 1.2..2.6
 * ticks (0.24..0.52/fc) at 25x, 3..6.5 ticks (0.6..1.3/fc) at 10x; the
 * counter is truncated (floor) to the tick, so
 *     E - rise in (LAT_MIN / D - 1, LAT_MAX / D] ticks (D = RF_SYS_PER_TAG_TICK)
 * = (0.2, 2.6] at 25x, (2, 6.5] at 10x: never early -- for a rise that lands
 * during steady phase-A polling, i.e. preceded by a LOW phase-A sample of
 * the same round. tools/m0sim/check_budget.py measures rise -> counter read
 * on the built tag ELFs (at the end of the load: 8..13 clk_sys at both
 * ratios) and fails outside [LAT_MIN, LAT_MAX], so the constants cannot
 * drift from the code again. Only such ends are MEASURED. Two paths measure later
 * (never earlier) and are FLAGGED by the probe (RF_TAG_PE_OK_LATE,
 * src/hal/rf_tag_pe.h) instead: a rise just after a round's ARM sample,
 * first seen by phase A's first poll ~17 clk_sys + one APB wait later
 * (E - rise up to ~23 clk_sys: 0.9/fc at 25x, 2.3/fc at 10x); and a round
 * whose ARM already finds the pin high (after a rejected spike) and takes
 * c0 at once: dip-notice ~50 clk_sys plus the base latency, up to 59 / 65
 * clk_sys (2.4/fc at 25x, 6.5/fc at 10x: beyond the +5.42/fc ISO PICC
 * tolerance on its own) by the host sweep (fwtest_tag_engine.c scenario
 * 22). A flagged end is not a measurement: the width tracker falls back
 * to the BORROWED width of an earlier pause (<= ~0.6/fc + that pause's
 * steady latency, never early) and uses the flagged end only when the
 * frame has no such width (RF_TAG_PW_FLAGGED: never early, <= LAT_WORST
 * late; NOMINAL instead could be early by up to (t1 - 32)/fc for a PCD
 * with t1 > 32/fc). rf_tag_rx_pause_end() returns true only for an
 * unflagged end; the engine recognises a flagged one by *end16 having
 * been written although it returned false (tag_engine.c pause_seen(); the
 * HAL should report the probe result itself: see rf_tag.h). The host models
 * use these bounds for steady polling (cycles; *_TICKS: conservative tick
 * bounds, min floored, max rounded up): */
#define RF_TAG_PAUSE_END_LAT_MIN_CYC  6u   /* clk_sys (tag.c asm; silicon wait states: T3) */
#define RF_TAG_PAUSE_END_LAT_MAX_CYC 13u   /* clk_sys (tag.c asm; checked by tools/m0sim) */
#define RF_TAG_PAUSE_END_LAT_MIN_TICKS (RF_TAG_PAUSE_END_LAT_MIN_CYC / RF_SYS_PER_TAG_TICK)   /* 1 | 3 */
#define RF_TAG_PAUSE_END_LAT_MAX_TICKS RF_TICKS_CEIL_OF_CYC(RF_TAG_PAUSE_END_LAT_MAX_CYC)     /* 3 | 7 */
_Static_assert(RF_TAG_PAUSE_END_LAT_MIN_CYC >= RF_SYS_PER_TAG_TICK,
               "the measured end must trail the rise by >= 1 tick (CAL derivation)");

/* TX enable latency, NOT compensated (rf_tag_tx_at(), src/hal/tag.c): the
 * tight counter poll (one iteration ~5-6 clk_sys) plus counter read ->
 * PIO CTRL store (~12 clk_sys), i.e. the SM starts up to this many clk_sys
 * after the ideal instant. PROVISIONAL estimate (M0+ cycle simulation:
 * 12 clk_sys counter -> enable), T3. Budget check below. */
#define RF_TAG_TX_EN_LAT_MAX_CYC 20u

/* Rise qualification of the pause-end probe (src/hal/rf_tag_pe.h): a
 * candidate end is accepted only if every pin sample stays high until the
 * time-base counter has advanced this many ticks past it (> QUAL - 1 ticks
 * of real time: the counter is truncated). Two requirements:
 *  - >= 16 ticks, the counterpart of rf_rx_pause.pio's low-glitch rule (a
 *    low must last >= 16 ticks to be a pause, RF_RX_PAUSE_QUAL_TICKS): a
 *    high spike followed by a resumed low the meter ignores (<= 14 ticks)
 *    or does not see (narrower than its 2-tick sampling) never ends a
 *    pause;
 *  - >= RF_TAG_PAUSE_W_MAX_TICKS - RF_TAG_PAUSE_W_MIN_MEAS_TICKS +
 *    RF_TAG_PAUSE_END_LAT_MAX_TICKS + 2 - 1 (latency of a measured end,
 *    3 ticks at 25x / 7 at 10x, + start lag 2 - 1 truncation; W_MIN_MEAS =
 *    W_MIN + that latency, so this is 141 ticks at both ratios, asserted
 *    below and in tag.c; flagged ends are never measured): then NO rise
 *    inside a pause whose final rise is within W_MAX of its fall can yield
 *    a plausible width unless it IS the final rise. An accepted non-final
 *    rise R is followed by > QUAL - 1 ticks of high and later by more low
 *    (the final rise), so the pause would exceed W_MAX unless E_R - start <
 *    W_MIN_MEAS, which rf_tag_pw_width() rejects. A plateau of carrier inside a
 *    pause (however long, re-reported or not) therefore never makes an
 *    answer early; it can only cost a fallback.
 * 150 ticks = 30/fc. A legal pause end is followed by >= 87/fc of carrier
 * (pauses start >= 128/fc apart, t1 <= 40.5/fc), so a real end is never
 * rejected; a dip inside the window only moves the end LATER (to the last
 * rise followed by 30/fc of carrier). The spin per pause now ends ~30/fc
 * after its rise (<= ~79/fc after its fall), before the next pause's word
 * (>= 128/fc + push latency after the fall). tag.c static-asserts both
 * requirements. */
#ifndef RF_TAG_PAUSE_END_QUAL_TICKS
#define RF_TAG_PAUSE_END_QUAL_TICKS 150u
#endif

/* Bound of the probe (NFR-4): pin polls of phase A plus qualification polls
 * of phase B together (src/hal/rf_tag_pe.h). A CPU-time bound calibrated at
 * 339 MHz, scaled to keep its wall-clock meaning: 512 at 25x, 205 at 10x.
 * A poll is >= 6 clk_sys on any code generation (load, test, branch,
 * decrement, taken branch), so a legal pause plus its qualification (probe
 * start ~4/fc after the fall -> final rise <= W_MAX = 48/fc -> + 30/fc =
 * 78/fc) is never cut short (SPIN_MAX * 6 clk_sys = 123/fc at both
 * ratios). Cost: a stuck-low pin SPIN_MAX * 7 clk_sys = 10.6 us; the worst
 * case, every poll a phase-B poll (rises followed by dips until the
 * bound), ~SPIN_MAX * 14 clk_sys (3 latch polls of ~12 + 1 counter poll of
 * ~20 per 4, APB reads) = 21 us (both ratios). */
#define RF_TAG_PAUSE_END_SPIN_MAX RF_SCALE_FROM_25(512u)

/* Wall-clock bound of the probe in time-base ticks, checked at every
 * rejected candidate (a spike round): rounds of comparator chatter cost
 * more than one decrement's worth of time each and, synchronised with the
 * loop, could otherwise keep the probe spinning (NFR-4). A legal pause
 * end is accepted at most W_MAX + QUAL after the fall (+ latency); the
 * probe starts after the fall, so W_MAX + QUAL + 16/fc of margin never
 * cuts a legal pause short. It is checked only at rejected rounds; ARM
 * re-tries and phase-A polls are bounded by SPIN_MAX alone (highs narrower
 * than one poll never form a round). Hard worst case = SPIN_MAX x the
 * costliest decrement (an ARM re-try, ~29 clk_sys in the host cost model)
 * ~ 14.9k clk_sys at 25x / 5.9k at 10x ~ 44 us (estimate, T3; < 8 x 128/fc
 * = 75 us, so the 8-deep pause FIFO survives it); typical chatter ends at
 * ~7..12 us. */
#define RF_TAG_PAUSE_END_TMAX_TICKS \
    (RF_TAG_PAUSE_W_MAX_TICKS + RF_TAG_PAUSE_END_QUAL_TICKS + 16u * RF_TAG_TICKS_PER_FC)

/* Calibration, ticks SUBTRACTED from a measured end (signed). PROVISIONAL,
 * T3. Derived per ratio as the largest value that keeps every measured end
 * at or after the rise: E - rise > LAT_MIN / D - 1 ticks, so CAL =
 * (LAT_MIN_CYC - D) / D = 0 at 25x (E - rise > 0.2 ticks only: 1 tick
 * could answer up to 0.8 ticks early, never allowed; 0 costs <= 0.56/fc)
 * and 2 at 10x (E - rise > 2 ticks: the answer lands (0, 5] ticks =
 * (0, 1.0]/fc after the true FDT instead of up to 1.4/fc). Flagged ends
 * (re-ARM paths) are never measured. NOT included (unknowable on the host, T3 item): the
 * tag-RX comparator's own rise vs fall delay (envelope detector RC +
 * threshold), i.e. how long after the field's real pause end the pin goes
 * high. Measure field (antenna probe) vs the tag-RX pin (rf_board.tag_rx) on a scope at T3 and
 * add that delay here (it makes the tag late; a large one eats the
 * tolerance). */
#ifndef RF_TAG_PAUSE_END_CAL_TICKS
#define RF_TAG_PAUSE_END_CAL_TICKS \
    ((int32_t)((RF_TAG_PAUSE_END_LAT_MIN_CYC - RF_SYS_PER_TAG_TICK) / RF_SYS_PER_TAG_TICK))
#endif

/* Plausible measured width (end - start of a merged pause): ISO t1
 * 28..40.5/fc plus slack for the comparator edges and the latencies above.
 * A measurement outside it (CPU so late that the pin showed the NEXT
 * pause, a rise inside the pause the PIO did not report, noise) is
 * rejected. W_MIN bounds the PIN's pause (< 20/fc is no PCD pause): a
 * measured width carries up to RF_TAG_PAUSE_END_LAT_MAX_TICKS of CPU
 * latency (0.6/fc at 25x, 1.4/fc at 10x), so it is compared with
 * W_MIN_MEAS = W_MIN + that latency -- with W_MIN alone an 18..20/fc pin
 * pause (a comparator showing the field's ~30/fc pause short) was trusted
 * at 10x only, its answer ~10/fc early. W_MAX bounds the measured value
 * itself (more latency only rejects more). */
#define RF_TAG_PAUSE_W_MIN_TICKS (20u * RF_TAG_TICKS_PER_FC)
#define RF_TAG_PAUSE_W_MAX_TICKS (48u * RF_TAG_TICKS_PER_FC)
#define RF_TAG_PAUSE_W_MIN_MEAS_TICKS \
    (RF_TAG_PAUSE_W_MIN_TICKS + RF_TAG_PAUSE_END_LAT_MAX_TICKS)   /* 103 | 107 */

_Static_assert(RF_TAG_PAUSE_END_QUAL_TICKS >= RF_TAG_PAUSE_W_MAX_TICKS - RF_TAG_PAUSE_W_MIN_MEAS_TICKS +
                                              RF_TAG_PAUSE_END_LAT_MAX_TICKS + 1u,
               "QUAL: no non-final rise of a plausible pause may give a plausible width");
/* FDT budget of a MEASURED answer (ISO/IEC 14443-3 PICC tolerance +0.4 us =
 * +5.42/fc, never early): pause-end latency left after CAL + the TX enable
 * latency must stay within 4/fc: 33 clk = 1.3/fc at 25x, 29 clk = 2.9/fc at
 * 10x (flagged ends, up to ~65 clk_sys, are never measured). The rest of
 * the ISO window is for the tag-RX comparator's rise delay (T3) and the TX
 * SM's unmodelled start phase (CLKDIV_RESTART, <= 1/fc). Measured fixed-n
 * error (tools/m0sim/check_budget.py: pause-end latency + TX enable + the
 * counter's sub-tick phase, docs/clk-ratio-design.md §6): <= +1.44/fc at
 * 25x, <= +3.10/fc at 10x, leaving ~4.0/fc and ~2.3/fc (~1.3/fc with a
 * 1/fc start phase) of the ISO window for the comparator. */
_Static_assert(RF_TAG_PAUSE_END_LAT_MAX_CYC - (uint32_t)RF_TAG_PAUSE_END_CAL_TICKS * RF_SYS_PER_TAG_TICK +
                   RF_TAG_TX_EN_LAT_MAX_CYC <= 4u * (uint32_t)RF_SYS_PER_FC,
               "measured-answer FDT lateness budget");

/* Added to a width BORROWED from an earlier pause of the frame (PCD pause
 * widths are consistent within a frame): that width carries the earlier
 * pause's start-detection lag instead of the last one's, which differ by
 * up to 2 ticks (2-tick PIO sampling), plus 1 tick for rounding. Keeps the
 * fallback never early at a cost of <= 0.6/fc. */
#define RF_TAG_PAUSE_BORROW_MARGIN_TICKS 3u

/* rf_tag_pw_width() kinds */
#define RF_TAG_PW_MEASURED 0u
#define RF_TAG_PW_BORROWED 1u
#define RF_TAG_PW_NOMINAL  2u
#define RF_TAG_PW_FLAGGED  3u   /* the last pause's FLAGGED end (no borrowable width) */

/* Per-frame pause-width tracker (pure, shared by the engine and the host
 * models). A "pause" is a MERGED pause: reports closer than merge_ticks to
 * the current pause's start are split re-reports of it (a high spike inside
 * the pause, rf_rx_pause.pio header), exactly rf_tag14a_decode()'s merge
 * rule, so the tracker's last pause start equals the decoder's
 * last_pause_tick. Its width is measured from the FIRST report's start to
 * an end measured AFTER its latest report: a re-report voids every earlier
 * end (rf_tag_pw_pause), so an end seen at a spike can never make the pause
 * MEASURED; if no probe sees the final rise, the pause has no width
 * (borrowed / nominal fallback, counted). */
typedef struct {
    uint32_t start;    /* start tick of the current (merged) pause */
    uint32_t end;      /* latest valid end measured for it (if end_ok) */
    uint32_t last_w;   /* plausible width of the most recent EARLIER pause
                          of the frame, ticks; 0 = none */
    uint32_t end_f;    /* latest FLAGGED end of the current pause (if end_f_ok):
                          late by an unknown amount, never early; last resort */
    bool     open;     /* a pause has been reported */
    bool     end_ok;
    bool     end_f_ok;
} rf_tag_pw_t;

RF_TAG_ALWAYS_INLINE bool rf_tag_pw_plausible(uint32_t w)
{
    return w >= RF_TAG_PAUSE_W_MIN_MEAS_TICKS && w <= RF_TAG_PAUSE_W_MAX_TICKS;
}

/* Start of a frame. */
RF_TAG_ALWAYS_INLINE void rf_tag_pw_reset(rf_tag_pw_t *p)
{
    p->start = 0u;
    p->end = 0u;
    p->last_w = 0u;
    p->end_f = 0u;
    p->open = false;
    p->end_ok = false;
    p->end_f_ok = false;
}

/* A pause report at tick t (call in report order). A split re-report
 * (merged) means the pin was low again at t, so an end measured so far is
 * invalid unless it lies AFTER t: an end at or before t is a rise inside
 * the pause (a spike the probe qualified, or its first report's probe
 * exited there), only an end measured after the resumed fall can be the
 * pause's end. A qualified rise is followed by > 149 ticks of high, so a
 * rise before the resumed fall lies > 140 ticks before t, and a rise after
 * it (the meter needed >= 14..16 ticks of low to report t) > 12 ticks after:
 * the comparison has slack for the time-base offset. With the qualified
 * probe an end before a merged re-report cannot even be plausible
 * (RF_TAG_PAUSE_END_QUAL_TICKS); the rule keeps the tracker safe for any
 * end source. */
RF_TAG_ALWAYS_INLINE void rf_tag_pw_pause(rf_tag_pw_t *p, uint32_t t, uint32_t merge_ticks)
{
    if (p->open && (uint32_t)(t - p->start) < merge_ticks) {
        if ((int32_t)(p->end - t) <= 0) {
            p->end_ok = false;   /* split re-report: same pause, earlier end void */
        }
        if ((int32_t)(p->end_f - t) <= 0) {
            p->end_f_ok = false;
        }
        return;
    }
    if (p->open && p->end_ok && rf_tag_pw_plausible(p->end - p->start)) {
        p->last_w = p->end - p->start;
    }
    p->start = t;
    p->open = true;
    p->end_ok = false;
    p->end_f_ok = false;
}

/* A valid end measurement (absolute tick) after the latest report. An
 * invalid one (rf_tag_rx_pause_end() false) is simply not passed in. */
RF_TAG_ALWAYS_INLINE void rf_tag_pw_end(rf_tag_pw_t *p, uint32_t end_tick)
{
    if (p->open) {
        p->end = end_tick;
        p->end_ok = true;
    }
}

/* A FLAGGED end (RF_TAG_PE_OK_LATE: never early, late by up to the re-ARM
 * worst case) after the latest report. Never a borrowable width (last_w)
 * and never MEASURED: only the last resort before NOMINAL. */
RF_TAG_ALWAYS_INLINE void rf_tag_pw_end_flagged(rf_tag_pw_t *p, uint32_t end_tick)
{
    if (p->open) {
        p->end_f = end_tick;
        p->end_f_ok = true;
    }
}

/* Width (ticks) to add to last_pause_tick (the decoder's) for the FDT
 * reference, and its kind (RF_TAG_PW_*, kind may be NULL):
 *   MEASURED: the current pause starts at last_pause_tick and its measured
 *             width is plausible -> width - CAL;
 *   BORROWED: else the most recent plausible earlier width of the frame
 *             - CAL + RF_TAG_PAUSE_BORROW_MARGIN_TICKS;
 *   FLAGGED:  else the current pause's FLAGGED end, if its width is
 *             plausible -> width - CAL (never early: the flagged end trails
 *             the rise by at least the steady minimum latency);
 *   NOMINAL:  else RF_TAG14A_PAUSE_NFC * 5. */
RF_TAG_ALWAYS_INLINE uint32_t rf_tag_pw_width(const rf_tag_pw_t *p, uint32_t last_pause_tick,
                                              uint32_t *kind)
{
    uint32_t w, k;
    if (p->open && p->end_ok && p->start == last_pause_tick &&
        rf_tag_pw_plausible(p->end - p->start)) {
        w = (uint32_t)((int32_t)(p->end - p->start) - (int32_t)(RF_TAG_PAUSE_END_CAL_TICKS));
        k = RF_TAG_PW_MEASURED;
    } else if (p->last_w != 0u) {
        w = (uint32_t)((int32_t)p->last_w - (int32_t)(RF_TAG_PAUSE_END_CAL_TICKS)) +
            RF_TAG_PAUSE_BORROW_MARGIN_TICKS;
        k = RF_TAG_PW_BORROWED;
    } else if (p->open && p->end_f_ok && p->start == last_pause_tick &&
               rf_tag_pw_plausible(p->end_f - p->start)) {
        w = (uint32_t)((int32_t)(p->end_f - p->start) - (int32_t)(RF_TAG_PAUSE_END_CAL_TICKS));
        k = RF_TAG_PW_FLAGGED;
    } else {
        w = RF_TAG14A_PAUSE_NFC * RF_TAG_TICKS_PER_FC;
        k = RF_TAG_PW_NOMINAL;
    }
    if (kind != NULL) {
        *kind = k;
    }
    return w;
}

typedef struct {
    uint32_t frames;     /* PCD frames handed to the PICC (decode RF_OK or
                            error; lone pauses and SOF-only bursts not counted) */
    uint32_t answered;   /* answers transmitted (rf_tag_tx_at RF_OK) */
    uint32_t rx_errors;  /* frames that failed to decode, or were dropped
                            (> RF_TAG_MAX_PAUSES pauses / > RF_TAG_MAX_FRAME_US) */
    uint32_t late;       /* answers not sent: fixed_n start missed, no
                            schedulable n, or rf_tag_tx_at RF_TIMEOUT */
    uint32_t overruns;   /* pause words lost -> session restarted */
    uint32_t width_borrowed; /* answers scheduled from a BORROWED pause width:
                                the last pause's end was not measured (CPU
                                late, timeout, implausible), the width of an
                                earlier pause of the same frame was used */
    uint32_t width_nominal;  /* answers scheduled with RF_TAG14A_PAUSE_NFC: no
                                pause of the frame had a plausible measured
                                width (T3: should stay 0) */
    uint32_t fast;       /* frames answered from the PICC's precomputed fixed-n
                            halves (iso14a_picc_prepare_fast; counted when
                            prepared, whether sent or late) */
    uint32_t width_flagged; /* answers scheduled from the last pause's FLAGGED
                               end (no earlier width to borrow; never early,
                               up to the re-ARM worst case late) */
} rf_tag_stats_t;

/* Flash, once: rf_engine_init() (capture: pause meter loaded) +
 * rf_tag_init() (TX program, time base). Idempotent. */
bool rf_tag_engine_init(void);

/* SRAM (__time_critical_func). Runs a tag session for duration_us
 * (timer_hw->timerawl), answering as `picc`. IRQs are enabled while idle
 * and masked from the first pause of a frame to the end of its answer
 * (bounded: RF_TAG_MAX_FRAME_US of collection + decode + FDT + TX). Per
 * frame: pause ticks are summed until RF_TAG14A_EOF_SILENCE_NFC of silence
 * (rf_tag_now16() differences); each pause's end is measured
 * (rf_tag_rx_pause_end(), rf_tag_pw_*) and the pause is then decoded at
 * once (rf_tag14a_dec_step); after the silence rf_tag14a_dec_finish(),
 * iso14a_picc_prepare_fast() (fixed-n answers: precomputed halves) or else
 * iso14a_picc_prepare() + iso14a_manchester_halves() into a static SRAM
 * buffer, start tick by rf_tag14a_answer_tick() from the last
 * pause's end (rf_tag_pw_width(); fallbacks counted in width_borrowed /
 * width_nominal), rf_tag_tx_at(), and iso14a_picc_commit(sent = RF_OK): a
 * late answer leaves the PICC state as it was. Pauses during and up to RF_TAG_TX_GUARD_TICKS after an
 * answer are ignored (but summed). A lost pause word restarts the session
 * (overruns). After RF_TAG_IDLE_RESET_MS without a frame the PICC is reset
 * and the session restarted. *st is zeroed first (NULL allowed).
 * Returns RF_OK, RF_PARAM (NULL picc, rf_tag_engine_init() not done).
 * Calls rf_field_off() first: a tag never drives the field, and the coil
 * pads must be driven low for the tank to resonate (shield Rev A5). */
rf_status_t rf_tag_engine_run(iso14a_picc_t *picc, uint32_t duration_us, rf_tag_stats_t *st);

/* ---- answer timing (pure, m2a-design §2.2) ----
 * Start tick (first subcarrier symbol of the SOF) of an answer with FDT n:
 *   T_tx(n) = last_pause_tick + width_ticks + iso14a_fdt_nfc(n, last_bit_one) * 5
 * where last_pause_tick/last_bit_one describe the RECEIVED frame
 * (rf_tag14a_info_t) and width_ticks = rf_tag_pw_width() (last pause start
 * -> its measured end = the ISO FDT reference). The TX SM is enabled
 * lead_ticks before T_tx.
 * fixed_n: n = fdt_n; false (late) if the enable instant T_tx - lead is
 * already behind now_tick or would be RF_TAG_TX_MAX_AHEAD_TICKS or more
 * ahead. Otherwise: the smallest n >= fdt_n (128/fc grid) whose enable
 * instant is >= now_tick + RF_TAG_TX_MIN_AHEAD_TICKS; false if that needs
 * more than 1040 extra bit periods. All differences modulo 2^32 (int32).
 * *t_tx and *n_out (either may be NULL) are written only on true. */
RF_TAG_ALWAYS_INLINE bool rf_tag14a_answer_tick(uint32_t last_pause_tick, uint32_t width_ticks,
                                               bool last_bit_one, uint32_t fdt_n, bool fixed_n,
                                               uint32_t now_tick, uint32_t lead_ticks,
                                               uint32_t *t_tx, uint32_t *n_out)
{
    const uint32_t bit_ticks = 128u * RF_TAG_TICKS_PER_FC;
    const uint32_t ref = last_pause_tick + width_ticks;   /* end of the last pause */
    uint32_t n = fdt_n;
    uint32_t t = ref + iso14a_fdt_nfc(n, last_bit_one) * RF_TAG_TICKS_PER_FC;
    int32_t ahead = (int32_t)(t - lead_ticks - now_tick);
    if (fixed_n) {
        if (ahead < 0 || ahead >= (int32_t)RF_TAG_TX_MAX_AHEAD_TICKS) {
            return false;
        }
    } else {
        if (ahead >= (int32_t)RF_TAG_TX_MAX_AHEAD_TICKS) {
            return false;   /* clock confusion: never wait that long */
        }
        /* coarse steps of 16 bits, then single bits (no division) */
        uint32_t k = 0;
        while (ahead < (int32_t)RF_TAG_TX_MIN_AHEAD_TICKS - (int32_t)(16u * bit_ticks) && k < 64u) {
            ahead += (int32_t)(16u * bit_ticks);
            n += 16u;
            k++;
        }
        for (uint32_t j = 0; j < 16u && ahead < (int32_t)RF_TAG_TX_MIN_AHEAD_TICKS; j++) {
            ahead += (int32_t)bit_ticks;
            n++;
        }
        if (ahead < (int32_t)RF_TAG_TX_MIN_AHEAD_TICKS) {
            return false;
        }
        t = ref + iso14a_fdt_nfc(n, last_bit_one) * RF_TAG_TICKS_PER_FC;
    }
    if (t_tx != NULL) {
        *t_tx = t;
    }
    if (n_out != NULL) {
        *n_out = n;
    }
    return true;
}

/* PN532 only. Leave the pause meter and its counter running across slices.
 * Call with false before changing the radio owner. */
void rf_tag_engine_target(bool enabled);
/* A byte reply has parity and optional CRC_A. A 4-bit ACK/NAK has neither. */
rf_status_t rf_tag_engine_send(const uint8_t *data, uint16_t n, bool crc, uint8_t last_bits);

#endif /* RF_TAG_ENGINE_H */
