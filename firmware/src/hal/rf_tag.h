// SPDX-License-Identifier: MIT
/* Tag front end (docs/m2a-design.md §2, §9; FR-14A-2, BEH-CAP-2, BEH-RF-4,
 * FR-ARCH-2, NFR-4): pause-meter session, 16-bit time base, timed TX.
 *
 * Resources (m2a-design §1): PIO1 SM0 = rf_rx_pause (loaded and configured
 * by rf_capture_init(), started here), PIO1 SM1 = rf_tx_manchester (loaded
 * by rf_tag_init()), PWM slice RF_TAG_TIMEBASE_SLICE = headless time base
 * (no pin routed to it, ÷RF_TAG_TIMEBASE_DIV, TOP 0xFFFF), the MOD pin
 * (rf_board.modulate) handed to PIO1 for the duration of a session.
 *
 * Board (docs/board-design.md §3): rf_tag_init() reads rf_board.tag_rx and
 * rf_board.modulate (after rf_board_init()) and caches everything the
 * session needs from them in RAM (pin shift, IO_BANK0 INTR register
 * pointer, EDGE_LOW bit, dip mask, MOD SIO mask and CTRL pointer); the
 * SRAM functions below never read rf_board, so they cost the same cycles
 * on both boards (checked by tools/m0sim --board pico|zero).
 *
 * Time base (m2a-design §2.2). Unit = 1 tick of the pause meter: clk_sys /
 * RF_TAG_TIMEBASE_DIV (= RF_RX_PAUSE_CLKDIV = RF_SYS_PER_TAG_TICK,
 * src/engine/rf_ratio.h: ÷5 at clk_sys = 25 fc, ÷2 at 10 fc) = 67.8 MHz,
 * RF_TAG_TICKS_PER_FC = 5 ticks per 1/fc at every clock ratio, so every
 * tick constant (and the 0.96 ms / 0.48 ms windows below) is
 * ratio-independent; only CPU work (constant in clk_sys) costs more ticks
 * at 10 fc (RF_SYS_PER_TAG_TICK clk_sys per tick). Pause k's absolute
 * tick T_k = sum of rf_tag_interval_ticks(word) over the words popped since
 * rf_tag_rx_start() (plus rf_tag_rx_take_skipped()), mod 2^32. The timebase
 * counter reads
 *     rf_tag_now16() == (uint16_t)(T + RF_TAG_TB_OFFSET)   at tick T,
 * so a pause-tick T converts to the counter domain as (uint16_t)(T +
 * RF_TAG_TB_OFFSET). Only 16-bit DIFFERENCES are meaningful: the caller
 * must not let more than 65535 ticks (0.96 ms) pass between a reference
 * tick and the counter read it is compared with.
 *
 * Every function marked SRAM is __time_critical_func and uses only
 * static-inline SDK helpers and direct register access (no flash calls),
 * with every wait bounded. */
#ifndef RF_TAG_H
#define RF_TAG_H

#include <stdbool.h>
#include <stdint.h>

#include "pico.h"         /* __time_critical_func */
#include "rf_ratio.h"     /* RF_TAG_TIMEBASE_DIV, RF_SYS_PER_TAG_TICK */
#include "rf_types.h"     /* rf_status_t */
#include "tag_rx_decode.h"/* RF_TAG_TICKS_PER_FC, rf_tag_interval_ticks() */
#include "rf_tag_engine.h"/* RF_TAG_TX_LEAD_TICKS (SDK-free, shared with host tests) */

/* Headless PWM slice used as the 16-bit tag time base: slice 3, kept free
 * of the carrier and DAC on both boards (config/rf2040_pins.h checks);
 * no pin is ever set to the PWM function. */
#ifndef RF_TAG_TIMEBASE_SLICE
#define RF_TAG_TIMEBASE_SLICE 3u
#endif
/* RF_TAG_TIMEBASE_DIV (PWM divider of the time base, = the pause meter's
 * RF_RX_PAUSE_CLKDIV: 1 count = 1 tick) comes from rf_ratio.h; tag.c
 * static-asserts the pair. */

/* Counter value at pause-tick 0 (the pause SM's entry instruction), in
 * ticks. ESTIMATED from the start code path, PROVISIONAL: T3 calibrates it
 * per clock ratio. rf_tag_rx_start() enables the SM (PIO ctrl write,
 * CLKDIV_RESTART in the same write) at clk_sys s and then the PWM slice
 * (one APB store, ~3-5 clk_sys later). With D = RF_SYS_PER_TAG_TICK
 * clk_sys per tick, the SM's tick T lands at s + a + D*T (a = 1..D) and
 * the PWM's first increment at s + b (b = 3..5 + D), so at tick T the
 * counter reads T + 1 + floor((a - b) / D):
 *   ÷5 (25 fc): a - b in [-9, -3] -> counter - T in {-1, 0}; 0 is taken
 *               (at worst 1 tick late, never early).
 *   ÷2 (10 fc): a - b in [-6, -3] -> counter - T in {-2, -1}; -2 is taken
 *               (at worst 1 tick = 0.2/fc early from the offset alone,
 *               which the CPU-timed TX enable's minimum latency, counter
 *               read -> CTRL store >= ~5 clk_sys = 2.5 ticks, more than
 *               covers; it recovers 1 tick of the 10 fc lateness budget).
 * The counter thus reads (T + RF_TAG_TB_OFFSET) at pause-tick T. 1 tick =
 * 0.2/fc = 14.75 ns, far inside the ISO/IEC 14443-3 PICC FDT tolerance
 * (+0.4 us). */
#if RF_SYS_PER_FC == 25
#define RF_TAG_TB_OFFSET 0
#elif RF_SYS_PER_FC == 10
#define RF_TAG_TB_OFFSET (-2)
#else
#error "RF_TAG_TB_OFFSET: derive it for this clock ratio (rf_ratio.h)"
#endif

/* RF_TAG_TX_LEAD_TICKS (TX SM enable -> first subcarrier symbol, 15 ticks
 * = 3/fc) is defined in the SDK-free rf_tag_engine.h (included above) so
 * host tests share it; tag.c checks it against the generated PIO header. */

/* Ticks of one Manchester half-bit (64/fc). */
#define RF_TAG_HALF_TICKS (64u * RF_TAG_TICKS_PER_FC)

/* Flash. Call once after rf_capture_init() (rf_engine_init()): loads
 * rf_tx_manchester into PIO1 (oe_mode = RF_MODULATE_HIZ_OFF), claims and
 * configures SM1 (disabled, load off), configures the time-base slice
 * (disabled), caches the board-derived pin state (see above; false if
 * rf_board is not selected). The MOD pin stays on SIO until
 * rf_tag_rx_start(). Idempotent; false
 * if the pause meter is not loaded, SM1 is taken or PIO1 is full. */
bool rf_tag_init(void);

/* SRAM. Starts (or restarts) a tag session with IRQs masked inside:
 *   - TX SM stopped and re-armed (PC = program start, OSR empty, FIFO
 *     empty), load off; MOD pin -> PIO1 (SIO output set to load off first);
 *   - pause SM restarted (PC = entry, FIFO and FDEBUG flags cleared),
 *     time-base counter = 0;
 *   - both enabled back to back: PIO ctrl write (SM0 enable +
 *     CLKDIV_RESTART), then the PWM CSR write (RF_TAG_TB_OFFSET);
 *   - overrun flag and skipped-tick sum cleared.
 * No-op if rf_tag_init() has not succeeded. */
void __time_critical_func(rf_tag_rx_start)(void);

/* SRAM. Stops the pause SM, the TX SM and the time base; MOD pin back to SIO in
 * the rf_modulate_init() state (load off), done with direct register
 * writes (rf_modulate_init() itself lives in flash). */
void __time_critical_func(rf_tag_rx_stop)(void);

/* SRAM, non-blocking: next pause-meter word (raw; rf_tag_interval_ticks()
 * gives the interval). false if the FIFO is empty. */
bool __time_critical_func(rf_tag_rx_pop)(uint32_t *word);

/* SRAM, IRQs masked (m2a-design §2.2 pause-end measurement). Call right
 * after rf_tag_rx_pop() returned the word of a pause (pushed ~18 ticks
 * after its fall, so the pause, >= 28/fc = 140 ticks, is normally still in
 * progress). Waits for the pause's QUALIFIED rise (the loop is
 * rf_tag_pe_probe() in rf_tag_pe.h): it polls the tag-RX pin (rf_board.tag_rx)
 * (sio_hw->gpio_in: input synchroniser + pad, readable whatever the
 * FUNCSEL) until a high sample, reads the counter at once (candidate end),
 * and accepts the candidate only if the pin then stays high, with no fall
 * latched by IO_BANK0's raw EDGE_LOW interrupt status of that pin and
 * no low level, until the counter is RF_TAG_PAUSE_END_QUAL_TICKS (30/fc)
 * past it. A rise followed by a dip within that window (a spike or glitch,
 * however short) is rejected and the wait goes on to the next rise, so the
 * result is the counter value right after the LAST rise of the pause: never
 * before the true end (latency RF_TAG_PAUSE_END_LAT_*_CYC in
 * rf_tag_engine.h), at worst late. Side effect: clears the tag-RX GPIO's
 * EDGE_LOW raw status in IO_BANK0 INTR (nothing in the firmware uses that
 * pin's GPIO interrupt). Returns true with *end16 (same domain as
 * rf_tag_now16()), or false (no measurement) when the cases below hold.
 * On false *end16 is untouched EXCEPT for a flagged end (rf_tag_pe.h
 * RF_TAG_PE_OK_LATE: a qualified rise first seen with the pin already high
 * at the ARM, late by up to ~65 clk_sys, never early): it is written then,
 * and the engine detects it with a sentinel (tag_engine.c pause_seen(),
 * RF_TAG_PW_FLAGGED). False cases:
 *   - another pause word is already queued at entry: the CPU is behind,
 *     the pin may show a LATER pause, and the queued word must not wait;
 *   - the pin is already high at the first sample: the pause is over (CPU
 *     late), its end is unknown (possibly a spike: not trusted);
 *   - RF_TAG_PAUSE_END_SPIN_MAX polls/re-arms/rejected rounds pass, or
 *     RF_TAG_PAUSE_END_TMAX_TICKS (94/fc) elapse at a rejected round,
 *     without a qualified rise (pin stuck low, or comparator chatter);
 *   - NULL end16 or rf_tag_init() not done.
 * Duration: a qualified rise returns ~30/fc after the rise (<= ~79/fc
 * after the fall for t1 <= 48/fc); the bounds return after SPIN_MAX x the
 * costliest decrement (~29 clk_sys): <= ~44 us at 339 MHz with SPIN_MAX
 * 512 (typical chatter ~7..12 us; estimate, T3). These are CPU cycles: at
 * 135.6 MHz the same count takes 2.5x the time (~110 us, chatter ~17..30
 * us) without scaling; RF_TAG_PAUSE_END_SPIN_MAX = RF_SCALE_FROM_25(512)
 * (rf_tag_engine.h: 205 at ratio 10) keeps the bound at ~44 us. Lateness of a qualified end, never early: <= ~0.52/fc
 * steady polling and <= ~2.4/fc on the re-ARM paths at 25 fc; the same
 * clk_sys latencies are 2.5x more fc at 10 fc (<= ~1.3/fc steady, up to
 * ~6.5/fc re-ARM: the probe flags those ends, RF_TAG_PE_OK_LATE, and the
 * engine prefers a borrowed width, using the flagged end only before the
 * nominal one, RF_TAG_PW_FLAGGED in rf_tag_engine.h).
 * FIFO: the pause SM keeps pushing during the probe. Legal pauses start
 * >= 128/fc apart, so a normal probe overlaps at most a split re-report of
 * the same pause; repeated spikes can push one word each, and the 8-deep
 * RX FIFO could fill only if the probe ran to its bound in an extreme
 * case. That is not silent: a push into the full FIFO sets RXSTALL,
 * rf_tag_rx_overrun() reports it and the engine restarts the session
 * (counted in overruns). */
bool __time_critical_func(rf_tag_rx_pause_end)(uint16_t *end16);

/* SRAM. true once a pause word was lost since rf_tag_rx_start(): the pause
 * SM did a non-blocking push into a FULL RX FIFO (FDEBUG RXSTALL for SM0).
 * The time base is then invalid: restart the session. */
bool __time_critical_func(rf_tag_rx_overrun)(void);

/* SRAM: time-base counter (see the time-base note above). */
uint16_t __time_critical_func(rf_tag_now16)(void);

/* SRAM. Contract extension (not in m2a-design §9, see tag.c): sum of
 * rf_tag_interval_ticks() over the pause words rf_tag_tx_at() drained from
 * the FIFO (and discarded) while it ran, since the last call; clears it.
 * The caller adds it to its running T so the time base stays exact
 * ("never drop a word", m2a-design §2.2). The drained pauses are the
 * self-received ones (plus anything a PCD sent during our FDT/answer). */
uint32_t __time_critical_func(rf_tag_rx_take_skipped)(void);

/* SRAM, call with IRQs masked during a session. Transmits nhalves Manchester
 * half-bits (iso14a_manchester_halves() words, LSB first) so that half-bit
 * 0 (the SOF's subcarrier half) starts at counter value start16:
 *   1. preload min(nwords, 8) words into the (re-armed) TX FIFO (the
 *      unused tail bits of the last word are queued as 0, load off);
 *   2. late check: if the enable instant e = start16 - RF_TAG_TX_LEAD_TICKS
 *      has passed by more than 1 tick, return RF_TIMEOUT without
 *      transmitting (TX re-armed, nothing sent);
 *   3. spin on the counter until e (bounded; drains the pause FIFO until
 *      ~120 clk_sys before e, i.e. 24 ticks at ÷5 and 60 at ÷2, then a
 *      tight poll of ~1 tick at ÷5, ~3 ticks at ÷2 per iteration), enable
 *      SM1 (+ CLKDIV_RESTART);
 *   4. feed the remaining words (bounded) while draining the pause FIFO;
 *   5. wait until the TX FIFO is empty and the counter has passed the end
 *      of half nhalves-1 (e + RF_TAG_TX_LEAD_TICKS + nhalves * 320 + 4
 *      ticks), disable SM1, force load off and re-arm it for the next
 *      frame. The tail symbols of the last word are NOT clocked out (that
 *      would block up to 31 * 64/fc, while a PCD may start its next frame
 *      1172/fc after our EOF). If the FIFO ran dry mid-frame (underrun,
 *      FDEBUG TXSTALL seen before the last word was queued) the frame was
 *      stretched: it is completed up to the SM's stall and RF_TIMEOUT is
 *      returned.
 * Re-arm (no assumption about the OSR after SM_RESTART): SM_RESTART, exec
 * `set pins|pindirs, 0`, `mov osr, null`, `out null, 32` (OSR empty),
 * `jmp <start>`, FDEBUG flags cleared.
 * start16 must lie less than 32768 ticks (0.48 ms) after the call.
 * Every wait is bounded by a timer deadline of nhalves * 5 us + 100 us
 * (64/fc = 4.72 us per half) plus the start distance.
 * Returns RF_OK, RF_TIMEOUT (late, or a bounded wait expired: SM stopped,
 * load off), RF_PARAM (NULL words, nhalves == 0, rf_tag_init() not done). */
rf_status_t __time_critical_func(rf_tag_tx_at)(uint16_t start16, const uint32_t *words,
                                               uint32_t nhalves);

/* ---------------- FeliCa tag TX (docs/m2c-felica-design.md §7.2) ----------------
 * PIO1 SM2 runs src/pio/rf_tx_felica.pio (1 instruction, ÷RF_TX_FELICA_CLKDIV
 * = 1/fc per SM cycle): direct load modulation, one 32/fc half per word bit
 * (felica_picc_halves() words, LSB first, 1 = load on). SM1 (14A) is never
 * enabled in FeliCa mode; both drive the same MOD pin through PIO1's shared
 * pin latch (rf_tag_rx_start() hands the pin to PIO1 for either). The 14A
 * functions above are unchanged (§15 D-S3-4); SM2 is kept re-armed (stopped,
 * load off) between frames by the FeliCa functions alone (§15 O-S3-5). */
#define RF_TAG_FELICA_TX_SM       2u
/* Ticks of one FeliCa half-bit (32/fc) and the enable -> first-half lead
 * (RF_TX_FELICA_LEAD_CYCLES = 0 SM cycles; tag.c checks both against the
 * generated header). */
#define RF_TAG_FELICA_HALF_TICKS  (32u * RF_TAG_TICKS_PER_FC)   /* 160 */
#define RF_TAG_FELICA_LEAD_TICKS  0u

/* Flash. Load rf_tx_felica into PIO1 (OUT PINDIRS copy when
 * RF_MODULATE_HIZ_OFF; once: the offset is cached, rf_tag_sm2_preload() may
 * have loaded it), claim and configure SM2 (disabled, load off, re-armed).
 * Call after rf_tag_init(); false if that has not succeeded, SM2 is taken
 * (until its owner calls rf_tag_sm2_release()) or PIO1 is full. Idempotent. */
bool rf_tag_felica_init(void);
#if RF2040_APP
/* Change only while SM2 is stopped. At 424 kbit/s halves take 80 ticks. */
void __time_critical_func(rf_tag_felica_rate)(bool fast);
#endif

/* SRAM, call with IRQs masked during a session. As rf_tag_tx_at() (same
 * preload / late check / bounded feed / end-by-time / re-arm / underrun
 * semantics and the same bounds) but on SM2 with RF_TAG_FELICA_HALF_TICKS
 * (160-tick, 80 at 424 kbit/s) halves and lead RF_TAG_FELICA_LEAD_TICKS: half 0 starts at
 * counter value start16; start16 must lie less than 32768 ticks ahead.
 * The SM holds its last level on an underrun stall (rf_tx_felica.pio), so
 * frames must end with load-off halves (felica_picc_halves() appends them);
 * an underrun returns RF_TIMEOUT. The MOD pin's funcsel and SM1 are not
 * touched. RF_PARAM also if rf_tag_felica_init() has not succeeded. */
rf_status_t __time_critical_func(rf_tag_tx_felica_at)(uint16_t start16, const uint32_t *words,
                                                     uint32_t nhalves);

/* SRAM. Current level of the tag-RX comparator (rf_board.tag_rx, read through SIO
 * GPIO_IN, whatever the FUNCSEL; the pin shift cached by rf_tag_init()): true = high
 * (carrier above the threshold, i.e. a field is present and not in a dip). false if
 * rf_tag_init() has not succeeded. Used by the FeliCa tag engine's field-gap session
 * reset (docs/m2c-felica-design.md §11, §15 S4). Not used by the 14A path. */
bool __time_critical_func(rf_tag_rx_level)(void);

/* ---------------- ISO 14443B tag (docs/m2c-iso14b-design.md §6.2, §7.2) ----------------
 * TX: PIO1 SM2 runs src/pio/rf_tx_chip.pio (1 instruction, ÷RF_TX_CHIP_CLKDIV =
 * 1/fc per SM cycle): BPSK load modulation, one 8/fc chip per word bit
 * (iso14b_picc_chips() words, LSB first, 1 = load on). SM2 is the FeliCa TX SM:
 * one owner at a time, FeliCa (rf_tag_felica_init) or 14B (rf_tag_chip_init);
 * since M3 the owner can give it back with rf_tag_sm2_release() and another
 * personality claims it (docs/m3-design.md §3.6; below).
 * RX: PIO0 SM2 runs a second instance of src/pio/rf_rx_env.pio (loaded by
 * rf_capture_init() for the FeliCa reader, PIO0 SM1) with JMP pin =
 * rf_board.tag_rx and ÷RF_TAG_ENV_CLKDIV, so one SM cycle is one tag tick and
 * every count / offset / G_eff of that program is in ticks. CPU pop, no DMA.
 * The pause meter (PIO1 SM0) does not run in 14B mode. Session:
 *   rf_tag_init(); rf_tag_chip_init(); rf_tag_env_rx_init();      (flash, once)
 *   rf_tag_chip_session_start();                                  (time base, MOD -> PIO1)
 *   e16 = rf_tag_env_rx_start(gap) / pop / ... / rf_tag_tx_chip_at(...) / restart ...
 *   rf_tag_env_rx_stop(); rf_tag_rx_stop();                       (MOD -> SIO, time base off) */
#define RF_TAG_CHIP_TX_SM       2u
#define RF_TAG_ENV_SM           2u                              /* on PIO0 */
/* Ticks of one chip (8/fc, half a subcarrier period) and the enable -> first
 * chip lead (RF_TX_CHIP_LEAD_CYCLES = 0; tag.c checks both against the
 * generated header). */
#define RF_TAG_CHIP_TICKS       (8u * RF_TAG_TICKS_PER_FC)       /* 40 */
#define RF_TAG_CHIP_LEAD_TICKS  0u

/* Counter value (rf_tag_now16()) at tick 0 of the env meter, relative to the
 * counter value rf_tag_env_rx_start() reads right before the SM enable:
 * e16 = read + RF_TAG_ENV_TB_OFFSET. Derived like RF_TAG_TB_OFFSET above,
 * PROVISIONAL until m0sim (S5) / the bench measure it. tag.c reads the counter
 * (ldr, APB: data sampled at clk L, 2 + 2 wait states) and stores the PIO CTRL
 * SET alias (SM2 enable + CLKDIV_RESTART) in the very next instruction
 * (inline asm, AHB-Lite str: the write lands at s = L + 1..4). Tick 0 (the
 * first `idle`) executes at s + a, a = 1..D clk (D = RF_SYS_PER_TAG_TICK =
 * RF_TAG_ENV_CLKDIV), so Delta = (s + a) - L is in [2, 4 + D]. The counter
 * advances every D clk at an unknown phase phi in [0, D - 1] clk since its
 * last step, so at tick 0 it reads read + floor((phi + Delta) / D):
 *   ÷5 (25 fc): Delta 2..9,  phi 0..4 -> +0..+2: +1 is taken, |err| <= 1 tick;
 *   ÷2 (10 fc): Delta 2..6,  phi 0..1 -> +1..+3: +2 is taken, |err| <= 1 tick.
 * The contract bound is |err| <= 4 ticks (docs/m2c-iso14b-design.md §6.2).
 * Not included (constant, same for every event): the 2-clk input
 * synchroniser of the pin (0.4 tick at ÷5, 1 tick at ÷2: events are seen
 * that much after the pad edge) and the comparator delay. */
#if RF_SYS_PER_FC == 25
#define RF_TAG_ENV_TB_OFFSET 1
#elif RF_SYS_PER_FC == 10
#define RF_TAG_ENV_TB_OFFSET 2
#else
#error "RF_TAG_ENV_TB_OFFSET: derive it for this clock ratio (rf_ratio.h)"
#endif

/* Flash. Load rf_tx_chip into PIO1 (OUT PINDIRS copy when RF_MODULATE_HIZ_OFF;
 * once: the offset is cached, rf_tag_sm2_preload() may have loaded it),
 * claim and configure SM2 (disabled, load off, re-armed). Call after
 * rf_tag_init(); false if that has not succeeded, SM2 is already claimed
 * (rf_tag_felica_init() holds it until rf_tag_sm2_release(); checked before
 * anything is loaded) or PIO1 is full. Idempotent. */
bool rf_tag_chip_init(void);

/* SRAM. Starts (or restarts) a 14B tag session, IRQs masked inside: the pause
 * SM (SM0), the 14A TX SM (SM1) and the chip TX SM (SM2) stopped and re-armed
 * (load off), MOD pin -> PIO1, time base counter = 0 and running. The pause
 * meter is NOT started (as rf_tag_rx_start() would). The env RX is started
 * separately (rf_tag_env_rx_start()). End the session with
 * rf_tag_env_rx_stop() and rf_tag_rx_stop() (MOD back to SIO, time base
 * stopped). No-op if rf_tag_chip_init() has not succeeded. As-built addition
 * (docs/m2c-iso14b-design.md §15 S3): §6.2 needs the time base and the MOD
 * pin without the pause meter, which rf_tag_rx_start() cannot give. */
void __time_critical_func(rf_tag_chip_session_start)(void);

/* SRAM, call with IRQs masked during a session. A copy of
 * rf_tag_tx_felica_at() on SM2 with RF_TAG_CHIP_TICKS (40-tick) chips and lead
 * RF_TAG_CHIP_LEAD_TICKS: preload min(nwords, 8) words (unused tail bits of
 * the last word masked to 0 = load off), late check (enable instant more
 * than 1 tick past -> RF_TIMEOUT, nothing sent, SM2 re-armed), far wait and
 * tight poll on the counter (no pause FIFO is drained: the pause SM does not
 * run in 14B mode), enable (+ CLKDIV_RESTART), CPU feed, time-based
 * completion (FIFO empty and nchips * 40 + 4 ticks elapsed since the enable
 * instant), disable and re-arm (`set pins|pindirs, 0` = load off, OSR
 * empty). Chip 0 starts at counter value start16, which must lie less than
 * 32768 ticks ahead. Every wait is bounded by limit_us = ahead / 64 +
 * nchips + 100 us (1 us per 0.59 us chip). The SM holds its last level on an
 * underrun stall (rf_tx_chip.pio), so frames end with load-off tail chips
 * (iso14b_picc_chips() appends them); an underrun returns RF_TIMEOUT. The
 * env RX is not touched (the engine restarts it after every TX). Returns
 * RF_OK, RF_TIMEOUT, RF_PARAM (NULL words, nchips 0 or > 65535,
 * rf_tag_chip_init() not done). */
rf_status_t __time_critical_func(rf_tag_tx_chip_at)(uint16_t start16, const uint32_t *words,
                                                   uint32_t nchips);

/* ---------------- ISO 15693 tag TX (docs/m2c-iso15693-design.md §7.2, C7) ----------------
 * The 14B chip TX above with 16/fc chips: the same rf_tx_chip program on PIO1
 * SM2, its divider doubled (RF_TX_CHIP16_CLKDIV = 2 * RF_SYS_PER_FC), so one
 * chip = 8 SM cycles = 16/fc = 80 ticks, half a fc/32 subcarrier period
 * (iso15693_vicc_chips() words, LSB first, 1 = load on). One chip length per
 * image: SM2 runs either 8/fc chips (14B: rf_tag_chip_init() /
 * rf_tag_chip_init_ex(8), rf_tag_tx_chip_at()) or 16/fc chips (15693:
 * rf_tag_chip_init_ex(16), rf_tag_tx_chip16_at()). rf_tag_tx_chip_at() does
 * not check the divider: calling it after rf_tag_chip_init_ex(16) is a
 * precondition violation (its chips would be 16/fc long but its completion
 * time 8/fc based). The env RX and rf_tag_chip_session_start() are shared
 * unchanged (§6.2). */
#define RF_TAG_CHIP16_TICKS     (16u * RF_TAG_TICKS_PER_FC)      /* 80 */

/* Flash. chip_nfc 8: exactly rf_tag_chip_init(). chip_nfc 16:
 * rf_tag_chip_init(), then SM2's CLKDIV register = RF_TX_CHIP16_CLKDIV
 * (integer, fraction 0) with SM2 disabled, then SM2 re-armed (load off). The
 * chip length is fixed by the first successful call while SM2 is held: a
 * later call with the same value is an idempotent true, a different value
 * false (nothing touched); rf_tag_chip_init() called directly before counts
 * as chip_nfc 8 (docs/m2c-iso15693-design.md §15 [O-S3.1]). After
 * rf_tag_sm2_release() the next call is a fresh claim with either length
 * (docs/m3-design.md §3.6, O-7: supersedes the 15693 contract's "a second
 * call with a different value -> false" once SM2 was released).
 * Any other chip_nfc -> false, nothing touched. Otherwise false as
 * rf_tag_chip_init() (no rf_tag_init(), SM2 claimed, PIO1 full). */
bool rf_tag_chip_init_ex(uint32_t chip_nfc);

/* SRAM, call with IRQs masked during a session. rf_tag_tx_chip_at() with
 * RF_TAG_CHIP16_TICKS (80-tick) chips: same preload (tail bits of the last
 * word masked to 0), late check (enable instant more than 1 tick past ->
 * RF_TIMEOUT, nothing sent, SM2 re-armed), far wait / tight poll on the
 * counter (no pause drain), enable (+ CLKDIV_RESTART), CPU feed, time-based
 * completion (FIFO empty and nchips * 80 + 4 ticks since the enable instant),
 * disable and re-arm on every exit. Chip 0 starts at counter value start16,
 * less than 32768 ticks ahead. Every wait is bounded by limit_us = ahead / 64
 * + nchips + nchips / 4 + 100 us (1.25 us per 1.18 us chip; at the 15693 cap
 * of 41794 chips <= 52.85 ms on a dead time base). Underrun -> RF_TIMEOUT (the
 * SM holds its last level: frames end with load-off tail chips). Returns
 * RF_OK, RF_TIMEOUT, RF_PARAM (NULL words, nchips 0 or > 65535, or the chip
 * length is not 16: rf_tag_chip_init_ex(16) not done). */
rf_status_t __time_critical_func(rf_tag_tx_chip16_at)(uint16_t start16, const uint32_t *words,
                                                     uint32_t nchips);

/* Flash. Claim PIO0 SM2 and configure it for the rf_rx_env program that
 * rf_capture_init() loaded (rf_capture_env_offset()): JMP pin and IN base =
 * rf_board.tag_rx (as cached by rf_tag_init()), ÷RF_TAG_ENV_CLKDIV, IN shift
 * right, no autopush/autopull, RX FIFO joined; no pad, pull, funcsel or
 * pindir change (the tag-RX pin stays PIO1's with its pull-up). Not
 * started. Call after rf_tag_init(); false if that has not succeeded, the
 * env program is not loaded or PIO0 SM2 is taken. Idempotent. */
bool rf_tag_env_rx_init(void);

/* SRAM, IRQs masked inside. (Re)starts the env meter on PIO0 SM2 with gap
 * g = rf_rx_env_gap_counts(gap_ticks) (G_eff = 12 + 4 g ticks; 80 -> g 17,
 * G_eff 80): stopped, restarted, X = RF_RX_ENV_X0, OSR = g, FIFOs flushed,
 * PC = idle, FDEBUG flags of SM2 (RXSTALL) cleared, then enabled with
 * CLKDIV_RESTART. Returns e16: the rf_tag_now16() value at SM tick 0 (the
 * prefix-sum origin of the words: an event at tick T of the word stream is
 * at counter value e16 + T), estimated as the counter read right before the
 * enable + RF_TAG_ENV_TB_OFFSET (|err| <= 1 tick by derivation, <= 4 by
 * contract). Needs the time base running (rf_tag_chip_session_start()).
 * Returns 0 and does nothing if rf_tag_env_rx_init() has not succeeded. */
uint16_t __time_critical_func(rf_tag_env_rx_start)(uint32_t gap_ticks);

/* SRAM. Disables PIO0 SM2 (words already in the FIFO stay until the next start). */
void __time_critical_func(rf_tag_env_rx_stop)(void);

/* SRAM, non-blocking: next env word (raw rf_rx_env format: bit 31 = START, bits
 * 30..0 = count; 4 * count + offset ticks). false if the FIFO is empty. */
bool __time_critical_func(rf_tag_env_rx_pop)(uint32_t *word);

/* SRAM. true once an env word was lost since rf_tag_env_rx_start(): the meter
 * did a non-blocking push into the FULL (8-deep) RX FIFO (PIO0 FDEBUG RXSTALL
 * for SM2). The prefix sums are then invalid: restart. */
bool __time_critical_func(rf_tag_env_rx_overrun)(void);

/* ---------------- SM2 release / re-claim (docs/m3-design.md §3.6, M3-S1; flash) ----------------
 * One runtime image runs every tag personality, one at a time. PIO1 SM2 (FeliCa
 * TX, chip8 TX or chip16 TX) and PIO0 SM2 (tag env RX) are given back with the
 * release functions and claimed again by rf_tag_felica_init() /
 * rf_tag_chip_init() / rf_tag_chip_init_ex() / rf_tag_env_rx_init(). Both TX
 * programs are added to PIO1 once and stay loaded (no instruction-memory
 * growth). The SRAM functions above are unchanged (codegen identity, §12.3):
 * after a release their ready-flag reads make a stale call return RF_PARAM
 * (TX) or 0 / nothing (env RX). */
typedef enum { RF_TAG_SM2_NONE = 0, RF_TAG_SM2_FELICA = 1, RF_TAG_SM2_CHIP8 = 2,
               RF_TAG_SM2_CHIP16 = 3 } rf_tag_sm2_t;

/* Flash. After rf_tag_init(): pio_add_program both SM2 TX programs once (the
 * HIZ variant per RF_MODULATE_HIZ_OFF), cache their offsets; nothing is
 * claimed. A program an init already loaded is not added again. false if
 * rf_tag_init() has not succeeded or PIO1 is full. Idempotent. */
bool rf_tag_sm2_preload(void);

/* Flash. Current owner of PIO1 SM2 (NONE after rf_tag_sm2_release()). */
rf_tag_sm2_t rf_tag_sm2_owner(void);

/* Flash. Cached PIO1 offset of the program `which` runs on SM2 (FELICA:
 * rf_tx_felica; CHIP8 / CHIP16: rf_tx_chip), -1 if not loaded yet. M3-S1
 * addition (tests and the personality switch check it). */
int rf_tag_sm2_offset(rf_tag_sm2_t which);

/* Flash. Give PIO1 SM2 back: disabled and re-armed with its owner's program
 * (load off, PC = start, FIFO empty, flags clear), pio_sm_unclaim;
 * s_fel_ready = s_chip_ready = false, s_chip_nfc = 0. The programs stay
 * loaded. No-op if no owner. Call outside a session (after rf_tag_rx_stop()). */
void rf_tag_sm2_release(void);

/* Flash. Give PIO0 SM2 (tag env RX) back: disabled, FIFOs cleared, FDEBUG
 * flags cleared, unclaimed; s_env_ready = false. No-op if not initialised.
 * rf_tag_env_rx_init() claims and configures it again. */
void rf_tag_env_rx_release(void);

/* 32-bit tick clock: unwraps rf_tag_now16() against *last (the previous
 * 32-bit value; its low 16 bits are the counter value it was read at).
 * Must be called at least every 32767 ticks (0.48 ms) to stay unambiguous.
 * Initialise *last = rf_tag_now16() (or any 32-bit value with those low
 * bits). Always inlined (SRAM callers). */
static inline __attribute__((always_inline)) uint32_t rf_tag_now32(uint32_t *last)
{
    const uint16_t now = rf_tag_now16();
    *last += (uint16_t)(now - (uint16_t)*last);
    return *last;
}

#endif /* RF_TAG_H */
