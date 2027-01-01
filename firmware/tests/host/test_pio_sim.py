#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Cycle-accurate simulation tests of the rf2040 PIO programs: the two capture
programs and the tag TX program (tests/host/pio_sim.py).  The programs are assembled with tools/pioasm_lite.py
into a temp dir and DECODED FROM THE 16-BIT WORDS by the simulator.

Checks the claims in the .pio headers:
  rf_rx_period : period_cycles = 2*word + 4 (clkdiv 1), word 0 from SM start.
  rf_rx_pause  : interval_ticks = 2*word + 5 (clkdiv RF_SYS_PER_FC / 5: 5 at
                 339 MHz, 2 at 135.6 MHz), qualified-pause filter: low >= 16
                 ticks accepted, <= 14 rejected, 15 phase dependent.
  rf_tx_manchester : every half-bit symbol exactly 64 cycles, 1 = load on in
                 [0,8) [16,24) [32,40) [48,56), 0 = off, LSB-first words,
                 RF_TX_MANCHESTER_LEAD_CYCLES, stall with load off at FIFO
                 empty, same timing on pindirs for the oe_mode patched copy.
  rf_rx_env    : (FeliCa reader RX, clkdiv 1) START/END words strictly
                 alternating, event time = prefix sum of 4*count + offset
                 (START 0, END 9) exactly equal to the push tick (- 2 / + 3);
                 START 0..3 clk after the rise, END - G_eff within +-3 of the
                 run's last high clk (G_eff = 12 + 4g), silences < G_eff - 9
                 never end a run, > G_eff always do; edge-dense (carrier at
                 RF_SYS_PER_FC clk) and sparse inputs at the ratio's gap range
                 (2..64/fc); a 2-clk pulse is caught in idle and in a run.
  rf_capture_env_start (src/hal/capture.c, D-S3-3): the joined-RX-FIFO load
                 sequence (unjoin / put X0 / put g / exec pull / exec mov x, osr
                 / exec pull / rejoin / exec jmp idle), parsed from capture.c and
                 interpreted statement by statement on a FIFO model (join change
                 flushes both FIFOs, joined RX = no TX storage, a blocking exec'd
                 pull on an empty TX FIFO is an error) from random prior SM
                 state: the meter starts with X = RF_RX_ENV_X0, OSR = g, PC =
                 idle and empty FIFOs, and its START/END words equal the
                 reference start's; mutated sequences must fail.
  rf_tx_felica : (FeliCa tag TX, 1 SM cycle = 1/fc) every half exactly 32
                 cycles, LEAD 0, autopull across word boundaries without a
                 gap, the stall at FIFO empty HOLDS the last level, oe patch
                 OUT PINS -> OUT PINDIRS; PIO1 total <= 32 (rf_tx_felica +
                 rf_rx_pause + rf_tx_manchester + rf_ws2812), PIO0 total <= 32.
  rf_tx_chip   : (ISO 14443B tag TX, docs/m2c-iso14b-design.md §7.2; 1 SM cycle
                 = 1/fc at RF_TX_CHIP_CLKDIV = ratio) every chip exactly 8
                 cycles (= 40 tag ticks), LEAD 0, autopull across word
                 boundaries without a gap, the stall at FIFO empty HOLDS the
                 last level, underrun stretches, re-feed, oe patch OUT PINS ->
                 OUT PINDIRS; a BPSK chip stream (reference model of §7.1) is a
                 16-cycle subcarrier with a phase reversal at every logic-level
                 change; PIO1 total = rf_rx_pause + rf_tx_manchester +
                 rf_ws2812 + rf_tx_felica + rf_tx_chip = 31 <= 32 (asserted in
                 every PIO1 sum below).
  rf_tx_chip at ÷RF_TX_CHIP16_CLKDIV (ISO 15693 tag TX,
                 docs/m2c-iso15693-design.md §7.2, §13 S3): ÷2·ratio (50 | 20),
                 8 SM cycles = 16/fc = 80 tag ticks per chip, LEAD 0,
                 autopull boundaries, stall level, re-fed SM at LEAD; fc/32
                 single-subcarrier VICC answers (high and low data rate, §7.1
                 reference model) are an exact 32/fc subcarrier with 50 % duty
                 in modulated halves, load off elsewhere, SOF prefix 768/fc.
  rf_rx_env (15693 tag meter, §6.1): ÷RF_TAG_ENV_CLKDIV, G = 200 ticks
                 (g 47, G_eff 200) on VCD pause traces: 1-of-4 and 1-of-256
                 frames (gaps up to 65536/fc), 100 % pauses 81..128/fc, 10 %
                 dips (below threshold 81..122/fc, comparator ripple at both
                 edges), other-VICC fc/32 chatter (80-tick lows) between
                 frames -> no words; START = rise 0..3 ticks, END - 200 = fall
                 -4..+2 ticks, exact prefix sums.
  rf_rx_env (tag instance, §6.1): the same program at ÷RF_TAG_ENV_CLKDIV
                 (÷5 at 25 fc, ÷2 at 10 fc: one SM cycle = one tag tick) on an
                 NRZ tag-RX pin trace in clk_sys (14B PCD frames: SOF, chars,
                 EGT, EOF, random divider phase, +-clk jitter, short dips and
                 spikes): exact prefix sums, START 0..3 ticks after the first
                 high sample of a rise, END - G_eff within -3..+3 ticks of the
                 last high sample (-4..+2 of the first low sample), G = 80
                 ticks -> g 17, G_eff 80; and rf_tag_env_rx_start()'s load
                 sequence (src/hal/tag.c) interpreted like capture.c's.
Exit status 1 only if a claim that the .pio files make is violated (FAIL
lines).  Behaviour that is merely worth knowing (dead times, 15-tick phase
dependence, spike handling) is printed as INFO and never fails.

Clock ratio (docs/clk-ratio-design.md): `--ratio N` or env RF_SYS_PER_FC
(25 default, or 10).  rf_rx_pause is simulated at TICK = RF_SYS_PER_FC / 5
system cycles per tick (= RF_RX_PAUSE_CLKDIV); every waveform length below is
written as ticks * TICK, so the same tick-domain claims are checked at both
ratios.  rf_rx_period (clkdiv 1) and rf_tx_manchester (1 SM cycle = 1/fc)
are ratio-independent; the dividers rf_ratio.h passes to their init helpers
are checked against the ratio.
"""
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
from pio_sim import (RATIOS, ExecStall, PioSM, Wave, load_header, run, run_tx,  # noqa: E402
                     sys_per_fc, sys_per_tag_tick)

RATIO = sys_per_fc(sys.argv if __name__ == '__main__' else None)

fails = []
checks = 0


def check(cond, msg):
    global checks
    checks += 1
    if not cond:
        fails.append(msg)
        if len(fails) <= 40:
            print('FAIL ' + msg)
    return cond


def info(msg):
    print('INFO ' + msg)


def assemble(name, tmp, with_text=False, program=None):
    src = os.path.join(FW, 'src', 'pio', name + '.pio')
    out = os.path.join(tmp, name + '.h')
    subprocess.check_call([sys.executable, os.path.join(FW, 'tools', 'pioasm_lite.py'),
                           '-o', 'c-sdk', '-v', '0', src, out])
    prog = load_header(out)[program or name]
    if with_text:
        return prog, open(out).read()
    return prog


def test_led_timing(prog, high_one, tag):
    """Check side-set at every SM tick, including autopull and the idle stall."""
    check(len(prog['words']) == 4, tag + ' must fit the four PIO slots')
    sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'],
               sideset_bits=1, autopull=True, pull_thresh=24)
    pixels = (0x00ff01, 0x80007f, 0x555555, 0xaaaaaa)
    for word in pixels:
        sm.push_tx(word << 8)
    # Each bit starts with OUT, which finishes the preceding bit's low phase.
    out_low = 16 - high_one
    expected = []
    for word in pixels:
        for bit in range(23, -1, -1):
            high = high_one if word & (1 << bit) else 4
            expected.extend([0] * out_low + [1] * high + [0] * (high_one - high))
    idle = Wave(0)
    for tick, level in enumerate(expected + [0] * 32):
        if not sm.delay:
            side = (sm.mem[sm.pc] >> 12) & 1
        sm.step(idle, tick)
        check(side == level, '%s DIN at tick %d' % (tag, tick))
        check(sm.stalled == (tick >= len(expected)), '%s FIFO stall at tick %d' % (tag, tick))


def wave_from_segments(initial, segs):
    """segs = durations of alternating levels starting at `initial`."""
    t, tog = 0, []
    for d in segs:
        t += d
        tog.append(t)
    return Wave(initial, tog)


# =====================================================================
# rf_rx_period
# =====================================================================
def period_run(prog, wave, ticks, start=0):
    sm = run(prog, wave, ticks, 1, start=start)
    # (word, detect_cycle): push executes at t+2 where t = detecting `lo`.
    return [(p[0], p[2] - 2) for p in sm.pushed], sm


def true_rises(initial, toggles):
    """Rising-edge times (cycle of first high cycle)."""
    lvl, out = initial, []
    for t in toggles:
        lvl ^= 1
        if lvl:
            out.append(t)
    return out


def period_exactness(prog, initial, toggles, ticks, start, tag):
    """Structural claim: for EVERY pushed word, consecutive detection times
    differ by exactly 2*word+4, and word 0 is measured from the entry
    instruction (cycle `start`)."""
    w = Wave(initial, toggles)
    det, sm = period_run(prog, w, ticks, start)
    prev = start                     # entry executes at `start`
    ok = True
    for k, (word, d) in enumerate(det):
        if d - prev != 2 * word + 4:
            check(False, 'period %s word[%d]=%d: detect-to-detect %d != 2w+4=%d'
                  % (tag, k, word, d - prev, 2 * word + 4))
            ok = False
            break
        prev = d
    check(sm.dropped == 0, 'period %s: FIFO drops with draining consumer' % tag)
    return det, ok


def period_correct(initial, toggles, det, start):
    """Every true rising edge seen exactly once, detected 0..1 cycles late,
    and the measured period is within +-1 of the true period."""
    rises = true_rises(initial, toggles)
    if len(det) != len(rises):
        return False
    prev_true, prev_det = start, start
    for r, (word, d) in zip(rises, det):
        if not (0 <= d - r <= 1):
            return False
        if abs((2 * word + 4) - (r - prev_true)) > 1 + (0 if prev_true != start else 1000):
            return False
        prev_true = r
    return True


def test_period(prog):
    rng = random.Random(1)
    print('== rf_rx_period ==')
    # --- word-0 convention + structural exactness on square waves ---
    n_wave = 0
    # 847.5 kHz subcarrier = 16 * RF_SYS_PER_FC cycles (and its half), both ratios
    sub = sorted({p for r in RATIOS for p in (8 * r, 16 * r - 1, 16 * r, 16 * r + 1)})
    periods = sorted(set(list(range(6, 40)) + [47, 64, 99, 100, 101, 1000, 1999, 2000, 4999, 5000] + sub))
    for per in periods:
        for duty in sorted({per // 2, max(1, per // 4), max(1, per - 2), 1, per - 1}):
            if not 1 <= duty < per:
                continue
            for initial in (0, 1):
                for start in (0, 1, 3):
                    for lead in (0, 7, 33):
                        # level `initial` for `lead+1` cycles, then repeat
                        # (high=duty, low=per-duty) square wave
                        segs, lvl = [lead + 1], initial
                        n_per = 6 if per < 1000 else 3
                        for _ in range(n_per):
                            hi_first = lvl == 1
                            segs += [duty, per - duty] if not hi_first else [per - duty, duty]
                        tog = []
                        t = 0
                        for d in segs:
                            t += d
                            tog.append(t)
                        period_exactness(prog, initial, tog, t + 3 * per + 50, start,
                                         'square p=%d duty=%d init=%d start=%d lead=%d'
                                         % (per, duty, initial, start, lead))
                        n_wave += 1
    info('square waves: %d waveforms (periods 6..5000, 5 duties, both start levels, '
         'SM-start offsets 0/1/3): detect-to-detect == 2*word+4 checked for every word' % n_wave)

    # --- word 0 convention (documented: entry -> first rising edge, same formula) ---
    for initial, first_rise in ((0, 8), (0, 9), (0, 17), (0, 400), (1, 40), (1, 400), (1, 3001)):
        for start in (0, 1):
            toggles = [first_rise] if initial == 0 else [first_rise - 20, first_rise]
            w = Wave(initial, toggles + [first_rise + 400])
            det, sm = period_run(prog, w, first_rise + 300, start)
            if check(det, 'period word0: no push for initial=%d rise=%d' % (initial, first_rise)):
                word, d = det[0]
                check(d - start == 2 * word + 4,
                      'period word0 initial=%d rise=%d start=%d: detect-start=%d vs 2w+4=%d'
                      % (initial, first_rise, start, d - start, 2 * word + 4))
                check(0 <= d - first_rise <= 1,
                      'period word0 detect lag %d' % (d - first_rise))
    info('word 0: measured from the entry-instruction cycle to the DETECTING `jmp pin` '
         '(true rise + 0..1) with the same 2w+4 formula: confirmed')
    # a rise inside the entry window (e..e+4: entry delay, rearm, hi_dec) is never sampled
    # -> the pin is then simply "high at start" and no edge is reported for it.
    early = []
    for r in range(1, 6):
        det, _ = period_run(prog, Wave(0, [r, r + 400, r + 800]), 1200, 0)
        early.append((r, [(w, d) for w, d in det]))
    info('rise inside the first 5 cycles after enable (true rise t=1..5, then fall at t+400 and '
         'rise at t+800): first push = %s -> such a rise is NOT counted as word 0 (treated as '
         '"already high")' % ['t=%d:%s' % (r, d[0] if d else None) for r, d in early])

    # --- irregular edge sequences, including very short phases ---
    bad_exact = 0
    for trial in range(400):
        initial = rng.randint(0, 1)
        lo_max = rng.choice([3, 6, 12, 40, 400])
        toggles, t = [], rng.randint(0, 30)
        for _ in range(rng.randint(2, 60)):
            t += rng.randint(1, lo_max)
            toggles.append(t)
        det, ok = period_exactness(prog, initial, toggles, t + 600, rng.randint(0, 3),
                                   'random #%d' % trial)
        bad_exact += (not ok)
    info('400 random irregular waveforms (phases 1..3/6/12/40/400 cycles): 2w+4 exact on '
         'detection times, %d violations' % bad_exact)

    # --- accuracy against the true input, above the dead time ---
    n_acc = 0
    for trial in range(300):
        initial = rng.randint(0, 1)
        toggles, t = [], rng.randint(2, 40)
        for _ in range(rng.randint(4, 40)):
            lo = rng.randint(2, 300)
            hi = rng.randint(2, 300)
            if lo + hi < 7:
                hi = 7 - lo
            toggles += [t + lo if initial == 0 else t + hi]
            t = toggles[-1]
            toggles += [t + (hi if initial == 0 else lo)]
            t = toggles[-1]
        # initial level phase first: for initial=0 the first segment is low
        start = rng.randint(0, 1)
        det, _ = period_run(prog, Wave(initial, toggles), t + 100, start)
        rises = true_rises(initial, toggles)
        ok = len(det) == len(rises) and all(0 <= d - r <= 1 for (_, d), r in zip(det, rises))
        # periods between consecutive rises vs 2w+4 (skip word 0)
        for k in range(1, len(det)):
            if ok and abs((2 * det[k][0] + 4) - (rises[k] - rises[k - 1])) > 1:
                ok = False
        check(ok, 'period accuracy trial %d (phases >=2, period >=7): edges lost or error > 1 cycle' % trial)
        n_acc += 1
    info('%d random waveforms with every phase >=2 cycles and period >=7: every rising '
         'edge seen once, 0..1 cycles late, period within +-1 cycle of 2w+4' % n_acc)

    # --- dead time ---
    def train_ok(l, h, off, n=14):
        segs = [40 + off]
        for _ in range(n):
            segs += [l, h]
        t = segs[0]
        rises = []
        for _ in range(n):
            t += l
            rises.append(t)
            t += h
        tog, a = [], 0
        for d in segs:
            a += d
            tog.append(a)
        det, _ = period_run(prog, Wave(1, tog), t + 100, 0)
        return len(det) == n and all(0 <= d - r <= 1 for (_, d), r in zip(det, rises))

    print('INFO dead-time grid: low l (rows) x high h (cols), pulse train starting high; '
          'cell = # of 4 phase offsets (of 4) with every edge counted correctly')
    print('INFO      ' + ' '.join('h=%-2d' % h for h in range(1, 9)))
    grid = {}
    for l in range(1, 9):
        row = []
        for h in range(1, 9):
            g = sum(train_ok(l, h, o) for o in range(4))
            grid[(l, h)] = g
            row.append('  %d ' % g)
        print('INFO l=%-2d   ' % l + ' '.join(row))
    # isolated pulses
    iso_l = min(l for l in range(1, 20) if all(train_ok(l, 80, o) for o in range(4)))
    iso_h = min(h for h in range(1, 20) if all(train_ok(80, h, o) for o in range(4)))
    sq = min(p for p in range(4, 40)
             if all(train_ok(l, p - l, o) for l in range(2, p - 1) for o in range(4)))
    sq_min = min(p for p in range(2, 40)
                 if all(train_ok(p // 2, p - p // 2, o) for o in range(4)))
    sq_any = min(p for p in range(2, 40) if any(train_ok(p // 2, p - p // 2, o) for o in range(4)))
    info('dead time: isolated low pulse needs >= %d cycles, isolated high pulse >= %d cycles '
         '(all phases); square wave 50%% duty counted correctly in all 4 phases from period %d '
         '(some phase from %d); any split with l,h>=2 correct in all phases from period %d'
         % (iso_l, iso_h, sq_min, sq_any, sq))
    check(sq <= 7, 'period: all (l,h>=2) splits must be counted correctly from period 7')
    check(iso_l <= 2 and iso_h <= 2, 'period: isolated pulses >=2 cycles must be seen')

    # --- documented limitation: a low pulse inside the 5-cycle detect/push/rearm
    # window after a rise is not seen (merged).  Rise at 100 (detect t=100/101), low pulse
    # [100+d, 100+d+len), final rise at 400.  Map: M = low pulse merged (2 pushes), S = seen (3).
    rows = []
    n_merged_late = 0
    for d in range(1, 11):
        row = ''
        for ln in range(1, 7):
            tog = [100, 100 + d, 100 + d + ln, 300, 400]
            det, ok = period_exactness(prog, 0, tog, 700, 0, 'window d=%d len=%d' % (d, ln))
            merged = len(det) == 2
            row += 'M' if merged else ('S' if len(det) == 3 else '?')
            if merged and ln >= 2 and d + ln > 5:
                n_merged_late += 1
        rows.append('d=%2d %s' % (d, row))
    info('low pulse len=1..6 cycles starting d cycles after a rise (M merged, S seen); exactness '
         'of 2w+4 holds in every case:')
    for r in rows:
        info('   ' + r)
    info('   (len=1 pulses at later d are the ordinary 2-cycle sampling dead time)')
    check(n_merged_late == 0, 'period: low pulse of >=2 cycles ending after t+5 was merged')


# =====================================================================
# rf_rx_pause
# =====================================================================
TICK = sys_per_tag_tick(RATIO)   # system cycles per PIO tick (= RF_RX_PAUSE_CLKDIV)


def pause_run(prog, wave, ticks, start=0):
    sm = run(prog, wave, ticks, TICK, start=start)
    # push executes at tick 18 after the (qualified) detecting tick
    return [(p[0], p[1] - 18) for p in sm.pushed], sm


def pause_structural(prog, initial, toggles, ticks, start, tag):
    """For every word: detect-tick difference == 2*word + 5, word 0 from entry
    (tick 0)."""
    det, sm = pause_run(prog, Wave(initial, toggles), ticks, start)
    prev = 0
    for k, (word, d) in enumerate(det):
        if d - prev != 2 * word + 5:
            check(False, 'pause %s word[%d]=%d: interval %d ticks != 2w+5=%d'
                  % (tag, k, word, d - prev, 2 * word + 5))
            break
        prev = d
    check(sm.dropped == 0, 'pause %s: FIFO drops' % tag)
    return det


def single_pulse(prog, low_cycles, off, pre=400, post=900):
    w = Wave(1, [pre + off, pre + off + low_cycles])
    det, _ = pause_run(prog, w, (pre + off + low_cycles + post) // TICK)
    return det


def test_pause(prog):
    rng = random.Random(7)
    print('== rf_rx_pause ==')
    # --- threshold sweep with integer-tick pulses (N ticks = N*TICK cycles) ---
    table = {}
    for n in range(1, 41):
        acc = [bool(single_pulse(prog, TICK * n, off)) for off in range(2 * TICK)]
        table[n] = acc
        if n <= 14:
            check(not any(acc), 'pause: %d-tick low pulse accepted at offsets %s'
                  % (n, [i for i, a in enumerate(acc) if a]))
        elif n >= 16:
            check(all(acc), 'pause: %d-tick low pulse rejected at offsets %s'
                  % (n, [i for i, a in enumerate(acc) if not a]))
    acc15 = [i for i, a in enumerate(table[15]) if a]
    info('15-tick (%d cycle) pulse, start offset 0..%d cycles vs the SM tick grid: accepted at '
         'offsets %s, rejected at the rest (phase dependent, as documented)'
         % (15 * TICK, 2 * TICK - 1, acc15))
    # which tick parity (relative to hi-loop phase)?  fractional lengths
    frac = {}
    for ln in range(13 * TICK + 1, 17 * TICK):
        frac[ln] = ''.join('1' if single_pulse(prog, ln, off) else '0' for off in range(2 * TICK))
    info('continuous-time lengths (cycles) -> accept map over %d start offsets:' % (2 * TICK))
    for ln in sorted(set(range(14 * TICK - 1, 16 * TICK + 1))):
        info('   %2d cycles (%.1f ticks): %s' % (ln, ln / TICK, frac.get(ln) or ''.join(
            '1' if single_pulse(prog, ln, off) else '0' for off in range(2 * TICK))))
    # lengths <= 14 ticks never accepted; >= 16 ticks always (continuous time)
    for ln in range(1, 14 * TICK + 1):
        check(not any(single_pulse(prog, ln, off) for off in range(2 * TICK)),
              'pause: %d-cycle (<=14 ticks) pulse accepted' % ln)
    for ln in range(16 * TICK, 26 * TICK):
        check(all(single_pulse(prog, ln, off) for off in range(2 * TICK)),
              'pause: %d-cycle (>=16 ticks) pulse rejected' % ln)
    first_acc = min(ln for ln in range(12 * TICK, 18 * TICK)
                    if any(single_pulse(prog, ln, o) for o in range(2 * TICK)))
    last_rej = max(ln for ln in range(12 * TICK, 18 * TICK)
                   if not all(single_pulse(prog, ln, o) for o in range(2 * TICK)))
    info('continuous time: shortest pulse ever accepted = %d cycles (%.1f ticks); longest pulse '
         'ever rejected = %d cycles (%.1f ticks)' % (first_acc, first_acc / TICK, last_rej, last_rej / TICK))

    # --- word 0 / start state ---
    for initial, tog in ((1, [400, 400 + 100]), (0, [60, 200, 330]), (0, [200, 400, 520])):
        for start in range(TICK):
            det = pause_structural(prog, initial, tog, 400, start, 'word0 init=%d tog=%s' % (initial, tog))
    # start-up blind window: entry always runs rearm -> set y -> `lo` (tick 21), so a pin
    # that is high at enable but falls before `lo` has looked at it is not an edge either.
    blind = {}
    for start in range(TICK):
        first = None
        for c in range(0, 200):
            det, _ = pause_run(prog, Wave(1, [c, c + 600]), 400, start)
            if det:
                first = c
                break
        blind[start] = first
        if first is not None:
            word, d = det[0]
            check(d == 2 * word + 5, 'pause word0 formula at earliest accepted fall c=%d' % first)
    info('start-up blind window: pin HIGH at enable, single %d-cycle pause; earliest fall (cycles '
         'after SM start) that still yields word 0, per SM-start phase 0..%d: %s '
         '(= %.1f..%.1f ticks); earlier falls are silently dropped (documented in the '
         'rf_rx_pause.pio header)' % (600, TICK - 1, blind, min(blind.values()) / TICK,
                               max(blind.values()) / TICK))
    check(all(v is not None and 21 * TICK <= v <= 22 * TICK for v in blind.values()),
          'pause: start-up blind window %s outside the documented 21..22 ticks' % blind)
    # pin low at enable is not an edge
    det, _ = pause_run(prog, Wave(0, [1000]), 400, 0)
    check(not det, 'pause: pin low at SM start produced an edge')
    # low at start, goes high, then a qualified pause -> exactly one word
    det, _ = pause_run(prog, Wave(0, [200, 800]), 1400 // TICK, 0)
    check(len(det) == 1, 'pause: low-at-start then pause: %s' % det)
    info('pin already low at enable: no edge (armed only after high seen): confirmed')

    # --- random pause trains: structural exactness always, accuracy & selection when unambiguous ---
    bad_struct = 0
    n_ev = 0
    for trial in range(200):
        start = rng.randint(0, TICK - 1)
        t, tog, edges = rng.randint(600, 900), [], []     # edges = (fall, rise, kind)
        for _ in range(rng.randint(2, 14)):
            if rng.random() < 0.5:
                n = rng.randint(16, 60)                   # qualified pause
                ln = n * TICK + rng.randint(0, TICK - 1)
                kind = 'Q'
            else:
                n = rng.randint(1, 13)                    # glitch
                ln = n * TICK + rng.randint(0, TICK - 1)
                kind = 'G'
            tog += [t, t + ln]
            edges.append((t, t + ln, kind))
            t += ln + rng.randint(8 * TICK, 50 * TICK)    # >= 8 ticks of high
        det = pause_structural(prog, 1, tog, (t + 600) // TICK, start, 'train #%d' % trial)
        want = [e for e in edges if e[2] == 'Q']
        ok = len(det) == len(want)
        if ok:
            prev_true = None
            for (w, d), (f, r, _) in zip(det, want):
                lag = start + d * TICK - f
                if not (0 <= lag <= 2 * TICK - 1):
                    ok = False
                if prev_true is not None:
                    if abs((2 * w + 5) * TICK - (f - prev_true)) > 2 * TICK - 1:
                        ok = False
                prev_true = f
        check(ok, 'pause train #%d: qualified events %d vs pushes %d (or lag/interval error); '
              'start=%d pulses(fall,len_cycles,kind)=%s pushes(word,tick)=%s'
              % (trial, len(want), len(det), start, [(f, r - f, k) for f, r, k in edges], det))
        n_ev += len(want)
    info('200 random pause trains (qualified 16..60 ticks mixed with 1..13-tick glitches, >=8 '
         'ticks high between): %d qualified edges, all and only qualified edges pushed, '
         'interval_ticks == 2w+5 exact on detection ticks, detection 0..%d cycles after the '
         'true falling edge' % (n_ev, 2 * TICK - 1))

    # --- structural exactness on arbitrary junk (any phases) ---
    for trial in range(300):
        t, tog = rng.randint(0, 100), []
        mx = rng.choice([4, 10, 40, 200, 600])
        for _ in range(rng.randint(2, 50)):
            t += rng.randint(1, mx)
            tog.append(t)
        pause_structural(prog, rng.randint(0, 1), tog, (t + 1500) // TICK, rng.randint(0, TICK - 1),
                         'junk #%d' % trial)
    info('300 random junk waveforms (1..600 cycle phases, incl. sub-tick spikes): 2w+5 exact on every word')

    # --- short high spikes inside a pause ---
    print('INFO high spike of S cycles at tick position P inside one long low pause (1000 cycles'
          ' = %d ticks); result = pushes (1 = merged/ignored, 2 = split, 0 = pause not seen)'
          % (1000 // TICK))
    summary = {}
    # spike lengths of 0.2..10 ticks (cycles at TICK 5), the same tick lengths at any TICK
    for s_cyc in sorted({max(1, (c * TICK + 2) // 5) for c in (1, 2, 3, 4, 5, 6, 9, 10, 15, 20, 30, 50)}):
        res = {}
        for pos in range(0, 60):
            for off in range(0, 2 * TICK, max(1, (3 * TICK) // 5)):
                f = 400 + off
                sp = f + pos * TICK + (off % TICK)
                w = Wave(1, [f, sp, sp + s_cyc, f + 1000])
                det, _ = pause_run(prog, w, (f + 1000 + 600) // TICK)
                res.setdefault(len(det), []).append((pos, off, det))
        summary[s_cyc] = res
    for s_cyc, res in summary.items():
        info('  spike %2d cycles (%.1f ticks): ' % (s_cyc, s_cyc / TICK) +
             ', '.join('%d push(es) in %d cases' % (k, len(v)) for k, v in sorted(res.items())))
    # split-gap statistics for spikes that split
    gaps = []
    ex = None
    for s_cyc, res in summary.items():
        for k, v in res.items():
            if k >= 2:
                for pos, off, det in v:
                    g = det[1][1] - det[0][1]
                    gaps.append(g)
                    if ex is None or g < ex[0]:
                        ex = (g, s_cyc, pos, off)
    if gaps:
        info('spike-split events: min gap between the two pushes = %d ticks (spike %d cycles, '
             'pos %d ticks after fall, off %d); doc claims >= 20 ticks apart'
             % (ex[0], ex[1], ex[2], ex[3]))
        check(min(gaps) >= 20, 'pause: spike split gap %d ticks < 20 claimed in header '
              '(spike=%d cycles at +%d ticks, off=%d)' % ex)
    late = []
    for s_cyc, res in summary.items():
        for pos, off, det in res.get(1, []):
            f = 400 + off
            late.append(((det[0][1] * TICK - f) / TICK, s_cyc, pos, off))
    if late:
        m = max(late)
        info('single-push cases: worst lateness of the pushed edge vs the true fall = %.1f ticks '
             '(spike %d cycles at +%d ticks, off %d): a rejected-then-resumed pause is timestamped '
             'at the resumed low, not at the original fall' % m)
    lost = [(s, pos, off) for s, res in summary.items() for pos, off, det in res.get(0, [])]
    if lost:
        info('pause not seen at all (pushes=0) in %d spike cases, e.g. %s' % (len(lost), lost[:3]))


# =====================================================================
# rf_tx_manchester
# =====================================================================
TX_HALF = 64


def tx_define(txt, name):
    import re
    m = re.search(r'^#define %s\s+(\d+)u' % name, txt, re.M)
    return int(m.group(1)) if m else None


def code_only(txt):
    """C text without comments."""
    import re
    return re.sub(r'//[^\n]*', '', re.sub(r'/\*.*?\*/', '', txt, flags=re.S))


def ratio_define(name, ratio):
    """Value of an integer #define of src/engine/rf_ratio.h at RF_SYS_PER_FC =
    ratio (tiny expander: u suffixes, (uint32_t) casts and ?: are all it
    uses for the dividers)."""
    import re
    defs = {}
    for m in re.finditer(r'^#define\s+(\w+)(\([^)]*\))?\s+(.*?)\s*(?:/\*.*)?$',
                         open(os.path.join(FW, 'src', 'engine', 'rf_ratio.h')).read(), re.M):
        if m.group(2) is None:
            defs[m.group(1)] = m.group(3)
    defs['RF_SYS_PER_FC'] = str(ratio)

    def ev(n, depth=0):
        assert depth < 20, n
        e = re.sub(r'\(uint32_t\)', '', defs[n])
        e = re.sub(r'\b(\d+)u\b', r'\1', e)
        e = re.sub(r'[A-Za-z_]\w*', lambda m: str(ev(m.group(0), depth + 1)), e)
        e = re.sub(r'\(([^()?]*)\)\s*\?\s*([^:]+):\s*([^)]+)', r'(\2 if \1 else \3)', e)
        return int(eval(e.replace('/', '//').replace('&&', ' and ').replace('||', ' or ')))
    return ev(name)


def oe_patch(words):
    """The rf_tx_manchester_add(oe_mode=true) patch: SET PINS -> SET PINDIRS."""
    return [(w | 0x0080) if (w & 0xE0E0) == 0xE000 else w for w in words]


def tx_symbols(words, n=None):
    """Half-bit symbols, LSB-first per word."""
    out = [(w >> j) & 1 for w in words for j in range(32)]
    return out if n is None else out[:n]


def tx_expected(symbols, lead, t):
    """Spec level (1 = load on) at SM tick t; 0 before/after the frame."""
    k, c = divmod(t - lead, TX_HALF)
    if t < lead or k >= len(symbols):
        return 0
    return 1 if symbols[k] and (c % 16) < 8 else 0


def tx_prog(prog, oe):
    if not oe:
        return prog
    p = dict(prog)
    p['words'] = oe_patch(prog['words'])
    return p


def tx_run(prog, words, oe, extra=300, **kw):
    """Run the frame `words` to its stall + `extra` ticks.  Returns (sm, load,
    levels): load[t] = 1 if load on at tick t (push-pull: pin value 1 with
    pindir out; oe: pindir out, value 0)."""
    n = 32 * len(words)
    ticks = kw.pop('ticks', None) or (n * TX_HALF + extra)
    sm, lv = run_tx(tx_prog(prog, oe), words, ticks, pindirs0=0 if oe else 1, **kw)
    if oe:
        load = [d & 1 for (_, d, _, _) in lv]
    else:
        load = [p & 1 for (p, _, _, _) in lv]
    return sm, load, lv


def tx_check_frame(prog, words, oe, lead, tag, **kw):
    """Exact waveform, 64-cycle OUT grid, untouched other pin control, stall at
    load off from cycle 61 of the last symbol on.  Returns True if all ok."""
    sm, load, lv = tx_run(prog, words, oe, **kw)
    syms = tx_symbols(words)
    n = len(syms)
    ok = True
    for t, v in enumerate(load):
        e = tx_expected(syms, lead, t)
        if v != e:
            ok = check(False, 'tx %s: tick %d (symbol %d cycle %d): load %d, spec %d'
                       % (tag, t, (t - lead) // TX_HALF, (t - lead) % TX_HALF, v, e))
            break
    # the other control never moves: push-pull keeps pindir = out, oe keeps value 0
    other = [(d if not oe else p) for (p, d, _, _) in lv]
    ok &= check(all(o == (0 if oe else 1) for o in other),
                'tx %s: %s changed' % (tag, 'pin value' if oe else 'pindir'))
    # OUT executes exactly at tick 64k (= cycle 61 of symbol k-1)
    outs = [t for (t, pc) in sm.executed if pc == 0]
    ok &= check(outs == [TX_HALF * k for k in range(n)],
                'tx %s: OUT ticks not on the 64-cycle grid: first bad %s'
                % (tag, next(((k, t) for k, t in enumerate(outs) if t != TX_HALF * k),
                             ('count', len(outs), n))))
    # stall: first stalled tick = 64n = cycle 61 of the last symbol; from there
    # on stalled at PC 0 with load off and the FIFO empty
    st = [t for t, l in enumerate(lv) if l[2]]
    t_st = lead + TX_HALF * n - 3
    ok &= check(st and st[0] == t_st and st == list(range(t_st, len(lv))),
                'tx %s: stall ticks %s.. expected from %d' % (tag, st[:3], t_st))
    ok &= check(all(load[t] == 0 and lv[t][3] == 0 for t in range(t_st, len(lv))),
                'tx %s: not stalled at PC 0 with load off' % tag)
    ok &= check(sm.txstall and not sm.tx, 'tx %s: TXSTALL not set / FIFO not empty' % tag)
    ok &= check(len(sm.pulled) == len(words) and [w for w, _ in sm.pulled] == list(words),
                'tx %s: words pulled %s' % (tag, len(sm.pulled)))
    rises = sum(1 for t in range(1, len(load)) if load[t] and not load[t - 1]) + load[0]
    ok &= check(rises == 4 * sum(syms), 'tx %s: %d load-on pulses for %d one-symbols'
                % (tag, rises, sum(syms)))
    return ok


def test_tx(prog, txt, pio1_others):
    rng = random.Random(14443)
    print('== rf_tx_manchester ==')
    words = prog['words']
    n_ins = len(words)
    check(n_ins <= 12, 'tx: %d instructions > 12' % n_ins)
    check(pio1_others + n_ins <= 32, 'tx: PIO1 needs %d + %d > 32 instructions'
          % (pio1_others, n_ins))
    check(pio1_others + n_ins == PIO1_TOTAL, 'tx: PIO1 total %d, want %d' % (pio1_others + n_ins, PIO1_TOTAL))
    info('tx program: %d instructions; PIO1 total with rf_rx_pause + rf_ws2812 + rf_tx_felica + '
         'rf_tx_chip = %d of 32' % (n_ins, pio1_others + n_ins))
    half = tx_define(txt, 'RF_TX_MANCHESTER_HALF_CYCLES')
    lead = tx_define(txt, 'RF_TX_MANCHESTER_LEAD_CYCLES')
    # The divider is a parameter of rf_tx_manchester_program_init() (tag.c passes
    # RF_TX_MANCHESTER_CLKDIV from rf_ratio.h): 1 SM cycle = 1/fc needs it = RATIO.
    check(tx_define(txt, 'RF_TX_MANCHESTER_CLKDIV') is None and 'RF_SYS_PER_FC' not in code_only(txt),
          'tx: the generated header must not fix the clock divider (ratio-dependent)')
    check('sm_config_set_clkdiv_int_frac8(&c, clkdiv, 0u);' in txt,
          'tx: rf_tx_manchester_program_init() must use its clkdiv parameter (integer)')
    clkdiv = ratio_define('RF_TX_MANCHESTER_CLKDIV', RATIO)
    check(clkdiv == RATIO, 'tx: rf_ratio.h RF_TX_MANCHESTER_CLKDIV = %s at ratio %d, want %d '
          '(1 SM cycle = 1/fc)' % (clkdiv, RATIO, RATIO))
    check(half == TX_HALF, 'tx: RF_TX_MANCHESTER_HALF_CYCLES = %s, want 64' % half)
    if not check(lead is not None, 'tx: RF_TX_MANCHESTER_LEAD_CYCLES missing'):
        return
    check(prog['wrap_target'] == 0, 'tx: program start must be the wrap target (out)')

    # --- pin control only through SET PINS (so the oe patch covers all of it) ---
    for i, w in enumerate(words):
        op = w >> 13
        dst = (w >> 5) & 7
        check(not (op == 3 and dst in (0, 4)), 'tx: OUT PINS/PINDIRS at %d' % i)
        check(not (op == 5 and dst == 0), 'tx: MOV PINS at %d' % i)
        check(not (op == 7 and dst == 4), 'tx: SET PINDIRS at %d in the shipped program' % i)
        check(not (op == 0 and (w >> 5) & 7 == 6), 'tx: JMP PIN at %d (no jmp pin configured)' % i)
        check(not (op == 4 and not (w & 0x80)), 'tx: PUSH at %d' % i)
    patched = oe_patch(words)
    diff = [i for i in range(n_ins) if patched[i] != words[i]]
    setpins = [i for i, w in enumerate(words) if w >> 13 == 7 and (w >> 5) & 7 == 0]
    check(diff == setpins and len(setpins) == 4, 'tx: oe patch changed %s, SET PINS at %s'
          % (diff, setpins))
    check(all(patched[i] == (words[i] & ~0x00E0) | (4 << 5) for i in diff),
          'tx: oe patch is not SET PINS -> SET PINDIRS with data/delay kept')

    # --- LEAD and the first symbols ---
    for oe in (False, True):
        sm, load, lv = tx_run(prog, [0x1], oe)
        first_on = load.index(1)
        check(first_on == lead, 'tx oe=%d: first load-on tick %d != LEAD %d' % (oe, first_on, lead))
        check(sm.executed[0] == (0, 0), 'tx: first instruction is not the OUT at tick 0')
        sm, load, lv = tx_run(prog, [0x2], oe)       # first symbol 0, second 1
        check(load.index(1) == lead + TX_HALF, 'tx oe=%d: 01 -> first on at %d, want %d'
              % (oe, load.index(1), lead + TX_HALF))
    info('LEAD: SM enable (first tick = OUT at the program start) -> cycle 0 of symbol 0 '
         '= %d SM cycles; symbol k starts at %d + 64k' % (lead, lead))

    # --- adjacent pairs at every position (incl. word boundaries) and fixed patterns ---
    n_frames = 0
    fixed = [[0xFFFFFFFF], [0x00000000], [0x55555555], [0xAAAAAAAA],
             [0xFFFFFFFF, 0xFFFFFFFF], [0x80000000, 0x00000001], [0x7FFFFFFF, 0xFFFFFFFE],
             [0x00000001], [0x80000000], [0xFFFFFFFF, 0, 0xFFFFFFFF],
             [0x33333333, 0xCCCCCCCC, 0x0F0F0F0F]]
    for oe in (False, True):
        for fw in fixed:
            tx_check_frame(prog, fw, oe, lead, 'fixed %s oe=%d' % ([hex(w) for w in fw], oe))
            n_frames += 1
    # exhaustive: every 8-symbol pattern straddling the word boundary (bits 28..35)
    for pat in range(256):
        w0 = (pat & 0xF) << 28
        w1 = pat >> 4
        tx_check_frame(prog, [w0, w1], pat & 1 == 1, lead, 'boundary pat=%02x' % pat)
        n_frames += 1
    info('exhaustive: all 256 8-symbol patterns across a word boundary (bits 28..35), '
         'plus %d fixed frames, both modes: waveform exact' % (2 * len(fixed)))

    # --- random streams: several hundred symbols, many words, CPU feed timing,
    #     both autopull models, both modes ---
    def poll_feeder(r, max_gap):
        state = {'next': r.randint(0, 1900)}     # first poll: preload must carry

        def feed(sm, t, queue):
            if t >= state['next']:
                while queue and len(sm.tx) < sm.tx_depth:
                    sm.push_tx(queue.pop(0))
                state['next'] = t + r.randint(1, max_gap)
        return feed

    n_sym = 0
    for trial in range(60):
        nw = rng.randint(1, 24)
        fw = [rng.getrandbits(32) for _ in range(nw)]
        if trial % 5 == 0:                        # long runs of 1s / 0s
            fw = [rng.choice([0, 0xFFFFFFFF, rng.getrandbits(32)]) for _ in range(nw)]
        oe = bool(trial & 1)
        bg = bool(trial & 2)
        pre = rng.randint(1, 8)
        feed = None if trial % 3 == 0 else poll_feeder(random.Random(trial), 8 * 32 * TX_HALF // 4)
        tx_check_frame(prog, fw, oe, lead, 'random #%d (%d words, oe=%d, bg=%d, preload=%d)'
                       % (trial, nw, oe, bg, pre), bg_autopull=bg, preload=pre, feed=feed)
        n_sym += 32 * nw
    info('60 random frames (1..24 words, %d symbols total), preload 1..8 words, CPU polls '
         'the FIFO every 1..4096 cycles, instruction-level and background autopull, '
         'push-pull and oe: every cycle matches the spec' % n_sym)

    # --- frame end / re-arm for the next frame ---
    for oe in (False, True):
        fw = [rng.getrandbits(32) | 1 for _ in range(3)]
        sm, load, lv = tx_run(prog, fw, oe)
        check(lv[-1][2] and sm.pc == 0 and sm.osr_cnt == 32 and sm.delay == 0,
              'tx: end state not stalled at OUT with empty OSR')
        # (a) caller's sequence: disable, restart, clkdiv restart, jmp offset, preload, enable
        fw2 = [rng.getrandbits(32) | 1 for _ in range(2)]
        sm.restart()
        sm.exec_untimed(0x0000)
        sm.txstall = False
        for w in fw2:
            sm.push_tx(w)
        base, sm.executed, load2 = sm.tick, [], []
        for n in range(64 * TX_HALF + 100):
            sm.step(Wave(0), n)
            load2.append(sm.pindirs_out if oe else sm.pins_out)
        syms2 = tx_symbols(fw2)
        check(all(load2[t] == tx_expected(syms2, lead, t) for t in range(len(load2))),
              'tx oe=%d: second frame after restart differs from spec' % oe)
        check(sm.txstall and sm.executed[0] == (base, 0), 'tx: second frame start/stall')
        # (b) without restart: just queue the next frame into the stalled SM
        sm2, load3, lv3 = tx_run(prog, [0xFFFFFFFF], oe)
        sm2.push_tx(0x5)
        t0 = len(load3)
        for n in range(TX_HALF * 32 + 10):
            sm2.step(Wave(0), t0 + n)
            load3.append(sm2.pindirs_out if oe else sm2.pins_out)
        check(load3[t0:].index(1) == lead, 'tx oe=%d: re-feeding a stalled SM: LEAD %d != %d'
              % (oe, load3[t0:].index(1), lead))
    info('frame end: stall from cycle 61 of the last symbol (load off, PC = start, OSR '
         'empty, TXSTALL set); next frame via restart+jmp or by simply refilling the stalled '
         'SM starts with the same LEAD')

    # --- underrun mid-frame: stall at load off, frame stretched, resumes cleanly ---
    for oe in (False, True):
        for gap in (1, 5, 64, 1000):
            fw = [0xFFFFFFFF, 0xFFFFFFFF]

            def feed(sm, t, queue, gap=gap):
                if t >= lead + 32 * TX_HALF - 3 + gap and queue:
                    sm.push_tx(queue.pop(0))
            sm, load, lv = tx_run(prog, fw, oe, preload=1, feed=feed, extra=300 + gap)
            t_out = lead + 32 * TX_HALF - 3          # OUT of symbol 32 would be here
            stall = [t for t, l in enumerate(lv) if l[2]]
            check(stall[:gap] == list(range(t_out, t_out + gap))
                  and all(load[t] == 0 for t in range(t_out - 5, t_out + gap)),
                  'tx underrun gap=%d oe=%d: not stalled with load off' % (gap, oe))
            syms = tx_symbols(fw)
            check(all(load[t] == tx_expected(syms, lead, t) for t in range(t_out))
                  and all(load[t] == tx_expected(syms, lead + gap, t)
                          for t in range(t_out + gap, len(load))),
                  'tx underrun gap=%d oe=%d: waveform not the spec stretched by the gap' % (gap, oe))
    info('underrun: the SM stalls at the OUT (cycle 61, load off) and resumes the exact '
         'waveform, delayed by the gap, when the word arrives (frame stretched -> keep the '
         'FIFO fed)')


# =====================================================================
# rf_rx_env (FeliCa reader RX, docs/m2c-felica-design.md §5.1)
# =====================================================================
def env_run(prog, wave, ticks, g):
    """As rf_capture_env_start: X = RF_RX_ENV_X0, OSR = g, PC = idle (loaded
    outside of time), enable; tick 0 = the first `idle`.  RX FIFO drained
    every tick (DMA)."""
    sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=1,
               in_shift_right=True, push_thresh=32)
    sm.restart()
    sm.x, sm.osr = ENV_X0, g
    sm.exec_untimed(0x0000 | prog['offsets']['idle'])
    sm.tick = 0
    for t in range(ticks):
        sm.step(wave, t)
        sm.rx.clear()
    return sm


ENV_X0 = 0x7FFFFFFF
ENV_KIND = 0x80000000


def env_decode(sm, defs):
    """[(kind 1 START / 0 END, event time by the decoder formula, push tick)]."""
    t, out = 0, []
    for (w, tick, _, _) in sm.pushed:
        kind = 1 if w & defs['KIND_START'] else 0
        t += defs['COUNT_CYCLES'] * (w & defs['COUNT_MASK']) + \
            (defs['OFFSET_START'] if kind else defs['OFFSET_END'])
        out.append((kind, t, tick))
    return out


def env_truth(pulses):
    """pulses = [(rise, width)], sorted, non-overlapping -> Wave."""
    tog = []
    for r, w in pulses:
        tog += [r, r + w]
    return Wave(0, tog)


def env_check(prog, defs, pulses, runs, g, ticks, tag):
    """runs = [(first rise, last high clk)] of the expected runs."""
    sm = env_run(prog, env_truth(pulses), ticks, g)
    ev = env_decode(sm, defs)
    geff = 12 + 4 * g
    ok = check(sm.dropped == 0, 'env %s: FIFO drops' % tag)
    kinds = [k for k, _, _ in ev]
    ok &= check(kinds == [1, 0] * (len(kinds) // 2) and len(kinds) % 2 == 0,
                'env %s: words not START/END alternating: %s' % (tag, kinds[:12]))
    # exactness: the decoder's prefix sum IS the push tick - 2 (START) / + 3 (END)
    bad = [(i, k, t, p) for i, (k, t, p) in enumerate(ev) if t != (p - 2 if k else p + 3)]
    ok &= check(not bad, 'env %s: prefix sum != push-tick identity at %s' % (tag, bad[:3]))
    if not check(len(ev) == 2 * len(runs), 'env %s: %d words for %d runs' % (tag, len(ev), len(runs))):
        return False
    for j, (rise, last) in enumerate(runs):
        ts, te = ev[2 * j][1], ev[2 * j + 1][1]
        ok &= check(0 <= ts - rise <= 3, 'env %s run %d: START %d - rise %d = %d (want 0..3)'
                    % (tag, j, ts, rise, ts - rise))
        ok &= check(-3 <= te - geff - last <= 3, 'env %s run %d: END %d - G_eff %d - last high '
                    '%d = %d (want -3..3)' % (tag, j, te, geff, last, te - geff - last))
        if not ok:
            break
    return ok


def env_gen(rng, n_runs, intra, inter, width, t0=40):
    """Random pulse train: runs of pulses separated by intra-run lows drawn
    from intra(), runs separated by silences from inter(); pulse widths from
    width().  Returns (pulses, runs, end)."""
    pulses, runs, t = [], [], t0
    for _ in range(n_runs):
        rise = t
        for k in range(rng.randint(1, 40)):
            w = width()
            pulses.append((t, w))
            last = t + w - 1
            t += w + intra()
        t = last + 1 + inter()
        runs.append((rise, last))
    return pulses, runs, t


def test_env(prog, txt, pio0_others):
    print('== rf_rx_env ==')
    rng = random.Random(18092)
    n_ins = len(prog['words'])
    check(pio0_others + n_ins <= 32, 'env: PIO0 needs %d + %d > 32 instructions' % (pio0_others, n_ins))
    info('env program: %d instructions (as-built D-S3-2: contract said <= 12); PIO0 total with '
         'rf_rx_period + rf_status_pixel = %d of 32' % (n_ins, pio0_others + n_ins))
    defs = {}
    for k in ('COUNT_CYCLES', 'OFFSET_START', 'OFFSET_END', 'GAP_BASE_CYCLES', 'GAP_STEP_CYCLES'):
        defs[k] = tx_define(txt, 'RF_RX_ENV_' + k)
    import re
    for k in ('KIND_START', 'COUNT_MASK', 'X0'):
        m = re.search(r'^#define RF_RX_ENV_%s\s+(0x[0-9A-Fa-f]+)u' % k, txt, re.M)
        defs[k] = int(m.group(1), 16) if m else None
    check(defs == {'COUNT_CYCLES': 4, 'OFFSET_START': 0, 'OFFSET_END': 9, 'GAP_BASE_CYCLES': 12,
                   'GAP_STEP_CYCLES': 4, 'KIND_START': ENV_KIND, 'COUNT_MASK': 0x7FFFFFFF,
                   'X0': ENV_X0}, 'env: exported defines %s' % defs)
    check('idle' in prog['offsets'] and prog['offsets']['idle'] == prog['wrap_target'],
          'env: public idle must be the wrap target')
    check(tx_define(txt, 'RF_RX_ENV_CLKDIV') is None and 'RF_SYS_PER_FC' not in code_only(txt)
          and 'sm_config_set_clkdiv_int_frac8(&c, clkdiv, 0u);' in txt,
          'env: the divider must be the init parameter (integer), not fixed in the header')
    check(ratio_define('RF_RX_ENV_CLKDIV', RATIO) == 1, 'env: rf_ratio.h RF_RX_ENV_CLKDIV != 1')
    # no pin writes, no blocking push, no autopull use
    for i, w in enumerate(prog['words']):
        op = w >> 13
        check(not (op == 3 or op == 7 or (op == 5 and (w >> 5) & 7 in (0, 4))),
              'env: pin/out/set instruction at %d' % i)
        check(not (op == 4 and not (w & 0x80) and (w & 0x20)), 'env: blocking push at %d' % i)
        check(not (op == 4 and (w & 0x80)), 'env: PULL inside the program at %d' % i)

    # gap counts (rf_rx_env_gap_counts, mirrored) over the contract range at this ratio
    def gap_counts(gc):
        return 0 if gc <= 12 else (gc - 12 + 2) // 4
    worst = max(abs(12 + 4 * gap_counts(gc) - gc) for gc in range(2 * RATIO, 64 * RATIO + 1))
    check(worst <= 2, 'env: |G_eff - G| = %d > 2 over 2..64/fc' % worst)
    m = re.search(r'return \(gap_cyc - RF_RX_ENV_GAP_BASE_CYCLES \+ RF_RX_ENV_GAP_STEP_CYCLES / 2u\) /\s*'
                  r'RF_RX_ENV_GAP_STEP_CYCLES;', txt)
    check(m is not None, 'env: rf_rx_env_gap_counts() formula differs from the one mirrored here')

    # ---- edge-dense: carrier pulses every RATIO clk (comparator just below the
    #      idle peak: short high pulses), FeliCa-like runs of 32/64/fc and
    #      modulated (quiet) halves of 32/64/fc, G = 4/fc ----
    n_runs = 0
    for gap_fc in (2, 4, 8):
        g = gap_counts(gap_fc * RATIO)
        geff = 12 + 4 * g
        for w in sorted({2, 3, RATIO // 2, RATIO - 1}):
            if RATIO - w > geff - 10:
                continue
            for trial in range(6):
                pulses, runs, t = [], [], 40 + trial
                for r in range(8):
                    nper = rng.choice([32, 64]) if r else rng.randint(1, 64)
                    rise = t
                    for k in range(nper):
                        jit = rng.randint(-1, 1) if 0 < k < nper - 1 and w <= RATIO - 3 else 0
                        pulses.append((t + jit, w))
                        last = t + jit + w - 1
                        t += RATIO
                    t = last + 1 + max(geff + 6, rng.choice([32, 64]) * RATIO - RATIO + w)
                    runs.append((rise, last))
                env_check(prog, defs, pulses, runs, g, t + geff + 40,
                          'dense gap %d/fc w=%d #%d' % (gap_fc, w, trial))
                n_runs += len(runs)
    info('edge-dense: %d runs (carrier pulse every %d clk, widths 2..%d, +-1 jitter), G = '
         '2/4/8 fc: START 0..3 after the rise, END - G_eff within +-3 of the last high clk'
         % (n_runs, RATIO, RATIO - 1))

    # ---- sparse: random pulses (2..9 clk) with intra-run lows up to G_eff - 10
    #      and silences from G_eff + 6, over the contract gap range ----
    n_runs = 0
    for gap_fc in (2, 3, 5, 16, 64):
        g = gap_counts(gap_fc * RATIO)
        geff = 12 + 4 * g
        for trial in range(8 if gap_fc < 16 else 3):
            pulses, runs, end = env_gen(
                rng, rng.randint(1, 10),
                intra=lambda: rng.choice([1, 2, 3, rng.randint(1, max(1, geff - 10)), geff - 10]),
                inter=lambda: rng.choice([geff + 6, geff + 7, rng.randint(geff + 6, 3 * geff + 50)]),
                width=lambda: rng.choice([2, 2, 3, rng.randint(2, 9)]),
                t0=rng.randint(0, 9))
            env_check(prog, defs, pulses, runs, g, end + 50, 'sparse gap %d/fc #%d' % (gap_fc, trial))
            n_runs += len(runs)
    info('sparse: %d runs, gaps 2..64/fc, pulse widths 2..9, intra-run lows 1..G_eff-10, '
         'silences >= G_eff+6: all claims hold' % n_runs)

    # ---- silence thresholds: < G_eff - 9 never splits, > G_eff always splits ----
    for g in sorted({0, 1, 2, gap_counts(2 * RATIO), gap_counts(4 * RATIO)}):
        geff = 12 + 4 * g
        merged, split = [], []
        for L in range(1, geff + 4):
            for ph in range(4):
                for w in (2, 3):
                    a = 40 + ph
                    sm = env_run(prog, env_truth([(a, w), (a + w + L, w)]), a + 2 * w + L + geff + 60, g)
                    (merged if len(sm.pushed) == 2 else split).append(L)
        check(max(merged) < geff + 1 and min(split) >= geff - 9,
              'env g=%d G_eff=%d: merged up to L=%d, split from L=%d' % (g, geff, max(merged), min(split)))
        info('g=%d (G_eff %d): silences up to %d clk merged, from %d clk split (phase/width '
             'dependent in between)' % (g, geff, max(merged), min(split)))

    # ---- a 2-clk pulse is caught: alone in idle at every phase, and as the
    #      last activity of a run (extends it) ----
    g = gap_counts(4 * RATIO)
    geff = 12 + 4 * g
    for ph in range(8):
        r0 = 100 + ph
        env_check(prog, defs, [(r0, 2)], [(r0, r0 + 1)], g, r0 + geff + 60, '2-clk idle ph %d' % ph)
    for L in range(2, geff - 9):
        base = [(40 + RATIO * k, 3) for k in range(10)]
        lastb = base[-1][0] + 2
        p2 = lastb + 1 + L
        env_check(prog, defs, base + [(p2, 2)], [(40, p2 + 1)], g, p2 + geff + 60,
                  '2-clk in run L=%d' % L)
    seen1 = sum(1 for ph in range(8)
                if len(env_run(prog, env_truth([(100 + ph, 1)]), 200 + geff, g).pushed) == 2)
    info('2-clk pulse: caught at all 8 phases in idle and as a run extension after every low '
         '2..G_eff-10; a 1-clk pulse is caught at %d of 8 phases (sample every 2 clk)' % seen1)

    # ---- long capture: prefix sums stay exact over many words ----
    pulses, runs, end = env_gen(rng, 300, intra=lambda: rng.randint(1, geff - 10),
                                inter=lambda: rng.randint(geff + 6, 4 * geff),
                                width=lambda: rng.randint(2, 5))
    env_check(prog, defs, pulses, runs, g, end + 50, 'long capture (600 words)')
    info('long capture: 600 words over %d clk, decoder prefix sums exact' % end)


# =====================================================================
# rf_tx_felica (FeliCa tag TX, docs/m2c-felica-design.md §7.2)
# =====================================================================
FEL_HALF = 32


def fel_oe_patch(words):
    """rf_tx_felica_add(oe_mode=true): OUT PINS -> OUT PINDIRS."""
    return [(w | 0x0080) if (w & 0xE0E0) == 0x6000 else w for w in words]


def fel_run(prog, words, oe, ticks, **kw):
    p = dict(prog)
    if oe:
        p['words'] = fel_oe_patch(prog['words'])
    sm, lv = run_tx(p, words, ticks, pindirs0=0 if oe else 1, **kw)
    load = [(d if oe else v) & 1 for (v, d, _, _) in lv]
    other = [(v if oe else d) & 1 for (v, d, _, _) in lv]
    return sm, load, other, lv


def fel_check_frame(prog, words, oe, lead, tag, extra=200, **kw):
    """Half k = bit k (LSB first) for SM cycles [lead + 32k, lead + 32k + 32);
    after the last word the SM stalls at the OUT holding the last half."""
    syms = tx_symbols(words)
    n = len(syms)
    ticks = kw.pop('ticks', None) or (lead + n * FEL_HALF + extra)
    sm, load, other, lv = fel_run(prog, words, oe, ticks, **kw)
    exp = [0] * lead + [syms[min((t - lead) // FEL_HALF, n - 1)] for t in range(lead, ticks)]
    bad = next((t for t in range(ticks) if load[t] != exp[t]), None)
    ok = check(bad is None, 'felica %s: tick %s load %s, spec %s'
               % (tag, bad, None if bad is None else load[bad], None if bad is None else exp[bad]))
    ok &= check(all(o == (0 if oe else 1) for o in other),
                'felica %s: %s changed' % (tag, 'pin value' if oe else 'pindir'))
    outs = [t for (t, pc) in sm.executed if pc == 0]
    ok &= check(outs == [lead + FEL_HALF * k for k in range(n)],
                'felica %s: OUT ticks not on the 32-cycle grid' % tag)
    st = [t for t, l in enumerate(lv) if l[2]]
    t_st = lead + FEL_HALF * n
    ok &= check(st and st[0] == t_st and st == list(range(t_st, ticks)),
                'felica %s: stall ticks %s.. expected from %d' % (tag, st[:3], t_st))
    ok &= check(sm.txstall and not sm.tx and [w for w, _ in sm.pulled] == list(words),
                'felica %s: TXSTALL / FIFO / pulled words' % tag)
    return ok


# =====================================================================
# rf_capture_env_start load sequence (src/hal/capture.c, §15 D-S3-3)
# =====================================================================
ENV_START_STMTS = (
    'pio_sm_set_enabled(rp, sm, false);',
    'pio_sm_restart(rp, sm);',
    'const uint32_t sc = rp->sm[sm].shiftctrl;',
    'rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;',
    'rp->sm[sm].shiftctrl = sc;',
    'rp->txf[sm] = RF_RX_ENV_X0;',
    'rp->txf[sm] = rf_rx_env_gap_counts(gap_cyc);',
    'pio_sm_exec(rp, sm, s_env_pull);',
    'pio_sm_exec(rp, sm, s_env_mov_x);',
    'pio_sm_exec(rp, sm, s_env_jmp);',
)


def env_start_body(cap_txt):
    """Statements of rf_capture_env_start() from the disable to the DMA set-up
    (exclusive), comments stripped, one per list entry."""
    import re
    m = re.search(r'bool __time_critical_func\(rf_capture_env_start\)\([^)]*\)\s*\{(.*?)\n\}',
                  code_only(cap_txt), re.S)
    if not m:
        return None
    body = m.group(1)
    a = body.find('pio_sm_set_enabled(rp, sm, false);')
    b = body.find('dma_channel_configure(')
    if a < 0 or b < 0:
        return None
    return [' '.join(x.split()) + ';' for x in body[a:b].split(';') if x.strip()]


def env_encodings(cap_txt, prog):
    """The exec'd words capture.c builds in rf_capture_init (pico-sdk encoders
    re-encoded here): s_env_pull, s_env_mov_x, s_env_jmp."""
    import re
    t = code_only(cap_txt)
    out = {}
    m = re.search(r's_env_pull = pio_encode_pull\((true|false), (true|false)\);', t)
    if m:   # pio_encode_pull(if_empty, block): 0x8080 | ifempty << 6 | block << 5
        out['s_env_pull'] = 0x8080 | (0x40 if m.group(1) == 'true' else 0) | \
            (0x20 if m.group(2) == 'true' else 0)
    m = re.search(r's_env_mov_x = pio_encode_mov\(pio_(\w+), pio_(\w+)\);', t)
    regs = {'pins': 0, 'x': 1, 'y': 2, 'null': 3, 'exec': 4, 'pc': 5, 'isr': 6, 'osr': 7}
    if m and m.group(1) in regs and m.group(2) in regs:
        out['s_env_mov_x'] = 0xA000 | regs[m.group(1)] << 5 | regs[m.group(2)]
    m = re.search(r's_env_jmp = pio_encode_jmp\(\(uint\)off \+ rf_rx_env_offset_(\w+)\);', t)
    if m and m.group(1) in prog['offsets']:
        out['s_env_jmp'] = prog['offsets'][m.group(1)]   # program loaded at offset 0 here
    return out


def env_interpret(stmts, enc, sm, g, prior_joined=True):
    """Run the load statements on sm (a PioSM; FIFO model: join flag, TX FIFO
    4 deep unjoined / no storage when RX-joined, any join change flushes both
    FIFOs).  Returns (ok, why)."""
    st = {'enabled': True, 'joined': prior_joined, 'sc': None, 'txover': 0}

    def set_join(j):
        if j != st['joined']:
            sm.tx, sm.rx = [], []          # FJOIN change flushes both FIFOs
        st['joined'] = j
        sm.tx_depth = 0 if j else 4

    sm.tx_depth = 0 if prior_joined else 4
    for x in stmts:
        if x == 'pio_sm_set_enabled(rp, sm, false);':
            st['enabled'] = False
        elif x == 'pio_sm_restart(rp, sm);':
            sm.restart()
        elif x == 'const uint32_t sc = rp->sm[sm].shiftctrl;':
            st['sc'] = st['joined']
        elif x == 'rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;':
            if st['sc'] is None:
                return False, 'shiftctrl used before it was read'
            set_join(False)
        elif x == 'rp->sm[sm].shiftctrl = sc;':
            if st['sc'] is None:
                return False, 'shiftctrl used before it was read'
            set_join(st['sc'])
        elif x.startswith('rp->txf[sm] = '):
            v = ENV_X0 if x == 'rp->txf[sm] = RF_RX_ENV_X0;' else g
            if not sm.push_tx(v):
                st['txover'] += 1
        elif x.startswith('pio_sm_exec(rp, sm, '):
            name = x[len('pio_sm_exec(rp, sm, '):-2]
            if name not in enc:
                return False, 'exec of unknown word %s' % name
            if st['enabled']:
                return False, 'exec while the SM runs'
            try:
                sm.exec_untimed(enc[name])
            except ExecStall as e:
                return False, str(e)
        else:
            return False, 'statement not modelled: %r' % x
    if st['txover']:
        return False, '%d TX FIFO put(s) dropped (no storage / full)' % st['txover']
    if st['enabled']:
        return False, 'SM never disabled'
    return True, ''


def env_loaded_sm(prog, stmts, enc, g, rng):
    """A PioSM in a random prior state (old X/Y/OSR/ISR, stale RX words,
    joined RX as rf_rx_env_program_init leaves it), then the load sequence."""
    sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=1,
               in_shift_right=True, push_thresh=32)
    sm.x, sm.y = rng.getrandbits(32), rng.getrandbits(32)
    sm.osr, sm.isr = rng.getrandbits(32), rng.getrandbits(32)
    sm.osr_cnt, sm.isr_cnt = rng.randint(0, 32), rng.randint(0, 31)
    sm.pc = rng.randrange(len(prog['words']))
    sm.rx = [rng.getrandbits(32) for _ in range(rng.randint(0, 8))]
    ok, why = env_interpret(stmts, enc, sm, g)
    return sm, ok, why


def env_load_state_ok(sm, prog, g):
    return (sm.x == ENV_X0 and sm.osr == g and sm.pc == prog['offsets']['idle'] and
            not sm.tx and not sm.rx and sm.tx_depth == 0)


def test_env_load(prog):
    print('== rf_capture_env_start load sequence (D-S3-3) ==')
    cap = open(os.path.join(FW, 'src', 'hal', 'capture.c')).read()
    stmts = env_start_body(cap)
    if not check(stmts is not None, 'env load: rf_capture_env_start body not found in capture.c'):
        return
    unknown = [x for x in stmts if x not in ENV_START_STMTS]
    check(not unknown, 'env load: statements this model does not know: %s' % unknown)
    enc = env_encodings(cap, prog)
    check(enc == {'s_env_pull': 0x80A0, 's_env_mov_x': 0xA027, 's_env_jmp': prog['offsets']['idle']},
          'env load: exec words %s (want pull block 0x80A0, mov x, osr 0xA027, jmp idle)' % enc)
    rng = random.Random(3303)

    def gap_counts(gc):
        return 0 if gc <= 12 else (gc - 12 + 2) // 4
    gaps = sorted({gap_counts(f * RATIO) for f in (2, 4, 8, 64)} | {0, 1})
    n = 0
    for g in gaps:
        geff = 12 + 4 * g
        for trial in range(4):
            sm, ok, why = env_loaded_sm(prog, stmts, enc, g, rng)
            if not check(ok, 'env load g=%d: %s' % (g, why)):
                continue
            check(env_load_state_ok(sm, prog, g),
                  'env load g=%d: X=%08x OSR=%08x PC=%d tx=%s rx=%d words (want X0, g, idle, empty)'
                  % (g, sm.x, sm.osr, sm.pc, sm.tx, len(sm.rx)))
            # then the meter, against the reference start (env_run: X0 / g set directly)
            pulses, t = [], 40 + trial
            for r in range(4):
                for k in range(rng.randint(3, 40)):
                    pulses.append((t, 2))
                    t += RATIO
                t += geff + 6 + rng.randint(0, 3 * geff)
            wave = env_truth(pulses)
            ticks = t + geff + 40
            sm.tick = 0
            for c in range(ticks):
                sm.step(wave, c)
                sm.rx.clear()
            ref = env_run(prog, wave, ticks, g)
            got = [w for (w, _, _, _) in sm.pushed]
            want = [w for (w, _, _, _) in ref.pushed]
            # 4 runs; with G_eff < the carrier period (g 0 / 1) every pulse is a run of its own
            check(got == want and len(got) >= 8 and len(got) % 2 == 0,
                  'env load g=%d #%d: words after the load sequence differ from the reference '
                  'start (%d vs %d words)' % (g, trial, len(got), len(want)))
            if got:
                check(got[0] & ENV_KIND, 'env load g=%d: first word not a START (X0 kind bit)' % g)
            n += 1
    info('load sequence: %d statements of capture.c interpreted, %d random prior states x %d gap '
         'counts: X = RF_RX_ENV_X0, OSR = g, PC = idle, FIFOs empty, words = the reference start'
         % (len(stmts), n // len(gaps), len(gaps)))

    # mutations of the sequence must be caught (a stall, a dropped put, or a wrong state)
    def drop(i):
        return [x for x in stmts if x != i]

    def swap(a, b):
        out = list(stmts)
        ia, ib = out.index(a), out.index(b)
        out[ia], out[ib] = out[ib], out[ia]
        return out
    unjoin = 'rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;'
    rejoin = 'rp->sm[sm].shiftctrl = sc;'
    put_x, put_g = 'rp->txf[sm] = RF_RX_ENV_X0;', 'rp->txf[sm] = rf_rx_env_gap_counts(gap_cyc);'
    movx = 'pio_sm_exec(rp, sm, s_env_mov_x);'
    pull = 'pio_sm_exec(rp, sm, s_env_pull);'
    i_pull2 = len(stmts) - 1 - stmts[::-1].index(pull) if pull in stmts else -1
    muts = {
        'no unjoin': drop(unjoin),
        'no rejoin': drop(rejoin),
        'puts swapped': swap(put_x, put_g),
        'no second pull': [x for i, x in enumerate(stmts) if i != i_pull2],
        'mov x before the first pull': swap(movx, pull),
        'no jmp idle': drop('pio_sm_exec(rp, sm, s_env_jmp);'),
        'rejoin before the pulls': [x for x in stmts if x != rejoin][:stmts.index(put_g)] +
        [rejoin] + [x for x in stmts if x != rejoin][stmts.index(put_g):],
    }
    for name, m in muts.items():
        caught = 0
        for trial in range(4):
            sm, ok, _ = env_loaded_sm(prog, m, enc, 7, random.Random(trial))
            caught += (not ok) or not env_load_state_ok(sm, prog, 7)
        check(caught == 4, 'env load mutation "%s" not caught (%d of 4 trials)' % (name, caught))
    info('load sequence mutations caught: %s' % ', '.join(sorted(muts)))


def test_felica_tx(prog, txt, pio1_others):
    print('== rf_tx_felica ==')
    rng = random.Random(6319)
    words = prog['words']
    n_ins = len(words)
    check(n_ins == 1 and words == [0x7F01], 'felica: program %s, want [out pins, 1 [31]] = 0x7f01'
          % [hex(w) for w in words])
    check(pio1_others + n_ins <= 32, 'felica: PIO1 needs %d + %d > 32 instructions'
          % (pio1_others, n_ins))
    check(pio1_others + n_ins == PIO1_TOTAL, 'felica: PIO1 total %d, want %d'
          % (pio1_others + n_ins, PIO1_TOTAL))
    info('felica program: %d instruction; PIO1 total (rf_rx_pause + rf_tx_manchester + rf_ws2812 + '
         'rf_tx_chip + rf_tx_felica) = %d of 32' % (n_ins, pio1_others + n_ins))
    half = tx_define(txt, 'RF_TX_FELICA_HALF_CYCLES')
    lead = tx_define(txt, 'RF_TX_FELICA_LEAD_CYCLES')
    check(half == FEL_HALF, 'felica: RF_TX_FELICA_HALF_CYCLES = %s, want 32' % half)
    if not check(lead is not None, 'felica: RF_TX_FELICA_LEAD_CYCLES missing'):
        return
    check(lead == 0, 'felica: LEAD %d, want 0' % lead)
    check(tx_define(txt, 'RF_TX_FELICA_CLKDIV') is None and 'RF_SYS_PER_FC' not in code_only(txt)
          and 'sm_config_set_clkdiv_int_frac8(&c, clkdiv, 0u);' in txt,
          'felica: the divider must be the init parameter (integer)')
    check(ratio_define('RF_TX_FELICA_CLKDIV', RATIO) == RATIO,
          'felica: rf_ratio.h RF_TX_FELICA_CLKDIV != %d (1 SM cycle = 1/fc)' % RATIO)
    check('sm_config_set_set_pins(&c, pin, 1);' in txt and 'sm_config_set_out_pins(&c, pin, 1);' in txt,
          'felica: OUT and SET pins must both be the MOD pin (re-arm `set pins, 0`)')
    check('sm_config_set_out_shift(&c, true, true, 32);' in txt, 'felica: OUT shift right, autopull 32')
    p = fel_oe_patch(words)
    check(p == [0x7F81], 'felica: oe patch %s, want out pindirs, 1 [31] = 0x7f81' % [hex(w) for w in p])

    # first halves, LEAD
    for oe in (False, True):
        sm, load, _, _ = fel_run(prog, [0x1], oe, 100)
        check(load.index(1) == lead and load[lead + FEL_HALF] == 0,
              'felica oe=%d: first half not at LEAD' % oe)

    # fixed frames and every 8-half pattern across the word boundary, both modes
    fixed = [[0xFFFFFFFF], [0], [0x55555555], [0xAAAAAAAA], [0x80000000, 1], [0x7FFFFFFF, 0xFFFFFFFE],
             [1], [0x80000000], [0xFFFFFFFF, 0, 0xFFFFFFFF], [0x33333333, 0xCCCCCCCC, 0x0F0F0F0F]]
    for oe in (False, True):
        for fw in fixed:
            fel_check_frame(prog, fw, oe, lead, 'fixed %s oe=%d' % ([hex(w) for w in fw], oe))
    for pat in range(256):
        fel_check_frame(prog, [(pat & 0xF) << 28, pat >> 4], pat & 1 == 1, lead,
                        'boundary pat=%02x' % pat)
    # random streams, CPU feed timing, both autopull models
    n_sym = 0
    for trial in range(40):
        nw = rng.randint(1, 24)
        fw = [rng.getrandbits(32) for _ in range(nw)]
        state = {'next': rng.randint(0, 900)}
        r2 = random.Random(trial)

        def feed(sm, t, queue, state=state, r2=r2):
            if t >= state['next']:
                while queue and len(sm.tx) < sm.tx_depth:
                    sm.push_tx(queue.pop(0))
                state['next'] = t + r2.randint(1, 8 * 32 * FEL_HALF // 4)
        fel_check_frame(prog, fw, bool(trial & 1), lead, 'random #%d' % trial,
                        bg_autopull=bool(trial & 2), preload=rng.randint(1, 8),
                        feed=None if trial % 3 == 0 else feed)
        n_sym += 32 * nw
    info('felica: 10 fixed + 256 boundary + 40 random frames (%d halves), both modes, both '
         'autopull models: half k exactly SM cycles [32k, 32k+32), no gap at word boundaries, '
         'stall from 32n holding the last half' % n_sym)

    # stall holds the level: last half 1 -> stays 1 (load on) until re-armed
    for oe in (False, True):
        sm, load, _, lv = fel_run(prog, [0x80000000], oe, 32 * FEL_HALF + 500)
        check(all(load[t] == 1 for t in range(31 * FEL_HALF, len(load))) and lv[-1][2],
              'felica oe=%d: stall did not hold load on' % oe)
    # underrun at a word boundary: the last level is held for the gap, then the
    # exact stream resumes (stretched)
    for oe in (False, True):
        for gap in (1, 7, 64, 500):
            for b31 in (0, 1):
                fw = [0x0000FFFF | (b31 << 31), 0xFFFF0000]

                def feed(sm, t, queue, gap=gap):
                    if t >= lead + 32 * FEL_HALF + gap and queue:
                        sm.push_tx(queue.pop(0))
                sm, load, _, lv = fel_run(prog, fw, oe, lead + 64 * FEL_HALF + gap + 100,
                                          preload=1, feed=feed)
                t_out = lead + 32 * FEL_HALF
                syms = tx_symbols(fw)
                exp = []
                for t in range(len(load)):
                    if t < t_out:
                        exp.append(syms[(t - lead) // FEL_HALF])
                    elif t < t_out + gap:
                        exp.append(b31)
                    else:
                        exp.append(syms[min((t - lead - gap) // FEL_HALF, 63)])
                check(load == exp and [t for t, l in enumerate(lv) if l[2]][:gap] ==
                      list(range(t_out, t_out + gap)),
                      'felica underrun gap=%d b31=%d oe=%d: not held / not stretched' % (gap, b31, oe))
    info('felica underrun: the SM stalls at the OUT holding the last half (load ON if it was '
         'a 1: frames end with load-off tail halves, tag.c reports a mid-frame stall as '
         'RF_TIMEOUT) and resumes the exact stream, delayed by the gap')
    # re-feeding a stalled SM without re-arm: the next word starts with the same LEAD
    for oe in (False, True):
        sm, load, _, _ = fel_run(prog, [0], oe, 32 * FEL_HALF + 50)
        sm.push_tx(0x1)
        t0 = len(load)
        out = []
        for n in range(3 * FEL_HALF):
            sm.step(Wave(0), t0 + n)
            out.append((sm.pindirs_out if oe else sm.pins_out) & 1)
        check(out.index(1) == lead and out[FEL_HALF] == 0,
              'felica oe=%d: re-fed stalled SM: first half at %d' % (oe, out.index(1)))


# =====================================================================
# rf_tx_chip (ISO 14443B tag TX, docs/m2c-iso14b-design.md §7.2)
# =====================================================================
CHIP = 8               # SM cycles (= 1/fc) per chip
PIO1_TOTAL = 31        # rf_rx_pause 15 + rf_tx_manchester 10 + rf_ws2812 4 + rf_tx_felica 1 + rf_tx_chip 1


def chip_run(prog, words, oe, ticks, clkdiv=None, **kw):
    """clkdiv: RF_TX_CHIP_CLKDIV (= RATIO, 14B) by default; the 15693 section
    passes RF_TX_CHIP16_CLKDIV."""
    p = dict(prog)
    if oe:
        p['words'] = fel_oe_patch(prog['words'])
    sm, lv = run_tx(p, words, ticks, clkdiv=clkdiv or RATIO, pindirs0=0 if oe else 1, **kw)
    load = [(d if oe else v) & 1 for (v, d, _, _) in lv]
    other = [(v if oe else d) & 1 for (v, d, _, _) in lv]
    return sm, load, other, lv


def chip_check_frame(prog, words, oe, lead, tag, extra=40, **kw):
    """Chip k = bit k (LSB first) for SM cycles [lead + 8k, lead + 8k + 8); after
    the last word the SM stalls at the OUT holding the last chip."""
    syms = tx_symbols(words)
    n = len(syms)
    ticks = kw.pop('ticks', None) or (lead + n * CHIP + extra)
    sm, load, other, lv = chip_run(prog, words, oe, ticks, **kw)
    exp = [0] * lead + [syms[min((t - lead) // CHIP, n - 1)] for t in range(lead, ticks)]
    bad = next((t for t in range(ticks) if load[t] != exp[t]), None)
    ok = check(bad is None, 'chip %s: tick %s load %s, spec %s'
               % (tag, bad, None if bad is None else load[bad], None if bad is None else exp[bad]))
    ok &= check(all(o == (0 if oe else 1) for o in other),
                'chip %s: %s changed' % (tag, 'pin value' if oe else 'pindir'))
    outs = [t for (t, pc) in sm.executed if pc == 0]
    ok &= check(outs == [lead + CHIP * k for k in range(n)],
                'chip %s: OUT ticks not on the 8-cycle grid' % tag)
    st = [t for t, l in enumerate(lv) if l[2]]
    t_st = lead + CHIP * n
    ok &= check(st and st[0] == t_st and st == list(range(t_st, ticks)),
                'chip %s: stall ticks %s.. expected from %d' % (tag, st[:3], t_st))
    ok &= check(sm.txstall and not sm.tx and [w for w, _ in sm.pulled] == list(words),
                'chip %s: TXSTALL / FIFO / pulled words' % tag)
    return ok


def bpsk_chips(levels, tr1=192, tail=2):
    """Reference chip model of docs/m2c-iso14b-design.md §7.1 (independent of the
    S1 encoder): `levels` = logic level per etu (16 chips each) after `tr1`
    chips of logic 1; chip k (global index) = ((k & 1) == 0) ^ (bit == 0);
    `tail` load-off chips.  Returns (chips, etu start indices)."""
    bits = [1] * tr1 + [b for b in levels for _ in range(16)]
    chips = [(1 if (k & 1) == 0 else 0) ^ (1 if b == 0 else 0) for k, b in enumerate(bits)]
    return chips + [0] * tail


def pack_chips(chips):
    words = [0] * ((len(chips) + 31) // 32)
    for i, c in enumerate(chips):
        words[i >> 5] |= c << (i & 31)
    return words


def test_chip_tx(prog, txt, pio1_others):
    print('== rf_tx_chip ==')
    rng = random.Random(14443 * 2)
    words = prog['words']
    n_ins = len(words)
    check(n_ins == 1 and words == [0x6701], 'chip: program %s, want [out pins, 1 [7]] = 0x6701'
          % [hex(w) for w in words])
    check(pio1_others + n_ins <= 32, 'chip: PIO1 needs %d + %d > 32 instructions' % (pio1_others, n_ins))
    check(pio1_others + n_ins == PIO1_TOTAL, 'chip: PIO1 total %d, want %d' % (pio1_others + n_ins, PIO1_TOTAL))
    info('chip program: %d instruction; PIO1 total (rf_rx_pause + rf_tx_manchester + rf_ws2812 + '
         'rf_tx_felica + rf_tx_chip) = %d of 32' % (n_ins, pio1_others + n_ins))
    cyc = tx_define(txt, 'RF_TX_CHIP_CYCLES')
    lead = tx_define(txt, 'RF_TX_CHIP_LEAD_CYCLES')
    check(cyc == CHIP, 'chip: RF_TX_CHIP_CYCLES = %s, want 8' % cyc)
    if not check(lead is not None, 'chip: RF_TX_CHIP_LEAD_CYCLES missing'):
        return
    check(lead == 0, 'chip: LEAD %d, want 0' % lead)
    check(prog['wrap_target'] == 0 and prog['wrap'] == 0, 'chip: wrap 0..0')
    check(tx_define(txt, 'RF_TX_CHIP_CLKDIV') is None and 'RF_SYS_PER_FC' not in code_only(txt)
          and 'sm_config_set_clkdiv_int_frac8(&c, clkdiv, 0u);' in txt,
          'chip: the divider must be the init parameter (integer)')
    div = ratio_define('RF_TX_CHIP_CLKDIV', RATIO)
    check(div == RATIO, 'chip: rf_ratio.h RF_TX_CHIP_CLKDIV = %s, want %d (1 SM cycle = 1/fc)' % (div, RATIO))
    check(CHIP * div == 40 * TICK, 'chip: 8 SM cycles = %d clk_sys, want 40 tag ticks = %d clk_sys'
          % (CHIP * div, 40 * TICK))
    check('sm_config_set_set_pins(&c, pin, 1);' in txt and 'sm_config_set_out_pins(&c, pin, 1);' in txt,
          'chip: OUT and SET pins must both be the MOD pin (re-arm `set pins, 0`)')
    check('sm_config_set_out_shift(&c, true, true, 32);' in txt, 'chip: OUT shift right, autopull 32')
    check('sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);' in txt, 'chip: TX FIFO joined (8 deep)')
    p = fel_oe_patch(words)
    check(p == [0x6781], 'chip: oe patch %s, want out pindirs, 1 [7] = 0x6781' % [hex(w) for w in p])

    # first chips, LEAD; the system-cycle grid of the SM ticks (÷RATIO)
    for oe in (False, True):
        sm, load, _, _ = chip_run(prog, [0x1], oe, 40)
        check(load.index(1) == lead and load[lead + CHIP] == 0, 'chip oe=%d: first chip not at LEAD' % oe)
    fixed = [[0xFFFFFFFF], [0], [0x55555555], [0xAAAAAAAA], [0x80000000, 1], [0x7FFFFFFF, 0xFFFFFFFE],
             [1], [0x80000000], [0xFFFFFFFF, 0, 0xFFFFFFFF], [0x33333333, 0xCCCCCCCC, 0x0F0F0F0F]]
    for oe in (False, True):
        for fw in fixed:
            chip_check_frame(prog, fw, oe, lead, 'fixed %s oe=%d' % ([hex(w) for w in fw], oe))
    for pat in range(256):
        chip_check_frame(prog, [(pat & 0xF) << 28, pat >> 4], pat & 1 == 1, lead,
                         'boundary pat=%02x' % pat)
    # random streams; CPU feed at random moments (each refill <= 1 word time =
    # 256 SM cycles apart, so no underrun), both autopull models, preload 1..8
    n_sym = 0
    for trial in range(40):
        nw = rng.randint(1, 40)
        fw = [rng.getrandbits(32) for _ in range(nw)]
        state = {'next': rng.randint(0, 300)}
        r2 = random.Random(trial)

        def feed(sm, t, queue, state=state, r2=r2):
            if t >= state['next']:
                while queue and len(sm.tx) < sm.tx_depth:
                    sm.push_tx(queue.pop(0))
                state['next'] = t + r2.randint(1, 32 * CHIP)
        chip_check_frame(prog, fw, bool(trial & 1), lead, 'random #%d' % trial,
                         bg_autopull=bool(trial & 2), preload=rng.randint(1, 8),
                         feed=None if trial % 3 == 0 else feed)
        n_sym += 32 * nw
    info('chip: 10 fixed + 256 boundary + 40 random frames (%d chips), both modes, both autopull '
         'models: chip k exactly SM cycles [8k, 8k+8) (= %d clk_sys = 40 tag ticks each at ratio %d), '
         'no gap at word boundaries, stall from 8n holding the last chip' % (n_sym, CHIP * RATIO, RATIO))

    # BPSK: a reference 14B answer (TR1, SOF 10+2 etu, bytes, EOF 10 etu, tail) on the pin
    for trial in range(12):
        oe = bool(trial & 1)
        nbytes = rng.randint(1, 6)
        levels = [0] * rng.choice([10, 11]) + [1] * rng.choice([2, 3])
        for _ in range(nbytes):
            b = rng.getrandbits(8)
            levels += [0] + [(b >> i) & 1 for i in range(8)] + [1] + [1] * rng.choice([0, 1, 2])
        levels += [0] * rng.choice([10, 11])
        tr1 = rng.choice([160, 192, 400])
        chips = bpsk_chips(levels, tr1=tr1)
        fw = pack_chips(chips)
        n = len(chips)
        sm, load, _, _ = chip_run(prog, fw, oe, lead + n * CHIP + 4)
        load = load[lead:lead + n * CHIP]
        bits = [1] * tr1 + [b for b in levels for _ in range(16)]
        body = len(bits) * CHIP
        bad = []
        # subcarrier: period 16 cycles, 50 % duty, load on in the first half for logic 1
        for t in range(body):
            k = t // CHIP
            want = (1 if (k & 1) == 0 else 0) ^ (1 if bits[k] == 0 else 0)
            if load[t] != want:
                bad.append(t)
                break
        # phase reversals exactly at the logic-level changes (on the etu grid
        # after TR1): load(t) == load(t - 8) only at a reversal boundary
        flips = [t for t in range(CHIP, body) if t % CHIP == 0 and load[t] == load[t - CHIP]]
        want_flips = [k * CHIP for k in range(1, len(bits)) if bits[k] != bits[k - 1]]
        etu_ok = all((f // CHIP - tr1) % 16 == 0 for f in want_flips)
        check(not bad and flips == want_flips and etu_ok and all(v == 0 for v in load[body:]),
              'chip BPSK #%d oe=%d: waveform %s, flips %s vs %s' % (trial, oe, bad[:1], flips[:4], want_flips[:4]))
    info('chip BPSK: 12 reference 14B answers (TR1 160..400 chips, SOF 10/11 + 2/3 etu, 1..6 bytes, '
         'EGT 0..2 etu, EOF 10/11 etu, 2 tail chips): 16-cycle subcarrier, phase reversal exactly at '
         'every logic-level change (etu grid), load off after the frame')

    # stall holds the level; underrun stretches; re-feed restarts at LEAD
    for oe in (False, True):
        sm, load, _, lv = chip_run(prog, [0x80000000], oe, 32 * CHIP + 100)
        check(all(load[t] == 1 for t in range(31 * CHIP, len(load))) and lv[-1][2],
              'chip oe=%d: stall did not hold load on' % oe)
    for oe in (False, True):
        for gap in (1, 3, 8, 50):
            for b31 in (0, 1):
                fw = [0x0000FFFF | (b31 << 31), 0xFFFF0000]

                def feed(sm, t, queue, gap=gap):
                    if t >= lead + 32 * CHIP + gap and queue:
                        sm.push_tx(queue.pop(0))
                sm, load, _, lv = chip_run(prog, fw, oe, lead + 64 * CHIP + gap + 30, preload=1, feed=feed)
                t_out = lead + 32 * CHIP
                syms = tx_symbols(fw)
                exp = []
                for t in range(len(load)):
                    if t < t_out:
                        exp.append(syms[(t - lead) // CHIP])
                    elif t < t_out + gap:
                        exp.append(b31)
                    else:
                        exp.append(syms[min((t - lead - gap) // CHIP, 63)])
                check(load == exp and [t for t, l in enumerate(lv) if l[2]][:gap] ==
                      list(range(t_out, t_out + gap)),
                      'chip underrun gap=%d b31=%d oe=%d: not held / not stretched' % (gap, b31, oe))
    for oe in (False, True):
        sm, load, _, _ = chip_run(prog, [0], oe, 32 * CHIP + 20)
        sm.push_tx(0x1)
        t0 = len(load)
        out = []
        for n in range(3 * CHIP):
            sm.step(Wave(0), (t0 + n) * RATIO)
            out.append((sm.pindirs_out if oe else sm.pins_out) & 1)
        check(out.index(1) == lead and out[CHIP] == 0,
              'chip oe=%d: re-fed stalled SM: first chip at %d' % (oe, out.index(1)))
    info('chip underrun: the SM stalls at the OUT holding the last chip (frames end with load-off '
         'tail chips; tag.c reports a mid-frame stall as RF_TIMEOUT) and resumes the exact stream, '
         'delayed by the gap; a re-fed stalled SM starts at LEAD')


# =====================================================================
# rf_rx_env as the ISO 14443B tag meter (PIO0 SM2, docs/m2c-iso14b-design.md §6.1)
# =====================================================================
TAG_ENV_GAP_TICKS = 80     # ISO14B_TAG_ENV_GAP_TICKS (16/fc)
ETU_TICKS = 640            # 128/fc


def tag_env_run(prog, wave, ticks, g, start, sm=None):
    """The meter at ÷TICK (one SM cycle = one tag tick); tick n samples the pin at
    system cycle start + n*TICK (start = the divider phase against the trace);
    tick 0 = the first `idle`.  RX FIFO drained every tick."""
    if sm is None:
        sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=TICK,
                   in_shift_right=True, push_thresh=32)
        sm.restart()
        sm.x, sm.osr = ENV_X0, g
        sm.exec_untimed(0x0000 | prog['offsets']['idle'])
    sm.tick = 0
    for n in range(ticks):
        sm.step(wave, start + n * TICK)
        sm.rx.clear()
    return sm


def nrz_frame(rng, t0, nbytes, etu_clk):
    """14B PCD frame (logic 0 = low) as level segments in clk_sys from t0:
    SOF 10..11 etu low + 2..3 etu high, chars (start 0, 8 data LSB first, stop
    1), EGT 0..6 etu (1), EOF 10..11 etu low; each edge jittered by +-2 clk.
    Returns the list of (fall, rise) low intervals in clk_sys."""
    lv = [0] * rng.choice([10, 11]) + [1] * rng.choice([2, 3])
    for _ in range(nbytes):
        b = rng.getrandbits(8)
        lv += [0] + [(b >> i) & 1 for i in range(8)] + [1] + [1] * rng.choice([0, 0, 1, 3, 6])
    lv += [0] * rng.choice([10, 11])
    lows, t, i = [], t0, 0
    while i < len(lv):
        j = i
        while j < len(lv) and lv[j] == lv[i]:
            j += 1
        if lv[i] == 0:
            lows.append([t + i * etu_clk, t + j * etu_clk])
        i = j
    for lo in lows:
        lo[0] += rng.randint(-2, 2)
        lo[1] += rng.randint(-2, 2)
    return [tuple(x) for x in lows], t0 + len(lv) * etu_clk


def tag_env_truth(lows, start, end_cyc):
    """Expected runs (pin high stretches, initial level high) in ticks of the
    sampling grid: (first high sample tick, last high sample tick or None)."""
    def first_tick_at_or_after(c):
        return max(0, -(-(c - start) // TICK))
    runs = []
    cur = 0                                   # high from tick 0 (field on)
    for f, r in lows:
        tf = first_tick_at_or_after(f)        # first low sample
        tr = first_tick_at_or_after(r)        # first high sample after the low
        runs.append((cur, tf - 1))
        cur = tr
    runs.append((cur, None))
    return runs


def test_tag_env(prog, txt):
    print('== rf_rx_env as the 14B tag meter (÷%d) ==' % TICK)
    rng = random.Random(144432)
    div = ratio_define('RF_TAG_ENV_CLKDIV', RATIO)
    check(div == TICK and div == ratio_define('RF_TAG_TIMEBASE_DIV', RATIO),
          'tag env: rf_ratio.h RF_TAG_ENV_CLKDIV = %s, want %d (= the time base: 1 SM cycle = 1 tag tick)'
          % (div, TICK))
    check('static inline bool rf_rx_env_program_init_nopad(' in txt, 'tag env: no-pad init helper missing')
    m = __import__('re').search(r'rf_rx_env_program_init_nopad\(.*?\n\}', txt, __import__('re').S)
    body = m.group(0) if m else ''
    check(m is not None and 'pio_gpio_init' not in body and 'gpio_pull' not in body and
          'pindirs' not in body and 'sm_config_set_clkdiv_int_frac8(&c, clkdiv, 0u);' in body,
          'tag env: rf_rx_env_program_init_nopad must not touch the pad / pull / pindirs')

    def gap_counts(gc):
        return 0 if gc <= 12 else (gc - 12 + 2) // 4
    g = gap_counts(TAG_ENV_GAP_TICKS)
    geff = 12 + 4 * g
    check(g == 17 and geff == 80, 'tag env: G 80 ticks -> g %d, G_eff %d (want 17, 80)' % (g, geff))
    defs = {'COUNT_CYCLES': 4, 'OFFSET_START': 0, 'OFFSET_END': 9, 'KIND_START': ENV_KIND,
            'COUNT_MASK': 0x7FFFFFFF}
    etu_clk = 128 * RATIO
    n_frames = n_runs = 0
    worst = [99, -99, 99, -99, 99, -99]
    for trial in range(30):
        start = rng.randrange(TICK)             # divider phase vs the trace
        lows, t = [], 300 + rng.randrange(50)
        for f in range(rng.randint(1, 3)):
            fl, t = nrz_frame(rng, t, rng.randint(1, 4), etu_clk)
            lows += fl
            t += rng.choice([20, 40, 200]) * TICK * 5 + rng.randrange(17)
            n_frames += 1
        # short dips (< G_eff - 9 ticks) inside a high stretch never end a run:
        # model them as extra lows that must merge (removed from the truth)
        dips = []
        highs = [(lows[i][1], lows[i + 1][0]) for i in range(len(lows) - 1)]
        for (a, b) in highs:
            if b - a > (geff + 40) * TICK and rng.random() < 0.5:
                d0 = a + rng.randrange(10, b - a - (geff + 20) * TICK)
                dips.append((d0, d0 + rng.randint(1, (geff - 10) * TICK)))
        end = t + 2 * geff * TICK
        tog = sorted([x for lo in lows for x in lo] + [x for d in dips for x in d])
        wave = Wave(1, tog)
        ticks = (end - start) // TICK
        sm = tag_env_run(prog, wave, ticks, g, start)
        ev = env_decode(sm, defs)
        ok = check(sm.dropped == 0, 'tag env #%d: FIFO drops' % trial)
        bad = [(i, k, tt, pp) for i, (k, tt, pp) in enumerate(ev) if tt != (pp - 2 if k else pp + 3)]
        ok &= check(not bad, 'tag env #%d: prefix sum != push-tick identity at %s' % (trial, bad[:3]))
        runs = tag_env_truth(lows, start, end)
        kinds = [k for k, _, _ in ev]
        ok &= check(kinds == ([1, 0] * len(runs))[:2 * len(runs) - 1],
                    'tag env #%d: %d words %s for %d runs (want START/END alternating, last run open)'
                    % (trial, len(kinds), kinds[:8], len(runs)))
        if not ok:
            continue
        for j, (rs, last) in enumerate(runs):
            ts = ev[2 * j][1]
            d = ts - rs
            worst[0], worst[1] = min(worst[0], d), max(worst[1], d)
            ok &= check(0 <= d <= 3, 'tag env #%d run %d: START %d - first high sample %d = %d (want 0..3)'
                        % (trial, j, ts, rs, d))
            if last is None:
                continue
            te = ev[2 * j + 1][1]
            d2 = te - geff - last
            d3 = te - geff - (last + 1)
            worst[2], worst[3] = min(worst[2], d2), max(worst[3], d2)
            worst[4], worst[5] = min(worst[4], d3), max(worst[5], d3)
            ok &= check(-3 <= d2 <= 3, 'tag env #%d run %d: END %d - G_eff - last high sample %d = %d '
                        '(want -3..3)' % (trial, j, te, last, d2))
            ok &= check(-4 <= d3 <= 2, 'tag env #%d run %d: END %d - G_eff - fall (first low sample) '
                        '%d = %d (want -4..2)' % (trial, j, te, last + 1, d3))
            if not ok:
                break
        n_runs += len(runs)
    info('tag env (÷%d): %d frames, %d runs (random divider phase, +-2 clk edge jitter, dips up to '
         'G_eff - 10 ticks merged): START - first high sample %d..%d ticks; END - G_eff - last high '
         'sample %d..%d, - first low sample (the fall) %d..%d ticks; in clk_sys the sampling adds '
         '0..%d' % (TICK, n_frames, n_runs, worst[0], worst[1], worst[2], worst[3], worst[4], worst[5],
                    TICK - 1))

    # silence thresholds in ticks at this divider: a dip < G_eff - 9 ticks never
    # splits, one > G_eff always does
    merged, split = [], []
    for L in range(geff - 16, geff + 4):
        for ph in range(TICK):
            for pre in (40, 41, 43):
                a = pre * TICK + ph
                wave = Wave(1, [a, a + L * TICK])
                sm = tag_env_run(prog, wave, pre + L + geff + 60, g, 0)
                (merged if len(sm.pushed) == 1 else split).append(L)
    check(max(merged) < geff + 1 and min(split) >= geff - 9,
          'tag env: dips merged up to %d ticks, split from %d (G_eff %d)' % (max(merged), min(split), geff))
    info('tag env: dips up to %d ticks merged, from %d ticks split (G_eff %d; a PCD ASK low is >= 1 etu '
         '= 640 ticks)' % (max(merged), min(split), geff))


# rf_tag_env_rx_start (src/hal/tag.c) statement -> the capture.c form env_interpret knows
TAG_ENV_START_MAP = {
    'hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM));': 'pio_sm_set_enabled(rp, sm, false);',
    'hw_set_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_RESTART_LSB + ENV_SM));': 'pio_sm_restart(rp, sm);',
    'const uint32_t sc = pio->sm[ENV_SM].shiftctrl;': 'const uint32_t sc = rp->sm[sm].shiftctrl;',
    'pio->sm[ENV_SM].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;':
        'rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;',
    'pio->sm[ENV_SM].shiftctrl = sc;': 'rp->sm[sm].shiftctrl = sc;',
    'pio->txf[ENV_SM] = RF_RX_ENV_X0;': 'rp->txf[sm] = RF_RX_ENV_X0;',
    'pio->txf[ENV_SM] = g;': 'rp->txf[sm] = rf_rx_env_gap_counts(gap_cyc);',
    'pio_sm_exec(pio, ENV_SM, s_env_pull);': 'pio_sm_exec(rp, sm, s_env_pull);',
    'pio_sm_exec(pio, ENV_SM, s_env_mov_x);': 'pio_sm_exec(rp, sm, s_env_mov_x);',
    'pio_sm_exec(pio, ENV_SM, s_env_jmp);': 'pio_sm_exec(rp, sm, s_env_jmp);',
}


def test_tag_env_load(prog):
    print('== rf_tag_env_rx_start load sequence (src/hal/tag.c) ==')
    import re
    tag = code_only(open(os.path.join(FW, 'src', 'hal', 'tag.c')).read())
    m = re.search(r'uint16_t __time_critical_func\(rf_tag_env_rx_start\)\([^)]*\)\s*\{(.*?)\n\}', tag, re.S)
    if not check(m is not None, 'tag env load: rf_tag_env_rx_start not found in tag.c'):
        return
    body = m.group(1)
    a = body.find('hw_clear_bits(&pio->ctrl, 1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM));')
    b = body.find('pio->fdebug = FDEBUG_SM(ENV_SM);')
    c = body.find('__compiler_memory_barrier();')
    e = body.find('env_read_enable(ctr, ctrl_set, en)')
    i_irq = body.find('save_and_disable_interrupts()')
    i_rest = body.find('restore_interrupts(irq)')
    if not check(0 <= i_irq < a < b < c < e < i_rest,
                 'tag env load: order IRQ mask / re-arm / FDEBUG clear / barrier / read+enable / unmask'):
        return
    raw = [' '.join(x.split()) + ';' for x in body[a:b].split(';') if x.strip()]
    unknown = [x for x in raw if x not in TAG_ENV_START_MAP]
    check(not unknown, 'tag env load: statements this model does not know: %s' % unknown)
    stmts = [TAG_ENV_START_MAP[x] for x in raw if x in TAG_ENV_START_MAP]
    check('(1u << (PIO_CTRL_SM_ENABLE_LSB + ENV_SM)) | (1u << (PIO_CTRL_CLKDIV_RESTART_LSB + ENV_SM))'
          in ' '.join(body.split()), 'tag env load: enable must be SM_ENABLE | CLKDIV_RESTART of ENV_SM')
    check(re.search(r'g = rf_rx_env_gap_counts\(gap_ticks\);', body) is not None,
          'tag env load: g = rf_rx_env_gap_counts(gap_ticks)')
    check(re.search(r'"ldr %\[c\], \[%\[ctr\]\]\\n\\t"\s*"str %\[en\], \[%\[set\]\]"', tag) is not None,
          'tag env load: env_read_enable is not ldr ctr / str en back to back')
    enc = env_encodings(tag, prog)
    check(enc == {'s_env_pull': 0x80A0, 's_env_mov_x': 0xA027, 's_env_jmp': prog['offsets']['idle']},
          'tag env load: exec words %s (want pull block 0x80A0, mov x, osr 0xA027, jmp idle)' % enc)
    g = 17
    rng = random.Random(14432)
    n = 0
    for trial in range(8):
        sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=TICK,
                   in_shift_right=True, push_thresh=32)
        sm.x, sm.y = rng.getrandbits(32), rng.getrandbits(32)
        sm.osr, sm.isr = rng.getrandbits(32), rng.getrandbits(32)
        sm.osr_cnt, sm.isr_cnt = rng.randint(0, 32), rng.randint(0, 31)
        sm.pc = rng.randrange(len(prog['words']))
        sm.rx = [rng.getrandbits(32) for _ in range(rng.randint(0, 8))]
        ok, why = env_interpret(stmts, enc, sm, g)
        if not check(ok, 'tag env load #%d: %s' % (trial, why)):
            continue
        check(env_load_state_ok(sm, prog, g), 'tag env load #%d: X=%08x OSR=%08x PC=%d (want X0, g, idle)'
              % (trial, sm.x, sm.osr, sm.pc))
        lows, t = [], 100
        for k in range(rng.randint(2, 6)):
            lows.append((t, t + rng.randint(1, 20) * 128 * RATIO))
            t = lows[-1][1] + rng.randint(1, 20) * 128 * RATIO
        wave = Wave(1, [x for lo in lows for x in lo])
        ticks = (t + 200 * TICK) // TICK
        start = rng.randrange(TICK)
        got = [w for (w, _, _, _) in tag_env_run(prog, wave, ticks, g, start, sm=sm).pushed]
        want = [w for (w, _, _, _) in tag_env_run(prog, wave, ticks, g, start).pushed]
        check(got == want and len(got) == 2 * len(lows) + 1 and got[0] & ENV_KIND,
              'tag env load #%d: words after the load differ from the reference start' % trial)
        n += 1
    # mutations of the (mapped) sequence must be caught
    pull = 'pio_sm_exec(rp, sm, s_env_pull);'
    i_pull2 = len(stmts) - 1 - stmts[::-1].index(pull) if pull in stmts else -1
    muts = {
        'no unjoin': [x for x in stmts if x != 'rp->sm[sm].shiftctrl = sc & ~PIO_SM0_SHIFTCTRL_FJOIN_RX_BITS;'],
        'no rejoin': [x for x in stmts if x != 'rp->sm[sm].shiftctrl = sc;'],
        'no second pull': [x for i, x in enumerate(stmts) if i != i_pull2],
        'no jmp idle': [x for x in stmts if x != 'pio_sm_exec(rp, sm, s_env_jmp);'],
        'no disable': [x for x in stmts if x != 'pio_sm_set_enabled(rp, sm, false);'],
    }
    for name, mu in muts.items():
        caught = 0
        for trial in range(4):
            r = random.Random(trial)
            sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=TICK,
                       in_shift_right=True, push_thresh=32)
            sm.x, sm.osr, sm.pc = r.getrandbits(32), r.getrandbits(32), r.randrange(len(prog['words']))
            sm.rx = [r.getrandbits(32) for _ in range(r.randint(1, 8))]
            ok, _ = env_interpret(mu, enc, sm, g)
            caught += (not ok) or not env_load_state_ok(sm, prog, g)
        check(caught == 4, 'tag env load mutation "%s" not caught (%d of 4)' % (name, caught))
    info('tag env load: %d statements of rf_tag_env_rx_start interpreted from %d random prior states: '
         'X = RF_RX_ENV_X0, OSR = g 17, PC = idle, FIFOs empty, FDEBUG cleared, enable with '
         'CLKDIV_RESTART right after the counter read; words = the reference start' % (len(stmts), n))


# =====================================================================
# rf_tx_chip at the doubled divider (ISO 15693 tag TX, docs/m2c-iso15693-design.md §7.2)
# =====================================================================
def v15693_chips(data, low, tail=2):
    """Reference VICC answer (§2.2 / §7.1, independent of the S1 encoder): fs =
    chips (1, 0), nc = (0, 0); SOF 24 nc + 24 fs + 8 nc + 8 fs, bit 0 = 8 fs + 8
    nc, bit 1 = 8 nc + 8 fs (LSB first), EOF 8 fs + 8 nc + 24 fs, `tail` load-off
    chips; low rate x4. Returns (chips, [(first chip, nchips, modulated)] halves)."""
    k = 4 if low else 1
    halves = [(24 * k, 0), (24 * k, 1), (8 * k, 0), (8 * k, 1)]
    for b in data:
        for i in range(8):
            halves += [(8 * k, 0), (8 * k, 1)] if (b >> i) & 1 else [(8 * k, 1), (8 * k, 0)]
    halves += [(8 * k, 1), (8 * k, 0), (24 * k, 1)]
    chips, segs = [], []
    for n_fs, mod in halves:
        segs.append((len(chips), 2 * n_fs, mod))
        chips += ([1, 0] if mod else [0, 0]) * n_fs
    return chips + [0] * tail, segs


def test_chip16_tx(prog, txt):
    print('== rf_tx_chip at RF_TX_CHIP16_CLKDIV (15693, 16/fc chips) ==')
    rng = random.Random(15693 * 3)
    div = ratio_define('RF_TX_CHIP16_CLKDIV', RATIO)
    check(div == 2 * RATIO and div <= 0xFFFF and div == 2 * ratio_define('RF_TX_CHIP_CLKDIV', RATIO),
          'chip16: rf_ratio.h RF_TX_CHIP16_CLKDIV = %s, want %d (2 * RF_TX_CHIP_CLKDIV)' % (div, 2 * RATIO))
    check(CHIP * div == 80 * TICK and CHIP * div == 16 * RATIO,
          'chip16: 8 SM cycles = %d clk_sys, want 80 tag ticks = 16/fc = %d clk_sys' % (CHIP * div, 80 * TICK))
    lead = tx_define(txt, 'RF_TX_CHIP_LEAD_CYCLES')
    check(lead == 0, 'chip16: LEAD %s, want 0' % lead)
    # LEAD, boundaries, random feed, at the doubled divider (SM cycles; 1 SM cycle = 2/fc)
    for oe in (False, True):
        sm, load, _, _ = chip_run(prog, [0x1], oe, 40, clkdiv=div)
        check(load.index(1) == lead and load[lead + CHIP] == 0, 'chip16 oe=%d: first chip not at LEAD' % oe)
    for pat in range(0, 256, 3):
        chip_check_frame(prog, [(pat & 0xF) << 28, pat >> 4], pat & 1 == 1, lead,
                         'chip16 boundary pat=%02x' % pat, clkdiv=div)
    for trial in range(12):
        nw = rng.randint(1, 30)
        fw = [rng.getrandbits(32) for _ in range(nw)]
        state = {'next': rng.randint(0, 300)}
        r2 = random.Random(trial + 100)

        def feed(sm, t, queue, state=state, r2=r2):
            if t >= state['next']:
                while queue and len(sm.tx) < sm.tx_depth:
                    sm.push_tx(queue.pop(0))
                state['next'] = t + r2.randint(1, 32 * CHIP)
        chip_check_frame(prog, fw, bool(trial & 1), lead, 'chip16 random #%d' % trial, clkdiv=div,
                         bg_autopull=bool(trial & 2), preload=rng.randint(1, 8),
                         feed=None if trial % 3 == 0 else feed)
    # 15693 answers in clk_sys: exact fc/32 subcarrier in modulated halves
    n_ans = 0
    for trial in range(10):
        oe = bool(trial & 1)
        low = trial % 3 == 2
        data = [rng.getrandbits(8) for _ in range(rng.choice([1, 3, 4, 12] if not low else [1, 3]))]
        chips, segs = v15693_chips(data, low)
        fw = pack_chips(chips)
        n = len(chips)
        sm, load, _, _ = chip_run(prog, fw, oe, lead + n * CHIP + 4, clkdiv=div)
        clk = [v for v in load[lead:lead + n * CHIP] for _ in range(div)]   # per clk_sys from the enable
        fc32 = 32 * RATIO
        bad = None
        for (c0, nc, mod) in segs:
            a, b = c0 * 16 * RATIO, (c0 + nc) * 16 * RATIO
            for t in range(a, b):
                want = (1 if ((t - a) % fc32) < fc32 // 2 else 0) if mod else 0
                if clk[t] != want:
                    bad = (c0, t)
                    break
            if bad:
                break
        first_on = clk.index(1)
        sof_prefix = (768 if not low else 3072) * RATIO
        tail_ok = all(v == 0 for v in load[lead + (n - 2) * CHIP:])
        check(bad is None and first_on == sof_prefix and tail_ok and len(clk) == n * 16 * RATIO,
              'chip16 15693 answer #%d (low %d, oe %d): bad %s, first load-on at %d clk (want %d), tail %s'
              % (trial, low, oe, bad, first_on, sof_prefix, tail_ok))
        n_ans += 1
    # stall holds the level; a re-fed stalled SM starts at LEAD
    for oe in (False, True):
        sm, load, _, lv = chip_run(prog, [0x80000000], oe, 32 * CHIP + 60, clkdiv=div)
        check(all(load[t] == 1 for t in range(31 * CHIP, len(load))) and lv[-1][2],
              'chip16 oe=%d: stall did not hold load on' % oe)
        sm, load, _, _ = chip_run(prog, [0], oe, 32 * CHIP + 20, clkdiv=div)
        sm.push_tx(0x1)
        t0 = len(load)
        out = []
        for n in range(3 * CHIP):
            sm.step(Wave(0), (t0 + n) * div)
            out.append((sm.pindirs_out if oe else sm.pins_out) & 1)
        check(out.index(1) == lead and out[CHIP] == 0,
              'chip16 oe=%d: re-fed stalled SM: first chip at %d' % (oe, out.index(1)))
    info('chip16 (÷%d): LEAD 0, 86 boundary + 12 random frames on the 8-cycle grid (= 16/fc = 80 ticks '
         'per chip), %d reference 15693 answers (high and low rate): exact 32/fc subcarrier, 50 %% duty, '
         'SOF prefix 768 | 3072/fc, load off after; stall holds, re-feed at LEAD (re-arm: '
         'test_tx_rearm.py)' % (div, n_ans))


# =====================================================================
# rf_rx_env as the ISO 15693 tag meter (PIO0 SM2, G = 200, docs/m2c-iso15693-design.md §6.1)
# =====================================================================
TAG15693_GAP_TICKS = 200   # ISO15693_TAG_ENV_GAP_TICKS


def vcd15693_pauses(rng, t0, data, coding, shape):
    """VCD frame as tag-RX lows in clk_sys from t0 (SOF start): each pause's
    fall on the 128/fc grid (§2.2: SOF pauses at 0 and 640 | 896/fc, data
    symbols from 1024/fc, 1-of-4 LSB pair first, 1-of-256 one byte per 65536/fc
    symbol, EOF pause at symbol origin + 256/fc). shape '100': low 81..128/fc
    with +-2 clk edge jitter; '10': below threshold 81..122/fc (6..9 us) with
    comparator ripple at both edges (1..3 short lows of 1..12 ticks, 4..8 ticks
    apart, before the fall, 1..3 short highs of 4..12 ticks after the fall and
    before the rise:
    the meter samples the pin every 2 ticks, every 4 right after a high sample,
    so a 4-tick high is always seen; a shorter one may or may not be). Returns
    (lows incl. ripple, true pauses [(fall, rise, late_end, early_start)],
    frame end) in clk_sys; late_end / early_start: how far the ripple moves the
    last high before the pause after the fall / the first high after it before
    the rise (0 for a clean edge)."""
    falls = [0, 640 if coding == 4 else 896]
    org = 1024
    for b in data:
        if coding == 4:
            for p in range(4):
                falls.append(org + 256 * ((b >> (2 * p)) & 3) + 128)
                org += 1024
        else:
            falls.append(org + 256 * b + 128)
            org += 65536
    falls.append(org + 256)
    end = org + 512
    F = RATIO   # clk per 1/fc
    T = TICK
    lows, true = [], []
    for f in falls:
        fall = t0 + f * F + rng.randint(-2, 2)
        if shape == '100':
            w = rng.randint(81, 128) * F + rng.randint(-2, 2)
            lows.append((fall, fall + w))
            true.append((fall, fall + w, 0, 0))
        else:
            w = rng.randint(81, 122) * F
            rise = fall + w
            segs = []
            cur = fall
            for _ in range(rng.randint(1, 3)):      # short lows before the fall (high gaps >= 4 ticks)
                e = cur - rng.randint(4, 8) * T
                d = rng.randint(1, 12) * T
                segs.append((e - d, e))
                cur = e - d
            body = [(fall, rise)]
            late = early = 0
            for _ in range(rng.randint(1, 3)):      # short highs inside the low, near both edges
                near_fall = rng.random() < 0.5
                h0 = (fall + rng.randint(2, 30) * T) if near_fall else (rise - rng.randint(15, 40) * T)
                h1 = h0 + rng.randint(4, 12) * T    # >= 4 ticks: the meter samples every 2 (4 after h2)
                nb = []
                for (a, b) in body:
                    if a + T < h0 and h1 + T < b:
                        nb += [(a, h0), (h1, b)]
                        if near_fall:
                            late = max(late, h1 - fall)
                        else:
                            early = max(early, rise - h0)
                    else:
                        nb.append((a, b))
                body = nb
            lows += sorted(segs) + body
            true.append((fall, rise, late, early))
    return sorted(lows), true, t0 + end * F


def test_tag_env_15693(prog):
    print('== rf_rx_env as the 15693 tag meter (÷%d, G = %d ticks) ==' % (TICK, TAG15693_GAP_TICKS))
    rng = random.Random(156930)
    g = 0 if TAG15693_GAP_TICKS <= 12 else (TAG15693_GAP_TICKS - 12 + 2) // 4
    geff = 12 + 4 * g
    check(g == 47 and geff == 200, 'tag15693 env: G 200 ticks -> g %d, G_eff %d (want 47, 200)' % (g, geff))
    defs = {'COUNT_CYCLES': 4, 'OFFSET_START': 0, 'OFFSET_END': 9, 'KIND_START': ENV_KIND,
            'COUNT_MASK': 0x7FFFFFFF}
    merge_lt = geff - 10      # lows shorter than this (ticks) never end a run (O-S3-2: < G_eff - 9)
    n_frames = n_pauses = n_chatter = 0
    worst = [99, -99, 99, -99]
    worst_clean = [99, -99, 99, -99]
    ripple_max = [-99, 99]
    n_ripple = 0
    plan = [(4, '100'), (4, '10'), (256, '100'), (256, '10'), (4, '100'), (4, '10')]
    for trial in range(10):
        start = rng.randrange(TICK)
        t = 400 + rng.randrange(50)
        lows, true, chatter = [], [], []
        for f in range(rng.randint(1, 3)):
            coding, shape = plan[(trial + f) % len(plan)]
            if coding == 256:
                data = [rng.choice([0x00, 0xFF, rng.getrandbits(8)]) for _ in range(rng.randint(1, 2))]
            else:
                data = [rng.getrandbits(8) for _ in range(rng.randint(1, 4))]
            fl, tr, t = vcd15693_pauses(rng, t, data, coding, shape)
            lows += fl
            true += tr
            n_frames += 1
            # t1 later another VICC answers: fc/32 load modulation dips the tag-RX
            # comparator for 16/fc = 80 ticks every 32/fc
            if rng.random() < 0.7:
                c0 = t + rng.randint(4000, 4400) * RATIO
                nper = rng.randint(16, 120)
                for k in range(nper):
                    a = c0 + k * 32 * RATIO + rng.randint(-1, 1)
                    chatter.append((a, a + 16 * RATIO + rng.randint(-1, 1)))
                n_chatter += nper
                t = c0 + nper * 32 * RATIO
            t += rng.randint(4192, 9000) * RATIO        # t2 before the next VCD frame
        end = t + 3 * geff * TICK
        all_lows = sorted(lows + chatter)
        tog = [x for lo in all_lows for x in lo]
        check(all(tog[i] < tog[i + 1] for i in range(len(tog) - 1)), 'tag15693 env #%d: overlapping lows' % trial)
        wave = Wave(1, tog)
        ticks = (end - start) // TICK
        sm = tag_env_run(prog, wave, ticks, g, start)
        ev = env_decode(sm, defs)
        ok = check(sm.dropped == 0, 'tag15693 env #%d: FIFO drops' % trial)
        bad = [(i, k, tt, pp) for i, (k, tt, pp) in enumerate(ev) if tt != (pp - 2 if k else pp + 3)]
        ok &= check(not bad, 'tag15693 env #%d: prefix sum != push-tick identity at %s' % (trial, bad[:3]))
        # truth: the pin's low stretches of >= merge_lt ticks end runs (the pauses);
        # every other low (ripple, chatter) is inside a run
        def first_tick(c):
            return max(0, -(-(c - start) // TICK))
        long_lows = []
        for (a, b) in all_lows:
            n_low = first_tick(b) - first_tick(a)      # sampled low ticks
            ok &= check(n_low < merge_lt or n_low > geff + 1,
                        'tag15693 env #%d: a %d-tick low in the ambiguous zone' % (trial, n_low))
            if n_low >= merge_lt:
                long_lows.append((a, b))
        ok &= check(len(long_lows) == len(true), 'tag15693 env #%d: %d long lows for %d pauses (ripple '
                    'or chatter ended a run in the model)' % (trial, len(long_lows), len(true)))
        runs = tag_env_truth(long_lows, start, end)
        kinds = [k for k, _, _ in ev]
        ok &= check(kinds == ([1, 0] * len(runs))[:2 * len(runs) - 1],
                    'tag15693 env #%d: %d words for %d runs (pauses %d, chatter dips %d)'
                    % (trial, len(kinds), len(runs), len(true), len(chatter)))
        if not ok:
            continue
        for j, (rs, last) in enumerate(runs):
            ts = ev[2 * j][1]
            d = ts - rs
            worst[0], worst[1] = min(worst[0], d), max(worst[1], d)
            ok &= check(0 <= d <= 3, 'tag15693 env #%d run %d: START - rise sample = %d (want 0..3)' % (trial, j, d))
            if last is None:
                continue
            te = ev[2 * j + 1][1]
            d3 = te - geff - (last + 1)
            worst[2], worst[3] = min(worst[2], d3), max(worst[3], d3)
            ok &= check(-4 <= d3 <= 2, 'tag15693 env #%d run %d: END - G_eff - fall = %d (want -4..2)'
                        % (trial, j, d3))
        # per pause against the TRUE (clean) edges: END - G_eff = the fall -4..+2,
        # later only by the fall ripple (a short high after the fall continues the
        # run); START = the rise 0..3, earlier only by the rise ripple
        for j, (fa, ri, late, early) in enumerate(true):
            te = ev[2 * j + 1][1]
            ts = ev[2 * j + 2][1]
            de = te - geff - first_tick(fa)
            ds = ts - first_tick(ri)
            lt, et = -(-late // TICK), -(-early // TICK)
            ok &= check(-4 <= de <= 2 + lt and -et <= ds <= 3,
                        'tag15693 env #%d pause %d: END - G_eff - fall %d (want -4..%d), START - rise %d '
                        '(want %d..3)' % (trial, j, de, 2 + lt, ds, -et))
            if late == 0 and early == 0:
                worst_clean[0], worst_clean[1] = min(worst_clean[0], ds), max(worst_clean[1], ds)
                worst_clean[2], worst_clean[3] = min(worst_clean[2], de), max(worst_clean[3], de)
            else:
                n_ripple += 1
                ripple_max[0], ripple_max[1] = max(ripple_max[0], de), min(ripple_max[1], ds)
        n_pauses += len(true)
    info('tag15693 env (÷%d, G_eff %d): %d frames (1-of-4 / 1-of-256, 100 %% and 10 %% shapes), %d pauses, '
         '%d other-VICC fc/32 dips (80 ticks): no words from chatter or ripple lows. vs the sampled pin: '
         'START - first high sample %d..%d, END - G_eff - fall sample %d..%d ticks; clean pauses vs the true '
         'edges: START - rise %d..%d, END - G_eff - fall %d..%d ticks; %d rippled 10 %% pauses: END up to '
         '%d ticks late, START up to %d ticks early (ripple highs >= 4 ticks belong to the run and make '
         'no words; the fall shift is inside tol4 240 ticks, the rise shift inside t1 +-32/fc = 160 '
         'ticks; real ripple: bench §14.3)'
         % (TICK, geff, n_frames, n_pauses, n_chatter, worst[0], worst[1], worst[2], worst[3],
            worst_clean[0], worst_clean[1], worst_clean[2], worst_clean[3], n_ripple, ripple_max[0],
            -ripple_max[1]))


def check_dividers(per_txt, pau_txt):
    """rf_rx_period / rf_rx_pause take their divider as a parameter; the values
    rf_ratio.h passes are the ones simulated here (clkdiv 1 and TICK)."""
    for name, txt in (('rf_rx_period', per_txt), ('rf_rx_pause', pau_txt)):
        check(not any(l.startswith('#define RF_') and '_CLKDIV' in l for l in txt.splitlines())
              and 'RF_SYS_PER_FC' not in code_only(txt),
              '%s: the generated header must not fix the clock divider (ratio-dependent)' % name)
        check('sm_config_set_clkdiv_int_frac8(&c, clkdiv, 0u);' in txt,
              '%s: program_init must use its clkdiv parameter (integer)' % name)
    d_per = ratio_define('RF_RX_PERIOD_CLKDIV', RATIO)
    d_pau = ratio_define('RF_RX_PAUSE_CLKDIV', RATIO)
    d_tb = ratio_define('RF_TAG_TIMEBASE_DIV', RATIO)
    check(d_per == 1, 'rf_ratio.h RF_RX_PERIOD_CLKDIV = %d, simulated at 1' % d_per)
    check(d_pau == TICK and d_tb == TICK,
          'rf_ratio.h RF_RX_PAUSE_CLKDIV / RF_TAG_TIMEBASE_DIV = %d / %d at ratio %d, simulated '
          'at TICK %d (67.8 MHz = 5 ticks per 1/fc)' % (d_pau, d_tb, RATIO, TICK))
    info('clock ratio %d (clk_sys = %.1f MHz): rf_rx_period /%d, rf_rx_pause /%d (TICK), tag '
         'time base /%d, rf_tx_manchester /%d' % (RATIO, 13.56 * RATIO, d_per, d_pau, d_tb,
                                                  ratio_define('RF_TX_MANCHESTER_CLKDIV', RATIO)))


def main():
    print('test_pio_sim: RF_SYS_PER_FC = %d (TICK = %d)' % (RATIO, TICK))
    with tempfile.TemporaryDirectory() as tmp:
        per, per_txt = assemble('rf_rx_period', tmp, with_text=True)
        pau, pau_txt = assemble('rf_rx_pause', tmp, with_text=True)
        status = assemble('rf_status_pixel', tmp)
        ws = assemble('rf_ws2812', tmp)
        ws_sk6812d = assemble('rf_ws2812_sk6812d', tmp, program='rf_ws2812')
        tx, tx_txt = assemble('rf_tx_manchester', tmp, with_text=True)
        env, env_txt = assemble('rf_rx_env', tmp, with_text=True)
        fel, fel_txt = assemble('rf_tx_felica', tmp, with_text=True)
        chip, chip_txt = assemble('rf_tx_chip', tmp, with_text=True)
    check_dividers(per_txt, pau_txt)
    test_led_timing(status, 10, 'Zero GP16')
    test_led_timing(ws, 8, 'legacy')
    test_led_timing(ws_sk6812d, 10, 'SK6812D')
    test_period(per)
    test_pause(pau)
    test_tx(tx, tx_txt, len(pau['words']) + len(ws['words']) + len(fel['words']) + len(chip['words']))
    test_env(env, env_txt, len(per['words']) + len(status['words']))
    test_env_load(env)
    test_felica_tx(fel, fel_txt, len(pau['words']) + len(ws['words']) + len(tx['words']) +
                   len(chip['words']))
    test_chip_tx(chip, chip_txt, len(pau['words']) + len(ws['words']) + len(tx['words']) +
                 len(fel['words']))
    test_tag_env(env, env_txt)
    test_tag_env_load(env)
    test_chip16_tx(chip, chip_txt)
    test_tag_env_15693(env)
    print('test_pio_sim: %d checks, %d failures' % (checks, len(fails)))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
