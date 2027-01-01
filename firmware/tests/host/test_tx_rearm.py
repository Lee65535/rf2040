#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""rf_tag_tx_at()'s frame protocol (src/hal/tag.c, src/hal/rf_tag.h) on the
cycle-accurate PIO simulator (tests/host/pio_sim.py), docs/m2a-design.md §8.

Frame A runs to start + nhalves*64 (+ the CPU latency of tag.c's completion
loop, converted to SM cycles = 1/fc at the clock ratio under test) and is
cut there (tail bits of the last word still in the OSR), then tag.c's
tx_rearm(): disable, clear FIFO, SM_RESTART, exec `set pins|pindirs,0`,
`mov osr,null`, `out null,32`, `jmp start`, clear TXSTALL; frame B is
preloaded and enabled. Checked for both hypotheses about the OSR after
SM_RESTART (count 32 = empty, as the simulator/SDK users assume; count 0 =
full with stale bits). Only the full re-arm can fail the test; the
"restart+jmp only" variant is printed for information (it shows why the
`mov osr, null` / `out null, 32` pair is needed).

Also rf_tag_tx_felica_at()'s fel_rearm() on PIO1 SM2 (rf_tx_felica,
docs/m2c-felica-design.md §7.2): same hypotheses, LEAD 0, 32-cycle halves,
level held at a stall, tail bits masked, re-arm forces load off.

And rf_tag_tx_chip_at()'s chip_rearm() on PIO1 SM2 (rf_tx_chip, ISO 14443B,
docs/m2c-iso14b-design.md §7.2): same hypotheses, LEAD 0, 8-cycle chips,
BPSK-like chip streams ending in load-off tail chips, level held at a stall,
tail bits masked, a frame cut while load is on is forced off by the re-arm.

And rf_tag_tx_chip16_at() (ISO 15693, docs/m2c-iso15693-design.md §7.2, §13
S3): the same SM2 and chip_rearm() at the doubled divider
(RF_TX_CHIP16_CLKDIV = 2 * ratio: one SM cycle = 2/fc, chip = 8 SM cycles =
16/fc), fc/32 single-subcarrier answers at the high and low data rate (§7.1
reference model, 2 load-off tail chips), the disable latency converted at the
doubled divider (1..2 SM cycles at 25 fc, 1..5 at 10 fc), three answers per
SM with idle time between them on the clk_sys grid. That SM_RESTART and exec
leave CLKDIV alone is the register model (RP2040 datasheet: CLKDIV is
configuration, CTRL.SM_RESTART clears execution state only), assumed here as
the simulator does, not proven.

Usage: test_tx_rearm.py [--ratio N] [firmware dir]   (default: ../.. from this file)
Clock ratio: --ratio N or env RF_SYS_PER_FC (25 default, or 10).  The SM
runs at 1/fc per cycle at every ratio (RF_TX_MANCHESTER_CLKDIV = ratio); what
changes is the CPU latency in SM cycles: the disable lands END_MARGIN_TICKS
(tag.c) + up to CPU_LOOP_MAX_CYC clk_sys after the end of the last half,
i.e. 1..4 SM cycles at 25 fc and 1..9 at 10 fc.
"""
import os
import random
import re
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from pio_sim import sys_per_fc, sys_per_tag_tick  # noqa: E402
ARGS = sys.argv[1:]
RATIO = sys_per_fc(ARGS)
FW = os.path.abspath(ARGS[0]) if ARGS else os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(FW, 'tests', 'host'))
os.environ['RF_SYS_PER_FC'] = str(RATIO)   # test_pio_sim (imported below) follows
from pio_sim import PioSM, Wave  # noqa: E402
import test_pio_sim as T  # noqa: E402

# CPU latency of rf_tag_tx_at()'s completion loop (tag.c step 5): it disables
# the SM once the counter is END_MARGIN_TICKS past the end of the last half,
# plus up to one loop iteration (tb_now, FSTAT, drain_pauses, timer check).
# Constant in clk_sys, so it costs 2.5x more SM cycles (1/fc) at ratio 10.
_m = re.search(r'^#define\s+END_MARGIN_TICKS\s+(\d+)u', open(os.path.join(FW, 'src', 'hal', 'tag.c')).read(), re.M)
assert _m, 'END_MARGIN_TICKS not found in src/hal/tag.c'
END_MARGIN_TICKS = int(_m.group(1))
CPU_LOOP_MAX_CYC = 80
LAT_MAX_SM = -(-(END_MARGIN_TICKS * sys_per_tag_tick(RATIO) + CPU_LOOP_MAX_CYC) // RATIO)

tmp = tempfile.mkdtemp()
try:
    prog = T.assemble('rf_tx_manchester', tmp)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
LEAD, HALF = 3, 64
SET_PINS0, SET_PINDIRS0 = 0xE000, 0xE080
MOV_OSR_NULL = 0xA0E3   # mov osr, null  (101 000 0 0 111 00 011)
OUT_NULL_32 = 0x6060    # out null, 32   (011 000 00 011 00000)
assert MOV_OSR_NULL == (5 << 13) | (7 << 5) | (0 << 3) | 3
assert OUT_NULL_32 == (3 << 13) | (3 << 5) | 0

def exec_any(sm, w):
    """pio_sm_exec on a disabled SM (instruction runs once, PC untouched unless JMP)."""
    if (w >> 13) == 0:
        sm.exec_untimed(w); return
    pc, tick = sm.pc, sm.tick
    sm.mem.append(w); sm.pc = len(sm.mem) - 1
    sm.step(Wave(0), 0)
    assert sm.delay == 0
    sm.mem.pop(); sm.pc = pc; sm.tick = tick

def load(sm, oe):
    return (sm.pindirs_out & 1) if oe else (sm.pins_out & 1)

def run_frame(sm, words, nhalves, oe, ticks):
    queue = list(words)
    while queue and len(sm.tx) < 8: sm.push_tx(queue.pop(0))
    out = []
    for t in range(ticks):
        while queue and len(sm.tx) < 8: sm.push_tx(queue.pop(0))
        sm.step(Wave(0), t)
        out.append(load(sm, oe))
    return out

def rearm(sm, oe, hypothesis, full_rearm=True):
    sm.tx = []
    sm.restart()
    if hypothesis == 'full':        # OSR "full" after restart, stale bits kept
        sm.osr_cnt = 0
    exec_any(sm, SET_PINDIRS0 if oe else SET_PINS0)
    if full_rearm:
        exec_any(sm, MOV_OSR_NULL)
        exec_any(sm, OUT_NULL_32)
    exec_any(sm, 0x0000)            # jmp start (offset 0 in this image)
    sm.txstall = False
    sm.tick = 0

def frame_words(rng):
    nbits = rng.choice([7, 16, 18, 27, 30, 31, 32, 45, 72, 162, 594])
    bits = [rng.randrange(2) for _ in range(nbits)]
    halves = [1, 0]
    for b in bits: halves += [1, 0] if b else [0, 1]
    halves += [0, 0]
    words = [0] * ((len(halves) + 31) // 32)
    for i, h in enumerate(halves): words[i >> 5] |= h << (i & 31)
    if rng.random() < 0.5:   # dirty tail bits (must never be clocked out)
        for i in range(len(halves), 32 * len(words)): words[i >> 5] |= rng.randrange(2) << (i & 31)
    return words, len(halves), halves

fails = checks = 0
print('test_tx_rearm: RF_SYS_PER_FC = %d, disable latency 1..%d SM cycles (1/fc)' % (RATIO, LAT_MAX_SM))
rng = random.Random(2026)
for hyp in ('empty', 'full'):
    for full in (True, False):
        bad = 0
        for trial in range(120):
            oe = trial % 2 == 1
            words_p = T.oe_patch(prog['words']) if oe else prog['words']
            sm = PioSM(words_p, prog['wrap_target'], prog['wrap'], out_shift_right=True, autopull=True,
                       pull_thresh=32, tx_fifo_depth=8)
            sm.pindirs_out = 0 if oe else 1
            rearm(sm, oe, hyp, True)    # init: program_init + tx_rearm
            for f in range(3):
                words, nh, halves = frame_words(rng)
                # tx_at: last word's unused bits masked to 0 when queued
                if nh & 31: words = words[:-1] + [words[-1] & ((1 << (nh & 31)) - 1)]
                # disable lands 1..LAT_MAX_SM SM cycles after the end of the last half
                # (END_MARGIN_TICKS + CPU loop latency; 4 at 25 fc, 9 at 10 fc)
                stop = LEAD + nh * HALF + rng.randint(1, LAT_MAX_SM)
                got = run_frame(sm, words, nh, oe, stop)
                exp = [T.tx_expected(halves, LEAD, t) for t in range(stop)]
                checks += 1
                if got != exp:
                    bad += 1
                    if full and bad <= 3:
                        t = next(i for i in range(stop) if got[i] != exp[i])
                        print('MISMATCH hyp=%s oe=%d frame %d nh=%d at t=%d' % (hyp, oe, f, nh, t))
                checks += 1
                if got[-1] != 0 or load(sm, oe) != 0:
                    bad += 1
                rearm(sm, oe, hyp, full)        # tx_at end: disable + tx_rearm
                checks += 1
                if load(sm, oe) != 0: bad += 1
        print('hypothesis %-5s rearm=%s: %d bad frames' % (hyp, 'full' if full else 'restart+jmp only', bad))
        if full: fails += bad

# ---- FeliCa TX on PIO1 SM2 (rf_tx_felica, rf_tag_tx_felica_at / fel_rearm in
# tag.c, docs/m2c-felica-design.md §7.2): same protocol, LEAD 0, half = 32 SM
# cycles, the SM holds its last level when it runs out of words, the unused
# tail bits of the last word are masked to 0 (load off). fel_rearm() reuses
# the 14A encodings (`set pins|pindirs, 0`, `mov osr, null`, `out null, 32`)
# and SM2's SET pin = its OUT pin, so the `set` forces load off. ----
tmp = tempfile.mkdtemp()
try:
    fel = T.assemble('rf_tx_felica', tmp)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
_tag = open(os.path.join(FW, 'src', 'hal', 'tag.c')).read()
_fr = re.search(r'TAG_INLINE void fel_rearm\(void\)\s*\{(.*?)\n\}', _tag, re.S)
assert _fr, 'fel_rearm() not found in src/hal/tag.c'
_seq = re.findall(r'pio_sm_exec\(pio, FEL_SM, (\w+)\)', _fr.group(1))
checks += 1
if _seq != ['s_tx_off_ins', 's_tx_mov_osr', 's_tx_out32', 's_fel_jmp'] or \
        'PIO_CTRL_SM_RESTART_LSB + FEL_SM' not in _fr.group(1) or \
        'pio_sm_clear_fifos(pio, FEL_SM)' not in _fr.group(1):
    fails += 1
    print('FAIL fel_rearm() sequence in tag.c is not disable/clear/restart/set/mov/out/jmp: %s' % _seq)
FEL_LEAD, FEL_HALF = 0, 32

def fel_frame(rng):
    nbits = rng.choice([1, 7, 15, 16, 17, 40, 63, 64, 130, 260])
    halves = [0] * rng.choice([0, 1, 2]) + [rng.randrange(2) for _ in range(2 * nbits)] + [0, 0]
    words = [0] * ((len(halves) + 31) // 32)
    for i, h in enumerate(halves): words[i >> 5] |= h << (i & 31)
    if rng.random() < 0.5:   # dirty tail bits (rf_tag_tx_felica_at masks them)
        for i in range(len(halves), 32 * len(words)): words[i >> 5] |= rng.randrange(2) << (i & 31)
    return words, len(halves), halves

for hyp in ('empty', 'full'):
    for full in (True, False):
        bad = 0
        for trial in range(120):
            oe = trial % 2 == 1
            words_p = T.fel_oe_patch(fel['words']) if oe else fel['words']
            sm = PioSM(words_p, fel['wrap_target'], fel['wrap'], out_shift_right=True, autopull=True,
                       pull_thresh=32, tx_fifo_depth=8)
            sm.pindirs_out = 0 if oe else 1
            rearm(sm, oe, hyp, True)    # rf_tag_felica_init: program_init + fel_rearm
            for f in range(3):
                words, nh, halves = fel_frame(rng)
                if nh & 31: words = words[:-1] + [words[-1] & ((1 << (nh & 31)) - 1)]
                stop = FEL_LEAD + nh * FEL_HALF + rng.randint(1, LAT_MAX_SM)
                got = run_frame(sm, words, nh, oe, stop)
                exp = [halves[(t - FEL_LEAD) // FEL_HALF] if FEL_LEAD <= t < FEL_LEAD + nh * FEL_HALF
                       else 0 for t in range(stop)]
                checks += 1
                if got != exp:
                    bad += 1
                    if full and bad <= 3:
                        t = next(i for i in range(stop) if got[i] != exp[i])
                        print('MISMATCH felica hyp=%s oe=%d frame %d nh=%d at t=%d' % (hyp, oe, f, nh, t))
                checks += 1
                if got[-1] != 0 or load(sm, oe) != 0:
                    bad += 1
                rearm(sm, oe, hyp, full)        # tx_felica_at end: disable + fel_rearm
                checks += 1
                if load(sm, oe) != 0: bad += 1
            # a frame cut while the last half is load ON (no tail): fel_rearm's
            # `set` must force load off
            words = [0xFFFFFFFF]
            got = run_frame(sm, words, 32, oe, 32 * FEL_HALF + 5)
            rearm(sm, oe, hyp, full)
            checks += 1
            if got[-1] != 1 or load(sm, oe) != 0:
                bad += 1
                if full and bad <= 3:
                    print('MISMATCH felica hyp=%s oe=%d: held load on not cleared by the re-arm' % (hyp, oe))
        print('felica SM2 hypothesis %-5s rearm=%s: %d bad frames'
              % (hyp, 'full' if full else 'restart+jmp only', bad))
        if full: fails += bad
# ---- ISO 14443B chip TX on PIO1 SM2 (rf_tx_chip, rf_tag_tx_chip_at / chip_rearm in
# tag.c, docs/m2c-iso14b-design.md §7.2): same protocol as FeliCa, LEAD 0, chip =
# 8 SM cycles; chip_rearm() reuses the 14A encodings like fel_rearm(). ----
tmp = tempfile.mkdtemp()
try:
    chip = T.assemble('rf_tx_chip', tmp)
finally:
    shutil.rmtree(tmp, ignore_errors=True)
_cr = re.search(r'TAG_INLINE void chip_rearm\(void\)\s*\{(.*?)\n\}', _tag, re.S)
assert _cr, 'chip_rearm() not found in src/hal/tag.c'
_seq = re.findall(r'pio_sm_exec\(pio, CHIP_SM, (\w+)\)', _cr.group(1))
checks += 1
if _seq != ['s_tx_off_ins', 's_tx_mov_osr', 's_tx_out32', 's_chip_jmp'] or \
        'PIO_CTRL_SM_RESTART_LSB + CHIP_SM' not in _cr.group(1) or \
        'PIO_CTRL_SM_ENABLE_LSB + CHIP_SM' not in _cr.group(1) or \
        'pio_sm_clear_fifos(pio, CHIP_SM)' not in _cr.group(1) or \
        'pio->fdebug = FDEBUG_SM(CHIP_SM);' not in _cr.group(1):
    fails += 1
    print('FAIL chip_rearm() sequence in tag.c is not disable/clear/restart/set/mov/out/jmp/fdebug: %s' % _seq)
# rf_tag_tx_chip_at ends with the disable + chip_rearm (load off), and its early
# exits (late check, dead time base) re-arm too
_ca = re.search(r'rf_status_t __time_critical_func\(rf_tag_tx_chip_at\)\(.*?\n\}', _tag, re.S)
checks += 1
if not _ca or _ca.group(0).count('chip_rearm();') != 3 or 'fel_rearm' in _ca.group(0) or \
        'tx_rearm' in _ca.group(0) or 'drain_pauses' in _ca.group(0):
    fails += 1
    print('FAIL rf_tag_tx_chip_at: expected 3 chip_rearm() calls (late, dead time base, end), '
          'no other SM re-arm and no pause drain')
CHIP_LEAD, CHIP = 0, 8

def chip_frame(rng):
    """TR1 + SOF-like + random etu levels + EOF as BPSK chips (16 per etu) + 2 tail chips."""
    tr1 = rng.choice([0, 32, 160, 192])
    levels = [0] * rng.choice([0, 10]) + [1] * rng.choice([0, 2]) + \
        [rng.randrange(2) for _ in range(rng.choice([1, 3, 10, 21, 40]))] + [0] * rng.choice([0, 10])
    bits = [1] * tr1 + [b for b in levels for _ in range(16)]
    chips = [(1 if (k & 1) == 0 else 0) ^ (1 if b == 0 else 0) for k, b in enumerate(bits)]
    chips += [0] * rng.choice([2, 2, 3, 6])
    words = [0] * ((len(chips) + 31) // 32)
    for i, c in enumerate(chips): words[i >> 5] |= c << (i & 31)
    if rng.random() < 0.5:   # dirty tail bits (rf_tag_tx_chip_at masks them)
        for i in range(len(chips), 32 * len(words)): words[i >> 5] |= rng.randrange(2) << (i & 31)
    return words, len(chips), chips

for hyp in ('empty', 'full'):
    for full in (True, False):
        bad = 0
        for trial in range(120):
            oe = trial % 2 == 1
            words_p = T.fel_oe_patch(chip['words']) if oe else chip['words']
            sm = PioSM(words_p, chip['wrap_target'], chip['wrap'], out_shift_right=True, autopull=True,
                       pull_thresh=32, tx_fifo_depth=8)
            sm.pindirs_out = 0 if oe else 1
            rearm(sm, oe, hyp, True)    # rf_tag_chip_init: program_init + chip_rearm
            for f in range(3):
                words, nc, chips = chip_frame(rng)
                if nc & 31: words = words[:-1] + [words[-1] & ((1 << (nc & 31)) - 1)]
                stop = CHIP_LEAD + nc * CHIP + rng.randint(1, LAT_MAX_SM)
                got = run_frame(sm, words, nc, oe, stop)
                exp = [chips[(t - CHIP_LEAD) // CHIP] if CHIP_LEAD <= t < CHIP_LEAD + nc * CHIP
                       else 0 for t in range(stop)]
                checks += 1
                if got != exp:
                    bad += 1
                    if full and bad <= 3:
                        t = next(i for i in range(stop) if got[i] != exp[i])
                        print('MISMATCH chip hyp=%s oe=%d frame %d nc=%d at t=%d' % (hyp, oe, f, nc, t))
                checks += 1
                if got[-1] != 0 or load(sm, oe) != 0:
                    bad += 1
                rearm(sm, oe, hyp, full)        # tx_chip_at end: disable + chip_rearm
                checks += 1
                if load(sm, oe) != 0: bad += 1
            # a frame cut while the last chip is load ON (no tail): chip_rearm's
            # `set` must force load off
            got = run_frame(sm, [0xFFFFFFFF], 32, oe, 32 * CHIP + 3)
            rearm(sm, oe, hyp, full)
            checks += 1
            if got[-1] != 1 or load(sm, oe) != 0:
                bad += 1
                if full and bad <= 3:
                    print('MISMATCH chip hyp=%s oe=%d: held load on not cleared by the re-arm' % (hyp, oe))
        print('chip SM2 hypothesis %-5s rearm=%s: %d bad frames'
              % (hyp, 'full' if full else 'restart+jmp only', bad))
        if full: fails += bad

# ---- ISO 15693 chip TX: rf_tx_chip on SM2 at RF_TX_CHIP16_CLKDIV (rf_tag_tx_chip16_at,
# docs/m2c-iso15693-design.md §7.2): the SM runs one cycle per 2/fc, so the CPU's
# disable latency (END_MARGIN_TICKS + the completion loop, in clk_sys) is fewer SM
# cycles; the protocol in SM cycles is the chip one. The program is simulated at
# its real divider in clk_sys (pio_sim steps at start + n * clkdiv). ----
_ca16 = re.search(r'rf_status_t __time_critical_func\(rf_tag_tx_chip16_at\)\(.*?\n\}', _tag, re.S)
checks += 1
if not _ca16 or _ca16.group(0).count('chip_rearm();') != 3 or 'fel_rearm' in _ca16.group(0) or \
        'tx_rearm' in _ca16.group(0) or 'drain_pauses' in _ca16.group(0) or 'CHIP_SM' not in _ca16.group(0):
    fails += 1
    print('FAIL rf_tag_tx_chip16_at: expected 3 chip_rearm() calls (late, dead time base, end) on CHIP_SM, '
          'no other SM re-arm and no pause drain')
_ratio = open(os.path.join(FW, 'src', 'engine', 'rf_ratio.h')).read()
checks += 1
if not re.search(r'#define\s+RF_TX_CHIP16_CLKDIV\s+\(2u \* \(uint32_t\)RF_SYS_PER_FC\)', _ratio):
    fails += 1
    print('FAIL rf_ratio.h: RF_TX_CHIP16_CLKDIV is not 2 * RF_SYS_PER_FC')
DIV16 = 2 * RATIO
LAT16_MAX_SM = -(-(END_MARGIN_TICKS * sys_per_tag_tick(RATIO) + CPU_LOOP_MAX_CYC) // DIV16)


def v15693_chips(rng, low):
    """Reference model of the VICC answer (§2.2 / §7.1, independent of the S1
    encoder): fs = chips (1, 0), nc = (0, 0); SOF 24 nc + 24 fs + 8 nc + 8 fs, bit
    0 = 8 fs + 8 nc, bit 1 = 8 nc + 8 fs (LSB first), EOF 8 fs + 8 nc + 24 fs, then
    2 load-off tail chips; low rate = every count x 4."""
    k = 4 if low else 1
    fs, nc = [1, 0], [0, 0]
    chips = nc * (24 * k) + fs * (24 * k) + nc * (8 * k) + fs * (8 * k)
    for _ in range(rng.choice([1, 3, 4, 12] if not low else [1, 3, 4])):
        b = rng.getrandbits(8)
        for i in range(8):
            chips += (nc * (8 * k) + fs * (8 * k)) if (b >> i) & 1 else (fs * (8 * k) + nc * (8 * k))
    chips += fs * (8 * k) + nc * (8 * k) + fs * (24 * k) + [0, 0]
    words = [0] * ((len(chips) + 31) // 32)
    for i, c in enumerate(chips): words[i >> 5] |= c << (i & 31)
    if rng.random() < 0.5:   # dirty tail bits (rf_tag_tx_chip16_at masks them)
        for i in range(len(chips), 32 * len(words)): words[i >> 5] |= rng.randrange(2) << (i & 31)
    return words, len(chips), chips


def run_frame_clk(sm, words, oe, n_sm, t0):
    """run_frame at the real divider: SM cycle n at clk_sys t0 + n * sm.clkdiv."""
    queue = list(words)
    out = []
    for n in range(n_sm):
        while queue and len(sm.tx) < 8: sm.push_tx(queue.pop(0))
        sm.step(Wave(0), t0 + n * sm.clkdiv)
        out.append(load(sm, oe))
    return out


for hyp in ('empty', 'full'):
    for full in (True, False):
        bad = 0
        for trial in range(60):
            oe = trial % 2 == 1
            words_p = T.fel_oe_patch(chip['words']) if oe else chip['words']
            sm = PioSM(words_p, chip['wrap_target'], chip['wrap'], clkdiv=DIV16, out_shift_right=True,
                       autopull=True, pull_thresh=32, tx_fifo_depth=8)
            sm.pindirs_out = 0 if oe else 1
            rearm(sm, oe, hyp, True)    # rf_tag_chip_init_ex(16): program_init, chip_rearm, CLKDIV write
            t0 = 0
            for f in range(3):
                words, nc, chips = v15693_chips(rng, low=(f == 1 and trial % 4 < 2))
                if nc & 31: words = words[:-1] + [words[-1] & ((1 << (nc & 31)) - 1)]
                stop = CHIP_LEAD + nc * CHIP + rng.randint(1, LAT16_MAX_SM)
                got = run_frame_clk(sm, words, oe, stop, t0)
                t0 += stop * DIV16 + rng.randint(1000, 90000)   # time to the next answer (clk_sys)
                exp = [chips[(t - CHIP_LEAD) // CHIP] if CHIP_LEAD <= t < CHIP_LEAD + nc * CHIP
                       else 0 for t in range(stop)]
                checks += 1
                if got != exp:
                    bad += 1
                    if full and bad <= 3:
                        t = next(i for i in range(stop) if got[i] != exp[i])
                        print('MISMATCH chip16 hyp=%s oe=%d frame %d nc=%d at t=%d' % (hyp, oe, f, nc, t))
                checks += 1
                if got[-1] != 0 or load(sm, oe) != 0:
                    bad += 1
                rearm(sm, oe, hyp, full)        # tx_chip16_at end: disable + chip_rearm
                checks += 1
                if load(sm, oe) != 0 or sm.clkdiv != DIV16: bad += 1
            # a frame cut while the last chip is load ON: chip_rearm's `set` forces load off
            got = run_frame_clk(sm, [0xFFFFFFFF], oe, 32 * CHIP + 3, t0)
            rearm(sm, oe, hyp, full)
            checks += 1
            if got[-1] != 1 or load(sm, oe) != 0:
                bad += 1
                if full and bad <= 3:
                    print('MISMATCH chip16 hyp=%s oe=%d: held load on not cleared by the re-arm' % (hyp, oe))
        print('chip16 SM2 (/%d, 16/fc chips, disable latency 1..%d SM cycles) hypothesis %-5s rearm=%s: '
              '%d bad frames' % (DIV16, LAT16_MAX_SM, hyp, 'full' if full else 'restart+jmp only', bad))
        if full: fails += bad
print('%d checks, %d failures (full re-arm)' % (checks, fails))
sys.exit(1 if fails else 0)
