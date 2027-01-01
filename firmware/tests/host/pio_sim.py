#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Small cycle-accurate RP2040 (first-gen ISA subset) PIO state machine model.

Scope: exactly what rf_rx_period.pio / rf_rx_pause.pio (input, JMP pin, IN,
PUSH) and rf_tx_manchester.pio (OUT with autopull from a TX FIFO, SET
pins/pindirs, FIFO-empty stall) use, plus a little more.  Instructions are DECODED FROM THE 16-BIT WORDS of the pioasm_lite
generated header (independent of the assembler's text).

Time model
  * Time is in system-clock cycles.  The SM executes one "tick" every
    `clkdiv` system cycles, the first at system cycle `start` (so `start`
    mod clkdiv is the divider phase relative to the input waveform).
  * Only INTEGER clock dividers are modelled (tick n at start + n*clkdiv);
    a fractional divider's jitter is not, so PioSM rejects one.  The rf2040
    dividers are integer at every supported clock ratio (rf_ratio.h:
    rf_rx_pause clk_sys/5 or /2, rf_tx_manchester /25 or /10, rf_rx_period
    /1); a ratio that needed a fractional divider could not be verified here.
  * The input pin is sampled (JMP pin, IN pins, WAIT) at the system cycle of
    the tick.  The 2-flop input synchroniser is a constant latency and is not
    modelled (the waveform is "as seen at the SM input"): 2 system cycles,
    i.e. 0.4 tick of rf_rx_pause at clkdiv 5 but a full tick at clkdiv 2 --
    add it to absolute detection-lag figures, it cancels in intervals.
  * One instruction executes per tick; `[n]` delay stalls n further ticks
    AFTER the instruction completes; WAIT / blocking PUSH / PULL re-evaluate
    every tick and apply the delay once they complete.
  * jmp x--/y-- decrement always (wraps mod 2^32), jump if the old value != 0.
  * .wrap applies only when the PC advances normally (not on a taken jump).
  * start-up as capture.c: restart (ISR/shift counts/delay cleared, X/Y kept),
    exec(jmp entry) outside of time, then enable -> entry executes at tick 0.
  * Output side (one SET/OUT pin): `pins_out` / `pindirs_out` hold the value
    written by the instruction of tick t from tick t on (constant output
    latency not modelled).  SET PINS and SET PINDIRS are separate.
  * OSR: empty after restart (shift count 32).  OUT with autopull: if the
    shift count is >= the threshold, the OSR is refilled from the TX FIFO in
    the same tick and the OUT proceeds; with the FIFO empty the OUT stalls
    (re-tried every tick, delay not started) and the sticky `txstall` flag
    (FDEBUG TXSTALL) is set.  bg_autopull=True additionally refills an empty
    OSR at the start of any tick (background refill) - the two models only
    differ in when a word leaves the FIFO, not in instruction timing.
    Blocking PULL stalls the same way; with autopull, PULL on a full OSR is a
    no-op.
"""
import os
import re

M32 = 0xFFFFFFFF
RATIOS = (25, 10)   # supported clk_sys / fc (src/engine/rf_ratio.h)


def sys_per_fc(argv=None):
    """Clock ratio under test: `--ratio N` / `--ratio=N` in argv (removed from
    it), else the environment variable RF_SYS_PER_FC, else 25 (the firmware
    default).  Must be one of RATIOS (rf_ratio.h)."""
    r = None
    if argv is not None:
        for i, a in enumerate(list(argv)):
            if a.startswith('--ratio='):
                r = a.split('=', 1)[1]
                del argv[i]
                break
            if a == '--ratio' and i + 1 < len(argv):
                r = argv[i + 1]
                del argv[i:i + 2]
                break
    if r is None:
        r = os.environ.get('RF_SYS_PER_FC', '25')
    r = int(r)
    if r not in RATIOS:
        raise SystemExit('RF_SYS_PER_FC must be one of %s, got %d' % (RATIOS, r))
    return r


def sys_per_tag_tick(ratio):
    """clk_sys per tag tick (rf_ratio.h RF_SYS_PER_TAG_TICK): the pause meter
    and the tag time base run at fc * 5 = 67.8 MHz at every ratio."""
    assert ratio % 5 == 0
    return ratio // 5


class Wave:
    """Input waveform: initial level + sorted toggle times (system cycles).
    value(t) is the level during system cycle t (toggle time = first cycle of
    the new level)."""

    def __init__(self, initial, toggles=()):
        self.initial = 1 if initial else 0
        self.toggles = sorted(toggles)
        import bisect
        self._b = bisect.bisect_right

    def value(self, t):
        return self.initial ^ (self._b(self.toggles, t) & 1)

    @staticmethod
    def from_levels(initial, durations, final_hold=1 << 30):
        """Alternating phases starting at `initial`, with given durations."""
        t = 0
        tog = []
        for d in durations:
            t += d
            tog.append(t)
        return Wave(initial, tog)


def load_header(path):
    """Parse a pioasm_lite/pioasm c-sdk header -> dict per program."""
    txt = open(path).read()
    progs = {}
    for m in re.finditer(r'static __pio_const uint16_t (\w+?)_program_instructions\[\] = \{(.*?)\};',
                         txt, re.S):
        name, body = m.group(1), m.group(2)
        words = [int(x, 16) for x in re.findall(r'0x([0-9a-fA-F]{4})\s*,', body)]
        d = {'words': words}
        for key in ('wrap_target', 'wrap'):
            d[key] = int(re.search(r'#define %s_%s (\d+)' % (name, key), txt).group(1))
        for e in re.finditer(r'#define %s_offset_(\w+) (\d+)u' % name, txt):
            d.setdefault('offsets', {})[e.group(1)] = int(e.group(2))
        progs[name] = d
    return progs


class ExecStall(Exception):
    """An exec'd instruction that would stall a disabled SM (see exec_untimed)."""


class PioSM:
    def __init__(self, words, wrap_target, wrap, clkdiv=1, in_base=0, jmp_pin=0,
                 in_shift_right=False, push_thresh=32, fifo_depth=8, sideset_bits=0,
                 out_shift_right=False, autopull=False, pull_thresh=32, tx_fifo_depth=4,
                 bg_autopull=False):
        self.mem = list(words)
        self.wt, self.wr = wrap_target, wrap
        if not (isinstance(clkdiv, int) and clkdiv >= 1):
            raise ValueError('pio_sim models integer clock dividers only (got %r)' % (clkdiv,))
        self.clkdiv = clkdiv
        self.in_base, self.jmp_pin = in_base, jmp_pin
        self.shift_right, self.thresh = in_shift_right, push_thresh
        self.fifo_depth = fifo_depth
        self.sideset_bits = sideset_bits
        self.out_right, self.autopull = out_shift_right, autopull
        self.pull_thresh = pull_thresh or 32
        self.tx_depth, self.bg_autopull = tx_fifo_depth, bg_autopull
        self.tx = []            # TX FIFO contents (CPU appends, SM pops index 0)
        self.pulled = []        # (word, tick) of every OSR refill
        self.txstall = False    # sticky FDEBUG TXSTALL
        self.stalled = False    # current tick ended stalled on an empty TX FIFO
        self.pindirs_out = 0
        self.executed = None    # set to [] to log (tick, pc) of every completed instruction
        self.x = self.y = 0
        self.isr = self.osr = 0
        self.isr_cnt = 0
        self.osr_cnt = 32
        self.pc = 0
        self.delay = 0
        self.stall = False
        self.rx = []            # FIFO contents
        self.pushed = []        # (word, tick, syscycle, pc_of_push)
        self.dropped = 0
        self.pins_out = 0
        self.tick = 0
        self.start_cycle = 0
        self.trace = []

    # ---- start-up as capture.c ----
    def restart(self):
        self.isr = 0
        self.isr_cnt = 0
        self.osr_cnt = 32
        self.delay = 0
        self.stall = False

    def exec_untimed(self, w):
        """pio_sm_exec on a disabled SM, outside of time.  Modelled: unconditional
        JMP; PULL (block / noblock, ifempty) from the TX FIFO (self.tx) -- a
        blocking PULL on an empty FIFO would stall the SM on that exec, which
        raises ExecStall (the load sequences never rely on it); MOV with
        destination X / Y / OSR / ISR, source X / Y / NULL / ISR / OSR and op
        none / invert / bit-reverse (MOV to OSR / ISR resets its shift count
        as the RP2040 does).  Anything else raises NotImplementedError."""
        op = w >> 13
        if op == 0:
            cond = (w >> 5) & 7
            if cond != 0:
                raise NotImplementedError('untimed conditional jmp')
            self.pc = w & 31
        elif op == 4 and (w & 0x80):                  # PULL
            if_empty, block = bool(w & 0x40), bool(w & 0x20)
            if if_empty and self.osr_cnt < self.pull_thresh:
                return
            if self.tx:
                self.osr = self.tx.pop(0)
                self.osr_cnt = 0
            elif block:
                raise ExecStall('exec pull block on an empty TX FIFO (the SM would stall)')
            else:
                self.osr = self.x
                self.osr_cnt = 0
        elif op == 5:                                 # MOV
            dst, mop, src = (w >> 5) & 7, (w >> 3) & 3, w & 7
            srcs = {1: lambda: self.x, 2: lambda: self.y, 3: lambda: 0,
                    6: lambda: self.isr, 7: lambda: self.osr}
            if src not in srcs or dst not in (1, 2, 6, 7) or mop == 3:
                raise NotImplementedError('untimed mov dst %d src %d op %d' % (dst, src, mop))
            v = srcs[src]() & M32
            if mop == 1:
                v = ~v & M32
            elif mop == 2:
                v = int('{:032b}'.format(v)[::-1], 2)
            if dst == 1:
                self.x = v
            elif dst == 2:
                self.y = v
            elif dst == 6:
                self.isr, self.isr_cnt = v, 0
            else:
                self.osr, self.osr_cnt = v, 0
        else:
            raise NotImplementedError('untimed exec of 0x%04x' % w)

    def drain(self):
        out, self.rx = self.rx, []
        return out

    # ---- helpers ----
    def _pin(self, wave, idx, t):
        return wave.value(t)  # single input pin model

    def _src(self, s, wave, t):
        if s == 0:
            return wave.value(t) << 0   # pins: pin at in_base in bit 0
        if s == 1:
            return self.x
        if s == 2:
            return self.y
        if s == 3:
            return 0
        if s == 6:
            return self.isr
        if s == 7:
            return self.osr
        raise NotImplementedError('src %d' % s)

    def push_tx(self, word):
        """CPU side pio_sm_put: False (dropped, TXOVER) if the FIFO is full."""
        if len(self.tx) >= self.tx_depth:
            return False
        self.tx.append(word & M32)
        return True

    def _refill(self):
        self.osr = self.tx.pop(0)
        self.osr_cnt = 0
        self.pulled.append((self.osr, self.tick - 1))

    def _next(self):
        return self.wt if self.pc == self.wr else self.pc + 1

    def step(self, wave, cyc):
        """Run one SM tick at system cycle `cyc`."""
        self.tick += 1
        self.stalled = False
        if (self.bg_autopull and self.autopull and self.osr_cnt >= self.pull_thresh
                and self.tx):
            self._refill()
        if self.delay > 0:
            self.delay -= 1
            return
        w = self.mem[self.pc]
        op = w >> 13
        dly = (w >> 8) & (31 >> self.sideset_bits)
        pc0 = self.pc
        nxt = self._next()
        done = True
        if op == 0:                                   # JMP
            cond, addr = (w >> 5) & 7, w & 31
            take = False
            if cond == 0:
                take = True
            elif cond == 1:
                take = self.x == 0
            elif cond == 2:
                take = self.x != 0
                self.x = (self.x - 1) & M32
            elif cond == 3:
                take = self.y == 0
            elif cond == 4:
                take = self.y != 0
                self.y = (self.y - 1) & M32
            elif cond == 5:
                take = self.x != self.y
            elif cond == 6:
                take = bool(wave.value(cyc))
            else:
                take = self.osr_cnt < self.pull_thresh        # !OSRE
            if take:
                nxt = addr
        elif op == 1:                                 # WAIT
            pol, src, idx = (w >> 7) & 1, (w >> 5) & 3, w & 31
            if src > 1:
                raise NotImplementedError('wait irq')
            if wave.value(cyc) != pol:                # single pin: idx ignored
                done = False
        elif op == 2:                                 # IN
            src, cnt = (w >> 5) & 7, (w & 31) or 32
            data = self._src(src, wave, cyc) & ((1 << cnt) - 1)
            if self.shift_right:
                self.isr = ((self.isr >> cnt) | (data << (32 - cnt))) & M32
            else:
                self.isr = ((self.isr << cnt) | data) & M32
            self.isr_cnt = min(32, self.isr_cnt + cnt)
        elif op == 3:                                 # OUT
            dst, cnt = (w >> 5) & 7, (w & 31) or 32
            if self.autopull and self.osr_cnt >= self.pull_thresh:
                if self.tx:
                    self._refill()
                else:
                    done = False
                    self.stalled = self.txstall = True
            if done:
                mask = (1 << cnt) - 1
                if self.out_right:
                    data = self.osr & mask
                    self.osr = (self.osr >> cnt) & M32
                else:
                    data = (self.osr >> (32 - cnt)) & mask
                    self.osr = (self.osr << cnt) & M32
                self.osr_cnt = min(32, self.osr_cnt + cnt)
                if dst == 0:
                    self.pins_out = data
                elif dst == 1:
                    self.x = data
                elif dst == 2:
                    self.y = data
                elif dst == 3:
                    pass
                elif dst == 4:
                    self.pindirs_out = data
                elif dst == 5:
                    nxt = data & 31
                elif dst == 6:
                    self.isr, self.isr_cnt = data, cnt
                else:
                    raise NotImplementedError('out exec')
        elif op == 4 and (w & 0x80):                  # PULL
            ife, blk = (w >> 6) & 1, (w >> 5) & 1
            if ife and self.osr_cnt < self.pull_thresh:
                pass
            elif self.autopull and self.osr_cnt < self.pull_thresh:
                pass                                  # barrier: no-op on a full OSR
            elif self.tx:
                self._refill()
            elif blk:
                done = False
                self.stalled = self.txstall = True
            else:
                self.osr, self.osr_cnt = self.x, 0    # non-blocking empty pull: X
        elif op == 4:                                 # PUSH
            ifc, blk = (w >> 6) & 1, (w >> 5) & 1
            if ifc and self.isr_cnt < self.thresh:
                pass
            elif len(self.rx) >= self.fifo_depth:
                if blk:
                    done = False
                else:
                    self.dropped += 1
                    self.isr, self.isr_cnt = 0, 0
            else:
                self.rx.append(self.isr)
                self.pushed.append((self.isr, self.tick - 1, cyc, pc0))
                self.isr, self.isr_cnt = 0, 0
        elif op == 5:                                 # MOV
            dst, mop, src = (w >> 5) & 7, (w >> 3) & 3, w & 7
            v = self._src(src, wave, cyc)
            if mop == 1:
                v = ~v & M32
            elif mop == 2:
                v = int('{:032b}'.format(v & M32)[::-1], 2)
            if dst == 1:
                self.x = v
            elif dst == 2:
                self.y = v
            elif dst == 6:
                self.isr, self.isr_cnt = v, 0
            elif dst == 7:
                self.osr, self.osr_cnt = v, 0
            elif dst == 0:
                self.pins_out = v
            elif dst == 5:
                nxt = v & 31
            else:
                raise NotImplementedError('mov dst %d' % dst)
        elif op == 7:                                 # SET
            dst, data = (w >> 5) & 7, w & 31
            if dst == 1:
                self.x = data
            elif dst == 2:
                self.y = data
            elif dst == 0:
                self.pins_out = data
            elif dst == 4:
                self.pindirs_out = data
            else:
                raise NotImplementedError('set dst')
        else:
            raise NotImplementedError('opcode %d' % op)
        if done:
            if self.executed is not None:
                self.executed.append((self.tick - 1, pc0))
            self.pc = nxt
            self.delay = dly


def run(prog, wave, ticks, clkdiv, start=0, entry=None, x0=0, y0=0, drain=True, **kw):
    """Start as capture.c (restart, exec jmp entry, enable) and run `ticks`
    SM ticks (RX FIFO drained every tick unless drain=False).  `prog` is one entry of load_header().  Returns the PioSM; its
    .pushed holds (word, tick, syscycle, pc) with tick 0 = first executed
    instruction (the entry instruction)."""
    sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=clkdiv, **kw)
    sm.x, sm.y = x0, y0
    sm.restart()
    if entry is None:
        entry = prog['offsets']['entry']
    sm.exec_untimed(0x0000 | entry)       # pio_encode_jmp(entry)
    sm.tick = 0
    for n in range(ticks):
        sm.step(wave, start + n * clkdiv)
        if drain:
            sm.rx.clear()   # DMA keeps up (pass drain=False to model a full FIFO)
    return sm


def run_tx(prog, words, ticks, clkdiv=1, start=0, entry=0, feed=None, preload=8,
           pindirs0=0, **kw):
    """Start a TX program like rf_tx_manchester_program_init + enable: OUT
    shift right, autopull 32, joined TX FIFO (8 deep), restart, exec jmp
    `entry`, `preload` words queued before enable, then `ticks` SM ticks.
    feed(sm, tick, queue) is called before every tick and may move words from
    `queue` (the rest of `words`) into the FIFO with sm.push_tx(); default:
    the CPU keeps the FIFO topped up.  Returns (sm, levels) with
    levels[t] = (pins_out, pindirs_out, stalled, pc) after tick t."""
    opts = dict(out_shift_right=True, autopull=True, pull_thresh=32, tx_fifo_depth=8)
    opts.update(kw)
    sm = PioSM(prog['words'], prog['wrap_target'], prog['wrap'], clkdiv=clkdiv, **opts)
    sm.pindirs_out = pindirs0
    sm.executed = []
    sm.restart()
    sm.exec_untimed(0x0000 | entry)
    queue = list(words)
    while queue and len(sm.tx) < min(preload, sm.tx_depth):
        sm.push_tx(queue.pop(0))
    sm.tick = 0
    levels = []
    idle = Wave(0)
    for n in range(ticks):
        if feed is None:
            while queue and len(sm.tx) < sm.tx_depth:
                sm.push_tx(queue.pop(0))
        else:
            feed(sm, n, queue)
        sm.step(idle, start + n * clkdiv)
        levels.append((sm.pins_out, sm.pindirs_out, sm.stalled, sm.pc))
    return sm, levels
