#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_carrier.py — per-NET carrier pad waveform of the real firmware, Pico vs Zero.

  check_carrier.py <reader elf> [--ratio 25|10] [--board pico|zero|both]
                   [--diff 0|1] [--ask A,B] [--skip-non-reader] [-v]
  check_carrier.py --selftest

Runs the firmware's own boot path for the carrier (rf_board_init with the
board's GP2/GP7 levels, rf_carrier_init, rf_metronome_init, rf_engine_init),
then rf_field_on, ASK transfers through rf_engine_reader_xfer (tx_mod ASK,
the FeliCa / 14B / 15693 reader TX path, xfer_ext) and rf_field_off, in the
m0sim core (cycle model, bus wait states: m0sim.py). The carrier PWM slice is
modelled per clk_sys count (PwmOut below: TOP / CC double-buffered while
running and latched at the wrap, immediate while stopped (pico-sdk pwm.h),
output high while CTR < CC, XOR the channel's CSR A_INV / B_INV), and so are
the two carrier pads (IO_BANK0 CTRL FUNCSEL / OUTOVER / OEOVER). The pads are
mapped to the board NETS with literal hardware.md §2.1 GPIOs (not the ELF's
table): Pico CARR_A GP18 / CARR_B GP19, Zero CARR_A GP29 / CARR_B GP28.

Checks (docs/board-design.md "Rev B6 pin map", config/rf2040_pins.h):
  C1 init: from the first routing write of rf_carrier_init to the end of the
     init, and from the end of rf_field_off on, neither net is ever high
     (no DC across the coil; both driven low at the end).
  C2 field on (both pads released): every clk_sys count, each net carries the
     intended waveform of the carrier state the engine selected. On
     differential builds CARR_A is high before the first compare count
     and CARR_B high from the second. Full drive uses LEVEL for both.
     C2 apps also exercise each reduced pair and restoration of full
     drive after low. The state of each period comes from
     the transfer's own TX script (which carrier periods the engine must put
     at the ASK level), not from the CC word, so a wrong word fails.
  C3 Pico vs Zero: the per-net level sequences (time from rf_field_on's
     CTR = 0, so both boards align) are identical outside the documented
     rf_field_on / rf_field_off pad-switch windows (the assembly releases /
     forces the pads in GPIO order: the first pad switched is net CARR_A on
     a Pico and net CARR_B on a Zero; 9 / 10 cycles apart in the assembly,
     13 / 14 clk with the modelled APB wait states; printed).
  C4 ASK periods: the number of ASK-level carrier periods per low run
     equals its length (ticks x unit) to +-1 period (the engine's wrap-poll
     jitter, rf_engine.h; the exact run lengths are part of C3).
  C5 store path: per board, the path from the return of
     rf_metronome_wait_timeout to the CC store is the same length for every
     ASK and every nominal edge (the engine's store has no level branch;
     C3/C4 alone would pass a level skew that both boards share).
Build numbers: RF_CARRIER_DIFFERENTIAL from config/rf2040_pins.h (--diff
overrides), A / B the header's defaults for that topology (single-ended:
B = A) or --ask; cross-checked against the ELF's rf_carrier_hw.cc_ask
initialiser (= RF_CARRIER_CC_ASK = (B << 16) | A of the build), so a -D
override not passed here is a setup error, not a wrong reference.
Also reported per level store (f = first action, A = ASK, n = nominal):
the lag of the CC store from the metronome wrap that released it (poll
jitter included) and the path from the return of rf_metronome_wait_timeout
to the store (the fixed instruction path; must match between the boards).

Exit 0 all PASS, 1 a check failed, 2 setup / simulation error, 3 missing
Python dependencies.
"""
import argparse
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import m0sim
    from m0sim import (Core, Elf, SimError, TagPeriph, install_sdk_stubs, board_pins,
                       BOARD_ID_PIN, BOARD_ID2_PIN, IO_BANK0)
except ImportError as ex:
    print('check_carrier: SKIP (%s)' % ex)
    sys.exit(3)

# hardware.md §2.1 (Rev B6), literal: board -> (net CARR_A GPIO, net CARR_B GPIO)
NETS = {'pico': (18, 19), 'zero': (29, 28)}
NET_NAMES = ('CARR_A', 'CARR_B')

PWM_BASE = 0x40050000
CSR_EN, CSR_A_INV, CSR_B_INV = 0x1, 0x4, 0x8     # RP2040 datasheet §4.5.3 CHn_CSR
FUNC_PWM = 4
SRAM_SCRATCH = 0x20030000                       # descriptor + actions (above .bss)


class PwmOut:
    """RP2040 PWM slices, trailing-edge mode, integer divider 1 (what the
    carrier and the metronome use): counter, wrap, TOP and CC double
    buffering, the INTR wrap flags (W1C) and the per-channel outputs with
    CSR A_INV / B_INV. Times are clk_sys cycles; queries must not go back in
    time past a write (the core is monotonic; the replay is too)."""
    BASE = PWM_BASE

    def __init__(self):
        self.s = [dict(csr=0, div=16, top=0xFFFF, top_p=None, cc=0, cc_p=None, ctr0=0, anchor=None,
                       en_t=None, intr=False, clr_t=-1) for _ in range(8)]
        self.log = []          # (t, slice, offset, value) of every write

    def handles(self, a):
        return self.BASE <= a < self.BASE + 0xb4

    # -- internals
    @staticmethod
    def _period(sl):
        return sl['top'] + 1

    def _advance(self, sl, t):
        """Apply pending TOP / CC at every wrap <= t (running slice)."""
        if sl['anchor'] is None:
            return
        if sl['top_p'] is None and sl['cc_p'] is None:
            return
        # a pending value latches at the first wrap strictly after its write
        P = self._period(sl)
        nxt = sl['anchor'] + ((sl['pend_t'] - sl['anchor']) // P + 1) * P
        if nxt > t:
            return
        if nxt > sl['en_t'] and nxt > sl['clr_t']:
            sl['intr'] = True
        sl['anchor'] = nxt
        if sl['top_p'] is not None:
            sl['top'], sl['top_p'] = sl['top_p'], None
        if sl['cc_p'] is not None:
            sl['cc'], sl['cc_p'] = sl['cc_p'], None

    def _last_wrap(self, sl, t):
        """Latest real wrap <= t of a running slice, or None."""
        if sl['anchor'] is None:
            return None
        P = self._period(sl)
        w = sl['anchor'] + ((t - sl['anchor']) // P) * P
        return w if w > sl['en_t'] else None

    def ctr(self, i, t):
        sl = self.s[i]
        if sl['anchor'] is None:
            return sl['ctr0']
        self._advance(sl, t)
        return (t - sl['anchor']) % self._period(sl)

    def intr(self, i, t):
        sl = self.s[i]
        self._advance(sl, t)
        if sl['intr']:
            return True
        w = self._last_wrap(sl, t)
        return w is not None and w > sl['clr_t']

    def last_wrap(self, i, t):
        sl = self.s[i]
        self._advance(sl, t)
        return self._last_wrap(sl, t)

    def out(self, i, chan, t):
        """Channel output (after the INV bit) at time t: 1 / 0."""
        sl = self.s[i]
        c = self.ctr(i, t)
        cc = (sl['cc'] >> 16) & 0xFFFF if chan else sl['cc'] & 0xFFFF
        inv = bool(sl['csr'] & (CSR_B_INV if chan else CSR_A_INV))
        return int((c < cc) != inv)

    def active_cc(self, i, t):
        sl = self.s[i]
        self._advance(sl, t)
        return sl['cc']

    # -- bus
    def read(self, a, t):
        off = a - self.BASE
        if off == 0xa4:                                  # INTR (raw)
            return sum(1 << i for i in range(8) if self.intr(i, t))
        if off < 0xa0:
            i, r = divmod(off, 0x14)
            if r == 0x08:
                return self.ctr(i, t)
        return None

    def write(self, a, v, t):
        off = a - self.BASE
        if off == 0xa4:                                  # INTR W1C
            for i in range(8):
                if v >> i & 1:
                    sl = self.s[i]
                    self._advance(sl, t)
                    sl['intr'] = False
                    sl['clr_t'] = t
            return
        if off >= 0xa0:
            return
        i, r = divmod(off, 0x14)
        sl = self.s[i]
        self.log.append((t, i, r, v))
        self._advance(sl, t)
        if r == 0x00:                                    # CSR
            en = bool(v & CSR_EN)
            if en and sl['anchor'] is None:
                sl['en_t'] = t
                sl['anchor'] = t - sl['ctr0']
            elif not en and sl['anchor'] is not None:
                w = self._last_wrap(sl, t)
                if w is not None and w > sl['clr_t']:
                    sl['intr'] = True
                sl['ctr0'] = (t - sl['anchor']) % self._period(sl)
                sl['anchor'] = None
                # a stopped slice latches pending values immediately
                if sl['top_p'] is not None:
                    sl['top'], sl['top_p'] = sl['top_p'], None
                if sl['cc_p'] is not None:
                    sl['cc'], sl['cc_p'] = sl['cc_p'], None
            sl['csr'] = v
        elif r == 0x04:                                  # DIV
            if (v >> 4) & 0xFF != 1 or v & 0xF:
                raise SimError('PwmOut: slice %d DIV 0x%x (only 1.0 is modelled)' % (i, v))
        elif r == 0x08:                                  # CTR
            if sl['anchor'] is None:
                sl['ctr0'] = v & 0xFFFF
            else:
                sl['anchor'] = t - (v & 0xFFFF)
                sl['en_t'] = t
        elif r == 0x0c:                                  # CC (double-buffered)
            if sl['anchor'] is None:
                sl['cc'] = v
            else:
                sl['cc_p'] = v
                sl['pend_t'] = t
        elif r == 0x10:                                  # TOP (double-buffered)
            if sl['anchor'] is None:
                sl['top'] = v & 0xFFFF
            else:
                sl['top_p'] = v & 0xFFFF
                sl['pend_t'] = t


def pad_level(ctrl, pwm_level):
    """IO_BANK0 GPIOn_CTRL -> pad level: 1, 0 or None (not driven)."""
    fs, ov, oe = ctrl & 0x1f, (ctrl >> 8) & 3, (ctrl >> 12) & 3
    if oe == 2 or (oe == 0 and fs != FUNC_PWM) or (oe == 1):
        return None
    if ov == 2:
        return 0
    if ov == 3:
        return 1
    if fs != FUNC_PWM:
        return None
    return pwm_level ^ (1 if ov == 1 else 0)


class CarrierPeriph(TagPeriph):
    """TagPeriph (board-ID pins, timer, spinlocks, atomic aliases) with the
    PWM block replaced by PwmOut and a write trace of the two carrier pads'
    CTRL registers."""

    def __init__(self, core, R, tag_rx, id_high, pads):
        super().__init__(core, R, tag_rx, id_high=id_high)
        self.pwm = PwmOut()
        self.pads = pads
        self.pad_ctrl_addr = {IO_BANK0 + 8 * g + 4: g for g in pads}
        self.pad_log = []      # (t, gpio, ctrl after the write)
        self.cc_writes = []    # (t, slice, value, last metronome wrap)

    def write(self, a, v, t):
        base, alias = self._base(a)
        old = struct.unpack('<I', bytes(self.core.uc.mem_read(base, 4)))[0]
        super().write(a, v, t)
        if base in self.pad_ctrl_addr:
            nv = (old ^ v, old | v, old & ~v)[alias - 1] & 0xFFFFFFFF if alias else v & 0xFFFFFFFF
            self.pad_log.append((t, self.pad_ctrl_addr[base], nv))
        if PWM_BASE <= base < PWM_BASE + 0xa0 and (base - PWM_BASE) % 0x14 == 0x0c:
            i = (base - PWM_BASE) // 0x14
            self.cc_writes.append((t, i, self.pwm.s[i]['cc_p'] if self.pwm.s[i]['cc_p'] is not None
                                   else self.pwm.s[i]['cc'], self.pwm.last_wrap(2, t)))


class CarrierBench:
    INIT = ('rf_board_init', 'rf_carrier_init', 'rf_metronome_init', 'rf_engine_init')

    def __init__(self, elf, R, board):
        self.elf = elf if isinstance(elf, Elf) else Elf(elf)
        e = self.elf
        for n in self.INIT + ('rf_field_on', 'rf_field_off', 'rf_engine_reader_xfer'):
            if n not in e.func:
                raise SimError('%s lacks %s (not a reader build of the board slice?)' % (e.path, n))
        self.R = R
        self.board = board
        bi = board_pins(e, board)
        self.core = Core(4 if R == 25 else 2, bus=m0sim.bus_model())
        self.core.load_elf(e)
        uc = self.core.uc
        for g in range(30):      # RP2040 reset values: PADS 0x56, CTRL FUNCSEL NULL
            uc.mem_write(m0sim.PADS_BANK0 + 4 + 4 * g, struct.pack('<I', 0x56))
            uc.mem_write(IO_BANK0 + 8 * g + 4, struct.pack('<I', 0x1f))
        self.nets = NETS[board]
        self.per = CarrierPeriph(self.core, R, bi['tag_rx'], bi['id_high'], self.nets)
        self.core.periph = self.per
        self.stubs = []
        install_sdk_stubs(self.core, e, lambda n: self.stubs.append((self.core.cyc, n)))
        self.marks = {}
        # every return from the ASK wrap wait into the transfer
        # (the instruction after each BL in xfer_ext / rf_engine_reader_xfer):
        # wait-return -> CC store path length, measured
        self.wait_returns = []
        wt = e.func.get('wait_ask') or e.func.get('rf_metronome_wait_timeout')
        for fn in ('xfer_ext', 'rf_engine_reader_xfer'):
            a0, code = e.func_bytes(fn)
            if a0 is None or wt is None:
                continue
            for ins in self.core.md.disasm(code, a0):
                if ins.mnemonic == 'bl' and ins.op_str.strip('#') in ('0x%x' % wt, hex(wt)):
                    self.core.add_hook(ins.address + ins.size,
                                       lambda c: self.wait_returns.append(c.cyc))

    def call(self, name, args=(), timeout_s=120):
        self.marks[name + '>'] = self.core.cyc
        r = self.core.call(self.elf.func[name], list(args), timeout_s=timeout_s)
        self.marks[name + '<'] = self.core.cyc
        return r

    def carrier_slice(self):
        g = self.nets[0]
        return (g >> 1) & 7

    def run(self, actions, unit_nfc, tx=None, overrides=()):
        """Boot path, field on, one ASK xfer per `actions` list, field off."""
        uc = self.core.uc
        self.call('rf_board_init')
        self.marks['carrier_init>'] = self.core.cyc
        if (self.call('rf_carrier_init') & 0xFF) == 0:
            raise SimError('rf_carrier_init() returned false (board %s)' % self.board)
        self.marks['carrier_init<'] = self.core.cyc
        self.call('rf_metronome_init')
        if (self.call('rf_engine_init') & 0xFF) == 0:
            raise SimError('rf_engine_init() returned false')
        if tx is not None:
            for level in ([3, 0] if tx == 0 else [tx]):
                self.call('rf_tx_request', (level,))
                self.call('rf_tx_apply')
        for a, b in overrides:
            self.call('rf_ask_request', (tx, a, b))
            self.call('rf_tx_apply')
        self.call('rf_field_on')
        self.field_on_t = self.marks['rf_field_on>']
        # descriptor + actions in SRAM
        act = SRAM_SCRATCH + 0x100
        for k, (ticks, level) in enumerate(actions):
            uc.mem_write(act + 4 * k, struct.pack('<HBB', ticks, level, 0))
        x = SRAM_SCRATCH
        env = int(unit_nfc == 16)  # only the FeliCa ASK/ENV path permits 16/fc on r10
        uc.mem_write(x, struct.pack('<IIIIIIIBBH', unit_nfc, act, len(actions), 0, 0, 0, 0, 1, env, 0))
        res = SRAM_SCRATCH + 0x80
        self.xfer_t0 = self.core.cyc
        st = self.call('rf_engine_reader_xfer', [x, res], timeout_s=600)
        self.xfer_t1 = self.core.cyc
        if st & 0xFF:
            raise SimError('rf_engine_reader_xfer returned status %d' % (st & 0xFF))
        self.call('rf_field_off')
        self.end_t = self.core.cyc + 4 * self.R
        if self.R == 10 and unit_nfc == 16:
            # Reject out-of-budget descriptors before the field-off check.
            for unit, ask, meter in ((16, 0, 0), (16, 0, 1), (16, 1, 0), (15, 1, 1), (19, 1, 1)):
                uc.mem_write(x, struct.pack('<IIIIIIIBBH', unit, act, len(actions), 0, 0, 0, 0, ask, meter, 0))
                if self.call('rf_engine_reader_xfer', [x, res]) & 0xFF != 8:  # RF_PARAM
                    raise SimError('r10 accepted unit=%d ASK=%d ENV=%d' % (unit, ask, meter))
        return self

    # -- replay: per clk_sys levels of the two nets
    def replay(self):
        per = self.per
        pw = PwmOut()
        events = sorted([(t, 0, k, (i, r, v)) for k, (t, i, r, v) in enumerate(per.pwm.log)] +
                        [(t, 1, k, (g, c)) for k, (t, g, c) in enumerate(per.pad_log)])
        sl = self.carrier_slice()
        ctrl = {g: 0x1f for g in self.nets}
        t0 = min(t for t, _, _, _ in events)
        t1 = self.end_t
        n = t1 - t0
        lev = [[None] * n, [None] * n]
        ctr = [None] * n
        cc = [None] * n
        ei = 0
        for t in range(t0, t1):
            while ei < len(events) and events[ei][0] <= t:
                _, kind, _, d = events[ei]
                if kind == 0:
                    i, r, v = d
                    pw.write(PWM_BASE + 0x14 * i + r, v, events[ei][0])
                else:
                    ctrl[d[0]] = d[1]
                ei += 1
            for k, g in enumerate(self.nets):
                lev[k][t - t0] = pad_level(ctrl[g], pw.out(sl, g & 1, t))
            ctr[t - t0] = pw.ctr(sl, t) if pw.s[sl]['anchor'] is not None else None
            cc[t - t0] = pw.active_cc(sl, t)
        self.t0, self.lev, self.ctr, self.cc = t0, lev, ctr, cc
        self.pad_events = sorted(per.pad_log)
        return self


def expected(ctr, ask, R, A, B, L, diff=True):
    """(CARR_A, CARR_B) level at counter value ctr."""
    if ask:
        return int(ctr < A), int(ctr >= B) if diff else int(ctr < B)
    lo, hi = L if isinstance(L, tuple) else (L, L)
    return int(ctr < lo), int(ctr >= hi) if diff else int(ctr < hi)


def carrier_consts(src, R, elf=None, diff=None, ask=None):
    """LEVEL / ASK A / ASK B / differential of this build. diff: the
    RF_CARRIER_DIFFERENTIAL default of config/rf2040_pins.h unless given;
    A / B: the header's defaults (single-ended: B defaults to A) unless
    ask = (A, B) is given. With an ELF, (B << 16) | A must equal its
    rf_carrier_hw.cc_ask initialiser (RF_CARRIER_CC_ASK of the build)."""
    import re
    p = os.path.join(src, 'config', 'rf2040_pins.h')
    txt = open(p).read()
    L = R // 2
    if diff is None:
        m = re.search(r'^#define RF_CARRIER_DIFFERENTIAL ([01])\b', txt, re.M)
        if m is None:
            raise SimError('%s: no "#define RF_CARRIER_DIFFERENTIAL 0|1": update check_carrier.py' % p)
        diff = m.group(1) == '1'
    for need in ('#define RF_CARRIER_ASK_CC_A  9u', '#define RF_CARRIER_ASK_CC_A  3u',
                 '#define RF_CARRIER_ASK_CC_B  16u', '#define RF_CARRIER_ASK_CC_B  6u',
                 '#define RF_CARRIER_ASK_CC_B  RF_CARRIER_ASK_CC_A'):
        if need not in txt:
            raise SimError('%s: ASK defaults changed (%s not found): update check_carrier.py' % (p, need))
    if ask is not None:
        A, B = ask
    else:
        A = 9 if R == 25 else 3
        B = (16 if R == 25 else 6) if diff else A
    if elf is not None:
        loc = elf.obj.get('rf_carrier_hw')
        if not loc or loc[0][1] < 28:
            raise SimError('%s: no rf_carrier_hw (28 bytes) symbol' % elf.path)
        raw = elf.read(loc[0][0] + 24, 4)
        if len(raw) != 4:
            raise SimError('%s: rf_carrier_hw initialiser not in the image' % elf.path)
        w = struct.unpack('<I', raw)[0]
        if w != ((B << 16) | A):
            raise SimError('ELF rf_carrier_hw.cc_ask initialiser (RF_CARRIER_CC_ASK) 0x%08x != (B << 16) | A = '
                           '0x%08x for %s, A %d B %d: a -D override or changed default? pass --diff / --ask' % (
                               w, (B << 16) | A, 'differential' if diff else 'single-ended', A, B))
    return L, A, B, diff


SCRIPTS = {
    # name: (unit_nfc, actions[(ticks, level)]) — ASK pattern with single and
    # double halves (FeliCa Manchester-like), first action at the ASK level
    # FeliCa 424: shortest r10 ASK/ENV tick (160 clocks). Dense edges,
    # double halves and a single terminal high exercise the RX TOP change.
    'u16': (16, [(1, 0), (1, 1)] * 10 + [(2, 0), (2, 1), (1, 0), (1, 1)]),
    'u32': (32, [(1, 0), (1, 1), (2, 0), (1, 1), (1, 0), (2, 1), (1, 0), (3, 1)]),
    # retarget path (unit != 32) and longer runs
    'u64': (64, [(2, 0), (1, 1), (1, 0), (2, 1), (1, 0), (1, 1)]),
}


def analyse(b, R, L, A, B, diff, actions, unit_nfc, verbose=False):
    """-> (violations, info) for one board's replay."""
    viol = []
    info = {}
    t0 = b.t0
    lev, ctr = b.lev, b.ctr
    nets = b.nets
    # C1: init window and after field off
    ci0 = None
    for t, g, c in b.pad_events:
        if t >= b.marks['carrier_init>'] and (c & 0x1f) != 0x1f:
            ci0 = t
            break
    if ci0 is None:
        viol.append('C1: rf_carrier_init never routed a carrier pad')
        ci0 = b.marks['carrier_init>']
    for t in range(ci0, b.marks['carrier_init<']):
        for k in (0, 1):
            if lev[k][t - t0] == 1:
                viol.append('C1: net %s high at clk %d during rf_carrier_init' % (NET_NAMES[k], t))
                break
    for k in (0, 1):
        if lev[k][b.marks['carrier_init<'] - t0] != 0:
            viol.append('C1: net %s = %s after rf_carrier_init (want driven low)' % (
                NET_NAMES[k], lev[k][b.marks['carrier_init<'] - t0]))
    off_end = b.marks['rf_field_off<']
    for t in range(off_end, b.end_t):
        for k in (0, 1):
            if lev[k][t - t0] != 0:
                viol.append('C1: net %s = %s at clk %d after rf_field_off' % (NET_NAMES[k], lev[k][t - t0], t))
                break
    # field-on window: both pads released (OUTOVER normal)
    rel = [t for t, g, c in b.pad_events if b.marks['rf_field_on>'] <= t <= b.marks['rf_field_on<']]
    forced = [t for t, g, c in b.pad_events if b.marks['rf_field_off>'] <= t <= b.marks['rf_field_off<']]
    if len(rel) != 2 or len(forced) != 2:
        viol.append('pad writes: rf_field_on %d, rf_field_off %d (want 2 each)' % (len(rel), len(forced)))
        return viol, info
    on_t, off_t = max(rel), min(forced)
    info['on_window'] = (rel[0] - b.field_on_t, rel[1] - b.field_on_t)
    info['off_window'] = (forced[0] - b.field_on_t, forced[1] - b.field_on_t)
    # which periods must be ASK: from the CC store times the engine made
    # (one store per level change) we do NOT take the level; the level
    # comes from the action script. Each store latches at the next carrier
    # wrap; the k-th store after the first belongs to the k-th level change.
    changes = []
    lvl = 1
    for ticks, level in actions:
        if level != lvl:
            changes.append(level)
            lvl = level
    sl = b.carrier_slice()
    st = [(t, v, w) for t, i, v, w in b.per.cc_writes if i == sl and b.xfer_t0 <= t <= b.xfer_t1]
    # first store: nominal before the region; last: nominal on exit
    if len(st) != len(changes) + 2:
        viol.append('C4: %d CC stores in the xfer, want %d (nominal + %d level changes + exit)' % (
            len(st), len(changes) + 2, len(changes)))
        return viol, info
    lv_stores = st[1:-1]
    if unit_nfc == 16:
        # Every script action changes level. Check the time between stores
        # in *both* directions, even if a lost tick would only extend a high.
        first = lv_stores[0][2]
        ticks = 0
        for (_, _, wrap), (duration, _) in zip(lv_stores, actions):
            if first is None or wrap != first + ticks * unit_nfc * R:
                viol.append('FeliCa 424: missed metronome deadline at half %d' % ticks)
                break
            ticks += duration
        if len(b.wait_returns) != ticks + 1:
            viol.append('FeliCa 424: wrong wrap count %d (want %d)' % (len(b.wait_returns), ticks + 1))
        if first is not None:
            end = first + ticks * unit_nfc * R
            top = [t for t, sl, reg, v in b.per.pwm.log if sl == 2 and reg == 0x10 and v == 32 * R - 1
                   and b.xfer_t0 <= t <= b.xfer_t1]
            if len(top) != 1 or not end - unit_nfc * R <= top[0] < end:
                viol.append('FeliCa 424: failed to stage RX TOP during the final TX half')
    # latch times: first carrier wrap after each store
    bound = []
    for (t, v, w), level in zip(lv_stores, changes):
        c = ctr[t - t0]
        latch = t + (R - c) if c is not None else None
        bound.append((latch, level))
    want_ask = [False] * len(lev[0])
    cur, since = 1, None
    for latch, level in bound:
        if level == 0:
            since = latch
        else:
            for t in range(since, latch):
                want_ask[t - t0] = True
        cur = level
    # C4: ASK duration per low run = ticks * unit carrier periods, to the
    # engine's documented poll jitter (rf_engine.h: a wrap -> store lag
    # varying by up to ~10 clk can put a carrier wrap between the two stores
    # of a run: +-1 period; the exact sequence is compared between boards, C3)
    runs = []
    k = 0
    while k < len(bound):
        if bound[k][1] == 0 and k + 1 < len(bound):
            runs.append((bound[k + 1][0] - bound[k][0]) // R)
        k += 1
    # merged consecutive lows are one run in `changes`; recompute action runs
    act_runs = []
    lvl, acc = 1, 0
    for ticks, level in actions:
        if level == 0:
            acc += ticks
        elif acc:
            act_runs.append(acc)
            acc = 0
    want_runs = [r * unit_nfc for r in act_runs]
    if len(runs) != len(want_runs) or any(abs(g - w) > 1 for g, w in zip(runs, want_runs)):
        viol.append('C4: ASK runs %s carrier periods, want %s (+-1)' % (runs, want_runs))
    info['ask_runs'] = runs
    # C2: per count, released pads
    bad = 0
    ask_n = nom_n = 0
    for t in range(on_t + 1, off_t):
        i = t - t0
        c = ctr[i]
        if c is None:
            continue
        a = want_ask[i]
        ea, eb = expected(c, a, R, A, B, L, diff)
        if lev[0][i] != ea or lev[1][i] != eb:
            bad += 1
            if bad <= 5:
                viol.append('C2: clk +%d ctr %d %s: CARR_A %s CARR_B %s, want %d %d (active CC 0x%08x)' % (
                    t - b.field_on_t, c, 'ASK' if a else 'nominal', lev[0][i], lev[1][i], ea, eb, b.cc[i]))
        if a:
            ask_n += 1
        else:
            nom_n += 1
    if bad > 5:
        viol.append('C2: ... %d mismatching counts in all' % bad)
    info['counts'] = (nom_n, ask_n)
    # store lag from the metronome wrap that released it
    lags = []
    paths = []
    for k2, (t, v, w) in enumerate(lv_stores):
        kind = 'first' if k2 == 0 and actions[0][1] == 0 else ('ASK' if changes[k2] == 0 else 'nominal')
        lags.append((kind, None if w is None else t - w))
        rets = [r for r in b.wait_returns if r <= t]
        paths.append((kind, t - rets[-1] if rets else None))
    info['lags'] = lags
    info['paths'] = paths
    # C5: one wait-return -> store path for every non-first edge, ASK and
    # nominal alike (no level-dependent branch before the store)
    nf = [v for k3, v in paths if k3 != 'first']
    if None in nf or len(set(nf)) > 1:
        viol.append('C5: wait-return -> CC store path differs between edges %s (want one length for ASK and '
                    'nominal)' % ' '.join('%s%s' % (k3[0], v) for k3, v in paths))
    info['words'] = sorted(set(v for t, v, w in st))
    return viol, info


def run_elf(path, R, boards, src, verbose, diff=None, ask=None):
    elf = path if isinstance(path, Elf) else Elf(path)
    L, A, B, diff = carrier_consts(src, R, elf, diff, ask)
    print('  r%d build: LEVEL %d, ASK A %d B %d, %s' % (R, L, A, B, 'differential' if diff else 'single-ended'))
    total = check_drive(elf, R, boards, verbose, diff, L, A, B)
    if 'rf_tx_request' in elf.func and 'rf_tx_apply' in elf.func:
        print('  tx low -> full')
        total += check_drive(elf, R, boards, verbose, diff, L, A, B, 0)
        # Expected net compare counts independent of the compiled profile table.
        profiles = {
            10: [(4, 6, 3, 7), (3, 7, 2, 7), (2, 7, 2, 8)],
            25: [(10, 15, 8, 17), (8, 17, 7, 18), (6, 19, 5, 20)],
        }
        for tx, (a, b, low_a, low_b) in enumerate(profiles[R], 1):
            print('  tx', ('full', 'high', 'mid', 'low')[tx])
            total += check_drive(elf, R, boards, verbose, diff, (a, b), low_a, low_b, tx)
        if 'rf_ask_request' in elf.func:
            a, b, default_a, default_b = profiles[R][1]
            pairs = [(3, 8), (2, 8)] if R == 10 else [(7, 19), (6, 19), (6, 20)]
            for pair in pairs:
                print('  tx mid, ASK', pair)
                total += check_drive(elf, R, boards, verbose, diff, (a, b), *pair, 2, [pair])
            total += check_drive(elf, R, boards, verbose, diff, (a, b), default_a, default_b,
                                 2, [pairs[0], (0, 0)])
    return total


def check_drive(elf, R, boards, verbose, diff, L, A, B, tx=None, overrides=()):
    total = 0
    for name, (unit, actions) in SCRIPTS.items():
        seqs = {}
        res = {}
        for bd in boards:
            b = CarrierBench(elf, R, bd).run(actions, unit, tx, overrides).replay()
            viol, info = analyse(b, R, L, A, B, diff, actions, unit, verbose)
            # sequence from rf_field_on entry to field-off end + margin
            s0 = b.field_on_t - b.t0
            s1 = b.end_t - b.t0
            seqs[bd] = (b.lev[0][s0:s1], b.lev[1][s0:s1], info)
            res[bd] = (viol, info, b)
            lag_s = ' '.join('%s%s' % (k[0], v) for k, v in info.get('lags', []))
            path_s = ' '.join('%s%s' % (k[0], v) for k, v in info.get('paths', []))
            print('  r%d %-5s %-4s %s: nets CARR_A GP%d / CARR_B GP%d, CC words %s, counts nominal %s ASK %s, '
                  'ASK runs %s, wrap->CC store [%s] clk, wait-return->store [%s] clk, field-on pad window +%s, '
                  'field-off +%s' % (
                      R, bd, name, 'PASS' if not viol else 'FAIL', b.nets[0], b.nets[1],
                      '/'.join('0x%08x' % w for w in info.get('words', [])),
                      info.get('counts', ('?', '?'))[0], info.get('counts', ('?', '?'))[1],
                      info.get('ask_runs'), lag_s, path_s, info.get('on_window'), info.get('off_window')))
            for v in viol:
                print('    ' + v)
            total += len(viol)
        if 'pico' in seqs and 'zero' in seqs:
            pa, pb, pi = seqs['pico']
            za, zb, zi = seqs['zero']
            n = min(len(pa), len(za))
            if len(pa) != len(za):
                print('    C3: sequence lengths differ: Pico %d, Zero %d clk' % (len(pa), len(za)))
                total += 1
            diffs = [i for i in range(n) if pa[i] != za[i] or pb[i] != zb[i]]
            allowed = set()
            for w in (pi.get('on_window'), pi.get('off_window'), zi.get('on_window'), zi.get('off_window')):
                if w:
                    allowed.update(range(w[0], w[1] + 1))
            outside = [i for i in diffs if i not in allowed]
            groups = []
            for i in diffs:
                if groups and i == groups[-1][1] + 1:
                    groups[-1][1] = i
                else:
                    groups.append([i, i])
            gs = ' '.join('+%d..+%d' % (g[0], g[1]) for g in groups[:4]) + (' ...' if len(groups) > 4 else '')
            print('  r%d C3 %s Pico vs Zero per-net sequences (%d clk from rf_field_on): %d differing clk in %d '
                  'run(s) [%s]%s' % (
                R, name, n, len(diffs), len(groups), gs,
                ', all inside the rf_field_on/off pad-switch windows' if not outside else ''))
            if outside:
                total += 1
                print('    C3 FAIL: %d differing clk outside the pad-switch windows, first at +%d' % (
                    len(outside), outside[0]))
            if pi.get('lags') != zi.get('lags') or pi.get('paths') != zi.get('paths'):
                total += 1
                print('    C3 FAIL: CC store timing differs: Pico %s %s, Zero %s %s' % (
                    pi.get('lags'), pi.get('paths'), zi.get('lags'), zi.get('paths')))
    return total


def selftest():
    """PwmOut: output rule, per-channel inversion, double buffering."""
    p = PwmOut()
    base = PWM_BASE + 0x14 * 1
    p.write(base + 0x10, 24, 0)                         # TOP 24 (stopped: immediate)
    p.write(base + 0x0c, (16 << 16) | 9, 0)             # CC A 9, B 16
    p.write(base + 0x00, CSR_B_INV, 0)                  # B inverted, stopped
    p.write(base + 0x08, 0, 0)
    p.write(base + 0x00, CSR_B_INV | CSR_EN, 100)       # run from t = 100, ctr 0
    ok = True
    for c in range(25):
        a, b = p.out(1, 0, 100 + c), p.out(1, 1, 100 + c)
        ok &= a == int(c < 9) and b == int(c >= 16)
    # swap the inversion to channel A: A inverted, B straight
    p.write(base + 0x00, CSR_A_INV | CSR_EN, 125)
    for c in range(25):
        a, b = p.out(1, 0, 125 + c), p.out(1, 1, 125 + c)
        ok &= a == int(c >= 9) and b == int(c < 16)
    # CC written mid-period latches at the next wrap (t = 175)
    p.write(base + 0x0c, (12 << 16) | 12, 160)
    ok &= p.active_cc(1, 174) == (16 << 16) | 9 and p.active_cc(1, 175) == (12 << 16) | 12
    # TOP double-buffered; INTR at the wrap, W1C
    q = PwmOut()
    m = PWM_BASE + 0x14 * 2
    q.write(m + 0x10, 31, 0)
    q.write(m + 0x00, 1, 10)
    ok &= not q.intr(2, 41) and q.intr(2, 42)
    q.write(m + 0x10, 63, 50)                           # latches at the wrap at 74
    q.write(PWM_BASE + 0xa4, 4, 50)
    ok &= not q.intr(2, 73) and q.intr(2, 74)
    q.write(PWM_BASE + 0xa4, 4, 75)
    ok &= not q.intr(2, 137) and q.intr(2, 138)          # next wrap 74 + 64
    # pad override
    ok &= pad_level(FUNC_PWM | (2 << 8) | (3 << 12), 1) == 0 and pad_level(FUNC_PWM | (3 << 12), 1) == 1
    ok &= pad_level(0x1f, 1) is None
    print('check_carrier selftest: %s' % ('PASS' if ok else 'FAIL'))
    return 0 if ok else 1


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('elf', nargs='?')
    ap.add_argument('--ratio', type=int, choices=(25, 10))
    ap.add_argument('--board', default='both', choices=('pico', 'zero', 'both'))
    ap.add_argument('--src', default=os.path.normpath(os.path.join(HERE, '..', '..')))
    ap.add_argument('--selftest', action='store_true')
    ap.add_argument('--diff', type=int, choices=(0, 1),
                    help='RF_CARRIER_DIFFERENTIAL of the build (default: config/rf2040_pins.h)')
    ap.add_argument('--ask', help='A,B: RF_CARRIER_ASK_CC_A/_B of the build (default: the header defaults)')
    ap.add_argument('--skip-non-reader', action='store_true',
                    help='exit 0 (SKIP) for an ELF without rf_engine_reader_xfer (tag builds)')
    ap.add_argument('-v', '--verbose', action='store_true')
    m0sim.add_bus_args(ap)   # S7a (m3-design.md §15.15): core1 XIP / APB contention models, default off
    args = ap.parse_args(argv)
    m0sim.set_bus_model(m0sim.bus_from_args(args))
    if not m0sim.bus_model().plain():
        print('check_carrier: bus: %s' % m0sim.bus_model().describe())
    if args.selftest:
        return selftest()
    if not args.elf:
        ap.error('elf required')
    try:
        elf = Elf(args.elf)
        if args.skip_non_reader and 'rf_engine_reader_xfer' not in elf.func:
            print('check_carrier: SKIP %s (no rf_engine_reader_xfer: not a reader build)' % args.elf)
            return 0
        ask = None
        if args.ask:
            try:
                ask = tuple(int(v, 0) for v in args.ask.split(','))
                assert len(ask) == 2
            except (ValueError, AssertionError):
                ap.error('--ask wants A,B')
        R = args.ratio or elf.detect_ratio()
        if R is None:
            raise SimError('cannot detect the ratio; pass --ratio')
        if elf.detect_ratio() not in (None, R):
            raise SimError('ELF is a ratio %d build, --ratio %d' % (elf.detect_ratio(), R))
        boards = elf.test_boards(args.board)
        print('=== check_carrier %s r%d boards %s' % (os.path.basename(os.path.dirname(os.path.abspath(args.elf))),
                                                    R, ','.join(boards)))
        if selftest():
            return 1
        n = run_elf(elf, R, boards, args.src, args.verbose,
                    None if args.diff is None else args.diff == 1, ask)
    except SimError as ex:
        print('check_carrier: ERROR %s' % ex)
        return 2
    print('check_carrier: %s r%d %s (%d violation(s))' % ('PASS' if n == 0 else 'FAIL', R, args.elf, n))
    return 0 if n == 0 else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
