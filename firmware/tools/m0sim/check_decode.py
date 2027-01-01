#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""check_decode.py — reader binding decode time on the real app ELF (M3-S7a, docs/m3-design.md §2.2, §15.15).

  check_decode.py <app elf> --caps DIR [--board pico|zero|both] [--ratio 10|25] [--limit-us US] [--isr-us US]
                  [--xip ...] [--xip-contention N] [--apb-wait N] [--apb-pattern P] [--negative]

§2.2: the reader binding's decode (engine return -> rf_reader_xfer return) must take <= 5 ms at ratio 10,
"measured in S7" (amended by the S7 lead ruling S7a-3, §15.18: <= 20 ms at ratio 10, <= 8 ms at ratio
25; the default limits since S8, below). The binding fwtests (tests/host/fwtest_reader_binding.c, fwtest_iso14b_reader_rf.c,
fwtest_felica_reader_rf.c, fwtest_iso15693_reader_rf.c) dump, with RF_RD_CAPTURE_DIR set, the reader
captures their synthesised cards produce for the worst answers the bindings take (rd_capture.h: the
rf_reader job, the engine descriptor, the engine's words and the host binding's result). This tool replays
each capture of the ELF's ratio on the ELF:

  - the app's RF claim (m0sim.app_quiet_bench: main.c's init sequence on the model);
  - rf_reader_xfer(job) is called; its binding builds the descriptor and calls rf_engine_reader_xfer, which
    is replaced by a stub that checks the descriptor against the capture (rx_max, window, delay, meter,
    env gap: the replay is only meaningful for the transfer the host made), copies the captured words into
    the binding's rx_buf, fills the result (rx_count, rx_start_nfc, overflow) and returns RF_OK;
  - the XIP cache is emptied at the stub return (cold start for any flash code, core1 shares the cache)
    and the timer ISR is injected (one TIMER_IRQ_3 entry per --isr-us, measured handler cost, the first one
    at the stub return: the worst phase);
  - measured: clk from the stub return to rf_reader_xfer's return (the decode, ISR entries included) and,
    for information, from the call to the stub (the encode); the result (status, rx_len, the bytes) must
    equal the host binding's.

Limit: --limit-us; default (M3-S8, docs/m3-design.md §15.21) the lead's amended §2.2 bound per ratio
(§15.18 ruling S7a-3: binding decode <= 20 ms at ratio 10, <= 8 ms at ratio 25, plain, timer ISR on);
until S8 it was 5000 us at every ratio.
--negative: the selftest of the tool itself, negative controls that must each make the named check fail
(S7a review fix, m3-design.md §15.15 "Review fixes"): (1) the limit set to 1 us: every case fails on its
decode time (the measurement is live); then with no time limit (so a case can only fail on what the
control perturbs): (0) the unperturbed replay: no case may fail the result or descriptor comparison (the
baseline), (2) the captured words corrupted: >= 1 case must fail the result comparison ("differs from the
host binding"; the result comparison is live), (3) the capture's rx_window_nfc + 1: every case must fail the
descriptor comparison ("descriptor differs"; the descriptor comparison is live). --defeat result|descriptor
(test hook, hidden) disables that comparison: --negative must then FAIL (tests/host/run.sh checks it: the
mutation test of the controls). The bus models (m0sim.add_bus_args) apply to the decode like to the other
benches.

Exit 0 all PASS, 1 a check failed, 2 setup / simulation error, 3 missing Python dependencies.
"""
import argparse
import glob
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
try:
    import m0sim
    from unicorn.arm_const import UC_ARM_REG_R0, UC_ARM_REG_R1
    from elftools.elf.elffile import ELFFile
except ImportError as ex:
    print('check_decode: SKIP (%s)' % ex)
    sys.exit(3)
import check_budget

# m3-design.md §2.2 as amended by the S7 lead ruling S7a-3 (§15.18), set here by S8 (§15.21): binding decode
# <= 20 ms at ratio 10, <= 8 ms at ratio 25 (plain, timer ISR on; was 5 ms at every ratio)
DEC_LIMIT_US = {10: 20000.0, 25: 8000.0}
JOB = 0x200B2000            # model RAM outside the RP2040's 264 KB (m0sim APP_* scratch is below 0x200B1300)
OUT = 0x200B2040
TXB = 0x200B2100
RXB = 0x200B2200
RX_CAP = 0x400
RD_CAP_WORDS_MAX = 16384   # tests/host/rd_capture.h
RD_CAP_BYTES_MAX = 80 + (RXB - TXB) + 4 * RD_CAP_WORDS_MAX + RX_CAP

# documented layouts (rf_reader.h, rf_engine.h; AAPCS natural alignment); DWARF must agree
LAYOUT = {
    'rf_xfer_job_t': (24, {'proto': (0, 1), 'flags': (1, 1), 'tx_last_bits': (2, 1), 'egt': (3, 1), 'slot': (4, 1),
                           'fwi': (5, 1), 'tx_len': (6, 2), 'rx_max': (8, 2), 'wait_nfc': (12, 4), 'tx': (16, 4),
                           'rx': (20, 4)}),
    'rf_xfer_t': (32, {'unit_nfc': (0, 4), 'tx': (4, 4), 'tx_len': (8, 4), 'rx_delay_nfc': (12, 4),
                       'rx_window_nfc': (16, 4), 'rx_buf': (20, 4), 'rx_max': (24, 4), 'tx_mod': (28, 1),
                       'rx_meter': (29, 1), 'rx_env_gap_cyc': (30, 2)}),
    'rf_xfer_result_t': (12, {'rx_count': (0, 4), 'rx_start_nfc': (4, 4), 'overflow': (8, 1)}),
}
PROTO = {0x01: '14A', 0x05: '14B', 0x09: 'FeliCa', 0x0B: '15693 ASK100', 0x0C: '15693 ASK10'}
RF_STATUS = {}               # filled from rf_status.h when found (names only)


def _dwarf_layouts(path, names):
    """{typedef: (size, {member: (offset, size)})} for the typedefs in names (pyelftools)."""
    out = {}
    with open(path, 'rb') as f:
        e = ELFFile(f)
        if not e.has_dwarf_info():
            return out
        d = e.get_dwarf_info()

        def tsize(die):
            while die is not None and 'DW_AT_byte_size' not in die.attributes:
                if 'DW_AT_type' not in die.attributes:
                    return None
                die = die.get_DIE_from_attribute('DW_AT_type')
            return die.attributes['DW_AT_byte_size'].value if die is not None else None
        for cu in d.iter_CUs():
            for die in cu.iter_DIEs():
                if die.tag != 'DW_TAG_typedef':
                    continue
                nm = die.attributes.get('DW_AT_name')
                if nm is None or nm.value.decode() not in names or nm.value.decode() in out:
                    continue
                t = die.get_DIE_from_attribute('DW_AT_type')
                if t.tag != 'DW_TAG_structure_type':
                    continue
                mem = {}
                for c in t.iter_children():
                    if c.tag == 'DW_TAG_member' and 'DW_AT_data_member_location' in c.attributes:
                        mem[c.attributes['DW_AT_name'].value.decode()] = (
                            c.attributes['DW_AT_data_member_location'].value,
                            tsize(c.get_DIE_from_attribute('DW_AT_type')))
                out[nm.value.decode()] = (t.attributes['DW_AT_byte_size'].value, mem)
            if len(out) == len(names):
                break
    return out


def layouts(elf_path):
    """The struct layouts: DWARF of the ELF checked against the documented ones (any difference is a setup
    error: the tool would write the wrong fields)."""
    lay = _dwarf_layouts(elf_path, tuple(LAYOUT) + ('rf_xfer_out_t',))
    for name, (size, mem) in LAYOUT.items():
        got = lay.get(name)
        if got is None:
            continue      # no DWARF: the documented layout
        if got[0] != size or any(got[1].get(k) != v for k, v in mem.items()):
            raise m0sim.SimError('%s layout differs from the documented one: %r' % (name, got))
    out = lay.get('rf_xfer_out_t')
    if out is None:   # st is an enum: its size depends on -fshort-enums; the default build has 4
        out = (12, {'st': (0, 4), 'rx_len': (4, 2), 'rx_last_bits': (6, 1), 'sync_ok': (7, 1), 'coll_pos': (8, 2),
                    'rx_bytes': (10, 2)})
    lay = dict(LAYOUT)
    lay['rf_xfer_out_t'] = out
    return lay


class Cap:
    """One rd_capture.h dump."""

    def __init__(self, path):
        self.path = path
        self.name = os.path.basename(path)[3:].rsplit('_r', 1)[0]
        with open(path, 'rb') as f:
            b = f.read(RD_CAP_BYTES_MAX + 1)
        if len(b) > RD_CAP_BYTES_MAX:
            raise m0sim.SimError('%s: capture exceeds the replay buffers' % path)
        if b[:4] != b'RDC1':
            raise m0sim.SimError('%s: not an RDC1 capture' % path)
        p = 4

        def take(n):
            nonlocal p
            start = p
            p += (n + 3) & ~3
            if p > len(b):
                raise m0sim.SimError('%s: truncated capture at byte %d' % (path, start))
            return b[start:start + n]

        (self.ratio, self.proto, self.flags, self.fwi, self.egt, self.slot, self.tx_len,
         self.rx_max, self.wait_nfc) = struct.unpack('<9I', take(36))
        if max(self.proto, self.flags, self.fwi, self.egt, self.slot) > 255:
            raise m0sim.SimError('%s: job byte field out of range' % path)
        if self.tx_len > RXB - TXB or self.rx_max > RX_CAP:
            raise m0sim.SimError('%s: job exceeds the replay buffers' % path)
        self.tx = take(self.tx_len)
        (self.d_rx_max, self.d_window, self.d_delay, self.d_gap, self.d_meter, self.count, self.start,
         self.overflow) = struct.unpack('<8I', take(32))
        if self.count > min(RD_CAP_WORDS_MAX, self.d_rx_max) or self.overflow > 1:
            raise m0sim.SimError('%s: invalid engine count or overflow flag' % path)
        self.words = struct.unpack('<%dI' % self.count, take(4 * self.count))
        self.host_st, self.host_len = struct.unpack('<iI', take(8))
        if self.host_len > self.rx_max:
            raise m0sim.SimError('%s: host result exceeds the requested receive buffer' % path)
        self.host_rx = take(self.host_len)
        if p != len(b):
            raise m0sim.SimError('%s: %d trailing bytes' % (path, len(b) - p))


def _wr(uc, base, lay, name, field, v):
    off, n = lay[name][1][field]
    uc.mem_write(base + off, (v & ((1 << (8 * n)) - 1)).to_bytes(n, 'little'))


def _rd(uc, base, lay, name, field):
    off, n = lay[name][1][field]
    return int.from_bytes(bytes(uc.mem_read(base + off, n)), 'little')


def replay(elf, R, board, C, cap, lay, isr_us, corrupt=False, profile=False, defeat=()):
    """-> dict(dec_clk, enc_clk, st, rx_len, rx, problems, kinds, isr_taken, bus) for one capture.
    kinds: the set of the failed comparisons ('descriptor', 'result'); defeat: comparisons to skip (the
    --defeat test hook of the negative controls)."""
    m = m0sim
    b = m.app_quiet_bench(elf, R, board, C)
    core, uc = b.core, b.core.uc
    need = ('rf_reader_xfer', 'rf_engine_reader_xfer')
    miss = [n for n in need if n not in elf.func]
    if miss:
        raise m.SimError('ELF lacks %s (no reader)' % ', '.join(miss))
    uc.mem_write(JOB, b'\0' * lay['rf_xfer_job_t'][0])
    uc.mem_write(OUT, b'\0' * lay['rf_xfer_out_t'][0])
    uc.mem_write(TXB, cap.tx + b'\0' * ((4 - len(cap.tx) % 4) % 4))
    uc.mem_write(RXB, b'\xA5' * RX_CAP)
    for f, v in (('proto', cap.proto), ('flags', cap.flags), ('egt', cap.egt), ('slot', cap.slot), ('fwi', cap.fwi),
                 ('tx_len', cap.tx_len), ('rx_max', cap.rx_max), ('wait_nfc', cap.wait_nfc), ('tx', TXB),
                 ('rx', RXB)):
        _wr(uc, JOB, lay, 'rf_xfer_job_t', f, v)
    st = dict(stub=None, n=0, prob=[], kinds=set())
    isr_cost = m.timer_isr_cost(elf, R)[0] if isr_us else 0
    period = m.isr_period_clk(isr_us, b.clk_per_us) if isr_us else 0
    words = list(cap.words)
    if corrupt and words:
        for i in range(0, len(words), 3):
            words[i] = (words[i] * 7 + 13) & 0xFFFF

    def stub(c):
        st['n'] += 1
        if st['n'] != 1:
            st['prob'].append('rf_engine_reader_xfer called %d times (the capture holds one transfer)' % st['n'])
            c.stub_return(0)
            return
        x, r = c.reg(UC_ARM_REG_R0), c.reg(UC_ARM_REG_R1)
        g = dict((k, _rd(uc, x, lay, 'rf_xfer_t', k)) for k in ('rx_max', 'rx_window_nfc', 'rx_delay_nfc',
                                                                  'rx_meter', 'rx_env_gap_cyc', 'rx_buf'))
        want = dict(rx_max=cap.d_rx_max, rx_window_nfc=cap.d_window, rx_delay_nfc=cap.d_delay, rx_meter=cap.d_meter,
                    rx_env_gap_cyc=cap.d_gap if cap.d_meter else g['rx_env_gap_cyc'])
        bad = ['%s %d (capture %d)' % (k, g[k], v) for k, v in want.items() if g[k] != v]
        if bad and 'descriptor' not in defeat:
            st['prob'].append('descriptor differs from the capture: ' + ', '.join(bad))
            st['kinds'].add('descriptor')
        n = min(len(words), g['rx_max'])
        if n:
            uc.mem_write(g['rx_buf'], struct.pack('<%dI' % n, *words[:n]))
        _wr(uc, r, lay, 'rf_xfer_result_t', 'rx_count', n)
        _wr(uc, r, lay, 'rf_xfer_result_t', 'rx_start_nfc', cap.start)
        _wr(uc, r, lay, 'rf_xfer_result_t', 'overflow', cap.overflow)
        c.stub_return(0)
        c.xip_flush()
        st['stub'] = c.cyc
        if profile:
            c.prof = {}
        st['bus0'] = dict(c.bus_stats) if c.bus is not None else None
        if isr_us:
            c.isr_start(period, isr_cost)
            c.isr_next = c.cyc          # the first entry right at the decode start: the worst phase
            st['isr0'] = len(c.isr_log)
    core.add_hook(elf.func['rf_engine_reader_xfer'], stub)
    core.xip_flush()
    t0 = core.cyc
    try:
        rc = core.call(elf.func['rf_reader_xfer'], [JOB, OUT], timeout_s=600)
    finally:
        core.isr_stop()
    t1 = core.cyc
    prob = st['prob']
    if st['stub'] is None:
        raise m.SimError('%s: rf_reader_xfer never reached the engine (rc %d)' % (cap.name, m._s32(rc)))
    o_st = _rd(uc, OUT, lay, 'rf_xfer_out_t', 'st')
    sz = lay['rf_xfer_out_t'][1]['st'][1]
    if o_st >= 1 << (8 * sz - 1):
        o_st -= 1 << (8 * sz)
    o_len = _rd(uc, OUT, lay, 'rf_xfer_out_t', 'rx_len')
    rx = bytes(uc.mem_read(RXB, min(o_len, cap.rx_max)))
    if (o_st != cap.host_st or o_len != cap.host_len or rx != cap.host_rx[:len(rx)]) and 'result' not in defeat:
        prob.append('result %d len %d %s differs from the host binding %d len %d %s' % (
            o_st, o_len, rx.hex(), cap.host_st, cap.host_len, cap.host_rx.hex()))
        st['kinds'].add('result')
    prof = None
    if profile and core.prof is not None:
        prof = {}
        for a, n in core.prof.items():
            fn = elf.fname(a)
            prof[fn] = prof.get(fn, 0) + n
        core.prof = None
    bus = None
    if core.bus is not None:
        bus = dict((k, core.bus_stats[k] - st['bus0'][k]) for k in core.bus_stats)
    return dict(dec_clk=t1 - st['stub'], enc_clk=st['stub'] - t0, st=o_st, rx_len=o_len, problems=prob,
                kinds=set(st['kinds']),
                isr_taken=(len(core.isr_log) - st['isr0']) if isr_us else 0, isr_cost=isr_cost, bus=bus,
                clk_per_us=b.clk_per_us, prof=prof)


def run(elf_path, caps_dir, board, limit_us, isr_us, src, corrupt=False, quiet=False, profile=False,
        perturb=False, defeat=(), cases=None):
    """-> (n_fail, n_cases) over the captures of the ELF's ratio in caps_dir. perturb: the capture's expected
    rx_window_nfc + 1 (negative control 3); cases: a list that gets one dict(name, kinds) per case (kinds: the
    checks it failed: 'time', 'descriptor', 'result', 'bus')."""
    m = m0sim
    elf = m.Elf(elf_path)
    R = elf.detect_ratio()
    if R is None:
        raise m.SimError('cannot detect the ratio of %s' % elf_path)
    caps = sorted(glob.glob(os.path.join(caps_dir, 'rd_*_r%d.cap' % R)))
    if not caps:
        raise m.SimError('no rd_*_r%d.cap in %s (run the binding fwtests with RF_RD_CAPTURE_DIR)' % (R, caps_dir))
    if limit_us is None:
        if R not in DEC_LIMIT_US:
            raise m.SimError('no default decode limit for ratio %d (give --limit-us)' % R)
        limit_us = DEC_LIMIT_US[R]
    lay = layouts(elf_path)
    C = check_budget.iso15693_consts(src, elf_path, R)
    fail = 0
    worst = (0, None)
    for p in caps:
        cap = Cap(p)
        if cap.ratio != R:
            raise m.SimError('%s: ratio %d, ELF %d' % (p, cap.ratio, R))
        if perturb:
            cap.d_window += 1
        r = replay(elf, R, board, C, cap, lay, isr_us, corrupt, profile, defeat)
        cpu = r['clk_per_us']
        us = r['dec_clk'] / cpu
        prob = list(r['problems'])
        kinds = set(r['kinds'])
        if us > limit_us:
            prob.append('decode %.1f us > %g us' % (us, limit_us))
            kinds.add('time')
        if r['bus'] is not None:
            bm = m.bus_model()
            if (bm.xip != 'cold' or bm.xip_contention) and not r['bus']['xip_miss']:
                prob.append('bus model never acted (no XIP miss)')
                kinds.add('bus')
        if cases is not None:
            cases.append(dict(name=cap.name, kinds=kinds))
        fail += 1 if prob else 0
        if r['dec_clk'] > worst[0]:
            worst = (r['dec_clk'], cap.name)
        if not quiet:
            print('%s r%d decode %-12s %-6s %-12s %5d words%s: decode %d clk = %.1f us (<= %g us), encode %d clk, '
                  'timer ISR %s, result %d len %d%s%s' % (
                      'FAIL' if prob else 'PASS', R, cap.name, board, PROTO.get(cap.proto, '0x%02x' % cap.proto),
                      cap.count, ' (overflow)' if cap.overflow else '', r['dec_clk'], us, limit_us, r['enc_clk'],
                      ('%d x %d clk' % (r['isr_taken'], r['isr_cost'])) if isr_us else 'off', r['st'], r['rx_len'],
                      (', bus: xip misses %d (+%d clk), APB +%d clk' % (r['bus']['xip_miss'],
                                                                         r['bus']['xip_wait_clk'],
                                                                         r['bus']['apb_wait_clk'])
                       if r['bus'] is not None else ''),
                      ('; ' + '; '.join(prob)) if prob else ''))
        if r['prof'] and not quiet:
            top = sorted(r['prof'].items(), key=lambda kv: -kv[1])[:8]
            print('   profile (clk, ISR entries not included): ' + ', '.join('%s %d' % kv for kv in top))
    if not quiet and worst[1]:
        print('check_decode: worst r%d decode %s %d clk = %.1f us' % (R, worst[1], worst[0], worst[0] / (R * 13.56)))
    return fail, len(caps)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('elf')
    ap.add_argument('--caps', required=True, help='directory of rd_<name>_r<R>.cap (RF_RD_CAPTURE_DIR)')
    ap.add_argument('--board', default=None, choices=('pico', 'zero', 'both'))
    ap.add_argument('--ratio', type=int, choices=(10, 25), help='require this ELF clock ratio')
    ap.add_argument('--limit-us', type=float, default=None,
                    help='decode limit (default: 20000 us at ratio 10, 8000 us at ratio 25; §2.2 / §15.18 S7a-3)')
    ap.add_argument('--isr-us', type=float, default=1000.0, help='timer ISR period (0: off; default 1000)')
    ap.add_argument('--src', default=os.path.normpath(os.path.join(HERE, '..', '..')))
    ap.add_argument('--negative', action='store_true',
                    help='negative controls: limit 1 us, corrupted words and a perturbed descriptor must each '
                         'fail their check')
    ap.add_argument('--defeat', action='append', choices=('result', 'descriptor'), default=[],
                    help=argparse.SUPPRESS)
    ap.add_argument('--profile', action='store_true', help='per-function clk of each decode')
    m0sim.add_bus_args(ap)
    args = ap.parse_args(argv)
    if args.limit_us is not None and (not math.isfinite(args.limit_us) or args.limit_us <= 0):
        ap.error('--limit-us must be positive and finite')
    try:
        m0sim.set_bus_model(m0sim.bus_from_args(args))
    except m0sim.SimError as ex:
        ap.error(str(ex))
    if not m0sim.bus_model().plain():
        print('check_decode: bus: %s' % m0sim.bus_model().describe())
    try:
        elf = m0sim.Elf(args.elf)
        ratio = elf.detect_ratio()
        if args.ratio and ratio != args.ratio:
            raise m0sim.SimError('ELF built for ratio %s, --ratio %d' % (ratio, args.ratio))
        boards = elf.test_boards(args.board)
        if args.negative:
            if args.defeat:
                print('check_decode: test hook: comparison(s) defeated: %s (the controls must FAIL)'
                      % ', '.join(args.defeat))
            inf = float('inf')

            def ctl(limit, **kw):
                cs = []
                run(args.elf, args.caps, boards[0], limit, args.isr_us, args.src, quiet=True, cases=cs,
                    defeat=tuple(args.defeat), **kw)
                return cs

            def has(cs, k):
                return [c['name'] for c in cs if k in c['kinds']]
            c1, c0, c2, c3 = ctl(1.0), ctl(inf), ctl(inf, corrupt=True), ctl(inf, perturb=True)
            n = len(c1)
            t1, b0, r2, d3 = has(c1, 'time'), has(c0, 'result') + has(c0, 'descriptor'), has(c2, 'result'), \
                has(c3, 'descriptor')
            ok = [len(t1) == n, not b0, len(r2) >= 1, len(d3) == n]
            print('%s check_decode negative control 1: limit 1 us -> %d/%d cases fail the decode time (want all)'
                  % ('PASS' if ok[0] else 'FAIL', len(t1), n))
            print('%s check_decode control 0 (baseline, no time limit): %d/%d cases fail the result / descriptor '
                  'comparison (want none)%s' % ('PASS' if ok[1] else 'FAIL', len(set(b0)), len(c0),
                                                (': ' + ', '.join(sorted(set(b0)))) if b0 else ''))
            print('%s check_decode negative control 2: corrupted words, no time limit -> %d/%d cases fail the '
                  'result comparison (want >= 1)%s' % ('PASS' if ok[2] else 'FAIL', len(r2), len(c2),
                                                      (': ' + ', '.join(r2)) if r2 else ''))
            print('%s check_decode negative control 3: capture rx_window_nfc + 1, no time limit -> %d/%d cases '
                  'fail the descriptor comparison (want all)' % ('PASS' if ok[3] else 'FAIL', len(d3), len(c3)))
            return 0 if all(ok) else 1
        fail = total = 0
        for bd in boards:
            f, n = run(args.elf, args.caps, bd, args.limit_us, args.isr_us, args.src, profile=args.profile)
            fail += f
            total += n
    except (m0sim.SimError, check_budget.SetupError, OSError, ValueError) as ex:
        print('check_decode: ERROR %s' % ex)
        return 2
    lim = args.limit_us if args.limit_us is not None else DEC_LIMIT_US.get(ratio)
    print('check_decode: %s %s (%d/%d cases pass, limit %g us)' % ('FAIL' if fail else 'PASS', args.elf,
                                                                    total - fail, total, lim))
    return 1 if fail else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
